#include "hc_tj_marvin_bridge_cpp/hc_tj_marvin_bridge_node.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <nlohmann/json.hpp>
#include <sstream>

#include "marvin_feedback.hpp"

namespace hc_tj_marvin_bridge {

namespace {
// The SDK low-speed flag stays clear in impedance streaming mode. Treat invalid
// feedback as moving, both for new requests and for retries.
bool arm_stationary(const DCSS& dcss, size_t side) {
  constexpr double max_speed_deg_s = 15.0;
  for (double velocity : dcss.m_Out[side].m_FB_Joint_Vel) {
    if (!std::isfinite(velocity) || std::abs(velocity) > max_speed_deg_s) return false;
  }
  return true;
}

bool set_drag_mode(size_t side, int mode) {
  return side == 0 ? OnSetDragSpace_A(mode) : OnSetDragSpace_B(mode);
}

const char* arm_state_label(int cur_state) {
  switch (cur_state) {
    case 0: return "下伺服";
    case 1: return "位置跟随";
    case 2: return "PVT轨迹";
    case 3: return "关节阻抗";
    case 4: return "协作释放";
    case 100: return "故障报错";
    case 101:
    case 102:
    case 103:
    case 104:
    case 109:
      return "模式切换中";
    default:
      return cur_state < 0 ? "未连接" : "未知状态";
  }
}

const char* arm_error_code_name(int err_code) {
  switch (err_code) {
    case 1: return "总线拓扑异常";
    case 2: return "伺服故障";
    case 3: return "PVT异常";
    case 4: return "请求进位置失败";
    case 5: return "进位置失败";
    case 6: return "请求进扭矩失败";
    case 7: return "进扭矩失败";
    case 8: return "请求上伺服失败";
    case 9: return "上伺服失败";
    case 10: return "请求下伺服失败";
    case 11: return "下伺服失败";
    case 12: return "内部子状态错误";
    case 13: return "物理急停触发";
    case 14: return "浮动基座无陀螺仪";
    case 15: return "PDO数据异常";
    case 16: return "虚拟轴错误";
    default: return "未知错误";
  }
}

std::string format_arm_error_label(
    int err_code, int cur_state, const std::array<int, 7>& servo_errs) {
  if (err_code == 0 && cur_state != 100) return "";
  std::ostringstream oss;
  if (err_code != 0) {
    oss << arm_error_code_name(err_code) << " (ERR=" << err_code << ")";
  } else {
    oss << "控制器报错态 (State=100)";
  }
  bool first_servo = true;
  for (size_t j = 0; j < servo_errs.size(); ++j) {
    if (servo_errs[j] == 0) continue;
    oss << (first_servo ? " [" : ", ");
    first_servo = false;
    oss << "J" << (j + 1) << "=0x" << std::hex << std::uppercase << servo_errs[j] << std::dec;
  }
  if (!first_servo) oss << "]";
  return oss.str();
}
}  // namespace

bool HcTjMarvinBridgeNode::arm_drag_active(size_t side) const {
  if (side >= drag_.size()) return false;
  const auto& arm = drag_[side];
  return arm.desired != 0 || arm.sdk_mode != 0 || arm.enter_sent || arm.anchor_pending;
}

bool HcTjMarvinBridgeNode::observe_drag_feedback(const MarvinFeedback& feedback) {
  const auto& dcss = feedback.state;
  bool changed = false;
  for (size_t s = 0; s < drag_.size(); ++s) {
    auto& arm = drag_[s];
    const int mode = dcss.m_In[s].m_DragSpType;
    const bool button = dcss.m_Out[s].m_TipDI != 0;
    const bool stationary = arm_stationary(dcss, s);
    const bool controlled = s == 0 ? left_arm_control_enabled_ : right_arm_control_enabled_;
    if (controlled && mode == 0 && arm.sdk_mode != 0) {
      // Latch the edge until the measured-position packet actually commits.
      arm.anchor_pending = true;
    }
    if (mode != 0) arm.enter_sent = false;
    if (mode != arm.sdk_mode || button != arm.tip || stationary != arm.stationary) {
      changed = true;
    }
    arm.sdk_mode = mode;
    arm.tip = button;
    arm.stationary = stationary;
  }
  return changed;
}

void HcTjMarvinBridgeNode::invalidate_drag_targets() {
  command_cutoff_ns_ = this->now().nanoseconds();
  smoother_last_target_stamp_ns_ = command_cutoff_ns_;
  clear_smoother_stream();
}

void HcTjMarvinBridgeNode::force_exit_all_drag() {
  // Estop/shutdown may only revoke drag. Never fake a firmware acknowledgement,
  // and never send a position while stopped, disabled or without valid feedback.
  bool any = false;
  for (size_t s = 0; s < drag_.size(); ++s) {
    auto& arm = drag_[s];
    arm.desired = 0;
    if ((s == 0 ? left_arm_control_enabled_ : right_arm_control_enabled_) &&
        (arm.sdk_mode != 0 || arm.enter_sent)) {
      any = true;
    }
  }
  if (!connect_arms_ || !robot_connected_ || !any) return;
  std::lock_guard<std::mutex> lock(sdk_mutex_);
  if (!OnClearSet()) return;
  for (size_t s = 0; s < drag_.size(); ++s) {
    if (!(s == 0 ? left_arm_control_enabled_ : right_arm_control_enabled_)) continue;
    if ((drag_[s].sdk_mode != 0 || drag_[s].enter_sent) && !set_drag_mode(s, 0)) {
      RCLCPP_ERROR(this->get_logger(), "紧急撤销拖拽模式写入失败");
      return;
    }
  }
  if (!OnSetSend()) {
    RCLCPP_ERROR(this->get_logger(), "紧急撤销拖拽模式发送失败");
    return;
  }
  for (auto& arm : drag_) {
    if (arm.enter_sent) arm.anchor_pending = true;
    arm.enter_sent = false;
  }
}

void HcTjMarvinBridgeNode::drag_command_callback(const std_msgs::msg::String::SharedPtr msg) {
  auto reject = [&](const std::string& reason) {
    drag_last_error_ = reason;
    RCLCPP_WARN(this->get_logger(), "拖拽模式切换拒绝: %s", reason.c_str());
    publish_drag_status(true);  // Rejection never dispatches an older request.
  };
  if (!connect_arms_ || !robot_connected_ || hw_control_mode_ != "impedance") {
    return reject("机械臂未连接或非关节阻抗模式，无法切换拖拽");
  }
  if (!control_authorized() || !feedback_live()) {
    return reject("控制未授权、硬件未就绪或反馈无效，禁止切换拖拽");
  }
  const auto req = nlohmann::json::parse(msg->data, nullptr, false);
  if (!req.is_object()) return reject("拖拽控制指令必须为 JSON 对象");
  if (req.contains("mode") && (!req["mode"].is_number_integer() || req["mode"] != 1)) {
    return reject("仅支持关节空间全自由度拖拽 (mode=1)");
  }
  for (const char* key : {"both", "left", "right"}) {
    if (req.contains(key) && !req[key].is_boolean()) {
      return reject("left / right / both 必须为布尔开关");
    }
  }
  const bool controlled[2] = {left_arm_control_enabled_, right_arm_control_enabled_};
  const char* keys[2] = {"left", "right"};
  const char* labels[2] = {"左臂", "右臂"};
  std::array<int, 2> next{drag_[0].desired, drag_[1].desired};
  bool addressed = false;
  for (size_t s = 0; s < drag_.size(); ++s) {
    if (req.contains(keys[s]) && !controlled[s]) {
      return reject(std::string(labels[s]) + "当前未开启控制权限");
    }
    if (!controlled[s] || (!req.contains(keys[s]) && !req.contains("both"))) continue;
    addressed = true;
    next[s] = req[req.contains(keys[s]) ? keys[s] : "both"].get<bool>() ? 1 : 0;
  }
  if (!addressed) return reject("未指定有权限的 left / right / both 开关");

  MarvinFeedback feedback;
  auto& dcss = feedback.state;
  {
    std::lock_guard<std::mutex> lock(sdk_mutex_);
    if (!OnGetBuf(&dcss)) return reject("无法读取 Marvin DCSS 实时状态");
  }
  if (!arm_status_ok(dcss, left_arm_control_enabled_, right_arm_control_enabled_, hw_control_mode_)) {
    return reject("无法获取有效的机械臂阻抗模式反馈");
  }
  observe_drag_feedback(feedback);
  bool changed = false;
  for (size_t s = 0; s < drag_.size(); ++s) {
    const auto& arm = drag_[s];
    if (next[s] == arm.desired) continue;
    if (!arm.stationary) return reject(std::string(labels[s]) + "速度无效或尚未停稳");
    if (arm.tip) return reject(std::string("请先松开") + labels[s] + "末端物理按钮");
    if (next[s] && arm.anchor_pending) return reject(std::string(labels[s]) + "退出拖拽尚未锚定");
    changed = true;
  }
  drag_last_error_.clear();
  if (changed) {
    for (size_t s = 0; s < drag_.size(); ++s) {
      if (next[s] != drag_[s].desired) {
        drag_[s].desired = next[s];
        drag_[s].retry_after = {};
      }
    }
    invalidate_drag_targets();
    reconcile_drag(feedback, Clock::now());
  }
  publish_drag_status(true);
}

bool HcTjMarvinBridgeNode::reconcile_drag(const MarvinFeedback& feedback, Clock::time_point now) {
  if (!connect_arms_ || !robot_connected_ || hw_control_mode_ != "impedance" ||
      homing_ || home_failed_ || !feedback_live()) return false;
  const auto& dcss = feedback.state;
  const bool authorized = control_authorized();
  std::array<bool, 2> anchor{}, sync{};
  for (size_t s = 0; s < drag_.size(); ++s) {
    const auto& arm = drag_[s];
    if (!(s == 0 ? left_arm_control_enabled_ : right_arm_control_enabled_)) continue;
    if (!arm.stationary || arm.tip) continue;
    // Permission loss can only revoke an active mode, never start drag or move.
    if (!authorized && (arm.desired != 0 || (!disable_seen_ && !stopped_))) continue;
    anchor[s] = authorized && arm.anchor_pending && arm.sdk_mode == 0 && !arm.enter_sent;
    sync[s] = now >= arm.retry_after &&
              (arm.sdk_mode != arm.desired || (arm.enter_sent && arm.desired == 0));
  }
  // A drag change and a position reference must be separate SDK packets.
  // Give pending anchors priority; all other transitions remain queued per arm.
  const bool anchoring = anchor[0] || anchor[1];
  const auto& selected = anchoring ? anchor : sync;
  if (!selected[0] && !selected[1]) return false;
  bool ok = true;
  {
    std::lock_guard<std::mutex> lock(sdk_mutex_);
    if (!OnClearSet()) return true;  // Busy: revalidate each arm next tick.
    for (size_t s = 0; s < drag_.size() && ok; ++s) {
      if (!selected[s]) continue;
      if (anchoring) {
        double q[7];
        std::copy_n(dcss.m_Out[s].m_FB_Joint_Pos, 7, q);
        ok = s == 0 ? OnSetJointCmdPos_A(q) : OnSetJointCmdPos_B(q);
      } else {
        ok = set_drag_mode(s, drag_[s].desired);
      }
    }
    ok = ok && OnSetSend();
  }
  if (!ok) {
    drag_last_error_ = anchoring ? "退出拖拽锚定失败" : "拖拽模式切换失败";
    block_control(drag_last_error_.c_str(), true);
    return true;
  }
  for (size_t s = 0; s < drag_.size(); ++s) {
    if (!selected[s]) continue;
    auto& arm = drag_[s];
    if (anchoring) {
      arm.anchor_pending = false;
    } else {
      if (arm.enter_sent && arm.desired == 0) arm.anchor_pending = true;
      arm.enter_sent = arm.desired != 0;
      arm.retry_after = now + std::chrono::milliseconds(50);
    }
  }
  if (anchoring) invalidate_drag_targets();
  return true;
}

void HcTjMarvinBridgeNode::clear_errors_callback(const std_msgs::msg::String::SharedPtr msg) {
  auto finish_clear = [&](bool ok, const std::string& message) {
    ++clear_err_seq_;
    clear_err_last_ok_ = ok;
    clear_err_last_msg_ = message;
    if (ok) {
      RCLCPP_INFO(this->get_logger(), "机械臂清错完成: %s", message.c_str());
    } else {
      RCLCPP_WARN(this->get_logger(), "机械臂清错未完成: %s", message.c_str());
    }
    publish_drag_status(true);
  };

  if (!connect_arms_) {
    return finish_clear(false, "双臂连接已关闭，无法执行机械臂清错");
  }
  if (homing_) {
    return finish_clear(false, "回零过程中禁止清错");
  }

  std::string side = "both";
  const std::string raw = msg ? msg->data : "";
  if (!raw.empty()) {
    const auto req = nlohmann::json::parse(raw, nullptr, false);
    if (!req.is_object()) {
      return finish_clear(false, "清错指令必须为 JSON 对象");
    }
    if (req.contains("side")) {
      if (!req["side"].is_string()) {
        return finish_clear(false, "side 必须为 left / right / both");
      }
      side = req["side"].get<std::string>();
      if (side != "both" && side != "left" && side != "right") {
        return finish_clear(false, "side 仅支持 left / right / both");
      }
    }
  }

  if (!robot_connected_ && !connect_robot()) {
    return finish_clear(false, "无法连接 Marvin 控制器，请检查网络与电源");
  }

  MarvinFeedback fb{};
  {
    std::lock_guard<std::mutex> lock(sdk_mutex_);
    if (!OnGetBuf(&fb.state)) {
      return finish_clear(false, "无法读取 Marvin DCSS 实时状态");
    }
  }
  update_arm_diag_snapshot(fb);
  observe_drag_feedback(fb);

  const bool do_left = (side == "both" || side == "left");
  const bool do_right = (side == "both" || side == "right");
  const char* labels[2] = {"左臂", "右臂"};
  for (size_t s = 0; s < 2; ++s) {
    if (!(s == 0 ? do_left : do_right)) continue;
    if (!arm_stationary(fb.state, s)) {
      return finish_clear(false, std::string(labels[s]) + "仍在运动或速度无效，禁止清错");
    }
    if (drag_[s].tip) {
      return finish_clear(false, std::string("请先松开") + labels[s] + "末端物理按钮");
    }
  }

  for (size_t s = 0; s < 2; ++s) {
    if (!(s == 0 ? do_left : do_right)) continue;
    drag_[s].desired = 0;
    drag_[s].enter_sent = false;
    drag_[s].anchor_pending = false;
  }

  {
    std::lock_guard<std::mutex> lock(sdk_mutex_);
    const bool exit_l = do_left && fb.state.m_In[0].m_DragSpType != 0;
    const bool exit_r = do_right && fb.state.m_In[1].m_DragSpType != 0;
    if (exit_l || exit_r) {
      if (!OnClearSet()) return finish_clear(false, "退出拖拽状态忙碌，请重试");
      if (exit_l) set_drag_mode(0, 0);
      if (exit_r) set_drag_mode(1, 0);
      if (!OnSetSend()) return finish_clear(false, "退出拖拽发送失败");
      bridge_sleep_ms(50);
    }

    if (!OnClearSet()) return finish_clear(false, "下伺服清错指令暂存失败，请重试");
    if (do_left) OnSetTargetState_A(0);
    if (do_right) OnSetTargetState_B(0);
    if (!OnSetSend()) return finish_clear(false, "下伺服切换指令发送失败");
    bridge_sleep_ms(200);

    if (!OnClearSet()) return finish_clear(false, "清错指令暂存失败，请重试");
    if (do_left) (void)OnClearErr_A();
    if (do_right) (void)OnClearErr_B();
    if (!OnSetSend()) return finish_clear(false, "清错指令发送失败");
    bridge_sleep_ms(250);

    if (OnGetBuf(&fb.state)) {
      update_arm_diag_snapshot(fb);
    }
  }

  for (size_t s = 0; s < 2; ++s) {
    const auto& st = fb.state.m_State[s];
    const bool targeted = (s == 0 ? do_left : do_right);
    if ((targeted && (st.m_ERRCode != 0 || st.m_CurState == 100)) ||
        (!targeted && st.m_ERRCode == ARM_ERR_Emcy)) {
      const std::string detail = format_arm_error_label(
          static_cast<int>(st.m_ERRCode), static_cast<int>(st.m_CurState), arm_diag_[s].servo_errs);
      if (st.m_ERRCode == ARM_ERR_Emcy) {
        return finish_clear(
            false, std::string("清错未完成：") + labels[s] + "仍报 " + detail + "，请先确认实体急停已松开");
      }
      return finish_clear(false, std::string("清错未完成：") + labels[s] + "仍报 " + detail);
    }
  }

  if ((left_arm_control_enabled_ || right_arm_control_enabled_) &&
      !arm_status_ok(fb.state, left_arm_control_enabled_, right_arm_control_enabled_, hw_control_mode_, true)) {
    {
      std::lock_guard<std::mutex> lock(sdk_mutex_);
      if (!OnClearSet()) return finish_clear(false, "重新锚定位置失败，请重试");
      for (size_t s = 0; s < 2; ++s) {
        if (!(s == 0 ? left_arm_control_enabled_ : right_arm_control_enabled_)) continue;
        double q[7];
        std::copy_n(fb.state.m_Out[s].m_FB_Joint_Pos, 7, q);
        if (s == 0) OnSetJointCmdPos_A(q);
        else OnSetJointCmdPos_B(q);
      }
      OnSetSend();
      bridge_sleep_ms(20);
    }

    if (!setup_control_mode() || !verify_control_mode()) {
      std::lock_guard<std::mutex> lock(sdk_mutex_);
      if (OnGetBuf(&fb.state)) update_arm_diag_snapshot(fb);
      return finish_clear(false, "错误码已清除，但重新进入控制模式验证未通过");
    }

    std::lock_guard<std::mutex> lock(sdk_mutex_);
    if (OnGetBuf(&fb.state)) {
      update_arm_diag_snapshot(fb);
      if (OnClearSet()) {
        for (size_t s = 0; s < 2; ++s) {
          if (!(s == 0 ? left_arm_control_enabled_ : right_arm_control_enabled_)) continue;
          double q[7];
          std::copy_n(fb.state.m_Out[s].m_FB_Joint_Pos, 7, q);
          if (s == 0) OnSetJointCmdPos_A(q);
          else OnSetJointCmdPos_B(q);
        }
        OnSetSend();
      }
    }
    if (!arm_status_ok(fb.state, left_arm_control_enabled_, right_arm_control_enabled_, hw_control_mode_, true)) {
      return finish_clear(false, "错误码已清除，但重新进入控制模式验证未通过");
    }
  }

  home_failed_ = false;
  invalidate_drag_targets();
  observe_drag_feedback(fb);
  return finish_clear(true, "机械臂错误已清除并恢复就绪模式");
}

void HcTjMarvinBridgeNode::publish_drag_status(bool force) {
  if (!drag_status_pub_ || (++drag_status_tick_counter_ % 5 != 0 && !force)) return;
  const bool impedance = (hw_control_mode_ == "impedance");
  const int expected_state = impedance ? ARM_STATE_TORQ : ARM_STATE_POSITION;
  auto side = [&](size_t s) {
    const auto& arm = drag_[s];
    const auto& diag = arm_diag_[s];
    const bool controlled = (s == 0 ? left_arm_control_enabled_ : right_arm_control_enabled_);
    const bool has_err = !robot_connected_ || !diag.valid || diag.err_code != 0 || diag.cur_state == 100;
    const bool mode_ok = robot_connected_ && diag.valid && diag.err_code == 0 && diag.cur_state != 100 &&
                         (!controlled || (diag.cur_state == expected_state &&
                                          (!impedance || diag.imp_type == ARM_IMP_JOINT)));
    return nlohmann::json{
        {"control_enabled", controlled},
        {"drag_enabled", arm_drag_active(s)},
        {"desired_drag_type", arm.desired},
        {"sdk_drag_type", arm.sdk_mode},
        {"tip_button_pressed", arm.tip},
        {"stationary", arm.stationary},
        {"anchor_pending", arm.anchor_pending},
        {"cur_state", diag.valid ? diag.cur_state : -1},
        {"state_label", diag.valid ? arm_state_label(diag.cur_state) : "未连接"},
        {"err_code", diag.err_code},
        {"err_label", diag.valid ? format_arm_error_label(diag.err_code, diag.cur_state, diag.servo_errs) : "未连接"},
        {"imp_type", diag.imp_type},
        {"has_error", has_err},
        {"mode_ok", mode_ok},
        {"servo_errs", diag.servo_errs}};
  };
  const auto left_json = side(0);
  const auto right_json = side(1);
  const bool any_fault = connect_arms_ && (
      !robot_connected_ ||
      left_json["has_error"].get<bool>() ||
      right_json["has_error"].get<bool>() ||
      (left_arm_control_enabled_ && !left_json["mode_ok"].get<bool>()) ||
      (right_arm_control_enabled_ && !right_json["mode_ok"].get<bool>()));
  const nlohmann::json payload = {
      {"supported", connect_arms_ && hw_control_mode_ == "impedance"},
      {"robot_connected", robot_connected_},
      {"hw_control_mode", hw_control_mode_},
      {"waist_enabled", waist_cfg_.enabled},
      {"waist_control_enabled", waist_control_enabled_},
      {"any_fault", any_fault},
      {"left", left_json},
      {"right", right_json},
      {"last_error", drag_last_error_},
      {"clear_seq", clear_err_seq_},
      {"clear_ok", clear_err_last_ok_},
      {"clear_message", clear_err_last_msg_}};
  std_msgs::msg::String out;
  out.data = payload.dump();
  drag_status_pub_->publish(out);
}

}  // namespace hc_tj_marvin_bridge
