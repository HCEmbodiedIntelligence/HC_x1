#include "hc_tj_marvin_bridge_cpp/hc_tj_marvin_bridge_node.hpp"

#include <algorithm>
#include <cmath>
#include <nlohmann/json.hpp>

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

void HcTjMarvinBridgeNode::publish_drag_status(bool force) {
  if (!drag_status_pub_ || (++drag_status_tick_counter_ % 5 != 0 && !force)) return;
  auto side = [&](size_t s) {
    const auto& arm = drag_[s];
    return nlohmann::json{
        {"control_enabled", s == 0 ? left_arm_control_enabled_ : right_arm_control_enabled_},
        {"drag_enabled", arm_drag_active(s)},
        {"desired_drag_type", arm.desired},
        {"sdk_drag_type", arm.sdk_mode},
        {"tip_button_pressed", arm.tip},
        {"stationary", arm.stationary},
        {"anchor_pending", arm.anchor_pending}};
  };
  const nlohmann::json payload = {
      {"supported", connect_arms_ && hw_control_mode_ == "impedance"},
      {"left", side(0)}, {"right", side(1)}, {"last_error", drag_last_error_}};
  std_msgs::msg::String out;
  out.data = payload.dump();
  drag_status_pub_->publish(out);
}

}  // namespace hc_tj_marvin_bridge
