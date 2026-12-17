#include "hc_tj_marvin_bridge_cpp/hc_tj_marvin_bridge_node.hpp"

#include <algorithm>
#include <cmath>

#include "MarvinSDK.h"

namespace hc_tj_marvin_bridge {

void HcTjMarvinBridgeNode::reset_service_callback(
    const std_srvs::srv::Trigger::Request::SharedPtr /*request*/,
    std_srvs::srv::Trigger::Response::SharedPtr response) {
  // 回零独占控制。普通输出必须已经显式关闭；回零产生的 ready=false
  // 会使中间件继续发送 enabled=false，这些重复的关闭不构成新的回零授权。
  if (arm_drag_active(0) || arm_drag_active(1)) {
    response->success = false;
    response->message = "禁止回零：请先退出双臂拖拽模式后再回零";
    return;
  }
  if (enabled_ || !disable_seen_ || stopped_ || homing_ || !feedback_live() ||
      (!left_arm_control_enabled_ && !right_arm_control_enabled_ && !waist_control_enabled_) ||
      (waist_control_enabled_ && waist_cfg_.rest_j_pos_deg.empty())) {
    response->success = false;
    response->message = "禁止回零：请检查使能、急停、反馈、控制开关或正在进行的回零";
    return;
  }
  clear_smoother_stream();
  homing_ = true;
  home_started_ = false;
  publish_hardware_ready(false);
  response->success = true;
  response->message = "已接受独占回零请求，完成以硬件就绪为准";
}

void HcTjMarvinBridgeNode::step_home(
    const std::array<std::array<double, 7>, 2>& arms, const std::vector<double>& waist) {
  if (!feedback_live() || stopped_ || !rclcpp::ok()) {
    block_control("回零反馈丢失或停机", true);
    return;
  }
  const auto now = Clock::now();
  const bool control[2] = {left_arm_control_enabled_, right_arm_control_enabled_};
  const auto step = std::chrono::milliseconds(reset_interpolation_ms_);
  if (!home_started_) {
    home_start_ = now;
    next_step_ = now;
    start_deg_ = arms;
    double travel = 0.;
    for (int a = 0; a < 2; ++a) {
      if (!control[a]) continue;
      for (size_t j = 0; j < 7; ++j) {
        home_deg_[a][j] = (a == 0 ? left_cfg_ : right_cfg_).rest_j_pos[j] * kRad2Deg;
        travel = std::max(travel, std::abs(home_deg_[a][j] - arms[a][j]));
      }
    }
    home_step_ = 0;
    // 保留各机型的最小插值步数，并按配置的关节回零速度上限计算所需步数。
    home_steps_ = (control[0] || control[1])
        ? std::max(reset_interpolation_steps_, static_cast<int>(
              std::ceil(travel * 1000. / (arm_home_velocity_deg_s_ * reset_interpolation_ms_))))
        : 0;
    waist_done_ = !waist_control_enabled_;
    home_started_ = true;
    RCLCPP_INFO(this->get_logger(), "开始显式回零，双臂插值 %d 步 (限速 %.1f deg/s)",
                home_steps_, arm_home_velocity_deg_s_);
  }
  if (waist_control_enabled_) {
    bool reached = true;
    for (size_t i = 0; i < waist.size(); ++i) {
      if (std::abs(waist[i] * kRad2Deg - waist_cfg_.rest_j_pos_deg[i]) >
          waist_cfg_.home_tolerance_deg) reached = false;
    }
    if (!reached && (waist_done_ ||
        std::chrono::duration<double>(now - home_start_).count() >= waist_cfg_.home_timeout_sec)) {
      block_control("腰部回零超时或偏离目标", true);
      return;
    }
    if (reached) {
      if (!waist_done_) cancel_waist();
      waist_done_ = true;
    } else {
      set_waist_target(waist_cfg_.rest_j_pos_deg);
    }
  }
  const auto grace = step >= std::chrono::milliseconds(5)
                         ? std::chrono::milliseconds(1)
                         : std::chrono::milliseconds(0);
  if (home_step_ < home_steps_) {
    if (now + grace < next_step_) return;
    auto cmd = start_deg_;
    const double fraction = static_cast<double>(home_step_ + 1) / home_steps_;
    for (int a = 0; a < 2; ++a) {
      for (size_t j = 0; j < 7; ++j) {
        cmd[a][j] += fraction * (home_deg_[a][j] - start_deg_[a][j]);
      }
    }
    if (!OnClearSet()) return;  // 上一包仍在发送，不能修改在途数据
    if ((control[0] && !OnSetJointCmdPos_A(cmd[0].data())) ||
        (control[1] && !OnSetJointCmdPos_B(cmd[1].data())) || !OnSetSend()) {
      block_control("回零写入失败", true);
      return;
    }
    ++home_step_;
    next_step_ = (now - next_step_ > step) ? (now + step) : (next_step_ + step);
    arm_deadline_ = now + std::chrono::seconds(2);
    return;  // 等下一拍实测反馈，不以写入成功作为到位
  }
  double max_err[2] = {0.0, 0.0};
  size_t worst_joint[2] = {0, 0};
  for (int a = 0; a < 2; ++a) {
    if (!control[a]) continue;
    for (size_t j = 0; j < 7; ++j) {
      const double err = std::abs(arms[a][j] - home_deg_[a][j]);
      if (err > max_err[a]) {
        max_err[a] = err;
        worst_joint[a] = j + 1;
      }
    }
    if (max_err[a] > arm_home_tolerance_deg_) {
      if (now >= arm_deadline_) {
        RCLCPP_ERROR(this->get_logger(),
                     "机械臂回零未到位: %s J%zu 偏差 %.2f° > 容差 %.2f°",
                     a == 0 ? "左臂(A)" : "右臂(B)", worst_joint[a],
                     max_err[a], arm_home_tolerance_deg_);
        block_control("机械臂回零未到位", true);
      }
      return;
    }
  }
  if (!waist_done_ || waist_stop_pending_.load()) return;
  homing_ = false;
  home_failed_ = false;
  RCLCPP_INFO(this->get_logger(),
              "回零到位: 左臂 max_err=%.2f° (J%zu), 右臂 max_err=%.2f° (J%zu), 容差 %.2f°",
              max_err[0], worst_joint[0], max_err[1], worst_joint[1], arm_home_tolerance_deg_);
  RCLCPP_INFO(this->get_logger(), "回零完成");
}

}  // namespace hc_tj_marvin_bridge
