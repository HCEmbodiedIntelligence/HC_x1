#include "hc_tj_marvin_bridge_cpp/hc_tj_marvin_bridge_node.hpp"

#include <algorithm>
#include <cmath>

#include "marvin_feedback.hpp"

namespace hc_tj_marvin_bridge {

bool HcTjMarvinBridgeNode::control_authorized() const {
  return enabled_ && hardware_ready_.load() && !stopped_ && !homing_ && !home_failed_;
}

void HcTjMarvinBridgeNode::clear_smoother_stream() {
  smoother_target_names_.clear();
  smoother_target_positions_.clear();
  smoother_active_ = false;
  smoother_holding_gap_ = false;
  smoother_.clear();
  cancel_waist();
}

void HcTjMarvinBridgeNode::ingest_smoothed_target(
    const sensor_msgs::msg::JointState::SharedPtr& msg) {
  if (!control_authorized()) {
    return;
  }
  if (!feedback_live()) {
    block_control("下发前反馈过期", true);
    return;
  }
  if (smoother_cfg_.max_input_publishers > 0 &&
      this->count_publishers(joint_cmd_topic_) >
          static_cast<size_t>(smoother_cfg_.max_input_publishers)) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                         "检测到 %s 存在多个上游指令发布者 (%zu > %d)，拒绝接收并清空平滑器",
                         joint_cmd_topic_.c_str(),
                         this->count_publishers(joint_cmd_topic_),
                         smoother_cfg_.max_input_publishers);
    clear_smoother_stream();
    return;
  }
  const int64_t stamp = rclcpp::Time(msg->header.stamp).nanoseconds();
  const int64_t now_ns = this->now().nanoseconds();
  if (stamp <= command_cutoff_ns_ || stamp <= smoother_last_target_stamp_ns_ ||
      stamp > now_ns + 50000000LL || now_ns - stamp > 250000000LL ||
      msg->name.empty() || msg->name.size() != msg->position.size()) {
    return;
  }

  std::vector<std::string> names;
  std::vector<double> positions;
  names.reserve(msg->name.size());
  positions.reserve(msg->position.size());
  std::unordered_set<std::string> seen;
  seen.reserve(msg->name.size());
  std::array<size_t, 2> arm_counts{};
  size_t waist_count = 0;

  const bool shadow_readonly_all =
      !left_arm_control_enabled_ && !right_arm_control_enabled_ && !waist_control_enabled_;

  for (size_t i = 0; i < msg->name.size(); ++i) {
    const auto& name = msg->name[i];
    const double val = msg->position[i];
    if (name.empty() || !seen.insert(name).second || std::isinf(val)) {
      clear_smoother_stream();
      return;
    }
    if (name == "R_ban" || name == "L_ban" ||
        name == "left_gripper_joint" || name == "right_gripper_joint" ||
        std::isnan(val)) {
      continue;
    }
    const auto arm_it = joint_name_map_.find(name);
    if (arm_it != joint_name_map_.end()) {
      const bool is_left = (arm_it->second.first == "left");
      const size_t side = is_left ? 0 : 1;
      ++arm_counts[side];
      if (shadow_readonly_all ||
          (is_left && left_arm_control_enabled_ && !arm_drag_active(0)) ||
          (!is_left && right_arm_control_enabled_ && !arm_drag_active(1))) {
        names.push_back(name);
        positions.push_back(val);
      }
      continue;
    }
    if (waist_joint_set_.count(name) > 0) {
      ++waist_count;
      if (shadow_readonly_all || waist_control_enabled_) {
        names.push_back(name);
        positions.push_back(val);
      }
      continue;
    }
    clear_smoother_stream();
    return;
  }

  if ((arm_counts[0] > 0 && arm_counts[0] != 7) ||
      (arm_counts[1] > 0 && arm_counts[1] != 7) ||
      (waist_count > 0 && waist_count != waist_cfg_.joints.size())) {
    clear_smoother_stream();
    return;
  }

  smoother_last_target_stamp_ns_ = stamp;
  if (names.empty()) {
    clear_smoother_stream();
    return;
  }
  smoother_.retain(names);
  smoother_target_names_ = std::move(names);
  smoother_target_positions_ = std::move(positions);
  smoother_last_input_time_ = Clock::now();
  smoother_holding_gap_ = false;
  if (waist_count == 0 || !waist_control_enabled_) {
    cancel_waist();
  }
}

void HcTjMarvinBridgeNode::step_command_smoother(
    const MarvinFeedback& feedback,
    const sensor_msgs::msg::JointState& measured_msg,
    Clock::time_point now) {
  const double nominal_dt = 1.0 / std::max(1.0, control_rate_hz_);
  double dt = nominal_dt;
  if (smoother_step_initialized_) {
    dt = std::clamp(std::chrono::duration<double>(now - smoother_last_step_time_).count(),
                    0.002, 0.03);
  }
  smoother_last_step_time_ = now;
  smoother_step_initialized_ = true;

  if (!control_authorized() || !feedback_live()) {
    if (!smoother_target_names_.empty() || !smoother_.empty()) {
      clear_smoother_stream();
    }
    return;
  }
  if (smoother_cfg_.max_input_publishers > 0 &&
      this->count_publishers(joint_cmd_topic_) >
          static_cast<size_t>(smoother_cfg_.max_input_publishers)) {
    clear_smoother_stream();
    return;
  }
  if (smoother_target_names_.empty()) {
    return;
  }

  const double age_sec =
      std::chrono::duration<double>(now - smoother_last_input_time_).count();
  const auto stream_state = command_stream_state(
      age_sec, smoother_cfg_.input_timeout, smoother_cfg_.input_stop_timeout);
  if (stream_state == CommandStreamState::kStop) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                         "关节指令流超时 (%.0f ms > %.0f ms)，停止平滑下发并清空状态",
                         age_sec * 1000.0, smoother_cfg_.input_stop_timeout * 1000.0);
    clear_smoother_stream();
    return;
  }
  if (stream_state == CommandStreamState::kHold && !smoother_holding_gap_) {
    if (!smoother_active_ || !smoother_.contains_all(smoother_target_names_)) {
      clear_smoother_stream();
      return;
    }
    smoother_.hold();
    smoother_holding_gap_ = true;
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                         "关节指令短暂间隙 (%.0f ms)，保持最近平滑输出",
                         age_sec * 1000.0);
  }

  smoother_measured_cache_.clear();
  const size_t measured_n = std::min(measured_msg.name.size(), measured_msg.position.size());
  for (size_t i = 0; i < measured_n; ++i) {
    if (std::isfinite(measured_msg.position[i])) {
      smoother_measured_cache_.emplace(measured_msg.name[i], measured_msg.position[i]);
    }
  }
  for (const auto& name : smoother_target_names_) {
    if (smoother_measured_cache_.find(name) == smoother_measured_cache_.end()) {
      clear_smoother_stream();
      return;
    }
  }

  std::vector<double> smoothed_positions;
  if (smoother_holding_gap_) {
    smoothed_positions.reserve(smoother_target_names_.size());
    const auto& pos_map = smoother_.positions();
    for (const auto& name : smoother_target_names_) {
      smoothed_positions.push_back(pos_map.at(name));
    }
  } else {
    if (!smoother_active_) {
      dt = std::min(dt, nominal_dt);
      smoother_.reset(smoother_target_names_, smoother_target_positions_,
                      &smoother_measured_cache_);
      smoother_active_ = true;
    } else {
      const auto divergent = smoother_.divergent_joints(
          smoother_target_names_, smoother_measured_cache_,
          smoother_cfg_.feedback_resync_threshold);
      if (!divergent.empty()) {
        RCLCPP_WARN_THROTTLE(
            this->get_logger(), *this->get_clock(), 1000,
            "检测到 %zu 个关节跟随滞后 > %.2f rad，保持连续轨迹不跳变",
            divergent.size(), smoother_cfg_.feedback_resync_threshold);
      }
    }
    auto [pos, _vel] = smoother_.step(
        smoother_target_names_, smoother_target_positions_, dt, &smoother_measured_cache_);
    smoothed_positions = std::move(pos);
  }

  if (!smoothed_positions.empty()) {
    dispatch_smoothed_targets(feedback, smoother_target_names_, smoothed_positions);
  }
}

void HcTjMarvinBridgeNode::dispatch_smoothed_targets(
    const MarvinFeedback& feedback,
    const std::vector<std::string>& names,
    const std::vector<double>& positions_rad) {
  std::array<std::array<double, 7>, 2> arm_targets_deg{};
  std::array<size_t, 2> arm_counts{};
  std::vector<double> waist_deg(waist_cfg_.joints.size(), 0.0);
  size_t waist_count = 0;

  for (size_t i = 0; i < names.size(); ++i) {
    const auto& name = names[i];
    const double deg = positions_rad[i] * kRad2Deg;
    if (!std::isfinite(deg)) {
      clear_smoother_stream();
      return;
    }
    const auto arm_it = joint_name_map_.find(name);
    if (arm_it != joint_name_map_.end()) {
      const size_t side = (arm_it->second.first == "left") ? 0 : 1;
      arm_targets_deg[side].at(arm_it->second.second) = deg;
      ++arm_counts[side];
    } else {
      const auto& wnames = waist_cfg_.joints;
      const auto wit = std::find(wnames.begin(), wnames.end(), name);
      if (wit != wnames.end()) {
        waist_deg[static_cast<size_t>(std::distance(wnames.begin(), wit))] = deg;
        ++waist_count;
      }
    }
  }

  const bool a = connect_arms_ && left_arm_control_enabled_ && !arm_drag_active(0) && arm_counts[0] == 7;
  const bool b = connect_arms_ && right_arm_control_enabled_ && !arm_drag_active(1) && arm_counts[1] == 7;
  if (!waist_control_enabled_ || waist_count != waist_deg.size()) {
    cancel_waist();
  }
  if (a || b) {
    if (!arm_status_ok(feedback.state, left_arm_control_enabled_, right_arm_control_enabled_,
                       hw_control_mode_)) {
      feedback_ok_ = false;
      block_control("机械臂下发前故障", true);
      return;
    }
    if (OnClearSet()) {
      if ((a && !OnSetJointCmdPos_A(arm_targets_deg[0].data())) ||
          (b && !OnSetJointCmdPos_B(arm_targets_deg[1].data())) || !OnSetSend()) {
        block_control("SDK 未接受关节指令", true);
        return;
      }
    }
  }
  if (waist_control_enabled_ && waist_count == waist_deg.size() && !waist_deg.empty()) {
    set_waist_target(std::move(waist_deg));
  }
}

void HcTjMarvinBridgeNode::joint_cmd_callback(const sensor_msgs::msg::JointState::SharedPtr msg) {
  if (smoother_cfg_.enabled) {
    ingest_smoothed_target(msg);
    return;
  }
  if (!control_authorized()) return;
  if (!feedback_live()) {
    block_control("下发前反馈过期", true);
    return;
  }
  const int64_t stamp = rclcpp::Time(msg->header.stamp).nanoseconds();
  const int64_t now = this->now().nanoseconds();
  if (stamp <= command_cutoff_ns_ || stamp > now || now - stamp >= 100000000 ||
      msg->name.empty() || msg->name.size() != msg->position.size()) {
    cancel_waist();
    return;
  }
  command_cutoff_ns_ = stamp;
  std::array<std::array<double, 7>, 2> targets{};
  std::array<size_t, 2> counts{};
  std::unordered_set<std::string> seen;
  std::vector<double> waist(waist_cfg_.joints.size());
  size_t waist_count = 0;
  for (size_t i = 0; i < msg->name.size(); ++i) {
    const auto& name = msg->name[i];
    const double deg = msg->position[i] * kRad2Deg;
    if (!seen.insert(name).second || !std::isfinite(deg)) {
      cancel_waist();
      return;
    }
    auto joint = joint_name_map_.find(name);
    if (joint != joint_name_map_.end()) {
      const size_t side = joint->second.first == "left" ? 0 : 1;
      targets[side].at(joint->second.second) = deg;
      ++counts[side];
    } else {
      const auto& names = waist_cfg_.joints;
      const auto it = std::find(names.begin(), names.end(), name);
      if (it == names.end()) { cancel_waist(); return; }
      waist[std::distance(names.begin(), it)] = deg;
      ++waist_count;
    }
  }
  // 不用上次目标补齐本帧。每侧机械臂及腰部仅整组接收。
  const bool request_left = left_arm_control_enabled_ && counts[0] == 7;
  const bool request_right = right_arm_control_enabled_ && counts[1] == 7;
  if (waist_count != waist.size()) cancel_waist();
  if (request_left || request_right) {
    MarvinFeedback feedback;
    if (!OnGetBuf(&feedback.state) ||
        !arm_status_ok(feedback.state, left_arm_control_enabled_, right_arm_control_enabled_,
                       hw_control_mode_)) {
      feedback_ok_ = false;
      block_control("机械臂下发前故障", true);
      return;
    }
    // 外部平滑器可能在两个反馈周期之间发布，必须依据本次 SDK 快照过滤拖拽侧。
    observe_drag_feedback(feedback);
    const bool a = request_left && !arm_drag_active(0);
    const bool b = request_right && !arm_drag_active(1);
    if (a || b) {
      if (!OnClearSet()) return;  // 上一包仍在发送，不能修改在途数据
      if ((a && !OnSetJointCmdPos_A(targets[0].data())) ||
          (b && !OnSetJointCmdPos_B(targets[1].data())) || !OnSetSend()) {
        block_control("SDK 未接受关节指令", true);
        return;
      }
    }
  }
  if (waist_control_enabled_ && waist_count == waist.size()) set_waist_target(std::move(waist));
}

}  // namespace hc_tj_marvin_bridge
