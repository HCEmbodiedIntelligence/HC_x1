#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace omnihand_o10_rs485_bridge {

struct FingerMapping {
  std::vector<std::string> joint_names;
  std::pair<double, double> input_range;
  std::pair<double, double> output_range;
};

/// 右手 init 张开位姿；左手前两个轴（thumb_roll / thumb_abad）镜像取反
inline const std::vector<int16_t> &rightOpenMotorPos() {
  static const std::vector<int16_t> kPos = {0, 0, 4096, 2000, 4096,
                                            4096, 2000, 4096, 2000, 4096};
  return kPos;
}

inline const std::vector<int16_t> &leftOpenMotorPos() {
  static const std::vector<int16_t> kPos = {4096, 4096, 4096, 2000, 4096,
                                            4096, 2000, 4096, 2000, 4096};
  return kPos;
}

inline const std::vector<int16_t> &openMotorPos(bool is_left) {
  return is_left ? leftOpenMotorPos() : rightOpenMotorPos();
}

inline const std::vector<int16_t> &graspMotorPos() {
  static const std::vector<int16_t> kPos(10, 1000);
  return kPos;
}

/// VR 中指（握把）扳机控制使用的两端位置。两只手均使用实机标定后的同一组电机值。
inline const std::vector<int16_t> &vrTriggerOpenMotorPos() {
  static const std::vector<int16_t> kPos = {
      3800, 4096, 4096, 1899, 4096, 4096, 4096, 4096, 0, 4096};
  return kPos;
}

inline const std::vector<int16_t> &vrTriggerFistMotorPos() {
  static const std::vector<int16_t> kPos = {
      3800, 4096, 66, 1899, 2300, 2300, 1932, 604, 2094, 408};
  return kPos;
}

inline double normalizeVrTrigger(double axis, bool digital_pressed,
                                 double axis_min, double axis_max,
                                 double deadzone) {
  double value = 0.0;
  const double span = axis_max - axis_min;
  if (std::isfinite(axis) && std::abs(span) > 1e-9) {
    value = std::clamp((axis - axis_min) / span, 0.0, 1.0);
  }
  deadzone = std::clamp(deadzone, 0.0, 0.99);
  if (value <= deadzone) {
    // 某些 VR 驱动只更新 uint8 trigger，axis 始终为 0。
    return digital_pressed ? 1.0 : 0.0;
  }
  return std::clamp((value - deadzone) / (1.0 - deadzone), 0.0, 1.0);
}

inline double advanceVrClosure(double current, double target, double dt,
                               double close_time, double open_time) {
  current = std::clamp(current, 0.0, 1.0);
  target = std::clamp(target, 0.0, 1.0);
  if (!std::isfinite(dt) || dt <= 0.0) {
    return current;
  }
  const double duration = target >= current ? close_time : open_time;
  if (!std::isfinite(duration) || duration <= 0.0) {
    return target;
  }
  const double step = dt / duration;
  if (target > current) {
    return std::min(target, current + step);
  }
  return std::max(target, current - step);
}

inline std::vector<double> interpolateVrMotorPos(double closure) {
  closure = std::clamp(closure, 0.0, 1.0);
  const auto &open = vrTriggerOpenMotorPos();
  const auto &fist = vrTriggerFistMotorPos();
  std::vector<double> positions;
  positions.reserve(open.size());
  for (size_t i = 0; i < open.size(); ++i) {
    positions.push_back(static_cast<double>(open[i]) +
                        closure * static_cast<double>(fist[i] - open[i]));
  }
  return positions;
}

inline std::vector<FingerMapping> rightFingerRange() {
  return {
      {{"R_thumb_roll_joint"}, {0.4, 1.121}, {4096, 800}},
      {{"R_thumb_abad_joint"}, {-1.642, 0.045}, {4096, 0}},
      {{"R_thumb_mcp_joint"}, {0.0, 1.0}, {4096, 0}},
      {{"R_index_abad_joint"}, {-0.13, -0.05}, {4096, 0}},
      {{"R_index_pip_joint"}, {0.0, 2.5}, {4096, 0}},
      {{"R_middle_pip_joint"}, {0.0, 2.5}, {4096, 0}},
      {{"R_ring_abad_joint"}, {0.05, 0.13}, {0, 4096}},
      {{"R_ring_pip_joint"}, {0.0, 2.5}, {4096, 0}},
      {{"R_pinky_abad_joint"}, {0.05, 0.13}, {4096, 0}},
      {{"R_pinky_pip_joint"}, {0.0, 2.5}, {4096, 0}},
  };
}

inline std::vector<FingerMapping> leftFingerRange() {
  return {
      {{"L_thumb_roll_joint"}, {-0.4, -1.121}, {4096, 800}},
      {{"L_thumb_abad_joint"}, {-0.045, 1.642}, {4096, 0}},
      {{"L_thumb_mcp_joint"}, {0.0, -1.0}, {4096, 0}},
      {{"L_index_abad_joint"}, {0.05, 0.13}, {4096, 0}},
      {{"L_index_pip_joint"}, {0.0, 2.5}, {4096, 0}},
      {{"L_middle_pip_joint"}, {0.0, 2.5}, {4096, 0}},
      {{"L_ring_abad_joint"}, {-0.13, -0.05}, {0, 4096}},
      {{"L_ring_pip_joint"}, {0.0, 2.5}, {4096, 0}},
      {{"L_pinky_abad_joint"}, {-0.13, 0.05}, {4096, 0}},
      {{"L_pinky_pip_joint"}, {0.0, 2.5}, {4096, 0}},
  };
}

/// 右手 gripper=0/1 标定电机位置（与实机标定一致）。
inline const std::vector<int16_t> &rightGripperOpenMotorPos() {
  static const std::vector<int16_t> kPos = {
      3800, 4096, 4096, 1899, 4096, 4096, 4096, 4096, 0, 4096};
  return kPos;
}

inline const std::vector<int16_t> &rightGripperClosedMotorPos() {
  static const std::vector<int16_t> kPos = {
      3800, 4096, 66, 1899, 2300, 2300, 1932, 604, 2094, 408};
  return kPos;
}

/// 左手 gripper=0/1 标定电机位置（由 leftFingerRange 与 X1 标定角度换算）。
inline const std::vector<int16_t> &leftGripperOpenMotorPos() {
  static const std::vector<int16_t> kPos = {
      4096, 4096, 4096, 4096, 4096, 4096, 0, 4096, 4096, 4096};
  return kPos;
}

inline const std::vector<int16_t> &leftGripperClosedMotorPos() {
  static const std::vector<int16_t> kPos = {
      800, 0, 0, 0, 0, 0, 4096, 0, 0, 0};
  return kPos;
}

inline std::vector<double> interpolateGripperMotorPos(bool is_left, double closure) {
  closure = std::clamp(closure, 0.0, 1.0);
  const auto &open = is_left ? leftGripperOpenMotorPos() : rightGripperOpenMotorPos();
  const auto &closed = is_left ? leftGripperClosedMotorPos() : rightGripperClosedMotorPos();
  std::vector<double> positions;
  positions.reserve(open.size());
  for (size_t i = 0; i < open.size(); ++i) {
    positions.push_back(static_cast<double>(open[i]) +
                        closure * static_cast<double>(closed[i] - open[i]));
  }
  return positions;
}

inline bool updateFingerDirectionsFromGripperJointState(
    bool is_left,
    const std::vector<std::string> &msg_names,
    const std::vector<double> &msg_positions,
    bool use_binary,
    std::vector<double> &finger_directions) {
  if (msg_names.empty() || msg_names.size() != msg_positions.size()) {
    return false;
  }

  bool seen_gripper = false;
  bool seen_gripper_bin = false;
  double gripper_val = 0.0;
  double gripper_bin_val = 0.0;

  for (size_t i = 0; i < msg_names.size(); ++i) {
    const std::string &name = msg_names[i];
    const double value = msg_positions[i];
    if (!std::isfinite(value)) {
      return false;
    }
    if (name == "gripper") {
      if (seen_gripper || value < -1e-6 || value > 1.0 + 1e-6) {
        return false;
      }
      seen_gripper = true;
      gripper_val = std::clamp(value, 0.0, 1.0);
    } else if (name == "gripper_bin") {
      if (seen_gripper_bin) {
        return false;
      }
      if (std::abs(value) <= 1e-6) {
        gripper_bin_val = 0.0;
      } else if (std::abs(value - 1.0) <= 1e-6) {
        gripper_bin_val = 1.0;
      } else {
        return false;
      }
      seen_gripper_bin = true;
    } else {
      return false;
    }
  }

  if (!seen_gripper && !seen_gripper_bin) {
    return false;
  }

  double closure = 0.0;
  if (use_binary) {
    closure = seen_gripper_bin ? gripper_bin_val : (gripper_val >= 0.5 ? 1.0 : 0.0);
  } else {
    closure = seen_gripper ? gripper_val : gripper_bin_val;
  }

  finger_directions = interpolateGripperMotorPos(is_left, closure);
  return true;
}

inline std::vector<int16_t> fingerDirectionsToMotorPos(
    const std::vector<double> &finger_directions) {
  std::vector<int16_t> positions;
  positions.reserve(finger_directions.size());
  for (const auto pos : finger_directions) {
    positions.push_back(static_cast<int16_t>(pos));
  }
  return positions;
}

struct HandFeedbackState {
  std::vector<int16_t> actual_motor_positions;
  uint64_t feedback_count{0};
  uint64_t published_feedback_count{0};
};

inline bool recordMotorPositionFeedback(HandFeedbackState &state,
                                        std::vector<int16_t> positions) {
  if (positions.size() != 10) {
    return false;
  }
  state.actual_motor_positions = std::move(positions);
  ++state.feedback_count;
  return true;
}

inline bool hasFreshMotorFeedback(bool enabled, const HandFeedbackState &state) {
  if (!enabled) {
    return true;
  }
  return state.actual_motor_positions.size() == 10 &&
         state.feedback_count > state.published_feedback_count;
}

inline bool canPublishHandJointState(bool right_enabled,
                                     const HandFeedbackState &right,
                                     bool left_enabled,
                                     const HandFeedbackState &left) {
  if (!right_enabled && !left_enabled) {
    return false;
  }
  return hasFreshMotorFeedback(right_enabled, right) &&
         hasFreshMotorFeedback(left_enabled, left);
}

inline bool isCompleteFiniteJointPositions(const std::vector<double> &positions) {
  if (positions.size() != 10) {
    return false;
  }
  for (double pos : positions) {
    if (!std::isfinite(pos)) {
      return false;
    }
  }
  return true;
}

}  // namespace omnihand_o10_rs485_bridge
