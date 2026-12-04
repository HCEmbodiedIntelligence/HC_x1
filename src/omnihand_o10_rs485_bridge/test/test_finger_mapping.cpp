#include "omnihand_o10_rs485_bridge/hand_config.hpp"

#include <array>
#include <cassert>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

namespace {

constexpr std::array<const char *, 10> kMotorLabels = {
    "thumb_roll",  "thumb_abad",  "thumb_mcp",  "index_abad",  "index_pip",
    "middle_pip",  "ring_abad",   "ring_pip",   "pinky_abad",  "pinky_pip",
};

std::vector<std::string> rightJointNames16() {
  return {"R_thumb_roll_joint",  "R_thumb_abad_joint",  "R_thumb_mcp_joint",
          "R_thumb_pip_joint",   "R_thumb_dip_joint",   "R_index_abad_joint",
          "R_index_mcp_joint",   "R_index_pip_joint",   "R_index_dip_joint",
          "R_middle_mcp_joint",  "R_middle_pip_joint",  "R_middle_dip_joint",
          "R_ring_abad_joint",   "R_ring_pip_joint",    "R_ring_dip_joint",
          "R_pinky_abad_joint",  "R_pinky_pip_joint",   "R_pinky_dip_joint"};
}

std::vector<std::string> leftJointNames16() {
  return {"L_thumb_roll_joint",  "L_thumb_abad_joint",  "L_thumb_mcp_joint",
          "L_thumb_pip_joint",   "L_thumb_dip_joint",   "L_index_abad_joint",
          "L_index_mcp_joint",   "L_index_pip_joint",   "L_index_dip_joint",
          "L_middle_mcp_joint",  "L_middle_pip_joint",  "L_middle_dip_joint",
          "L_ring_abad_joint",   "L_ring_pip_joint",    "L_ring_dip_joint",
          "L_pinky_abad_joint",  "L_pinky_pip_joint",   "L_pinky_dip_joint"};
}

void printMotorArray(const char *title, const std::vector<double> &dirs) {
  std::cout << title << '\n';
  if (dirs.size() != 10) {
    std::cout << "  (无效: 期望 10 轴, 实际 " << dirs.size() << ")\n";
    return;
  }
  const auto motor = omnihand_o10_rs485_bridge::fingerDirectionsToMotorPos(dirs);
  for (size_t i = 0; i < 10; ++i) {
    std::cout << "  [" << i << "] " << std::setw(11) << kMotorLabels[i] << "  motor="
              << motor[i] << "  (mapped=" << std::fixed << std::setprecision(1) << dirs[i]
              << ")\n";
  }
}

}  // namespace

int main() {
  const auto vr_open = omnihand_o10_rs485_bridge::interpolateVrMotorPos(0.0);
  const auto vr_fist = omnihand_o10_rs485_bridge::interpolateVrMotorPos(1.0);
  const auto vr_half = omnihand_o10_rs485_bridge::interpolateVrMotorPos(0.5);
  assert(vr_open.size() == 10 && vr_fist.size() == 10 && vr_half.size() == 10);
  assert(vr_open[2] == 4096.0 && vr_fist[2] == 66.0 && vr_half[2] == 2081.0);
  assert(omnihand_o10_rs485_bridge::normalizeVrTrigger(
             0.5, false, 0.0, 1.0, 0.0) == 0.5);
  assert(omnihand_o10_rs485_bridge::normalizeVrTrigger(
             0.0, true, 0.0, 1.0, 0.02) == 1.0);
  assert(std::abs(omnihand_o10_rs485_bridge::advanceVrClosure(
                      0.0, 1.0, 0.1, 0.5, 0.5) -
                  0.2) < 1e-9);

  // Freshness gating and conversion validation for /observation/hands/joint_states
  {
    omnihand_o10_rs485_bridge::HandFeedbackState right_fb;
    omnihand_o10_rs485_bridge::HandFeedbackState left_fb;
    assert(!omnihand_o10_rs485_bridge::canPublishHandJointState(
        false, right_fb, false, left_fb));
    assert(!omnihand_o10_rs485_bridge::canPublishHandJointState(
        true, right_fb, true, left_fb));
    assert(!omnihand_o10_rs485_bridge::recordMotorPositionFeedback(
        right_fb, std::vector<int16_t>(9, 1000)));
    assert(right_fb.feedback_count == 0);
    assert(omnihand_o10_rs485_bridge::recordMotorPositionFeedback(
        right_fb, std::vector<int16_t>(10, 1000)));
    assert(!omnihand_o10_rs485_bridge::canPublishHandJointState(
        true, right_fb, true, left_fb));
    assert(omnihand_o10_rs485_bridge::canPublishHandJointState(
        true, right_fb, false, left_fb));
    assert(omnihand_o10_rs485_bridge::recordMotorPositionFeedback(
        left_fb, std::vector<int16_t>(10, 2000)));
    assert(omnihand_o10_rs485_bridge::canPublishHandJointState(
        true, right_fb, true, left_fb));
    right_fb.published_feedback_count = right_fb.feedback_count;
    left_fb.published_feedback_count = left_fb.feedback_count;
    assert(!omnihand_o10_rs485_bridge::canPublishHandJointState(
        true, right_fb, true, left_fb));
    assert(omnihand_o10_rs485_bridge::recordMotorPositionFeedback(
        right_fb, std::vector<int16_t>(10, 1100)));
    assert(!omnihand_o10_rs485_bridge::canPublishHandJointState(
        true, right_fb, true, left_fb));
    assert(omnihand_o10_rs485_bridge::recordMotorPositionFeedback(
        left_fb, std::vector<int16_t>(10, 2100)));
    assert(omnihand_o10_rs485_bridge::canPublishHandJointState(
        true, right_fb, true, left_fb));

    assert(omnihand_o10_rs485_bridge::isCompleteFiniteJointPositions(
        std::vector<double>(10, 0.25)));
    assert(!omnihand_o10_rs485_bridge::isCompleteFiniteJointPositions(
        std::vector<double>(9, 0.25)));
    std::vector<double> with_nan(10, 0.25);
    with_nan[4] = std::numeric_limits<double>::quiet_NaN();
    assert(!omnihand_o10_rs485_bridge::isCompleteFiniteJointPositions(with_nan));
  }

  // Gripper / gripper_bin command validation and mapping
  {
    std::vector<double> right_dirs;
    std::vector<double> left_dirs;
    assert(omnihand_o10_rs485_bridge::updateFingerDirectionsFromGripperJointState(
        false, {"gripper", "gripper_bin"}, {0.0, 0.0}, true, right_dirs));
    assert(right_dirs.size() == 10 && right_dirs[2] == 4096.0);
    assert(omnihand_o10_rs485_bridge::updateFingerDirectionsFromGripperJointState(
        false, {"gripper", "gripper_bin"}, {1.0, 1.0}, true, right_dirs));
    assert(right_dirs.size() == 10 && right_dirs[2] == 66.0);

    // Binary mode follows gripper_bin (0.4 with bin=0 stays open); continuous follows gripper.
    assert(omnihand_o10_rs485_bridge::updateFingerDirectionsFromGripperJointState(
        false, {"gripper", "gripper_bin"}, {0.4, 0.0}, true, right_dirs));
    assert(right_dirs[2] == 4096.0);
    assert(omnihand_o10_rs485_bridge::updateFingerDirectionsFromGripperJointState(
        false, {"gripper", "gripper_bin"}, {0.5, 0.0}, false, right_dirs));
    assert(std::abs(right_dirs[2] - 2081.0) < 1e-9);

    // Left hand uses left calibrated endpoints.
    assert(omnihand_o10_rs485_bridge::updateFingerDirectionsFromGripperJointState(
        true, {"gripper", "gripper_bin"}, {0.0, 0.0}, true, left_dirs));
    assert(left_dirs[0] == 4096.0 && left_dirs[6] == 0.0);
    assert(omnihand_o10_rs485_bridge::updateFingerDirectionsFromGripperJointState(
        true, {"gripper", "gripper_bin"}, {1.0, 1.0}, true, left_dirs));
    assert(left_dirs[0] == 800.0 && left_dirs[6] == 4096.0);

    // Reject legacy 10-finger / 16-finger commands without altering existing state.
    const auto saved_right = right_dirs;
    const auto r_names = rightJointNames16();
    const auto l_names = leftJointNames16();
    assert(!omnihand_o10_rs485_bridge::updateFingerDirectionsFromGripperJointState(
        false, r_names, std::vector<double>(r_names.size(), 0.0), true, right_dirs));
    assert(right_dirs == saved_right);
    assert(!omnihand_o10_rs485_bridge::updateFingerDirectionsFromGripperJointState(
        true, l_names, std::vector<double>(l_names.size(), 0.0), true, left_dirs));

    // Reject duplicate names, NaN, out-of-range gripper, non-binary gripper_bin, unknown joints.
    assert(!omnihand_o10_rs485_bridge::updateFingerDirectionsFromGripperJointState(
        false, {"gripper", "gripper"}, {0.0, 1.0}, true, right_dirs));
    assert(!omnihand_o10_rs485_bridge::updateFingerDirectionsFromGripperJointState(
        false, {"gripper", "gripper_bin"},
        {std::numeric_limits<double>::quiet_NaN(), 0.0}, true, right_dirs));
    assert(!omnihand_o10_rs485_bridge::updateFingerDirectionsFromGripperJointState(
        false, {"gripper", "gripper_bin"}, {1.5, 1.0}, true, right_dirs));
    assert(!omnihand_o10_rs485_bridge::updateFingerDirectionsFromGripperJointState(
        false, {"gripper", "gripper_bin"}, {0.5, 0.5}, true, right_dirs));
    assert(!omnihand_o10_rs485_bridge::updateFingerDirectionsFromGripperJointState(
        false, {"gripper", "gripper_bin", "R_ban"}, {0.0, 0.0, 0.0}, true, right_dirs));
    assert(right_dirs == saved_right);

    printMotorArray("  右手 gripper=1:", right_dirs);
    printMotorArray("  左手 gripper=1:", left_dirs);
  }

  return 0;
}
