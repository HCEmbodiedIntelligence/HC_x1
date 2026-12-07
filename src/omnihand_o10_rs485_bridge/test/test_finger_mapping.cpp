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

  // 10 physical finger joints + gripper_bin validation and continuous mapping
  {
    const auto r_range = omnihand_o10_rs485_bridge::rightFingerRange();
    const auto l_range = omnihand_o10_rs485_bridge::leftFingerRange();

    std::vector<std::string> r_names = {
        "R_thumb_roll_joint",  "R_thumb_abad_joint",  "R_thumb_mcp_joint",
        "R_index_abad_joint",  "R_index_pip_joint",   "R_middle_pip_joint",
        "R_ring_abad_joint",   "R_ring_pip_joint",    "R_pinky_abad_joint",
        "R_pinky_pip_joint",   "gripper_bin"};
    std::vector<double> r_open = {
        0.46475, -1.642, 0.0, -0.08708984375, 0.0,
        0.0,     0.13,   0.0, 0.13,           0.0, 0.0};
    std::vector<double> r_mid = {
        0.46475, -1.642, 0.5, -0.08708984375, 1.25,
        1.25,    0.09,   1.25, 0.09,          1.25, 0.0};
    std::vector<double> r_closed = {
        0.46475, -1.642, 1.0, -0.08708984375, 2.5,
        2.5,     0.05,   2.5, 0.05,           2.5, 1.0};

    std::vector<double> right_dirs;
    assert(omnihand_o10_rs485_bridge::updateFingerDirectionsFromJointState(
        r_range, r_names, r_open, right_dirs));
    assert(right_dirs.size() == 10 && right_dirs[2] == 4096.0);

    // Intermediate continuous finger positions work regardless of gripper_bin=0/1.
    assert(omnihand_o10_rs485_bridge::updateFingerDirectionsFromJointState(
        r_range, r_names, r_mid, right_dirs));
    assert(std::abs(right_dirs[2] - 2048.0) < 1e-9);
    assert(std::abs(right_dirs[4] - 2048.0) < 1e-9);

    // Changing gripper_bin alone preserves identical motor targets for identical finger rad.
    auto r_mid_bin1 = r_mid;
    r_mid_bin1.back() = 1.0;
    std::vector<double> right_dirs_bin1;
    assert(omnihand_o10_rs485_bridge::updateFingerDirectionsFromJointState(
        r_range, r_names, r_mid_bin1, right_dirs_bin1));
    assert(right_dirs_bin1 == right_dirs);

    assert(omnihand_o10_rs485_bridge::updateFingerDirectionsFromJointState(
        r_range, r_names, r_closed, right_dirs));
    assert(right_dirs[2] == 0.0 && right_dirs[6] == 0.0);

    // Left hand 10 joints + gripper_bin.
    std::vector<std::string> l_names = {
        "L_thumb_roll_joint",  "L_thumb_abad_joint",  "L_thumb_mcp_joint",
        "L_index_abad_joint",  "L_index_pip_joint",   "L_middle_pip_joint",
        "L_ring_abad_joint",   "L_ring_pip_joint",    "L_pinky_abad_joint",
        "L_pinky_pip_joint",   "gripper_bin"};
    std::vector<double> l_closed = {
        -1.121, 1.642, -1.0, 0.13, 2.5, 2.5, -0.05, 2.5, 0.05, 2.5, 1.0};
    std::vector<double> left_dirs;
    assert(omnihand_o10_rs485_bridge::updateFingerDirectionsFromJointState(
        l_range, l_names, l_closed, left_dirs));
    assert(left_dirs.size() == 10 && left_dirs[0] == 800.0 && left_dirs[6] == 4096.0);

    // Also accepts 16+ joint messages when physical joints are present.
    const auto r_names16 = rightJointNames16();
    assert(omnihand_o10_rs485_bridge::updateFingerDirectionsFromJointState(
        r_range, r_names16, std::vector<double>(r_names16.size(), 0.2), right_dirs));

    // Reject gripper-only payload lacking physical finger joints without altering state.
    const auto saved_right = right_dirs;
    assert(!omnihand_o10_rs485_bridge::updateFingerDirectionsFromJointState(
        r_range, {"gripper", "gripper_bin"}, {0.5, 1.0}, right_dirs));
    assert(right_dirs == saved_right);

    // Reject duplicate names, NaN, invalid gripper_bin, or mismatched array lengths.
    assert(!omnihand_o10_rs485_bridge::updateFingerDirectionsFromJointState(
        r_range, {"R_thumb_mcp_joint", "R_thumb_mcp_joint"}, {0.0, 1.0}, right_dirs));
    assert(!omnihand_o10_rs485_bridge::updateFingerDirectionsFromJointState(
        r_range, {"R_thumb_mcp_joint"}, {std::numeric_limits<double>::quiet_NaN()}, right_dirs));
    assert(!omnihand_o10_rs485_bridge::updateFingerDirectionsFromJointState(
        r_range, {"R_thumb_mcp_joint", "gripper_bin"}, {0.5, 0.5}, right_dirs));
    assert(!omnihand_o10_rs485_bridge::updateFingerDirectionsFromJointState(
        r_range, r_names, {0.0}, right_dirs));
    assert(right_dirs == saved_right);

    printMotorArray("  右手 fingers(closed)+gripper_bin=1:", right_dirs);
    printMotorArray("  左手 fingers(closed)+gripper_bin=1:", left_dirs);
  }

  return 0;
}
