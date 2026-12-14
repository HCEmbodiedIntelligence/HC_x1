#include "omnihand_o10_rs485_bridge/omnihand_o10_rs485_bridge_node.hpp"

#include <iostream>
#include <limits>
#include <stdexcept>
#include <thread>

using namespace std::chrono_literals;
using namespace omnihand_o10_rs485_bridge;
using agilink::omnihand::HandType;
using agilink::omnihand::OmniHand2025;
using sensor_msgs::msg::JointState;

namespace {
constexpr auto kReady = "/status/hardware/ready";
constexpr auto kEnable = "/control/hardware/enabled";
constexpr auto kStop = "/control/emergency_stop";

void check(bool ok, const char *message) {
  if (!ok) throw std::runtime_error(message);
}

void flag(const std::string &topic, bool value) {
  using Bool = std_msgs::msg::Bool;
  auto &callbacks = rclcpp::Subscription<Bool>::callbacks;
  check(callbacks.count(topic), "missing safety subscription");
  callbacks.at(topic)(std::make_shared<Bool>(Bool{value}));
}

void send(bool left, const std::string &fault = "") {
  auto cmd = std::make_shared<JointState>();
  for (const auto &mapping : left ? leftFingerRange() : rightFingerRange()) {
    cmd->name.push_back(mapping.joint_names.front());
    cmd->position.push_back(mapping.input_range.second);
  }
  if (fault == "nan") cmd->position.front() = std::numeric_limits<double>::quiet_NaN();
  if (fault == "partial") { cmd->name.pop_back(); cmd->position.pop_back(); }
  if (fault == "wrong_length") cmd->position.pop_back();
  if (fault == "placeholder") cmd->position.assign(10, 0.0);
  rclcpp::Subscription<JointState>::callbacks.at(
      left ? "/action/left_hand/joint_states" : "/action/right_hand/joint_states")(cmd);
}

void tick() { rclcpp::Node::timers.at(10)(); }

void scenario(const std::string &name) {
  if (name == "invalid_timeout") {
    rclcpp::Node::command_timeout = std::numeric_limits<double>::quiet_NaN();
    try {
      OmniHandO10Rs485BridgeNode bridge;
    } catch (const std::invalid_argument &) {
      check(OmniHand2025::devices.empty(), "invalid timeout reached SDK initialization");
      return;
    }
    throw std::runtime_error("invalid timeout did not block startup");
  }
  if (name == "ready") rclcpp::Node::ready_timeout = 0.15;
  rclcpp::Node::vr = name == "vr";
  OmniHandO10Rs485BridgeNode bridge;
  auto &l = *OmniHand2025::devices.at(HandType::LEFT);
  auto &r = *OmniHand2025::devices.at(HandType::RIGHT);
  auto &timers = rclcpp::Node::timers;
  // Exercise any initialization timer as well as the regular motor write path.
  if (timers.count(100)) for (int i = 0; i < 4; ++i) timers.at(100)();
  tick();
  if (name == "startup") {
    flag(kReady, true);
    send(true);
    tick();
    check(!l.writes && !r.writes, "motor write before authorization");
    flag(kEnable, true);
    tick();
    check(!l.writes && !r.writes, "unauthorized target replayed after enable");
    timers.at(33)();
    check(l.reads && r.reads && rclcpp::Publisher<JointState>::count,
          "missing feedback before authorization");
    return;
  }
  l.writes = r.writes = l.reads = r.reads = 0;
  flag(kReady, true);
  flag(kEnable, true);
  if (name == "vr") {
    auto msg = std::make_shared<io_msgs2::msg::VrData>();
    msg->l_index_axis = 0.9;
    auto &vr = rclcpp::Subscription<io_msgs2::msg::VrData>::callbacks.at("/control/vr/io_data");
    tick();
    check(!l.writes && !r.writes, "VR wrote before first command");
    vr(msg);
    tick();
    flag(kStop, true);
    vr(msg);
    tick();
    flag(kEnable, true);
    flag(kStop, false);
    tick();
    check(l.writes == 1 && r.writes == 1 && l.reads, "VR revived target after stop");
    vr(msg);
    tick();
    check(l.writes == 2 && r.writes == 2, "VR did not accept fresh input");
    return;
  }
  send(true);
  send(false);
  tick();
  check(l.writes == 1 && r.writes == 1, "complete target not sent");
  if (name == "timeout") {
    std::this_thread::sleep_for(80ms);
    send(false);
    tick();
    check(l.writes == 1 && r.writes == 2 && l.reads, "left target replayed or right blocked");
    std::this_thread::sleep_for(80ms);
    send(true);
    tick();
    check(l.writes == 2 && r.writes == 2 && r.reads, "right target replayed or left blocked");
  } else if (name == "invalid") {
    for (auto fault : {"nan", "partial", "placeholder", "wrong_length"}) {
      send(true);
      send(true, fault);
      tick();
      check(l.writes == 1 && l.reads, "invalid frame left writing enabled");
    }
  } else if (name == "stop") {
    flag(kStop, true);
    send(true);
    tick();
    flag(kStop, false);
    send(true);
    tick();
    flag(kEnable, true);
    tick();
    check(l.writes == 1 && r.writes == 1 && l.reads && r.reads, "stop target revived");
    flag(kStop, true);
    flag(kEnable, true);
    send(false);
    tick();
    flag(kStop, false);
    tick();
    check(r.writes == 1, "early enable overrode stop");
    send(false);
    tick();
    check(l.writes == 1 && r.writes == 2, "fresh target after reset not accepted");
    flag(kEnable, false);
    send(true);
    flag(kEnable, true);
    tick();
    check(l.writes == 1 && r.writes == 2, "target restored after disable");
  } else if (name == "ready") {
    flag(kReady, false);
    send(true);
    tick();
    flag(kReady, true);
    tick();
    check(l.writes == 1 && r.writes == 1, "target survived ready loss");
    std::this_thread::sleep_for(180ms);
    send(true);
    tick();
    flag(kReady, true);
    tick();
    check(l.writes == 1 && l.reads, "target survived ready timeout");
    send(true);
    tick();
    check(l.writes == 2 && r.writes == 1, "ready did not accept a new target");
  }
}
}  // namespace

int main(int argc, char **argv) {
  try {
    if (argc != 2) return 2;
    scenario(argv[1]);
    return 0;
  } catch (const std::exception &error) {
    std::cerr << error.what() << std::endl;
    return 1;
  }
}
