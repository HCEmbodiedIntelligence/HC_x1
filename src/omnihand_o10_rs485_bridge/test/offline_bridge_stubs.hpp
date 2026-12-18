#pragma once

// A synchronous test executor and a counting SDK. No ROS context or serial I/O.
#include <chrono>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <type_traits>
#include <vector>

#define RCLCPP_INFO(...)
#define RCLCPP_WARN(...)
#define RCLCPP_WARN_THROTTLE(...)
#define RCLCPP_ERROR(...)

namespace rclcpp {
struct Time {
  int sec{1};
  int nanosec{0};
  double seconds() const { return sec; }
  Time operator-(Time rhs) const { return {sec - rhs.sec}; }
};
struct QoS {
  QoS(int) {}
  void best_effort() {}
  void keep_last(int) {}
};
struct SensorDataQoS : QoS { SensorDataQoS() : QoS(1) {} };
struct TimerBase {
  using SharedPtr = std::shared_ptr<TimerBase>;
  void cancel() {}
};
template <class T> struct Subscription {
  using SharedPtr = std::shared_ptr<Subscription<T>>;
  inline static std::map<std::string, std::function<void(std::shared_ptr<T>)>> callbacks;
};
template <class T> struct Publisher {
  using SharedPtr = std::shared_ptr<Publisher<T>>;
  inline static int count{};
  void publish(const T &) { ++count; }
};
struct Node {
  inline static std::map<int, std::function<void()>> timers;
  inline static bool vr{false};
  inline static double command_timeout{0.05};
  inline static double ready_timeout{2.0};
  explicit Node(const char *) {}
  virtual ~Node() = default;
  Time now() { static int t = 0; return {t += 2}; }
  template <class T> T declare_parameter(const std::string &key, T value) {
    if constexpr (std::is_same_v<T, bool>) {
      if (key == "enable_vr_trigger_control") return vr;
    }
    if constexpr (std::is_same_v<T, double>) {
      if (key == "joint_command_timeout_sec") return command_timeout;
      if (key == "hardware_ready_timeout_sec") return ready_timeout;
    }
    return value;
  }
  template <class T, class F> auto create_subscription(
      const std::string &name, QoS, F callback) {
    Subscription<T>::callbacks[name] = callback;
    return std::make_shared<Subscription<T>>();
  }
  template <class T> auto create_publisher(const std::string &, QoS) {
    return std::make_shared<Publisher<T>>();
  }
  template <class Duration, class F> auto create_wall_timer(Duration period, F cb) {
    timers[std::chrono::duration_cast<std::chrono::milliseconds>(period).count()] = cb;
    return std::make_shared<TimerBase>();
  }
};
}  // namespace rclcpp

namespace std_msgs::msg {
struct Header { rclcpp::Time stamp; std::string frame_id; };
struct Bool { using SharedPtr = std::shared_ptr<Bool>; bool data{}; };
struct Float64MultiArray { std::vector<double> data; };
}  // namespace std_msgs::msg

namespace geometry_msgs::msg {
struct PoseArray {
  struct Pose {
    struct { double x{}, y{}; } position;
    struct { double w{}; } orientation;
  };
  std_msgs::msg::Header header;
  std::vector<Pose> poses;
};
}  // namespace geometry_msgs::msg

namespace io_msgs2::msg {
struct VrData {
  using SharedPtr = std::shared_ptr<VrData>;
  std_msgs::msg::Header header;
  double l_index_axis{}, r_index_axis{};
  uint8_t l_index_trigger{}, r_index_trigger{};
};
}  // namespace io_msgs2::msg

namespace sensor_msgs::msg {
struct JointState {
  using SharedPtr = std::shared_ptr<JointState>;
  std_msgs::msg::Header header;
  std::vector<std::string> name;
  std::vector<double> position;
};
}  // namespace sensor_msgs::msg

namespace agilink::omnihand {
enum class HandType { LEFT, RIGHT };
enum class Finger { THUMB, INDEX, MIDDLE, RING, LITTLE };
struct OmniHand2025 {
  inline static std::map<HandType, std::shared_ptr<OmniHand2025>> devices;
  int writes{}, reads{};
  std::vector<int16_t> positions = std::vector<int16_t>(10, 2000);
  static auto createHandByRs485(HandType type, uint8_t, const std::string &, int) {
    return devices[type] = std::make_shared<OmniHand2025>();
  }
  bool Init() { return true; }
  int GetVendorInfo() { return 1; }
  auto SetAllJointMotorPosi(const std::vector<int16_t> &p) {
    ++writes;
    positions = p;
    return positions;
  }
  auto GetAllJointMotorPosi() { ++reads; return positions; }
  auto GetTactileSensorData(Finger) { return std::vector<uint8_t>(); }
};
namespace o10 {
struct OmniHand2025Solver {
  explicit OmniHand2025Solver(bool) {}
  auto ActuatorInput2ActiveJointPos(const std::vector<int> &p) {
    return std::vector<double>(p.size(), 0.1);
  }
};
}  // namespace o10
}  // namespace agilink::omnihand
