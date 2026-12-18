#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "geometry_msgs/msg/pose_array.hpp"
#include "hc_tj_marvin_bridge_cpp/joint_trajectory_smoother.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"

namespace sw::redis {
class Redis;
}

namespace hc_tj_marvin_bridge {

// Keep vendor types private to the implementation.
struct MarvinFeedback;
inline constexpr double kRad2Deg = 180.0 / M_PI;
inline constexpr double kDeg2Rad = M_PI / 180.0;

struct ArmSideConfig {
  char sdk_arm{'A'};
  std::vector<std::string> arm_joints;
  std::array<double, 7> rest_j_pos{};
  bool has_tool_params{false};
  std::array<double, 6> tool_kine{};
  std::array<double, 10> tool_dyn{};
};

struct WaistChannelConfig {
  std::string name;
  std::vector<std::string> joints;
  std::string redis_key_command;
  std::string redis_key_status;
  std::vector<double> limit_lower_deg;
  std::vector<double> limit_upper_deg;
  std::vector<double> rest_j_pos_deg;
};

// 腰部走 Redis 对接厂商控制进程（X1 为 action 30 MOVE_SERVOJ，X1L JointDriver 为 action 26 SPEED_J）。
struct WaistConfig {
  bool enabled{false};
  std::string protocol{"servoj"};
  std::vector<std::string> joints;
  std::string redis_host{"127.0.0.1"};
  int redis_port{6379};
  std::string redis_key_command{"waist_move"};
  std::string redis_key_status{"waist_status"};
  double command_rate_hz{100.0};
  double max_velocity_deg_s{20.0};
  double speed_j_kp{2.0};
  double speed_j_deadband_deg{0.15};
  int servo_timeout_ms{100};
  double cmd_timeout_sec{0.25};
  double state_timeout_sec{0.5};
  bool status_in_degrees{true};
  std::vector<double> limit_lower_deg;
  std::vector<double> limit_upper_deg;
  // 回零目标，配置里写弧度（与双臂 rest_j_pos 及 vr_configs 一致），载入时转度
  std::vector<double> rest_j_pos_deg;
  double home_timeout_sec{20.0};
  double home_tolerance_deg{0.5};
  std::vector<WaistChannelConfig> channels;
};

struct CommandSmoothingConfig {
  bool enabled{true};
  std::string input_topic{"/action/joint_states"};
  SmoothingLimits limits{};
  double input_timeout{0.15};
  double input_stop_timeout{0.35};
  double feedback_resync_threshold{0.5};
  int max_input_publishers{1};
};

class HcTjMarvinBridgeNode : public rclcpp::Node {
 public:
  explicit HcTjMarvinBridgeNode(const std::string& config_path = "");

  ~HcTjMarvinBridgeNode() override;

 private:
  using Clock = std::chrono::steady_clock;

  void load_config(const std::string& config_path);
  void build_joint_name_map();
  void setup_ros_interfaces();

  bool connect_robot();
  bool setup_control_mode();
  bool verify_control_mode();
  bool initialize_kinematics();

  void publish_joint_states();
  void publish_end_effector_feedback(
      const std::array<std::array<double, 7>, 2>& joint_positions_deg,
      const std::array<std::array<double, 6>, 2>& cartesian_wrenches);
  void joint_cmd_callback(const sensor_msgs::msg::JointState::SharedPtr msg);
  void ingest_smoothed_target(const sensor_msgs::msg::JointState::SharedPtr& msg);
  void step_command_smoother(const MarvinFeedback& feedback,
                             const sensor_msgs::msg::JointState& measured_msg,
                             Clock::time_point now);
  void dispatch_smoothed_targets(const MarvinFeedback& feedback,
                                 const std::vector<std::string>& names,
                                 const std::vector<double>& positions_rad);
  bool control_authorized() const;
  void clear_smoother_stream();
  void emergency_stop_callback(const std_msgs::msg::Bool::SharedPtr msg);
  void enable_callback(const std_msgs::msg::Bool::SharedPtr msg);
  void drag_command_callback(const std_msgs::msg::String::SharedPtr msg);
  void clear_errors_callback(const std_msgs::msg::String::SharedPtr msg);
  void update_arm_diag_snapshot(const MarvinFeedback& feedback);
  void bridge_sleep_ms(int ms) const;
  bool observe_drag_feedback(const MarvinFeedback& feedback);
  bool reconcile_drag(const MarvinFeedback& feedback, Clock::time_point now);
  void publish_drag_status(bool force);
  void invalidate_drag_targets();
  bool arm_drag_active(size_t side) const;
  void force_exit_all_drag();
  void block_control(const char* reason, bool broadcast);
  void cancel_waist();
  void set_waist_target(std::vector<double> target);
  bool waist_feedback(std::vector<double>& values);
  bool feedback_live();
  void step_home(const std::array<std::array<double, 7>, 2>& arms,
                 const std::vector<double>& waist);
  void publish_hardware_ready(bool ready);
  void reset_service_callback(const std_srvs::srv::Trigger::Request::SharedPtr request,
                              std_srvs::srv::Trigger::Response::SharedPtr response);

  void validate_waist_config() const;
  void start_waist_thread();
  void stop_waist_thread();
  void waist_thread_loop();
  void waist_poll_status();
  void waist_send_command();
  bool waist_send_speedj_stop();
  std::vector<double> clamp_waist_deg(const std::vector<double>& deg);

  std::mutex sdk_mutex_;

  std::array<unsigned char, 4> robot_ip_{192, 168, 10, 190};
  std::string hw_control_mode_{"position"};
  int joint_vel_ratio_{100};
  int joint_acc_ratio_{100};
  double control_rate_hz_{100.0};
  int reset_interpolation_steps_{100};
  int reset_interpolation_ms_{5};
  double arm_home_tolerance_deg_{2.0};
  double arm_home_velocity_deg_s_{12.0};
  bool connect_arms_{true};
  bool left_arm_control_enabled_{true};
  bool right_arm_control_enabled_{true};
  bool waist_control_enabled_{false};
  std::string kinematics_config_path_;
  bool kinematics_ready_{false};

  std::vector<std::string> all_joint_names_;
  std::unordered_map<std::string, std::pair<std::string, int>> joint_name_map_;

  ArmSideConfig left_cfg_;
  ArmSideConfig right_cfg_;

  // ROS 默认互斥回调组持有这些状态。回零逐拍推进，不另起 SDK 写线程。
  bool robot_connected_{false};
  bool feedback_ok_{false};
  bool stopped_{false};
  bool enabled_{false};
  bool disable_seen_{false};
  int64_t command_cutoff_ns_{0};
  std::array<int, 2> arm_serial_{{-1, -1}};
  std::array<Clock::time_point, 2> arm_advanced_{};
  Clock::time_point last_feedback_{};
  bool homing_{false};
  bool home_failed_{false};
  bool home_started_{false};
  bool auto_home_on_start_{false};
  bool auto_home_started_{false};
  bool waist_done_{false};
  int home_step_{0}, home_steps_{0};
  Clock::time_point home_start_{}, next_step_{}, arm_deadline_{};
  std::array<std::array<double, 7>, 2> start_deg_{}, home_deg_{};

  // 发布顺序 = 双臂关节 + 腰部关节，与 controller_v2.yml 的 free_joints 一致。
  // arms:=false 的仅腰调试模式下 arm_joint_count_ 为 0，只发腰部。
  WaistConfig waist_cfg_;
  std::unordered_set<std::string> waist_joint_set_;
  std::vector<std::string> published_joint_names_;
  size_t arm_joint_count_{0};

  std::unique_ptr<sw::redis::Redis> waist_redis_;
  std::thread waist_thread_;
  std::atomic<bool> waist_thread_running_{false};
  uint64_t waist_task_id_{0};

  std::mutex waist_target_mutex_;
  std::vector<double> waist_target_deg_;
  bool waist_target_valid_{false};
  Clock::time_point waist_target_stamp_;
  // Redis 写操作只有腰部线程执行。撤销使该线程已取出的旧目标失效。
  std::atomic<uint64_t> waist_generation_{0};
  std::atomic<bool> waist_stop_pending_{false};
  std::atomic<bool> waist_io_fault_{false};
  bool waist_streaming_{false};

  std::mutex waist_state_mutex_;
  std::vector<double> waist_state_rad_;
  bool waist_state_received_{false};
  Clock::time_point waist_expires_{};
  std::vector<int64_t> waist_stamps_;
  std::vector<Clock::time_point> waist_deadlines_;

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr ee_pose_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr ee_wrench_pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_cmd_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_service_;
  rclcpp::TimerBase::SharedPtr state_timer_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr emergency_stop_sub_, enable_sub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr emergency_stop_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr base_stop_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr hardware_ready_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr drag_cmd_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr clear_err_cmd_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr drag_status_pub_;
  std::atomic<bool> hardware_ready_{false};

  struct ArmDiagSnapshot {
    bool valid{false};
    int cur_state{-1};
    int err_code{0};
    int imp_type{0};
    std::array<int, 7> servo_errs{};
  };
  std::array<ArmDiagSnapshot, 2> arm_diag_{};
  uint64_t clear_err_seq_{0};
  bool clear_err_last_ok_{true};
  std::string clear_err_last_msg_;

  struct ArmDragState {
    int desired{0};
    int sdk_mode{0};
    bool tip{false};
    bool stationary{false};
    bool enter_sent{false};     // Enter command sent but not acknowledged.
    bool anchor_pending{false}; // Exit not complete until measured pose is committed.
    Clock::time_point retry_after{};
  };
  std::array<ArmDragState, 2> drag_{};
  std::string drag_last_error_;
  uint64_t drag_status_tick_counter_{0};

  std::string joint_cmd_topic_{"/action/joint_states"};
  CommandSmoothingConfig smoother_cfg_{};
  JointTrajectorySmoother smoother_{};
  std::vector<std::string> smoother_target_names_;
  std::vector<double> smoother_target_positions_;
  std::unordered_map<std::string, double> smoother_measured_cache_;
  Clock::time_point smoother_last_input_time_{};
  Clock::time_point smoother_last_step_time_{};
  bool smoother_active_{false};
  bool smoother_holding_gap_{false};
  bool smoother_step_initialized_{false};
  int64_t smoother_last_target_stamp_ns_{0};
};

}  // namespace hc_tj_marvin_bridge
