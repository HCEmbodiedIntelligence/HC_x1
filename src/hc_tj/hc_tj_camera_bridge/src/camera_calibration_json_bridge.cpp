#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <fcntl.h>
#include <functional>
#include <iomanip>
#include <limits>
#include <locale>
#include <memory>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <sys/file.h>
#include <unistd.h>
#include <unordered_map>
#include <utility>
#include <vector>

#include <camera_msgs/msg/camera_parameters.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2_ros/static_transform_broadcaster.h>

namespace {

inline tf2::Transform make_transform_xyz_rpy(const std::array<double, 6> & xyz_rpy)
{
  tf2::Quaternion q;
  q.setRPY(xyz_rpy[3], xyz_rpy[4], xyz_rpy[5]);
  q.normalize();
  return tf2::Transform(q, tf2::Vector3(xyz_rpy[0], xyz_rpy[1], xyz_rpy[2]));
}

inline tf2::Transform make_revolute_transform(
  double x, double y, double z,
  double roll, double pitch, double yaw,
  double ax, double ay, double az,
  double angle)
{
  tf2::Transform origin = make_transform_xyz_rpy({x, y, z, roll, pitch, yaw});
  tf2::Quaternion joint_q(tf2::Vector3(ax, ay, az), angle);
  joint_q.normalize();
  return origin * tf2::Transform(joint_q, tf2::Vector3(0.0, 0.0, 0.0));
}

inline geometry_msgs::msg::TransformStamped to_transform_stamped(
  const tf2::Transform & tf,
  const builtin_interfaces::msg::Time & stamp,
  const std::string & parent_frame,
  const std::string & child_frame)
{
  geometry_msgs::msg::TransformStamped msg;
  msg.header.stamp = stamp;
  msg.header.frame_id = parent_frame;
  msg.child_frame_id = child_frame;
  msg.transform.translation.x = tf.getOrigin().x();
  msg.transform.translation.y = tf.getOrigin().y();
  msg.transform.translation.z = tf.getOrigin().z();
  const tf2::Quaternion q = tf.getRotation().normalized();
  msg.transform.rotation.x = q.x();
  msg.transform.rotation.y = q.y();
  msg.transform.rotation.z = q.z();
  msg.transform.rotation.w = q.w();
  return msg;
}

inline tf2::Transform compute_x1_base_to_zhi(double leg_1, double leg_2, double zhi)
{
  const tf2::Transform t1 = make_revolute_transform(
    0.14903, -0.072533, 0.347, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0, leg_1);
  const tf2::Transform t2 = make_revolute_transform(
    0.0026826, 0.00018389, 0.37383, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, leg_2);
  const tf2::Transform t3 = make_revolute_transform(
    0.0, -0.0066, 0.35, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, zhi);
  return t1 * t2 * t3;
}

inline tf2::Transform compute_x1_arm_fk_from_arm0(const std::array<double, 7> & q)
{
  // Common 7-DOF Marvin arm chain from {L,R}_arm_0_Link -> Link7_{L,R} -> flange_{L,R}_Link.
  const tf2::Transform j1 = make_revolute_transform(
    0.0, 0.0, 0.1745, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, q[0]);
  const tf2::Transform j2 = make_revolute_transform(
    0.0, 0.0, 0.0, 1.5708, 0.0, 0.0, 0.0, 0.0, 1.0, q[1]);
  const tf2::Transform j3 = make_revolute_transform(
    0.0, 0.287, 0.0, -1.5708, 0.0, 0.0, 0.0, 0.0, 1.0, q[2]);
  const tf2::Transform j4 = make_revolute_transform(
    0.018, 0.0, 0.0, -1.5708, 0.0, 3.1416, 0.0, 0.0, 1.0, q[3]);
  const tf2::Transform j5 = make_revolute_transform(
    0.018, -0.314, 0.0, -1.5708, 0.0, 3.1416, 0.0, 0.0, 1.0, q[4]);
  const tf2::Transform j6 = make_revolute_transform(
    0.0, 0.0, 0.0, 1.5708, -1.5708, 0.0, 0.0, 0.0, 1.0, q[5]);
  const tf2::Transform j7 = make_revolute_transform(
    0.0, 0.0, 0.0, 1.5708, -1.5708, 0.0, 0.0, 0.0, 1.0, q[6]);
  const tf2::Transform link7_to_flange = make_transform_xyz_rpy(
    {0.0, -0.095, 0.0, 0.0, -1.5708, 1.5708});
  return j1 * j2 * j3 * j4 * j5 * j6 * j7 * link7_to_flange;
}

inline tf2::Transform compute_x1l_base_to_qg(
  double jgj, double qgj, double ygj, double qg)
{
  const tf2::Transform t_cad = make_transform_xyz_rpy(
    {0.0, 0.0, 0.0, 1.5707963267948966, 0.0, 0.0});
  const tf2::Transform t_jgj = make_revolute_transform(
    0.0700000000002021, 0.310000000000231, 0.0758999999999995,
    0.0, 0.0, 0.0, 0.0, 0.0, -1.0, jgj);
  const tf2::Transform t_qgj = make_revolute_transform(
    0.0, 0.359999999999999, -0.1459,
    0.0, 0.0, 0.0, 0.0, 0.0, -1.0, qgj);
  const tf2::Transform t_ygj = make_revolute_transform(
    0.0, 0.349999999922796, -0.00549999999999794,
    0.0, 0.0, 0.0, 0.0, 0.0, -1.0, ygj);
  const tf2::Transform t_qg = make_revolute_transform(
    0.0, 0.217400000077227, 0.0754999999999916,
    0.0, 0.0, 0.0, 0.0, -1.0, 0.0, qg);
  return t_cad * t_jgj * t_qgj * t_ygj * t_qg;
}

inline tf2::Transform compute_x1l_qg_to_head(double jb, double tb)
{
  const tf2::Transform t_jb = make_revolute_transform(
    -0.0180000000000929, 0.253600000000001, 0.0,
    0.0, 0.0, 0.0, 0.0, 1.0, 0.0, jb);
  const tf2::Transform t_tb = make_revolute_transform(
    0.0155000000000004, 0.0325000000000228, -0.0370000000000006,
    0.0, 0.0, 0.0, 0.0, 0.0, -1.0, tb);
  const tf2::Transform t_tbxj = make_transform_xyz_rpy(
    {0.0668135734478871, 0.0439354299890453, 0.0465624998885887,
     0.52359877559825, 1.5707963267949, 0.0});
  return t_jb * t_tb * t_tbxj;
}

inline tf2::Transform compute_x1l_qg_to_left_wrist_cam(const std::array<double, 7> & q)
{
  const tf2::Transform t_zb = make_transform_xyz_rpy(
    {0.0, 0.0950996147617582, -0.0404999999999971, 3.1414, 0.0, 0.0});
  const tf2::Transform j1 = make_revolute_transform(
    0.0, 0.0, 0.1586, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, q[0]);
  const tf2::Transform j2 = make_revolute_transform(
    0.0, 0.0, 0.0, 1.5708, 0.0, 0.0, 0.0, 0.0, 1.0, q[1]);
  const tf2::Transform j3 = make_revolute_transform(
    0.0, 0.264, 0.0, -1.5708, 0.0, 0.0, 0.0, 0.0, 1.0, q[2]);
  const tf2::Transform j4 = make_revolute_transform(
    0.018, 0.0, 0.0, -1.5708, 0.0, 3.1416, 0.0, 0.0, 1.0, q[3]);
  const tf2::Transform j5 = make_revolute_transform(
    0.018, -0.264, 0.0, -1.5708, 0.0, 3.1416, 0.0, 0.0, 1.0, q[4]);
  const tf2::Transform j6 = make_revolute_transform(
    0.0, 0.0, 0.0, 1.5708, -1.5708, 0.0, 0.0, 0.0, 1.0, q[5]);
  const tf2::Transform j7 = make_revolute_transform(
    0.0, 0.0, 0.0, 1.5708, -1.5708, 0.0, 0.0, 0.0, 1.0, q[6]);
  const tf2::Transform t_zbxjzj = make_transform_xyz_rpy(
    {0.0, 0.0, 0.0, 0.0, -1.5707, 0.0});
  const tf2::Transform t_zbxj = make_transform_xyz_rpy(
    {0.0954668377519188, -0.10096415255835, -0.0196116789523205,
     1.04719586980897, -0.848058776819012, 0.0});
  return t_zb * j1 * j2 * j3 * j4 * j5 * j6 * j7 * t_zbxjzj * t_zbxj;
}

inline tf2::Transform compute_x1l_qg_to_right_wrist_cam(const std::array<double, 7> & q)
{
  const tf2::Transform t_yb = make_transform_xyz_rpy(
    {0.0, 0.0951003193947546, 0.0405000000000017, 0.0, 0.0, 0.0});
  const tf2::Transform j1 = make_revolute_transform(
    0.0, 0.0, 0.1586, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, q[0]);
  const tf2::Transform j2 = make_revolute_transform(
    0.0, 0.0, 0.0, 1.5708, 0.0, 0.0, 0.0, 0.0, 1.0, q[1]);
  const tf2::Transform j3 = make_revolute_transform(
    0.0, 0.264, 0.0, -1.5708, 0.0, 0.0, 0.0, 0.0, 1.0, q[2]);
  const tf2::Transform j4 = make_revolute_transform(
    0.018, 0.0, 0.0, -1.5708, 0.0, 3.1416, 0.0, 0.0, 1.0, q[3]);
  const tf2::Transform j5 = make_revolute_transform(
    0.018, -0.264, 0.0, -1.5708, 0.0, 3.1416, 0.0, 0.0, 1.0, q[4]);
  const tf2::Transform j6 = make_revolute_transform(
    0.0, 0.0, 0.0, 1.5708, -1.5708, 0.0, 0.0, 0.0, 1.0, q[5]);
  const tf2::Transform j7 = make_revolute_transform(
    0.0, 0.0, 0.0, 1.5708, -1.5708, 0.0, 0.0, 0.0, 1.0, q[6]);
  const tf2::Transform t_ybxjzj = make_transform_xyz_rpy(
    {0.0, 0.0, 0.0, 0.0, -1.5708, 0.0});
  const tf2::Transform t_ybxj = make_transform_xyz_rpy(
    {0.0954694677105806, -0.10096405284965, 0.0196126020914061,
     -2.09439342101183, -0.848065381166279, 3.14159265358979});
  return t_yb * j1 * j2 * j3 * j4 * j5 * j6 * j7 * t_ybxjzj * t_ybxj;
}

}  // namespace

class CameraCalibrationJsonBridge : public rclcpp::Node
{
public:
  CameraCalibrationJsonBridge()
  : Node("camera_calibration_json_bridge")
  {
    robot_model_ = declare_parameter<std::string>("robot_model", "x1");
    input_topic_ = declare_parameter<std::string>(
      "input_topic", "/cameras/eye/param");
    camera_info_topic_ = declare_parameter<std::string>(
      "camera_info_topic", "/observation/cameras/head/camera_info");
    left_wrist_camera_info_input_topic_ = declare_parameter<std::string>(
      "left_wrist_camera_info_input_topic", "");
    left_wrist_camera_info_topic_ = declare_parameter<std::string>(
      "left_wrist_camera_info_topic", "/observation/cameras/left_wrist/camera_info");
    right_wrist_camera_info_input_topic_ = declare_parameter<std::string>(
      "right_wrist_camera_info_input_topic", "");
    right_wrist_camera_info_topic_ = declare_parameter<std::string>(
      "right_wrist_camera_info_topic", "/observation/cameras/right_wrist/camera_info");
    wrist_color_width_ = declare_parameter<int>("wrist_color_width", 640);
    wrist_color_height_ = declare_parameter<int>("wrist_color_height", 480);
    robot_extrinsics_topic_ = declare_parameter<std::string>(
      "robot_extrinsics_topic", "/observation/cameras/head/extrinsics");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    joint_state_topic_ = declare_parameter<std::string>(
      "joint_state_topic", "/observation/joint_states");
    publish_wrist_extrinsics_ = declare_parameter<bool>(
      "publish_wrist_extrinsics", true);
    left_wrist_extrinsics_topic_ = declare_parameter<std::string>(
      "left_wrist_extrinsics_topic", "/observation/cameras/left_wrist/extrinsics");
    right_wrist_extrinsics_topic_ = declare_parameter<std::string>(
      "right_wrist_extrinsics_topic", "/observation/cameras/right_wrist/extrinsics");
    left_wrist_camera_frame_ = declare_parameter<std::string>(
      "left_wrist_camera_frame", "left_wrist_color_optical_frame");
    right_wrist_camera_frame_ = declare_parameter<std::string>(
      "right_wrist_camera_frame", "right_wrist_color_optical_frame");
    left_flange_to_wrist_camera_xyz_rpy_ = declare_xyz_rpy_parameter(
      "left_flange_to_wrist_camera_xyz_rpy",
      {0.0, 0.0, 0.0, 0.0, 0.0, 0.0});
    right_flange_to_wrist_camera_xyz_rpy_ = declare_xyz_rpy_parameter(
      "right_flange_to_wrist_camera_xyz_rpy",
      {0.0, 0.0, 0.0, 0.0, 0.0, 0.0});

    publish_legacy_json_ = declare_parameter<bool>("publish_legacy_json", false);
    output_topic_ = declare_parameter<std::string>(
      "output_topic", "/observation/cameras/head/calibration_json");
    legacy_extrinsics_topic_ = declare_parameter<std::string>(
      "legacy_extrinsics_topic", "/observation/cameras/head/extrinsics_json");
    schema_ = declare_parameter<std::string>(
      "schema", "hc_camera_calibration/v1");
    robot_extrinsics_schema_ = declare_parameter<std::string>(
      "robot_extrinsics_schema", "hc_robot_camera_extrinsics/v1");
    camera_name_ = declare_parameter<std::string>("camera_name", "eye");
    color_width_ = declare_parameter<int>("color_width", 640);
    color_height_ = declare_parameter<int>("color_height", 400);
    depth_width_ = declare_parameter<int>("depth_width", 640);
    depth_height_ = declare_parameter<int>("depth_height", 400);
    translation_unit_ = declare_parameter<std::string>(
      "translation_unit", "unspecified");
    extrinsics_direction_ = declare_parameter<std::string>(
      "extrinsics_direction", "unspecified");
    const double publish_rate_hz = declare_parameter<double>("publish_rate_hz", 100.0);

    publish_robot_static_tf_ = declare_parameter<bool>("publish_robot_static_tf", true);
    robot_common_frame_ = declare_parameter<std::string>("robot_common_frame", "zhi_Link");
    right_arm_base_frame_ = declare_parameter<std::string>(
      "right_arm_base_frame", "R_arm_0_Link");
    left_arm_base_frame_ = declare_parameter<std::string>(
      "left_arm_base_frame", "L_arm_0_Link");
    head_camera_frame_ = declare_parameter<std::string>("head_camera_frame", "camera_head");
    depth_optical_frame_ = declare_parameter<std::string>(
      "depth_optical_frame", "eye_depth_optical");
    rgb_optical_frame_ = declare_parameter<std::string>(
      "rgb_optical_frame", "eye_rgb_optical");
    zhi_to_right_arm_base_xyz_rpy_ = declare_xyz_rpy_parameter(
      "zhi_to_right_arm_base_xyz_rpy",
      {0.0, 0.0243, 0.32, 1.5708, 0.0, 0.0});
    zhi_to_left_arm_base_xyz_rpy_ = declare_xyz_rpy_parameter(
      "zhi_to_left_arm_base_xyz_rpy",
      {0.0, 0.1363, 0.32, -1.5708, 0.0, 0.0});
    zhi_to_head_camera_xyz_rpy_ = declare_xyz_rpy_parameter(
      "zhi_to_head_camera_xyz_rpy",
      {0.11323, 0.100299, 0.62155, -2.0944, 0.0, -1.5708});
    head_to_depth_optical_xyz_rpy_ = declare_xyz_rpy_parameter(
      "head_to_depth_optical_xyz_rpy",
      {0.0, 0.0, 0.0, 0.0, 0.0, 3.14159265358979323846});
    head_to_optical_tf_ = make_transform_xyz_rpy(head_to_depth_optical_xyz_rpy_);

    if (!std::isfinite(publish_rate_hz) || publish_rate_hz <= 0.0) {
      throw std::invalid_argument("publish_rate_hz must be finite and greater than zero");
    }
    if (color_width_ <= 0 || color_height_ <= 0 || depth_width_ <= 0 || depth_height_ <= 0) {
      throw std::invalid_argument("color/depth dimensions must be greater than zero");
    }
    if (camera_info_topic_.empty() || base_frame_.empty() || joint_state_topic_.empty()) {
      throw std::invalid_argument("camera_info_topic, base_frame, and joint_state_topic must not be empty");
    }
    validate_robot_extrinsics();

    if (publish_robot_static_tf_) {
      static_tf_broadcaster_ =
        std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);
      publish_robot_static_transforms(nullptr);
    }

    auto latched_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    auto camera_info_qos = rclcpp::QoS(rclcpp::KeepLast(16)).reliable().transient_local();
    auto extrinsics_qos = rclcpp::QoS(rclcpp::KeepLast(64)).reliable().durability_volatile();
    camera_info_publisher_ =
      create_publisher<sensor_msgs::msg::CameraInfo>(camera_info_topic_, camera_info_qos);
    head_extrinsics_publisher_ =
      create_publisher<geometry_msgs::msg::TransformStamped>(robot_extrinsics_topic_, extrinsics_qos);
    if (publish_wrist_extrinsics_) {
      left_wrist_extrinsics_publisher_ =
        create_publisher<geometry_msgs::msg::TransformStamped>(
          left_wrist_extrinsics_topic_, extrinsics_qos);
      right_wrist_extrinsics_publisher_ =
        create_publisher<geometry_msgs::msg::TransformStamped>(
          right_wrist_extrinsics_topic_, extrinsics_qos);
    }

    if (publish_legacy_json_) {
      publisher_ = create_publisher<std_msgs::msg::String>(output_topic_, latched_qos);
      legacy_extrinsics_publisher_ =
        create_publisher<std_msgs::msg::String>(legacy_extrinsics_topic_, latched_qos);
      robot_extrinsics_payload_ = serialize_robot_extrinsics();
      publish_legacy_extrinsics();
    }

    auto input_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    subscription_ = create_subscription<camera_msgs::msg::CameraParameters>(
      input_topic_, input_qos,
      std::bind(&CameraCalibrationJsonBridge::on_parameters, this, std::placeholders::_1));

    if (!left_wrist_camera_info_input_topic_.empty() && !left_wrist_camera_info_topic_.empty()) {
      left_wrist_camera_info_publisher_ =
        create_publisher<sensor_msgs::msg::CameraInfo>(left_wrist_camera_info_topic_, camera_info_qos);
      left_wrist_param_subscription_ = create_subscription<CameraParameters>(
        left_wrist_camera_info_input_topic_, input_qos,
        std::bind(&CameraCalibrationJsonBridge::on_left_wrist_parameters, this, std::placeholders::_1));
    }
    if (!right_wrist_camera_info_input_topic_.empty() && !right_wrist_camera_info_topic_.empty()) {
      right_wrist_camera_info_publisher_ =
        create_publisher<sensor_msgs::msg::CameraInfo>(right_wrist_camera_info_topic_, camera_info_qos);
      right_wrist_param_subscription_ = create_subscription<CameraParameters>(
        right_wrist_camera_info_input_topic_, input_qos,
        std::bind(&CameraCalibrationJsonBridge::on_right_wrist_parameters, this, std::placeholders::_1));
    }

    auto joint_qos = rclcpp::QoS(rclcpp::KeepLast(64)).best_effort();
    joint_subscription_ = create_subscription<sensor_msgs::msg::JointState>(
      joint_state_topic_, joint_qos,
      std::bind(&CameraCalibrationJsonBridge::on_joint_states, this, std::placeholders::_1));

    const auto info_period = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / publish_rate_hz));
    timer_ = create_wall_timer(
      info_period, std::bind(&CameraCalibrationJsonBridge::publish_cached, this));

    RCLCPP_INFO(
      get_logger(),
      "head camera info: %s -> %s (CameraInfo, reliable/transient_local/1, %.1f Hz)",
      input_topic_.c_str(), camera_info_topic_.c_str(), publish_rate_hz);
    RCLCPP_INFO(
      get_logger(),
      "dynamic extrinsics from %s: head=%s (frame_id=%s, child_frame_id=%s)",
      joint_state_topic_.c_str(), robot_extrinsics_topic_.c_str(), base_frame_.c_str(),
      (robot_model_ == "x1l" ? rgb_optical_frame_ : head_camera_frame_).c_str());
    if (publish_wrist_extrinsics_) {
      RCLCPP_INFO(
        get_logger(),
        "wrist extrinsics: left=%s, right=%s (frame_id=%s)",
        left_wrist_extrinsics_topic_.c_str(),
        right_wrist_extrinsics_topic_.c_str(),
        base_frame_.c_str());
    }
  }

private:
  using CameraParameters = camera_msgs::msg::CameraParameters;
  using XyzRpy = std::array<double, 6>;

  XyzRpy declare_xyz_rpy_parameter(
    const std::string & name, const XyzRpy & default_value)
  {
    const std::vector<double> values = declare_parameter<std::vector<double>>(
      name, std::vector<double>(default_value.begin(), default_value.end()));
    if (values.size() != 6) {
      throw std::invalid_argument(name + " must contain [x, y, z, roll, pitch, yaw]");
    }

    XyzRpy result{};
    for (std::size_t index = 0; index < result.size(); ++index) {
      if (!std::isfinite(values[index])) {
        throw std::invalid_argument(name + " must contain only finite values");
      }
      result[index] = values[index];
    }
    return result;
  }

  void validate_robot_extrinsics() const
  {
    if (robot_extrinsics_topic_.empty() || robot_extrinsics_schema_.empty()) {
      throw std::invalid_argument("robot extrinsics topic/schema must not be empty");
    }
    if (robot_common_frame_.empty() || right_arm_base_frame_.empty() ||
      left_arm_base_frame_.empty() || head_camera_frame_.empty() ||
      depth_optical_frame_.empty() || rgb_optical_frame_.empty())
    {
      throw std::invalid_argument("static TF frame names must not be empty");
    }
    const std::array<std::string, 5> child_frames = {
      right_arm_base_frame_, left_arm_base_frame_, head_camera_frame_,
      depth_optical_frame_, rgb_optical_frame_};
    for (std::size_t first = 0; first < child_frames.size(); ++first) {
      for (std::size_t second = first + 1; second < child_frames.size(); ++second) {
        if (child_frames[first] == child_frames[second]) {
          throw std::invalid_argument("static TF child frame names must be unique");
        }
      }
    }
    if (robot_common_frame_ == right_arm_base_frame_ ||
      robot_common_frame_ == left_arm_base_frame_ ||
      robot_common_frame_ == head_camera_frame_ ||
      robot_common_frame_ == depth_optical_frame_ ||
      robot_common_frame_ == rgb_optical_frame_)
    {
      throw std::invalid_argument("static TF parent and child frame names must differ");
    }
    if (translation_scale_to_meters() <= 0.0) {
      throw std::invalid_argument("translation_unit must be one of: m, cm, mm");
    }
    if (extrinsics_direction_ != "rgb_to_depth" &&
      extrinsics_direction_ != "depth_to_rgb")
    {
      throw std::invalid_argument(
        "extrinsics_direction must be rgb_to_depth or depth_to_rgb");
    }
  }

  double translation_scale_to_meters() const
  {
    if (translation_unit_ == "m") {
      return 1.0;
    }
    if (translation_unit_ == "cm") {
      return 0.01;
    }
    if (translation_unit_ == "mm") {
      return 0.001;
    }
    return -1.0;
  }

  geometry_msgs::msg::TransformStamped make_static_transform(
    const std::string & parent_frame, const std::string & child_frame,
    const XyzRpy & xyz_rpy) const
  {
    return to_transform_stamped(
      make_transform_xyz_rpy(xyz_rpy), now(), parent_frame, child_frame);
  }

  static tf2::Quaternion make_quaternion(const XyzRpy & xyz_rpy)
  {
    tf2::Quaternion quaternion;
    quaternion.setRPY(xyz_rpy[3], xyz_rpy[4], xyz_rpy[5]);
    quaternion.normalize();
    return quaternion;
  }

  geometry_msgs::msg::TransformStamped make_rgb_optical_transform(
    const CameraParameters & parameters) const
  {
    tf2::Matrix3x3 rotation(
      parameters.rotation[0], parameters.rotation[1], parameters.rotation[2],
      parameters.rotation[3], parameters.rotation[4], parameters.rotation[5],
      parameters.rotation[6], parameters.rotation[7], parameters.rotation[8]);
    const double scale = translation_scale_to_meters();
    tf2::Transform raw(
      rotation,
      tf2::Vector3(
        parameters.translation[0] * scale,
        parameters.translation[1] * scale,
        parameters.translation[2] * scale));
    const tf2::Transform depth_to_rgb =
      extrinsics_direction_ == "rgb_to_depth" ? raw : raw.inverse();
    return to_transform_stamped(
      depth_to_rgb, now(), depth_optical_frame_, rgb_optical_frame_);
  }

  void publish_robot_static_transforms(const CameraParameters * parameters)
  {
    std::vector<geometry_msgs::msg::TransformStamped> transforms = {
      make_static_transform(
        robot_common_frame_, right_arm_base_frame_, zhi_to_right_arm_base_xyz_rpy_),
      make_static_transform(
        robot_common_frame_, left_arm_base_frame_, zhi_to_left_arm_base_xyz_rpy_),
      make_static_transform(
        robot_common_frame_, head_camera_frame_, zhi_to_head_camera_xyz_rpy_),
      make_static_transform(
        head_camera_frame_, depth_optical_frame_, head_to_depth_optical_xyz_rpy_)};
    if (parameters != nullptr) {
      transforms.push_back(make_rgb_optical_transform(*parameters));
    }
    static_tf_broadcaster_->sendTransform(transforms);
  }

  static sensor_msgs::msg::CameraInfo make_camera_info_msg(
    const CameraParameters & parameters,
    const std::string & frame_id,
    int width,
    int height,
    const builtin_interfaces::msg::Time & stamp)
  {
    sensor_msgs::msg::CameraInfo info;
    info.header.stamp = stamp;
    info.header.frame_id = frame_id;
    info.width = static_cast<std::uint32_t>(width);
    info.height = static_cast<std::uint32_t>(height);
    info.distortion_model = "plumb_bob";
    info.d.assign(
      parameters.rgb_distortion_coeffs.begin(),
      parameters.rgb_distortion_coeffs.end());
    info.k = {
      static_cast<double>(parameters.rgb_fx), 0.0, static_cast<double>(parameters.rgb_cx),
      0.0, static_cast<double>(parameters.rgb_fy), static_cast<double>(parameters.rgb_cy),
      0.0, 0.0, 1.0};
    info.r = {
      1.0, 0.0, 0.0,
      0.0, 1.0, 0.0,
      0.0, 0.0, 1.0};
    info.p = {
      static_cast<double>(parameters.rgb_fx), 0.0, static_cast<double>(parameters.rgb_cx), 0.0,
      0.0, static_cast<double>(parameters.rgb_fy), static_cast<double>(parameters.rgb_cy), 0.0,
      0.0, 0.0, 1.0, 0.0};
    return info;
  }

  sensor_msgs::msg::CameraInfo make_camera_info(const CameraParameters & parameters) const
  {
    return make_camera_info_msg(
      parameters, rgb_optical_frame_, color_width_, color_height_, now());
  }

  static void append_json_string(std::ostringstream & output, const std::string & value)
  {
    output << '"';
    for (const unsigned char character : value) {
      switch (character) {
        case '"':
          output << "\\\"";
          break;
        case '\\':
          output << "\\\\";
          break;
        case '\b':
          output << "\\b";
          break;
        case '\f':
          output << "\\f";
          break;
        case '\n':
          output << "\\n";
          break;
        case '\r':
          output << "\\r";
          break;
        case '\t':
          output << "\\t";
          break;
        default:
          if (character < 0x20) {
            output << "\\u00" << std::hex << std::setw(2) << std::setfill('0')
                   << static_cast<int>(character) << std::dec << std::setfill(' ');
          } else {
            output << static_cast<char>(character);
          }
      }
    }
    output << '"';
  }

  static void append_number(std::ostringstream & output, double value, bool & all_finite)
  {
    if (std::isfinite(value)) {
      output << value;
    } else {
      output << "null";
      all_finite = false;
    }
  }

  void append_robot_transform(
    std::ostringstream & output, const std::string & parent_frame,
    const std::string & child_frame,
    const XyzRpy & xyz_rpy, bool & all_finite) const
  {
    const tf2::Quaternion quaternion = make_quaternion(xyz_rpy);
    output << "{\"parent_frame\":";
    append_json_string(output, parent_frame);
    output << ",\"child_frame\":";
    append_json_string(output, child_frame);
    output << ",\"translation_m\":[";
    append_number(output, xyz_rpy[0], all_finite);
    output << ',';
    append_number(output, xyz_rpy[1], all_finite);
    output << ',';
    append_number(output, xyz_rpy[2], all_finite);
    output << "],\"rotation_rpy_rad\":[";
    append_number(output, xyz_rpy[3], all_finite);
    output << ',';
    append_number(output, xyz_rpy[4], all_finite);
    output << ',';
    append_number(output, xyz_rpy[5], all_finite);
    output << "],\"rotation_xyzw\":[";
    append_number(output, quaternion.x(), all_finite);
    output << ',';
    append_number(output, quaternion.y(), all_finite);
    output << ',';
    append_number(output, quaternion.z(), all_finite);
    output << ',';
    append_number(output, quaternion.w(), all_finite);
    output << "]}";
  }

  std::string serialize_robot_extrinsics() const
  {
    bool all_finite = true;
    std::ostringstream output;
    output.imbue(std::locale::classic());
    output << std::setprecision(std::numeric_limits<double>::max_digits10);
    output << "{\"schema\":";
    append_json_string(output, robot_extrinsics_schema_);
    output << ",\"source\":\"hc_tj_camera_bridge_static_transform_config\"";
    output << ",\"assumptions\":{\"head_1_rad\":0.0,\"head_2_rad\":0.0,";
    output << "\"camera_frame_is_mechanical_link\":true}";
    output << ",\"common_frame\":";
    append_json_string(output, robot_common_frame_);
    output << ",\"transforms\":[";
    append_robot_transform(
      output, robot_common_frame_, right_arm_base_frame_,
      zhi_to_right_arm_base_xyz_rpy_, all_finite);
    output << ',';
    append_robot_transform(
      output, robot_common_frame_, left_arm_base_frame_,
      zhi_to_left_arm_base_xyz_rpy_, all_finite);
    output << ',';
    append_robot_transform(
      output, robot_common_frame_, head_camera_frame_,
      zhi_to_head_camera_xyz_rpy_, all_finite);
    output << "],\"sensor_frames\":{\"mechanical_frame\":";
    append_json_string(output, head_camera_frame_);
    output << ",\"depth_optical_frame\":";
    append_json_string(output, depth_optical_frame_);
    output << ",\"rgb_optical_frame\":";
    append_json_string(output, rgb_optical_frame_);
    output << ",\"mechanical_to_depth_optical\":";
    append_robot_transform(
      output, head_camera_frame_, depth_optical_frame_,
      head_to_depth_optical_xyz_rpy_, all_finite);
    output << ",\"rgb_depth_calibration_topic\":";
    append_json_string(output, output_topic_);
    output << ",\"rgb_depth_direction\":";
    append_json_string(output, extrinsics_direction_);
    output << ",\"rgb_depth_translation_unit\":";
    append_json_string(output, translation_unit_);
    output << "}}";
    if (!all_finite) {
      throw std::invalid_argument("robot extrinsics contain non-finite values");
    }
    return output.str();
  }

  template<typename ArrayT>
  static void append_number_array(
    std::ostringstream & output, const ArrayT & values, bool & all_finite)
  {
    output << '[';
    for (std::size_t index = 0; index < values.size(); ++index) {
      if (index != 0) {
        output << ',';
      }
      append_number(output, values[index], all_finite);
    }
    output << ']';
  }

  std::pair<std::string, bool> serialize(const CameraParameters & parameters)
  {
    bool all_finite = true;
    std::ostringstream output;
    output.imbue(std::locale::classic());
    output << std::setprecision(std::numeric_limits<float>::max_digits10);

    output << "{\"schema\":";
    append_json_string(output, schema_);
    output << ",\"camera\":";
    append_json_string(output, camera_name_);
    output << ",\"source_topic\":";
    append_json_string(output, input_topic_);
    output << ",\"received_at_ros_time_ns\":" << get_clock()->now().nanoseconds();
    output << ",\"resolution\":{";
    output << "\"color\":{\"width\":" << color_width_
           << ",\"height\":" << color_height_ << "},";
    output << "\"depth\":{\"width\":" << depth_width_
           << ",\"height\":" << depth_height_ << "}}";

    output << ",\"rgb\":{\"fx\":";
    append_number(output, parameters.rgb_fx, all_finite);
    output << ",\"fy\":";
    append_number(output, parameters.rgb_fy, all_finite);
    output << ",\"cx\":";
    append_number(output, parameters.rgb_cx, all_finite);
    output << ",\"cy\":";
    append_number(output, parameters.rgb_cy, all_finite);
    output << ",\"distortion_order\":[\"k1\",\"k2\",\"p1\",\"p2\",\"k3\"],";
    output << "\"distortion_coefficients\":";
    append_number_array(output, parameters.rgb_distortion_coeffs, all_finite);
    output << '}';

    output << ",\"depth\":{\"fx\":";
    append_number(output, parameters.dep_fx, all_finite);
    output << ",\"fy\":";
    append_number(output, parameters.dep_fy, all_finite);
    output << ",\"cx\":";
    append_number(output, parameters.dep_cx, all_finite);
    output << ",\"cy\":";
    append_number(output, parameters.dep_cy, all_finite);
    output << ",\"distortion_order\":[\"k1\",\"k2\",\"p1\",\"p2\",\"k3\"],";
    output << "\"distortion_coefficients\":";
    append_number_array(output, parameters.dep_distortion_coeffs, all_finite);
    output << '}';

    output << ",\"rgb_depth_extrinsics\":{\"rotation_layout\":\"row_major\",";
    output << "\"rotation\":";
    append_number_array(output, parameters.rotation, all_finite);
    output << ",\"translation\":";
    append_number_array(output, parameters.translation, all_finite);
    output << ",\"translation_unit\":";
    append_json_string(output, translation_unit_);
    output << ",\"direction\":";
    append_json_string(output, extrinsics_direction_);
    output << "}}";

    return {output.str(), all_finite};
  }

  void on_parameters(const CameraParameters::ConstSharedPtr parameters)
  {
    const sensor_msgs::msg::CameraInfo info_msg = make_camera_info(*parameters);
    std::string legacy_payload;
    bool all_finite = true;
    if (publish_legacy_json_) {
      auto serialized = serialize(*parameters);
      legacy_payload = std::move(serialized.first);
      all_finite = serialized.second;
    }

    bool first_info = false;
    {
      std::lock_guard<std::mutex> lock(payload_mutex_);
      first_info = !has_camera_info_;
      cached_camera_info_ = info_msg;
      has_camera_info_ = true;
      if (publish_legacy_json_) {
        cached_payload_ = legacy_payload;
      }
    }

    camera_info_publisher_->publish(info_msg);
    if (publish_legacy_json_) {
      publish_legacy_calibration(legacy_payload);
    }
    if (publish_robot_static_tf_ && first_info) {
      publish_robot_static_transforms(parameters.get());
    }
    if (first_info) {
      RCLCPP_INFO(
        get_logger(), "Received camera calibration (%ux%u -> %s)",
        info_msg.width, info_msg.height, camera_info_topic_.c_str());
    }
    if (publish_legacy_json_ && !all_finite) {
      RCLCPP_WARN(
        get_logger(),
        "Camera calibration contains non-finite values; they were encoded as JSON null");
    }
  }

  void on_left_wrist_parameters(const CameraParameters::ConstSharedPtr parameters)
  {
    const sensor_msgs::msg::CameraInfo info_msg = make_camera_info_msg(
      *parameters, left_wrist_camera_frame_, wrist_color_width_, wrist_color_height_, now());
    bool first_info = false;
    {
      std::lock_guard<std::mutex> lock(payload_mutex_);
      first_info = !has_left_wrist_camera_info_;
      cached_left_wrist_camera_info_ = info_msg;
      has_left_wrist_camera_info_ = true;
    }
    if (left_wrist_camera_info_publisher_) {
      left_wrist_camera_info_publisher_->publish(info_msg);
    }
    if (first_info) {
      RCLCPP_INFO(
        get_logger(), "Received left wrist camera calibration (%ux%u -> %s)",
        info_msg.width, info_msg.height, left_wrist_camera_info_topic_.c_str());
    }
  }

  void on_right_wrist_parameters(const CameraParameters::ConstSharedPtr parameters)
  {
    const sensor_msgs::msg::CameraInfo info_msg = make_camera_info_msg(
      *parameters, right_wrist_camera_frame_, wrist_color_width_, wrist_color_height_, now());
    bool first_info = false;
    {
      std::lock_guard<std::mutex> lock(payload_mutex_);
      first_info = !has_right_wrist_camera_info_;
      cached_right_wrist_camera_info_ = info_msg;
      has_right_wrist_camera_info_ = true;
    }
    if (right_wrist_camera_info_publisher_) {
      right_wrist_camera_info_publisher_->publish(info_msg);
    }
    if (first_info) {
      RCLCPP_INFO(
        get_logger(), "Received right wrist camera calibration (%ux%u -> %s)",
        info_msg.width, info_msg.height, right_wrist_camera_info_topic_.c_str());
    }
  }

  void on_joint_states(const sensor_msgs::msg::JointState::ConstSharedPtr msg)
  {
    if (msg->name.empty() || msg->name.size() != msg->position.size()) {
      return;
    }
    std::unordered_map<std::string, double> positions;
    positions.reserve(msg->name.size());
    for (std::size_t i = 0; i < msg->name.size(); ++i) {
      if (!std::isfinite(msg->position[i])) {
        return;
      }
      positions[msg->name[i]] = msg->position[i];
    }

    builtin_interfaces::msg::Time stamp = msg->header.stamp;
    if (stamp.sec == 0 && stamp.nanosec == 0) {
      stamp = now();
    }

    auto extract_arm = [&positions](const char * suffix, std::array<double, 7> & out) {
      for (std::size_t idx = 0; idx < 7; ++idx) {
        const std::string name = "Joint" + std::to_string(idx + 1) + suffix;
        const auto it = positions.find(name);
        if (it == positions.end()) {
          return false;
        }
        out[idx] = it->second;
      }
      return true;
    };

    if (robot_model_ == "x1l") {
      const auto it_jgj = positions.find("JGJ_Joint");
      const auto it_qgj = positions.find("QGJ_Joint");
      const auto it_ygj = positions.find("YGJ_Joint");
      const auto it_qg = positions.find("QG_Joint");
      if (it_jgj == positions.end() || it_qgj == positions.end() ||
          it_ygj == positions.end() || it_qg == positions.end()) {
        return;
      }
      const tf2::Transform t_base_to_qg = compute_x1l_base_to_qg(
        it_jgj->second, it_qgj->second, it_ygj->second, it_qg->second);
      double jb = 0.0;
      double tb = 0.0;
      if (const auto it_jb = positions.find("JB_Joint"); it_jb != positions.end()) {
        jb = it_jb->second;
      }
      if (const auto it_tb = positions.find("TB_Joint"); it_tb != positions.end()) {
        tb = it_tb->second;
      }
      // X1L FK ends at TBXJ_Link (+X left, +Y up). Apply the mount correction
      // in the camera frame. The aligned images and CameraInfo share the RGB axes.
      head_extrinsics_publisher_->publish(
        to_transform_stamped(
          t_base_to_qg * compute_x1l_qg_to_head(jb, tb) * head_to_optical_tf_,
          stamp, base_frame_, rgb_optical_frame_));
      if (publish_wrist_extrinsics_) {
        std::array<double, 7> q_left{};
        if (left_wrist_extrinsics_publisher_ && extract_arm("_L", q_left)) {
          left_wrist_extrinsics_publisher_->publish(
            to_transform_stamped(
              t_base_to_qg * compute_x1l_qg_to_left_wrist_cam(q_left),
              stamp, base_frame_, left_wrist_camera_frame_));
        }
        std::array<double, 7> q_right{};
        if (right_wrist_extrinsics_publisher_ && extract_arm("_R", q_right)) {
          right_wrist_extrinsics_publisher_->publish(
            to_transform_stamped(
              t_base_to_qg * compute_x1l_qg_to_right_wrist_cam(q_right),
              stamp, base_frame_, right_wrist_camera_frame_));
        }
      }
      return;
    }

    const auto it_l1 = positions.find("leg_1");
    const auto it_l2 = positions.find("leg_2");
    const auto it_zhi = positions.find("zhi");
    if (it_l1 == positions.end() || it_l2 == positions.end() || it_zhi == positions.end()) {
      return;
    }

    const tf2::Transform t_base_to_zhi =
      compute_x1_base_to_zhi(it_l1->second, it_l2->second, it_zhi->second);

    double head_1 = 0.0;
    double head_2 = 0.0;
    if (const auto it_h1 = positions.find("head_1"); it_h1 != positions.end()) {
      head_1 = it_h1->second;
    }
    if (const auto it_h2 = positions.find("head_2"); it_h2 != positions.end()) {
      head_2 = it_h2->second;
    }
    tf2::Transform t_zhi_to_head;
    if (head_1 == 0.0 && head_2 == 0.0) {
      t_zhi_to_head = make_transform_xyz_rpy(zhi_to_head_camera_xyz_rpy_);
    } else {
      const tf2::Transform j_h1 = make_revolute_transform(
        -0.006, 0.0803, 0.4755, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, head_1);
      const tf2::Transform j_h2 = make_revolute_transform(
        0.0, 0.035, 0.0345, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, head_2);
      const tf2::Transform cam_fix = make_transform_xyz_rpy(
        {0.11923, -0.015001, 0.11155, -2.0944, 0.0, -1.5708});
      t_zhi_to_head = j_h1 * j_h2 * cam_fix;
    }
    head_extrinsics_publisher_->publish(
      to_transform_stamped(
        t_base_to_zhi * t_zhi_to_head, stamp, base_frame_, head_camera_frame_));

    if (publish_wrist_extrinsics_) {
      std::array<double, 7> q_left{};
      if (left_wrist_extrinsics_publisher_ && extract_arm("_L", q_left)) {
        const tf2::Transform t_base_to_left_cam =
          t_base_to_zhi *
          make_transform_xyz_rpy(zhi_to_left_arm_base_xyz_rpy_) *
          compute_x1_arm_fk_from_arm0(q_left) *
          make_transform_xyz_rpy(left_flange_to_wrist_camera_xyz_rpy_);
        left_wrist_extrinsics_publisher_->publish(
          to_transform_stamped(
            t_base_to_left_cam, stamp, base_frame_, left_wrist_camera_frame_));
      }

      std::array<double, 7> q_right{};
      if (right_wrist_extrinsics_publisher_ && extract_arm("_R", q_right)) {
        const tf2::Transform t_base_to_right_cam =
          t_base_to_zhi *
          make_transform_xyz_rpy(zhi_to_right_arm_base_xyz_rpy_) *
          compute_x1_arm_fk_from_arm0(q_right) *
          make_transform_xyz_rpy(right_flange_to_wrist_camera_xyz_rpy_);
        right_wrist_extrinsics_publisher_->publish(
          to_transform_stamped(
            t_base_to_right_cam, stamp, base_frame_, right_wrist_camera_frame_));
      }
    }
  }

  void publish_legacy_calibration(const std::string & payload)
  {
    if (!publisher_) {
      return;
    }
    std_msgs::msg::String output;
    output.data = payload;
    publisher_->publish(output);
  }

  void publish_legacy_extrinsics()
  {
    if (!legacy_extrinsics_publisher_) {
      return;
    }
    std_msgs::msg::String output;
    output.data = robot_extrinsics_payload_;
    legacy_extrinsics_publisher_->publish(output);
  }

  void publish_cached()
  {
    sensor_msgs::msg::CameraInfo info_msg;
    sensor_msgs::msg::CameraInfo left_info_msg;
    sensor_msgs::msg::CameraInfo right_info_msg;
    bool has_info = false;
    bool has_left_info = false;
    bool has_right_info = false;
    std::string payload;
    {
      std::lock_guard<std::mutex> lock(payload_mutex_);
      if (has_camera_info_) {
        info_msg = cached_camera_info_;
        has_info = true;
      }
      if (has_left_wrist_camera_info_) {
        left_info_msg = cached_left_wrist_camera_info_;
        has_left_info = true;
      }
      if (has_right_wrist_camera_info_) {
        right_info_msg = cached_right_wrist_camera_info_;
        has_right_info = true;
      }
      payload = cached_payload_;
    }
    const auto stamp = now();
    if (has_info) {
      info_msg.header.stamp = stamp;
      camera_info_publisher_->publish(info_msg);
    }
    if (has_left_info && left_wrist_camera_info_publisher_) {
      left_info_msg.header.stamp = stamp;
      left_wrist_camera_info_publisher_->publish(left_info_msg);
    }
    if (has_right_info && right_wrist_camera_info_publisher_) {
      right_info_msg.header.stamp = stamp;
      right_wrist_camera_info_publisher_->publish(right_info_msg);
    }
    if (publish_legacy_json_) {
      if (!payload.empty()) {
        publish_legacy_calibration(payload);
      }
      publish_legacy_extrinsics();
    }
  }

  std::string robot_model_{"x1"};
  std::string input_topic_;
  std::string camera_info_topic_;
  std::string left_wrist_camera_info_input_topic_;
  std::string left_wrist_camera_info_topic_;
  std::string right_wrist_camera_info_input_topic_;
  std::string right_wrist_camera_info_topic_;
  int wrist_color_width_{640};
  int wrist_color_height_{480};
  std::string output_topic_;
  std::string legacy_extrinsics_topic_;
  std::string schema_;
  std::string robot_extrinsics_topic_;
  std::string robot_extrinsics_schema_;
  std::string base_frame_;
  std::string joint_state_topic_;
  bool publish_wrist_extrinsics_{true};
  std::string left_wrist_extrinsics_topic_;
  std::string right_wrist_extrinsics_topic_;
  std::string left_wrist_camera_frame_;
  std::string right_wrist_camera_frame_;
  XyzRpy left_flange_to_wrist_camera_xyz_rpy_{};
  XyzRpy right_flange_to_wrist_camera_xyz_rpy_{};
  bool publish_legacy_json_{false};
  std::string camera_name_;
  std::string translation_unit_;
  std::string extrinsics_direction_;
  bool publish_robot_static_tf_;
  std::string robot_common_frame_;
  std::string right_arm_base_frame_;
  std::string left_arm_base_frame_;
  std::string head_camera_frame_;
  std::string depth_optical_frame_;
  std::string rgb_optical_frame_;
  XyzRpy zhi_to_right_arm_base_xyz_rpy_{};
  XyzRpy zhi_to_left_arm_base_xyz_rpy_{};
  XyzRpy zhi_to_head_camera_xyz_rpy_{};
  XyzRpy head_to_depth_optical_xyz_rpy_{};
  tf2::Transform head_to_optical_tf_;
  int color_width_;
  int color_height_;
  int depth_width_;
  int depth_height_;
  std::mutex payload_mutex_;
  sensor_msgs::msg::CameraInfo cached_camera_info_;
  sensor_msgs::msg::CameraInfo cached_left_wrist_camera_info_;
  sensor_msgs::msg::CameraInfo cached_right_wrist_camera_info_;
  bool has_camera_info_{false};
  bool has_left_wrist_camera_info_{false};
  bool has_right_wrist_camera_info_{false};
  std::string cached_payload_;
  std::string robot_extrinsics_payload_;
  rclcpp::Subscription<CameraParameters>::SharedPtr subscription_;
  rclcpp::Subscription<CameraParameters>::SharedPtr left_wrist_param_subscription_;
  rclcpp::Subscription<CameraParameters>::SharedPtr right_wrist_param_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_subscription_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr left_wrist_camera_info_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr right_wrist_camera_info_publisher_;
  rclcpp::Publisher<geometry_msgs::msg::TransformStamped>::SharedPtr head_extrinsics_publisher_;
  rclcpp::Publisher<geometry_msgs::msg::TransformStamped>::SharedPtr left_wrist_extrinsics_publisher_;
  rclcpp::Publisher<geometry_msgs::msg::TransformStamped>::SharedPtr right_wrist_extrinsics_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr legacy_extrinsics_publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_broadcaster_;
};

int main(int argc, char ** argv)
{
  std::shared_ptr<CameraCalibrationJsonBridge> node;
  {
    const int lock_fd = ::open("/tmp/hc_fastrtps_participant.lock", O_CREAT | O_RDWR, 0666);
    if (lock_fd >= 0) {
      (void)::flock(lock_fd, LOCK_EX);
    }
    rclcpp::init(argc, argv);
    node = std::make_shared<CameraCalibrationJsonBridge>();
    if (lock_fd >= 0) {
      (void)::flock(lock_fd, LOCK_UN);
      ::close(lock_fd);
    }
  }
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
