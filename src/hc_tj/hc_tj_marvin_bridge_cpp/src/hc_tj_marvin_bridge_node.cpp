#include "hc_tj_marvin_bridge_cpp/hc_tj_marvin_bridge_node.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cctype>
#include <cstdlib>
#include <filesystem>
#include <thread>

#include <nlohmann/json.hpp>
#include <sw/redis++/redis++.h>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "yaml-cpp/yaml.h"
#include "FxRobot.h"
#include "MarvinSDK.h"

namespace hc_tj_marvin_bridge {

namespace {

constexpr double kRad2Deg = 180.0 / M_PI;
constexpr double kDeg2Rad = M_PI / 180.0;

// 与 SDK redis_control_robot.cpp 中 action 30 的参数校验保持一致
constexpr int kServoJAction = 30;
constexpr int kServoJArmId = 3;
constexpr double kServoJMaxVelocityUpper = 90.0;
constexpr int kServoJTimeoutMsLower = 10;
constexpr int kServoJTimeoutMsUpper = 1000;
constexpr int kSpeedJAction = 26;
constexpr int kSpeedJArmId = 3;
constexpr double kSpeedJMaxVelocityUpper = 50.0;
constexpr int kArmModeVerifyAttempts = 20;
constexpr int kArmModeVerifyIntervalMs = 100;
constexpr double kMillimetersToMeters = 0.001;

int sdk_arm_index(char arm) {
  return std::toupper(static_cast<unsigned char>(arm)) == 'B' ? 1 : 0;
}

geometry_msgs::msg::Pose matrix_to_pose(const Matrix4& matrix) {
  geometry_msgs::msg::Pose pose;
  pose.position.x = matrix[0][3] * kMillimetersToMeters;
  pose.position.y = matrix[1][3] * kMillimetersToMeters;
  pose.position.z = matrix[2][3] * kMillimetersToMeters;

  const double trace = matrix[0][0] + matrix[1][1] + matrix[2][2];
  if (trace > 0.0) {
    const double s = 2.0 * std::sqrt(trace + 1.0);
    pose.orientation.w = 0.25 * s;
    pose.orientation.x = (matrix[2][1] - matrix[1][2]) / s;
    pose.orientation.y = (matrix[0][2] - matrix[2][0]) / s;
    pose.orientation.z = (matrix[1][0] - matrix[0][1]) / s;
  } else if (matrix[0][0] > matrix[1][1] && matrix[0][0] > matrix[2][2]) {
    const double s =
        2.0 * std::sqrt(1.0 + matrix[0][0] - matrix[1][1] - matrix[2][2]);
    pose.orientation.w = (matrix[2][1] - matrix[1][2]) / s;
    pose.orientation.x = 0.25 * s;
    pose.orientation.y = (matrix[0][1] + matrix[1][0]) / s;
    pose.orientation.z = (matrix[0][2] + matrix[2][0]) / s;
  } else if (matrix[1][1] > matrix[2][2]) {
    const double s =
        2.0 * std::sqrt(1.0 + matrix[1][1] - matrix[0][0] - matrix[2][2]);
    pose.orientation.w = (matrix[0][2] - matrix[2][0]) / s;
    pose.orientation.x = (matrix[0][1] + matrix[1][0]) / s;
    pose.orientation.y = 0.25 * s;
    pose.orientation.z = (matrix[1][2] + matrix[2][1]) / s;
  } else {
    const double s =
        2.0 * std::sqrt(1.0 + matrix[2][2] - matrix[0][0] - matrix[1][1]);
    pose.orientation.w = (matrix[1][0] - matrix[0][1]) / s;
    pose.orientation.x = (matrix[0][2] + matrix[2][0]) / s;
    pose.orientation.y = (matrix[1][2] + matrix[2][1]) / s;
    pose.orientation.z = 0.25 * s;
  }
  return pose;
}

std::vector<double> parse_double_list(const YAML::Node& node) {
  std::vector<double> out;
  if (!node || !node.IsSequence()) {
    return out;
  }
  for (const auto& item : node) {
    out.push_back(item.as<double>());
  }
  return out;
}

// 关节数组可嵌在 params 下。生产时间戳在外层单独校验。
bool extract_status_joints(const nlohmann::json& data, size_t count,
                           std::vector<double>& out) {
  if (data.is_array() && data.size() == count) {
    out.clear();
    for (size_t i = 0; i < count; ++i) {
      if (!data[i].is_number() || !std::isfinite(data[i].get<double>())) {
        return false;
      }
      out.push_back(data[i].get<double>());
    }
    return true;
  }
  if (!data.is_object()) {
    return false;
  }
  for (const char* key : {"joint", "joints", "position", "q"}) {
    const auto it = data.find(key);
    if (it != data.end() && it->is_array() && it->size() == count) {
      return extract_status_joints(*it, count, out);
    }
  }
  const auto params = data.find("params");
  if (params != data.end()) {
    return extract_status_joints(*params, count, out);
  }
  return false;
}

std::array<double, 7> parse_rest_j_pos7(const YAML::Node& node) {
  std::array<double, 7> out{};
  if (!node || !node.IsSequence() || node.size() != out.size()) {
    throw std::runtime_error("双臂 rest_j_pos 必须配置七个关节");
  }
  for (size_t i = 0; i < out.size(); ++i) {
    out[i] = node[i].as<double>();
    if (!std::isfinite(out[i])) throw std::runtime_error("rest_j_pos 必须为有限值");
  }
  return out;
}

std::vector<std::string> parse_string_list(const YAML::Node& node) {
  std::vector<std::string> out;
  if (!node || !node.IsSequence()) {
    return out;
  }
  for (const auto& item : node) {
    out.push_back(item.as<std::string>());
  }
  return out;
}

ArmSideConfig parse_arm_side(const YAML::Node& node) {
  ArmSideConfig cfg;
  if (!node) {
    return cfg;
  }
  if (node["sdk_arm"]) {
    const std::string arm = node["sdk_arm"].as<std::string>();
    cfg.sdk_arm = static_cast<char>(arm.empty() ? 'A' : arm[0]);
  }
  cfg.arm_joints = parse_string_list(node["arm_joints"]);
  cfg.rest_j_pos = parse_rest_j_pos7(node["rest_j_pos"]);
  if (const YAML::Node dyn = node["tool_dyn"]; dyn && dyn.IsSequence() && dyn.size() == 10) {
    for (size_t i = 0; i < 10; ++i) {
      cfg.tool_dyn[i] = dyn[i].as<double>();
    }
    cfg.has_tool_params = true;
  }
  if (const YAML::Node kine = node["tool_kine"]; kine && kine.IsSequence() && kine.size() == 6) {
    for (size_t i = 0; i < 6; ++i) {
      cfg.tool_kine[i] = kine[i].as<double>();
    }
  }
  return cfg;
}

bool arm_status_ok(const DCSS& dcss, bool left, bool right, const std::string& mode,
                   bool check_mode = true) {
  for (int a = 0; a < 2; ++a) {
    const auto& status = dcss.m_State[a];
    if (status.m_ERRCode == ARM_ERR_Emcy) return false;  // 只读侧物理急停也必须联动
    for (int j = 0; j < 7; ++j) {
      if (!std::isfinite(dcss.m_Out[a].m_FB_Joint_Pos[j])) return false;
    }
    if (!(a == 0 ? left : right)) continue;
    if (status.m_ERRCode != 0 || status.m_CurState == 100) return false;
    if (!check_mode) continue;
    const bool impedance = mode == "impedance";
    if (status.m_CurState != (impedance ? ARM_STATE_TORQ : ARM_STATE_POSITION) ||
        (impedance && dcss.m_In[a].m_ImpType != ARM_IMP_JOINT)) return false;
  }
  return true;
}

void sleep_ms(int ms) {
  std::this_thread::sleep_for(std::chrono::milliseconds(ms));
}

}  // namespace

HcTjMarvinBridgeNode::HcTjMarvinBridgeNode(const std::string& config_path)
    : Node("hc_tj_marvin_bridge") {
  std::string resolved_config = config_path;
  if (resolved_config.empty()) {
    this->declare_parameter<std::string>("hardware_config_path", "");
    resolved_config = this->get_parameter("hardware_config_path").as_string();
  }
  if (resolved_config.empty()) {
    const auto share_dir =
        ament_index_cpp::get_package_share_directory("hc_tj_marvin_bridge_cpp");
    resolved_config = share_dir + "/config/hardware.yaml";
  }

  connect_arms_ = this->declare_parameter<bool>("connect_arms", true);
  const bool enable_arms_control =
      this->declare_parameter<bool>("enable_arms_control", true);
  const bool enable_left_arm_control =
      this->declare_parameter<bool>("enable_left_arm_control", true);
  const bool enable_right_arm_control =
      this->declare_parameter<bool>("enable_right_arm_control", true);
  const bool enable_waist = this->declare_parameter<bool>("enable_waist", true);
  const bool enable_waist_control =
      this->declare_parameter<bool>("enable_waist_control", true);

  load_config(resolved_config);
  left_arm_control_enabled_ =
      connect_arms_ && enable_arms_control && enable_left_arm_control;
  right_arm_control_enabled_ =
      connect_arms_ && enable_arms_control && enable_right_arm_control;
  waist_cfg_.enabled = waist_cfg_.enabled && enable_waist;
  waist_control_enabled_ = waist_cfg_.enabled && enable_waist_control;

  // 必须在 launch 参数覆盖腰部开关之后构造发布列表。否则 waist:=false 时
  // published_joint_names_ 仍会残留 3 个腰部关节，publish_joint_states()
  // 会从空的 waist_values 越界读取。
  arm_joint_count_ = connect_arms_ ? all_joint_names_.size() : 0;
  published_joint_names_.clear();
  if (connect_arms_) {
    published_joint_names_ = all_joint_names_;
  }
  if (waist_cfg_.enabled) {
    published_joint_names_.insert(published_joint_names_.end(), waist_cfg_.joints.begin(),
                                  waist_cfg_.joints.end());
  }

  validate_waist_config();
  build_joint_name_map();

  if (!connect_arms_) {
    RCLCPP_WARN(this->get_logger(), "connect_arms=false，跳过 Marvin 连接（仅腰部调试模式）");
  } else {
    kinematics_ready_ = initialize_kinematics();
    if (!kinematics_ready_) {
      RCLCPP_ERROR(this->get_logger(), "运动学初始化失败，末端位姿将不发布");
    }
    if (!connect_robot()) {
      RCLCPP_ERROR(this->get_logger(), "Marvin 机器人连接失败，节点将继续运行但无法下发控制");
    }
    RCLCPP_INFO(this->get_logger(), "机械臂控制：左臂=%s，右臂=%s（关闭时仍上报反馈）",
                left_arm_control_enabled_ ? "开启" : "只读",
                right_arm_control_enabled_ ? "开启" : "只读");
  }

  setup_ros_interfaces();
  control_rate_hz_ = this->declare_parameter<double>("control_rate_hz", control_rate_hz_);
  if (!std::isfinite(control_rate_hz_) || control_rate_hz_ <= 0 || control_rate_hz_ > 1000)
    throw std::runtime_error("无效的状态发布频率");
  const auto period_ms = static_cast<int64_t>(1000.0 / control_rate_hz_);
  state_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(period_ms),
      std::bind(&HcTjMarvinBridgeNode::publish_joint_states, this));
  start_waist_thread();

  RCLCPP_INFO(this->get_logger(),
              "[hc_tj] Marvin 双臂桥接已启动，config: %s", resolved_config.c_str());
  RCLCPP_INFO(this->get_logger(),
              "joint_states %.0f Hz；启动自动回零=%s，手动复位用 /reset_robot",
              control_rate_hz_, auto_home_on_start_ ? "是" : "否");
  if (!waist_cfg_.enabled) {
    RCLCPP_INFO(this->get_logger(), "腰部集成关闭，joint_states 仅含 %zu 个双臂关节",
                arm_joint_count_);
  } else {
    RCLCPP_INFO(this->get_logger(),
                "腰部集成开启，joint_states 含 %zu 个关节（双臂 %zu + 腰部 %zu）",
                published_joint_names_.size(), arm_joint_count_, waist_cfg_.joints.size());
    if (waist_control_enabled_) {
      if (waist_cfg_.protocol == "speed_j") {
        RCLCPP_INFO(this->get_logger(),
                    "腰部控制开启：speed_j (action 26) -> redis %s:%d (%zu 路)，%.0fHz，"
                    "kp=%.2f，限速 %.1f deg/s",
                    waist_cfg_.redis_host.c_str(), waist_cfg_.redis_port,
                    waist_cfg_.channels.size(), waist_cfg_.command_rate_hz,
                    waist_cfg_.speed_j_kp, waist_cfg_.max_velocity_deg_s);
      } else {
        RCLCPP_INFO(this->get_logger(),
                    "腰部控制开启：servoJ (action 30) -> redis %s:%d/%s，%.0fHz，"
                    "限速 %.1f deg/s，看门狗 %d ms",
                    waist_cfg_.redis_host.c_str(), waist_cfg_.redis_port,
                    waist_cfg_.redis_key_command.c_str(), waist_cfg_.command_rate_hz,
                    waist_cfg_.max_velocity_deg_s, waist_cfg_.servo_timeout_ms);
      }
    } else {
      std::string status_keys;
      for (size_t i = 0; i < waist_cfg_.channels.size(); ++i) {
        if (i > 0) status_keys += ",";
        status_keys += waist_cfg_.channels[i].redis_key_status;
      }
      RCLCPP_INFO(this->get_logger(),
                  "腰部只读模式：从 redis %s:%d/[%s] 读取状态，不下发腰部命令",
                  waist_cfg_.redis_host.c_str(), waist_cfg_.redis_port,
                  status_keys.c_str());
    }
  }
}

HcTjMarvinBridgeNode::~HcTjMarvinBridgeNode() {
  cancel_waist();
  stop_waist_thread();
  if (state_timer_) {
    state_timer_->cancel();
    state_timer_.reset();
  }
  if (robot_connected_) {
    force_exit_all_drag();
    std::lock_guard<std::mutex> lock(sdk_mutex_);
    OnRelease();
    robot_connected_ = false;
    RCLCPP_INFO(this->get_logger(), "Marvin SDK 连接已释放");
  }
}

namespace {
YAML::Node merge_yaml_maps_recursive(const YAML::Node& base, const YAML::Node& override_node) {
  if (!override_node || override_node.IsNull()) {
    return YAML::Node(YAML::NodeType::Null);
  }
  if (base && base.IsMap() && override_node.IsMap()) {
    YAML::Node result = YAML::Clone(base);
    for (auto it = override_node.begin(); it != override_node.end(); ++it) {
      const std::string key = it->first.as<std::string>();
      if (key == "base_config") {
        continue;
      }
      if (it->second.IsNull()) {
        result.remove(key);
      } else if (result[key] && result[key].IsMap() && it->second.IsMap()) {
        result[key] = merge_yaml_maps_recursive(result[key], it->second);
      } else {
        result[key] = YAML::Clone(it->second);
      }
    }
    return result;
  }
  return YAML::Clone(override_node);
}

YAML::Node load_yaml_file_with_base(const std::filesystem::path& file_path, int depth = 0) {
  if (depth > 8) {
    throw std::runtime_error("YAML base_config inheritance depth exceeded: " + file_path.string());
  }
  YAML::Node current = YAML::LoadFile(file_path.string());
  if (!current || !current.IsMap() || !current["base_config"]) {
    return current;
  }
  std::filesystem::path base_path(current["base_config"].as<std::string>());
  if (base_path.is_relative()) {
    base_path = (file_path.parent_path() / base_path).lexically_normal();
  }
  YAML::Node base_node = load_yaml_file_with_base(base_path, depth + 1);
  return merge_yaml_maps_recursive(base_node, current);
}
}  // namespace

void HcTjMarvinBridgeNode::load_config(const std::string& config_path) {
  const YAML::Node root = [&]() -> YAML::Node {
    try {
      return load_yaml_file_with_base(std::filesystem::path(config_path));
    } catch (const std::exception& e) {
      throw std::runtime_error("Failed to load hardware config: " + config_path +
                               " error: " + e.what());
    }
  }();

  if (root["robot_ip"] && root["robot_ip"].IsSequence() && root["robot_ip"].size() >= 4) {
    for (size_t i = 0; i < 4; ++i) {
      robot_ip_[i] = static_cast<unsigned char>(root["robot_ip"][i].as<int>());
    }
  }

  hw_control_mode_ =
      root["control_mode"] ? root["control_mode"].as<std::string>() : "position";
  joint_vel_ratio_ = root["joint_vel_ratio"] ? root["joint_vel_ratio"].as<int>() : 100;
  joint_acc_ratio_ = root["joint_acc_ratio"] ? root["joint_acc_ratio"].as<int>() : 100;
  control_rate_hz_ =
      root["control_rate_hz"] ? root["control_rate_hz"].as<double>() : 100.0;
  reset_interpolation_steps_ =
      root["reset_interpolation_steps"] ? root["reset_interpolation_steps"].as<int>() : 100;
  reset_interpolation_ms_ =
      root["reset_interpolation_ms"] ? root["reset_interpolation_ms"].as<int>() : 5;
  auto_home_on_start_ =
      root["auto_home_on_start"] ? root["auto_home_on_start"].as<bool>() : false;
  arm_home_tolerance_deg_ =
      root["arm_home_tolerance_deg"] ? root["arm_home_tolerance_deg"].as<double>() : 2.0;
  if (!std::isfinite(arm_home_tolerance_deg_) || arm_home_tolerance_deg_ <= 0.0 ||
      arm_home_tolerance_deg_ > 10.0) {
    throw std::runtime_error("arm_home_tolerance_deg 必须在 (0, 10] 度范围内");
  }
  arm_home_velocity_deg_s_ =
      root["arm_home_velocity_deg_s"] ? root["arm_home_velocity_deg_s"].as<double>() : 12.0;
  if (!std::isfinite(arm_home_velocity_deg_s_) || arm_home_velocity_deg_s_ <= 0.0 ||
      arm_home_velocity_deg_s_ > 120.0) {
    throw std::runtime_error("arm_home_velocity_deg_s 必须在 (0, 120] deg/s 范围内");
  }
  if (reset_interpolation_ms_ <= 0 || reset_interpolation_steps_ <= 0) {
    throw std::runtime_error("回零插值周期和步数必须为正");
  }
  kinematics_config_path_ =
      root["kinematics_config_path"]
          ? root["kinematics_config_path"].as<std::string>()
          : "CommonConfig/ccs_m6_40.MvKDCfg";
  const std::filesystem::path kinematics_path(kinematics_config_path_);
  if (kinematics_path.is_relative()) {
    const char* marvin_sdk_path = std::getenv("MARVIN_SDK_PATH");
    if (marvin_sdk_path == nullptr || marvin_sdk_path[0] == '\0') {
      throw std::runtime_error(
          "MARVIN_SDK_PATH is required when kinematics_config_path is relative");
    }
    kinematics_config_path_ =
        (std::filesystem::path(marvin_sdk_path) / kinematics_path).lexically_normal().string();
  }

  all_joint_names_ = parse_string_list(root["all_joint_names"]);
  left_cfg_ = parse_arm_side(root["left_arm"]);
  right_cfg_ = parse_arm_side(root["right_arm"]);

  if (const YAML::Node waist = root["waist"]) {
    waist_cfg_.protocol =
        waist["protocol"] ? waist["protocol"].as<std::string>() : "servoj";
    if (waist["redis_host"]) {
      waist_cfg_.redis_host = waist["redis_host"].as<std::string>();
    }
    if (waist["redis_port"]) {
      waist_cfg_.redis_port = waist["redis_port"].as<int>();
    }
    if (waist["command_rate_hz"]) {
      waist_cfg_.command_rate_hz = waist["command_rate_hz"].as<double>();
    }
    if (waist["max_velocity_deg_s"]) {
      waist_cfg_.max_velocity_deg_s = waist["max_velocity_deg_s"].as<double>();
    }
    if (waist["speed_j_kp"]) {
      waist_cfg_.speed_j_kp = waist["speed_j_kp"].as<double>();
    }
    if (waist["speed_j_deadband_deg"]) {
      waist_cfg_.speed_j_deadband_deg = waist["speed_j_deadband_deg"].as<double>();
    }
    if (waist["servo_timeout_ms"]) {
      waist_cfg_.servo_timeout_ms = waist["servo_timeout_ms"].as<int>();
    }
    if (waist["cmd_timeout_sec"]) {
      waist_cfg_.cmd_timeout_sec = waist["cmd_timeout_sec"].as<double>();
    }
    if (waist["state_timeout_sec"]) {
      waist_cfg_.state_timeout_sec = waist["state_timeout_sec"].as<double>();
    }
    if (waist["status_in_degrees"]) {
      waist_cfg_.status_in_degrees = waist["status_in_degrees"].as<bool>();
    }
    if (waist["home_timeout_sec"]) {
      waist_cfg_.home_timeout_sec = waist["home_timeout_sec"].as<double>();
    }
    if (waist["home_tolerance_deg"]) {
      waist_cfg_.home_tolerance_deg = waist["home_tolerance_deg"].as<double>();
    }

    waist_cfg_.channels.clear();
    if (const YAML::Node channels = waist["channels"]; channels && channels.IsSequence()) {
      waist_cfg_.joints.clear();
      waist_cfg_.limit_lower_deg.clear();
      waist_cfg_.limit_upper_deg.clear();
      waist_cfg_.rest_j_pos_deg.clear();
      bool all_have_rest = true;
      for (const auto& ch_node : channels) {
        WaistChannelConfig ch;
        ch.name = ch_node["name"] ? ch_node["name"].as<std::string>() : "waist";
        ch.joints = parse_string_list(ch_node["joints"]);
        ch.redis_key_command = ch_node["redis_key_command"]
                                   ? ch_node["redis_key_command"].as<std::string>()
                                   : "";
        ch.redis_key_status = ch_node["redis_key_status"]
                                  ? ch_node["redis_key_status"].as<std::string>()
                                  : "";
        ch.limit_lower_deg = parse_double_list(ch_node["joint_limits_lower_deg"]);
        ch.limit_upper_deg = parse_double_list(ch_node["joint_limits_upper_deg"]);
        const auto rest_rad = parse_double_list(ch_node["rest_j_pos"]);
        for (const double rad : rest_rad) {
          ch.rest_j_pos_deg.push_back(rad * kRad2Deg);
        }
        if (rest_rad.size() != ch.joints.size()) {
          all_have_rest = false;
        }
        waist_cfg_.joints.insert(waist_cfg_.joints.end(), ch.joints.begin(), ch.joints.end());
        waist_cfg_.limit_lower_deg.insert(waist_cfg_.limit_lower_deg.end(),
                                          ch.limit_lower_deg.begin(),
                                          ch.limit_lower_deg.end());
        waist_cfg_.limit_upper_deg.insert(waist_cfg_.limit_upper_deg.end(),
                                          ch.limit_upper_deg.begin(),
                                          ch.limit_upper_deg.end());
        waist_cfg_.channels.push_back(std::move(ch));
      }
      if (all_have_rest) {
        for (const auto& ch : waist_cfg_.channels) {
          waist_cfg_.rest_j_pos_deg.insert(waist_cfg_.rest_j_pos_deg.end(),
                                           ch.rest_j_pos_deg.begin(),
                                           ch.rest_j_pos_deg.end());
        }
      }
      waist_cfg_.enabled =
          waist["enabled"] ? waist["enabled"].as<bool>() : !waist_cfg_.joints.empty();
    } else {
      waist_cfg_.joints = parse_string_list(waist["joints"]);
      waist_cfg_.enabled =
          waist["enabled"] ? waist["enabled"].as<bool>() : !waist_cfg_.joints.empty();
      if (waist["redis_key_command"]) {
        waist_cfg_.redis_key_command = waist["redis_key_command"].as<std::string>();
      }
      if (waist["redis_key_status"]) {
        waist_cfg_.redis_key_status = waist["redis_key_status"].as<std::string>();
      }
      waist_cfg_.limit_lower_deg = parse_double_list(waist["joint_limits_lower_deg"]);
      waist_cfg_.limit_upper_deg = parse_double_list(waist["joint_limits_upper_deg"]);
      for (const double rad : parse_double_list(waist["rest_j_pos"])) {
        waist_cfg_.rest_j_pos_deg.push_back(rad * kRad2Deg);
      }
      if (!waist_cfg_.joints.empty()) {
        WaistChannelConfig ch;
        ch.name = "waist";
        ch.joints = waist_cfg_.joints;
        ch.redis_key_command = waist_cfg_.redis_key_command;
        ch.redis_key_status = waist_cfg_.redis_key_status;
        ch.limit_lower_deg = waist_cfg_.limit_lower_deg;
        ch.limit_upper_deg = waist_cfg_.limit_upper_deg;
        ch.rest_j_pos_deg = waist_cfg_.rest_j_pos_deg;
        waist_cfg_.channels.push_back(std::move(ch));
      }
    }
  }
  if (waist_cfg_.joints.empty()) {
    waist_cfg_.enabled = false;
  }

  waist_state_rad_.assign(waist_cfg_.joints.size(), 0.0);
  waist_target_deg_.assign(waist_cfg_.joints.size(), 0.0);

  if (const YAML::Node sm = root["command_smoothing"]; sm && sm.IsMap()) {
    if (sm["enabled"]) {
      smoother_cfg_.enabled = sm["enabled"].as<bool>();
    }
    if (sm["input_topic"]) {
      smoother_cfg_.input_topic = sm["input_topic"].as<std::string>();
    }
    if (sm["time_constant"]) {
      smoother_cfg_.limits.time_constant = sm["time_constant"].as<double>();
    }
    if (sm["max_velocity"]) {
      smoother_cfg_.limits.max_velocity = sm["max_velocity"].as<double>();
    }
    if (sm["max_acceleration"]) {
      smoother_cfg_.limits.max_acceleration = sm["max_acceleration"].as<double>();
    }
    if (sm["deadband"]) {
      smoother_cfg_.limits.deadband = sm["deadband"].as<double>();
    }
    if (sm["braking_damping"]) {
      smoother_cfg_.limits.braking_damping = sm["braking_damping"].as<double>();
    }
    if (sm["input_timeout"]) {
      smoother_cfg_.input_timeout = sm["input_timeout"].as<double>();
    }
    if (sm["input_stop_timeout"]) {
      smoother_cfg_.input_stop_timeout = sm["input_stop_timeout"].as<double>();
    }
    if (sm["feedback_resync_threshold"]) {
      smoother_cfg_.feedback_resync_threshold = sm["feedback_resync_threshold"].as<double>();
    }
    if (sm["max_input_publishers"]) {
      smoother_cfg_.max_input_publishers = sm["max_input_publishers"].as<int>();
    }
  }
  smoother_cfg_.limits.validate();
  if (!std::isfinite(smoother_cfg_.input_timeout) || smoother_cfg_.input_timeout <= 0.0 ||
      !std::isfinite(smoother_cfg_.input_stop_timeout) ||
      smoother_cfg_.input_stop_timeout < smoother_cfg_.input_timeout ||
      !std::isfinite(smoother_cfg_.feedback_resync_threshold) ||
      smoother_cfg_.feedback_resync_threshold <= 0.0) {
    throw std::runtime_error("command_smoothing 超时或重同步阈值配置无效");
  }
  smoother_.set_limits(smoother_cfg_.limits);
  smoother_target_names_.reserve(24);
  smoother_target_positions_.reserve(24);
  smoother_measured_cache_.reserve(24);
}

void HcTjMarvinBridgeNode::validate_waist_config() const {
  if (!waist_cfg_.enabled) {
    return;
  }
  if (waist_cfg_.protocol != "servoj" && waist_cfg_.protocol != "speed_j") {
    throw std::runtime_error("waist.protocol 必须为 'servoj' 或 'speed_j'，当前 " +
                             waist_cfg_.protocol);
  }
  if (waist_cfg_.channels.empty()) {
    throw std::runtime_error("waist.channels 不能为空");
  }
  for (const auto& ch : waist_cfg_.channels) {
    if (ch.joints.empty() || ch.redis_key_status.empty() || ch.redis_key_command.empty()) {
      throw std::runtime_error("waist.channels[" + ch.name + "] 缺少 joints / redis_key");
    }
    if (ch.limit_lower_deg.size() != ch.joints.size() ||
        ch.limit_upper_deg.size() != ch.joints.size()) {
      throw std::runtime_error("waist.channels[" + ch.name +
                               "] 限位数组长度必须与 joints 一致");
    }
  }
  if (waist_cfg_.protocol == "servoj") {
    if (!(waist_cfg_.max_velocity_deg_s > 0.0 &&
          waist_cfg_.max_velocity_deg_s <= kServoJMaxVelocityUpper)) {
      throw std::runtime_error(
          "waist.max_velocity_deg_s 必须在 (0, " + std::to_string(kServoJMaxVelocityUpper) +
          "] 内（SDK action 30 限制），当前 " +
          std::to_string(waist_cfg_.max_velocity_deg_s));
    }
    if (waist_cfg_.servo_timeout_ms < kServoJTimeoutMsLower ||
        waist_cfg_.servo_timeout_ms > kServoJTimeoutMsUpper) {
      throw std::runtime_error(
          "waist.servo_timeout_ms 必须在 [" + std::to_string(kServoJTimeoutMsLower) + ", " +
          std::to_string(kServoJTimeoutMsUpper) + "] 内（SDK action 30 限制），当前 " +
          std::to_string(waist_cfg_.servo_timeout_ms));
    }
  } else {
    if (!(waist_cfg_.max_velocity_deg_s > 0.0 &&
          waist_cfg_.max_velocity_deg_s <= kSpeedJMaxVelocityUpper)) {
      throw std::runtime_error(
          "waist.max_velocity_deg_s (speed_j) 必须在 (0, " +
          std::to_string(kSpeedJMaxVelocityUpper) + "] 内，当前 " +
          std::to_string(waist_cfg_.max_velocity_deg_s));
    }
    if (!std::isfinite(waist_cfg_.speed_j_kp) || !std::isfinite(waist_cfg_.speed_j_deadband_deg) ||
        waist_cfg_.speed_j_kp <= 0.0 || waist_cfg_.speed_j_deadband_deg < 0.0) {
      throw std::runtime_error("waist.speed_j_kp 必须为正且 deadband 非负");
    }
  }
  const size_t n = waist_cfg_.joints.size();
  if (waist_cfg_.limit_lower_deg.size() != n || waist_cfg_.limit_upper_deg.size() != n) {
    throw std::runtime_error("waist.joint_limits_*_deg 长度必须与 waist.joints 一致");
  }
  if (!waist_cfg_.rest_j_pos_deg.empty() && waist_cfg_.rest_j_pos_deg.size() != n) {
    throw std::runtime_error("waist.rest_j_pos 长度必须与 waist.joints 一致");
  }
  for (size_t i = 0; i < waist_cfg_.rest_j_pos_deg.size(); ++i) {
    const double v = waist_cfg_.rest_j_pos_deg[i];
    if (!std::isfinite(v) || v < waist_cfg_.limit_lower_deg[i] || v > waist_cfg_.limit_upper_deg[i]) {
      throw std::runtime_error("waist.rest_j_pos 的 " + waist_cfg_.joints[i] + " = " +
                               std::to_string(v) + "° 超出限位 [" +
                               std::to_string(waist_cfg_.limit_lower_deg[i]) + ", " +
                               std::to_string(waist_cfg_.limit_upper_deg[i]) + "]");
    }
  }
  for (double v : {waist_cfg_.cmd_timeout_sec, waist_cfg_.state_timeout_sec,
                   waist_cfg_.home_timeout_sec, waist_cfg_.home_tolerance_deg}) {
    if (!std::isfinite(v) || v <= 0.0) throw std::runtime_error("腰部超时与回零容差必须为正且有限");
  }
  for (size_t i = 0; i < n; ++i) {
    if (!std::isfinite(waist_cfg_.limit_lower_deg[i]) ||
        !std::isfinite(waist_cfg_.limit_upper_deg[i]) ||
        waist_cfg_.limit_lower_deg[i] >= waist_cfg_.limit_upper_deg[i]) {
      throw std::runtime_error("腰部关节限位无效");
    }
  }
  if (!std::isfinite(waist_cfg_.command_rate_hz) || waist_cfg_.command_rate_hz <= 0.0) {
    throw std::runtime_error("waist.command_rate_hz 必须为正");
  }
  if (waist_cfg_.protocol == "servoj") {
    const double period_ms = 1000.0 / waist_cfg_.command_rate_hz;
    if (period_ms * 3.0 > waist_cfg_.servo_timeout_ms) {
      RCLCPP_WARN(this->get_logger(),
                  "腰部下发周期 %.1fms 相对看门狗 %dms 余量不足，调度抖动可能误触发伺服失活",
                  period_ms, waist_cfg_.servo_timeout_ms);
    }
  }
}

void HcTjMarvinBridgeNode::build_joint_name_map() {
  joint_name_map_.clear();
  const std::vector<std::pair<std::string, const ArmSideConfig*>> sides = {
      {"left", &left_cfg_}, {"right", &right_cfg_}};
  for (const auto& [side, cfg_ptr] : sides) {
    for (size_t i = 0; i < cfg_ptr->arm_joints.size(); ++i) {
      joint_name_map_[cfg_ptr->arm_joints[i]] = {side, static_cast<int>(i)};
    }
  }
  waist_joint_set_.clear();
  waist_joint_set_.insert(waist_cfg_.joints.begin(), waist_cfg_.joints.end());
}

bool HcTjMarvinBridgeNode::initialize_kinematics() {
  FX_INT32L type[2]{};
  FX_DOUBLE gravity[2][3]{};
  FX_DOUBLE dh[2][8][4]{};
  FX_DOUBLE pnva[2][7][4]{};
  FX_DOUBLE boundary[2][4][3]{};
  FX_DOUBLE mass[2][7]{};
  FX_DOUBLE mass_center[2][7][3]{};
  FX_DOUBLE inertia[2][7][6]{};

  std::vector<char> config_path(kinematics_config_path_.begin(),
                                kinematics_config_path_.end());
  config_path.push_back('\0');
  if (LOADMvCfg(config_path.data(), type, gravity, dh, pnva, boundary, mass,
                mass_center, inertia) != FX_TRUE) {
    RCLCPP_ERROR(this->get_logger(), "无法加载运动学配置: %s",
                 kinematics_config_path_.c_str());
    return false;
  }

  for (int arm = 0; arm < 2; ++arm) {
    if (FX_Robot_Init_Type(arm, type[arm]) != FX_TRUE ||
        FX_Robot_Init_Kine(arm, dh[arm]) != FX_TRUE ||
        FX_Robot_Init_Lmt(arm, pnva[arm], boundary[arm]) != FX_TRUE) {
      RCLCPP_ERROR(this->get_logger(), "SDK %c 臂运动学参数初始化失败",
                   arm == 0 ? 'A' : 'B');
      return false;
    }
    FX_Robot_Tool_Rmv(arm);
  }

  // 厂商 SDK 默认会在每次正运动学时打印
  // [FxRobot - FX_Robot_Kine_Piolt]。状态发布以 100 Hz 对双臂各算一次，
  // 会造成约 200 行/秒的无意义刷屏；关闭日志不影响运动学计算。
  FX_LOG_SWITCH(0);

  RCLCPP_INFO(this->get_logger(), "双臂运动学已初始化: %s",
              kinematics_config_path_.c_str());
  return true;
}

bool HcTjMarvinBridgeNode::connect_robot() {
  OnLocalLogOff();

  const bool init = OnLinkTo(robot_ip_[0], robot_ip_[1], robot_ip_[2], robot_ip_[3]);
  if (!init) {
    RCLCPP_ERROR(this->get_logger(),
                 "无法连接到 Marvin 控制器 %d.%d.%d.%d（端口可能被占用）",
                 robot_ip_[0], robot_ip_[1], robot_ip_[2], robot_ip_[3]);
    return false;
  }

  sleep_ms(200);
  const bool any_arm_control =
      left_arm_control_enabled_ || right_arm_control_enabled_;
  DCSS initial{};
  if (!OnGetBuf(&initial) || !arm_status_ok(initial, left_arm_control_enabled_,
                                           right_arm_control_enabled_, hw_control_mode_, false)) {
    RCLCPP_ERROR(this->get_logger(), "Marvin 启动反馈异常，禁止自动清错和切换模式");
    OnRelease();
    return false;
  }

  robot_connected_ = true;
  if (any_arm_control && !setup_control_mode()) {
    RCLCPP_ERROR(this->get_logger(), "Marvin 控制模式指令提交失败，终止启动");
    OnRelease();
    robot_connected_ = false;
    return false;
  }

  int motion_tag = 0;
  int frame_update = 0;
  DCSS dcss{};
  for (int i = 0; i < 10; ++i) {
    {
      std::lock_guard<std::mutex> lock(sdk_mutex_);
      OnGetBuf(&dcss);
    }
    if (dcss.m_Out[0].m_OutFrameSerial != 0 &&
        frame_update != dcss.m_Out[0].m_OutFrameSerial) {
      motion_tag++;
      frame_update = dcss.m_Out[0].m_OutFrameSerial;
    }
    sleep_ms(100);
  }

  if (motion_tag == 0) {
    RCLCPP_ERROR(this->get_logger(), "Marvin UDP 数据通道未就绪，请检查网络与防火墙");
    OnRelease();
    robot_connected_ = false;
    return false;
  }

  if (any_arm_control && !verify_control_mode()) {
    RCLCPP_ERROR(this->get_logger(), "Marvin 控制模式反馈验证失败，禁止回零和外部控制");
    OnRelease();
    robot_connected_ = false;
    return false;
  }

  RCLCPP_INFO(this->get_logger(), "Marvin 机器人连接成功 (%d.%d.%d.%d)",
              robot_ip_[0], robot_ip_[1], robot_ip_[2], robot_ip_[3]);
  return true;
}

bool HcTjMarvinBridgeNode::setup_control_mode() {
  if (!robot_connected_) {
    return false;
  }

  std::lock_guard<std::mutex> lock(sdk_mutex_);
  bool ok = true;
  const bool apply_left_tool = left_arm_control_enabled_ && left_cfg_.has_tool_params;
  const bool apply_right_tool = right_arm_control_enabled_ && right_cfg_.has_tool_params;
  if (apply_left_tool || apply_right_tool) {
    ok = OnClearSet() && ok;
    if (apply_left_tool) {
      ok = OnSetTool_A(left_cfg_.tool_kine.data(), left_cfg_.tool_dyn.data()) && ok;
      RCLCPP_INFO(this->get_logger(), "已下发左臂 (Arm A) 工具动力学参数: mass=%.3f kg",
                  left_cfg_.tool_dyn[0]);
    }
    if (apply_right_tool) {
      ok = OnSetTool_B(right_cfg_.tool_kine.data(), right_cfg_.tool_dyn.data()) && ok;
      RCLCPP_INFO(this->get_logger(), "已下发右臂 (Arm B) 工具动力学参数: mass=%.3f kg",
                  right_cfg_.tool_dyn[0]);
    }
    ok = OnSetSend() && ok;
    sleep_ms(200);
  }
  ok = OnClearSet() && ok;
  if (hw_control_mode_ == "impedance") {
    double k[7] = {8.0, 8.0, 7.0, 6.0, 4.0, 3.0, 2.0};
    double d[7] = {0.25, 0.25, 0.25, 0.20, 0.15, 0.12, 0.10};
#ifdef HC_TJ_MARVIN_SDK_100343
    if (left_arm_control_enabled_) {
      ok = OnSetJointLmt_A(joint_vel_ratio_, joint_acc_ratio_) && ok;
      ok = OnSetJointKD_A(k, d) && ok;
    }
    if (right_arm_control_enabled_) {
      ok = OnSetJointLmt_B(joint_vel_ratio_, joint_acc_ratio_) && ok;
      ok = OnSetJointKD_B(k, d) && ok;
    }
    ok = OnSetSend() && ok;
    sleep_ms(200);
    ok = OnClearSet() && ok;
    if (left_arm_control_enabled_) {
      ok = OnSetTargetState_A(ARM_STATE_TORQ) && ok;
      ok = OnSetImpType_A(ARM_IMP_JOINT) && ok;
    }
    if (right_arm_control_enabled_) {
      ok = OnSetTargetState_B(ARM_STATE_TORQ) && ok;
      ok = OnSetImpType_B(ARM_IMP_JOINT) && ok;
    }
    RCLCPP_INFO(this->get_logger(), "已提交启用机械臂的关节阻抗模式 (100343 两步切换)，速度/加速度 %d%%",
                joint_vel_ratio_);
#else
    if (left_arm_control_enabled_) {
      ok = OnSetTargetState_A(ARM_STATE_TORQ) && ok;
      ok = OnSetImpType_A(ARM_IMP_JOINT) && ok;
      ok = OnSetJointKD_A(k, d) && ok;
      ok = OnSetJointLmt_A(joint_vel_ratio_, joint_acc_ratio_) && ok;
    }
    if (right_arm_control_enabled_) {
      ok = OnSetTargetState_B(ARM_STATE_TORQ) && ok;
      ok = OnSetImpType_B(ARM_IMP_JOINT) && ok;
      ok = OnSetJointKD_B(k, d) && ok;
      ok = OnSetJointLmt_B(joint_vel_ratio_, joint_acc_ratio_) && ok;
    }
    RCLCPP_INFO(this->get_logger(), "已提交启用机械臂的关节阻抗模式，速度/加速度 %d%%",
                joint_vel_ratio_);
#endif
  } else {
    if (left_arm_control_enabled_) {
      ok = OnSetTargetState_A(ARM_STATE_POSITION) && ok;
      ok = OnSetJointLmt_A(joint_vel_ratio_, joint_acc_ratio_) && ok;
    }
    if (right_arm_control_enabled_) {
      ok = OnSetTargetState_B(ARM_STATE_POSITION) && ok;
      ok = OnSetJointLmt_B(joint_vel_ratio_, joint_acc_ratio_) && ok;
    }
    RCLCPP_INFO(this->get_logger(), "已提交启用机械臂的位置跟随模式，速度/加速度 %d%%",
                joint_vel_ratio_);
  }
  ok = OnSetSend() && ok;
  return ok;
}

bool HcTjMarvinBridgeNode::verify_control_mode() {
  const bool impedance = hw_control_mode_ == "impedance";
  const int expected_state = impedance ? ARM_STATE_TORQ : ARM_STATE_POSITION;
  for (int attempt = 0; attempt < kArmModeVerifyAttempts; ++attempt) {
    DCSS dcss{};
    {
      std::lock_guard<std::mutex> lock(sdk_mutex_);
      OnGetBuf(&dcss);
    }
    const bool arm_a_ok = !left_arm_control_enabled_ ||
        (dcss.m_State[0].m_ERRCode == 0 &&
         dcss.m_State[0].m_CurState == expected_state &&
         (!impedance || dcss.m_In[0].m_ImpType == ARM_IMP_JOINT));
    const bool arm_b_ok = !right_arm_control_enabled_ ||
        (dcss.m_State[1].m_ERRCode == 0 &&
         dcss.m_State[1].m_CurState == expected_state &&
         (!impedance || dcss.m_In[1].m_ImpType == ARM_IMP_JOINT));
    if (arm_a_ok && arm_b_ok) {
      RCLCPP_INFO(this->get_logger(), "启用机械臂的%s反馈验证通过（State=%d%s）",
                  impedance ? "关节阻抗模式" : "位置模式", expected_state,
                  impedance ? ", ImpType=1" : "");
      return true;
    }
    sleep_ms(kArmModeVerifyIntervalMs);
  }

  DCSS dcss{};
  {
    std::lock_guard<std::mutex> lock(sdk_mutex_);
    OnGetBuf(&dcss);
  }
  RCLCPP_ERROR(this->get_logger(),
               "控制模式验证失败：A(ERR=%d, State=%d, ImpType=%d)，"
               "B(ERR=%d, State=%d, ImpType=%d)，期望 State=%d%s",
               dcss.m_State[0].m_ERRCode, dcss.m_State[0].m_CurState,
               dcss.m_In[0].m_ImpType, dcss.m_State[1].m_ERRCode,
               dcss.m_State[1].m_CurState, dcss.m_In[1].m_ImpType,
               expected_state, impedance ? ", ImpType=1" : "");
  return false;
}

void HcTjMarvinBridgeNode::publish_hardware_ready(bool ready) {
  hardware_ready_.store(ready);
  if (!hardware_ready_pub_) {
    return;
  }
  std_msgs::msg::Bool msg;
  msg.data = ready;
  hardware_ready_pub_->publish(msg);
}

void HcTjMarvinBridgeNode::setup_ros_interfaces() {
  const std::string joint_states_topic =
      this->declare_parameter<std::string>("joint_states_topic", "/observation/joint_states");
  const std::string ee_poses_topic =
      this->declare_parameter<std::string>("ee_poses_topic", "/observation/ee_poses");
  const std::string ee_wrench_topic =
      this->declare_parameter<std::string>("ee_wrench_topic", "/observation/ee_wrenches");
  const std::string default_cmd_topic =
      smoother_cfg_.enabled ? smoother_cfg_.input_topic : "/control/joint_cmd";
  joint_cmd_topic_ =
      this->declare_parameter<std::string>("joint_cmd_topic", default_cmd_topic);
  const std::string hardware_ready_topic =
      this->declare_parameter<std::string>("hardware_ready_topic", "/status/hardware/ready");
  const std::string emergency_stop_topic =
      this->declare_parameter<std::string>("emergency_stop_topic", "/control/emergency_stop");
  const std::string base_command_topic =
      this->declare_parameter<std::string>("base_command_topic", "/action/base/command");
  const std::string drag_command_topic =
      this->declare_parameter<std::string>("drag_command_topic", "/control/arms/drag");
  const std::string drag_status_topic =
      this->declare_parameter<std::string>("drag_status_topic", "/status/arms/drag");

  joint_state_pub_ =
      this->create_publisher<sensor_msgs::msg::JointState>(joint_states_topic, 10);
  ee_pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseArray>(
      ee_poses_topic, 10);
  ee_wrench_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(
      ee_wrench_topic, 10);
  joint_cmd_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
      joint_cmd_topic_, rclcpp::QoS(smoother_cfg_.enabled ? 4 : 1).reliable(),
      std::bind(&HcTjMarvinBridgeNode::joint_cmd_callback, this, std::placeholders::_1));
  if (smoother_cfg_.enabled) {
    RCLCPP_INFO(
        this->get_logger(),
        "C++ 100Hz 内置关节平滑器已启用: input=%s, tau=%.3fs, v_max=%.2frad/s, "
        "a_max=%.2frad/s^2, hold=%.2fs, stop=%.2fs",
        joint_cmd_topic_.c_str(), smoother_cfg_.limits.time_constant,
        smoother_cfg_.limits.max_velocity, smoother_cfg_.limits.max_acceleration,
        smoother_cfg_.input_timeout, smoother_cfg_.input_stop_timeout);
  }
  reset_service_ = this->create_service<std_srvs::srv::Trigger>(
      "reset_robot",
      std::bind(&HcTjMarvinBridgeNode::reset_service_callback, this, std::placeholders::_1,
                std::placeholders::_2));
  rclcpp::QoS ready_qos(rclcpp::KeepLast(1));
  ready_qos.reliable();
  ready_qos.transient_local();
  enable_sub_ = this->create_subscription<std_msgs::msg::Bool>(
      "/control/hardware/enabled", rclcpp::QoS(10).reliable(),
      std::bind(&HcTjMarvinBridgeNode::enable_callback, this, std::placeholders::_1));
  emergency_stop_sub_ = this->create_subscription<std_msgs::msg::Bool>(
      emergency_stop_topic, rclcpp::QoS(10).reliable(),
      std::bind(&HcTjMarvinBridgeNode::emergency_stop_callback, this, std::placeholders::_1));
  emergency_stop_pub_ = this->create_publisher<std_msgs::msg::Bool>(
      emergency_stop_topic, rclcpp::QoS(10).reliable());
  base_stop_pub_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(
      base_command_topic, 10);
  hardware_ready_pub_ = this->create_publisher<std_msgs::msg::Bool>(
      hardware_ready_topic, ready_qos);
  drag_cmd_sub_ = this->create_subscription<std_msgs::msg::String>(
      drag_command_topic, rclcpp::QoS(10).reliable(),
      std::bind(&HcTjMarvinBridgeNode::drag_command_callback, this, std::placeholders::_1));
  drag_status_pub_ = this->create_publisher<std_msgs::msg::String>(
      drag_status_topic, rclcpp::QoS(10));
  publish_hardware_ready(false);
}

void HcTjMarvinBridgeNode::cancel_waist() {
  std::lock_guard<std::mutex> lock(waist_target_mutex_);
  if (!waist_target_valid_) return;
  waist_target_valid_ = false;
  ++waist_generation_;
  waist_stop_pending_.store(true);
}

void HcTjMarvinBridgeNode::set_waist_target(std::vector<double> target) {
  std::lock_guard<std::mutex> lock(waist_target_mutex_);
  waist_target_deg_ = std::move(target);
  waist_target_stamp_ = Clock::now();
  waist_target_valid_ = true;
}

bool HcTjMarvinBridgeNode::waist_feedback(std::vector<double>& values) {
  if (!waist_cfg_.enabled) return true;
  std::lock_guard<std::mutex> lock(waist_state_mutex_);
  if (!waist_state_received_ || Clock::now() >= waist_expires_ ||
      waist_state_rad_.size() != waist_cfg_.joints.size()) return false;
  values = waist_state_rad_;
  return true;
}

bool HcTjMarvinBridgeNode::feedback_live() {
  std::vector<double> waist;
  return feedback_ok_ && !waist_io_fault_.load() &&
         Clock::now() - last_feedback_ < std::chrono::milliseconds(500) &&
         waist_feedback(waist);
}

bool HcTjMarvinBridgeNode::arm_drag_active(size_t side) const {
  return side < 2 && (arm_drag_desired_[side] != 0 || last_sdk_drag_type_[side] != 0);
}

void HcTjMarvinBridgeNode::force_exit_all_drag() {
  const bool any_active = arm_drag_active(0) || arm_drag_active(1);
  arm_drag_desired_ = {0, 0};
  if (!connect_arms_ || !robot_connected_ || !any_active) {
    return;
  }
  std::lock_guard<std::mutex> lock(sdk_mutex_);
  if (OnClearSet()) {
    if (left_arm_control_enabled_) {
      OnSetDragSpace_A(0);
    }
    if (right_arm_control_enabled_) {
      OnSetDragSpace_B(0);
    }
    OnSetSend();
  }
  last_sdk_drag_type_ = {0, 0};
}

void HcTjMarvinBridgeNode::drag_command_callback(const std_msgs::msg::String::SharedPtr msg) {
  auto arm_physically_stationary = [](const DCSS& snap, size_t s) {
    double max_vel_deg_s = 0.0;
    for (int j = 0; j < 7; ++j) {
      const double v = static_cast<double>(snap.m_Out[s].m_FB_Joint_Vel[j]);
      if (!std::isfinite(v)) return false;
      max_vel_deg_s = std::max(max_vel_deg_s, std::abs(v));
    }
    // 100Hz 阻抗流式模式下 m_LowSpdFlag 恒为 0，不能用于静止判定；改用实测关节角速度 (<=15 deg/s)
    return max_vel_deg_s <= 15.0;
  };

  auto reject = [&](const std::string& reason, const DCSS* snap = nullptr) {
    drag_last_error_ = reason;
    RCLCPP_WARN(this->get_logger(), "拖拽模式切换拒绝: %s", reason.c_str());
    reconcile_and_publish_drag_status(snap, Clock::now(), true);
  };

  if (!connect_arms_ || !robot_connected_) {
    reject("机械臂未连接，无法切换拖拽模式");
    return;
  }
  if (hw_control_mode_ != "impedance") {
    reject("当前硬件非关节阻抗模式 (control_mode!=impedance)，不支持零力拖拽");
    return;
  }
  if (stopped_ || homing_ || home_failed_ || !feedback_live()) {
    reject("硬件处于急停、回零或反馈未就绪状态，禁止切换拖拽模式");
    return;
  }

  nlohmann::json req;
  try {
    req = nlohmann::json::parse(msg->data);
  } catch (const std::exception&) {
    reject("拖拽控制指令 JSON 格式无效");
    return;
  }
  if (!req.is_object()) {
    reject("拖拽控制指令必须为 JSON 对象");
    return;
  }

  int drag_mode = 1;
  if (req.contains("mode") && req["mode"].is_number_integer()) {
    drag_mode = req["mode"].get<int>();
    if (drag_mode < 1 || drag_mode > 1) {
      reject("仅支持关节空间全自由度拖拽 (mode=1)");
      return;
    }
  }

  std::array<int, 2> next_desired = arm_drag_desired_;
  bool touched = false;
  if (req.contains("both") && req["both"].is_boolean()) {
    const int val = req["both"].get<bool>() ? drag_mode : 0;
    if (left_arm_control_enabled_) next_desired[0] = val;
    if (right_arm_control_enabled_) next_desired[1] = val;
    touched = true;
  }
  if (req.contains("left") && req["left"].is_boolean()) {
    next_desired[0] = req["left"].get<bool>() ? drag_mode : 0;
    touched = true;
  }
  if (req.contains("right") && req["right"].is_boolean()) {
    next_desired[1] = req["right"].get<bool>() ? drag_mode : 0;
    touched = true;
  }
  if (!touched) {
    reject("未指定 left / right / both 布尔开关");
    return;
  }

  DCSS dcss{};
  {
    std::lock_guard<std::mutex> lock(sdk_mutex_);
    if (!OnGetBuf(&dcss)) {
      reject("无法读取 Marvin DCSS 实时状态");
      return;
    }
  }
  if (!arm_status_ok(dcss, left_arm_control_enabled_, right_arm_control_enabled_,
                     hw_control_mode_)) {
    reject("机械臂状态异常或不在关节阻抗模式", &dcss);
    return;
  }

  const bool ctrl_enabled[2] = {left_arm_control_enabled_, right_arm_control_enabled_};
  const char* side_cn[2] = {"左臂", "右臂"};
  for (size_t s = 0; s < 2; ++s) {
    if (next_desired[s] == arm_drag_desired_[s] &&
        next_desired[s] == dcss.m_In[s].m_DragSpType) {
      continue;
    }
    if (!ctrl_enabled[s]) {
      reject(std::string(side_cn[s]) + "当前未开启控制权限，无法切换拖拽", &dcss);
      return;
    }
    const bool is_still = arm_physically_stationary(dcss, s);
    if (next_desired[s] != 0) {
      if (!is_still) {
        reject(std::string(side_cn[s]) + "正在运动中，请停稳后再开启拖拽模式", &dcss);
        return;
      }
    } else {
      if (dcss.m_Out[s].m_TipDI != 0) {
        reject(std::string("请先松开") + side_cn[s] + "末端物理按钮后再退出拖拽模式", &dcss);
        return;
      }
      if (!is_still) {
        reject(std::string(side_cn[s]) + "仍在移动中，请停稳后再退出拖拽模式", &dcss);
        return;
      }
    }
  }

  const std::array<int, 2> prev_desired = arm_drag_desired_;
  arm_drag_desired_ = next_desired;
  drag_last_error_.clear();
  // 清空平滑器与在途旧时间戳，确保进入/退出拖拽均零跳变
  command_cutoff_ns_ = this->now().nanoseconds();
  smoother_last_target_stamp_ns_ = command_cutoff_ns_;
  clear_smoother_stream();

  {
    std::lock_guard<std::mutex> lock(sdk_mutex_);
    if (OnClearSet()) {
      // 注意：参照厂商 SetJointDrag / ExitDrag 实现，切换 DragSpace 时同一包内不混发 OnSetJointCmdPos
      for (size_t s = 0; s < 2; ++s) {
        if (!ctrl_enabled[s]) continue;
        if (arm_drag_desired_[s] == prev_desired[s] &&
            arm_drag_desired_[s] == dcss.m_In[s].m_DragSpType) {
          continue;
        }
        if (s == 0) {
          OnSetDragSpace_A(arm_drag_desired_[0]);
        } else {
          OnSetDragSpace_B(arm_drag_desired_[1]);
        }
      }
      OnSetSend();
      last_drag_reconcile_time_ = Clock::now();
    }
  }

  RCLCPP_INFO(this->get_logger(), "已提交拖拽模式切换: 左臂=%s, 右臂=%s",
              arm_drag_desired_[0] ? "开启(按住末端按钮可拖动)" : "关闭(正常控制)",
              arm_drag_desired_[1] ? "开启(按住末端按钮可拖动)" : "关闭(正常控制)");
  reconcile_and_publish_drag_status(&dcss, Clock::now(), true);
}

void HcTjMarvinBridgeNode::reconcile_and_publish_drag_status(
    const void* dcss_ptr, Clock::time_point now, bool force_publish) {
  if (!drag_status_pub_) {
    return;
  }
  const auto* dcss = static_cast<const DCSS*>(dcss_ptr);
  bool changed = false;
  if (connect_arms_ && robot_connected_ && dcss != nullptr) {
    const bool ctrl_enabled[2] = {left_arm_control_enabled_, right_arm_control_enabled_};
    bool need_sdk_sync = false;
    std::array<bool, 2> anchor_after_exit{{false, false}};
    for (size_t s = 0; s < 2; ++s) {
      const int sdk_drag = dcss->m_In[s].m_DragSpType;
      const bool tip_btn = (dcss->m_Out[s].m_TipDI != 0);
      double max_vel_deg_s = 0.0;
      for (int j = 0; j < 7; ++j) {
        const double v = static_cast<double>(dcss->m_Out[s].m_FB_Joint_Vel[j]);
        if (std::isfinite(v)) max_vel_deg_s = std::max(max_vel_deg_s, std::abs(v));
      }
      const bool stationary = (max_vel_deg_s <= 15.0);
      if (last_sdk_drag_type_[s] != 0 && sdk_drag == 0 && arm_drag_desired_[s] == 0) {
        anchor_after_exit[s] = true;
      }
      if (sdk_drag != last_sdk_drag_type_[s] || tip_btn != last_tip_button_[s] ||
          stationary != last_arm_stationary_[s]) {
        changed = true;
      }
      last_sdk_drag_type_[s] = sdk_drag;
      last_tip_button_[s] = tip_btn;
      last_arm_stationary_[s] = stationary;
      if (ctrl_enabled[s] && !stopped_ && !homing_ && sdk_drag != arm_drag_desired_[s]) {
        if (arm_drag_desired_[s] != 0 || (!tip_btn && stationary)) {
          need_sdk_sync = true;
        }
      }
    }
    if (need_sdk_sync &&
        std::chrono::duration<double>(now - last_drag_reconcile_time_).count() >= 0.05) {
      std::lock_guard<std::mutex> lock(sdk_mutex_);
      if (OnClearSet()) {
        for (size_t s = 0; s < 2; ++s) {
          if (!ctrl_enabled[s] || dcss->m_In[s].m_DragSpType == arm_drag_desired_[s]) continue;
          if (s == 0) {
            OnSetDragSpace_A(arm_drag_desired_[0]);
          } else {
            OnSetDragSpace_B(arm_drag_desired_[1]);
          }
        }
        OnSetSend();
        last_drag_reconcile_time_ = now;
      }
    } else if ((anchor_after_exit[0] || anchor_after_exit[1])) {
      // 固件确认退出拖拽 (m_DragSpType: 1 -> 0) 后，单独下发一帧当前实测位置锚定阻抗参考角
      std::lock_guard<std::mutex> lock(sdk_mutex_);
      if (OnClearSet()) {
        for (size_t s = 0; s < 2; ++s) {
          if (!ctrl_enabled[s] || !anchor_after_exit[s]) continue;
          double cur_deg[7]{};
          for (int j = 0; j < 7; ++j) {
            cur_deg[j] = dcss->m_Out[s].m_FB_Joint_Pos[j];
          }
          if (s == 0) {
            OnSetJointCmdPos_A(cur_deg);
          } else {
            OnSetJointCmdPos_B(cur_deg);
          }
        }
        OnSetSend();
      }
    }
  }

  ++drag_status_tick_counter_;
  if (!force_publish && !changed && (drag_status_tick_counter_ % 5 != 0)) {
    return;
  }

  const nlohmann::json payload = {
      {"supported", connect_arms_ && hw_control_mode_ == "impedance"},
      {"left",
       {{"control_enabled", left_arm_control_enabled_},
        {"drag_enabled", arm_drag_active(0)},
        {"desired_drag_type", arm_drag_desired_[0]},
        {"sdk_drag_type", last_sdk_drag_type_[0]},
        {"tip_button_pressed", last_tip_button_[0]},
        {"stationary", last_arm_stationary_[0]}}},
      {"right",
       {{"control_enabled", right_arm_control_enabled_},
        {"drag_enabled", arm_drag_active(1)},
        {"desired_drag_type", arm_drag_desired_[1]},
        {"sdk_drag_type", last_sdk_drag_type_[1]},
        {"tip_button_pressed", last_tip_button_[1]},
        {"stationary", last_arm_stationary_[1]}}},
      {"last_error", drag_last_error_}};
  std_msgs::msg::String out_msg;
  out_msg.data = payload.dump();
  drag_status_pub_->publish(out_msg);
}

void HcTjMarvinBridgeNode::block_control(const char* reason, bool broadcast) {
  const bool rising = !stopped_;
  if (homing_) home_failed_ = true;
  homing_ = false;
  stopped_ = true;
  enabled_ = false;
  force_exit_all_drag();
  clear_smoother_stream();
  publish_hardware_ready(false);
  if (!rising) return;
  RCLCPP_ERROR(this->get_logger(), "停止控制，清除旧目标，需重新授权：%s", reason);
  if (broadcast) {
    std_msgs::msg::Bool stop;
    stop.data = true;
    emergency_stop_pub_->publish(stop);
    std_msgs::msg::Float64MultiArray zero;
    zero.data = {0., 0., 0.};
    base_stop_pub_->publish(zero);
  }
}

void HcTjMarvinBridgeNode::emergency_stop_callback(const std_msgs::msg::Bool::SharedPtr msg) {
  if (msg->data) {
    block_control("软件急停", false);
  } else if (stopped_) {
    // 不能用软件解除覆盖仍有效的物理错误，也不能预先排队解除。
    if (!feedback_live()) return;
    stopped_ = false;
    command_cutoff_ns_ = this->now().nanoseconds();
    smoother_last_target_stamp_ns_ = command_cutoff_ns_;
    clear_smoother_stream();
  }
}

void HcTjMarvinBridgeNode::enable_callback(const std_msgs::msg::Bool::SharedPtr msg) {
  if (!msg->data) {
    disable_seen_ = true;
    enabled_ = false;
    if (!homing_) clear_smoother_stream();
    return;
  }
  disable_seen_ = false;
  if (homing_) {
    block_control("回零期间收到普通控制授权", true);
    return;
  }
  // 两个 Bool 话题可乱序到达，解停与使能须同时满足才放行新目标。
  enabled_ = feedback_live() && !home_failed_;
  command_cutoff_ns_ = this->now().nanoseconds();
  smoother_last_target_stamp_ns_ = command_cutoff_ns_;
  clear_smoother_stream();
}

void HcTjMarvinBridgeNode::publish_end_effector_feedback(
    const std::array<std::array<double, 7>, 2>& joint_positions_deg,
    const std::array<std::array<double, 6>, 2>& cartesian_wrenches) {
  const auto stamp = this->now();

  if (kinematics_ready_) {
    geometry_msgs::msg::PoseArray poses;
    poses.header.stamp = stamp;
    // PoseArray 顺序对应 controller_v2.yml: 右臂、左臂。每个位姿均相对
    // 厂商 SDK 中对应机械臂的基坐标系。
    poses.header.frame_id = "marvin_arm_base";
    poses.poses.reserve(2);

    for (const ArmSideConfig* cfg : {&right_cfg_, &left_cfg_}) {
      const int arm = sdk_arm_index(cfg->sdk_arm);
      FX_DOUBLE joints[7]{};
      for (size_t i = 0; i < 7; ++i) {
        joints[i] = joint_positions_deg[static_cast<size_t>(arm)][i];
      }
      Matrix4 matrix{};
      if (FX_Robot_Kine_FK(arm, joints, matrix) != FX_TRUE) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                             "SDK %c 臂正运动学计算失败", cfg->sdk_arm);
        return;
      }
      poses.poses.push_back(matrix_to_pose(matrix));
    }
    ee_pose_pub_->publish(poses);
  }

  std_msgs::msg::Float64MultiArray wrenches;
  wrenches.layout.dim.resize(2);
  wrenches.layout.dim[0].label = "arms:right,left";
  wrenches.layout.dim[0].size = 2;
  wrenches.layout.dim[0].stride = 12;
  wrenches.layout.dim[1].label = "wrench:Fx,Fy,Fz,Mx,My,Mz";
  wrenches.layout.dim[1].size = 6;
  wrenches.layout.dim[1].stride = 6;
  wrenches.data.reserve(12);
  for (const ArmSideConfig* cfg : {&right_cfg_, &left_cfg_}) {
    const int arm = sdk_arm_index(cfg->sdk_arm);
    for (size_t i = 0; i < 6; ++i) {
      wrenches.data.push_back(
          cartesian_wrenches[static_cast<size_t>(arm)][i]);
    }
  }
  ee_wrench_pub_->publish(wrenches);
}

// 腰部 Redis I/O 单独开线程，不能挂在 executor 上：一次 socket 超时就会把双臂
// joint_states 的 100Hz 循环一起拖停。servoJ 命令流本来也需要是条独立心跳。
void HcTjMarvinBridgeNode::start_waist_thread() {
  if (!waist_cfg_.enabled) {
    return;
  }
  try {
    sw::redis::ConnectionOptions opts;
    opts.host = waist_cfg_.redis_host;
    opts.port = waist_cfg_.redis_port;
    opts.socket_timeout = std::chrono::milliseconds(100);
    opts.connect_timeout = std::chrono::milliseconds(100);
    waist_redis_ = std::make_unique<sw::redis::Redis>(opts);
    waist_redis_->ping();
    RCLCPP_INFO(this->get_logger(), "已连接腰部 Redis %s:%d", waist_cfg_.redis_host.c_str(),
                waist_cfg_.redis_port);
  } catch (const std::exception& e) {
    // redis++ 是惰性连接：客户端对象已建好，ping 失败只说明控制进程还没起，
    // 后续每拍都会自动重连，所以照常启动线程。
    RCLCPP_ERROR(this->get_logger(), "腰部 Redis 连接失败: %s（线程仍会启动并重试）",
                 e.what());
  }

  if (!waist_redis_) {
    RCLCPP_ERROR(this->get_logger(),
                 "腰部 Redis 客户端创建失败，腰部不可用，joint_states 将不会发布；"
                 "请检查 hardware.yaml 的 waist.redis_host/redis_port");
    return;
  }

  waist_thread_running_ = true;
  waist_task_id_ = static_cast<uint64_t>(
      std::chrono::duration_cast<std::chrono::microseconds>(
          std::chrono::system_clock::now().time_since_epoch())
          .count());
  waist_thread_ = std::thread([this]() { waist_thread_loop(); });
}

void HcTjMarvinBridgeNode::stop_waist_thread() {
  if (!waist_thread_running_.exchange(false)) {
    return;
  }
  if (waist_thread_.joinable()) {
    waist_thread_.join();
  }
  if (waist_control_enabled_ && waist_cfg_.protocol == "speed_j") {
    waist_send_speedj_stop();
  }
  waist_redis_.reset();
}

void HcTjMarvinBridgeNode::waist_thread_loop() {
  const auto period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(1.0 / waist_cfg_.command_rate_hz));
  auto next = std::chrono::steady_clock::now();
  while (waist_thread_running_.load() && rclcpp::ok()) {
    next += period;
    waist_poll_status();
    if (waist_control_enabled_) {
      waist_send_command();
    }
    std::this_thread::sleep_until(next);
  }
}

void HcTjMarvinBridgeNode::waist_poll_status() {
  if (!waist_redis_) return;
  std::vector<double> values;
  std::vector<int64_t> stamps;
  auto read = [&](const std::string& key, size_t count) {
    try {
      const auto raw = waist_redis_->get(key);
      if (!raw) return false;
      const auto data = nlohmann::json::parse(*raw, nullptr, false);
      std::vector<double> joints;
      if (!data.is_object() || !extract_status_joints(data, count, joints)) return false;
      // 与 tools/redis_move_waist.py 一致，生产端时间为 Unix 纳秒。
      const auto it = data.find(data.contains("timestamp_ns") ? "timestamp_ns" : "timestamp");
      if (it == data.end() || !it->is_number_integer()) return false;
      const auto stamp = it->get<int64_t>();
      if (stamp <= 0) return false;
      stamps.push_back(stamp);
      values.insert(values.end(), joints.begin(), joints.end());
      return true;
    } catch (const std::exception& e) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                           "腰部读取失败 %s: %s", key.c_str(), e.what());
      return false;
    }
  };
  bool valid = true;
  for (const auto& ch : waist_cfg_.channels) {
    if (!read(ch.redis_key_status, ch.joints.size())) { valid = false; break; }
  }
  const auto now = Clock::now();
  const auto wall = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count();
  std::vector<Clock::time_point> deadlines;
  auto expires = Clock::time_point::max();
  std::lock_guard<std::mutex> lock(waist_state_mutex_);
  for (size_t i = 0; i < stamps.size() && valid; ++i) {
    const double age = static_cast<double>(wall - stamps[i]) * 1e-9;
    if (age < 0. || age >= waist_cfg_.state_timeout_sec ||
        (i < waist_stamps_.size() && stamps[i] < waist_stamps_[i])) {
      valid = false;
      break;
    }
    auto deadline = now + std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double>(waist_cfg_.state_timeout_sec - age));
    // 重读同一生产帧不能延长有效期（即使墙钟回拨或另一路连续更新）。
    if (i < waist_stamps_.size() && stamps[i] == waist_stamps_[i]) {
      deadline = std::min(deadline, waist_deadlines_[i]);
    }
    if (deadline <= now) valid = false;
    deadlines.push_back(deadline);
    expires = std::min(expires, deadline);
  }
  if (!valid || stamps.empty() || values.size() != waist_cfg_.joints.size()) {
    if (waist_state_received_) waist_io_fault_.store(true);
    waist_state_received_ = false;
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                         "腰部反馈缺失、格式错误、时间戳无效或超时，停止输出");
    return;
  }
  if (waist_cfg_.status_in_degrees) {
    for (auto& value : values) value *= kDeg2Rad;
  }
  waist_stamps_ = std::move(stamps);
  waist_deadlines_ = std::move(deadlines);
  waist_state_rad_ = std::move(values);
  waist_expires_ = expires;
  waist_state_received_ = true;
}

bool HcTjMarvinBridgeNode::waist_send_speedj_stop() {
  if (!waist_redis_) {
    return false;
  }
  bool ok = true;
  for (const auto& ch : waist_cfg_.channels) {
    const std::vector<double> zeros(ch.joints.size(), 0.0);
    const nlohmann::json cmd = {
        {"action", kSpeedJAction},
        {"armID", kSpeedJArmId},
        {"params", {{"joint_speed", zeros}}},
        {"taskID", ++waist_task_id_}};
    try {
      waist_redis_->set(ch.redis_key_command, cmd.dump());
    } catch (const std::exception& e) {
      ok = false;
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "发送 %s 零速停止失败: %s",
                           ch.redis_key_command.c_str(), e.what());
    }
  }
  return ok;
}

void HcTjMarvinBridgeNode::waist_send_command() {
  if (!waist_control_enabled_ || !waist_redis_) return;
  std::vector<double> current, target;
  const bool live = waist_feedback(current) && !waist_io_fault_.load();
  uint64_t generation;
  bool stopping;
  Clock::time_point stamp;
  {
    std::lock_guard<std::mutex> lock(waist_target_mutex_);
    generation = waist_generation_.load();
    stamp = waist_target_stamp_;
    const double age = std::chrono::duration<double>(Clock::now() - stamp).count();
    if (!live || age >= waist_cfg_.cmd_timeout_sec) waist_target_valid_ = false;
    stopping = waist_stop_pending_.exchange(false);
    if (waist_target_valid_ && !stopping) target = waist_target_deg_;
  }
  if (target.empty()) {
    if (waist_cfg_.protocol == "speed_j" && (stopping || waist_streaming_) &&
        !waist_send_speedj_stop()) {
      waist_io_fault_.store(true);
      waist_stop_pending_.store(true);
      return;
    }
    waist_streaming_ = false;
    return;
  }
  const auto clamped_deg = clamp_waist_deg(target);
  auto write = [&](const std::string& key, const nlohmann::json& cmd) {
    std::vector<double> check;
    if (generation != waist_generation_.load() || !rclcpp::ok() ||
        !waist_feedback(check) ||
        std::chrono::duration<double>(Clock::now() - stamp).count() >= waist_cfg_.cmd_timeout_sec)
      return false;
    try {
      waist_streaming_ = true;
      waist_redis_->set(key, cmd.dump());
      return true;
    } catch (const std::exception& e) {
      RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                            "腰部写入失败 %s: %s", key.c_str(), e.what());
      waist_io_fault_.store(true);
      return false;
    }
  };
  if (waist_cfg_.protocol == "servoj") {
    const nlohmann::json cmd = {
        {"action", kServoJAction},
        {"armID", kServoJArmId},
        {"params",
         {{"joint", clamped_deg},
          {"timestamp_ns", std::chrono::duration_cast<std::chrono::nanoseconds>(
                               std::chrono::system_clock::now().time_since_epoch())
                               .count()},
          {"max_velocity_deg_s", waist_cfg_.max_velocity_deg_s},
          {"timeout_ms", waist_cfg_.servo_timeout_ms}}},
        {"taskID", ++waist_task_id_}};
    write(waist_cfg_.channels[0].redis_key_command, cmd);
    return;
  }

  const double max_vel_rad_s = waist_cfg_.max_velocity_deg_s * kDeg2Rad;
  const double deadband_rad = waist_cfg_.speed_j_deadband_deg * kDeg2Rad;
  size_t offset = 0;
  for (const auto& ch : waist_cfg_.channels) {
    std::vector<double> speeds;
    speeds.reserve(ch.joints.size());
    for (size_t j = 0; j < ch.joints.size(); ++j) {
      const size_t idx = offset + j;
      const double err_rad = clamped_deg[idx] * kDeg2Rad - current[idx];
      double vel = 0.0;
      if (std::abs(err_rad) > deadband_rad) {
        vel = std::clamp(waist_cfg_.speed_j_kp * err_rad, -max_vel_rad_s, max_vel_rad_s);
      }
      speeds.push_back(vel);
    }
    offset += ch.joints.size();
    const nlohmann::json cmd = {
        {"action", kSpeedJAction},
        {"armID", kSpeedJArmId},
        {"params", {{"joint_speed", speeds}}},
        {"taskID", ++waist_task_id_}};
    if (!write(ch.redis_key_command, cmd)) {
      // 已写入其中一路时也须停止两路。失败后保持撤销，后台重试零速。
      if (!waist_send_speedj_stop()) {
        waist_stop_pending_.store(true);
        waist_io_fault_.store(true);
      }
      return;
    }
  }
}

// action 30 的伺服线程直接调 sendJointPositions，控制器侧没有任何限位检查，
// 夹紧必须在这里做。
std::vector<double> HcTjMarvinBridgeNode::clamp_waist_deg(const std::vector<double>& deg) {
  std::vector<double> out(deg.size());
  std::string hits;
  for (size_t i = 0; i < deg.size(); ++i) {
    out[i] = std::max(waist_cfg_.limit_lower_deg[i],
                      std::min(waist_cfg_.limit_upper_deg[i], deg[i]));
    if (std::abs(out[i] - deg[i]) > 1e-6) {
      if (!hits.empty()) {
        hits += "; ";
      }
      hits += waist_cfg_.joints[i] + " " + std::to_string(deg[i]) + "° -> " +
              std::to_string(out[i]) + "°";
    }
  }
  if (!hits.empty()) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                         "joint_cmd 腰部超出控制器限位，已夹紧: %s", hits.c_str());
  }
  return out;
}

void HcTjMarvinBridgeNode::publish_joint_states() {
  DCSS dcss{};
  std::array<std::array<double, 7>, 2> joint_positions_deg{};
  std::array<std::array<double, 6>, 2> cartesian_wrenches{};
  const auto now = Clock::now();
  if (connect_arms_) {
    if (!robot_connected_ || !OnGetBuf(&dcss) ||
        !arm_status_ok(dcss, left_arm_control_enabled_, right_arm_control_enabled_, hw_control_mode_)) {
      feedback_ok_ = false;
      block_control("机械臂急停、故障、模式错误或无有效反馈", true);
      return;
    }
    for (int arm = 0; arm < 2; ++arm) {
      const auto& out = dcss.m_Out[arm];
      if (arm_serial_[arm] != out.m_OutFrameSerial) {
        arm_serial_[arm] = out.m_OutFrameSerial;
        arm_advanced_[arm] = now;
      }
      if (now - arm_advanced_[arm] >= std::chrono::milliseconds(500)) {
        feedback_ok_ = false;
        block_control("机械臂输出帧序号停更", true);
        return;
      }
      for (size_t i = 0; i < 7; ++i) joint_positions_deg[arm][i] = out.m_FB_Joint_Pos[i];
      for (size_t i = 0; i < 6; ++i) cartesian_wrenches[arm][i] = out.m_EST_Cart_FN[i];
    }
  }

  std::vector<double> waist_values;
  if (waist_io_fault_.exchange(false) || !waist_feedback(waist_values)) {
    if (feedback_ok_ || homing_) block_control("腰部通信失败或反馈过期", true);
    else publish_hardware_ready(false);  // 首次等待反馈期间不触发急停
    feedback_ok_ = false;
    return;
  }
  if (feedback_ok_ && now - last_feedback_ >= std::chrono::milliseconds(500)) {
    block_control("控制状态回调超时", true);
  }
  last_feedback_ = now;
  feedback_ok_ = true;
  if (connect_arms_) publish_end_effector_feedback(joint_positions_deg, cartesian_wrenches);

  sensor_msgs::msg::JointState msg;
  msg.header.stamp = this->now();
  msg.header.frame_id = "base_link";
  msg.name = published_joint_names_;
  const size_t n = published_joint_names_.size();
  const size_t arm_count = arm_joint_count_;
  msg.position.resize(n, 0.0);
  msg.velocity.resize(n, 0.0);
  msg.effort.resize(n, 0.0);

  const size_t expected_waist_count = n - std::min(n, arm_count);
  if (waist_values.size() != expected_waist_count) {
    RCLCPP_ERROR_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "joint_states 发布列表不一致：期望 %zu 个腰部值，实际 %zu 个；本帧丢弃",
        expected_waist_count, waist_values.size());
    block_control("关节列表不匹配", true);
    return;
  }

  for (size_t i = 0; i < n; ++i) {
    if (i >= arm_count) {
      msg.position[i] = waist_values[i - arm_count];
      continue;
    }
    const auto it = joint_name_map_.find(all_joint_names_[i]);
    if (it == joint_name_map_.end()) {
      continue;
    }
    const bool is_left = it->second.first == "left";
    const int idx = it->second.second;
    if (idx < 0 || idx >= 7) {
      continue;
    }
    const auto& out = is_left ? dcss.m_Out[0] : dcss.m_Out[1];
    msg.position[i] = out.m_FB_Joint_Pos[idx] * kDeg2Rad;
    msg.velocity[i] = out.m_FB_Joint_Vel[idx] * kDeg2Rad;
    msg.effort[i] = out.m_EST_Joint_Force[idx];
  }

  joint_state_pub_->publish(msg);
  const bool any_control_enabled =
      left_arm_control_enabled_ || right_arm_control_enabled_ || waist_control_enabled_;
  if (auto_home_on_start_ && !auto_home_started_ && any_control_enabled &&
      !stopped_ && !homing_ && !home_failed_ &&
      (!waist_control_enabled_ || !waist_cfg_.rest_j_pos_deg.empty())) {
    auto_home_started_ = true;
    cancel_waist();
    homing_ = true;
    home_started_ = false;
    publish_hardware_ready(false);
    RCLCPP_INFO(this->get_logger(), "启动后自动回零至 rest_j_pos");
  }
  if (homing_) step_home(joint_positions_deg, waist_values);
  const bool ready_now = !stopped_ && !homing_ && !home_failed_ && feedback_live();
  publish_hardware_ready(ready_now);
  if (smoother_cfg_.enabled) {
    step_command_smoother(&dcss, msg, now);
  }
  reconcile_and_publish_drag_status(&dcss, now, false);
}

bool HcTjMarvinBridgeNode::is_smoother_control_ready() const {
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
  if (!is_smoother_control_ready()) {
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
    const void* dcss_ptr,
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

  if (!is_smoother_control_ready() || !feedback_live()) {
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
    dispatch_smoothed_targets(dcss_ptr, smoother_target_names_, smoothed_positions);
  }
}

void HcTjMarvinBridgeNode::dispatch_smoothed_targets(
    const void* dcss_ptr,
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
    const auto* dcss = static_cast<const DCSS*>(dcss_ptr);
    if (dcss == nullptr ||
        !arm_status_ok(*dcss, left_arm_control_enabled_, right_arm_control_enabled_,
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
  if (!enabled_ || !hardware_ready_.load() || stopped_ || homing_ || home_failed_) return;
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
  const bool a = left_arm_control_enabled_ && !arm_drag_active(0) && counts[0] == 7;
  const bool b = right_arm_control_enabled_ && !arm_drag_active(1) && counts[1] == 7;
  if (waist_count != waist.size()) cancel_waist();
  if (a || b) {
    DCSS dcss{};
    if (!OnGetBuf(&dcss) ||
        !arm_status_ok(dcss, left_arm_control_enabled_, right_arm_control_enabled_, hw_control_mode_)) {
      feedback_ok_ = false;
      block_control("机械臂下发前故障", true);
      return;
    }
    if (!OnClearSet()) return;  // 上一包仍在发送，不能修改在途数据
    if ((a && !OnSetJointCmdPos_A(targets[0].data())) ||
        (b && !OnSetJointCmdPos_B(targets[1].data())) || !OnSetSend()) {
      block_control("SDK 未接受关节指令", true);
      return;
    }
  }
  if (waist_control_enabled_ && waist_count == waist.size()) set_waist_target(std::move(waist));
}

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
