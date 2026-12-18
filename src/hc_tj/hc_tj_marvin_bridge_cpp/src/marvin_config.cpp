#include "hc_tj_marvin_bridge_cpp/hc_tj_marvin_bridge_node.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <stdexcept>

#include <yaml-cpp/yaml.h>

namespace hc_tj_marvin_bridge {

namespace {
// 与 SDK redis_control_robot.cpp 中 action 30 的参数校验保持一致
constexpr double kServoJMaxVelocityUpper = 90.0;
constexpr int kServoJTimeoutMsLower = 10;
constexpr int kServoJTimeoutMsUpper = 1000;

constexpr double kSpeedJMaxVelocityUpper = 50.0;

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

}  // namespace hc_tj_marvin_bridge
