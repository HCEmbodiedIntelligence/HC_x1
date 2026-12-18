#include "hc_tj_marvin_bridge_cpp/hc_tj_marvin_bridge_node.hpp"

#include <algorithm>
#include <cmath>
#include <thread>

#include <nlohmann/json.hpp>
#include <sw/redis++/redis++.h>

namespace hc_tj_marvin_bridge {

namespace {
constexpr int kServoJAction = 30;
constexpr int kServoJArmId = 3;

constexpr int kSpeedJAction = 26;
constexpr int kSpeedJArmId = 3;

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
}  // namespace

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

}  // namespace hc_tj_marvin_bridge
