#ifndef HC_TJ_MARVIN_BRIDGE_CPP__JOINT_TRAJECTORY_SMOOTHER_HPP_
#define HC_TJ_MARVIN_BRIDGE_CPP__JOINT_TRAJECTORY_SMOOTHER_HPP_

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace hc_tj_marvin_bridge {

struct SmoothingLimits {
  double time_constant = 0.03;
  double max_velocity = 2.5;
  double max_acceleration = 12.0;
  double deadband = 0.0008;
  double braking_damping = 0.9;

  void validate() const {
    if (!std::isfinite(time_constant) || time_constant <= 0.0) {
      throw std::invalid_argument("command_smoothing.time_constant must be positive and finite");
    }
    if (!std::isfinite(max_velocity) || max_velocity <= 0.0) {
      throw std::invalid_argument("command_smoothing.max_velocity must be positive and finite");
    }
    if (!std::isfinite(max_acceleration) || max_acceleration <= 0.0) {
      throw std::invalid_argument("command_smoothing.max_acceleration must be positive and finite");
    }
    if (!std::isfinite(deadband) || deadband < 0.0) {
      throw std::invalid_argument("command_smoothing.deadband must be non-negative and finite");
    }
    if (!std::isfinite(braking_damping) || braking_damping <= 0.0 || braking_damping > 1.0) {
      throw std::invalid_argument("command_smoothing.braking_damping must be within (0.0, 1.0]");
    }
  }
};

enum class CommandStreamState {
  kStop = 0,
  kHold = 1,
  kTrack = 2,
};

inline CommandStreamState command_stream_state(double age_sec,
                                               double hold_timeout_sec,
                                               double stop_timeout_sec) {
  if (!std::isfinite(age_sec) || age_sec < 0.0) {
    return CommandStreamState::kStop;
  }
  if (!std::isfinite(hold_timeout_sec) || !std::isfinite(stop_timeout_sec) ||
      hold_timeout_sec <= 0.0 || stop_timeout_sec <= hold_timeout_sec) {
    throw std::invalid_argument("invalid smoother timeout window");
  }
  if (age_sec <= hold_timeout_sec) {
    return CommandStreamState::kTrack;
  }
  if (age_sec <= stop_timeout_sec) {
    return CommandStreamState::kHold;
  }
  return CommandStreamState::kStop;
}

class JointTrajectorySmoother {
 public:
  explicit JointTrajectorySmoother(SmoothingLimits limits = SmoothingLimits{})
      : limits_(limits) {
    limits_.validate();
    positions_.reserve(24);
    velocities_.reserve(24);
  }

  void set_limits(const SmoothingLimits& limits) {
    limits.validate();
    limits_ = limits;
  }

  const SmoothingLimits& limits() const { return limits_; }

  bool empty() const { return positions_.empty(); }

  bool contains_all(const std::vector<std::string>& names) const {
    for (const auto& name : names) {
      if (positions_.find(name) == positions_.end()) {
        return false;
      }
    }
    return true;
  }

  const std::unordered_map<std::string, double>& positions() const {
    return positions_;
  }

  void clear() {
    positions_.clear();
    velocities_.clear();
  }

  void retain(const std::vector<std::string>& names) {
    std::unordered_set<std::string> keep(names.begin(), names.end());
    for (auto it = positions_.begin(); it != positions_.end();) {
      if (keep.find(it->first) == keep.end()) {
        velocities_.erase(it->first);
        it = positions_.erase(it);
      } else {
        ++it;
      }
    }
  }

  void hold() {
    for (auto& kv : velocities_) {
      kv.second = 0.0;
    }
  }

  std::vector<std::string> divergent_joints(
      const std::vector<std::string>& names,
      const std::unordered_map<std::string, double>& feedback,
      double threshold) const {
    if (!std::isfinite(threshold) || threshold <= 0.0) {
      throw std::invalid_argument("feedback resync threshold must be finite and positive");
    }
    std::vector<std::string> divergent;
    for (const auto& name : names) {
      const auto pit = positions_.find(name);
      const auto fit = feedback.find(name);
      if (pit == positions_.end() || fit == feedback.end()) {
        continue;
      }
      if (!std::isfinite(fit->second)) {
        continue;
      }
      if (std::abs(fit->second - pit->second) > threshold) {
        divergent.push_back(name);
      }
    }
    return divergent;
  }

  std::vector<double> reset(
      const std::vector<std::string>& names,
      const std::vector<double>& targets,
      const std::unordered_map<std::string, double>* feedback = nullptr) {
    clear();
    std::vector<double> values = validated_targets(names, targets);
    if (feedback != nullptr) {
      values = feedback_positions(names, *feedback);
    }
    for (std::size_t i = 0; i < names.size(); ++i) {
      positions_[names[i]] = values[i];
      velocities_[names[i]] = 0.0;
    }
    return values;
  }

  std::pair<std::vector<double>, std::vector<double>> step(
      const std::vector<std::string>& names,
      const std::vector<double>& targets,
      double dt,
      const std::unordered_map<std::string, double>* feedback = nullptr) {
    const std::vector<double> values = validated_targets(names, targets);
    if (!std::isfinite(dt) || dt <= 0.0) {
      throw std::invalid_argument("joint smoothing dt must be finite and positive");
    }
    if (feedback != nullptr) {
      const std::vector<double> measured = feedback_positions(names, *feedback);
      for (std::size_t i = 0; i < names.size(); ++i) {
        if (positions_.find(names[i]) == positions_.end()) {
          positions_[names[i]] = measured[i];
          velocities_[names[i]] = 0.0;
        }
      }
    } else {
      for (const auto& name : names) {
        if (positions_.find(name) == positions_.end()) {
          throw std::invalid_argument("new joints require position feedback");
        }
      }
    }

    std::vector<double> out_positions;
    std::vector<double> out_velocities;
    out_positions.reserve(names.size());
    out_velocities.reserve(names.size());

    for (std::size_t i = 0; i < names.size(); ++i) {
      const auto& name = names[i];
      const double target = values[i];
      double position = positions_[name];
      double velocity = velocities_[name];
      const double error = target - position;

      if (std::abs(error) <= limits_.deadband &&
          std::abs(velocity) <= limits_.max_acceleration * dt) {
        velocity = 0.0;
      } else {
        const double desired_speed = std::min({
            limits_.max_velocity,
            std::abs(error) / limits_.time_constant,
            limits_.braking_damping *
                std::sqrt(2.0 * limits_.max_acceleration * std::abs(error)),
        });
        const double desired_velocity = std::copysign(desired_speed, error);
        const double velocity_delta = std::max(
            -limits_.max_acceleration * dt,
            std::min(limits_.max_acceleration * dt, desired_velocity - velocity));
        velocity = std::max(
            -limits_.max_velocity,
            std::min(limits_.max_velocity, velocity + velocity_delta));
        position += velocity * dt;
      }

      positions_[name] = position;
      velocities_[name] = velocity;
      out_positions.push_back(position);
      out_velocities.push_back(velocity);
    }

    retain(names);
    return {std::move(out_positions), std::move(out_velocities)};
  }

 private:
  static std::vector<double> feedback_positions(
      const std::vector<std::string>& names,
      const std::unordered_map<std::string, double>& feedback) {
    std::vector<double> values;
    values.reserve(names.size());
    for (const auto& name : names) {
      const auto it = feedback.find(name);
      if (it == feedback.end() || !std::isfinite(it->second)) {
        throw std::invalid_argument("each joint requires finite position feedback");
      }
      values.push_back(it->second);
    }
    return values;
  }

  static std::vector<double> validated_targets(
      const std::vector<std::string>& names,
      const std::vector<double>& targets) {
    if (names.empty() || names.size() != targets.size()) {
      throw std::invalid_argument("joint names and targets must be non-empty and equal length");
    }
    std::unordered_set<std::string> seen;
    seen.reserve(names.size());
    std::vector<double> out;
    out.reserve(targets.size());
    for (std::size_t i = 0; i < names.size(); ++i) {
      if (!seen.insert(names[i]).second) {
        throw std::invalid_argument("joint names must be unique");
      }
      if (!std::isfinite(targets[i])) {
        throw std::invalid_argument("joint targets must be finite");
      }
      out.push_back(targets[i]);
    }
    return out;
  }

  SmoothingLimits limits_;
  std::unordered_map<std::string, double> positions_;
  std::unordered_map<std::string, double> velocities_;
};

}  // namespace hc_tj_marvin_bridge

#endif  // HC_TJ_MARVIN_BRIDGE_CPP__JOINT_TRAJECTORY_SMOOTHER_HPP_
