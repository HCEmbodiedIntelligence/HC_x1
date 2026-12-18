#pragma once

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <unistd.h>

namespace hc_tj_camera_bridge
{

// Each compressor owns its own offset history. Only paired color/depth streams
// share an on-disk record, keyed by camera, never a process-wide clock.
class CameraClockSync
{
public:
  CameraClockSync(
    const std::string & key, bool leader, const std::string & directory = "/dev/shm")
  : path_(key.empty() ? "" : directory + "/hc_cam_clock_" + key + ".offset"),
    leader_(leader)
  {}

  // Stamp has ROS Time's sec/nanosec fields. Callers supply system time so the
  // mapping and file protocol can be tested without ROS or a camera.
  template<typename Stamp>
  Stamp normalize(Stamp stamp, int64_t now_ns)
  {
    const int64_t raw_ns = static_cast<int64_t>(stamp.sec) * kSecond + stamp.nanosec;
    int64_t mapped = now_ns;
    if (stamp.sec != 0) {
      if (std::llabs(now_ns - raw_ns) <= 10 * kSecond) {
        return stamp;
      }
      if (!path_.empty()) {
        const int64_t raw_ms_ns = ((raw_ns + 500000) / 1000000) * 1000000;
        if (leader_) {
          update_leader(raw_ms_ns, now_ns);
        } else {
          update_follower(raw_ms_ns, now_ns);
        }
        mapped = offset_.map(raw_ms_ns);
      }
    }
    stamp.sec = static_cast<int32_t>(mapped / kSecond);
    stamp.nanosec = static_cast<uint32_t>(mapped % kSecond);
    return stamp;
  }

private:
  static constexpr int64_t kSecond = 1000000000;
  static constexpr int64_t kTargetLeadNs = 10000000;       // 10 ms behind system time
  static constexpr int64_t kFutureTriggerNs = 8000000;
  static constexpr int64_t kLagTriggerNs = -25000000;
  static constexpr int64_t kMaxStepNs = 15000000;          // preserve monotonicity at 30 Hz
  static constexpr int64_t kSwitchLookaheadNs = 50000000;  // paired switch in camera time
  static constexpr int64_t kHardResetNs = 5 * kSecond;

  struct Offset
  {
    int64_t current{0};
    int64_t switch_raw{0};
    int64_t previous{0};

    int64_t map(int64_t raw) const
    {
      return raw + ((switch_raw > 0 && raw < switch_raw) ? previous : current);
    }
  };

  bool read_record(int64_t raw, int64_t now)
  {
    FILE * fp = std::fopen(path_.c_str(), "r");
    if (!fp) {
      return false;
    }
    long long current, switch_raw, previous, written;
    const int parsed = std::fscanf(
      fp, "%lld %lld %lld %lld", &current, &switch_raw, &previous, &written);
    std::fclose(fp);
    if (parsed != 4) {
      return false;
    }
    const Offset candidate{current, switch_raw, previous};
    if (std::llabs(candidate.map(raw) - now) > kHardResetNs) {
      return false;
    }
    offset_ = candidate;
    initialized_ = true;
    return true;
  }

  void write_record(int64_t now) const
  {
    const std::string tmp = path_ + ".tmp." + std::to_string(::getpid());
    FILE * fp = std::fopen(tmp.c_str(), "w");
    if (fp) {
      std::fprintf(
        fp, "%lld %lld %lld %lld\n", static_cast<long long>(offset_.current),
        static_cast<long long>(offset_.switch_raw), static_cast<long long>(offset_.previous),
        static_cast<long long>(now));
      std::fclose(fp);
      std::rename(tmp.c_str(), path_.c_str());
    }
  }

  void reset(int64_t raw, int64_t now)
  {
    const int64_t value = now - kTargetLeadNs - raw;
    offset_ = {value, 0, value};
    initialized_ = true;
    write_record(now);
  }

  void update_leader(int64_t raw, int64_t now)
  {
    if (!initialized_) {
      if (!read_record(raw, now)) {
        reset(raw, now);
      }
      return;
    }
    const int64_t mapped = offset_.map(raw);
    if (std::llabs(mapped - now) > kHardResetNs) {
      reset(raw, now);
    } else if (offset_.switch_raw == 0 || raw >= offset_.switch_raw) {
      const int64_t error = mapped - (now - kTargetLeadNs);
      if (error > kFutureTriggerNs || error < kLagTriggerNs) {
        offset_.previous = offset_.current;
        offset_.current += std::clamp(-error, -kMaxStepNs, kMaxStepNs);
        offset_.switch_raw = raw + kSwitchLookaheadNs;
        write_record(now);
      }
    }
  }

  void update_follower(int64_t raw, int64_t now)
  {
    if (read_record(raw, now) ||
      (initialized_ && std::llabs(offset_.map(raw) - now) <= kHardResetNs))
    {
      return;
    }
    // Give the leader up to 50 ms, then seed the pair if it is still absent.
    for (int attempt = 0; attempt < 10; ++attempt) {
      if (read_record(raw, now)) {
        return;
      }
      ::usleep(5000);
    }
    reset(raw, now);
  }

  const std::string path_;
  const bool leader_;
  bool initialized_{false};
  Offset offset_;
};

}  // namespace hc_tj_camera_bridge
