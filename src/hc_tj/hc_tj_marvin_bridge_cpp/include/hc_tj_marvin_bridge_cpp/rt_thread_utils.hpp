#ifndef HC_TJ_MARVIN_BRIDGE_CPP__RT_THREAD_UTILS_HPP_
#define HC_TJ_MARVIN_BRIDGE_CPP__RT_THREAD_UTILS_HPP_

#include <dirent.h>
#include <sched.h>
#include <sys/resource.h>
#include <sys/syscall.h>
#include <unistd.h>

#include <cctype>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <set>
#include <sstream>
#include <string>

namespace hc_tj_marvin_bridge::rt {

inline pid_t current_tid() {
  return static_cast<pid_t>(::syscall(SYS_gettid));
}

inline std::set<int> parse_cpu_list(const std::string& text) {
  std::set<int> cpus;
  std::stringstream ss(text);
  std::string token;
  while (std::getline(ss, token, ',')) {
    std::size_t start = 0;
    while (start < token.size() && std::isspace(static_cast<unsigned char>(token[start]))) {
      ++start;
    }
    std::size_t end = token.size();
    while (end > start && std::isspace(static_cast<unsigned char>(token[end - 1]))) {
      --end;
    }
    if (start >= end) {
      continue;
    }
    const std::string item = token.substr(start, end - start);
    const auto dash = item.find('-');
    try {
      if (dash != std::string::npos) {
        const int a = std::stoi(item.substr(0, dash));
        const int b = std::stoi(item.substr(dash + 1));
        for (int c = a; c <= b; ++c) {
          if (c >= 0 && c < CPU_SETSIZE) {
            cpus.insert(c);
          }
        }
      } else {
        const int c = std::stoi(item);
        if (c >= 0 && c < CPU_SETSIZE) {
          cpus.insert(c);
        }
      }
    } catch (...) {
      continue;
    }
  }
  return cpus;
}

inline std::set<int> read_sysfs_cpus(const char* path) {
  std::ifstream ifs(path);
  if (!ifs.is_open()) {
    return {};
  }
  std::string line;
  std::getline(ifs, line);
  return parse_cpu_list(line);
}

inline std::string format_cpu_set(const std::set<int>& cpus) {
  std::ostringstream oss;
  bool first = true;
  for (int c : cpus) {
    if (!first) {
      oss << ",";
    }
    oss << c;
    first = false;
  }
  return oss.str();
}

inline bool set_thread_affinity(pid_t tid, const std::set<int>& cpus) {
  if (cpus.empty()) {
    return false;
  }
  cpu_set_t mask;
  CPU_ZERO(&mask);
  for (int c : cpus) {
    if (c >= 0 && c < CPU_SETSIZE) {
      CPU_SET(c, &mask);
    }
  }
  return ::sched_setaffinity(tid, sizeof(mask), &mask) == 0;
}

inline int env_int(const char* name, int fallback) {
  const char* raw = std::getenv(name);
  if (raw == nullptr || *raw == '\0') {
    return fallback;
  }
  try {
    return std::stoi(raw);
  } catch (...) {
    return fallback;
  }
}

struct RtSetupResult {
  pid_t main_tid = 0;
  int pinned_rt_cpu = -1;
  std::set<int> support_cpus;
  int moved_aux_threads = 0;
  bool fifo_ok = false;
  int applied_rtprio = 0;
  bool nice_ok = false;
  int applied_nice = 0;
};

inline std::set<int> resolve_support_cpus(int rt_cpu) {
  const auto online = read_sysfs_cpus("/sys/devices/system/cpu/online");
  const auto isolated = read_sysfs_cpus("/sys/devices/system/cpu/isolated");
  const char* env_support = std::getenv("HC_SUPPORT_CPUS");
  if (env_support != nullptr && *env_support != '\0') {
    auto parsed = parse_cpu_list(env_support);
    std::set<int> valid;
    for (int c : parsed) {
      if (online.count(c) && c != rt_cpu) {
        valid.insert(c);
      }
    }
    if (!valid.empty()) {
      return valid;
    }
  }
  // On 12-core X1L (0-11, isolcpus=1-3), CPUs 4-5 are dedicated control support cores.
  if (online.count(4) && online.count(5) && !isolated.count(4) && !isolated.count(5)) {
    return {4, 5};
  }
  std::set<int> fallback;
  for (int c : online) {
    if (!isolated.count(c) && c != 0 && c != rt_cpu) {
      fallback.insert(c);
    }
  }
  if (fallback.empty()) {
    for (int c : online) {
      if (c != rt_cpu) {
        fallback.insert(c);
      }
    }
  }
  return fallback;
}

inline int resolve_rt_cpu(const char* env_name, int preferred_isolated_cpu) {
  const char* raw = std::getenv(env_name);
  const auto online = read_sysfs_cpus("/sys/devices/system/cpu/online");
  const auto isolated = read_sysfs_cpus("/sys/devices/system/cpu/isolated");
  if (raw != nullptr && *raw != '\0') {
    const std::string val(raw);
    if (val == "off" || val == "none" || val == "false") {
      return -1;
    }
    if (val != "auto") {
      try {
        const int explicit_cpu = std::stoi(val);
        return online.count(explicit_cpu) ? explicit_cpu : -1;
      } catch (...) {
        return -1;
      }
    }
  }
  if (online.count(preferred_isolated_cpu) && isolated.count(preferred_isolated_cpu)) {
    return preferred_isolated_cpu;
  }
  return -1;
}

inline int fence_non_main_threads_to_support(pid_t main_tid, const std::set<int>& support_cpus) {
  if (support_cpus.empty()) {
    return 0;
  }
  DIR* dir = ::opendir("/proc/self/task");
  if (dir == nullptr) {
    return 0;
  }
  int moved = 0;
  while (struct dirent* ent = ::readdir(dir)) {
    if (ent->d_name[0] == '.') {
      continue;
    }
    try {
      const pid_t tid = static_cast<pid_t>(std::stoi(ent->d_name));
      if (tid > 0 && tid != main_tid) {
        if (set_thread_affinity(tid, support_cpus)) {
          ++moved;
        }
      }
    } catch (...) {
      continue;
    }
  }
  ::closedir(dir);
  return moved;
}

inline RtSetupResult pin_main_rt_thread(int rt_cpu,
                                        const std::set<int>& support_cpus,
                                        int target_rtprio,
                                        int target_nice) {
  RtSetupResult res;
  res.main_tid = current_tid();
  res.support_cpus = support_cpus;
  res.moved_aux_threads = fence_non_main_threads_to_support(res.main_tid, support_cpus);
  if (rt_cpu >= 0 && set_thread_affinity(0, {rt_cpu})) {
    res.pinned_rt_cpu = rt_cpu;
  }
  if (target_nice < 0) {
    if (::setpriority(PRIO_PROCESS, 0, target_nice) == 0) {
      res.nice_ok = true;
    }
    res.applied_nice = ::getpriority(PRIO_PROCESS, 0);
  }
  if (target_rtprio > 0) {
    struct sched_param param {};
    param.sched_priority = target_rtprio;
    if (::sched_setscheduler(0, SCHED_FIFO, &param) == 0) {
      res.fifo_ok = true;
      res.applied_rtprio = target_rtprio;
    }
  }
  return res;
}

}  // namespace hc_tj_marvin_bridge::rt

#endif  // HC_TJ_MARVIN_BRIDGE_CPP__RT_THREAD_UTILS_HPP_
