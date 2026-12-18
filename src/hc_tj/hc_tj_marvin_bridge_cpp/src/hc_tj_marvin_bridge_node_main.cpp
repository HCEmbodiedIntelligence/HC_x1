#include "hc_tj_marvin_bridge_cpp/hc_tj_marvin_bridge_node.hpp"
#include "hc_tj_marvin_bridge_cpp/rt_thread_utils.hpp"

#include "rclcpp/rclcpp.hpp"

int main(int argc, char** argv) {
  namespace rt = hc_tj_marvin_bridge::rt;
  const int rt_cpu = rt::resolve_rt_cpu("HC_MARVIN_RT_CPU", 1);
  const auto support_cpus = rt::resolve_support_cpus(rt_cpu);
  if (!support_cpus.empty()) {
    // Set process affinity to support cores BEFORE rclcpp::init() and node creation
    // so all FastDDS background threads and waist Redis thread inherit support_cpus.
    rt::set_thread_affinity(0, support_cpus);
  }

  rclcpp::init(argc, argv);
  auto node = std::make_shared<hc_tj_marvin_bridge::HcTjMarvinBridgeNode>();

  const int target_rtprio = rt::env_int("HC_MARVIN_RTPRIO", 45);
  const int target_nice = rt::env_int("HC_MARVIN_NICE", -15);
  const auto setup = rt::pin_main_rt_thread(rt_cpu, support_cpus, target_rtprio, target_nice);
  RCLCPP_INFO(
      node->get_logger(),
      "[RT-Affinity] main_tid=%d pinned_rt_cpu=%d support_cpus=[%s] moved_aux=%d "
      "sched_fifo=%s(rtprio=%d) nice=%d",
      static_cast<int>(setup.main_tid), setup.pinned_rt_cpu,
      rt::format_cpu_set(setup.support_cpus).c_str(), setup.moved_aux_threads,
      setup.fifo_ok ? "on" : "off", setup.applied_rtprio, setup.applied_nice);

  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
