#include <algorithm>
#include <cmath>
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fcntl.h>
#include <unistd.h>

#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>

class ImageJpegCompressor : public rclcpp::Node
{
public:
  ImageJpegCompressor()
  : Node("image_jpeg_compressor")
  {
    const auto input_topic = declare_parameter<std::string>("input_topic", "/cameras/eye/color");
    const auto output_topic = declare_parameter<std::string>(
      "output_topic", "/io_teleop/camera_head/color");
    jpeg_quality_ = std::clamp(
      static_cast<int>(declare_parameter<int>("jpeg_quality", 80)), 1, 100);
    output_format_ = declare_parameter<std::string>("output_format", "jpeg");
    output_frame_id_ = declare_parameter<std::string>("output_frame_id", "");
    normalize_stamp_ = declare_parameter<bool>("normalize_stamp", true);
    sync_clock_key_ = declare_parameter<std::string>("sync_clock_key", "");
    sync_clock_leader_ = declare_parameter<bool>("sync_clock_leader", true);

    // Color is a live sensor stream.  Always prefer the newest frame and do
    // not block the camera path when a subscriber cannot keep up.
    auto output_qos = rclcpp::QoS(rclcpp::KeepLast(1))
      .best_effort().durability_volatile();
    publisher_ = create_publisher<sensor_msgs::msg::CompressedImage>(output_topic, output_qos);
    subscription_ = create_subscription<sensor_msgs::msg::Image>(
      input_topic,
      rclcpp::SensorDataQoS().keep_last(1),
      std::bind(&ImageJpegCompressor::on_image, this, std::placeholders::_1));

    RCLCPP_INFO(
      get_logger(), "camera bridge: %s -> %s (format=%s, quality=%d)",
      input_topic.c_str(), output_topic.c_str(), output_format_.c_str(), jpeg_quality_);
  }

private:
  void on_image(const sensor_msgs::msg::Image::ConstSharedPtr msg)
  {
    try {
      cv::Mat image;
      if (msg->encoding == "bgr8") {
        image = cv::Mat(
          static_cast<int>(msg->height), static_cast<int>(msg->width), CV_8UC3,
          const_cast<unsigned char *>(msg->data.data()), static_cast<size_t>(msg->step));
      } else if (msg->encoding == "rgb8") {
        const cv::Mat rgb(
          static_cast<int>(msg->height), static_cast<int>(msg->width), CV_8UC3,
          const_cast<unsigned char *>(msg->data.data()), static_cast<size_t>(msg->step));
        cv::cvtColor(rgb, image, cv::COLOR_RGB2BGR);
      } else if (msg->encoding == "mono8") {
        image = cv::Mat(
          static_cast<int>(msg->height), static_cast<int>(msg->width), CV_8UC1,
          const_cast<unsigned char *>(msg->data.data()), static_cast<size_t>(msg->step));
      } else {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000, "Unsupported image encoding: %s",
          msg->encoding.c_str());
        return;
      }

      auto output = std::make_unique<sensor_msgs::msg::CompressedImage>();
      output->header = msg->header;
      if (!output_frame_id_.empty()) {
        output->header.frame_id = output_frame_id_;
      }
      if (normalize_stamp_) {
        output->header.stamp = normalize_header_stamp(msg->header.stamp);
      }
      output->format = output_format_;
      const std::vector<int> params{cv::IMWRITE_JPEG_QUALITY, jpeg_quality_};
      if (!cv::imencode(".jpg", image, output->data, params)) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000, "JPEG encoding returned no data");
        return;
      }
      publisher_->publish(std::move(output));
    } catch (const cv::Exception & error) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "JPEG encoding failed: %s", error.what());
    }
  }

  int jpeg_quality_;
  std::string output_format_;
  std::string output_frame_id_;
  bool normalize_stamp_{true};

  builtin_interfaces::msg::Time normalize_header_stamp(const builtin_interfaces::msg::Time & raw_stamp)
  {
    const int64_t now_ns = system_clock_.now().nanoseconds();
    const int64_t raw_ns =
      static_cast<int64_t>(raw_stamp.sec) * 1000000000LL +
      static_cast<int64_t>(raw_stamp.nanosec);
    if (raw_stamp.sec == 0) {
      return rclcpp::Time(now_ns, RCL_SYSTEM_TIME);
    }
    if (std::llabs(now_ns - raw_ns) <= 10000000000LL) {
      return raw_stamp;
    }
    if (sync_clock_key_.empty()) {
      return rclcpp::Time(now_ns, RCL_SYSTEM_TIME);
    }

    constexpr int64_t kTargetLeadNs = 10000000LL;       // 10 ms behind compressor wall clock
    constexpr int64_t kFutureTriggerNs = 8000000LL;     // recalibrate when within 2 ms of now_ns
    constexpr int64_t kLagTriggerNs = -25000000LL;      // recalibrate when > 35 ms behind now_ns
    constexpr int64_t kMaxStepNs = 15000000LL;          // <= 15 ms per step keeps 30 Hz monotonic
    constexpr int64_t kSwitchLookaheadNs = 50000000LL;  // +50 ms raw horizon so color & depth switch together
    constexpr int64_t kHardResetNs = 5000000000LL;      // 5 s camera driver restart threshold

    const int64_t q_raw_ns = ((raw_ns + 500000LL) / 1000000LL) * 1000000LL;
    const std::string path = "/dev/shm/hc_cam_clock_" + sync_clock_key_ + ".offset";

    auto select_offset = [&](int64_t q_raw, int64_t curr, int64_t sw, int64_t prev) -> int64_t {
      return (sw > 0 && q_raw < sw) ? prev : curr;
    };

    auto read_record = [&](int64_t & out_curr, int64_t & out_sw, int64_t & out_prev) -> bool {
      FILE * fp = std::fopen(path.c_str(), "r");
      if (!fp) {
        return false;
      }
      long long c = 0, s = 0, p = 0, u = 0;
      const int n = std::fscanf(fp, "%lld %lld %lld %lld", &c, &s, &p, &u);
      std::fclose(fp);
      if (n != 4) {
        return false;
      }
      const int64_t sel = select_offset(
        q_raw_ns, static_cast<int64_t>(c), static_cast<int64_t>(s), static_cast<int64_t>(p));
      if (std::llabs((sel + q_raw_ns) - now_ns) > kHardResetNs) {
        return false;
      }
      out_curr = static_cast<int64_t>(c);
      out_sw = static_cast<int64_t>(s);
      out_prev = static_cast<int64_t>(p);
      return true;
    };

    auto write_record = [&](int64_t curr, int64_t sw, int64_t prev) {
      const std::string tmp = path + ".tmp." + std::to_string(static_cast<long long>(::getpid()));
      FILE * fp = std::fopen(tmp.c_str(), "w");
      if (fp) {
        std::fprintf(
          fp, "%lld %lld %lld %lld\n",
          static_cast<long long>(curr),
          static_cast<long long>(sw),
          static_cast<long long>(prev),
          static_cast<long long>(now_ns));
        std::fclose(fp);
        std::rename(tmp.c_str(), path.c_str());
      }
    };

    if (sync_clock_leader_) {
      if (!offset_initialized_) {
        int64_t c = 0, s = 0, p = 0;
        if (read_record(c, s, p)) {
          curr_offset_ns_ = c;
          switch_q_raw_ns_ = s;
          prev_offset_ns_ = p;
        } else {
          curr_offset_ns_ = (now_ns - kTargetLeadNs) - q_raw_ns;
          prev_offset_ns_ = curr_offset_ns_;
          switch_q_raw_ns_ = 0;
          write_record(curr_offset_ns_, switch_q_raw_ns_, prev_offset_ns_);
        }
        offset_initialized_ = true;
      } else {
        const int64_t active_offset = select_offset(
          q_raw_ns, curr_offset_ns_, switch_q_raw_ns_, prev_offset_ns_);
        const int64_t mapped = active_offset + q_raw_ns;
        if (std::llabs(mapped - now_ns) > kHardResetNs) {
          curr_offset_ns_ = (now_ns - kTargetLeadNs) - q_raw_ns;
          prev_offset_ns_ = curr_offset_ns_;
          switch_q_raw_ns_ = 0;
          write_record(curr_offset_ns_, switch_q_raw_ns_, prev_offset_ns_);
        } else if (switch_q_raw_ns_ == 0 || q_raw_ns >= switch_q_raw_ns_) {
          const int64_t err_ns = mapped - (now_ns - kTargetLeadNs);
          if (err_ns > kFutureTriggerNs || err_ns < kLagTriggerNs) {
            const int64_t step = std::clamp(-err_ns, -kMaxStepNs, kMaxStepNs);
            prev_offset_ns_ = curr_offset_ns_;
            curr_offset_ns_ = curr_offset_ns_ + step;
            switch_q_raw_ns_ = q_raw_ns + kSwitchLookaheadNs;
            write_record(curr_offset_ns_, switch_q_raw_ns_, prev_offset_ns_);
          }
        }
      }
    } else {
      int64_t c = 0, s = 0, p = 0;
      if (read_record(c, s, p)) {
        curr_offset_ns_ = c;
        switch_q_raw_ns_ = s;
        prev_offset_ns_ = p;
        offset_initialized_ = true;
      } else {
        const int64_t active_offset = select_offset(
          q_raw_ns, curr_offset_ns_, switch_q_raw_ns_, prev_offset_ns_);
        if (!offset_initialized_ || std::llabs((active_offset + q_raw_ns) - now_ns) > kHardResetNs) {
          bool loaded = false;
          for (int attempt = 0; attempt < 10; ++attempt) {
            if (read_record(c, s, p)) {
              curr_offset_ns_ = c;
              switch_q_raw_ns_ = s;
              prev_offset_ns_ = p;
              loaded = true;
              break;
            }
            ::usleep(5000);
          }
          if (!loaded) {
            curr_offset_ns_ = (now_ns - kTargetLeadNs) - q_raw_ns;
            prev_offset_ns_ = curr_offset_ns_;
            switch_q_raw_ns_ = 0;
            write_record(curr_offset_ns_, switch_q_raw_ns_, prev_offset_ns_);
          }
          offset_initialized_ = true;
        }
      }
    }

    const int64_t active_offset = select_offset(
      q_raw_ns, curr_offset_ns_, switch_q_raw_ns_, prev_offset_ns_);
    const int64_t mapped_ns = active_offset + q_raw_ns;
    builtin_interfaces::msg::Time out_stamp;
    out_stamp.sec = static_cast<int32_t>(mapped_ns / 1000000000LL);
    out_stamp.nanosec = static_cast<uint32_t>(mapped_ns % 1000000000LL);
    return out_stamp;
  }

  std::string sync_clock_key_;
  bool sync_clock_leader_{false};
  bool offset_initialized_{false};
  int64_t curr_offset_ns_{0};
  int64_t prev_offset_ns_{0};
  int64_t switch_q_raw_ns_{0};
  rclcpp::Clock system_clock_{RCL_SYSTEM_TIME};
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr subscription_;
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr publisher_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ImageJpegCompressor>());
  rclcpp::shutdown();
  return 0;
}
