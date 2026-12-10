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

    const int64_t q_raw_ns = ((raw_ns + 500000LL) / 1000000LL) * 1000000LL;
    const std::string path = "/dev/shm/hc_cam_clock_" + sync_clock_key_ + ".offset";

    auto try_read_valid = [&](int64_t max_drift_ns, int64_t & out_offset) -> bool {
      FILE * fp = std::fopen(path.c_str(), "r");
      if (!fp) {
        return false;
      }
      long long file_offset = 0;
      long long created_ns = 0;
      const int n = std::fscanf(fp, "%lld %lld", &file_offset, &created_ns);
      std::fclose(fp);
      if (n != 2) {
        return false;
      }
      if (std::llabs(now_ns - static_cast<int64_t>(created_ns)) > 3600000000000LL) {
        return false;
      }
      const int64_t mapped = static_cast<int64_t>(file_offset) + q_raw_ns;
      if (std::llabs(mapped - now_ns) > max_drift_ns) {
        return false;
      }
      out_offset = static_cast<int64_t>(file_offset);
      return true;
    };

    auto write_replace = [&](int64_t new_offset) {
      const std::string tmp = path + ".tmp." + std::to_string(static_cast<long long>(::getpid()));
      FILE * fp = std::fopen(tmp.c_str(), "w");
      if (fp) {
        std::fprintf(fp, "%lld %lld\n",
                     static_cast<long long>(new_offset),
                     static_cast<long long>(now_ns));
        std::fclose(fp);
        std::rename(tmp.c_str(), path.c_str());
      }
    };

    if (offset_initialized_) {
      if (std::llabs((clock_offset_ns_ + q_raw_ns) - now_ns) <= 5000000000LL) {
        const int64_t mapped_ns = clock_offset_ns_ + q_raw_ns;
        builtin_interfaces::msg::Time out_stamp;
        out_stamp.sec = static_cast<int32_t>(mapped_ns / 1000000000LL);
        out_stamp.nanosec = static_cast<uint32_t>(mapped_ns % 1000000000LL);
        return out_stamp;
      }
      int64_t disk_offset = 0;
      if (try_read_valid(2000000000LL, disk_offset)) {
        clock_offset_ns_ = disk_offset;
      } else {
        clock_offset_ns_ = now_ns - q_raw_ns;
        write_replace(clock_offset_ns_);
      }
    } else {
      const int64_t candidate_offset = now_ns - q_raw_ns;
      const int fd = ::open(path.c_str(), O_WRONLY | O_CREAT | O_EXCL, 0644);
      if (fd >= 0) {
        char buf[128];
        const int len = std::snprintf(
          buf, sizeof(buf), "%lld %lld\n",
          static_cast<long long>(candidate_offset),
          static_cast<long long>(now_ns));
        if (len > 0) {
          const ssize_t ignored = ::write(fd, buf, static_cast<size_t>(len));
          (void)ignored;
        }
        ::close(fd);
        clock_offset_ns_ = candidate_offset;
        offset_initialized_ = true;
      } else {
        int64_t disk_offset = 0;
        bool loaded = false;
        for (int attempt = 0; attempt < 10; ++attempt) {
          if (try_read_valid(5000000000LL, disk_offset)) {
            loaded = true;
            break;
          }
          ::usleep(5000);
        }
        if (loaded) {
          clock_offset_ns_ = disk_offset;
        } else {
          clock_offset_ns_ = candidate_offset;
          write_replace(clock_offset_ns_);
        }
        offset_initialized_ = true;
      }
    }

    const int64_t mapped_ns = clock_offset_ns_ + q_raw_ns;
    builtin_interfaces::msg::Time out_stamp;
    out_stamp.sec = static_cast<int32_t>(mapped_ns / 1000000000LL);
    out_stamp.nanosec = static_cast<uint32_t>(mapped_ns % 1000000000LL);
    return out_stamp;
  }

  std::string sync_clock_key_;
  bool offset_initialized_{false};
  int64_t clock_offset_ns_{0};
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
