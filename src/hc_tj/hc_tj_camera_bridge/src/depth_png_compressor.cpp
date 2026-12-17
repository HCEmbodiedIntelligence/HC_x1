#include <libdeflate.h>
#ifdef __ARM_NEON
#include <arm_neon.h>
#endif

#include <algorithm>
#include <cmath>
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fcntl.h>
#include <unistd.h>

#include <cstdint>
#include <cstring>
#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>

namespace {

inline void write_be32(uint8_t * dst, uint32_t value) noexcept
{
  dst[0] = static_cast<uint8_t>((value >> 24) & 0xFFU);
  dst[1] = static_cast<uint8_t>((value >> 16) & 0xFFU);
  dst[2] = static_cast<uint8_t>((value >> 8) & 0xFFU);
  dst[3] = static_cast<uint8_t>(value & 0xFFU);
}

inline void swap16_row_le_to_be(const uint8_t * src, uint8_t * dst, size_t row_bytes) noexcept
{
  size_t x = 0;
#ifdef __ARM_NEON
  for (; x + 16 <= row_bytes; x += 16) {
    uint8x16_t v = vld1q_u8(src + x);
    v = vrev16q_u8(v);
    vst1q_u8(dst + x, v);
  }
#endif
  for (; x + 2 <= row_bytes; x += 2) {
    dst[x] = src[x + 1];
    dst[x + 1] = src[x];
  }
}

inline void apply_sub_filter_bpp2_inplace(uint8_t * row, size_t row_bytes) noexcept
{
  if (row_bytes <= 2) {
    return;
  }
  for (size_t i = row_bytes - 1; i >= 2; --i) {
    row[i] = static_cast<uint8_t>(row[i] - row[i - 2]);
  }
}

}  // namespace

class DepthPngCompressor : public rclcpp::Node
{
public:
  DepthPngCompressor()
  : Node("depth_png_compressor")
  {
    const auto input_topic = declare_parameter<std::string>(
      "input_topic", "/cameras/eye/depth");
    const auto output_topic = declare_parameter<std::string>(
      "output_topic", "/io_teleop/camera_head/depth");
    png_compression_ = std::clamp(
      static_cast<int>(declare_parameter<int>("png_compression", 1)), 0, 12);
    use_sub_filter_ = declare_parameter<bool>("png_filter_sub", true);
    output_frame_id_ = declare_parameter<std::string>("output_frame_id", "");
    normalize_stamp_ = declare_parameter<bool>("normalize_stamp", true);
    sync_clock_key_ = declare_parameter<std::string>("sync_clock_key", "");
    sync_clock_leader_ = declare_parameter<bool>("sync_clock_leader", false);

    if (png_compression_ > 0) {
      compressor_ = libdeflate_alloc_compressor(png_compression_);
      if (!compressor_) {
        RCLCPP_ERROR(
          get_logger(),
          "Failed to allocate libdeflate compressor (level=%d)", png_compression_);
      }
    }

    // Depth is a live sensor stream. Do not let a slow network subscriber
    // back-pressure capture/compression or queue stale frames.
    auto output_qos = rclcpp::QoS(rclcpp::KeepLast(6))
      .best_effort().durability_volatile();
    publisher_ = create_publisher<sensor_msgs::msg::CompressedImage>(output_topic, output_qos);
    subscription_ = create_subscription<sensor_msgs::msg::Image>(
      input_topic,
      rclcpp::SensorDataQoS().keep_last(6),
      std::bind(&DepthPngCompressor::on_image, this, std::placeholders::_1));

    RCLCPP_INFO(
      get_logger(),
      "depth PNG compressor (fast NEON+libdeflate): %s -> %s (compression=%d, sub_filter=%s)",
      input_topic.c_str(), output_topic.c_str(), png_compression_,
      (png_compression_ > 0 && use_sub_filter_) ? "true" : "false");
  }

  ~DepthPngCompressor() override
  {
    if (compressor_) {
      libdeflate_free_compressor(compressor_);
      compressor_ = nullptr;
    }
  }

private:
  bool encode_16bit_png(
    const uint8_t * data,
    uint32_t width,
    uint32_t height,
    uint32_t step,
    std::vector<uint8_t> & out)
  {
    const size_t row_bytes = static_cast<size_t>(width) * 2U;
    if (width == 0 || height == 0 || step < row_bytes) {
      return false;
    }
    const size_t scan_stride = row_bytes + 1U;
    const size_t raw_len = scan_stride * static_cast<size_t>(height);
    const bool apply_sub = (png_compression_ > 0 && compressor_ != nullptr && use_sub_filter_);

    scanline_buf_.resize(raw_len);
    for (uint32_t y = 0; y < height; ++y) {
      const uint8_t * src_row = data + static_cast<size_t>(y) * static_cast<size_t>(step);
      uint8_t * dst_row = scanline_buf_.data() + static_cast<size_t>(y) * scan_stride;
      dst_row[0] = apply_sub ? 1U : 0U;
      swap16_row_le_to_be(src_row, dst_row + 1U, row_bytes);
      if (apply_sub) {
        apply_sub_filter_bpp2_inplace(dst_row + 1U, row_bytes);
      }
    }

    const bool use_deflate = (png_compression_ > 0 && compressor_ != nullptr);
    const size_t max_zlen = use_deflate
      ? libdeflate_zlib_compress_bound(compressor_, raw_len)
      : (2U + raw_len + ((raw_len + 65534U) / 65535U) * 5U + 4U);

    // 8B PNG sig + 25B IHDR + (12B + zlen) IDAT + 12B IEND
    out.resize(8U + 25U + 12U + max_zlen + 12U);
    uint8_t * p = out.data();

    static constexpr uint8_t kPngSig[8] = {137, 80, 78, 71, 13, 10, 26, 10};
    std::memcpy(p, kPngSig, 8U);
    p += 8U;

    // IHDR chunk
    write_be32(p, 13U);
    p += 4U;
    uint8_t * ihdr_start = p;
    std::memcpy(p, "IHDR", 4U);
    p += 4U;
    write_be32(p, width);
    p += 4U;
    write_be32(p, height);
    p += 4U;
    *p++ = 16U;  // bit depth = 16
    *p++ = 0U;   // color type = 0 (grayscale)
    *p++ = 0U;   // compression method = 0 (deflate)
    *p++ = 0U;   // filter method = 0
    *p++ = 0U;   // interlace = 0 (none)
    write_be32(p, libdeflate_crc32(0U, ihdr_start, 17U));
    p += 4U;

    // IDAT chunk
    uint8_t * idat_len_ptr = p;
    p += 4U;
    uint8_t * idat_type_ptr = p;
    std::memcpy(p, "IDAT", 4U);
    p += 4U;

    size_t zlen = 0U;
    if (use_deflate) {
      zlen = libdeflate_zlib_compress(
        compressor_, scanline_buf_.data(), raw_len, p, max_zlen);
      if (zlen == 0U) {
        return false;
      }
    } else {
      uint8_t * z = p;
      *z++ = 0x78U;
      *z++ = 0x01U;
      size_t rem = raw_len;
      size_t off = 0U;
      while (rem > 0U) {
        const uint16_t blk = rem > 65535U ? 65535U : static_cast<uint16_t>(rem);
        *z++ = (rem <= 65535U) ? 0x01U : 0x00U;
        *z++ = static_cast<uint8_t>(blk & 0xFFU);
        *z++ = static_cast<uint8_t>((blk >> 8) & 0xFFU);
        const uint16_t nblk = static_cast<uint16_t>(~blk);
        *z++ = static_cast<uint8_t>(nblk & 0xFFU);
        *z++ = static_cast<uint8_t>((nblk >> 8) & 0xFFU);
        std::memcpy(z, scanline_buf_.data() + off, blk);
        z += blk;
        off += blk;
        rem -= blk;
      }
      const uint32_t adler = libdeflate_adler32(1U, scanline_buf_.data(), raw_len);
      write_be32(z, adler);
      z += 4U;
      zlen = static_cast<size_t>(z - p);
    }

    write_be32(idat_len_ptr, static_cast<uint32_t>(zlen));
    p += zlen;
    write_be32(p, libdeflate_crc32(0U, idat_type_ptr, 4U + zlen));
    p += 4U;

    // IEND chunk (fixed precomputed CRC)
    static constexpr uint8_t kIend[12] = {
      0x00, 0x00, 0x00, 0x00, 0x49, 0x45, 0x4E, 0x44, 0xAE, 0x42, 0x60, 0x82
    };
    std::memcpy(p, kIend, 12U);
    p += 12U;

    out.resize(static_cast<size_t>(p - out.data()));
    return true;
  }

  void on_image(const sensor_msgs::msg::Image::ConstSharedPtr msg)
  {
    if (msg->encoding != "16UC1" && msg->encoding != "mono16") {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Unsupported depth encoding: %s (expected 16UC1 or mono16)",
        msg->encoding.c_str());
      return;
    }
    if (msg->is_bigendian != 0) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Big-endian depth images are not supported");
      return;
    }
    const size_t minimum_size =
      static_cast<size_t>(msg->step) * static_cast<size_t>(msg->height);
    if (msg->data.size() < minimum_size) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Depth payload is too short: got %zu, expected at least %zu",
        msg->data.size(), minimum_size);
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
    // Lossless, directly decodable standard 16-bit PNG (RFC 2083).
    output->format = msg->encoding + "; png";
    if (!encode_16bit_png(msg->data.data(), msg->width, msg->height, msg->step, output->data)) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "Depth PNG encoding failed");
      return;
    }

    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "Depth PNG: %ux%u, raw=%zu bytes, compressed=%zu bytes (%.1f%%)",
      msg->width, msg->height, msg->data.size(), output->data.size(),
      100.0 * static_cast<double>(output->data.size()) /
      static_cast<double>(msg->data.size()));
    publisher_->publish(std::move(output));
  }

  int png_compression_ = 1;
  bool use_sub_filter_ = true;
  std::string output_frame_id_;
  bool normalize_stamp_ = true;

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
  libdeflate_compressor * compressor_ = nullptr;
  std::vector<uint8_t> scanline_buf_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr subscription_;
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr publisher_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DepthPngCompressor>());
  rclcpp::shutdown();
  return 0;
}
