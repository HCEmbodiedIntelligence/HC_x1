// Run with a private directory, without ROS or any shared-memory access.
#include "camera_clock_sync.hpp"

#include <cassert>
#include <fstream>

using hc_tj_camera_bridge::CameraClockSync;

struct Stamp
{
  int32_t sec;
  uint32_t nanosec;
};

constexpr int64_t ms = 1000000;
constexpr int64_t second = 1000 * ms;

int64_t normalize(CameraClockSync & clock, int64_t raw, int64_t wall)
{
  const Stamp input{static_cast<int32_t>(raw / second), static_cast<uint32_t>(raw % second)};
  const auto out = clock.normalize(input, wall);
  return out.sec * second + out.nanosec;
}

int main(int argc, char ** argv)
{
  assert(argc == 2);
  const std::string dir = argv[1];
  const std::string path = dir + "/hc_cam_clock_head.offset";
  const int64_t wall = 200 * second;
  const int64_t raw = 10 * second;

  CameraClockSync color("head", true, dir);
  CameraClockSync depth("head", false, dir);
  CameraClockSync unpaired("", true, dir);
  assert(normalize(color, 123, wall) == wall);
  assert(normalize(color, wall - 10 * second, wall) == wall - 10 * second);
  assert(normalize(unpaired, raw, wall) == wall);
  assert(!std::ifstream(path));

  assert(normalize(color, raw, wall) == wall - 10 * ms);
  assert(normalize(depth, raw + 499999, wall + ms) == wall - 10 * ms);
  assert(normalize(depth, raw + 500000, wall + ms) == wall - 9 * ms);

  // A lag correction at +33 ms takes effect at +83 ms for both streams.
  assert(normalize(color, raw + 33 * ms, wall + 63 * ms) == wall + 23 * ms);
  int64_t current, switch_at, previous, written;
  std::ifstream record(path);
  assert(record >> current >> switch_at >> previous >> written);
  assert(previous == wall - 10 * ms - raw && current == previous + 15 * ms);
  assert(switch_at == raw + 83 * ms && written == wall + 63 * ms);
  assert(normalize(depth, raw + 82 * ms, wall + 112 * ms) == wall + 72 * ms);
  assert(normalize(color, raw + 83 * ms, wall + 113 * ms) == wall + 88 * ms);
  assert(normalize(depth, raw + 83 * ms, wall + 116 * ms) == wall + 88 * ms);

  // A restarted leader loads the shared mapping. An unrelated camera stays independent.
  CameraClockSync restarted("head", true, dir);
  CameraClockSync wrist("wrist", true, dir);
  assert(normalize(restarted, raw + 83 * ms, wall + 113 * ms) == wall + 88 * ms);
  assert(normalize(wrist, raw, wall + second) == wall + second - 10 * ms);
  assert(normalize(depth, raw + 83 * ms, wall + 116 * ms) == wall + 88 * ms);

  // Cache survives a partial record. A >5 s discontinuity triggers a hard reset.
  std::ofstream(path) << "bad record";
  assert(normalize(depth, raw + 83 * ms, wall + 116 * ms) == wall + 88 * ms);
  assert(normalize(restarted, raw, wall + 6 * second) == wall + 6 * second - 10 * ms);
  assert(normalize(depth, raw, wall + 6 * second + ms) == wall + 6 * second - 10 * ms);

  CameraClockSync first_depth("left", false, dir);
  CameraClockSync late_color("left", true, dir);
  assert(normalize(first_depth, raw, wall) == wall - 10 * ms);
  assert(normalize(late_color, raw, wall + 3 * ms) == wall - 10 * ms);
}
