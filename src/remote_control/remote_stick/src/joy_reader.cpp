#include "remote_stick/joy_reader.h"
#include "remote_stick/joy_drive.h"

#include <chrono>
#include <cmath>
#include <cstring>

#ifndef _WIN32
#include <cerrno>
#include <poll.h>
#include <unistd.h>
#endif

namespace remote_stick {

namespace {

constexpr int GAP_CTL = 2000;

inline double math_limit(double val, double min_, double max_) {
  if (val > max_) return max_;
  if (val < min_) return min_;
  return val;
}

double math_map(double val, double min_, double max_, double min_tar, double max_tar) {
  double val_new = math_limit(val, min_, max_);
  double rat = (max_tar - min_tar) / (max_ - min_);
  return (val_new - min_) * rat + min_tar;
}

std::shared_ptr<JoyData> xbox_map_to_joy_data(const xbox_map_t& map) {
  auto data = std::make_shared<JoyData>();
  data->timestamp = std::chrono::duration_cast<std::chrono::nanoseconds>(
                        std::chrono::steady_clock::now().time_since_epoch())
                        .count();

  // Axes: lx, ly, rx, ry normalized to -1..1 (same math_map as joy_stick.cpp)
  int lx = map.lx, ly = map.ly, rx = map.rx, ry = map.ry;
  if (std::fabs(lx) < GAP_CTL) lx = 0;
  if (std::fabs(ly) < GAP_CTL) ly = 0;
  if (std::fabs(rx) < GAP_CTL) rx = 0;
  if (std::fabs(ry) < GAP_CTL) ry = 0;

  data->axes = {
      static_cast<float>(math_map(static_cast<double>(-lx), -32767.0, 32767.0, -1.0, 1.0)),
      static_cast<float>(math_map(static_cast<double>(-ly), -32767.0, 32767.0, -1.0, 1.0)),
      static_cast<float>(math_map(static_cast<double>(-rx), -32767.0, 32767.0, -1.0, 1.0)),
      static_cast<float>(math_map(static_cast<double>(-ry), -32767.0, 32767.0, -1.0, 1.0)),
  };

  data->xx = map.xx;
  data->yy = map.yy;

  // Buttons: a, b, x, y, lb, rb, start, back, home, lo, ro, lt, rt
  data->buttons = {
      map.a ? 1 : 0,
      map.b ? 1 : 0,
      map.x ? 1 : 0,
      map.y ? 1 : 0,
      map.lb ? 1 : 0,
      map.rb ? 1 : 0,
      map.start ? 1 : 0,
      map.back ? 1 : 0,
      map.home ? 1 : 0,
      map.lo ? 1 : 0,
      map.ro ? 1 : 0,
      (map.lt > -32767 + GAP_CTL * 10) ? 1 : 0,
      (map.rt > -32767 + GAP_CTL * 10) ? 1 : 0,
  };

  return data;
}

}  // namespace

JoyReader::JoyReader() = default;

JoyReader::~JoyReader() {
  stop();
}

void JoyReader::start(const char* dev) {
  if (running_.exchange(true)) {
    return;  // already running
  }
  read_thread_ = std::make_unique<std::thread>(&JoyReader::read_loop, this, dev);
}

void JoyReader::stop() {
  if (!running_.exchange(false)) {
    return;
  }
  if (read_thread_ && read_thread_->joinable()) {
    read_thread_->join();
  }
  read_thread_.reset();
}

void JoyReader::register_callback(std::function<void(std::shared_ptr<JoyData>)> cb) {
  std::lock_guard<std::mutex> lock(callbacks_mutex_);
  callbacks_.push_back(std::move(cb));
}

void JoyReader::read_loop(const char* dev) {
  xbox_map_t map;
  std::memset(&map, 0, sizeof(xbox_map_t));
  map.lt = -32767;
  map.rt = -32767;

  int xbox_fd = xbox_open(dev);
  if (xbox_fd < 0) {
    running_.store(false);
    return;
  }

  while (running_.load()) {
#ifndef _WIN32
    // Use poll with timeout so we can check running_ and exit promptly on stop()
    struct pollfd pfd = {xbox_fd, POLLIN, 0};
    int ret = poll(&pfd, 1, 100);
    if (!running_.load()) break;
    if (ret <= 0) continue;  // timeout or error
    if (!(pfd.revents & POLLIN)) continue;
#endif
    int len = xbox_map_read(xbox_fd, &map);
    if (len < 0) {
      usleep(10 * 1000);
      continue;
    }

    auto data = xbox_map_to_joy_data(map);

    std::vector<std::function<void(std::shared_ptr<JoyData>)>> callbacks_copy;
    {
      std::lock_guard<std::mutex> lock(callbacks_mutex_);
      callbacks_copy = callbacks_;
    }
    for (const auto& cb : callbacks_copy) {
      if (cb) cb(data);
    }

    usleep(10 * 1000);
  }

  xbox_close(xbox_fd);
}

}  // namespace remote_stick
