#ifndef REMOTE_STICK_JOY_READER_H_
#define REMOTE_STICK_JOY_READER_H_

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>

namespace remote_stick {

struct JoyData {
  int64_t timestamp;
  std::vector<float> axes;   // [lx, ly, rx, ry] normalized to -1..1
  std::vector<int32_t> buttons;  // a, b, x, y, lb, rb, start, back, home, lo, ro, lt, rt
  int xx{0};  // D-pad X axis (raw)
  int yy{0};  // D-pad Y axis (raw)
};

class JoyReader {
 public:
  JoyReader();
  ~JoyReader();

  void start(const char* dev = "/dev/input/js0");
  void stop();
  void register_callback(std::function<void(std::shared_ptr<JoyData>)> cb);

 private:
  void read_loop(const char* dev);

  std::vector<std::function<void(std::shared_ptr<JoyData>)>> callbacks_;
  std::mutex callbacks_mutex_;
  std::atomic<bool> running_{false};
  std::unique_ptr<std::thread> read_thread_;
};

}  // namespace remote_stick

#endif  // REMOTE_STICK_JOY_READER_H_
