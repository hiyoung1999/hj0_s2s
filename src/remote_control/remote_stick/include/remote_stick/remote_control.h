#ifndef REMOTE_STICK_REMOTE_CONTROL_H_
#define REMOTE_STICK_REMOTE_CONTROL_H_

#include "remote_stick/joy_reader.h"
#include "remote_stick/remoter_value.h"

#include <atomic>
#include <functional>
#include <memory>
#include <mutex>

namespace remote_stick {

/// Remote control class: reads Xbox joystick and provides RemoterValue via callback.
/// No ROS2 dependency - pure C++ class API.
class RemoteControl {
 public:
  RemoteControl();
  ~RemoteControl();

  /// Start reading from device (default /dev/input/js0)
  void start(const char* dev = "/dev/input/js0");

  /// Stop reading
  void stop();

  /// Register callback invoked on each new RemoterValue
  void register_callback(std::function<void(const RemoterValue&)> cb);

  /// Get latest RemoterValue (thread-safe)
  RemoterValue getLatest() const;

  /// Check if running
  bool isRunning() const { return reader_ && running_; }

 private:
  void onJoyData(const JoyData& data);

  std::unique_ptr<JoyReader> reader_;
  std::function<void(const RemoterValue&)> callback_;
  mutable std::mutex latest_mutex_;
  RemoterValue latest_;
  std::atomic<bool> running_{false};
};

}  // namespace remote_stick

#endif  // REMOTE_STICK_REMOTE_CONTROL_H_
