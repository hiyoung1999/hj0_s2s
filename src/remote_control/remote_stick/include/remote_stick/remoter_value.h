#ifndef REMOTE_STICK_REMOTER_VALUE_H_
#define REMOTE_STICK_REMOTER_VALUE_H_

#include <cstdint>
#include <string>
#include <vector>

namespace remote_stick {

/// Joystick axis value (x, y normalized to -1..1)
struct JoystickValue {
  float x{0.f};
  float y{0.f};
};

/// Remoter value data (equivalent to ehr_message RemoterValue, no ROS dependency)
struct RemoterValue {
  int64_t timestamp{0};
  std::vector<std::string> switch_names;
  std::vector<int32_t> switch_values;
  std::vector<std::string> joystick_names;
  std::vector<JoystickValue> joystick_values;
};

}  // namespace remote_stick

#endif  // REMOTE_STICK_REMOTER_VALUE_H_
