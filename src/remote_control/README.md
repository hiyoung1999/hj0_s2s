## Remote Control - Pure C++ Class API

Xbox joystick remote control, pure C++. No ROS2, no colcon.

### Build (standalone CMake)

```bash
cd remote_stick
./build.sh
```

Or manually:
```bash
cd remote_stick
mkdir -p build && cd build
cmake ..
make -j$(nproc)
```

### Usage (Class API)

```cpp
#include "remote_stick/remote_control.h"

remote_stick::RemoteControl rc;

rc.register_callback([](const remote_stick::RemoterValue& rv) {
  // Handle new remoter data
  for (size_t i = 0; i < rv.switch_names.size(); ++i) {
    // rv.switch_names[i], rv.switch_values[i]
  }
  for (size_t i = 0; i < rv.joystick_names.size(); ++i) {
    // rv.joystick_values[i].x, rv.joystick_values[i].y
  }
});

rc.start("/dev/input/js0");  // or rc.start() for default
// ...
RemoterValue latest = rc.getLatest();  // thread-safe
// ...
rc.stop();
```

### Run Example

```bash
cd remote_stick/build
./example_remote_control
# or with custom device:
./example_remote_control /dev/input/js1
```

### Data Format (RemoterValue)

- `switch_names` / `switch_values`: UP, DOWN, LEFT, RIGHT, A, B, X, Y, LB, RB, LT, RT, BACK, START
- `joystick_names` / `joystick_values`: LEFT_STICK, RIGHT_STICK (x, y in -1..1)
