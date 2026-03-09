# Remote Control - 纯 C++ 类 API

Xbox 手柄遥控，纯 C++ 实现。无 ROS2，无 colcon。

## 编译（standalone CMake）

```bash
cd remote_stick
./build.sh
```

或手动：
```bash
cd remote_stick
mkdir -p build && cd build
cmake ..
make -j$(nproc)
```

## 使用方法（类调用）

```cpp
#include "remote_stick/remote_control.h"

remote_stick::RemoteControl rc;

rc.register_callback([](const remote_stick::RemoterValue& rv) {
  // 处理新的遥控数据
  for (size_t i = 0; i < rv.switch_names.size(); ++i) {
    // rv.switch_names[i], rv.switch_values[i]
  }
  for (size_t i = 0; i < rv.joystick_names.size(); ++i) {
    // rv.joystick_values[i].x, rv.joystick_values[i].y
  }
});

rc.start("/dev/input/js0");  // 或 rc.start() 使用默认设备
// ...
RemoterValue latest = rc.getLatest();  // 线程安全
// ...
rc.stop();
```

## 运行示例

```bash
cd remote_stick/build
./example_remote_control
# 或指定设备：
./example_remote_control /dev/input/js1
```

## 数据格式 (RemoterValue)

- `switch_names` / `switch_values`: UP, DOWN, LEFT, RIGHT, A, B, X, Y, LB, RB, LT, RT, BACK, START
- `joystick_names` / `joystick_values`: LEFT_STICK, RIGHT_STICK (x, y 范围 -1..1)
