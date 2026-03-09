# ehr_mujoco_sim

`ehr_mujoco_sim` 是纯 C++ MuJoCo 仿真接口库，**不依赖 ROS2**，提供：

- `libehr_mujoco_sim.a`：封装 MuJoCo 循环和 UI，供其他包链接。
- `EHR_Mujoco_Interface`：仿真入口，负责校验路径并启动仿真线程。
- `MJ_BRIDGE::MJ_Bridge`：管理 MuJoCo 数据，回读状态、写入控制力矩。
- `ehr_mujoco_interface_example`：最小可执行示例，演示如何加载模型启动仿真。
- GTest 用例：验证接口健壮性。

---

## 依赖概览

| 组件 | 作用 |
| --- | --- |
| MuJoCo 3.3.7 (`MUJOCO_DIR`) | 物理仿真引擎，需保证 `libmujoco.so` 可访问 |
| GLFW / GLEW | MuJoCo GUI 渲染 |
| Eigen3 | 线性代数 |

> 在非图形环境运行时，请提前配置虚拟显示或软件渲染。

---

## 构建与安装

### 使用 CMake 直接构建

```bash
cd s2s_cxx_ws/src/ehr_mujoco_ros2/src/ehr_mujoco_sim
mkdir build && cd build
cmake .. -DMUJOCO_DIR=/path/to/mujoco337
make
```

### 使用 colcon（可选）

```bash
colcon build --packages-select ehr_mujoco_sim \
    --cmake-args -DMUJOCO_DIR=/path/to/mujoco337
source install/setup.bash
```

产物位置：

- `lib/libehr_mujoco_sim.a`：静态库
- `bin/ehr_mujoco_interface_example`：示例
- `include/ehr_mujoco_sim/**`：头文件

---

## CLI 示例

```bash
./ehr_mujoco_interface_example <xml_path>
# 或
./ehr_mujoco_interface_example <xml_path> --no-run   # 仅校验参数，不启动仿真
```

重点：

- 启动前会检查模型文件是否存在。
- MuJoCo GUI 打开后可使用 Ctrl+C 退出。

---

## 在工程中使用

```cpp
#include "ehr_mujoco_interface.h"

// 方式一：仅指定 XML 路径
EHR_Mujoco_Interface sim("/path/to/model.xml");

// 方式二：使用配置结构体
MjInterfaceConfig config;
config.xml_path = "/path/to/model.xml";
config.joint_names = {};  // 空则使用 hj0 默认
config.motor_names = {};
EHR_Mujoco_Interface sim(config);

sim.Init();  // 或 sim.start_sim();

auto bridge = sim.get_bridge();
// bridge 提供 robot_state / joint_action 访问接口。

sim.stop_sim();
```

---

## 测试与常见排查

- 运行测试：
  ```bash
  ctest
  # 或
  ./ehr_mujoco_interface_test
  ```

- 常见问题：
  - `XML path is empty` → 检查构造函数传参。
  - `libmujoco.so` 找不到 → 更新 `MUJOCO_DIR` 或 `LD_LIBRARY_PATH`。
  - GUI 黑屏 → 确认 OpenGL/显示环境。
