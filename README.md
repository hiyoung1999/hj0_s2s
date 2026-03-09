# s2s_cxx_ws

Sim2Sim 仿真工作空间：基于 MuJoCo 的四足机器人 RL 策略部署，支持摇杆控制与策略推理。

## 目录结构

```
s2s_cxx_ws/
├── lib/                    # 第三方库（需自行准备）
│   ├── libtorch/           # LibTorch (CPU 版)
│   └── mujoco337/         # MuJoCo 3.3.7
├── src/
│   ├── sim2sim_app/       # 主程序：MuJoCo + RL 控制
│   ├── sim2sim_hj0/       # hj0 机器人 RL 控制器
│   ├── ehr_mujoco_ros2/   # MuJoCo 仿真接口
│   ├── remote_control/    # 摇杆远程控制
│   ├── hj0_description/   # hj0 URDF/XML 模型
│   └── check/             # FSM_State_NN 等对比/检查代码
└── build/                 # 构建输出
```

## 依赖

| 依赖 | 版本/说明 |
|------|-----------|
| CMake | ≥ 3.16 |
| C++ 编译器 | 支持 C++17 (GCC 8+ / Clang 7+) |
| Eigen3 | `apt install libeigen3-dev` |
| yaml-cpp | `apt install libyaml-cpp-dev` |
| GLFW / GLEW | MuJoCo GUI 渲染 |
| MuJoCo | 3.3.7，置于 `lib/mujoco337/` |
| LibTorch | CPU 版，置于 `lib/libtorch/` |

### 第三方库准备

仓库内提供压缩包，clone 后解压即可：

```bash
cd lib
unzip mujoco337.zip    # 得到 mujoco337/
cat libtorch.zip.aa libtorch.zip.ab > libtorch.zip && unzip libtorch.zip && rm libtorch.zip
cd ..

cd ..
unzip src/hj0_description.zip    # 在根目录解压，得到 src/hj0_description/
```

> **说明**：`hj0_description.zip` 不含 `usd/` 目录，Isaac Sim 用户可自行导出。

---

## 构建步骤

### 1. 进入工作空间

```bash
cd /path/to/amp_dog/s2s_cxx_ws
```

### 2. 创建并进入 build 目录

```bash
mkdir -p build
cd build
```

### 3. 配置 CMake

```bash
cmake ..
```

如需指定 MuJoCo 或 LibTorch 路径：

```bash
cmake .. \
  -DMUJOCO_DIR=/path/to/s2s_cxx_ws/lib/mujoco337 \
  -DTORCH_DIR=/path/to/s2s_cxx_ws/lib/libtorch
```

### 4. 编译

```bash
make -j$(nproc)
```

### 5. 产物位置

可执行文件在 `build/` 根目录：

- `sim2sim_app`：主程序（MuJoCo 仿真 + RL 策略控制）

---

## 运行步骤

### 1. 准备策略模型

将导出的 `policy.pt` 放到配置中指定的路径。默认 `rl_controller.yaml` 中为：

```yaml
RL_policy_path: "../policy/policy.pt"   # 相对 config 目录
```

即策略文件应位于 `src/sim2sim_hj0/policy/policy.pt`：

```bash
mkdir -p src/sim2sim_hj0/policy
cp /path/to/your/policy.pt src/sim2sim_hj0/policy/
```

### 2. 设置库路径（如需要）

若运行时找不到 `libmujoco.so`：

```bash
export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:$(pwd)/lib/mujoco337/lib
```

### 3. 运行主程序

**必须在 s2s_cxx_ws 根目录下运行**（因配置和模型路径为相对路径）：

```bash
cd /path/to/s2s_cxx_ws

./build/sim2sim_app src/hj0_description/urdf/hj0.xml
```

指定自定义 RL 配置：

```bash
./build/sim2sim_app src/hj0_description/urdf/hj0.xml src/sim2sim_hj0/config/rl_controller.yaml
```

### 4. 控制模式

| 模式 | 触发 | 说明 |
|------|------|------|
| STILL | 启动默认 | 无控制，Kp/Kd=0 |
| INIT | START+B | 3 秒内插值到默认姿态 |
| POLICY | START+A | 使用 RL 策略控制（需历史填充完成） |

### 5. 摇杆映射

- 左摇杆 Y → 前进/后退 (vx)
- 左摇杆 X → 左/右 (vy)
- 右摇杆 X → 转向 (wz)

---

## 配置说明

主配置：`src/sim2sim_hj0/config/rl_controller.yaml`

| 配置项 | 说明 |
|--------|------|
| `RL_policy_path` | 策略模型路径（相对 config 目录或绝对路径） |
| `RL_default_jit_pos` | 默认关节姿态 (rad) |
| `RL_jit_kp` / `RL_jit_kd` | PD 增益 |
| `vel_cmd_scale` | 速度指令缩放 [vx, vy, wz] |

---

## 常见问题

1. **`libmujoco.so` 找不到**
   - 设置 `LD_LIBRARY_PATH` 包含 `lib/mujoco337/lib`

2. **策略加载失败**
   - 检查 `RL_policy_path` 路径是否正确
   - 确认 `policy.pt` 与训练导出格式一致（含 obs_normalizer 等）

3. **无图形界面 / 黑屏**
   - 使用虚拟显示：`xvfb-run ./build/sim2sim_app ...`
   - 或配置软件渲染

4. **摇杆无响应**
   - 程序会提示 "Remote: not available"
   - 可继续运行，速度指令默认为 0

---

## 测试

```bash
cd build
ctest
```
