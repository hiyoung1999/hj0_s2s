# 部署逻辑对比分析

**基准**：以当前部署逻辑 **sim2sim_hj0 (QuadRLWalk + rl_controller.yaml)** 为正确参考。

**对比对象**：FSM_State_NN（`check/` 目录）

本文档分析 FSM_State_NN 相对于当前部署的差异，并给出若需对齐当前部署时的修改建议。

---

## 一、当前部署基准概要

| 配置项 | 当前部署 (QuadRLWalk + rl_controller.yaml) |
|--------|-------------------------------------------|
| 默认关节姿态 | `(0.0, 0.9, -1.8)` rad/腿 |
| 速度指令 | 从 `SimStateProvider::get_vel_cmd()` 获取 |
| Kp | `[150, 200, 200, 150, 200, 200, 150, 200, 200, 150, 200, 200]`（hip=150, thigh/calf=200） |
| Kd | `[4, 5, 5, 4, 5, 5, 4, 5, 5, 4, 5, 5]` |
| 观测 clip | 各 term 有 clip_range |
| 动作 scale | 0.5 |
| 历史 warm-up | 零填充观测 + 推理，直到 history_filled |
| 策略频率 | 50 Hz (ctl_loop dt=0.02) |
| 模型精度 | `torch::kHalf` (FP16) |

---

## 二、FSM_State_NN 与当前部署的差异

### 2.1 默认关节姿态 (ref_pos / default_pos)

| 项 | 当前部署 | FSM_State_NN |
|----|----------|--------------|
| 值 | `(0.0, 0.9, -1.8)` | `(0.0, 0.8, -1.6)` |
| 影响 | - | joint_pos 观测、动作映射基准均与当前部署不一致 |

**对齐建议**：将 FSM_State_NN 的 `ref_pos_` 改为与 rl_controller.yaml 一致：
```cpp
ref_pos_[0]=0.0; ref_pos_[1]=0.9; ref_pos_[2]=-1.8;  // FL
ref_pos_[3]=0.0; ref_pos_[4]=0.9; ref_pos_[5]=-1.8;  // FR
ref_pos_[6]=0.0; ref_pos_[7]=0.9; ref_pos_[8]=-1.8;  // RL
ref_pos_[9]=0.0; ref_pos_[10]=0.9; ref_pos_[11]=-1.8; // RR
```

---

### 2.2 速度指令 (velocity_commands)

| 项 | 当前部署 | FSM_State_NN |
|----|----------|--------------|
| 来源 | `state_provider_->get_vel_cmd()` | 硬编码 `[0.5, 0, 0]` |
| 影响 | 可接收摇杆/外部指令 | 无法接收外部速度指令 |

**对齐建议**：FSM_State_NN 需接入外部速度指令。若 `ControlFSMData` 中已有对应字段，改为从 `data_` 读取；否则需增加接口传入 `[vx, vy, wz]`。

---

### 2.3 Kp/Kd 增益

| 关节 | 当前部署 | FSM_State_NN |
|------|----------|--------------|
| HAA (i%3==0) | Kp=150, Kd=4 | Kp=150, Kd=4 ✓ |
| HFE/KFE | Kp=200, Kd=5 | Kp=200, Kd=5 ✓ |

**结论**：Kp/Kd 已与当前部署一致，无需修改。

---

### 2.4 观测 clip

| 项 | 当前部署 | FSM_State_NN |
|----|----------|--------------|
| 实现 | 各 term 有 obs_clip (如 omega [-100,100]) | 无 clip |
| 影响 | 防止异常值进入策略 | 无保护 |

**对齐建议**：若需与当前部署完全一致，可在构建 `new_obs` 后对各项做 clip；当前部署的 clip 范围较宽，短期内影响可能较小。

---

### 2.5 历史缓冲 warm-up

| 项 | 当前部署 | FSM_State_NN |
|----|----------|--------------|
| 初始化 | 各 term 历史为空，逐步 append | onEnter 时 10 帧全零入队 |
| 前 10 步 | 零填充观测 + 推理，更新 action_hist | **不更新** obs_buffer（注释掉 pop/push） |
| 前 10 步输出 | 使用 default_pos | 使用 ref_pos |
| 10 步后 | 正常更新 | 正常 pop_front + push_back |

**差异要点**：
- 当前部署：每次 ctl_loop 都执行 obs_update → obs_hist_update → obs_tensor_update → model_infer → action_hist_update，用零填充观测做 warm-up 推理，直到 history_filled。
- FSM_State_NN：前 10 个 algo_counter 步不更新 obs_buffer，但**仍会推理**（`iter_ % 4 == 1` 时）。此时 input_data 来自初始化时的 10 帧全零，与当前部署“逐步用零填充并推理”的时序略有不同。

**对齐建议**：若需与当前部署一致，前 10 步也应执行 `obs_buffer_.pop_front(); obs_buffer_.push_back(new_obs);`，让新观测逐步进入历史；同时 warm-up 期间可用零填充观测（与当前部署一致）。

---

### 2.6 重力投影计算方式

| 项 | 当前部署 | FSM_State_NN |
|----|----------|--------------|
| 输入 | RPY (roll, pitch, yaw) | 四元数 (w,x,y,z) |
| 计算 | RPY→四元数→旋转公式→重力投影 | 四元数→旋转矩阵 R→R^T*[0,0,-1] |
| 数学 | 等价（若 RPY 与四元数对应同一姿态） | 等价 |

**结论**：两者数学等价，差异仅在于姿态表示来源（RPY vs 四元数）。需确保 FSM 的 `base_orient_` 与当前部署的 `get_q2()` 中 RPY 来自同一姿态源。

---

### 2.7 模型推理精度

| 项 | 当前部署 | FSM_State_NN |
|----|----------|--------------|
| 输入/模型精度 | `obs_tensor.to(torch::kHalf)`，model 转 FP16 | float32 |
| 影响 | 可能与 float32 有数值差异 | - |

**对齐建议**：若需与当前部署数值完全一致，FSM_State_NN 可考虑将输入转为 FP16 并加载 FP16 模型；否则保持 float32 通常更稳定。

---

### 2.8 观测与历史顺序

| 项 | 当前部署 | FSM_State_NN |
|----|----------|--------------|
| 单帧顺序 | omega(3), projected_g(3), vel_cmd(3), jit_pos(12), jit_vel(12), last_action(12) | 相同 ✓ |
| 历史顺序 | 最旧→最新 | 最旧→最新 ✓ |

**结论**：观测维度和历史堆叠顺序一致。

---

### 2.9 模型路径

| 项 | 当前部署 | FSM_State_NN |
|----|----------|--------------|
| 来源 | `config_.model_path`（rl_controller.yaml） | 硬编码 `"policy.pt"` |
| 影响 | 可配置、支持相对/绝对路径 | 依赖当前工作目录，不可配置 |

**对齐建议**：FSM_State_NN 可改为从配置或参数传入模型路径。

---

### 2.10 动作 NaN/Inf 保护

| 项 | 当前部署 | FSM_State_NN |
|----|----------|--------------|
| 实现 | `action_update_raw` 中检测 NaN/Inf，替换为 0 | 无检测，仅 clip 到 [-1, 1] |
| 影响 | 异常输出不会传入下游 | 若网络输出 NaN，可能导致异常控制 |

**对齐建议**：FSM 在写入 `data_->action_` 前增加 `std::isfinite` 检查。

---

### 2.11 动作 clip 范围

| 项 | 当前部署 | FSM_State_NN |
|----|----------|--------------|
| 范围 | 配置 `[-100, 100]`（实际等价于不限制） | 硬编码 `[-1, 1]` |
| 影响 | 策略输出通常 ∈ [-1, 1]，两者实际效果接近 | 更严格，符合常见策略输出范围 |

**结论**：FSM 的 [-1, 1] 与训练 action scale 一致，可保留；若需与当前部署完全一致，可改为可配置。

---

### 2.12 pre_action / last_action 初始化

| 项 | 当前部署 | FSM_State_NN |
|----|----------|--------------|
| 初次推理前 | `action_hist.get_k(0)` 返回零（历史为空时） | 使用 `data_->pre_action_[i]` |
| 影响 | last_action 明确为零 | 依赖 `pre_action_` 初值，若未初始化可能为随机值 |

**对齐建议**：FSM 在首次推理前显式将 `pre_action_` 置零，或确保 `ControlFSMData` 初始化时已清零。

---

### 2.13 观测/动作滤波 (filter)

| 项 | 当前部署 | FSM_State_NN |
|----|----------|--------------|
| obs_filter | 有 `obs_filter_func`（可选 fil_gain） | 无 |
| action_filter | 有 `action_filter_func`（可选） | 无 |
| rl_controller | 未配置 fil_gain | - |

**结论**：当前配置下未启用滤波，两者等效；若将来启用，FSM 需补充对应滤波逻辑。

---

## 三、流程错误与逻辑错误

### 3.1 last_action 污染（逻辑错误）⚠️

**问题**：warm-up 期间（algo_counter 1~9）不更新 obs_buffer，但**每次推理都会更新 pre_action_**。当 algo_counter=10 首次将真实观测 push 进 buffer 时，`new_obs.data[33:45]` 使用的是 `pre_action_`，而该值来自**第 9 次推理**（输入为 10 帧全零）的输出，并非有效动作。

**后果**：首个真实帧的 last_action 被错误动作污染，后续若干次推理都会受影响。

**正确逻辑**（参考当前部署）：首次进入真实观测时，last_action 应为 0；只有在上一次推理已使用真实观测时，才用上一次动作作为 last_action。

**修复建议**：在首次 push 真实观测时（algo_counter==10），将 last_action 置零：
```cpp
if (algo_counter_ == 10) {
    for (int i = 0; i < 12; ++i) new_obs.data[33+i] = 0.0f;  // 首帧 last_action=0
}
```

---

### 3.2 onEnter 未清空 obs_buffer_（流程错误）⚠️

**问题**：`onEnter()` 中直接 `push_back` 10 帧零观测，但**未先清空** `obs_buffer_`。若状态被退出后再次进入（例如 FSM 切换），会在此基础上再 push 10 帧，导致 deque 中有 20 帧，且前 10 帧为上次的旧数据。

**后果**：再次进入 NN 状态时，前几次推理会使用过期的历史观测。

**修复建议**：在 push 前清空 buffer：
```cpp
obs_buffer_.clear();
for (int i = 0; i != 10; ++i) {
    dreamwaq_obs obs{};
    for (float & j : obs.data) j = 0.0;
    obs_buffer_.push_back(obs);
}
```

---

### 3.3 algo_counter 与 q_des 切换时机

**当前逻辑**：`algo_counter_ > 10` 时使用 `nn_des_pos_`，否则使用 `ref_pos_`。即第 11 次推理后才切换到策略输出。

**分析**：第 10 次推理时首次更新 buffer（1 帧真实 + 9 帧零），此时仍用 `ref_pos_`，合理。第 11 次推理时 buffer 有 2 帧真实，此时切换为 `nn_des_pos_`，逻辑正确。无错误。

---

### 3.4 非推理步的 q_des 保持

**当前逻辑**：`iter_ % 4 != 1` 时不执行推理，但 for 循环（179–195 行）每次 run 都会执行，`q_des` 会沿用上次的 `nn_des_pos_` 或 `ref_pos_`。

**分析**：策略 50 Hz、控制 200 Hz 时，每 4 个控制步执行 1 次推理并保持目标位置，符合预期。无错误。

---

## 四、总结：FSM_State_NN 对齐当前部署需修改项

| 优先级 | 差异项 | 修改建议 |
|--------|--------|----------|
| **高** | 默认关节姿态 | ref_pos_ 改为 (0.0, 0.9, -1.8) |
| **高** | 速度指令 | 接入外部速度指令，替代硬编码 [0.5,0,0] |
| **高** | last_action 污染 | 首次 push 真实观测时（algo_counter==10）将 last_action 置零 |
| **高** | onEnter 未清空 buffer | 在 push 前调用 obs_buffer_.clear() |
| 中 | 历史 warm-up | 前 10 步也更新 obs_buffer，与当前部署逻辑一致 |
| 中 | 动作 NaN/Inf 保护 | 推理后检查 action，异常值替换为 0 |
| 中 | pre_action 初始化 | 首次推理前显式置零 |
| 低 | 模型路径 | 改为可配置，替代硬编码 "policy.pt" |
| 低 | 观测 clip | 可选，按 rl_controller 的 clip_range 添加 |
| 低 | 模型精度 | 可选，若需数值完全一致可考虑 FP16 |

---

## 五、当前部署配置参考 (rl_controller.yaml)

```yaml
RL_default_jit_pos: [0.0, 0.9, -1.8, 0.0, 0.9, -1.8, 0.0, 0.9, -1.8, 0.0, 0.9, -1.8]
RL_jit_kp: [150.0, 200.0, 200.0, 150.0, 200.0, 200.0, 150.0, 200.0, 200.0, 150.0, 200.0, 200.0]
RL_jit_kd: [4.0, 5.0, 5.0, 4.0, 5.0, 5.0, 4.0, 5.0, 5.0, 4.0, 5.0, 5.0]
RL_obs_terms: ["omega", "projected_g", "vel_cmd", "jit_pos", "jit_vel", "last_action"]
action_scale: 0.5
```
