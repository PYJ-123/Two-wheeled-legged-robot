# 接口协议（可直接执行版）

本文档定义控制器与 MuJoCo 仿真之间的统一协议，供 `LQR` 和 `MPC` 共用。

- 模型文件：`robot_model_sample/twowheeled_robot_sample_closedloop.mjcf`
- 关节自由度：`nq = 21`, `nv = 20`（包含浮动底座 `freejoint`）
- 执行器数量：`nu = 6`

---

## 1) 状态量协议 `x`

控制器读取的基础状态来自：

- `qpos`: 广义位置，长度 21（`freejoint` 提供 base 的 7 维 pose）
- `qvel`: 广义速度，长度 20（`freejoint` 提供 base 的 6 维 twist）

> 当前模型的关节部分全是 1-DoF 转动关节；但由于加入了 `freejoint`，
> `qpos` 的前 7 个元素与 `qvel` 的前 6 个元素属于底座自由度，因此索引不再“一一对应”。

### 底座（freejoint）索引约定

- `qpos[0:3] = [x, y, z]`（世界坐标）
- `qpos[3:7] = [qw, qx, qy, qz]`（四元数）
- `qvel[0:3] = [vx, vy, vz]`（线速度）
- `qvel[3:6] = [wx, wy, wz]`（角速度）

### `qpos/qvel` 索引表

| 索引 | 关节名 | 说明 |
|---|---|---|
| 7 | `left_a_1_joint` | 左侧 A 支链基座驱动关节 |
| 8 | `left_a_2_joint` | 左侧 A 支链从动轮关节 |
| 9 | `left_a_3_joint` | 左侧 A 支链连杆关节 |
| 10 | `left_c_1_joint` | 左侧轮毂驱动关节 |
| 11 | `left_b_1_joint` | 左侧 B 支链基座驱动关节 |
| 12 | `left_b_2_joint` | 左侧 B 支链从动轮关节 |
| 13 | `left_b_3_joint` | 左侧 B 支链连杆关节 |
| 14 | `right_a_1_joint` | 右侧 A 支链基座驱动关节 |
| 15 | `right_a_2_joint` | 右侧 A 支链从动轮关节 |
| 16 | `right_a_3_joint` | 右侧 A 支链连杆关节 |
| 17 | `right_b_1_joint` | 右侧 B 支链基座驱动关节 |
| 18 | `right_b_2_joint` | 右侧 B 支链从动轮关节 |
| 19 | `right_b_3_joint` | 右侧 B 支链连杆关节 |
| 20 | `right_c_1_joint` | 右侧轮毂驱动关节 |

### 推荐状态向量拼接

- 全状态：`x = [qpos(21), qvel(20)]`，维度 41
- 如需平衡控制可在此基础上扩展姿态误差、速度误差等派生量

---

## 2) 控制输入协议 `u`

控制器输出 `u` 为长度 6 的向量，按以下顺序严格映射到执行器：

| 索引 | 执行器名 | 对应关节 |
|---|---|---|
| 0 | `act_left_a1` | `left_a_1_joint` |
| 1 | `act_left_b1` | `left_b_1_joint` |
| 2 | `act_right_a1` | `right_a_1_joint` |
| 3 | `act_right_b1` | `right_b_1_joint` |
| 4 | `act_left_hub` | `left_c_1_joint` |
| 5 | `act_right_hub` | `right_c_1_joint` |

> `LQR` 与 `MPC` 必须共用同一输入顺序，禁止各自定义不同映射。

---

## 3) 饱和策略（当前默认）

来自 MJCF `<actuator>` 配置：

- `ctrlrange = [-12, 12]`（控制器输出硬限幅）
- `forcerange = [-25, 25]`（执行器力矩硬限幅）
- `gear = 1`

### 执行顺序（建议）

1. 控制器计算原始输出：`u_raw`
2. 软件限幅：`u_clip = clip(u_raw, -12, 12)`
3. 写入 `data.ctrl[:] = u_clip`
4. `mj_step(model, data)`
5. 记录是否饱和：`any(abs(u_raw - u_clip) > eps)`

### 建议日志字段

- `u_raw[6]`
- `u_applied[6]`
- `saturated_flag`
- `sat_ratio`（每回合饱和步数占比）

---

## 4) Keyframe 与复位约定

- 放置初始姿态：`keyframe name = "place_init"`（当前在模型中是第 0 个 key）
- 直立初始姿态：`keyframe name = "stand_init"`（当前在模型中是第 1 个 key）
- 复位建议：
  - `mj_resetDataKeyframe(model, data, 0)`
  - `mj_forward(model, data)`

---

## 5) 代码侧统一来源

- 执行器顺序：`interfaces/actuator_map.py`
- 状态结构体：`interfaces/io_types.py`
- 控制器抽象基类：`interfaces/controller_base.py`
- 仿真输入限幅：`sim/control_adapter.py`

后续如果改模型（新增/删除关节、执行器），优先更新此文档与 `actuator_map.py`，再改算法模块。

---

## 6) LQR 状态裁剪建议（模板）

目标：在保证可控性的前提下，减少状态维度、提高线性化质量与增益鲁棒性。

### A. 建议的最小平衡状态（14 维）

适用于“站立平衡/小范围姿态稳定”的第一版 LQR：

- 位置子集（7 维）
  - `qpos[0]` `left_a_1_joint`
  - `qpos[4]` `left_b_1_joint`
  - `qpos[3]` `left_c_1_joint`
  - `qpos[7]` `right_a_1_joint`
  - `qpos[10]` `right_b_1_joint`
  - `qpos[13]` `right_c_1_joint`
  - `qpos[2] - qpos[6]`（左侧并联耦合相位差，建议作为派生状态）
- 速度子集（7 维）
  - 与上述一一对应：`qvel[0], qvel[4], qvel[3], qvel[7], qvel[10], qvel[13], (qvel[2]-qvel[6])`

状态向量模板：

- `x_lqr = [q_act(6), q_couple(1), dq_act(6), dq_couple(1)]`
- 维度：`14`

### B. 可选扩展（需要时再加）

- 加入右侧耦合差：`qpos[9]-qpos[12]` 与对应速度
- 若需要更强机身姿态约束，可加入 base 的姿态估计量（来自 IMU/观测器）

### C. LQR 实装步骤（建议）

1. 在 `stand_init` 附近做数值线性化，得到 `(A, B)`
2. 用同一 `x_lqr` 顺序构造 `Q, R`
3. 控制律：`u = -K (x_lqr - x_ref)`
4. 输出后统一走第 3 节限幅流程

---

## 7) MPC 预测状态最小集合（模板）

目标：用尽量小的预测状态集先跑通约束优化，再逐步加复杂项。

### A. 建议最小预测状态（18 维）

输入维度固定：`u in R^6`（执行器顺序见第 2 节）

- 关节位置（6 维）：`qpos[0], qpos[4], qpos[3], qpos[7], qpos[10], qpos[13]`
- 关节速度（6 维）：`qvel[0], qvel[4], qvel[3], qvel[7], qvel[10], qvel[13]`
- 耦合约束误差（4 维）：
  - 左：`eL_q = qpos[2]-qpos[6]`, `eL_dq = qvel[2]-qvel[6]`
  - 右：`eR_q = qpos[9]-qpos[12]`, `eR_dq = qvel[9]-qvel[12]`
- 轮侧速度差（2 维）：
  - `vW_q = qvel[3]-qvel[13]`
  - `vW_u = u[4]-u[5]`（可作为软约束辅助项，或并入代价）

状态模板：

- `x_mpc = [q_act(6), dq_act(6), e_parallel(4), e_wheel(2)]`
- 维度：`18`

### B. 最小约束集合（建议）

- 输入约束：`-12 <= u_i <= 12`
- 输入增量约束（可选）：`|u_k - u_{k-1}| <= du_max`
- 并联误差软约束：`e_parallel` 在代价中高权重惩罚

### C. 代价函数模板

- `J = Σ (x_k - x_ref)^T Q (x_k - x_ref) + u_k^T R u_k + Δu_k^T S Δu_k`
- 推荐初始权重思路：
  - 关节速度与并联误差权重大于关节位置
  - `R` 先适中，避免输入频繁打满

### D. 离散求解参数（首版建议）

- 采样时间：`dt = 0.002 ~ 0.01 s`（与 MuJoCo 步长保持整数倍）
- 预测步长：`N = 10 ~ 30`
- 先用较小 `N` 跑通，再逐步增大以提升前瞻性
