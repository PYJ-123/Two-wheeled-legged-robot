# Parallel Twowheeled Robot: LQR/MPC Workspace

这个工程用于在同一机器人模型与 MuJoCo 平台上，分别验证两条互相独立的控制链路：
- LQR 模块
- MPC 模块

## 当前结构

- `robot_model_sample/`: 当前使用的机器人模型（URDF/MJCF/meshes）
- `sim/`: MuJoCo 仿真封装（环境、状态/控制适配）
- `interfaces/`: 控制器输入输出协议与执行器映射
- `algorithms/lqr/`: LQR 相关代码（独立）
- `algorithms/mpc/`: MPC 相关代码（独立）
- `experiments/`: 运行入口（`run_lqr.py`、`run_mpc.py`）
- `scripts/`: 可视化与工具脚本
- `outputs/`: 日志/曲线/轨迹输出目录
- `docs/`: 架构与接口文档
- `tests/`: 基础测试占位

## 快速开始

```bash
source /home/ias/anaconda3/etc/profile.d/conda.sh
conda activate simtosim_env
cd /home/ias/pengyingjian/mujoco_parallel_twowheeled_step1
```

显示机器人（MJCF）：

```bash
python scripts/display_robot_model.py
```

`display_robot_model.py` 只有两种模式：

- 默认模式（推荐）：打开 UI 并播放自然落地过程（实时速度）

```bash
python scripts/display_robot_model.py
```

- 参数模式：只显示初始放置姿态（不落地）

```bash
python scripts/display_robot_model.py --pose-only
```

运行 LQR 最小模板：

```bash
python experiments/run_lqr.py
```

运行 MPC 最小模板：

```bash
python experiments/run_mpc.py
```

## 控制器开发后的启动方式（重点）

当你后续完成 `algorithms/lqr/controller.py` 里的真实控制律（例如 `u = -Kx`）后，
不需要改启动流程，直接用下面命令即可：

### 1) 只跑仿真（不显示 UI）

```bash
python experiments/run_lqr.py --steps 2000
```

### 2) 跑控制 + 打开 MuJoCo UI 可视化

```bash
python experiments/run_lqr.py --viewer --steps 5000
```

说明：
- `--viewer`：打开 MuJoCo 窗口，边控制边可视化
- `--steps`：仿真步数（不是秒）

MPC 使用方式完全同理：

```bash
python experiments/run_mpc.py --viewer --steps 5000
```

## 推荐验证顺序（每次改控制器后）

1. 先无 UI 冒烟：

```bash
python experiments/run_lqr.py --steps 500
```

2. 再带 UI 观察行为：

```bash
python experiments/run_lqr.py --viewer --steps 2000
```

3. 最后跑一键总验证：

```bash
python scripts/validate_all.py
```
