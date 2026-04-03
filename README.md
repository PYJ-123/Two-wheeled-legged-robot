# 双轮足机器人工程

这个工程用于在同一机器人模型与 MuJoCo 平台上，分别验证两条互相独立的控制链路：

- LQR 算法实现平衡控制
- MPC 算法实现平衡控制

## 一、当前结构

- `robot_model_sample/`: 双轮足机器人模型
- `sim/`: MuJoCo 仿真封装
- `interfaces/`: 控制器输入输出协议与执行器映射
- `algorithms/lqr/`: LQR 算法实现
- `algorithms/mpc/`: MPC 算法实现
- `experiments/`: 运行入口
- `scripts/`: 可视化与工具脚本
- `outputs/`: 日志/曲线/轨迹输出目录
- `docs/`: 架构与接口文档
- `tests/`: 基础测试占位

---

## 二、快速开始

```bash
# 激活虚拟环境
conda activate simtosim_env

# 进入工程主目录
cd Two-wheeled-legged-robot
```

显示机器人：

```bash
python scripts/display_robot_model.py
```

---

## 三、控制器启动方式

后续完成 `algorithms/lqr/controller.py` 里的真实控制律后，直接用以下命令启动：

### 1) 仅仿真（不显示 UI）

```bash
python experiments/run_lqr.py --steps 2000
```

### 2) 仿真+控制（UI 可视化）

```bash
python experiments/run_lqr.py --viewer --steps 5000
```

说明：

- `--viewer`：打开 MuJoCo 窗口，边控制边可视化
- `--steps`：仿真步数

MPC 使用方式完全同理：

```bash
python experiments/run_mpc.py --viewer --steps 5000
```

---

## 四、推荐的验证顺序

1. 先无 UI 显示验证程序流程：

```bash
python experiments/run_lqr.py --steps 500
```

2. 再带 UI 观察机器人行为：

```bash
python experiments/run_lqr.py --viewer --steps 2000
```

3. 最后进行综合总验证：

```bash
python scripts/validate_all.py
```
