#!/usr/bin/env python3

"""============================================================================================
在 MuJoCo 查看器中显示机器人模型

实现流程简述：
  1. 从 MJCF 加载 MjModel / MjData，校验文件存在。
  2. 将状态重置为 XML 中第 0 个关键帧，控制器置零，mj_forward 得到初始画面。
  3. launch_passive 打开被动 viewer。
  4. 在固定步数内循环：mj_step 积分 → viewer.sync 刷新画面 → 按 opt.timestep 休眠，
     使落地过程在 UI 中以接近真实时间速度播放。
  5. 仿真段结束后进入 while：sync ↔ mj_forward 保持画面与 GUI 一致。
     说明：被动 viewer 下右侧 Joint 常为灰色只读；可拖的是 Control（ctrl）。
     左侧 Simulation 里的 Run / Pause 在 launch_passive 下通常灰显且无响应：物理由本脚本
     mj_step 驱动，GUI 不负责内部积分循环，故这两个键不起作用（属正常）。

LQR / MPC 设计时可对照的仿真输入与输出（本仓库 twowheeled_robot_sample.mjcf）
----------------------------------------------------------------------
【输入 u（每步在 mj_step 之前写入）】
  data.ctrl，长度 nu=6，与 <actuator> 顺序一致，均为 motor（关节力矩指令，gear=1）：
    act_left_a1, act_left_b1, act_right_a1, act_right_b1, act_left_hub, act_right_hub
  MJCF 中 ctrllimited / ctrlrange（±12）与 forcerange（±25）为约束；离散化时用 model.opt.timestep。

【可观测输出 / 状态量（每步 mj_step 之后从 mjData 读取）】
  全状态：data.qpos (nq)、data.qvel (nv)；仿真时钟 data.time。
  运动学：各 body 位姿 data.xpos / xmat / xquat 等（用于建系、足端位置）。
  力与驱动：data.actuator_force、data.qfrc_actuator（分析饱和与广义力）。
  接触：data.contact 及需配合 API 读取的接触力（落地、足地交互）。
  若 MJCF 未定义 <sensor>，则无 data.sensordata；做 LQR/MPC 观测器时可在 XML 中增加陀螺仪、
  加速度计、编码器等 sensor，再读 sensordata 作为「测量 y」。

============================================================================================"""

# =============================================================================
# 导入模块
# =============================================================================
import argparse                                             # 解析命令行参数
from pathlib import Path                                    # 跨平台路径处理
import time                                                 # 按仿真时间步休眠，使 UI 中播放速度与物理时间一致

import numpy as np                                          # 打印 qpos/qvel 等数组
import mujoco                                               # MuJoCo 仿真核心 API
import mujoco.viewer                                        # 被动式可视化窗口





# =============================================================================
# 初始化参数
# =============================================================================
PROJECT_DIR = Path(__file__).resolve().parent.parent        # 仓库根目录
MJCF = PROJECT_DIR / "robot_model_sample" / "twowheeled_robot_sample.mjcf" # MJCF 模型路径





# =============================================================================
# 加载模型
# =============================================================================
def load_model() -> tuple[mujoco.MjModel, mujoco.MjData]:    # 返回模型和数据
    if not MJCF.is_file():                                   # 启动前检查文件是否存在，避免 MuJoCo 报错信息不清晰
        raise FileNotFoundError(f"未找到 MJCF 文件: {MJCF}")
    model = mujoco.MjModel.from_xml_path(str(MJCF))          # 解析 XML 构建编译后的模型
    data = mujoco.MjData(model)                              # 与 model 绑定的状态(qpos、qvel、ctrl 等)
    return model, data





# =============================================================================
# 打印机器人模型信息
# =============================================================================
def log_robot_info(model: mujoco.MjModel, data: mujoco.MjData) -> None:
    print("========== 机器人模型 / 状态 (mjModel + mjData) ==========")
    print(f"MJCF: {MJCF}")
    print(
        f"维数: nq={model.nq}, nv={model.nv}, nu={model.nu}, "
        f"nbody={model.nbody}, njnt={model.njnt}, ngeom={model.ngeom}"
    )
    print(
        "nq：广义坐标个数，与 data.qpos 长度相同；\n"
        "nv：速度自由度个数，与 data.qvel 长度相同；\n"
        "nu：执行器个数，与 data.ctrl 长度相同；\n"
        "nbody：刚体个数；\n"
        "njnt：关节个数；\n"
        "ngeom：几何体个数。\n"
    )
    print("仿真时间，单位 s。")
    print(f"data.time = {data.time:.6f}\n")

    print("广义位置：底盘 free 关节常为 xyz + 四元数，其后为各铰链角等，按模型定义拼接为一维向量")
    print(f"data.qpos = {np.array2string(data.qpos, precision=4, suppress_small=True)}\n")

    print("广义速度：与 qpos 对时间的导数在约束下对应")
    print(f"data.qvel = {np.array2string(data.qvel, precision=4, suppress_small=True)}\n")

    print("执行器指令；本模型为各 motor 关节力矩，具体范围见 MJCF 中 ctrlrange / forcerang")
    print(f"data.ctrl = {np.array2string(data.ctrl, precision=4, suppress_small=True)}\n")

    print("--- 各关节状态（按关节拆分的 qpos / qvel 切片）---")
    for j in range(model.njnt):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, j) or f"<unnamed_{j}>"
        qa, va = model.jnt_qposadr[j], model.jnt_dofadr[j]
        qn = model.jnt_qposadr[j + 1] if j + 1 < model.njnt else model.nq
        vn = model.jnt_dofadr[j + 1] if j + 1 < model.njnt else model.nv
        qpos_j = np.asarray(data.qpos[qa:qn])
        qvel_j = np.asarray(data.qvel[va:vn])
        print(f"  [{j}] {name}: qpos={qpos_j}  qvel={qvel_j}")
    
    print("\n--- 刚体位置（data.xpos，世界系下平移）---")
    for bid in range(1, model.nbody):
        bname = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, bid) or f"<body_{bid}>"
        xpos = np.asarray(data.xpos[bid])
        print(f"  [{bid}] {bname}: xpos={xpos}")
    print("==========================================================")





# =============================================================================
# 主函数
# =============================================================================
def main() -> None:
    parser = argparse.ArgumentParser(description="在 MuJoCo 查看器中显示机器人模型")
    parser.add_argument(
        "--steps",
        type=int,
        default=400,
        help="仿真步数",
    )
    args = parser.parse_args()                               # 解析命令行

    model, data = load_model()                               # 加载 MJCF
    mujoco.mj_resetDataKeyframe(model, data, 0)              # 恢复到 XML 中定义的第 0 个关键帧
    data.ctrl[:] = 0.0                                       # 控制器输出置零，仅靠重力与接触演化
    mujoco.mj_forward(model, data)                           # 计算初始时刻的运动学/动力学相关量
    log_robot_info(model, data)                              # 打印 mjData 中的位形与控制（显示前快照）

    with mujoco.viewer.launch_passive(
        model,
        data,
        show_left_ui=True,
        show_right_ui=True,
    ) as viewer:  # 被动 viewer：Joint 多为只读，可交互主要是 Control（ctrl）
        for _ in range(args.steps):                          # 在窗口内逐步仿真若干步
            if not viewer.is_running():                      # 用户关闭窗口则提前结束循环
                break
            mujoco.mj_step(model, data)                      # 积分一步动力学
            viewer.sync()                                    # 将当前状态同步到 OpenGL 场景
            time.sleep(model.opt.timestep)                   # 每步休眠一个仿真时间步长，使画面速度与真实时间一致

        while viewer.is_running():                           # 交互阶段：主要拖 Control；Joint 多为只读
            # sync：把 GUI 里可写的量（如 ctrl）写回 mjData，并刷新显示；Joint 灰色时此处仍同步 ctrl
            viewer.sync()
            mujoco.mj_forward(model, data)
            viewer.sync()
            time.sleep(1.0 / 60.0)                           # 限制刷新率，避免空转占满 CPU





# =============================================================================
# 运行主函数
# =============================================================================
if __name__ == "__main__":
    main()
