#!/usr/bin/env python3
import argparse
from pathlib import Path
import time

import mujoco
import mujoco.viewer


PROJECT_DIR = Path(__file__).resolve().parent.parent
MJCF = PROJECT_DIR / "robot_model_sample" / "twowheeled_robot_sample_closedloop.mjcf"


def load_model() -> tuple[mujoco.MjModel, mujoco.MjData]:
    if not MJCF.is_file():
        raise FileNotFoundError(f"未找到 MJCF 文件: {MJCF}")
    model = mujoco.MjModel.from_xml_path(str(MJCF))
    data = mujoco.MjData(model)
    return model, data


def initialize_natural_placement(model: mujoco.MjModel, data: mujoco.MjData, settle_steps: int = 400) -> None:
    # keyframe[0] = place_init（自然放置初始姿态）
    mujoco.mj_resetDataKeyframe(model, data, 0)
    # 零输入下让模型在重力与接触作用下自然落地/稳定
    data.ctrl[:] = 0.0
    for _ in range(settle_steps):
        mujoco.mj_step(model, data)
    mujoco.mj_forward(model, data)


def main() -> None:
    parser = argparse.ArgumentParser(description="Display robot model in MuJoCo viewer")
    parser.add_argument(
        "--pose-only",
        action="store_true",
        help="only show initial placed pose (no settling)",
    )
    parser.add_argument(
        "--settle-steps",
        type=int,
        default=400,
        help="number of settling steps in default settle mode",
    )
    args = parser.parse_args()

    model, data = load_model()
    # keyframe[0] = place_init（自然放置初始姿态）
    mujoco.mj_resetDataKeyframe(model, data, 0)
    data.ctrl[:] = 0.0
    mujoco.mj_forward(model, data)

    with mujoco.viewer.launch_passive(model, data) as viewer:
        # 模式1：仅显示初始放置姿态（不落地）
        if args.pose_only:
            viewer.sync()

        # 模式2（默认）：在 UI 里按自然速度播放落地过程
        if (not args.pose_only) and args.settle_steps > 0:
            for _ in range(args.settle_steps):
                if not viewer.is_running():
                    break
                mujoco.mj_step(model, data)
                viewer.sync()
                time.sleep(model.opt.timestep)

        while viewer.is_running():
            mujoco.mj_forward(model, data)
            viewer.sync()


if __name__ == "__main__":
    main()
