#!/usr/bin/env python3
"""
一键验证脚本：
1) 模型加载检查
2) LQR/MPC 冒烟运行
3) 执行器顺序一致性检查
4) 输出通过/失败总表
"""

from __future__ import annotations

from pathlib import Path
import sys
import traceback

import numpy as np
import mujoco

# 让脚本可从仓库任意路径直接运行
ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from algorithms.lqr.controller import LQRController
from algorithms.mpc.controller import MPCController
from interfaces.actuator_map import ACTUATOR_NAMES, NU
from sim.env import TwowheelMujocoEnv


def check_model_load() -> tuple[bool, str]:
    try:
        model_path = ROOT / "robot_model_sample" / "twowheeled_robot_sample_closedloop.mjcf"
        model = mujoco.MjModel.from_xml_path(str(model_path))
        return True, f"模型加载成功: nq={model.nq}, nv={model.nv}, nu={model.nu}"
    except Exception as exc:
        return False, f"模型加载失败: {exc}"


def check_actuator_order() -> tuple[bool, str]:
    try:
        model_path = ROOT / "robot_model_sample" / "twowheeled_robot_sample_closedloop.mjcf"
        model = mujoco.MjModel.from_xml_path(str(model_path))
        model_names = [
            mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, i) for i in range(model.nu)
        ]

        if model.nu != NU:
            return False, f"执行器数量不一致: model={model.nu}, map={NU}"
        if model_names != ACTUATOR_NAMES:
            return False, f"执行器顺序不一致: model={model_names}, map={ACTUATOR_NAMES}"
        return True, "执行器顺序与 interfaces/actuator_map.py 一致"
    except Exception as exc:
        return False, f"执行器顺序检查失败: {exc}"


def smoke_run(controller_name: str, steps: int = 200) -> tuple[bool, str]:
    try:
        env = TwowheelMujocoEnv()
        if controller_name == "LQR":
            ctrl = LQRController(nu=NU)
        elif controller_name == "MPC":
            ctrl = MPCController(nu=NU)
        else:
            return False, f"未知控制器: {controller_name}"

        env.reset()
        ctrl.reset()
        sat_count = 0
        for _ in range(steps):
            state = env.get_state()
            u = ctrl.compute(state).u
            info = env.step(np.asarray(u))
            if info.saturated:
                sat_count += 1
        return True, f"{controller_name} 冒烟通过: steps={steps}, saturated_steps={sat_count}"
    except Exception as exc:
        return False, f"{controller_name} 冒烟失败: {exc}"


def main() -> None:
    checks: list[tuple[str, bool, str]] = []

    for name, fn in [
        ("模型加载检查", check_model_load),
        ("执行器顺序一致性检查", check_actuator_order),
    ]:
        ok, msg = fn()
        checks.append((name, ok, msg))

    for name in ["LQR", "MPC"]:
        ok, msg = smoke_run(name, steps=200)
        checks.append((f"{name} 冒烟运行", ok, msg))

    print("\n=== 验证结果总表 ===")
    all_passed = True
    for name, ok, msg in checks:
        status = "PASS" if ok else "FAIL"
        if not ok:
            all_passed = False
        print(f"[{status}] {name}: {msg}")

    print("\n=== 结论 ===")
    if all_passed:
        print("全部通过")
        raise SystemExit(0)
    print("存在失败项，请根据上面的 FAIL 信息排查")
    raise SystemExit(1)


if __name__ == "__main__":
    try:
        main()
    except SystemExit:
        raise
    except Exception:  # pragma: no cover
        print("validate_all.py 发生未捕获异常：")
        traceback.print_exc()
        raise SystemExit(2)
