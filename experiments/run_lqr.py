#!/usr/bin/env python3
import argparse
from pathlib import Path
import sys

import mujoco
import mujoco.viewer
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from algorithms.lqr.controller import LQRController
from interfaces.actuator_map import NU
from sim.env import TwowheelMujocoEnv


def main() -> None:
    parser = argparse.ArgumentParser(description="Run LQR controller template")
    parser.add_argument("--steps", type=int, default=200, help="simulation steps")
    parser.add_argument("--viewer", action="store_true", help="run with MuJoCo viewer")
    args = parser.parse_args()

    env = TwowheelMujocoEnv()
    ctrl = LQRController(nu=NU)
    env.reset()
    ctrl.reset()

    if args.viewer:
        with mujoco.viewer.launch_passive(env.model, env.data) as viewer:
            for _ in range(args.steps):
                if not viewer.is_running():
                    break
                state = env.get_state()
                u = ctrl.compute(state).u
                env.step(np.asarray(u))
                viewer.sync()
    else:
        for _ in range(args.steps):
            state = env.get_state()
            u = ctrl.compute(state).u
            env.step(np.asarray(u))

    print("LQR template run finished.")


if __name__ == "__main__":
    main()
