import mujoco
import numpy as np

from interfaces.io_types import SimInfo
from sim.control_adapter import clip_control
from sim.model_loader import load_model
from sim.state_adapter import to_robot_state


class TwowheelMujocoEnv:
    def __init__(self, *, settle_steps: int = 400):
        self.model, self.data = load_model()
        self._ctrl_low = -12.0
        self._ctrl_high = 12.0
        self._settle_steps = int(settle_steps)

    def reset(self) -> None:
        # 1) 用 keyframe[0] 作为“自然放置”的初始姿态（见 MJCF: place_init）
        mujoco.mj_resetDataKeyframe(self.model, self.data, 0)
        # 2) 上电初始化阶段：先不给控制输入，让机器人在重力与接触作用下自然落地/稳定
        self.data.ctrl[:] = 0.0
        mujoco.mj_forward(self.model, self.data)
        for _ in range(self._settle_steps):
            mujoco.mj_step(self.model, self.data)
        # 3) settle 结束后再 forward 一次，确保派生量更新
        mujoco.mj_forward(self.model, self.data)

    def step(self, u: np.ndarray) -> SimInfo:
        u_clip = clip_control(u, self._ctrl_low, self._ctrl_high)
        self.data.ctrl[:] = u_clip
        saturated = bool(np.any(np.abs(u - u_clip) > 1e-9))
        mujoco.mj_step(self.model, self.data)
        return SimInfo(ctrl_applied=np.array(u_clip, copy=True), saturated=saturated)

    def get_state(self):
        return to_robot_state(self.data)
