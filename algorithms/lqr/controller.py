import numpy as np

from interfaces.controller_base import ControllerBase
from interfaces.io_types import ControlInput, RobotState


class LQRController(ControllerBase):
    def __init__(self, nu: int):
        self.nu = nu

    def reset(self) -> None:
        return

    def compute(self, state: RobotState) -> ControlInput:
        # 最小模板：返回零输入，后续替换成真实 LQR: u = -Kx
        return ControlInput(u=np.zeros(self.nu))
