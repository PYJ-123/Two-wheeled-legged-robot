from dataclasses import dataclass
import numpy as np


@dataclass
class RobotState:
    qpos: np.ndarray
    qvel: np.ndarray
    time: float


@dataclass
class ControlInput:
    u: np.ndarray


@dataclass
class SimInfo:
    ctrl_applied: np.ndarray
    saturated: bool
