import numpy as np

from interfaces.actuator_map import NU
from interfaces.io_types import ControlInput


def clip_control(u: np.ndarray, low: float = -12.0, high: float = 12.0) -> np.ndarray:
    return np.clip(u, low, high)


def to_control_input(u: np.ndarray) -> ControlInput:
    if u.shape[0] != NU:
        raise ValueError(f"control size mismatch: got {u.shape[0]}, expected {NU}")
    return ControlInput(u=u)
