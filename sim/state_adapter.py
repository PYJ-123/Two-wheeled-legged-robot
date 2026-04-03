import numpy as np

from interfaces.io_types import RobotState


def to_robot_state(data) -> RobotState:
    return RobotState(
        qpos=np.array(data.qpos, copy=True),
        qvel=np.array(data.qvel, copy=True),
        time=float(data.time),
    )
