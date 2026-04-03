from abc import ABC, abstractmethod

from interfaces.io_types import ControlInput, RobotState


class ControllerBase(ABC):
    @abstractmethod
    def reset(self) -> None:
        pass

    @abstractmethod
    def compute(self, state: RobotState) -> ControlInput:
        pass
