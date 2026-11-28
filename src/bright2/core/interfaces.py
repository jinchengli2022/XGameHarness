"""Structural interfaces consumed by shared planning, without ROS imports."""
from typing import Any
from typing import Mapping
from typing import Protocol

class NoPlannedTrajectory(RuntimeError):
    """The planning service responded without a usable path to its goal."""


class ArmPlanner(Protocol):
    def spin(self, seconds: float = .02) -> None: ...
    def check_body(self) -> Mapping[str, float]: ...
    def plan(self, group: str, start: Mapping[str, float], goal: Mapping[str, float]) -> Any: ...
