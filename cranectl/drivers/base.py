"""Hardware abstraction: what the controller reads from / writes to the crane."""
from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass, field

from ..config import AXES

LIMIT_KEYS = ("bridge_min", "bridge_max", "trolley_min", "trolley_max", "hoist_down", "hoist_up")


class DriverError(RuntimeError):
    """Raised when the hardware cannot be read or written."""


@dataclass
class Inputs:
    t: float
    x: float                      # bridge position, m
    y: float                      # trolley position, m
    h: float                      # hook height, m
    load_kg: float
    estop: bool                   # True = emergency-stop loop open/pressed
    limits: dict[str, bool] = field(default_factory=lambda: {k: False for k in LIMIT_KEYS})
    wind_mps: float = 0.0
    sway: tuple[float, float] | None = None   # rad (bridge dir, trolley dir), None if no sensor


@dataclass
class Outputs:
    vel: dict[str, float] = field(default_factory=lambda: {a: 0.0 for a in AXES})   # m/s (+ = up for hoist)
    brake_release: dict[str, bool] = field(default_factory=lambda: {a: False for a in AXES})
    horn: bool = False
    lamp: str = "green"           # green idle / amber moving / red fault


class CraneDriver(ABC):
    @abstractmethod
    def read(self) -> Inputs: ...

    @abstractmethod
    def write(self, out: Outputs) -> None: ...

    def advance(self, dt: float) -> None:
        """Simulated drivers integrate their plant here; real hardware does nothing."""

    def close(self) -> None:
        """Release hardware resources."""
