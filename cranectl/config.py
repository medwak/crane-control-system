"""Crane configuration: axis limits, rated load, safety thresholds, no-go zones."""
from __future__ import annotations

import json
import math
from dataclasses import asdict, dataclass, field
from pathlib import Path

AXES = ("bridge", "trolley", "hoist")
HORIZONTAL = ("bridge", "trolley")


@dataclass
class AxisConfig:
    min_pos: float      # m
    max_pos: float      # m
    max_speed: float    # m/s
    max_accel: float    # m/s^2


@dataclass
class Zone:
    """Rectangular area (bridge x / trolley y) the hook may only enter above a height."""
    name: str
    x_min: float
    x_max: float
    y_min: float
    y_max: float
    min_hook_height: float

    def contains_xy(self, x: float, y: float, margin: float = 0.0) -> bool:
        return (self.x_min - margin <= x <= self.x_max + margin
                and self.y_min - margin <= y <= self.y_max + margin)

    def distance_xy(self, x: float, y: float) -> float:
        """Distance from a point to the rectangle (0 inside)."""
        return math.hypot(max(self.x_min - x, 0.0, x - self.x_max), max(self.y_min - y, 0.0, y - self.y_max))

    def overlaps_box(self, x0: float, x1: float, y0: float, y1: float, margin: float = 0.0) -> bool:
        return not (x1 < self.x_min - margin or x0 > self.x_max + margin
                    or y1 < self.y_min - margin or y0 > self.y_max + margin)


@dataclass
class CraneConfig:
    # Bridge travels along the runway (x), trolley along the bridge (y),
    # hoist position is the HOOK HEIGHT above the floor (z).
    bridge: AxisConfig = field(default_factory=lambda: AxisConfig(0.0, 30.0, 1.0, 0.35))
    trolley: AxisConfig = field(default_factory=lambda: AxisConfig(0.0, 10.0, 0.6, 0.30))
    hoist: AxisConfig = field(default_factory=lambda: AxisConfig(0.5, 10.5, 0.5, 0.30))
    girder_height: float = 12.0        # m, trolley rope-drum height above floor
    rated_load_kg: float = 5000.0
    overload_factor: float = 1.10      # above rated*factor: hoist-up and travel blocked
    wind_warn_mps: float = 10.0        # derate to 50 % speed
    wind_stop_mps: float = 15.0        # pause horizontal travel
    sway_limit_deg: float = 4.0        # measured sway above this pauses travel
    antisway: bool = True              # zero-vibration input shaping on bridge/trolley
    brake_release_time: float = 0.3    # s the brake needs to open before speed is commanded
    brake_engage_delay: float = 0.5    # s at rest before brakes drop
    position_tolerance: float = 0.02   # m, "arrived" tolerance
    zone_margin: float = 0.2           # m, lookahead margin around zones
    zone_clearance: float = 0.3        # m, extra height kept above a zone when crossing
    zones: list[Zone] = field(default_factory=list)

    def axis(self, name: str) -> AxisConfig:
        return getattr(self, name)

    def validate(self) -> None:
        for name in AXES:
            a = self.axis(name)
            if not a.min_pos < a.max_pos:
                raise ValueError(f"{name}: min_pos must be below max_pos")
            if a.max_speed <= 0 or a.max_accel <= 0:
                raise ValueError(f"{name}: max_speed and max_accel must be positive")
        if self.girder_height <= self.hoist.max_pos:
            raise ValueError("girder_height must be above the hoist's highest hook position")
        if self.rated_load_kg <= 0 or self.overload_factor < 1.0:
            raise ValueError("rated_load_kg must be positive and overload_factor >= 1")
        if self.wind_stop_mps <= self.wind_warn_mps:
            raise ValueError("wind_stop_mps must exceed wind_warn_mps")
        for z in self.zones:
            if z.x_min >= z.x_max or z.y_min >= z.y_max:
                raise ValueError(f"zone {z.name}: empty rectangle")

    # -- (de)serialisation ------------------------------------------------
    def to_dict(self) -> dict:
        return asdict(self)

    @classmethod
    def from_dict(cls, d: dict) -> "CraneConfig":
        d = dict(d)
        for name in AXES:
            if name in d:
                d[name] = AxisConfig(**d[name])
        d["zones"] = [Zone(**z) for z in d.get("zones", [])]
        cfg = cls(**d)
        cfg.validate()
        return cfg

    @classmethod
    def load(cls, path: str | Path) -> "CraneConfig":
        return cls.from_dict(json.loads(Path(path).read_text()))

    def save(self, path: str | Path) -> None:
        Path(path).write_text(json.dumps(self.to_dict(), indent=2) + "\n")
