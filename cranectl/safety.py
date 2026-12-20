"""Safety interlocks, evaluated every control cycle.

This is the *supervisory* layer. A real crane must also have hard-wired protection
(E-stop loop cutting the drive contactors, mechanical limit switches, spring-applied
brakes, and a certified overload limiter). Treat this code as the second line.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

from .config import AXES, CraneConfig
from .drivers.base import Inputs

OVERTRAVEL = 0.25          # m beyond a soft limit before the position is declared invalid
OVERLOAD_RELEASE = 0.98    # hysteresis: overload clears below rated*factor*this
WIND_RELEASE = 0.9
SWAY_RELEASE = 0.8

LIMIT_MAP = {
    "bridge_min": ("bridge", -1), "bridge_max": ("bridge", +1),
    "trolley_min": ("trolley", -1), "trolley_max": ("trolley", +1),
    "hoist_down": ("hoist", -1), "hoist_up": ("hoist", +1),
}


@dataclass
class SafetyStatus:
    latching: dict[str, str] = field(default_factory=dict)   # faults that need an operator reset
    hold: dict[str, str] = field(default_factory=dict)       # pause bridge/trolley until cleared
    inhibit: dict[str, set[int]] = field(default_factory=lambda: {a: set() for a in AXES})
    speed_scale: float = 1.0
    warnings: list[str] = field(default_factory=list)


class SafetyMonitor:
    def __init__(self, cfg: CraneConfig):
        self.cfg = cfg
        self._overload = False
        self._wind_stop = False
        self._sway_hold = False
        self._zone_hold: set[str] = set()      # latched until the operator issues a new command

    def clear_zone_holds(self) -> None:
        self._zone_hold.clear()

    def evaluate(self, inp: Inputs, planner_vel: dict[str, float] | None = None,
                 planner_pos: dict[str, float] | None = None) -> SafetyStatus:
        cfg, s = self.cfg, SafetyStatus()
        if inp.estop:
            s.latching["ESTOP"] = "emergency-stop loop open"

        for name, val in (("bridge", inp.x), ("trolley", inp.y), ("hoist", inp.h)):
            ac = cfg.axis(name)
            if not math.isfinite(val) or val < ac.min_pos - OVERTRAVEL or val > ac.max_pos + OVERTRAVEL:
                s.latching["POSITION_RANGE"] = f"{name} position {val} outside travel range"
        if not math.isfinite(inp.load_kg):
            s.latching["LOAD_SENSOR"] = "load cell reading invalid"

        for key, (axis, direction) in LIMIT_MAP.items():
            if inp.limits.get(key):
                s.inhibit[axis].add(direction)
                s.warnings.append(f"limit switch {key} tripped")

        self._check_overload(inp, s)
        self._check_wind(inp, s)
        self._check_sway(inp, s)
        self._check_zones(inp, planner_vel or {}, planner_pos or {}, s)
        return s

    def _check_overload(self, inp: Inputs, s: SafetyStatus) -> None:
        cfg = self.cfg
        trip = cfg.rated_load_kg * cfg.overload_factor
        if inp.load_kg > trip:
            self._overload = True
        elif inp.load_kg < trip * OVERLOAD_RELEASE:
            self._overload = False
        if self._overload:
            s.hold["OVERLOAD"] = f"load {inp.load_kg:.0f} kg exceeds limit {trip:.0f} kg"
            s.inhibit["hoist"].add(+1)          # lowering stays possible so the load can be set down
        elif inp.load_kg > cfg.rated_load_kg:
            s.warnings.append("load above rated capacity")
            s.speed_scale = min(s.speed_scale, 0.5)

    def _check_wind(self, inp: Inputs, s: SafetyStatus) -> None:
        cfg = self.cfg
        if inp.wind_mps >= cfg.wind_stop_mps:
            self._wind_stop = True
        elif inp.wind_mps < cfg.wind_stop_mps * WIND_RELEASE:
            self._wind_stop = False
        if self._wind_stop:
            s.hold["WIND"] = f"wind {inp.wind_mps:.1f} m/s at or above stop limit"
        elif inp.wind_mps >= cfg.wind_warn_mps:
            s.warnings.append("high wind: speed derated")
            s.speed_scale = min(s.speed_scale, 0.5)

    def _check_sway(self, inp: Inputs, s: SafetyStatus) -> None:
        if inp.sway is None:
            return
        limit = math.radians(self.cfg.sway_limit_deg)
        worst = max(abs(inp.sway[0]), abs(inp.sway[1]))
        if worst > limit:
            self._sway_hold = True
        elif worst < limit * SWAY_RELEASE:
            self._sway_hold = False
        if self._sway_hold:
            s.hold["SWAY"] = f"load sway {math.degrees(worst):.1f} deg above limit"

    def _check_zones(self, inp: Inputs, vel: dict[str, float], pos: dict[str, float], s: SafetyStatus) -> None:
        """Pause travel when the hook is, or is about to be, inside a zone below its minimum height.

        The projection uses the planner's (virtual) position plus its stopping distance: with the
        anti-sway shaper the real hook trails the plan, so the plan's stop point is where it ends up.
        """
        cfg = self.cfg
        vx, vy = pos.get("bridge", inp.x), pos.get("trolley", inp.y)
        px = vx + _stop_dist(vel.get("bridge", 0.0), cfg.bridge.max_accel)
        py = vy + _stop_dist(vel.get("trolley", 0.0), cfg.trolley.max_accel)
        moving = (px, py) != (vx, vy)
        for z in cfg.zones:
            if inp.h >= z.min_hook_height:
                self._zone_hold.discard(z.name)
                continue
            # Hold when the stop point would be inside the zone, or within the lookahead margin and
            # still closing in. A hook parked near a zone can therefore back away freely.
            d_now, d_stop = z.distance_xy(vx, vy), z.distance_xy(px, py)
            heading_in = moving and (d_stop <= 0.0 or (d_stop < cfg.zone_margin and d_stop < d_now - 1e-9))
            if heading_in or z.contains_xy(inp.x, inp.y):
                self._zone_hold.add(z.name)       # stays held at rest, so the planner cannot creep forward
        for z in cfg.zones:
            if z.name in self._zone_hold:
                s.hold[f"ZONE_{z.name}"] = f"hook below {z.min_hook_height} m near zone {z.name}"


def _stop_dist(v: float, accel: float) -> float:
    return math.copysign(v * v / (2 * accel), v) if v else 0.0
