"""Per-axis motion profile and anti-sway input shaper."""
from __future__ import annotations

import math
from bisect import bisect_right

from .config import AxisConfig

APPROACH_GAIN = 4.0     # 1/s, linear final approach so the axis never chatters at the target


class AxisPlanner:
    """Speed- and acceleration-limited point-to-point profile on a virtual position."""

    def __init__(self, cfg: AxisConfig, pos: float = 0.0, tol: float = 0.001):
        self.cfg = cfg
        self.tol = tol
        self.pos = pos
        self.vel = 0.0
        self.target: float | None = None

    def reset(self, pos: float) -> None:
        self.pos, self.vel, self.target = pos, 0.0, None

    def set_target(self, target: float) -> None:
        self.target = min(max(target, self.cfg.min_pos), self.cfg.max_pos)

    def stop(self) -> None:
        """Controlled stop at maximum deceleration (idempotent)."""
        self.target = None

    @property
    def at_rest(self) -> bool:
        return self.vel == 0.0 and (self.target is None or abs(self.target - self.pos) <= self.tol)

    def stopping_distance(self) -> float:
        return math.copysign(self.vel * self.vel / (2 * self.cfg.max_accel), self.vel)

    def step(self, dt: float, scale: float = 1.0) -> float:
        a = self.cfg.max_accel
        vmax = self.cfg.max_speed * max(scale, 0.0)
        if self.target is None:
            v_des = 0.0
        else:
            err = self.target - self.pos
            if abs(err) <= self.tol and abs(self.vel) <= 2 * a * dt:
                self.pos, self.vel = self.target, 0.0
                return 0.0
            v_des = math.copysign(min(vmax, math.sqrt(2 * a * abs(err)), APPROACH_GAIN * abs(err)), err)
        dv = max(-a * dt, min(a * dt, v_des - self.vel))
        self.vel += dv
        if abs(self.vel) < 1e-9:
            self.vel = 0.0
        self.pos += self.vel * dt
        return self.vel


class ZVShaper:
    """Zero-vibration input shaper for a hanging load, applied to the position reference.

    The shaped reference is the average of the planned position and the same position
    delayed by half the pendulum period (pi*sqrt(L/g)); the two swings cancel, so the load
    stops swaying when the trolley/bridge stops. Shaping *position* (not velocity) keeps the
    end point exact even while the rope length, and so the delay, changes during a move.
    """

    def __init__(self, g: float = 9.81, history: float = 15.0):
        self.g = g
        self.history = history
        self._t: list[float] = []
        self._p: list[float] = []

    def reset(self) -> None:
        self._t.clear()
        self._p.clear()

    def half_period(self, length: float) -> float:
        return math.pi * math.sqrt(max(length, 0.1) / self.g)

    def shape(self, t: float, pos: float, length: float) -> float:
        self._t.append(t)
        self._p.append(pos)
        if t - self._t[0] > 2 * self.history:
            cut = bisect_right(self._t, t - self.history)
            del self._t[:cut], self._p[:cut]
        td = t - self.half_period(length)
        if td <= self._t[0]:
            delayed = self._p[0]
        else:
            i = min(bisect_right(self._t, td) - 1, len(self._t) - 2)
            span = self._t[i + 1] - self._t[i]
            frac = (td - self._t[i]) / span if span > 0 else 0.0
            delayed = self._p[i] + frac * (self._p[i + 1] - self._p[i])
        return 0.5 * (pos + delayed)
