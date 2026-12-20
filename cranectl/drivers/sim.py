"""Physics simulation: three velocity-driven axes plus a swinging load on each travel axis."""
from __future__ import annotations

import math
import random

from ..config import AXES, CraneConfig
from .base import LIMIT_KEYS, CraneDriver, DriverError, Inputs, Outputs

G = 9.81


class SimDriver(CraneDriver):
    def __init__(self, cfg: CraneConfig, start: tuple[float, float, float] | None = None,
                 load_kg: float = 0.0, wind_mps: float = 0.0, noise: float = 0.0,
                 seed: int = 1, damping: float = 0.01, drive_tau: float = 0.08,
                 brake_decel: float = 2.5):
        self.cfg = cfg
        x, y, h = start if start else (cfg.bridge.min_pos, cfg.trolley.min_pos, cfg.hoist.max_pos)
        self.pos = {"bridge": x, "trolley": y, "hoist": h}
        self.vel = {a: 0.0 for a in AXES}
        self.acc = {a: 0.0 for a in AXES}
        self.theta = {"bridge": 0.0, "trolley": 0.0}      # load swing angles, rad
        self.omega = {"bridge": 0.0, "trolley": 0.0}
        self.load_kg = load_kg
        self.wind_mps = wind_mps
        self.noise = noise
        self.damping = damping
        self.drive_tau = drive_tau
        self.brake_decel = brake_decel
        self.t = 0.0
        self.peak_sway = 0.0
        self.sway_sensor = True
        self.fail_reads = False
        self._estop = False
        self._forced_limits: set[str] = set()
        self._out = Outputs()
        self._rng = random.Random(seed)

    # -- test / scenario hooks -------------------------------------------
    def press_estop(self) -> None:
        self._estop = True

    def release_estop(self) -> None:
        self._estop = False

    def force_limit(self, key: str, on: bool = True) -> None:
        (self._forced_limits.add if on else self._forced_limits.discard)(key)

    def reset_peak(self) -> None:
        self.peak_sway = 0.0

    # -- CraneDriver ------------------------------------------------------
    def read(self) -> Inputs:
        if self.fail_reads:
            raise DriverError("simulated communication loss")
        c, p = self.cfg, self.pos
        limits = {k: False for k in LIMIT_KEYS}
        limits["bridge_min"] = p["bridge"] <= c.bridge.min_pos - 0.05
        limits["bridge_max"] = p["bridge"] >= c.bridge.max_pos + 0.05
        limits["trolley_min"] = p["trolley"] <= c.trolley.min_pos - 0.05
        limits["trolley_max"] = p["trolley"] >= c.trolley.max_pos + 0.05
        limits["hoist_down"] = p["hoist"] <= c.hoist.min_pos - 0.05
        limits["hoist_up"] = p["hoist"] >= c.hoist.max_pos + 0.05
        for k in self._forced_limits:
            limits[k] = True
        weight = self.load_kg * (1.0 + self.acc["hoist"] / G)
        weight += self._rng.gauss(0, self.noise * max(self.load_kg, 1.0))
        sway = None
        if self.sway_sensor:
            sway = (self.theta["bridge"] + self._rng.gauss(0, self.noise * 0.01),
                    self.theta["trolley"] + self._rng.gauss(0, self.noise * 0.01))
        return Inputs(t=self.t, x=p["bridge"], y=p["trolley"], h=p["hoist"], load_kg=weight,
                      estop=self._estop, limits=limits, wind_mps=self.wind_mps, sway=sway)

    def write(self, out: Outputs) -> None:
        self._out = out

    def advance(self, dt: float) -> None:
        n = 4
        for _ in range(n):
            self._substep(dt / n)
        self.t += dt

    # -- plant ------------------------------------------------------------
    def _substep(self, h: float) -> None:
        c = self.cfg
        for a in AXES:
            ac = c.axis(a)
            v_old = self.vel[a]
            if self._out.brake_release[a]:
                lim = ac.max_accel * 1.5 * h
                dv = (self._out.vel[a] - v_old) * h / self.drive_tau
                v = v_old + max(-lim, min(lim, dv))
            else:                                   # brake applied: decelerate hard to rest
                step = self.brake_decel * h
                v = 0.0 if abs(v_old) <= step else v_old - math.copysign(step, v_old)
            p = self.pos[a] + v * h
            lo, hi = ac.min_pos - 0.3, ac.max_pos + 0.3      # mechanical hard stops
            if p < lo or p > hi:
                p, v = min(max(p, lo), hi), 0.0
            self.pos[a], self.vel[a] = p, v
            self.acc[a] = (v - v_old) / h
        length = max(c.girder_height - self.pos["hoist"], 0.3)
        for a in ("bridge", "trolley"):
            alpha = -(G / length) * self.theta[a] - self.acc[a] / length - self.damping * self.omega[a]
            self.omega[a] += alpha * h
            self.theta[a] += self.omega[a] * h
            self.peak_sway = max(self.peak_sway, abs(self.theta[a]))
