"""Run scripted scenarios against the simulator (used by the CLI and the tests)."""
from __future__ import annotations

import math
from dataclasses import dataclass, field

from .config import CraneConfig
from .controller import Crane, State
from .drivers.sim import SimDriver


@dataclass
class SimResult:
    crane: Crane
    sim: SimDriver
    completed: bool
    log: list[dict] = field(default_factory=list)


def run_sim(cfg: CraneConfig, moves: list[dict], load_kg: float = 0.0, wind_mps: float = 0.0,
            estop_at: float | None = None, dt: float = 0.02, max_time: float = 600.0,
            log_every: float = 1.0, printer=None) -> SimResult:
    sim = SimDriver(cfg, load_kg=load_kg, wind_mps=wind_mps)
    crane = Crane(cfg, sim)
    result = SimResult(crane, sim, False)
    next_log = 0.0
    queue = list(moves)
    steps = round(max_time / dt)
    for _ in range(steps):
        if not crane.job_active and crane.state == State.IDLE and queue:
            crane.move_to(**queue.pop(0))
        crane.step(dt)
        if estop_at is not None and crane.time >= estop_at:
            sim.press_estop()
            estop_at = None
        if crane.time >= next_log:
            snap = crane.snapshot()
            result.log.append(snap)
            if printer:
                printer(snap)
            next_log += log_every
        if crane.state in (State.FAULT, State.ESTOP):
            break
        if not queue and not crane.job_active and crane.state == State.IDLE:
            result.completed = True
            break
    # let residual sway play out so the final reading is meaningful
    return result


def format_snapshot(s: dict) -> str:
    sway = "n/a" if s["sway_deg"] is None else f"{s['sway_deg'][0]:+.2f}/{s['sway_deg'][1]:+.2f}"
    extra = ""
    if s["faults"]:
        extra = "  FAULT: " + ", ".join(s["faults"])
    elif s["hold"]:
        extra = "  HOLD: " + ", ".join(s["hold"])
    return (f"t={s['t']:7.1f}s {s['state']:<6} x={s['x']:6.2f} y={s['y']:5.2f} h={s['h']:5.2f} "
            f"load={s['load_kg']:7.1f}kg sway={sway}deg{extra}")


def residual_sway_deg(sim: SimDriver) -> float:
    return max(abs(math.degrees(sim.theta["bridge"])), abs(math.degrees(sim.theta["trolley"])))
