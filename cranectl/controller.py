"""Crane controller: job planning, motion, anti-sway, brakes, fault handling."""
from __future__ import annotations

import logging
from enum import Enum

from .config import AXES, HORIZONTAL, CraneConfig
from .drivers.base import CraneDriver, DriverError, Inputs, Outputs
from .motion import AxisPlanner, ZVShaper
from .safety import SafetyMonitor, SafetyStatus

log = logging.getLogger("cranectl")


class State(str, Enum):
    IDLE = "IDLE"
    MOVING = "MOVING"
    HOLD = "HOLD"       # job paused by an interlock (wind, overload, sway, zone)
    FAULT = "FAULT"     # latched fault, needs reset()
    ESTOP = "ESTOP"


class CraneError(RuntimeError):
    pass


class Crane:
    def __init__(self, cfg: CraneConfig, driver: CraneDriver):
        cfg.validate()
        self.cfg = cfg
        self.driver = driver
        self.safety = SafetyMonitor(cfg)
        self.planners = {a: AxisPlanner(cfg.axis(a)) for a in AXES}
        self.shapers = {a: ZVShaper() for a in HORIZONTAL}
        self.time = 0.0
        self.state = State.IDLE
        self.faults: dict[str, str] = {}
        self.warnings: list[str] = []
        self.hold: dict[str, str] = {}
        self._targets: dict[str, float] = {}
        self._phases: list[dict[str, float]] = []
        self._active: dict[str, float] | None = None
        self._shaped = {a: 0.0 for a in AXES}
        self._shaped_pos = {a: 0.0 for a in AXES}
        self._brake_open_for = {a: 0.0 for a in AXES}
        self._idle_for = {a: 0.0 for a in AXES}
        self.last_out = Outputs()
        self._inputs = driver.read()
        self._sync(self._inputs)

    # ------------------------------------------------------------------ commands
    @property
    def job_active(self) -> bool:
        return self._active is not None or bool(self._phases)

    def position(self) -> dict[str, float]:
        i = self._inputs
        return {"bridge": i.x, "trolley": i.y, "hoist": i.h}

    def move_to(self, x: float | None = None, y: float | None = None, h: float | None = None) -> None:
        """Move the hook to (x, y, h); None keeps the current value on that axis."""
        self._require_ok()
        self.safety.clear_zone_holds()
        cur = self.position()
        goal = {"bridge": x, "trolley": y, "hoist": h}
        goal = {a: cur[a] if v is None else float(v) for a, v in goal.items()}
        for a, v in goal.items():
            ac = self.cfg.axis(a)
            if not ac.min_pos <= v <= ac.max_pos:
                raise ValueError(f"{a} target {v} outside travel range {ac.min_pos}..{ac.max_pos}")
        for z in self.cfg.zones:
            if (z.contains_xy(goal["bridge"], goal["trolley"], self.cfg.zone_margin)
                    and goal["hoist"] < z.min_hook_height):
                raise ValueError(f"target is within {self.cfg.zone_margin} m of zone {z.name} "
                                 f"below {z.min_hook_height} m")
        phases = self._plan(cur, goal)
        self._cancel_job()
        self._phases = phases
        self._next_phase()
        log.info("job: move to %s (%d phase(s))", goal, len(phases))

    def jog(self, axis: str, direction: int) -> None:
        """Run an axis toward its limit until stop() or release(axis)."""
        self._require_ok()
        if axis not in AXES or direction not in (-1, 1):
            raise ValueError("axis must be bridge/trolley/hoist and direction -1 or +1")
        self._cancel_job()
        self.safety.clear_zone_holds()
        ac = self.cfg.axis(axis)
        self._targets[axis] = ac.max_pos if direction > 0 else ac.min_pos

    def release(self, axis: str) -> None:
        """Jog released: decelerate that axis to a stop."""
        self._targets.pop(axis, None)
        self.safety.clear_zone_holds()

    def stop(self) -> None:
        """Controlled stop of everything (not an emergency stop)."""
        self._cancel_job()
        self.safety.clear_zone_holds()

    def estop(self) -> None:
        self._latch("ESTOP_SW", "software emergency stop")

    def reset(self) -> None:
        try:
            self._inputs = self.driver.read()
        except DriverError as exc:
            raise CraneError(f"cannot read the crane: {exc}") from exc
        if self._inputs.estop:
            raise CraneError("emergency-stop loop is still open; release the E-stop first")
        self.faults.clear()
        self.state = State.IDLE
        log.info("faults cleared")

    # ------------------------------------------------------------------ control cycle
    def step(self, dt: float) -> Outputs:
        self.time += dt
        status: SafetyStatus | None = None
        try:
            self._inputs = self.driver.read()
            status = self.safety.evaluate(self._inputs, {a: p.vel for a, p in self.planners.items()},
                                         {a: p.pos for a, p in self.planners.items()})
            for code, msg in status.latching.items():
                self._latch(code, msg)
        except DriverError as exc:
            self._latch("COMM", f"driver read failed: {exc}")

        if self.faults or status is None:
            out = self._fault_outputs()
        else:
            self.warnings, self.hold = status.warnings, status.hold
            out = self._run(status, dt)
        try:
            self.driver.write(out)
        except DriverError as exc:
            self._latch("COMM", f"driver write failed: {exc}")
        self.last_out = out
        self.driver.advance(dt)
        return out

    def run(self, duration: float, dt: float = 0.02) -> None:
        for _ in range(round(duration / dt)):
            self.step(dt)

    def run_until_idle(self, max_time: float = 300.0, dt: float = 0.02) -> bool:
        for _ in range(round(max_time / dt)):
            self.step(dt)
            if self.state in (State.FAULT, State.ESTOP):
                return False
            if self.state == State.IDLE and not self.job_active:
                return True
        return False

    def snapshot(self) -> dict:
        i = self._inputs
        return {"t": round(self.time, 2), "state": self.state.value, "x": round(i.x, 3), "y": round(i.y, 3),
                "h": round(i.h, 3), "load_kg": round(i.load_kg, 1),
                "sway_deg": None if i.sway is None else tuple(round(_deg(s), 2) for s in i.sway),
                "faults": dict(self.faults), "hold": dict(self.hold), "warnings": list(self.warnings)}

    # ------------------------------------------------------------------ internals
    def _require_ok(self) -> None:
        if self.faults:
            raise CraneError(f"crane is in {self.state.value}: {', '.join(self.faults)}; reset first")

    def _sync(self, inp: Inputs) -> None:
        for a, v in (("bridge", inp.x), ("trolley", inp.y), ("hoist", inp.h)):
            self.planners[a].reset(v)
            self._shaped_pos[a] = v

    def _latch(self, code: str, msg: str) -> None:
        if code not in self.faults:
            log.error("FAULT %s: %s", code, msg)
        self.faults[code] = msg

    def _cancel_job(self) -> None:
        self._phases.clear()
        self._active = None
        self._targets.clear()

    def _plan(self, cur: dict[str, float], goal: dict[str, float]) -> list[dict[str, float]]:
        cfg = self.cfg
        moves_h = any(abs(goal[a] - cur[a]) > 1e-6 for a in HORIZONTAL)
        if not moves_h:
            return [{"hoist": goal["hoist"]}] if abs(goal["hoist"] - cur["hoist"]) > 1e-6 else []
        x0, x1 = sorted((cur["bridge"], goal["bridge"]))
        y0, y1 = sorted((cur["trolley"], goal["trolley"]))
        hit = [z for z in cfg.zones if z.overlaps_box(x0, x1, y0, y1, cfg.zone_margin)]
        if not hit:
            return [dict(goal)]
        need = max(z.min_hook_height for z in hit) + cfg.zone_clearance
        if need > cfg.hoist.max_pos:
            raise ValueError("cannot clear no-go zone: hoist cannot lift the hook high enough")
        phases: list[dict[str, float]] = []
        if cur["hoist"] < need:
            phases.append({"hoist": need})
        travel_h = max(cur["hoist"], need)
        end_h = goal["hoist"] if goal["hoist"] >= need else travel_h
        phases.append({"bridge": goal["bridge"], "trolley": goal["trolley"], "hoist": end_h})
        if abs(goal["hoist"] - end_h) > 1e-6:
            phases.append({"hoist": goal["hoist"]})
        return phases

    def _next_phase(self) -> None:
        if self._phases:
            self._active = self._phases.pop(0)
            self._targets = dict(self._active)
        else:
            self._active = None
            self._targets.clear()

    def _phase_complete(self) -> bool:
        if self._active is None:
            return False
        pos = self.position()
        for a, t in self._active.items():
            p = self.planners[a]
            if not (p.at_rest and abs(p.pos - t) <= p.tol * 2 and abs(self._shaped[a]) < 1e-4
                    and abs(pos[a] - t) <= self.cfg.position_tolerance):
                return False
        return True

    def _hard_stop(self, axis: str) -> None:
        """Drop the plan and the shaper tail for one axis: speed command goes to zero now."""
        pos = self.position()[axis]
        self.planners[axis].reset(pos)
        self._shaped_pos[axis] = pos
        self._shaped[axis] = 0.0
        if axis in self.shapers:
            self.shapers[axis].reset()

    def _fault_outputs(self) -> Outputs:
        self.state = State.ESTOP if any(c.startswith("ESTOP") for c in self.faults) else State.FAULT
        self._cancel_job()
        if self.driver is not None and self._inputs is not None:
            self._sync(self._inputs)
        for s in self.shapers.values():
            s.reset()
        self._shaped = {a: 0.0 for a in AXES}
        self._brake_open_for = {a: 0.0 for a in AXES}
        self._idle_for = {a: 0.0 for a in AXES}
        return Outputs(horn=True, lamp="red")      # zero speed, brakes applied

    def _run(self, status: SafetyStatus, dt: float) -> Outputs:
        cfg, inp = self.cfg, self._inputs
        paused = set(HORIZONTAL) if status.hold else set()

        for a in AXES:                              # limit-switch inhibits abort the job
            p = self.planners[a]
            tgt = self._targets.get(a)
            for d in status.inhibit.get(a, ()):
                if p.vel * d > 1e-6 or (tgt is not None and (tgt - p.pos) * d > 0):
                    log.warning("%s motion inhibited (direction %+d): job aborted", a, d)
                    self._cancel_job()
                    self._hard_stop(a)
                    break

        rope = max(cfg.girder_height - inp.h, 0.5)
        out = Outputs()
        any_motion = False
        for a in AXES:
            p = self.planners[a]
            tgt = self._targets.get(a)
            if tgt is None or a in paused:
                p.stop()
            else:
                p.set_target(tgt)
            wants = (tgt is not None) or not p.at_rest or abs(self._shaped[a]) > 1e-4
            if wants:
                self._idle_for[a] = 0.0
                self._brake_open_for[a] += dt
            else:
                self._idle_for[a] += dt
                if self._idle_for[a] >= cfg.brake_engage_delay:
                    self._brake_open_for[a] = 0.0
            ready = self._brake_open_for[a] >= cfg.brake_release_time
            v = p.step(dt, status.speed_scale) if ready else 0.0
            if a in HORIZONTAL and cfg.antisway:
                sp = self.shapers[a].shape(self.time, p.pos, rope)
                v = (sp - self._shaped_pos[a]) / dt
                self._shaped_pos[a] = sp
            self._shaped[a] = v
            out.vel[a] = v
            out.brake_release[a] = self._brake_open_for[a] > 0.0
            any_motion = any_motion or wants

        if self._phase_complete():
            log.info("phase complete at %s", {k: round(v, 3) for k, v in self.position().items()})
            self._next_phase()

        if status.hold and (any_motion or self.job_active):
            self.state = State.HOLD
        elif any_motion or self.job_active:
            self.state = State.MOVING
        else:
            self.state = State.IDLE
        out.horn = self.state in (State.MOVING, State.HOLD) and any(abs(v) > 1e-3 for v in out.vel.values())
        out.lamp = {"IDLE": "green"}.get(self.state.value, "amber")
        return out


def _deg(rad: float) -> float:
    import math
    return math.degrees(rad)
