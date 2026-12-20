import math

import pytest

from cranectl import Crane, CraneConfig, CraneError, SimDriver, State, Zone
from cranectl.motion import AxisPlanner, ZVShaper
from cranectl.config import AxisConfig
from cranectl.sim_runner import residual_sway_deg


def make(load=0.0, wind=0.0, start=(0.0, 0.0, 10.5), **cfg_kw):
    cfg = CraneConfig(**cfg_kw)
    sim = SimDriver(cfg, start=start, load_kg=load, wind_mps=wind)
    return Crane(cfg, sim), sim


def test_planner_respects_limits_and_arrives():
    p = AxisPlanner(AxisConfig(0, 30, 1.0, 0.35))
    p.set_target(10.0)
    vmax = 0.0
    last_v = 0.0
    for _ in range(5000):
        v = p.step(0.02)
        vmax = max(vmax, abs(v))
        assert abs(v - last_v) <= 0.35 * 0.02 + 1e-9
        last_v = v
    assert vmax <= 1.0 + 1e-9
    assert p.pos == pytest.approx(10.0, abs=1e-3) and p.vel == 0.0


def test_planner_clamps_target_to_range():
    p = AxisPlanner(AxisConfig(0, 30, 1.0, 0.35))
    p.set_target(99.0)
    assert p.target == 30.0


def test_shaper_ends_on_target_and_halves_first_step():
    s = ZVShaper()
    length = 5.0
    prev, vel = 0.0, []
    for i in range(1000):
        p = min(i * 0.02, 5.0)              # ramp at 1 m/s, then hold at 5 m
        sp = s.shape(i * 0.02, p, length)
        vel.append((sp - prev) / 0.02)
        prev = sp
    assert vel[1] == pytest.approx(0.5, abs=0.05)
    assert vel[150] == pytest.approx(1.0, abs=0.05)
    assert prev == pytest.approx(5.0)        # exact end point


def test_goto_arrives_within_tolerance():
    crane, sim = make()
    crane.move_to(x=12.0, y=4.0, h=2.0)
    assert crane.run_until_idle(300)
    assert sim.pos["bridge"] == pytest.approx(12.0, abs=0.03)
    assert sim.pos["trolley"] == pytest.approx(4.0, abs=0.03)
    assert sim.pos["hoist"] == pytest.approx(2.0, abs=0.03)


def test_antisway_reduces_residual_swing():
    results = {}
    for on in (True, False):
        crane, sim = make(antisway=on)
        crane.move_to(x=15.0, y=5.0, h=6.0)
        crane.run_until_idle(300)
        crane.run(0.3)
        results[on] = residual_sway_deg(sim)
    assert results[True] < 0.25 * results[False]
    assert results[True] < 0.5


def test_target_outside_travel_rejected():
    crane, _ = make()
    with pytest.raises(ValueError):
        crane.move_to(x=31.0)
    with pytest.raises(ValueError):
        crane.move_to(h=0.1)


def test_estop_latches_applies_brakes_and_needs_reset():
    crane, sim = make()
    crane.move_to(x=20.0)
    crane.run(5.0)
    sim.press_estop()
    crane.run(0.1)
    assert crane.state == State.ESTOP
    assert not any(crane.last_out.brake_release.values())
    assert all(v == 0 for v in crane.last_out.vel.values())
    crane.run(3.0)
    assert all(abs(v) < 1e-6 for v in sim.vel.values())
    with pytest.raises(CraneError):
        crane.move_to(x=5.0)
    with pytest.raises(CraneError):
        crane.reset()                      # loop still open
    sim.release_estop()
    crane.reset()
    assert crane.state == State.IDLE
    crane.move_to(x=5.0)
    assert crane.run_until_idle(300)


def test_overload_blocks_hoist_up_but_allows_lowering():
    crane, sim = make(load=6000.0, start=(5.0, 5.0, 3.0))
    crane.step(0.02)
    assert "OVERLOAD" in crane.hold
    crane.move_to(h=6.0)
    crane.run(10.0)
    assert sim.pos["hoist"] <= 3.05            # raise aborted, load not lifted
    crane.move_to(h=1.0)
    assert crane.run_until_idle(120)
    assert sim.pos["hoist"] == pytest.approx(1.0, abs=0.03)


def test_overload_pauses_travel():
    crane, sim = make(load=6000.0, start=(5.0, 5.0, 3.0))
    crane.move_to(x=20.0)
    crane.run(10.0)
    assert crane.state == State.HOLD
    assert sim.pos["bridge"] == pytest.approx(5.0, abs=0.05)
    sim.load_kg = 3000.0
    assert crane.run_until_idle(300)
    assert sim.pos["bridge"] == pytest.approx(20.0, abs=0.03)


def test_high_wind_derates_and_storm_pauses_then_resumes():
    crane, sim = make(wind=11.0)
    crane.move_to(x=25.0)
    crane.run(30.0)
    assert abs(sim.vel["bridge"]) <= 0.5 + 1e-6
    sim.wind_mps = 16.0
    crane.run(15.0)
    assert crane.state == State.HOLD
    x_paused = sim.pos["bridge"]
    crane.run(5.0)
    assert sim.pos["bridge"] == pytest.approx(x_paused, abs=0.01)
    sim.wind_mps = 3.0
    assert crane.run_until_idle(300)
    assert sim.pos["bridge"] == pytest.approx(25.0, abs=0.03)


def test_zone_route_lifts_hook_first_and_never_enters_low():
    zone = Zone("tank", 10.0, 14.0, 2.0, 8.0, 7.0)
    crane, sim = make(zones=[zone], start=(2.0, 5.0, 2.0))
    with pytest.raises(ValueError):
        crane.move_to(x=12.0, y=5.0, h=3.0)            # target inside the zone, too low
    crane.move_to(x=20.0, y=5.0, h=2.0)
    for _ in range(round(400 / 0.02)):
        crane.step(0.02)
        if zone.contains_xy(sim.pos["bridge"], sim.pos["trolley"]):
            assert sim.pos["hoist"] >= 7.0 - 1e-6
        if crane.state == State.IDLE and not crane.job_active:
            break
    assert sim.pos["bridge"] == pytest.approx(20.0, abs=0.03)
    assert sim.pos["hoist"] == pytest.approx(2.0, abs=0.03)


def test_zone_blocks_jog_into_zone_when_low():
    zone = Zone("tank", 10.0, 14.0, 0.0, 10.0, 7.0)
    crane, sim = make(zones=[zone], start=(2.0, 5.0, 2.0))
    crane.jog("bridge", +1)
    crane.run(60.0)
    assert sim.pos["bridge"] < zone.x_min
    assert crane.state == State.HOLD


def test_limit_switch_aborts_motion():
    crane, sim = make()
    crane.move_to(x=25.0)
    crane.run(8.0)
    sim.force_limit("bridge_max")
    crane.run(1.0)
    assert not crane.job_active
    x = sim.pos["bridge"]
    crane.run(10.0)
    assert sim.pos["bridge"] < 25.0
    assert sim.pos["bridge"] == pytest.approx(x, abs=0.5)


def test_comm_loss_latches_fault():
    crane, sim = make()
    crane.move_to(x=10.0)
    crane.run(3.0)
    sim.fail_reads = True
    crane.run(0.1)
    assert crane.state == State.FAULT and "COMM" in crane.faults
    assert not any(crane.last_out.brake_release.values())


def test_jog_and_release_stops_in_controlled_way():
    crane, sim = make()
    crane.jog("trolley", +1)
    crane.run(5.0)
    crane.release("trolley")
    crane.run(10.0)
    assert crane.state == State.IDLE
    assert 0.5 < sim.pos["trolley"] < 10.0


def test_brakes_drop_at_rest():
    crane, sim = make()
    crane.move_to(x=3.0)
    assert crane.run_until_idle(120)
    crane.run(1.0)
    assert not any(crane.last_out.brake_release.values())


def test_config_round_trip_and_validation(tmp_path):
    cfg = CraneConfig(zones=[Zone("a", 0, 1, 0, 1, 5.0)])
    path = tmp_path / "c.json"
    cfg.save(path)
    assert CraneConfig.load(path).to_dict() == cfg.to_dict()
    bad = CraneConfig()
    bad.girder_height = 5.0
    with pytest.raises(ValueError):
        bad.validate()


def test_can_back_away_after_zone_hold():
    zone = Zone("tank", 10.0, 14.0, 0.0, 10.0, 7.0)
    crane, sim = make(zones=[zone], start=(2.0, 5.0, 2.0))
    crane.jog("bridge", +1)
    crane.run(30.0)
    assert crane.state == State.HOLD
    crane.stop()
    crane.move_to(x=4.0)
    assert crane.run_until_idle(120)
    assert sim.pos["bridge"] == pytest.approx(4.0, abs=0.03)


def test_rpi_driver_reports_missing_libraries_cleanly():
    from cranectl.drivers.rpi import RaspberryPiDriver
    from cranectl import DriverError
    try:
        import RPi.GPIO  # noqa: F401
        pytest.skip("RPi.GPIO present")
    except ImportError:
        with pytest.raises(DriverError):
            RaspberryPiDriver(CraneConfig())
