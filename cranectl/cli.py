"""Command line: run simulated jobs, dump the default config."""
from __future__ import annotations

import argparse
import logging
import sys

from .config import CraneConfig, Zone
from .sim_runner import format_snapshot, residual_sway_deg, run_sim


def _load_cfg(path: str | None, antisway: bool) -> CraneConfig:
    cfg = CraneConfig.load(path) if path else CraneConfig()
    cfg.antisway = cfg.antisway and antisway
    cfg.validate()
    return cfg


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="cranectl", description="Overhead crane control system")
    ap.add_argument("--config", help="JSON config file (see `cranectl dump-config`)")
    ap.add_argument("-v", "--verbose", action="store_true")
    sub = ap.add_subparsers(dest="cmd", required=True)

    g = sub.add_parser("goto", help="simulate moving the hook to X Y H (metres)")
    g.add_argument("x", type=float)
    g.add_argument("y", type=float)
    g.add_argument("h", type=float)
    for p in (g,):
        p.add_argument("--load", type=float, default=0.0, help="load on the hook, kg")
        p.add_argument("--wind", type=float, default=0.0, help="wind speed, m/s")
        p.add_argument("--no-antisway", action="store_true")
        p.add_argument("--estop-at", type=float, help="press the E-stop at this sim time (s)")

    d = sub.add_parser("demo", help="pick a load, carry it past a no-go zone, set it down")
    d.add_argument("--no-antisway", action="store_true")

    sub.add_parser("dump-config", help="print the default configuration as JSON")

    args = ap.parse_args(argv)
    logging.basicConfig(level=logging.INFO if args.verbose else logging.WARNING,
                        format="%(levelname)s %(message)s")

    if args.cmd == "dump-config":
        import json
        print(json.dumps(CraneConfig().to_dict(), indent=2))
        return 0

    cfg = _load_cfg(args.config, not args.no_antisway)
    if args.cmd == "demo":
        cfg.zones = cfg.zones or [Zone("office", 12.0, 18.0, 2.0, 8.0, 7.0)]
        moves = [dict(x=5.0, y=3.0, h=1.0), dict(x=5.0, y=3.0, h=3.0)]
        sim_load = 0.0
        # carry phase: the same hook with a 2.5 t load, to the far side of the zone
        res = run_sim(cfg, moves, load_kg=sim_load, printer=lambda s: print(format_snapshot(s)))
        res.sim.load_kg = 2500.0
        res.crane.move_to(x=25.0, y=5.0, h=1.0)
        while res.crane.job_active and res.crane.state.value in ("MOVING", "HOLD", "IDLE"):
            res.crane.step(0.02)
            if round(res.crane.time / 0.02) % 50 == 0:
                print(format_snapshot(res.crane.snapshot()))
        res.crane.run(6.0)
        print(format_snapshot(res.crane.snapshot()))
        print(f"residual sway {residual_sway_deg(res.sim):.2f} deg, peak {res.sim.peak_sway * 57.2958:.2f} deg")
        return 0

    res = run_sim(cfg, [dict(x=args.x, y=args.y, h=args.h)], load_kg=args.load, wind_mps=args.wind,
                  estop_at=args.estop_at, max_time=120.0, printer=lambda s: print(format_snapshot(s)))
    if res.completed:
        res.crane.run(4.0)
    print(format_snapshot(res.crane.snapshot()))
    print(f"completed={res.completed} residual sway {residual_sway_deg(res.sim):.2f} deg, "
          f"peak {res.sim.peak_sway * 57.2958:.2f} deg")
    return 0 if res.completed else 1


if __name__ == "__main__":
    sys.exit(main())
