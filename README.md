# cranectl: overhead crane control system

Python control software for an overhead (bridge) crane with three axes:

| Axis    | Meaning                         | Default range / speed / accel |
|---------|---------------------------------|-------------------------------|
| bridge  | travel along the runway (x)     | 0–30 m, 1.0 m/s, 0.35 m/s²    |
| trolley | travel along the bridge (y)     | 0–10 m, 0.6 m/s, 0.30 m/s²    |
| hoist   | hook height above floor (z)     | 0.5–10.5 m, 0.5 m/s, 0.30 m/s²|

## What it does
- **Jobs**: `move_to(x, y, h)`, `jog(axis, ±1)` / `release(axis)`, `stop()`, `estop()`, `reset()`.
- **Motion profiles**: speed and acceleration limited, smooth final approach, no chatter at the target.
- **Anti-sway**: zero-vibration input shaping on bridge and trolley, using the live rope length.
  In simulation it cuts peak swing by roughly 3x on a long traverse (`cranectl goto 20 6 2 --no-antisway` to compare).
- **Safety interlocks** (`safety.py`)
  - E-stop and loss of driver communication: latched fault, brakes applied, red lamp and horn, reset required.
  - Limit switches: block that direction and hard-stop the axis.
  - Overload (default >110 % of rated): hoist-up blocked, travel paused; lowering still allowed. Above rated: speed halved.
  - Wind: derate at the warning speed, pause travel at the stop speed, auto-resume when it drops.
  - Measured sway above the limit pauses travel.
  - No-go zones: hook must stay above a minimum height over a zone. `move_to` plans around zones
    (lift first, traverse, lower) and refuses targets inside them; jogs are held before entering.
- **Brakes**: opened before speed is commanded, dropped after a rest delay.
- **Drivers**: `SimDriver` (physics with a swinging load) and `RaspberryPiDriver` (GPIO, Modbus RTU VFDs, HX711 load cell).

## Quick start
```bash
pip install -e .[test]
cranectl demo                       # pick, carry past a no-go zone, set down
cranectl goto 20 6 2 --load 1500    # simulate one move
cranectl goto 20 6 2 --wind 16      # storm: travel pauses, then resumes
cranectl goto 25 5 3 --estop-at 12  # E-stop mid-move
cranectl dump-config > crane.json   # edit limits, rated load, zones; then: cranectl --config crane.json ...
python -m pytest
```

```python
from cranectl import Crane, CraneConfig, SimDriver
cfg = CraneConfig()
crane = Crane(cfg, SimDriver(cfg, load_kg=2000))
crane.move_to(x=12, y=4, h=2)
crane.run_until_idle()
print(crane.snapshot())
```
For real hardware build `Crane(cfg, RaspberryPiDriver(cfg, RpiConfig(...)))` and call `crane.step(0.02)` at 50 Hz
(a fixed-rate loop with a watchdog).

## Hardware notes: read before connecting anything
- `drivers/rpi.py` has **not been run on real hardware**. Pin numbers, VFD register addresses and control words
  are placeholders; set them from your wiring and your drive manuals, and test with the hook unloaded and
  the drives disconnected from the motors first.
- Fail-safe wiring: E-stop and limits are normally-closed contacts; brakes are spring-applied (power to release);
  `watchdog_pin` toggles every cycle and should feed an external timer relay that drops drive power if the software stops.
- This software is a **supervisory layer**. A real crane also needs hard-wired E-stop that cuts the drive
  contactors, mechanical limit switches, a certified overload limiter and compliance with the applicable crane
  standards. Do not rely on this code alone for personnel safety.
- Tune in `CraneConfig`: wind limits, rated load, overload factor, brake times, zone margins.

## Layout
```
cranectl/config.py      limits, thresholds, zones (JSON load/save)
cranectl/motion.py      AxisPlanner, ZVShaper
cranectl/safety.py      SafetyMonitor
cranectl/controller.py  Crane: jobs, state machine, brakes, faults
cranectl/drivers/       base interface, sim, rpi
cranectl/cli.py         command line
tests/                  19 tests
```
