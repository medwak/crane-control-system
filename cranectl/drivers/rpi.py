"""Raspberry Pi driver: GPIO for safety I/O and brakes, Modbus RTU to the VFDs, HX711 load cell.

NOT TESTED ON REAL HARDWARE. The pin map, VFD register map and control words below are
placeholders: set them from your own wiring and your drive manuals before connecting
anything that can move. Libraries are imported lazily so the package works without them
(`pip install RPi.GPIO pymodbus`).

Wiring convention (fail-safe): E-stop and limit switches are normally-closed contacts
wired between the pin and GND with the internal pull-up enabled. Healthy = pin LOW;
a pressed switch or a cut wire = pin HIGH = tripped. Brake relays: HIGH = brake open.
"""
from __future__ import annotations

import time
from dataclasses import dataclass, field

from ..config import AXES, CraneConfig
from .base import LIMIT_KEYS, CraneDriver, DriverError, Inputs, Outputs


@dataclass
class RpiConfig:
    estop_pin: int = 4
    limit_pins: dict[str, int] = field(default_factory=lambda: {
        "bridge_min": 5, "bridge_max": 6, "trolley_min": 12, "trolley_max": 13,
        "hoist_down": 16, "hoist_up": 19})
    brake_pins: dict[str, int] = field(default_factory=lambda: {"bridge": 20, "trolley": 21, "hoist": 26})
    horn_pin: int = 17
    lamp_pins: dict[str, int] = field(default_factory=lambda: {"green": 22, "amber": 23, "red": 24})
    watchdog_pin: int = 27             # toggled every write; an external timer relay drops power if it stops
    hx711_dout: int = 9
    hx711_sck: int = 11
    load_offset: float = 0.0           # raw counts at zero load (use tare())
    load_scale: float = 1.0            # kg per raw count (calibrate with a known weight)
    modbus_port: str = "/dev/ttyUSB0"
    modbus_baud: int = 19200
    slave_ids: dict[str, int] = field(default_factory=lambda: {"bridge": 1, "trolley": 2, "hoist": 3})
    max_freq_hz: dict[str, float] = field(default_factory=lambda: {"bridge": 50.0, "trolley": 50.0, "hoist": 50.0})
    reg_freq_ref: int = 0x2001         # frequency reference, units of 0.01 Hz
    reg_control: int = 0x2000          # control word
    reg_position: int = 0x3000         # 32-bit encoder count, high word first
    cw_forward: int = 0x0001           # placeholder values: take these from the VFD manual
    cw_reverse: int = 0x0002
    cw_stop: int = 0x0000
    pulses_per_m: dict[str, float] = field(default_factory=lambda: {"bridge": 1000.0, "trolley": 1000.0, "hoist": 1000.0})
    direction: dict[str, int] = field(default_factory=lambda: {"bridge": 1, "trolley": 1, "hoist": 1})
    position_origin: dict[str, float] = field(default_factory=lambda: {"bridge": 0.0, "trolley": 0.0, "hoist": 0.0})


class RaspberryPiDriver(CraneDriver):
    def __init__(self, cfg: CraneConfig, hw: RpiConfig | None = None, wind_reader=None):
        self.cfg = cfg
        self.hw = hw or RpiConfig()
        self.wind_reader = wind_reader          # callable returning m/s, optional
        try:
            import RPi.GPIO as GPIO
        except ImportError as exc:
            raise DriverError("RPi.GPIO is not installed") from exc
        try:
            from pymodbus.client import ModbusSerialClient
        except ImportError as exc:
            raise DriverError("pymodbus is not installed") from exc
        self.GPIO = GPIO
        GPIO.setmode(GPIO.BCM)
        GPIO.setwarnings(False)
        h = self.hw
        for pin in [h.estop_pin, *h.limit_pins.values()]:
            GPIO.setup(pin, GPIO.IN, pull_up_down=GPIO.PUD_UP)
        for pin in [*h.brake_pins.values(), h.horn_pin, *h.lamp_pins.values(), h.watchdog_pin, h.hx711_sck]:
            GPIO.setup(pin, GPIO.OUT, initial=GPIO.LOW)      # LOW = brakes applied, everything off
        GPIO.setup(h.hx711_dout, GPIO.IN)
        self.mb = ModbusSerialClient(port=h.modbus_port, baudrate=h.modbus_baud, parity="N",
                                     stopbits=1, bytesize=8, timeout=0.2)
        if not self.mb.connect():
            raise DriverError(f"cannot open Modbus port {h.modbus_port}")
        self._wd = False
        self._t0 = time.monotonic()

    # -- Modbus helpers ---------------------------------------------------
    def _mb(self, fn, *args, slave: int):
        try:
            res = fn(*args, slave=slave)
        except TypeError:                       # newer pymodbus renamed slave -> device_id
            res = fn(*args, device_id=slave)
        except Exception as exc:
            raise DriverError(f"Modbus error: {exc}") from exc
        if res is None or res.isError():
            raise DriverError(f"Modbus request to slave {slave} failed")
        return res

    def _read_position(self, axis: str) -> float:
        h = self.hw
        r = self._mb(lambda addr, **kw: self.mb.read_holding_registers(addr, count=2, **kw),
                     h.reg_position, slave=h.slave_ids[axis])
        raw = (r.registers[0] << 16) | r.registers[1]
        if raw >= 1 << 31:
            raw -= 1 << 32
        return h.position_origin[axis] + h.direction[axis] * raw / h.pulses_per_m[axis]

    def _read_load(self) -> float:
        h, G = self.hw, self.GPIO
        deadline = time.monotonic() + 0.2
        while G.input(h.hx711_dout):
            if time.monotonic() > deadline:
                raise DriverError("HX711 not ready")
        raw = 0
        for _ in range(24):
            G.output(h.hx711_sck, True)
            G.output(h.hx711_sck, False)
            raw = (raw << 1) | G.input(h.hx711_dout)
        G.output(h.hx711_sck, True)             # 25th pulse selects gain 128 for the next read
        G.output(h.hx711_sck, False)
        if raw & 0x800000:
            raw -= 1 << 24
        return (raw - h.load_offset) * h.load_scale

    def tare(self) -> None:
        self.hw.load_offset = sum(self._read_load() / (self.hw.load_scale or 1) + self.hw.load_offset
                                  for _ in range(10)) / 10

    # -- CraneDriver ------------------------------------------------------
    def read(self) -> Inputs:
        G, h = self.GPIO, self.hw
        limits = {k: False for k in LIMIT_KEYS}
        for k, pin in h.limit_pins.items():
            limits[k] = bool(G.input(pin))
        return Inputs(t=time.monotonic() - self._t0,
                      x=self._read_position("bridge"), y=self._read_position("trolley"),
                      h=self._read_position("hoist"), load_kg=self._read_load(),
                      estop=bool(G.input(h.estop_pin)), limits=limits,
                      wind_mps=self.wind_reader() if self.wind_reader else 0.0, sway=None)

    def write(self, out: Outputs) -> None:
        G, h = self.GPIO, self.hw
        for a in AXES:
            G.output(h.brake_pins[a], bool(out.brake_release[a]))
        G.output(h.horn_pin, bool(out.horn))
        for colour, pin in h.lamp_pins.items():
            G.output(pin, colour == out.lamp)
        self._wd = not self._wd
        G.output(h.watchdog_pin, self._wd)
        for a in AXES:
            v = out.vel[a] * h.direction[a]
            freq = min(abs(v) / self.cfg.axis(a).max_speed, 1.0) * h.max_freq_hz[a]
            word = h.cw_stop if abs(v) < 1e-4 else (h.cw_forward if v > 0 else h.cw_reverse)
            self._mb(self.mb.write_register, h.reg_freq_ref, int(freq * 100), slave=h.slave_ids[a])
            self._mb(self.mb.write_register, h.reg_control, word, slave=h.slave_ids[a])

    def close(self) -> None:
        try:
            for pin in [*self.hw.brake_pins.values(), self.hw.horn_pin]:
                self.GPIO.output(pin, False)
            self.mb.close()
        finally:
            self.GPIO.cleanup()
