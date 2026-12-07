# SPDX-License-Identifier: MIT
"""
axion_lee_pump.py - CircuitPython driver for The Lee Company piezoelectric
disc pumps (Smart Pump Module "SPM" and General Purpose "GP" drive board).

Protocol reference: Lee TG003 "PCB Serial Communications Guide".
Both drivers share one register map; only the transport differs:

  * SPM   - I2C (default addr 0x25, clock stretching) or 3.3 V UART
  * GP    - 3.3 V UART only (115200 8N1)

Usage (SPM on the STEMMA QT bus):

    import board
    from axion_lee_pump import LeePumpI2C
    pump = LeePumpI2C(board.I2C())
    pump.lock_protocol_i2c()          # once, then power-cycle (see notes)
    pump.pressure_mode(150.0)         # PID to 150 mbar on built-in sensor
    pump.enable()
    print(pump.pressure)

Usage (GP board or SPM over UART, e.g. PIO UART on the screw terminal):

    import board, adafruit_pio_uart
    from axion_lee_pump import LeePumpUART
    uart = adafruit_pio_uart.UART(board.D2, board.D3, baudrate=115200)
    pump = LeePumpUART(uart)
    pump.power_mode(600)              # open-loop 600 mW
    pump.enable()
"""

import struct
import time

# --------------------------------------------------------------------------
# Register map (TG003 section 6).  Value: (id, type)  'h' = int16, 'f' = float
# --------------------------------------------------------------------------
PUMP_ENABLE = 0
POWER_LIMIT = 1
STREAM_MODE = 2
DRIVE_VOLTAGE = 3
DRIVE_CURRENT = 4
DRIVE_POWER = 5
DRIVE_FREQ = 6
ANALOG_A = 7
ANALOG_B = 8
ANALOG_C = 9
CONTROL_MODE = 10
MANUAL_SOURCE = 11
PID_SETPOINT_SOURCE = 12
PID_INPUT_SOURCE = 13
PID_P = 14
PID_I = 15
PID_I_LIMIT = 16
PID_D = 17
BANG_INPUT_SOURCE = 18
BANG_LOWER_THRESH = 19
BANG_UPPER_THRESH = 20
BANG_LOWER_POWER = 21
BANG_UPPER_POWER = 22
SET_VALUE = 23
STORE_SETTINGS = 30
ERROR_CODE = 31
FLOW = 32
RESET_PID_ON_ENABLE = 33
FREQ_TRACKING = 34
MANUAL_FREQ = 35
FW_MAJOR = 36
DEVICE_TYPE = 37
FW_MINOR = 38
DIGITAL_PRESSURE = 39
PRESSURE_OFFSET = 40
I2C_ADDRESS = 42
PROTOCOL_SELECT = 43
STATUS_LED = 57
PRESSURE_UNIT = 58
FLOW_UNIT = 59

_FLOAT_REGS = {3, 4, 5, 7, 8, 9, 14, 15, 16, 17, 19, 20, 21, 22, 23,
               24, 25, 26, 27, 28, 29, 32, 39, 40, 41}

# Control modes (reg 10)
MODE_MANUAL = 0
MODE_PID = 1
MODE_BANG_BANG = 2

# Sources (regs 11/12/13/18)
SRC_SET_VALUE = 0
SRC_ANALOG_A = 1
SRC_ANALOG_B = 2
SRC_ANALOG_C = 3
SRC_EXT_FLOW = 4
SRC_DIGITAL_PRESSURE = 5

# Protocol select (reg 43, SPM fw >= 5.6)
PROTO_AUTO = 1849
PROTO_UART_ONLY = 1892
PROTO_I2C_ONLY = 1935

DEVICE_NAMES = {1: "Fast Response (obsolete)", 2: "GP drive board", 3: "Smart Pump Module"}
ERRORS = {0: "none", 1: "short circuit", 2: "over frequency", 3: "under frequency"}


def _is_float(reg):
    return reg in _FLOAT_REGS


class LeePumpError(RuntimeError):
    # RuntimeError so axion_modules.load_modules() catches it at boot
    pass


# --------------------------------------------------------------------------
# Shared high-level API - subclasses implement read() / write()
# --------------------------------------------------------------------------
class _LeePumpBase:
    MAX_POWER_MW = 1400

    def read(self, reg):
        raise NotImplementedError

    def write(self, reg, value):
        raise NotImplementedError

    # ---- on / off ----
    def enable(self):
        self.write(PUMP_ENABLE, 1)

    def disable(self):
        self.write(PUMP_ENABLE, 0)

    @property
    def enabled(self):
        return bool(self.read(PUMP_ENABLE))

    # ---- control modes ----
    def power_mode(self, milliwatts):
        """Open-loop: drive the pump at a fixed power (mW)."""
        mw = max(0, min(self.MAX_POWER_MW, milliwatts))
        self.write(MANUAL_SOURCE, SRC_SET_VALUE)
        self.write(CONTROL_MODE, MODE_MANUAL)
        self.write(SET_VALUE, float(mw))

    def pressure_mode(self, setpoint, kp=None, ki=None, power_limit=None):
        """Closed-loop PID on the SPM's on-board pressure sensor.
        setpoint is in the unit selected by reg 58 (mbar by default, gauge)."""
        if power_limit is not None:
            self.write(POWER_LIMIT, int(max(0, min(self.MAX_POWER_MW, power_limit))))
        if kp is not None:
            self.write(PID_P, float(kp))
        if ki is not None:
            self.write(PID_I, float(ki))
        self.write(PID_INPUT_SOURCE, SRC_DIGITAL_PRESSURE)
        self.write(PID_SETPOINT_SOURCE, SRC_SET_VALUE)
        self.write(CONTROL_MODE, MODE_PID)
        self.write(SET_VALUE, float(setpoint))

    @property
    def set_value(self):
        return self.read(SET_VALUE)

    @set_value.setter
    def set_value(self, value):
        """Change the setpoint (mW in power_mode, pressure in pressure_mode)."""
        self.write(SET_VALUE, float(value))

    # ---- telemetry ----
    @property
    def pressure(self):
        return self.read(DIGITAL_PRESSURE)

    @property
    def drive_power(self):
        return self.read(DRIVE_POWER)

    @property
    def drive_voltage(self):
        return self.read(DRIVE_VOLTAGE)

    @property
    def drive_current(self):
        return self.read(DRIVE_CURRENT)

    @property
    def drive_frequency(self):
        return self.read(DRIVE_FREQ)

    @property
    def error(self):
        code = self.read(ERROR_CODE)
        return code, ERRORS.get(code, "unknown")

    def info(self):
        dev = self.read(DEVICE_TYPE)
        return {
            "device": DEVICE_NAMES.get(dev, dev),
            "firmware": "%d.%d" % (self.read(FW_MAJOR), self.read(FW_MINOR)),
        }

    # ---- persistence / config ----
    def store_settings(self):
        """Save current registers to the driver's flash (takes ~1 s)."""
        self.write(STORE_SETTINGS, 1)
        time.sleep(1.2)

    def lock_protocol_i2c(self):
        """Disable SPM I2C/UART auto-detect. Takes effect after power cycle.
        Requires SPM firmware >= 5.6."""
        self.write(PROTOCOL_SELECT, PROTO_I2C_ONLY)
        self.store_settings()

    def lock_protocol_uart(self):
        self.write(PROTOCOL_SELECT, PROTO_UART_ONLY)
        self.store_settings()


# --------------------------------------------------------------------------
# I2C transport (SPM only)
# --------------------------------------------------------------------------
class LeePumpI2C(_LeePumpBase):
    DEFAULT_ADDRESS = 0x25

    def __init__(self, i2c, address=DEFAULT_ADDRESS, verify=True):
        self._i2c = i2c
        self.address = address
        if verify:
            dev = self.read(DEVICE_TYPE)
            if dev != 3:
                raise LeePumpError("0x%02X is not a Lee SPM (device type %r)" % (address, dev))

    def _lock(self):
        t0 = time.monotonic()
        while not self._i2c.try_lock():
            if time.monotonic() - t0 > 0.5:
                raise LeePumpError("I2C bus busy")

    def read(self, reg):
        fmt = "<f" if _is_float(reg) else "<h"
        buf = bytearray(struct.calcsize(fmt))
        self._lock()
        try:
            # MSB set = read; repeated start between select and read
            self._i2c.writeto_then_readfrom(self.address, bytes([0x80 | reg]), buf)
        finally:
            self._i2c.unlock()
        return struct.unpack(fmt, buf)[0]

    def write(self, reg, value):
        if _is_float(reg):
            payload = struct.pack("<f", float(value))
        else:
            payload = struct.pack("<h", int(value))
        self._lock()
        try:
            self._i2c.writeto(self.address, bytes([reg & 0x7F]) + payload)
        finally:
            self._i2c.unlock()


# --------------------------------------------------------------------------
# UART transport (GP board, or SPM in UART mode)
# Accepts any object with write(bytes), read(n) and in_waiting -
# busio.UART, adafruit_pio_uart.UART, or a TTL SC16IS75x channel wrapper.
# --------------------------------------------------------------------------
class LeePumpUART(_LeePumpBase):
    def __init__(self, uart, timeout=0.1, retries=2, verify=True):
        self._uart = uart
        self.timeout = timeout
        self.retries = retries
        self._rx = bytearray()
        if verify:
            dev = self.read(DEVICE_TYPE)
            if dev not in DEVICE_NAMES:
                raise LeePumpError("unexpected device type %r" % (dev,))

    @staticmethod
    def _fmt(reg, value):
        if not _is_float(reg):
            return str(int(value))
        # TG003: no scientific notation -> fixed point, trimmed
        s = "%.6f" % float(value)
        s = s.rstrip("0").rstrip(".")
        return s if s not in ("", "-0") else "0"

    def _flush(self):
        while self._uart.in_waiting:
            self._uart.read(self._uart.in_waiting)
        self._rx = bytearray()

    def _readline(self, deadline):
        while True:
            i = self._rx.find(b"\n")          # check buffered data first
            if i >= 0:
                line = bytes(self._rx[:i]).strip()
                self._rx = self._rx[i + 1:]
                return line.decode("ascii", "replace")
            if time.monotonic() >= deadline:
                return None
            n = self._uart.in_waiting
            if n:
                self._rx += self._uart.read(n)

    def _transact(self, cmd, expect_prefix):
        for _ in range(self.retries + 1):
            self._flush()
            self._uart.write((cmd + "\n").encode("ascii"))
            deadline = time.monotonic() + self.timeout
            while True:
                line = self._readline(deadline)
                if line is None:
                    break                      # timed out -> retry
                if line.startswith("#S"):
                    continue                   # stream frame interleaved; skip
                if line.startswith(expect_prefix):
                    return line
        raise LeePumpError("no response to %r" % cmd)

    def read(self, reg):
        prefix = "#R%d" % reg
        line = self._transact(prefix, prefix + ",")
        val = line.split(",", 1)[1]
        return float(val) if _is_float(reg) else int(float(val))

    def write(self, reg, value):
        cmd = "#W%d,%s" % (reg, self._fmt(reg, value))
        # Driver echoes the command on success, silent on failure
        self._transact(cmd, "#W%d," % reg)

    @staticmethod
    def parse_stream(line):
        """Parse a '#S...' stream frame (reg 2 = 1). Returns dict or None
        if the checksum fails."""
        if not line.startswith("#S"):
            return None
        body, _, chk = line.rpartition(",")
        if sum((body + ",").encode("ascii")) % 256 != int(chk):
            return None
        f = body[2:].split(",")
        return {
            "enabled": int(f[0]), "voltage": float(f[1]), "current": float(f[2]),
            "frequency": int(float(f[3])), "pressure": float(f[5]),
            "ana3": float(f[6]), "flow": float(f[7]),
        }


# --------------------------------------------------------------------------
# PumpSystem - SPM + reversing manifold (2 solenoids: off = pressure,
# on = vacuum) + software pressure limit. This is what the lee_pump module
# factory returns; sequences should switch direction only through run().
# --------------------------------------------------------------------------
PRESSURE = "pressure"
VACUUM = "vacuum"

_DIR_DEFAULTS = {
    PRESSURE: {"control": "pid", "pid_p": 5.0, "pid_i": 10.0, "limit": 150.0},
    VACUUM: {"control": "pid", "pid_p": -5.0, "pid_i": -10.0, "limit": -150.0},
}


class PumpSystem:
    """
    cfg (the config.json "lee_pump" section):
      power_limit_mw  drive power cap, written to the SPM at boot (RAM only)
      valves          solenoid names (from the "solenoids" module) that
                      switch the manifold
      valves_on_for   "vacuum" (default) or "pressure": which direction the
                      ENERGIZED valves give. Measure it with the test script.
      wrong_way_mbar  fault if the reading moves this far the wrong way
                      (pressure falling / vacuum rising) after run()
      settle_s        wait after switching valves before re-enabling
      vent_s          wait with pump off before switching valves
      poll_ms         pressure-limit check interval in update()
      pressure/vacuum per-direction:
          control  "pid"   = closed loop on the SPM sensor (value = pressure)
                   "power" = open loop (value = mW)
          pid_p / pid_i    gains (vacuum gains must be NEGATIVE)
          limit            safe band, checked in BOTH directions: fault +
                           pump off if the reading goes above pressure.limit
                           or below vacuum.limit
    solenoids: callable returning the SolenoidBank (looked up lazily because
               modules load alphabetically: lee_pump before solenoids).
    """

    MAX_BUS_ERRORS = 5

    def __init__(self, pump, cfg, solenoids):
        self.pump = pump
        self.cfg = cfg
        self._get_sol = solenoids
        self.valves = list(cfg.get("valves", []))
        self.settle_s = float(cfg.get("settle_s", 0.05))
        self.vent_s = float(cfg.get("vent_s", 0.5))
        self.poll_s = cfg.get("poll_ms", 100) / 1000
        self.valves_on_for = cfg.get("valves_on_for", VACUUM)
        if self.valves_on_for not in (PRESSURE, VACUUM):
            raise ValueError('lee_pump.valves_on_for must be "pressure" or "vacuum"')
        self.wrong_way = float(cfg.get("wrong_way_mbar", 30.0))
        self._p_start = None
        self.dirs = {}
        for d, dflt in _DIR_DEFAULTS.items():
            sec = dict(dflt)
            sec.update(cfg.get(d) or {})
            if sec["control"] not in ("pid", "power"):
                raise ValueError("lee_pump.%s.control must be pid or power" % d)
            self.dirs[d] = sec
        if self.dirs[PRESSURE]["limit"] <= 0 or self.dirs[VACUUM]["limit"] >= 0:
            raise ValueError("lee_pump: pressure.limit must be > 0 and vacuum.limit < 0")
        if self.dirs[VACUUM]["control"] == "pid" and self.dirs[VACUUM]["pid_p"] > 0:
            print("WARNING: lee_pump vacuum pid_p > 0 - PID will not pull vacuum")

        self.direction = None        # unknown until valves are first written
        self.running = False
        self.value = 0.0
        self.fault = None
        self.last_pressure = None
        self.bus_errors = 0
        self._err_run = 0
        self._next_poll = 0.0
        # Waits inside run()/release() go through self.sleep. The runner
        # replaces it with one that keeps calling the motor driver's
        # update(), so a vent/settle wait never stalls a move in progress.
        self.sleep = time.sleep

        pump.disable()               # SPM powers up ENABLED
        pump.write(POWER_LIMIT, int(cfg.get("power_limit_mw", 1000)))

    # ---- valves ----
    def _solenoids(self):
        sol = self._get_sol()
        if sol is None:
            raise LeePumpError("lee_pump: solenoids module not loaded")
        return sol

    def _set_valves(self, direction):
        sol = self._solenoids()
        if direction == self.valves_on_for:
            sol.switch(on=self.valves, off=[])
        else:
            sol.switch(on=[], off=self.valves)
        self.direction = direction

    # ---- control ----
    def stop(self):
        self.pump.disable()
        self.running = False

    def run(self, direction, value):
        """Switch direction if needed, configure, enable.
        value = target pressure (pid) or mW (power), per config."""
        if direction not in self.dirs:
            raise ValueError("direction must be 'pressure' or 'vacuum'")
        if self.fault:
            raise LeePumpError("lee_pump fault: %s (call clear_fault)" % self.fault)
        d = self.dirs[direction]
        if d["control"] == "pid":
            lim = d["limit"]
            if (direction == PRESSURE and value > lim) or \
               (direction == VACUUM and value < lim):
                raise ValueError("%s setpoint %.1f is beyond limit %.1f"
                                 % (direction, value, lim))
        if direction != self.direction:
            was_running = self.running or self.direction is None
            self.stop()
            if was_running:
                self.sleep(self.vent_s)
            self._set_valves(direction)
            self.sleep(self.settle_s)
        if d["control"] == "pid":
            self.pump.pressure_mode(value, kp=d["pid_p"], ki=d["pid_i"])
        else:
            self.pump.power_mode(value)
        self.value = value
        # wrong-way reference: pressure mode should never pull the reading
        # below the lower of (start, target); vacuum never above the higher
        p0 = self.pump.pressure
        tgt = value if d["control"] == "pid" else 0.0
        self._p_ref = min(p0, tgt) if direction == PRESSURE else max(p0, tgt)
        self._p_start = p0
        self.pump.enable()
        self.running = True

    @property
    def unpowered_direction(self):
        """Direction the manifold gives with the valves de-energized."""
        return PRESSURE if self.valves_on_for == VACUUM else VACUUM

    def release(self):
        """Pump off, valves de-energized (whatever direction that gives)."""
        self.stop()
        off_dir = self.unpowered_direction
        if self.direction != off_dir:
            if self.direction is not None:
                self.sleep(self.vent_s)
            self._set_valves(off_dir)

    def clear_fault(self):
        self.fault = None

    @property
    def pressure(self):
        return self.pump.pressure

    # ---- called every loop by MotorDriver.update_modules() ----
    def update(self):
        now = time.monotonic()
        if now < self._next_poll:
            return
        self._next_poll = now + self.poll_s
        try:
            p = self.pump.pressure
            self.last_pressure = p
            self._err_run = 0
            if not self.running:
                return
            hi = self.dirs[PRESSURE]["limit"]
            lo = self.dirs[VACUUM]["limit"]
            if p > hi or p < lo:
                self._trip("%.1f mbar outside safe band %.0f..%.0f (%s mode)"
                           % (p, lo, hi, self.direction))
                return
            if self._p_start is not None:
                if (self.direction == PRESSURE and p < self._p_ref - self.wrong_way) or \
                   (self.direction == VACUUM and p > self._p_ref + self.wrong_way):
                    self._trip("%s mode moved the reading the WRONG way "
                               "(%.1f -> %.1f) - check valves_on_for / valve "
                               "polarity" % (self.direction, self._p_start, p))
                    return
            code = self.pump.read(ERROR_CODE)
            if code:
                self._trip("SPM error %d (%s)" % (code, ERRORS.get(code, "?")))
        except OSError as e:
            self.bus_errors += 1
            self._err_run += 1
            if self.running and self._err_run >= self.MAX_BUS_ERRORS:
                self._trip("lost I2C contact (%s)" % e)

    def _trip(self, why):
        self.fault = why
        self.running = False
        try:
            self.pump.disable()
        except OSError:
            pass
        print("LEE PUMP FAULT:", why)
