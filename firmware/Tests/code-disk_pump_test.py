# code.py - Lee SPM + reversing manifold bring-up test (Axion, STEMMA QT)
#
# Uses your real config.json and axion_modules.load_modules(), so it tests
# the same factories and bus speed the runner uses. Only the "lee_pump" and
# "solenoids" modules are loaded; everything else is left alone.
#
# Needs in /lib: axion_lee_pump.py, axion_solenoid.py, axion_config.py,
#                axion_modules.py (with the _make_lee_pump factory added)
#
# Wiring: SPM pin 1 -> 5 V rail (NOT QT 3V3), pin 2 SDA, pin 3 SCL,
#         pin 4 GND, pin 5 -> GND (stops a floating analog input driving
#         the pump between power-up and boot).
#
# STAGE 3 NEEDS: the manifold's system port capped (or on a small closed
# volume). It runs each valve state for <=2 s at low power from ambient and
# reports which state gives pressure and which gives vacuum. The PID stages
# only run if that matches "valves_on_for" in config.json.

import time
import board
import busio
from axion_config import Config
from axion_modules import load_modules
import axion_lee_pump as lee

PRESSURE_TARGET = 50.0       # mbar, stage 4
PROBE_MW = 200               # stage 3 open-loop probe power
VACUUM_TARGET = -50.0        # mbar, stage 5
HOLD_S = 10

cfg = Config()
for name, sec in cfg.modules.items():
    if name not in ("lee_pump", "solenoids"):
        sec["enabled"] = False

i2c = busio.I2C(board.SCL, board.SDA, frequency=cfg.i2c_frequency)


class _Drv:                  # just enough MotorDriver for the factories
    modules = {}

    def is_moving(self):
        return False


drv = _Drv()


def stage(t):
    print("\n=== %s ===" % t)


def hold(ps, seconds, label):
    t0 = time.monotonic()
    lo, hi = 1e9, -1e9
    while time.monotonic() - t0 < seconds:
        ps.update()
        drv.modules["solenoids"].update()
        if ps.fault:
            raise lee.LeePumpError(ps.fault)
        p = ps.last_pressure
        if p is not None:
            lo, hi = min(lo, p), max(hi, p)
            print("%s t=%5.1fs  P=%7.2f mbar  drive=%6.1f mW" % (
                label, time.monotonic() - t0, p, ps.pump.drive_power))
        time.sleep(0.25)
    return lo, hi


ps = None
try:
    stage("1. bus + modules (I2C at %d Hz)" % cfg.i2c_frequency)
    while not i2c.try_lock():
        pass
    found = i2c.scan()
    i2c.unlock()
    print("devices:", [hex(a) for a in found])
    problems = []
    for name in ("lee_pump", "solenoids"):
        sec = cfg.modules.get(name)
        if sec is None:
            problems.append("config.json has no i2c.modules.%s section" % name)
        elif not sec.get("enabled"):
            problems.append("i2c.modules.%s is not enabled" % name)
    spm_addr = cfg.module("lee_pump").get("address", 37)
    if spm_addr not in found:
        problems.append("nothing answers at 0x%02X: check SPM pin 1 has 3.5-5.5 V "
                        "(status LED on?), pin 2 = SDA / pin 3 = SCL, then "
                        "power-cycle the SPM with this board running "
                        "(I2C/UART auto-detect happens at SPM power-up)" % spm_addr)
    sol_addr = cfg.module("solenoids").get("address", 32)
    if sol_addr not in found:
        problems.append("solenoid board not found at 0x%02X" % sol_addr)
    if problems:
        raise RuntimeError("\n  - " + "\n  - ".join(problems))
    drv.modules = load_modules(i2c, cfg, drv)
    ps = drv.modules.get("lee_pump")
    if ps is None or "solenoids" not in drv.modules:
        raise RuntimeError("a module failed to load - see the WARNING lines above")
    print("info:", ps.pump.info(), " valves:", ps.valves)
    print("directions:", ps.dirs)

    stage("2. sensor zero (pump off, valves off)")
    ps.release()
    z = [ps.pressure for _ in range(10)]
    print("idle %.2f mbar (min %.2f max %.2f)" % (sum(z) / 10, min(z), max(z)))
    if abs(sum(z) / 10) > 10:
        raise RuntimeError("idle reading is not near 0 - the capped volume is "
                           "still pressurized from a previous run. Uncap the "
                           "system port to vent it, re-cap, and rerun")

    stage("3. valve polarity (open loop %d mW, from ambient)" % PROBE_MW)
    sol = drv.modules["solenoids"]
    zero = sum(z) / 10
    BAND = 150.0
    result = {}
    for energized in (False, True):
        # wait for the capped volume to leak back to ambient
        t0 = time.monotonic()
        while abs(ps.pressure - zero) > 10:
            if time.monotonic() - t0 > 30:
                raise RuntimeError("volume still at %.1f mbar after 30 s - "
                                   "briefly uncap the system port to vent it, "
                                   "re-cap, and rerun" % ps.pressure)
            time.sleep(0.25)
        if energized:
            sol.switch(on=ps.valves, off=[])
        else:
            sol.switch(on=[], off=ps.valves)
        time.sleep(ps.settle_s)
        p0 = ps.pressure
        ps.pump.power_mode(PROBE_MW)
        ps.pump.enable()
        p = p0
        t0 = time.monotonic()
        try:
            while time.monotonic() - t0 < 2.0 and abs(p - p0) < 60:
                p = ps.pressure
                if abs(p) > BAND:
                    raise RuntimeError("%.1f mbar outside +/-%.0f" % (p, BAND))
                time.sleep(0.05)
        finally:
            ps.pump.disable()
            sol.switch(on=[], off=ps.valves)
        d = p - p0
        kind = "pressure" if d > 10 else "vacuum" if d < -10 else "none"
        result[energized] = kind
        print("valves %-3s: %.1f -> %.1f mbar (%+.1f) => %s" % (
            "ON" if energized else "OFF", p0, p, d, kind.upper()))
    ps.direction = None    # valves moved behind PumpSystem's back: force
                           # the next run()/release() to rewrite them

    off_k, on_k = result[False], result[True]
    if {off_k, on_k} == {"pressure", "vacuum"}:
        print("-> sensor sees the system in BOTH states. Set "
              "\"valves_on_for\": \"%s\" in config.json (currently \"%s\")."
              % (on_k, ps.valves_on_for))
        polarity_ok = (on_k == ps.valves_on_for)
    elif off_k == on_k:
        print("-> both states gave %s: the valves are not switching the flow "
              "(check 12 V supply / channel mapping) or the sensor is not on "
              "the system port." % off_k.upper())
        polarity_ok = False
    else:
        print("-> one state shows no change: the sensor does not see the "
              "system in that state; that direction must use "
              "\"control\": \"power\".")
        polarity_ok = False

    if not polarity_ok:
        stage("4. PID skipped - fix config.json as above, then rerun")
    else:
        stage("4. pressure PID -> %.0f mbar for %ds" % (PRESSURE_TARGET, HOLD_S))
        ps.run(lee.PRESSURE, PRESSURE_TARGET)
        hold(ps, HOLD_S, "P ")
        ps.release()
        time.sleep(1)
        stage("5. vacuum PID -> %.0f mbar for %ds" % (VACUUM_TARGET, HOLD_S))
        ps.run(lee.VACUUM, VACUUM_TARGET)
        hold(ps, HOLD_S, "V ")
        ps.release()

    stage("PASS")

except KeyboardInterrupt:
    print("\nstopped by user")
except Exception as e:
    print("\nFAIL:", e)
finally:
    if ps is not None:
        try:
            ps.release()
            print("pump off, valves released")
        except Exception as e:
            print("WARNING: cleanup failed:", e)
