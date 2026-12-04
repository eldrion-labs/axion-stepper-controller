# code-thermal_test.py
# Test 7 -- thermal soak: NEMA 11, 60 RPM continuous, board temperature
# and TMC2209 thermal / fault flags logged every 30 s, with prompts for
# IR-thermometer readings.
#
#   7a  board OFF the motor (on the bench, wired by cable)
#   7b  board mounted on the motor on standoffs, with an air gap
#
# Setup: Axion V1.1 or later (external sense resistors, VREF to GND),
# XIAO RP2040 (thermistor on D3), 24 V motor supply, NEMA 11 free to spin
# with nothing attached. Uses the "NEMA11" profile from config.json, with
# its run current replaced by RUN_A for this test only.
#
# The 75 C thermal derate is switched OFF here so the log shows the true
# thermal behaviour; the 85 C shutdown stays on. Stops early, and disables
# the driver, on: DRV_STATUS ot / otpw / any short (s2ga, s2gb, s2vsa,
# s2vsb), GSTAT drv_err or reset (or a reset the driver already recovered
# from), board temperature above 85 C, a driver ERROR state, or Ctrl-C.
# The driver is always disabled at the end.
#
# Run from the REPL:  exec(open("/code-thermal_test.py").read())
# or copy to the board as code.py.

# ---- test settings: edit these -------------------------------------------
CASE = "7a"               # "7a" = board off motor, "7b" = on standoffs
RUN_A = 0.50              # motor run current, A RMS
MINUTES = 30              # test length
# ---------------------------------------------------------------------------

import time

from axion_config import Config
from axion_motor_driver import MotorDriver, CW

MOTOR = "NEMA11"
SUPPLY_V = 24             # for the log only: not measured
RPM = 60
LOG_EVERY_S = 30
CHECK_EVERY_S = 1.0       # fault checks run more often than the log
BOARD_LIMIT_C = 85.0
IR_MINUTES = (2, 5, 10, 15, 20, 30)
IR_MSG = "IR now: TMC2209, XIAO, motor body, U1"
CASES = {"7a": "board off motor", "7b": "board on standoffs"}

# DRV_STATUS bits
OTPW, OT = 1 << 0, 1 << 1
S2GA, S2GB, S2VSA, S2VSB = 1 << 2, 1 << 3, 1 << 4, 1 << 5
T120, T143, T150 = 1 << 8, 1 << 9, 1 << 10
SHORTS = S2GA | S2GB | S2VSA | S2VSB
# GSTAT bits
G_RESET, G_DRV_ERR, G_UV_CP = 0x01, 0x02, 0x04


def bit(v, mask):
    return 1 if v & mask else 0


def fmt_c(t):
    return "  --  " if t is None else "%6.2f" % t


def stop_reason(ds, gs, temp, drv):
    """First stop condition that applies, or None."""
    if ds & OT:
        return "DRV_STATUS ot (driver overtemperature shutdown)"
    if ds & OTPW:
        return "DRV_STATUS otpw (driver overtemperature pre-warning)"
    if ds & SHORTS:
        return ("short: s2ga=%d s2gb=%d s2vsa=%d s2vsb=%d"
                % (bit(ds, S2GA), bit(ds, S2GB), bit(ds, S2VSA),
                   bit(ds, S2VSB)))
    if gs & G_DRV_ERR:
        return "GSTAT drv_err"
    if gs & G_RESET or drv.driver_resets:
        return "GSTAT reset (driver lost power or restarted)"
    if temp is not None and temp > BOARD_LIMIT_C:
        return "board temperature %.1f C > %.0f C" % (temp, BOARD_LIMIT_C)
    if drv.state == drv.ERROR:
        return "driver error: %s" % drv.error_msg
    return None


if CASE not in CASES:
    raise ValueError("CASE must be one of %s, got %r"
                     % (", ".join(sorted(CASES)), CASE))
duration_s = MINUTES * 60

print("=" * 76)
print("Test %s (%s): %s, %.2f A RMS, %d RPM, %d min, %d V supply"
      % (CASE, CASES[CASE], MOTOR, RUN_A, RPM, MINUTES, SUPPLY_V))
print("=" * 76)

cfg = Config(motor=MOTOR)
cfg.params["run_amps"] = RUN_A           # RAM only; config.json untouched
drv = MotorDriver(cfg, thermal_derate=False)
if not drv.external_sense:
    raise RuntimeError("needs board revision >= 1.1 (external sense) in "
                       "config.json")
if drv.thermistor is None:
    print("WARNING: no board thermistor -- temperature columns will be --")
warn_c = drv.config.thermistor["warn_c"]

print("Check: %d V supply on, motor free to spin. Starting in 3 s "
      "(Ctrl-C to abort)..." % SUPPLY_V)
time.sleep(3)

t_start_c = t_peak_c = None
warn_at_min = None        # when the board first reached warn_c
amps = RUN_A
reason = "completed %d min" % MINUTES
try:
    drv.enable()
    tmc = drv.tmc
    amps = tmc.run_amps
    print("Driver enabled: vsense=%d IRUN=%d (%.3f A) IHOLD=%d (%.3f A); "
          "derating OFF for this test, shutdown at %.0f C"
          % (tmc.vsense, tmc.irun, tmc.run_amps, tmc.ihold, tmc.hold_amps,
             BOARD_LIMIT_C))
    t_start_c = drv.read_temperature()
    t_peak_c = t_start_c
    drv.spin_rpm(RPM, CW)
    print()
    print("   min  board_C   rise  otpw t120 t143 t150 ot  s2ga s2gb "
          "s2vsa s2vsb  CS  GSTAT  derated")

    t0 = time.monotonic()
    next_check = t0
    next_log = t0
    ir_marks = [m for m in IR_MINUTES if m <= MINUTES]
    while True:
        drv.update()
        now = time.monotonic()
        if now < next_check:
            continue
        next_check += CHECK_EVERY_S
        elapsed = now - t0

        temp = drv.read_temperature()
        if temp is not None:
            if t_start_c is None:
                t_start_c = temp
            t_peak_c = temp if t_peak_c is None else max(t_peak_c, temp)
            if warn_c and warn_at_min is None and temp >= warn_c:
                warn_at_min = elapsed / 60.0
        ds = tmc.drv_status()
        gs = tmc.read_reg(tmc.GSTAT)
        why = stop_reason(ds, gs, temp, drv)
        done = elapsed >= duration_s

        if now >= next_log or why or done:
            if now >= next_log:
                next_log += LOG_EVERY_S
            rise = (None if temp is None or t_start_c is None
                    else temp - t_start_c)
            print("%6.1f  %s %s   %d    %d    %d    %d   %d    %d    %d    "
                  "%d     %d   %2d  0x%X     %d"
                  % (elapsed / 60.0, fmt_c(temp), fmt_c(rise),
                     bit(ds, OTPW), bit(ds, T120), bit(ds, T143),
                     bit(ds, T150), bit(ds, OT), bit(ds, S2GA),
                     bit(ds, S2GB), bit(ds, S2VSA), bit(ds, S2VSB),
                     (ds >> 16) & 0x1F, gs, 1 if drv.thermal_derated else 0))
        while ir_marks and elapsed >= ir_marks[0] * 60:
            print(">>> %d min: %s" % (ir_marks.pop(0), IR_MSG))
        if why:
            reason = "STOPPED: " + why
            break
        if done:
            break
except KeyboardInterrupt:
    reason = "STOPPED: Ctrl-C"
except RuntimeError as e:
    reason = "STOPPED: %s" % e
finally:
    drv.disable()
    print("Driver disabled.")

rise = (None if t_start_c is None or t_peak_c is None
        else t_peak_c - t_start_c)
if warn_at_min is not None:
    derate = "derate off, would have triggered at %.1f min (%d C)" % (
        warn_at_min, warn_c)
elif warn_c:
    derate = "derate off, %d C never reached" % warn_c
else:
    derate = "derate off (warn_c = 0)"
print("SUMMARY: case %s, %.3f A RMS, start %s C, peak %s C, rise %s C, "
      "%s, %s" % (CASE, amps, fmt_c(t_start_c).strip(),
                  fmt_c(t_peak_c).strip(), fmt_c(rise).strip(), derate,
                  reason))
