# code-thermistor_test.py
# TEST 7: board thermistor -- streams the temperature from the 10k NTC
# under the TMC2209 (Axion V1.1, XIAO pin D3) over the USB serial console.
#
# Uses the axion motor library: MotorDriver() loads config.json, picks the
# board profile and creates the Thermistor from the "thermistor" section,
# so the wiring / r_fixed / r25 / beta settings tested here are exactly
# the ones the main firmware uses.
#
# The driver is left DISABLED (outputs off), so nothing moves. Warm the
# board with a finger or a hot-air tool to watch the reading change.
#
# Needs a board whose D3 is an ADC pin -- only the XIAO RP2040 routes D3
# to an analog input. On RP2350 / ESP32-C6 the test reports that the
# thermistor is unavailable and exits.
#
# Output: one CSV line per sample, easy to log or plot (Mu / Thonny
# plotters pick up the tuple form when PLOTTER_MODE = True):
#   t_s,raw,volts,ohms,temp_c,min_c,max_c
#
# Run from the REPL:  exec(open("/code-thermistor_test.py").read())
# or copy to the board as code.py. Type q + Enter to stop.

import sys
import time
import supervisor

from axion_motor_driver import MotorDriver

INTERVAL_S = 0.5          # time between samples
PLOTTER_MODE = False      # True: print "(temp_c,)" tuples for Mu/Thonny plot
VREF = 3.3                # ADC reference, volts


def readline_nonblocking(buf):
    """Accumulate a line from USB serial without blocking. Returns the
    completed line (str) or None."""
    while supervisor.runtime.serial_bytes_available:
        ch = sys.stdin.read(1)
        if ch in ("\n", "\r"):
            line = "".join(buf)
            buf.clear()
            if line:
                return line
        else:
            buf.append(ch)
    return None


def ntc_ohms(raw, therm):
    """NTC resistance from a raw 16-bit ADC reading, same divider maths
    as Thermistor.read_c(). None at the rails."""
    if raw <= 0 or raw >= 65535:
        return None
    ratio = raw / 65535.0
    if therm.wiring == "ntc_to_gnd":
        return therm.r_fixed * ratio / (1.0 - ratio)
    return therm.r_fixed * (1.0 - ratio) / ratio


def fmt(v, spec):
    return "--" if v is None else spec % v


print("=" * 60)
print("TEST 7: board thermistor -- temperature stream")
print("=" * 60)

drv = MotorDriver()
therm = drv.thermistor

if therm is None:
    print("!! No thermistor on this board (board: %s)." % drv.board.name)
    print("   Needs Axion V1.1 on a XIAO RP2040 (D3 = ADC), and")
    print("   \"thermistor\": {\"enabled\": true} in config.json.")
else:
    tcfg = drv.config.thermistor
    print("Board........: %s, thermistor on %s"
          % (drv.board.name, drv.board.pin_name("thermistor")))
    print("Wiring.......: %s, r_fixed %d ohm, r25 %d ohm, beta %d"
          % (therm.wiring, int(therm.r_fixed), int(therm.r25), int(therm.beta)))
    print("Limit........: %s" % ("%d C" % tcfg["limit_c"]
                                 if tcfg["limit_c"] else "report only"))
    print("Interval.....: %.2f s   (type q + Enter to stop)" % INTERVAL_S)
    print()
    if not PLOTTER_MODE:
        print("t_s,raw,volts,ohms,temp_c,min_c,max_c")

    buf = []
    t_start = time.monotonic()
    t_next = t_start
    t_min = t_max = None
    n = n_bad = 0
    try:
        while True:
            drv.update()               # keeps LED + over-temp check alive
            line = readline_nonblocking(buf)
            if line is not None and line.strip().lower() == "q":
                break

            now = time.monotonic()
            if now < t_next:
                continue
            t_next += INTERVAL_S

            raw = therm.read_raw()
            temp = therm.read_c()
            n += 1
            if temp is None:
                n_bad += 1
            else:
                t_min = temp if t_min is None else min(t_min, temp)
                t_max = temp if t_max is None else max(t_max, temp)

            if PLOTTER_MODE:
                if temp is not None:
                    print("(%.2f,)" % temp)
                continue

            print("%.2f,%d,%.4f,%s,%s,%s,%s" % (
                now - t_start, raw, raw * VREF / 65535.0,
                fmt(ntc_ohms(raw, therm), "%.0f"),
                fmt(temp, "%.2f"), fmt(t_min, "%.2f"), fmt(t_max, "%.2f")))
            if temp is None and n_bad == 1:
                print("# reading at a rail -- thermistor open or shorted?")
    except KeyboardInterrupt:
        pass

    print()
    print("Test 7 done: %d samples, %d invalid, min %s C, max %s C"
          % (n, n_bad, fmt(t_min, "%.2f"), fmt(t_max, "%.2f")))
    if drv.state == drv.ERROR:
        print("!! driver error: %s" % drv.error_msg)
