# code-sc16is752_test.py
# Bring-up test for the pump interface on the STEMMA QT I2C bus:
#   - SC16IS752 (CJMCU-752): chip detect, UART loopback, PSD/4 status on
#     the pump channel, a listen on the external channel
#   - Adafruit I2C 8-ch solenoid driver (MCP23017): detect, init all-off,
#     and (optionally) a click test that also checks for an MCP23017 reset
#     on solenoid inrush
#
# Standalone: does NOT read config.json -- edit the settings below.
# Needs lib/axion_sc16is752.py, lib/axion_solenoid.py and lib/axion_dt.py.
# Run from the REPL:  exec(open("/code-sc16is752_test.py").read())
# or copy to the board as code.py.
#
# The pump only gets status queries (Q, ?, &). Solenoids move only if
# PULSE_SOLENOIDS = True.

import sys
import time
import board
import busio

# allow re-running with exec() in the same REPL session: drop cached
# driver modules (so edited copies load) and release the previous bus
for _m in ("axion_sc16is752", "axion_solenoid", "axion_dt"):
    sys.modules.pop(_m, None)
try:
    sol.deinit()
except Exception:
    pass
try:
    i2c.deinit()
except Exception:
    pass

from axion_sc16is752 import SC16IS752
from axion_solenoid import SolenoidBank
from axion_dt import DTDevice, PSD4_ERRORS, DTError

# ---- SC16IS752 ----
UART_ADDRESS = 0x48       # 7-bit I2C address (A0 = A1 = VDD)
CRYSTAL_HZ = 1843200
BAUD = 9600
PUMP_CH = 1               # 0 = A, 1 = B
EXT_CH = 0
EXT_QUERY = False         # True: send "/1Q" to the external system

# ---- solenoid driver ----
SOL_ADDRESS = 0x20        # 0x20 + A0/A1/A2 jumpers
SOLENOIDS = {             # name: channel (0-7 on the driver board)
    "sol1_24v": 4,
    "sol2_24v": 5,
    "sol3_12v": 0,
    "sol4_12v": 1,
}
PULSE_SOLENOIDS = True    # True: click each solenoid in turn
PULSE_ON_S = 1.5
PULSE_OFF_S = 1.5


def scan(i2c):
    while not i2c.try_lock():
        pass
    try:
        return i2c.scan()
    finally:
        i2c.unlock()


def raw_exchange(uart, msg, wait=0.3):
    """Send msg, return every byte that arrives within `wait` s."""
    uart.read()
    uart.write(msg)
    got = b""
    t0 = time.monotonic()
    while time.monotonic() - t0 < wait:
        got += uart.read()
    return got


def show_reply(label, raw):
    if not raw:
        print("  %-10s no reply" % label)
        return
    print("  %-10s %r" % (label, raw))
    i = raw.find(b"/0")
    if i >= 0 and len(raw) > i + 2:
        st = raw[i + 2]
        err = st & 0x0F
        print("             status 0x%02X: %s, error %d (%s)"
              % (st, "ready" if st & 0x20 else "busy", err,
                 PSD4_ERRORS.get(err, "none" if err == 0 else "?")))
    else:
        print("             (no '/0' frame: wrong baud/crystal, TX/RX "
              "swapped, or missing RS232 level shifter?)")


print("=" * 50)
print("Pump interface bring-up test")
print("=" * 50)

i2c = busio.I2C(board.SCL, board.SDA, frequency=400000)
found = scan(i2c)
print("I2C devices: %s" % (", ".join("0x%02X" % a for a in found) or "none"))

uart_ok = UART_ADDRESS in found
sol_ok = SOL_ADDRESS in found
if not uart_ok:
    cands = [a for a in found if 0x48 <= a <= 0x57]
    print("!! no SC16IS752 at 0x%02X. SC16IS7xx-range addresses seen: %s"
          % (UART_ADDRESS, ", ".join("0x%02X" % a for a in cands) or "none"))
if not sol_ok:
    cands = [a for a in found if 0x20 <= a <= 0x27]
    print("!! no solenoid driver at 0x%02X. MCP23017-range addresses seen: %s"
          % (SOL_ADDRESS, ", ".join("0x%02X" % a for a in cands) or "none"))
if not (uart_ok or sol_ok):
    raise SystemExit

# ---- solenoid driver first, so every coil is held off during the rest ----
sol = None
if sol_ok:
    print("\nSolenoid driver at 0x%02X:" % SOL_ADDRESS)
    sol = SolenoidBank(i2c, address=SOL_ADDRESS, names=SOLENOIDS,
                       health_interval_s=None)
    print("  port A outputs configured, all off: %r" % sol)

# ---- SC16IS752 ----
if uart_ok:
    chip = SC16IS752(i2c, address=UART_ADDRESS, crystal_hz=CRYSTAL_HZ)
    print("\nSC16IS752 OK at 0x%02X (scratch-pad test passed)" % UART_ADDRESS)

    pump_u = chip.channel(PUMP_CH, baud=BAUD)
    ext_u = chip.channel(EXT_CH, baud=BAUD)
    for ch, u in ((PUMP_CH, pump_u), (EXT_CH, ext_u)):
        print("Channel %s loopback: %s (divisor -> %.0f baud)"
              % ("AB"[ch], "OK" if u.loopback_test() else "FAIL", u.baud))

    print("\nPump on channel %s:" % "AB"[PUMP_CH])
    show_reply("Q", raw_exchange(pump_u, b"/1Q\r"))
    show_reply("?", raw_exchange(pump_u, b"/1?\r"))
    show_reply("&", raw_exchange(pump_u, b"/1&\r"))
    pump = DTDevice(pump_u, "1", name="pump", errors=PSD4_ERRORS)
    try:
        r = pump.send("Q", execute=False)
        print("  parsed:    %r" % r)
    except DTError as e:
        print("  parsed:    %s (pump answers; error is from earlier state)"
              % e)
    except RuntimeError as e:
        print("  parsed:    %s" % e)
    if pump_u.errors:
        print("  !! %d UART line errors (framing/parity/overrun): "
              "check baud and crystal" % pump_u.errors)

    print("\nExternal system on channel %s:" % "AB"[EXT_CH])
    if EXT_QUERY:
        show_reply("Q", raw_exchange(ext_u, b"/1Q\r", 1.0))
    else:
        print("  listening 1 s (EXT_QUERY = False, nothing sent)")
        got = b""
        t0 = time.monotonic()
        while time.monotonic() - t0 < 1.0:
            got += ext_u.read()
        print("  received: %r" % got if got else "  received nothing")

# ---- solenoid click test ----
if sol is not None and PULSE_SOLENOIDS:
    print("\nSolenoid click test (%.1f s on / %.1f s off):"
          % (PULSE_ON_S, PULSE_OFF_S))
    try:
        for name in SOLENOIDS:
            sol.on(name)
            time.sleep(0.05)              # past the inrush peak
            # an MCP23017 that browned out on inrush comes back with port A
            # as inputs (coil silently off); check() detects and re-applies
            ok = sol.check()
            print("  %-10s on   %s" % (name, "ok" if ok else
                  "!! MCP23017 RESET on inrush -- check supply/decoupling"))
            time.sleep(max(0.0, PULSE_ON_S - 0.05))
            sol.off(name)
            time.sleep(PULSE_OFF_S)
    finally:
        sol.all_off()                     # never leave a coil on (Ctrl-C)
    print("  all off. MCP23017 resets detected: %d" % sol.resets_detected)
elif sol is not None:
    print("\nSolenoid click test skipped (PULSE_SOLENOIDS = False)")

print("\nDone.")
