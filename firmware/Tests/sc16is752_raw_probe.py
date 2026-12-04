# sc16is752_raw_probe.py
# Driver-independent check of the SC16IS752: prints the mode registers the
# chip was left in, re-initialises each channel from scratch (9600 8N1,
# no loopback, no IrDA, TX/RX enabled), then sends a test string and
# reports what comes back on that channel's RX pin.
#
# Wire a jumper TX->RX on the channel(s) you want to test. Nothing else
# should be connected to those pins. Copy to the board as code.py.

import time
import board
import busio

ADDRESS = 0x48
CRYSTAL_HZ = 1843200
BAUD = 9600
MSG = b"/1?\r"
BURST_S = 2.0           # then a 0x55 burst on TX for the logic analyzer

# register numbers (datasheet table 10)
RHR = THR = 0x00
IER, FCR, LCR, MCR, LSR = 0x01, 0x02, 0x03, 0x04, 0x05
TXLVL, RXLVL, IOCTRL, EFCR = 0x08, 0x09, 0x0E, 0x0F
DLL, DLH = 0x00, 0x01   # when LCR bit 7 = 1
EFR = 0x02              # when LCR = 0xBF

i2c = busio.I2C(board.SCL, board.SDA, frequency=100000)
while not i2c.try_lock():
    pass


def sub(reg, ch):
    return (reg << 3) | (ch << 1)


def wr(reg, ch, val):
    i2c.writeto(ADDRESS, bytes((sub(reg, ch), val & 0xFF)))


def rd(reg, ch):
    buf = bytearray(1)
    i2c.writeto_then_readfrom(ADDRESS, bytes((sub(reg, ch),)), buf)
    return buf[0]


def dump(ch):
    lcr = rd(LCR, ch)
    mcr, efcr, ioc = rd(MCR, ch), rd(EFCR, ch), rd(IOCTRL, ch)
    print("  as found: LCR=0x%02X MCR=0x%02X EFCR=0x%02X IOCTRL=0x%02X"
          % (lcr, mcr, efcr, ioc))
    flags = []
    if mcr & 0x10:
        flags.append("LOOPBACK ON (TX pin held idle)")
    if mcr & 0x40:
        flags.append("IrDA ON")
    if mcr & 0x80:
        flags.append("clock prescaler /4 ON")
    if efcr & 0x04:
        flags.append("TX DISABLED")
    if efcr & 0x02:
        flags.append("RX DISABLED")
    if efcr & 0x80:
        flags.append("IrDA fast mode")
    if efcr & 0x10:
        flags.append("auto RS-485 RTS")
    print("  " + ("; ".join(flags) if flags else "no odd mode bits set"))


def init(ch):
    div = round(CRYSTAL_HZ / (16 * BAUD))
    wr(LCR, ch, 0x80)                 # divisor latch access
    wr(DLL, ch, div & 0xFF)
    wr(DLH, ch, div >> 8)
    wr(LCR, ch, 0x03)                 # 8N1, latch closed
    wr(MCR, ch, 0x00)                 # no loopback, no IrDA, prescaler /1
    wr(EFCR, ch, 0x00)                # TX+RX enabled, no RS-485/IrDA
    wr(IER, ch, 0x00)
    wr(FCR, ch, 0x07)                 # enable + reset both FIFOs
    time.sleep(0.01)
    while rd(RXLVL, ch):
        rd(RHR, ch)
    rd(LSR, ch)                       # clear stale error flags
    return div


def exchange(ch, msg, wait=0.2):
    for b in msg:
        wr(THR, ch, b)
    got = bytearray()
    errs = 0
    t0 = time.monotonic()
    while time.monotonic() - t0 < wait:
        lsr = rd(LSR, ch)
        if lsr & 0x0E:                # overrun / parity / framing
            errs += 1
        if lsr & 0x10:
            errs += 1                 # break
        while rd(RXLVL, ch):
            got.append(rd(RHR, ch))
    return bytes(got), errs


def burst(ch, seconds):
    t0 = time.monotonic()
    while time.monotonic() - t0 < seconds:
        if rd(TXLVL, ch) > 16:
            for _ in range(16):
                wr(THR, ch, 0x55)
        while rd(RXLVL, ch):
            rd(RHR, ch)


print("=" * 50)
print("SC16IS752 raw register probe")
print("=" * 50)
for ch, name in ((0, "A"), (1, "B")):
    print("\nChannel %s" % name)
    dump(ch)
    div = init(ch)
    print("  re-initialised: divisor %d -> %.0f baud, MCR=0x%02X EFCR=0x%02X"
          % (div, CRYSTAL_HZ / (16 * div), rd(MCR, ch), rd(EFCR, ch)))
    got, errs = exchange(ch, MSG)
    if got == MSG:
        result = "PASS (exact echo)"
    elif got:
        result = "GARBLED"
    else:
        result = "NOTHING RECEIVED"
    print("  sent %r  got %r  line errors %d  -> %s" % (MSG, got, errs, result))
    print("  sending 0x55 for %.0f s on TX%s (scope/analyzer: 104 us bits)"
          % (BURST_S, name))
    burst(ch, BURST_S)

i2c.unlock()
print("\nDone.")
