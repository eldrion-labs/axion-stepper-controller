"""
axion_solenoid.py - Adafruit I2C to 8 Channel Solenoid Driver
(PID 6318, STEMMA QT / Qwiic). Pure busio code: works on every supported
board, no adafruit_bus_device or adafruit_mcp230xx needed.

  sol = SolenoidBank(i2c, names={"inlet": 0, "waste": 1}, max_on_s={"waste": 30})
  sol.on("inlet")
  sol.switch(on=["waste"], off=["inlet"])   # both in one I2C write
  sol.pulse("inlet", 0.150)                 # non-blocking
  while True:
      sol.update()                          # pulses, on-time limits, reset check

Hardware: MCP23017 GPIO expander. Solenoid outputs 0-7 = port A (GPA0-7),
each switching an AO3406 low-side N-MOSFET. Port B (GPB0-7) is broken out
along the board edge and is left at its reset default (inputs).

I2C address (7-bit): 0x20 + A0(1) + A1(2) + A2(4) jumpers -> 0x20-0x27.

Power: ONE V+ terminal feeds every solenoid, 3-24 V DC. Solenoid + goes to
V+, solenoid - goes to the channel output terminal (switched to GND).

Each transaction locks and unlocks the bus, so it shares a busio.I2C
object freely with other drivers (SC16IS752, AS5601, ...).
"""

import time

# MCP23017 registers, IOCON.BANK = 0 (power-on default)
_MCP_IODIRA = 0x00
_MCP_IOCON = 0x0A
_MCP_OLATA = 0x14

_NS_PER_S = 1_000_000_000


class SolenoidBank:
    """Eight low-side solenoid channels on an MCP23017 port A.

    * every change is ONE I2C write of the whole port, so switch() moves
      several valves at the same instant
    * the output latch is cleared before the pins become outputs, so
      nothing clicks on at start-up
    * update() runs non-blocking pulses, per-channel on-time limits, and a
      periodic check that re-applies the state if the MCP23017 has reset
      (e.g. browned out on solenoid inrush -- a reset turns every pin back
      into an input, i.e. silently de-energises everything)
    """

    def __init__(self, i2c, address=0x20, names=None, max_on_s=None,
                 health_interval_s=1.0):
        """
        i2c                busio.I2C, the same object the SC16IS752 uses
        address            0x20-0x27 (A0/A1/A2 jumpers add 1/2/4)
        names              optional {"name": channel}; ints always work too
        max_on_s           optional {channel_or_name: seconds} hard cap on
                           continuous on-time (coils not rated for 100% duty)
        health_interval_s  how often update() checks for a reset; None = off
        """
        if not 0x20 <= address <= 0x27:
            raise ValueError("MCP23017 address must be 0x20-0x27")
        self.i2c = i2c
        self.address = address
        self._b1 = bytearray(1)
        self._b2 = bytearray(2)
        self._names = dict(names) if names else {}
        self._olat = 0                     # commanded state, bit n = channel n
        self._on_since = [None] * 8        # monotonic_ns when energised
        self._pulse_end = [None] * 8       # monotonic_ns deadline
        self._max_on_ns = [None] * 8
        if max_on_s:
            for key, secs in max_on_s.items():
                self._max_on_ns[self._ch(key)] = int(secs * _NS_PER_S)
        self._health_ns = (None if health_interval_s is None
                           else int(health_interval_s * _NS_PER_S))
        self._next_health = 0
        self.resets_detected = 0
        self.timeouts = 0                  # times max_on_s cut a channel off
        self.bus_errors = 0                # I2C errors swallowed by update()
        self.last_error = None
        self._init_chip()

    # ---- raw register access (same pattern as SC16IS752) -----------------
    def _lock(self):
        while not self.i2c.try_lock():
            pass

    def _w(self, reg, val):
        self._b2[0] = reg
        self._b2[1] = val & 0xFF
        self._lock()
        try:
            self.i2c.writeto(self.address, self._b2)
        finally:
            self.i2c.unlock()

    def _r(self, reg):
        self._b1[0] = reg
        self._lock()
        try:
            self.i2c.writeto_then_readfrom(self.address, self._b1, self._b1)
        finally:
            self.i2c.unlock()
        return self._b1[0]

    def _init_chip(self):
        # order matters: latch first, then direction, so nothing pulses on
        self._w(_MCP_IOCON, 0x00)          # BANK=0, sequential addressing
        self._w(_MCP_OLATA, self._olat)
        self._w(_MCP_IODIRA, 0x00)         # port A all outputs

    def _ch(self, ch):
        if isinstance(ch, str):
            try:
                ch = self._names[ch]
            except KeyError:
                raise ValueError("unknown solenoid name: %r" % ch)
        if not 0 <= ch <= 7:
            raise ValueError("solenoid channel must be 0-7, got %r" % ch)
        return ch

    def _apply(self, new_mask):
        new_mask &= 0xFF
        if new_mask == self._olat:
            return
        now = time.monotonic_ns()
        changed = new_mask ^ self._olat
        self._w(_MCP_OLATA, new_mask)      # one transaction, all channels
        self._olat = new_mask
        for n in range(8):
            if changed & (1 << n):
                if new_mask & (1 << n):
                    self._on_since[n] = now
                else:
                    self._on_since[n] = None
                    self._pulse_end[n] = None

    # ---- public API -------------------------------------------------------
    def on(self, *channels):
        """Energise one or more channels (int or name) in one write."""
        m = self._olat
        for c in channels:
            m |= 1 << self._ch(c)
        self._apply(m)

    def off(self, *channels):
        """De-energise one or more channels in one write."""
        m = self._olat
        for c in channels:
            m &= ~(1 << self._ch(c))
        self._apply(m)

    def set(self, ch, state):
        if state:
            self.on(ch)
        else:
            self.off(ch)

    def all_off(self):
        self._apply(0)

    def switch(self, on=(), off=()):
        """Turn some channels on and others off in the same I2C write
        (valve hand-off with no gap and no overlap)."""
        m = self._olat
        for c in off:
            m &= ~(1 << self._ch(c))
        for c in on:
            m |= 1 << self._ch(c)
        self._apply(m)

    def is_on(self, ch):
        return bool(self._olat & (1 << self._ch(ch)))

    @property
    def mask(self):
        """Commanded state as an 8-bit mask (bit n = channel n)."""
        return self._olat

    @mask.setter
    def mask(self, value):
        self._apply(value)

    def pulse(self, ch, duration_s):
        """On now, off after duration_s. Non-blocking: needs update() in the
        main loop; timing resolution = loop period + one I2C write."""
        n = self._ch(ch)
        self.on(n)
        self._pulse_end[n] = time.monotonic_ns() + int(duration_s * _NS_PER_S)

    def pulse_blocking(self, ch, duration_s):
        """Blocking pulse for scripts without an update() loop."""
        self.on(ch)
        try:
            time.sleep(duration_s)
        finally:
            self.off(ch)

    def on_time(self, ch):
        """Seconds a channel has been continuously on (0.0 if off)."""
        t0 = self._on_since[self._ch(ch)]
        return 0.0 if t0 is None else (time.monotonic_ns() - t0) / _NS_PER_S

    def update(self):
        """Service pulse deadlines, on-time limits and the reset check.
        Never raises on an I2C error (it runs from the driver's main loop
        via update_modules()): counts it in bus_errors / last_error and
        retries on the next call."""
        try:
            self._update()
        except OSError as e:
            self.bus_errors += 1
            self.last_error = e

    def _update(self):
        now = time.monotonic_ns()
        m = self._olat
        if m:
            for n in range(8):
                if not m & (1 << n):
                    continue
                end = self._pulse_end[n]
                if end is not None and now >= end:
                    m &= ~(1 << n)
                    continue
                lim = self._max_on_ns[n]
                if lim is not None and now - self._on_since[n] >= lim:
                    m &= ~(1 << n)
                    self.timeouts += 1
            self._apply(m)
        if self._health_ns is not None and now >= self._next_health:
            self._next_health = now + self._health_ns
            self.check()

    def check(self):
        """True if the MCP23017 still holds our config. If it has reset,
        re-initialise, re-apply the commanded state and return False."""
        if self._r(_MCP_IODIRA) == 0x00 and self._r(_MCP_OLATA) == self._olat:
            return True
        self.resets_detected += 1
        self._init_chip()
        return False

    def deinit(self):
        """All off and return port A to inputs."""
        try:
            self.all_off()
            self._w(_MCP_IODIRA, 0xFF)
        except OSError:
            pass

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.deinit()

    def __repr__(self):
        rev = {v: k for k, v in self._names.items()}
        states = ["%s=%s" % (rev.get(n, n), "ON" if self._olat >> n & 1 else "off")
                  for n in range(8) if n in rev or self._olat >> n & 1]
        return "<SolenoidBank 0x%02X %s>" % (self.address,
                                             " ".join(states) or "all off")
