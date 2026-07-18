"""XPT2046 resistive touchscreen driver for MicroPython — CYD (ESP32-2432S028R).

The XPT2046 is a 12-bit ADC that measures stylus pressure on a resistive
touch panel.  It speaks SPI (mode 0, MSB-first) at up to ~2 MHz.

CYD wiring (separate SPI bus from the display):
  T_CLK  → GPIO 25      T_DIN  → GPIO 32 (MOSI)
  T_DO   → GPIO 39 (MISO)    T_CS   → GPIO 33
  T_IRQ  → GPIO 36      (pulled HIGH when not touched)

Usage:
    from machine import Pin, SPI
    from xpt2046 import XPT2046
    tspi  = SPI(2, baudrate=2_000_000, sck=Pin(25), mosi=Pin(32), miso=Pin(39))
    touch = XPT2046(tspi, cs=33, irq=36)
    pt = touch.get_touch()   # returns (x, y) in screen coords, or None

get_touch() returns (x, y) where:
    x = horizontal position  — 0 is LEFT edge,  WIDTH-1  is RIGHT edge
    y = vertical   position  — 0 is TOP  edge,  HEIGHT-1 is BOTTOM edge
"""

from machine import Pin, SPI

# ── XPT2046 channel command bytes ─────────────────────────────────────────────
#
# Each command byte tells the chip which channel to sample:
#   Bit 7    – Start bit (always 1)
#   Bits 6-4 – Channel select (A2 A1 A0)
#   Bit 3    – Mode: 0 = 12-bit, 1 = 8-bit  (we want 12-bit)
#   Bit 2    – SER/DFR: 0 = differential (better for touch), 1 = single-ended
#   Bits 1-0 – Power-down mode (0b00 = auto power-down between conversions)
#
# Physical mapping on CYD landscape panel (confirmed by observation):
#   _CMD_A (0x90) → tracks LEFT↔RIGHT   (horizontal / screen-X axis)
#   _CMD_B (0xD0) → tracks TOP↔BOTTOM   (vertical   / screen-Y axis)
#
_CMD_A = const(0x90)   # 1001 0000 — horizontal axis on this panel
_CMD_B = const(0xD0)   # 1101 0000 — vertical   axis on this panel

# ── Calibration constants ─────────────────────────────────────────────────────
#
# The ADC returns raw 12-bit values (0–4095) that must be mapped to screen
# pixels.  These min/max values are the raw ADC readings at the screen edges.
#
# HOW TO CALIBRATE using the test screen (main.py prints raw values on touch):
#   1. Upload and run main.py.
#   2. Press firmly on the LEFT  edge  → note the first  raw number (raw_a).
#   3. Press firmly on the RIGHT edge  → note the first  raw number (raw_a).
#      Set _A_MIN = smaller value,  _A_MAX = larger value.
#   4. Press firmly on the TOP    edge → note the second raw number (raw_b).
#   5. Press firmly on the BOTTOM edge → note the second raw number (raw_b).
#      Set _B_MIN = smaller value,  _B_MAX = larger value.
#   6. If LEFT and RIGHT are swapped after calibration, set _INVERT_X = True.
#   7. If TOP  and BOTTOM are swapped,                  set _INVERT_Y = True.
#
_A_MIN = 300    # raw ADC reading at the LEFT  edge (_CMD_A channel)
_A_MAX = 3800   # raw ADC reading at the RIGHT edge (_CMD_A channel)
_B_MIN = 300    # raw ADC reading at the TOP   edge (_CMD_B channel)
_B_MAX = 3800   # raw ADC reading at the BOTTOM edge (_CMD_B channel)

_INVERT_X = True   # set True if left/right are swapped after calibration
_INVERT_Y = True    # set True if top/bottom are swapped after calibration

# Screen dimensions — must match the display orientation set in ili9341.py
_WIDTH  = 320
_HEIGHT = 240

# Number of ADC samples per measurement; the median is returned to reduce noise
_SAMPLES = 5


class XPT2046:
    def __init__(self, spi, cs, irq=None):
        """Initialise the touch controller.

        Args:
            spi:  configured machine.SPI object (≤2 MHz, mode 0)
            cs:   GPIO pin number for chip-select (active-low)
            irq:  GPIO pin number for the interrupt / touched signal (optional).
                  The IRQ line is pulled LOW by the chip when the panel is pressed.
                  If omitted, is_touched() falls back to checking the raw ADC range.
        """
        self.spi = spi
        self.cs  = Pin(cs, Pin.OUT, value=1)   # deselected by default
        self.irq = Pin(irq, Pin.IN) if irq is not None else None
        self._buf = bytearray(3)               # reusable SPI receive buffer

    # ── Low-level ADC read ────────────────────────────────────────────────────

    def _read_channel(self, cmd):
        """Send one command byte and read back the 12-bit ADC result.

        Protocol: write 1-byte command → receive 2 bytes → shift off the leading
        null/BUSY bit to produce a 12-bit value (XPT2046 datasheet, Fig. 13).
        """
        self.cs.value(0)
        self.spi.write(bytes([cmd]))
        self.spi.readinto(self._buf, 0x00)   # clock 3 bytes with MOSI=0
        self.cs.value(1)
        # Byte 0: BUSY | D11..D5 (7 bits of data)
        # Byte 1: D4..D0 | 000   (padding)
        # Shift right 3 removes the three padding zeros; BUSY bit lands at 12
        # and is 0 by the time we read (conversion finished), so result = D11..D0
        return ((self._buf[0] << 8) | self._buf[1]) >> 3

    # ── Public API ────────────────────────────────────────────────────────────

    def read_raw(self):
        """Return raw (raw_a, raw_b) ADC values as ints 0–4095.

        raw_a = _CMD_A channel = horizontal axis measurement
        raw_b = _CMD_B channel = vertical   axis measurement

        Use this during calibration: touch each screen edge and note the values.
        The median of _SAMPLES readings is returned to reduce noise spikes.
        """
        a_vals = sorted(self._read_channel(_CMD_A) for _ in range(_SAMPLES))
        b_vals = sorted(self._read_channel(_CMD_B) for _ in range(_SAMPLES))
        return a_vals[_SAMPLES // 2], b_vals[_SAMPLES // 2]

    def is_touched(self):
        """Return True if the panel is currently being pressed.

        Uses the IRQ pin when available (fast, requires no SPI traffic).
        Falls back to checking whether raw ADC values are inside the valid range.
        """
        if self.irq is not None:
            return self.irq.value() == 0   # IRQ is active-LOW
        ra, rb = self.read_raw()
        return _A_MIN < ra < _A_MAX and _B_MIN < rb < _B_MAX

    def get_touch(self):
        """Return (x, y) in screen pixel coordinates, or None if not touched.

        x = horizontal position  — 0 = LEFT,   WIDTH-1  = RIGHT
        y = vertical   position  — 0 = TOP,     HEIGHT-1 = BOTTOM

        The raw ADC values are mapped using the calibration constants and
        inversion flags at the top of this file.  If x/y are wrong:
          - Swapped axes:    swap _CMD_A / _CMD_B assignments at the top
          - Mirrored left/right:  toggle _INVERT_X = True
          - Mirrored top/bottom:  toggle _INVERT_Y = True
        """
        if not self.is_touched():
            return None

        ra, rb = self.read_raw()

        # Reject readings that are fully outside the calibrated range
        if not (_A_MIN <= ra <= _A_MAX and _B_MIN <= rb <= _B_MAX):
            return None

        # Map horizontal axis (ra → x)
        x = int((ra - _A_MIN) * (_WIDTH  - 1) / (_A_MAX - _A_MIN))
        if _INVERT_X:
            x = (_WIDTH - 1) - x

        # Map vertical axis (rb → y)
        y = int((rb - _B_MIN) * (_HEIGHT - 1) / (_B_MAX - _B_MIN))
        if _INVERT_Y:
            y = (_HEIGHT - 1) - y

        # Clamp to screen boundaries
        x = max(0, min(_WIDTH  - 1, x))
        y = max(0, min(_HEIGHT - 1, y))
        return x, y
