# cyd.py — CYD hardware abstraction layer
#
# Auto-detects capacitive (CST820, I2C 0x15) vs resistive (XPT2046, SPI2) touch.
# Initialises the ILI9341 display and provides a unified poll_touch() → (x, y) | None.
#
# Exports:
#   display       — ili9341.Display, landscape 320×240
#   SCREEN_W      — 320
#   SCREEN_H      — 240
#   is_cap        — True for capacitive CYD
#   poll_touch()  — returns (x, y) in landscape coords or None
#   BLACK WHITE XDARK DGRAY LGRAY GREEN BLUE CYAN YELLOW RED ORANGE  (color565 values)

from machine import Pin, SPI, I2C, PWM
from time import sleep_ms as _sleep_ms
from ili9341 import Display, color565

# ── Colours ───────────────────────────────────────────────────────────────────
BLACK  = color565(  0,   0,   0)
WHITE  = color565(255, 255, 255)
XDARK  = color565(  8,   8,  12)   # near-black, darker than DGRAY, for UI bar backgrounds
DGRAY  = color565( 25,  25,  25)
LGRAY  = color565(120, 120, 120)
GREEN  = color565(  0, 160,   0)
BLUE   = color565(  0,  80, 200)
CYAN   = color565(  0, 190, 210)
YELLOW = color565(255, 210,   0)
RED    = color565(220,   0,   0)
ORANGE = color565(255, 140,   0)

SCREEN_W, SCREEN_H = 320, 240

# ── Touch detection ───────────────────────────────────────────────────────────
# Capacitive CYD: CST820 at I2C address 0x15 on SDA=33, SCL=32.
# Resistive CYD: no I2C touch device on those pins.
_i2c = I2C(0, sda=Pin(33), scl=Pin(32), freq=100000)
is_cap = 0x15 in _i2c.scan()
print("CYD touch:", "capacitive CST820" if is_cap else "resistive XPT2046")

# ── Display ───────────────────────────────────────────────────────────────────
# Backlight: cap=GPIO27, res=GPIO21
Pin(27 if is_cap else 21, Pin.OUT).value(1)

_spi = SPI(1, baudrate=40000000, sck=Pin(14), mosi=Pin(13))
display = Display(_spi, dc=Pin(2), cs=Pin(15), rst=Pin(15),
                  width=320, height=240, rotation=180, bgr=False)

# ── Touch driver ─────────────────────────────────────────────────────────────
if is_cap:
    from cst820 import CST820
    _touch = CST820(_i2c, Pin(25, Pin.OUT, value=1), display)

    def poll_touch():
        # CST820 sensor origin is at physical top-right; X axis must be flipped.
        # portrait row → landscape x (flipped), portrait col → landscape y (direct).
        if _touch.poll():
            x = SCREEN_W - 1 - min(SCREEN_W - 1, _touch.row)
            y = min(SCREEN_H - 1, _touch.col)
            return x, y
        return None

else:
    from xpt2046 import XPT2046
    _tspi  = SPI(2, baudrate=2_000_000, sck=Pin(25), mosi=Pin(32), miso=Pin(39))
    _touch = XPT2046(_tspi, cs=33, irq=36)

    def poll_touch():
        return _touch.get_touch()   # already returns (x, y) or None


def txt8(x, y, s, fg, bg=BLACK):
    """Draw 8×8 text at (x, y). Convenience wrapper around draw_text8x8."""
    display.draw_text8x8(x, y, s, fg, bg, 0)


# ── Speaker ───────────────────────────────────────────────────────────────────
# GPIO 26 drives the on-board amplifier on both CYD variants.
_spkr = PWM(Pin(26), freq=800, duty=0)

def tap_sound():
    """Brief 10 ms click for UI touch feedback."""
    _spkr.duty(512)
    _sleep_ms(10)
    _spkr.duty(0)
