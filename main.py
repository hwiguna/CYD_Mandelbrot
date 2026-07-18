# Mandelbrot explorer for the CYD — iteration 6: rotation + icon controls.
#
# Kernel: @micropython.viper fixed-point Q13. Viper ints are 32-bit and can't do
# floats, and asm_xtensa isn't in this firmware, so Viper fixed-point is our top
# gear. No room for a full 320x240x2 framebuffer in ~112KB RAM, so we render in
# horizontal bands and block() each out. Palette is pre-byteswapped because Viper
# writes 16-bit values little-endian while the ILI9341 wants big-endian RGB565.
# The view has a rotation angle, so the kernel samples along two step-vectors
# (screen-x and screen-y map to rotated directions in the complex plane).
#
# Touch (single-touch CST820):
#   * right-edge strip  -> hold top = zoom IN,   hold bottom = zoom OUT
#   * bottom-edge strip -> hold left = rotate CW, hold right = rotate CCW
#   * anywhere else     -> quick tap = recenter,  drag = pan (both rotation-aware)
#   * top-left corner   -> Home (reset; re-shows guides 5s)
#   * below it          -> Color (cycle palette)
# Icons draw straight over the live fractal (no opaque box) with a black keyline,
# shown for 5s at startup and 5s after Home, then hidden so you navigate by feel.
# Progressive rendering: coarse 4x preview while interacting, full-res on settle.

import machine, gc
from time import ticks_ms, ticks_diff, sleep_ms
from array import array
from math import sin, cos, log
from cyd import display, poll_touch, SCREEN_W, SCREEN_H
from cyd import BLACK, WHITE, LGRAY, RED, GREEN, BLUE, YELLOW

DEBUG = False                        # True -> per-render timing + startup prints to the REPL
machine.freq(240_000_000)
if DEBUG:
    print("cpu:", machine.freq() // 1_000_000, "MHz")

# ── Fixed-point / iteration params ──────────────────────────────────────────────
FAST_FRAC  = 13                      # fast 32-bit kernel: zoom to ~75x
DEEP_FRAC  = 26                      # deep 64-bit-intermediate kernel: zoom to ~600000x
FAST_ONE   = 1 << FAST_FRAC
DEEP_ONE   = 1 << DEEP_FRAC
BASE_ITER    = 48                    # iteration budget scales up with zoom depth
ITER_GAIN    = 3                     # extra iterations per doubling of zoom
MAX_ITER_CAP = 112                   # ceiling (keeps deep full renders bounded)
COLOR_PERIOD = 48                    # palette cycles every N iters (nice at any depth)
BAND_H     = 24                      # 240/24 = 10 bands; buffer = 320*24*2 = 15KB
DEEP_CHUNK = 2                       # deep full pass: 2 rows/poll so taps interrupt fast
Q_QUICK    = 4                       # coarse preview computes 1 of every 4x4 px
MIN_VIEW_W = float(SCREEN_W) / DEEP_ONE        # deep precision floor (~4.8e-6)
DEEP_BELOW = float(SCREEN_W) / FAST_ONE * 1.5  # switch to deep kernel below here (~0.058)
DEEP_BELOW_ROT = float(SCREEN_W) / FAST_ONE * 32  # when rotated (angle != 0) the fast Q13 kernel
                                                  # quantizes the step-vector angle too coarsely
                                                  # below ~1.25 and the image wiggles as you zoom;
                                                  # go deep earlier to hold the angle steady
MAX_VIEW_W = 4.0

HOME = (-0.5, 0.0, 3.0)              # cx, cy, view_w  (angle resets to 0)

# ── Palettes (pre-byteswapped RGB565) ───────────────────────────────────────────
def _swap(c):
    return ((c & 0xff) << 8) | (c >> 8)

def _c565(r, g, b):
    return ((r & 0xf8) << 8) | ((g & 0xfc) << 3) | (b >> 3)

def _clamp(v):
    return 0 if v < 0 else (255 if v > 255 else v)

def _wheel(p):
    p &= 255
    if p < 85:
        return (255 - p * 3, p * 3, 0)
    if p < 170:
        p -= 85
        return (0, 255 - p * 3, p * 3)
    p -= 170
    return (p * 3, 0, 255 - p * 3)

def build_palette(n, scheme):
    pal = array('H', bytearray(2 * (n + 1)))
    for i in range(n):
        t = (i % COLOR_PERIOD) * 255 // COLOR_PERIOD    # cyclic banding
        if scheme == 0:
            r = (t * 2) & 0xff; g = (t * 5) & 0xff; b = 128 + ((t * 3) & 0x7f)
        elif scheme == 1:
            r = _clamp(t * 3); g = _clamp(t * 3 - 255); b = _clamp(t * 3 - 510)
        elif scheme == 2:
            r, g, b = _wheel(t)
        else:
            r = g = b = t
        pal[i] = _swap(_c565(r, g, b))
    pal[n] = _swap(_c565(0, 0, 0))
    return pal

PALETTES = [build_palette(MAX_ITER_CAP, s) for s in range(4)]
scheme   = 0
palette  = PALETTES[scheme]

# ── Kernel ──────────────────────────────────────────────────────────────────────
# params (int32):
#   0:w 1:rows 2:x_off 3:y_off 4:center_re 5:center_im
#   6:sx_re 7:sx_im 8:sy_re 9:sy_im 10:max_iter 11:q 12:black
# Pixel (px,py) -> c = center + (px-160)*sx_vec + (py-120)*sy_vec, all Q13.
# Pivoting on screen center keeps rotation exact (immune to Q13 angle rounding).
params = array('i', [0] * 13)
band   = bytearray(SCREEN_W * BAND_H * 2)

@micropython.viper
def render_rect(buf: ptr16, p: ptr32, pal: ptr16):
    w        = int(p[0])
    rows     = int(p[1])
    x_off    = int(p[2])
    y_off    = int(p[3])
    cre      = int(p[4])                   # complex coord at SCREEN CENTER = exact
    cim      = int(p[5])                   # rotation pivot (immune to angle rounding)
    sxr      = int(p[6])
    sxi      = int(p[7])
    syr      = int(p[8])
    syi      = int(p[9])
    max_iter = int(p[10])
    q        = int(p[11])
    black    = int(p[12])

    hq   = q >> 1                          # sample block CENTER (q=1 -> 0, exact)
    qsxr = sxr * q
    qsxi = sxi * q
    jy = 0
    while jy < rows:
        dpy = (y_off + jy + hq) - 120          # pixel offset from screen center
        dpx = (x_off + hq) - 160
        cr = cre + dpx * sxr + dpy * syr
        ci = cim + dpx * sxi + dpy * syi
        jx = 0
        while jx < w:
            zr = 0
            zi = 0
            i = 0
            while i < max_iter:
                zr2 = (zr * zr) >> 13
                zi2 = (zi * zi) >> 13
                if zr2 + zi2 > 32768:      # 4 << 13
                    break
                zi = ((zr * zi) >> 12) + ci
                zr = zr2 - zi2 + cr
                i += 1
            if i >= max_iter:
                i = black
            col = int(pal[i])
            dy = 0
            while dy < q:
                bidx = (jy + dy) * w + jx
                dx = 0
                while dx < q:
                    buf[bidx + dx] = col
                    dx += 1
                dy += 1
            cr += qsxr
            ci += qsxi
            jx += q
        jy += q

# ── Deep-zoom kernel (Q26) ──────────────────────────────────────────────────────
# Same params/layout as render_rect but F=26. Values stay <=32-bit (bounded), so
# we only need signed 32x32->64 products (inlined 3x) then shift the 64-bit result
# back down — no full 64x64. Primitives validated on-device (mul64_test.py):
#   * two's-complement negate via subtraction (NOT ~, which mis-parses in viper)
#   * carry detect via uint() compare
@micropython.viper
def render_deep(buf: ptr16, p: ptr32, pal: ptr16):
    w        = int(p[0])
    rows     = int(p[1])
    x_off    = int(p[2])
    y_off    = int(p[3])
    cre      = int(p[4])
    cim      = int(p[5])
    sxr      = int(p[6])
    sxi      = int(p[7])
    syr      = int(p[8])
    syi      = int(p[9])
    max_iter = int(p[10])
    q        = int(p[11])
    black    = int(p[12])
    hq   = q >> 1
    qsxr = sxr * q
    qsxi = sxi * q
    jy = 0
    while jy < rows:
        gx = (x_off + hq) - 160
        gy = (y_off + jy + hq) - 120
        cr = cre + gx * sxr + gy * syr
        ci = cim + gx * sxi + gy * syi
        jx = 0
        while jx < w:
            zr = 0
            zi = 0
            i = 0
            while i < max_iter:
                # (h1,l1) = zr*zr  (nonneg)
                au = zr
                if au < 0:
                    au = 0 - au
                a0 = au & 0x7FFF
                a1 = au >> 15
                p1 = (a1 * a0) << 1
                p2 = a1 * a1
                l1 = a0 * a0
                h1 = 0
                ol = l1
                l1 = l1 + (p1 << 15)
                if uint(l1) < uint(ol):
                    h1 += 1
                h1 += p1 >> 17
                ol = l1
                l1 = l1 + (p2 << 30)
                if uint(l1) < uint(ol):
                    h1 += 1
                h1 += p2 >> 2
                # (h2,l2) = zi*zi  (nonneg)
                au = zi
                if au < 0:
                    au = 0 - au
                a0 = au & 0x7FFF
                a1 = au >> 15
                p1 = (a1 * a0) << 1
                p2 = a1 * a1
                l2 = a0 * a0
                h2 = 0
                ol = l2
                l2 = l2 + (p1 << 15)
                if uint(l2) < uint(ol):
                    h2 += 1
                h2 += p1 >> 17
                ol = l2
                l2 = l2 + (p2 << 30)
                if uint(l2) < uint(ol):
                    h2 += 1
                h2 += p2 >> 2
                # escape when |z|^2 > 4  ->  (zr*zr + zi*zi) > 2^54  (hi > 0x400000)
                sh = h1 + h2
                if uint(l1 + l2) < uint(l1):
                    sh += 1
                if sh > 0x400000:
                    break
                # (h3,l3) = zr*zi  (signed)
                na = 0
                au = zr
                if au < 0:
                    au = 0 - au
                    na = 1
                av = zi
                if av < 0:
                    av = 0 - av
                    na = 1 - na
                a0 = au & 0x7FFF
                a1 = au >> 15
                b0 = av & 0x7FFF
                b1 = av >> 15
                p1 = a1 * b0 + a0 * b1
                p2 = a1 * b1
                l3 = a0 * b0
                h3 = 0
                ol = l3
                l3 = l3 + (p1 << 15)
                if uint(l3) < uint(ol):
                    h3 += 1
                h3 += p1 >> 17
                ol = l3
                l3 = l3 + (p2 << 30)
                if uint(l3) < uint(ol):
                    h3 += 1
                h3 += p2 >> 2
                if na != 0:
                    if l3 == 0:
                        h3 = 0 - h3
                    else:
                        l3 = 0 - l3
                        h3 = (0 - h3) - 1
                # z = z^2 + c   in Q26  (cross = 2*zr*zi = product >> 25)
                zi = ((h3 << 7) | ((l3 >> 25) & 0x7F)) + ci
                zr = ((h1 << 6) | ((l1 >> 26) & 0x3F)) - ((h2 << 6) | ((l2 >> 26) & 0x3F)) + cr
                i += 1
            if i >= max_iter:
                i = black
            col = int(pal[i])
            dy = 0
            while dy < q:
                bidx = (jy + dy) * w + jx
                dx = 0
                while dx < q:
                    buf[bidx + dx] = col
                    dx += 1
                dy += 1
            cr += qsxr
            ci += qsxi
            jx += q
        jy += q

# ── Touch regions ────────────────────────────────────────────────────────────────
LEFT_W    = 50                       # left strip:  Home / Rotate CW / Rotate CCW
ZOOM_W    = 50
ZOOM_X    = SCREEN_W - ZOOM_W         # 270; right strip: Color / Zoom in / Zoom out
BTN_H     = 50                       # Home / Color are square 50x50 buttons at the top
HALF_H    = (SCREEN_H - BTN_H) // 2  # 95; remaining height split evenly (rotate / zoom)
DRAG_TH  = 6
TAP_MS   = 350
GLITCH_PX = 80
SETTLE_MS = 250
CONTROLS_MS = 5000
HOLD_MAX_MS = 6000                   # safety: force-release a held rotate/zoom after this long so
                                     # the CST820's slow release on a long press can't spin forever
ROT_STEP = 0.06                      # radians per rotate frame (~3.4 deg)
ZOOM_IN, ZOOM_OUT, ROT_CW, ROT_CCW, HOME_Z, COLOR_Z, GENERAL = 1, 2, 3, 4, 5, 6, 7
HOLD_REGIONS = (ZOOM_IN, ZOOM_OUT, ROT_CW, ROT_CCW)   # press-and-repeat controls

def classify(x, y):
    if x < LEFT_W:                              # left strip
        if y < BTN_H:
            return HOME_Z
        return ROT_CW if y < BTN_H + HALF_H else ROT_CCW
    if x >= ZOOM_X:                             # right strip
        if y < BTN_H:
            return COLOR_Z
        return ZOOM_IN if y < BTN_H + HALF_H else ZOOM_OUT
    return GENERAL

# ── Icons (drawn straight over the live fractal, with a black keyline) ───────────
def _roof(cx, apexy, halfw, basey, color):
    h = basey - apexy
    yy = apexy
    while yy <= basey:
        hw = halfw * (yy - apexy) // h
        display.draw_hline(cx - hw, yy, 2 * hw + 1, color)
        yy += 1

def _vtri(ax, ay, d, half, color):      # triangle: vertical base at ax, tip at ax+d*half
    k = 0
    while k <= half:
        hh = half - k
        display.draw_vline(ax + d * k, ay - hh, 2 * hh + 1, color)
        k += 1

def icon_home(cx, cy):
    _roof(cx, cy - 14, 13, cy - 1, BLACK)
    display.fill_rectangle(cx - 11, cy - 2, 22, 18, BLACK)
    _roof(cx, cy - 13, 11, cy - 2, WHITE)
    display.fill_rectangle(cx - 9, cy - 1, 18, 16, WHITE)
    display.fill_rectangle(cx - 3, cy + 6, 6, 9, BLACK)      # door

def icon_plus(cx, cy):
    a = 15; t = 7
    display.fill_rectangle(cx - a - 1, cy - t // 2 - 1, 2 * a + 2, t + 2, BLACK)
    display.fill_rectangle(cx - t // 2 - 1, cy - a - 1, t + 2, 2 * a + 2, BLACK)
    display.fill_rectangle(cx - a, cy - t // 2, 2 * a, t, WHITE)
    display.fill_rectangle(cx - t // 2, cy - a, t, 2 * a, WHITE)

def icon_minus(cx, cy):
    a = 15; t = 7
    display.fill_rectangle(cx - a - 1, cy - t // 2 - 1, 2 * a + 2, t + 2, BLACK)
    display.fill_rectangle(cx - a, cy - t // 2, 2 * a, t, WHITE)

def icon_color(cx, cy):
    display.fill_rectangle(cx - 15, cy - 15, 30, 30, BLACK)
    s = 13
    display.fill_rectangle(cx - 14, cy - 14, s, s, RED)
    display.fill_rectangle(cx + 1,  cy - 14, s, s, GREEN)
    display.fill_rectangle(cx - 14, cy + 1,  s, s, BLUE)
    display.fill_rectangle(cx + 1,  cy + 1,  s, s, YELLOW)

def icon_rotate(cx, cy, cw):
    r = 13
    display.draw_circle(cx, cy, r + 1, BLACK)
    display.draw_circle(cx, cy, r,     WHITE)
    display.draw_circle(cx, cy, r - 1, WHITE)
    display.draw_circle(cx, cy, r - 2, BLACK)
    d = 1 if cw else -1                 # arrowhead at top -> direction of spin
    _vtri(cx, cy - r, d, 7, BLACK)
    _vtri(cx, cy - r, d, 5, WHITE)

def draw_guides():
    lx = LEFT_W // 2
    rx = ZOOM_X + ZOOM_W // 2
    y0 = BTN_H // 2                                              # 25  Home / Color
    y1 = BTN_H + HALF_H // 2                                     # 97  Rotate CW / Zoom in
    y2 = BTN_H + HALF_H + HALF_H // 2                            # 192 Rotate CCW / Zoom out
    icon_home(lx, y0)                    # left:  Home / Rotate CW / Rotate CCW
    icon_rotate(lx, y1, True)
    icon_rotate(lx, y2, False)
    icon_color(rx, y0)                   # right: Color / + / -
    icon_plus(rx, y1)
    icon_minus(rx, y2)

# ── View state + render driver ──────────────────────────────────────────────────
cx, cy, view_w = HOME
angle = 0.0
controls_until = 0
overlay_on = False
_pending = None

def render(quick, deep_ok=True):
    # deep_ok=False keeps the fast kernel while rotating (angle is moving, so its coarse
    #   quantization is invisible) — deep is only needed to hold a *static* angle during zoom.
    global overlay_on, _pending
    q  = Q_QUICK if quick else 1
    mi = iters_for(view_w)                    # same budget for preview & full:
    step = view_w / SCREEN_W                  # preview shows real structure, not black
    cs = cos(angle); sn = sin(angle)
    sxr = step * cs;  sxi = step * sn        # screen +x direction in complex plane
    syr = -step * sn; syi = step * cs        # screen +y direction
    thresh = DEEP_BELOW_ROT if (deep_ok and angle != 0.0) else DEEP_BELOW
    if view_w < thresh:                      # pick precision gear for this zoom / rotation
        one = DEEP_ONE; kern = render_deep
    else:
        one = FAST_ONE; kern = render_rect
    params[0]  = SCREEN_W
    params[2]  = 0
    params[4]  = int(cx * one)               # pivot = screen center (exact)
    params[5]  = int(cy * one)
    params[6]  = round(sxr * one)            # round-to-nearest (not trunc) keeps the effective
    params[7]  = round(sxi * one)            # angle = atan2(sxi,sxr) steady as view_w changes,
    params[8]  = round(syr * one)            # so zoom doesn't make a rotated image wiggle
    params[9]  = round(syi * one)
    params[10] = mi
    params[11] = q
    params[12] = MAX_ITER_CAP                  # palette's interior (black) slot
    if quick:                                  # coarse preview: whole bands, fast
        for row0 in range(0, SCREEN_H, BAND_H):
            params[1] = BAND_H
            params[3] = row0
            kern(band, params, palette)
            display.block(0, row0, SCREEN_W - 1, row0 + BAND_H - 1, band)
    else:                                      # full pass, interruptible between chunks.
        # Fast bands are already quick; deep bands are slow, so chunk them tiny
        # (2 rows) to keep tap latency low. Both poll touch after each chunk.
        ch = DEEP_CHUNK if kern is render_deep else BAND_H
        mv = memoryview(band)[0:SCREEN_W * ch * 2]
        t0 = ticks_ms()
        for row0 in range(0, SCREEN_H, ch):
            params[1] = ch
            params[3] = row0
            kern(band, params, palette)
            display.block(0, row0, SCREEN_W - 1, row0 + ch - 1, mv)
            tp = poll_touch()
            if tp is not None:
                _pending = tp
                return
        if DEBUG:
            print("full", "deep" if kern is render_deep else "fast",
                  ticks_diff(ticks_ms(), t0), "ms  view_w %.2e" % view_w)
    # Draw guides only on the full-res pass. A coarse preview is always followed by a
    # full render that repaints the whole fractal, so guiding here would just get erased
    # and redrawn — the flicker seen right after Home. Show them once, on the sharp frame.
    if not quick and ticks_ms() < controls_until:
        draw_guides()
        overlay_on = True
    else:
        overlay_on = False

def clamp_view():
    global view_w
    if view_w < MIN_VIEW_W:
        view_w = MIN_VIEW_W
    elif view_w > MAX_VIEW_W:
        view_w = MAX_VIEW_W

def iters_for(view_w):
    # Deeper zoom needs more iterations to reveal structure (points escape later).
    z = 4.0 / view_w
    if z < 1.0:
        z = 1.0
    n = int(BASE_ITER + ITER_GAIN * (log(z) * 1.442695))   # log2(z)
    return MAX_ITER_CAP if n > MAX_ITER_CAP else n

# ── Main loop ────────────────────────────────────────────────────────────────────
def main():
    global cx, cy, view_w, angle, scheme, palette, controls_until, _pending
    gc.collect()
    controls_until = ticks_ms() + CONTROLS_MS
    render(False)
    if DEBUG:
        print("ready — left: Home/RotCW/RotCCW, right: Color/+/-, middle: tap=recenter drag=pan")

    touching = False
    region = GENERAL
    moved = False
    sx = sy = lx = ly = 0
    t_down = 0
    misses = 0
    dirty = False
    need_full = False
    settle_at = 0
    lockout = False                                  # true after a hold trips HOLD_MAX_MS

    while True:
        if _pending is not None:
            t = _pending
            _pending = None
        else:
            t = poll_touch()
        now = ticks_ms()

        if t is not None:
            misses = 0
            x, y = t
            if not touching:                             # touch down
                touching = True
                moved = False
                lockout = False
                sx, sy, lx, ly = x, y, x, y
                t_down = now
                region = classify(x, y)
                if region == HOME_Z:                     # one-shot on press
                    cx, cy, view_w = HOME
                    angle = 0.0
                    controls_until = now + CONTROLS_MS
                    dirty = True
                elif region == COLOR_Z:
                    scheme = (scheme + 1) % len(PALETTES)
                    palette = PALETTES[scheme]
                    dirty = True
            if lockout:                                  # held past cap — ignore until lift
                pass
            elif region in HOLD_REGIONS and (now - t_down) > HOLD_MAX_MS:
                lockout = True                           # safety: force-release a very long hold so
                                                         # the chip's slow release can't spin forever
            elif region == ZOOM_IN:                      # hold actions (repeat)
                view_w *= 0.90; dirty = True
            elif region == ZOOM_OUT:
                view_w *= 1.1111; dirty = True
            elif region == ROT_CW:
                angle -= ROT_STEP; dirty = True      # image spins CW (opposite of axis)
            elif region == ROT_CCW:
                angle += ROT_STEP; dirty = True
            elif region == GENERAL:                      # drag -> pan
                if not moved and (abs(x - sx) > DRAG_TH or abs(y - sy) > DRAG_TH):
                    moved = True
                if moved:
                    dx = x - lx; dy = y - ly
                    if abs(dx) < GLITCH_PX and abs(dy) < GLITCH_PX:
                        step = view_w / SCREEN_W
                        cs = cos(angle); sn = sin(angle)
                        cx -= step * (dx * cs - dy * sn)
                        cy -= step * (dx * sn + dy * cs)
                        dirty = True
                lx, ly = x, y
            clamp_view()
        else:
            if touching:
                misses += 1
                if misses >= 2:                          # debounced release
                    touching = False
                    lockout = False
                    if region in HOLD_REGIONS:
                        _pending = None                  # drop any sample stashed mid-render
                    if region == GENERAL and not moved and (now - t_down) < TAP_MS:
                        step = view_w / SCREEN_W          # tap -> recenter on point
                        cs = cos(angle); sn = sin(angle)
                        ox = sx - SCREEN_W // 2; oy = sy - SCREEN_H // 2
                        cx += step * (ox * cs - oy * sn)
                        cy += step * (ox * sn + oy * cs)
                        clamp_view()
                        dirty = True

        if dirty:
            # live rotate previews stay on the fast kernel (responsive); only zoom needs
            # the deep kernel to hold a steady angle while view_w changes
            render(True, deep_ok=(region == ZOOM_IN or region == ZOOM_OUT))
            dirty = False
            need_full = True
            settle_at = now + SETTLE_MS
        elif need_full and not touching and now >= settle_at:
            render(False)                                # settle frame: full-res, deep-accurate
            need_full = False
        elif overlay_on and not touching and now >= controls_until:
            render(False)
        elif not touching:
            sleep_ms(5)

main()
