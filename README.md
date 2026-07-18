# CYD Mandelbrot Explorer

A real-time, touch-navigable Mandelbrot set explorer for the
[Cheap Yellow Display](https://github.com/witnessmenow/ESP32-Cheap-Yellow-Display)
(ESP32 + ILI9341 TFT), written in MicroPython. Pan, zoom, and rotate live —
no floating point, no PC required.

## How it renders in real time on an ESP32

- Two `@micropython.viper` fixed-point kernels: a fast Q13 kernel for
  everyday exploring (zoom to ~75x), and a deep Q26 kernel (using 64-bit
  intermediate math) that keeps going to roughly 600,000x. Viper ints are
  32-bit and this board's firmware doesn't have `asm_xtensa`, so fixed-point
  Viper is the fastest tier available.
- There's no RAM for a full 320×240 RGB565 framebuffer, so each frame renders
  in horizontal bands (24 rows at a time, ~15KB) and streams each band to the
  display as it's computed.
- The view supports rotation, so the kernel walks the complex plane along two
  rotated step-vectors instead of straight screen-aligned axes.
- Progressive rendering: while you're actively panning/zooming/rotating it
  shows a coarse 4×-subsampled preview, then fills in full resolution once
  you settle.

## Controls (single-touch capacitive CST820)

- **Right-edge strip** — hold top half to zoom in, bottom half to zoom out
- **Bottom-edge strip** — hold left to rotate CW, right to rotate CCW
- **Anywhere else** — quick tap to recenter, drag to pan (rotation-aware)
- **Top-left corner icon** — Home (reset view)
- **Icon below it** — cycle color palette

Control icons are drawn directly over the live fractal and fade out after a
few seconds so you navigate by feel once you know the layout.

## Setup

Copy `lib/*.py` to `/lib/` and `main.py` to the device root, then run it (or
set it as your `boot.py`/`main.py` entry point).

## Hardware notes

Written for the capacitive-touch CYD variant (CST820). The resistive-touch
driver (XPT2046) is included and wired into `lib/cyd.py`'s auto-detect, but
this project's touch controls haven't specifically been exercised on
resistive hardware.

---
Built collaboratively with Claude Code.
