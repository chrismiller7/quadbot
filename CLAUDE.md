# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Working in this repo

This project directory (`src/`, `include/`) is the primary place to search — look here first.
Only fall back to searching outside it (e.g. `.pio/libdeps/` for third-party library source, or
the wider filesystem) when what you need genuinely isn't here.

## Commands

Build:
```
pio run
```
If `pio` isn't on `PATH` in the current shell, use `~/.platformio/penv/bin/pio run`.

Upload to the board:
```
pio run -t upload
```

Serial monitor (115200 baud, matches `monitor_speed` in platformio.ini):
```
pio run -t monitor
```

There is no automated test suite — `test/` only contains PlatformIO's placeholder README.

## Architecture

Target: Arduino Uno R4 WiFi (Renesas RA), driving 8 servos (hip + foot per leg) through a PCA9685
I2C servo expander, plus a FlySky iBUS RC receiver wired to `Serial1`.

**`src/main.cpp`** is the only entry point and stays minimal: it calls `robotInit()` from `setup()`,
and `loop()` dispatches to whichever program is selected by the `ROBOT_MODE` `#define`
(`MODE_AUTO` or `MODE_DRIVE`). This is a **compile-time** switch — changing it requires editing
the `#define` and reflashing, there is no live/runtime mode toggle.

**`include/robot.h`** / **`src/robot.cpp`** hold everything shared between programs: the
`ServoConfig`/`Leg` structs, the `FL`/`FR`/`BL`/`BR` leg objects and `IBus` receiver object
(declared `extern` in the header, defined once in `robot.cpp`), the hip/foot/speed tuning
constants, and small shared helpers (`allLegsTo`, `allLegsSpeed`). `robot.cpp` is also the *only*
file that includes `ServoEasing.hpp` — that file is the ServoEasing library's actual
implementation (not just declarations), so including it in more than one translation unit causes
duplicate-symbol link errors. Every other file only sees `ServoEasing.h` (declarations) via
`robot.h`. `USE_PCA9685_SERVO_EXPANDER` is defined in `robot.h` before that include, since it
changes the `ServoEasing` class shape.

**`src/auto.cpp`** implements `autoLoop()`, a blocking choreographed demo (stand, trot, push-ups,
paw wave, wiggle, bow) built on the shared helpers.

**`src/drive.cpp`** implements `driveLoop()`, RC stick-driven control read from `IBus`. It also
implements `spinStep()`, a turn-in-place mode. Both `autoLoop()` and `driveLoop()` are declared in
`robot.h` and selected by `main.cpp`.

### Hip/foot angle semantics (read this before touching any gait code)

This is the most important non-obvious fact in the codebase, and the root cause of several past
gait bugs:

- **foot**: `0` = fully down (planted, leg extended), `180` = fully up (retracted, clear of the
  ground). Same meaning for every leg.
- **hip**: `0` = in line with the body, `90` = swung fully out to the side. But "in line with the
  body" means **forward** for the front legs and **backward** for the back legs — it is not the
  same physical direction for all four legs. The per-leg `inverted` flag in `ServoConfig` only
  normalizes left/right mirroring; it does *not* account for this front/back asymmetry.

Because of this, gait code expresses hip targets as `LEAD` (as far toward the front of the robot
as that specific leg can reach) and `TRAIL` (as far toward the back as it can reach) rather than
using the raw `HIP_IN`/`HIP_OUT` constants directly — `LEAD` is `HIP_IN` for front legs but
`HIP_OUT` for back legs, and vice versa for `TRAIL`. Both `auto.cpp`'s `trot()` and `drive.cpp`'s
`driveLoop()`/`spinStep()` follow this pattern.

### Gait phase structure

Every stride (in `trot()`, `driveLoop()`, and `spinStep()`) is broken into explicit sub-phases —
plant, push, lift, swing — where a leg's hip and foot are never eased at the same time. This
matters because the hip's sweep is a smaller angle than the foot's, so easing both simultaneously
finishes the hip's motion while the foot is still mid-air, meaning the horizontal sweep happens as
a swing instead of a ground-planted push, and the leg produces no net motion. The hip only ever
moves while the foot is holding still: fully lifted (repositioning) or fully planted (the push,
which is what actually drags/rotates the body).

### iBUS channel mapping (FlySky FS-i6, default Mode 2)

0-based channel indices as read via `IBus.readChannel()`:
- `0`: right stick horizontal (aileron) — steering
- `1`: right stick vertical (elevator) — throttle (up = forward, down = backward)
- `2`: left stick vertical (throttle on the physical TX, `SPEED_CHANNEL` in `robot.h`) — foot
  height in mode 1
- `3`: left stick horizontal (rudder) — spin-in-place in mode 0, direct hip control in mode 1
- `4`: 3-way switch — robot mode (`MODE_CHANNEL` in `drive.cpp`): `0`/low = normal driving,
  `1`/mid = manual direct joint control (left stick up/down sets all 4 feet, left/right sets all 4
  hips, mirrored so the body yaws in place), `2`/high = reserved, currently holds a neutral stance

Elevator/aileron direction can be reversed in the transmitter's own setup, so treat any
forward/backward or left/right mixup as a possible TX-side reverse rather than only a code bug.
