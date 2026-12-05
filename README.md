# QuadBot

QuadBot is a small four-legged walking robot. It has eight hobby servos, two per leg: a hip that swings the leg forward and back, and a foot that lifts and plants it. An Arduino Uno R4 WiFi drives the servos through a PCA9685 servo board. You can steer the robot with a FlySky RC transmitter, or let it run a built-in demo routine.

## Hardware

| Part | Notes |
|---|---|
| Arduino Uno R4 WiFi | Main controller |
| PCA9685 16-channel servo driver | I²C at the default address (`0x40`), on SDA/SCL |
| 8 × hobby servos | One hip and one foot per leg |
| FlySky FS-i6 transmitter + iBUS receiver (e.g. FS-iA6B) | Only needed for RC driving |

### Servo channels on the PCA9685

| Leg | Hip | Foot |
|---|---|---|
| Front left (FL) | 4 | 6 |
| Front right (FR) | 0 | 2 |
| Back left (BL) | 8 | 10 |
| Back right (BR) | 12 | 14 |

These assignments live in [`src/robot.cpp`](src/robot.cpp). Each servo entry also has an `inverted` flag that mirrors the left and right sides, plus limits on its angle range.

### Receiver wiring

| Receiver (iBUS **SERVO** port) | Arduino |
|---|---|
| Signal | **D0 (RX)** |
| + | 5V |
| − | GND |

Use the port labeled **iBUS SERVO**, not **SENS**. The receiver only sends data, so nothing connects to D1. If the receiver is powered from somewhere other than the Arduino, it still needs a ground wire to the Arduino's GND.

## Building and flashing

This is a [PlatformIO](https://platformio.org/) project. The two libraries it uses, [IBusBM](https://github.com/bmellink/IBusBM) and [ServoEasing](https://github.com/ArminJo/ServoEasing), download automatically on the first build.

```sh
pio run              # build
pio run -t upload    # flash the board
pio run -t monitor   # serial monitor at 115200 baud
```

If `pio` isn't on your `PATH`, run `~/.platformio/penv/bin/pio` instead.

## Choosing a program

The program is chosen when you build the firmware, not with a switch on the robot. To change it, edit `ROBOT_MODE` in [`src/main.cpp`](src/main.cpp) and flash again:

```cpp
#define ROBOT_MODE MODE_DRIVE   // or MODE_AUTO
```

### `MODE_AUTO`: demo routine

The robot repeats a fixed routine and ignores the radio: stand, trot, push-ups, wave a paw, wiggle, then bow. The code is in [`src/auto.cpp`](src/auto.cpp).

### `MODE_DRIVE`: RC control

You drive the robot from the transmitter. The code is in [`src/drive.cpp`](src/drive.cpp).

**Arming:** at power-on the robot holds a neutral stance and ignores the sticks. It starts responding once you center the right stick's up/down axis. This stops it from walking off on its own if a stick was off-center at power-on or the receiver glitches. It stays armed until you reset the board.

The 3-way switch on channel 5 picks one of three modes:

| Switch | Mode | Controls |
|---|---|---|
| Low | **Drive** | Right stick up/down: walk forward/back, faster the further you push.<br>Right stick left/right: curve left/right.<br>Left stick left/right: spin in place. |
| Mid | **Manual pose** | Left stick up/down: sets the height of all four feet.<br>Left stick left/right: sets all four hips, mirrored so the body turns in place. The legs follow the stick directly with no smoothing. |
| High | Reserved | Holds a neutral stance |

Channel numbers assume the FS-i6 is in its default Mode 2 stick layout, and that channel 5 is assigned to a 3-way switch in the transmitter's Aux settings. If a direction comes out backwards, check whether that channel is reversed in the transmitter's settings before changing the code.

## How it walks

The robot uses a **trot**: diagonal pairs of legs move together, FL with BR and FR with BL. Each stride has four steps:

1. **Plant**: the foot comes down.
2. **Push**: with the foot on the ground, the hip sweeps back and drags the body forward.
3. **Lift**: the foot comes up.
4. **Swing**: with the foot in the air, the hip swings forward to reset.

The hip and foot of a leg never move at the same time. The hip's sweep is shorter than the foot's, so if both moved together, the hip would finish its sweep while the foot was still in the air, and the robot wouldn't go anywhere.

Spinning in place uses the same four steps. All four feet plant together, and the two sides push in opposite directions.

## Tuning

The main settings are constants in [`include/robot.h`](include/robot.h):

| Constant | Controls |
|---|---|
| `HIP_IN` / `HIP_MID` / `HIP_OUT` | How far the hips sweep (stride length) |
| `FOOT_DOWN` / `FOOT_STAND` / `FOOT_LIFT` / `FOOT_SQUAT` | Foot heights for planting, standing, stepping and push-ups |
| `SPEED_SLOW` / `SPEED_NORMAL` / `SPEED_FAST` | Servo speed in degrees per second |

**What the angles mean:**
- **Foot:** `0` is fully down (leg extended) and `180` is fully up.
- **Hip:** `0` points the leg along the body and `90` points it straight out to the side. "Along the body" means **forward for the front legs but backward for the back legs**. The walking code accounts for this, so read the comments in `drive.cpp` before changing any walking logic.

If a move looks wrong on your build, try swapping these values before changing the walking code.

## Code layout

```
include/robot.h   Shared types (ServoConfig, Leg), tuning constants and helpers
src/robot.cpp     Servo channel setup, receiver setup, robotInit()
src/main.cpp      setup()/loop(); picks the program with ROBOT_MODE
src/auto.cpp      autoLoop(): the demo routine
src/drive.cpp     driveLoop(): RC walking, spinning and manual pose
```

`ServoEasing.hpp` contains the library's actual code, not just declarations, so only `robot.cpp` can include it. Every other file includes `robot.h`, which brings in `ServoEasing.h`. Including the `.hpp` file anywhere else causes duplicate-symbol errors when linking.

## Troubleshooting

**The robot powers up but ignores the transmitter.**
- Make sure the receiver's iBUS SERVO signal goes to **D0** and that the receiver and Arduino share a ground.
- Make sure the receiver LED is solid, which means it's bound to the transmitter.
- Make sure the robot is armed by centering the right stick's up/down axis.

**The controls are laggy or drop out.** The iBUS library finds the start of each frame from a short pause (3 ms or more) between frames. Anything that holds up the main loop longer than that makes it discard frames. That includes frequent `Serial` prints and ServoEasing's `updateAndWaitForAllServosToStop()`. For this reason, `drive.cpp` waits for the servos with `waitForServosServicingIBus()`, which keeps reading the receiver while it waits. Use the same approach in any new driving code.
