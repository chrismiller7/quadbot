#pragma once

#include <Arduino.h>
#include <IBusBM.h>

// This must be defined before ServoEasing.h is included anywhere in the
// project (it changes what the ServoEasing class looks like), so it lives
// here rather than in any individual .cpp file.
#define USE_PCA9685_SERVO_EXPANDER
#include <ServoEasing.h>   // declarations only - see robot.cpp for the one
                           // place that includes ServoEasing.hpp (the actual
                           // implementation; including it more than once
                           // would cause duplicate-symbol link errors)

#define NUM_CHANNELS 8
#define NUM_SERVOS 8    // one servo per PCA9685 output channel (0-7)
#define SPEED_CHANNEL 2 // iBUS channel index (0-based) that controls servo speed

struct ServoConfig {
    ServoEasing servo;
    int port_idx;
    int inverted;
    int start_pos;
    int min;
    int max;

    void init()
    {
      servo.attach(port_idx);
      servo.setEasingType(EASE_QUADRATIC_IN_OUT);
      servo.setSpeed(220);
      servo.startEaseTo(start_pos);
    }

    void startEaseTo(int deg)
    {
      if (deg <= min) deg = min;
      if (deg >= max) deg = max;
      if (inverted) deg = 180-deg;
      servo.startEaseTo(deg);
    }

    // Same clamp/invert as startEaseTo(), but writes the position
    // immediately with no easing ramp - for direct/manual control where
    // any smoothing delay would read as lag rather than motion.
    void writeNow(int deg)
    {
      if (deg <= min) deg = min;
      if (deg >= max) deg = max;
      if (inverted) deg = 180-deg;
      servo.write(deg);
    }
};

struct Leg {
  ServoConfig hip;
  ServoConfig foot;

  void init()
  {
    hip.init();
    foot.init();
  }

  void update()
  {
    hip.servo.update();
    foot.servo.update();
  }

  void startEaseTo(int hip_ang, int foot_ang)
  {
    hip.startEaseTo(hip_ang);
    foot.startEaseTo(foot_ang);
  }

  // Instant position, no easing ramp - see ServoConfig::writeNow().
  void writeNow(int hip_ang, int foot_ang)
  {
    hip.writeNow(hip_ang);
    foot.writeNow(foot_ang);
  }

  void setSpeed(int deg_per_sec)
  {
    hip.servo.setSpeed(deg_per_sec);
    foot.servo.setSpeed(deg_per_sec);
  }
};

extern IBusBM IBus;
extern Leg FL, FR, BL, BR;

// Shared init: starts Serial/IBus and brings all four legs up - called
// once from main.cpp's setup(), regardless of which program is active.
void robotInit();

// ---- Tuning knobs -----------------------------------------------------
// hip:  0 = in line with the body (forward for front legs, backward for
//       back legs), 90 = swung all the way out to the side (left or
//       right depending on which side the leg is on). The per-leg
//       `inverted` flag already makes this consistent across all four
//       legs - you always pass the same logical angle to every leg.
// foot: 0 = foot fully down (planted, leg extended), 180 = foot fully up
//       (retracted, clear of the ground)
// If a move looks wrong on your build, it's almost certainly one of
// these two assumptions being flipped for your mechanical layout - just
// swap the numbers below rather than touching the programs that use them.
const int HIP_MID = 45;
const int HIP_OUT = 75;  // swung out to the side (used for the swing/free leg)
const int HIP_IN  = 15;  // in line with the body (used for the planted/driving leg)

const int FOOT_STAND = 90;   // normal standing height
const int FOOT_LIFT  = 135;  // foot up, clear of the ground
const int FOOT_DOWN  = 40;   // foot down, planted / pushing
const int FOOT_SQUAT = 150;  // crouched low for push-ups

const int SPEED_NORMAL = 220;
const int SPEED_FAST   = 400;
const int SPEED_SLOW   = 120;

// Small shared helpers - safe to call from any program.
inline void allLegsSpeed(int deg_per_sec)
{
  FL.setSpeed(deg_per_sec);
  FR.setSpeed(deg_per_sec);
  BL.setSpeed(deg_per_sec);
  BR.setSpeed(deg_per_sec);
}

inline void allLegsTo(int hip_ang, int foot_ang)
{
  FL.startEaseTo(hip_ang, foot_ang);
  FR.startEaseTo(hip_ang, foot_ang);
  BL.startEaseTo(hip_ang, foot_ang);
  BR.startEaseTo(hip_ang, foot_ang);
  updateAndWaitForAllServosToStop();
}

// One function per swappable program (see auto.cpp / drive.cpp). main.cpp
// picks which one loop() calls at compile time via ROBOT_MODE.
void autoLoop();
void driveLoop();
