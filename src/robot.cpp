#include "robot.h"

// The actual ServoEasing implementation - must be included in exactly one
// .cpp file in the whole project. Every other file only sees ServoEasing.h
// (declarations) via robot.h.
#include <ServoEasing.hpp>

IBusBM IBus;

Leg FL = {
  {ServoEasing(PCA9685_DEFAULT_ADDRESS), 4, 0, 90, 0, 90},
  {ServoEasing(PCA9685_DEFAULT_ADDRESS), 6, 0, 90, 0, 180}
};

Leg FR = {
  {ServoEasing(PCA9685_DEFAULT_ADDRESS), 0, 1, 90, 0, 90},
  {ServoEasing(PCA9685_DEFAULT_ADDRESS), 2, 1, 90, 0, 180}
};

Leg BL = {
  {ServoEasing(PCA9685_DEFAULT_ADDRESS), 8, 1, 90, 0, 90},
  {ServoEasing(PCA9685_DEFAULT_ADDRESS), 10, 1, 90, 0, 180}
};

Leg BR = {
  {ServoEasing(PCA9685_DEFAULT_ADDRESS), 12, 0, 90, 0, 90},
  {ServoEasing(PCA9685_DEFAULT_ADDRESS), 14, 0, 90, 0, 180}
};

void robotInit()
{
  Serial.begin(115200);                 // USB serial for debug output
  IBus.begin(Serial1, IBUSBM_NOTIMER);  // this architecture has no timer support in IBusBM, so we call IBus.loop() manually

  FL.init();
  FR.init();
  BL.init();
  BR.init();
}
