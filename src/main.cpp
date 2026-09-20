#include "robot.h"

// ---- Program select -----------------------------------------------------
// Compile-time switch: pick one, then rebuild/upload to change what the
// robot does. This does not change live - flip it here and reflash.
#define MODE_AUTO  1  // choreographed demo routine (see auto.cpp)
#define MODE_DRIVE 2  // RC stick-driven walking (see drive.cpp)

#define ROBOT_MODE MODE_DRIVE

void setup() {
  robotInit();
}

void loop() {
  IBus.loop();    // must be called often to parse incoming iBUS data

  static uint32_t lastPrint = 0;
  if (millis() - lastPrint >= 100) {
    lastPrint = millis();
    for (int ch = 0; ch <= 5; ch++) {
      Serial.print(IBus.readChannel(ch));
      if (ch < 5) Serial.print('\t');
    }
    Serial.println();
  }

#if ROBOT_MODE == MODE_AUTO
  autoLoop();
#elif ROBOT_MODE == MODE_DRIVE
  driveLoop();
#else
  #error "ROBOT_MODE must be set to MODE_AUTO or MODE_DRIVE"
#endif
}
