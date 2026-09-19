#include <Arduino.h>
#include <IBusBM.h>

#define USE_PCA9685_SERVO_EXPANDER // drive the servo via a PCA9685 I2C PWM driver board instead of a direct GPIO pin
#include <ServoEasing.hpp>

#define NUM_CHANNELS 8
#define NUM_SERVOS 8    // one servo per PCA9685 output channel (0-7)
#define SPEED_CHANNEL 2 // iBUS channel index (0-based) that controls servo speed

IBusBM IBus;    // IBus object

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
};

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


uint32_t lastPrint = 0;

void setup() {
  Serial.begin(115200);                 // USB serial for debug output
  IBus.begin(Serial1, IBUSBM_NOTIMER);  // this architecture has no timer support in IBusBM, so we call IBus.loop() manually

  FL.init();
  FR.init();
  BL.init();
  BR.init();
  /*for (uint8_t i = 0; i < NUM_SERVOS; i++) {
    servos[i].servo.attach(servos[i].port_idx); // PCA9685 channel i
    servos[i].servo.setEasingType(EASE_QUADRATIC_IN_OUT);
    servos[i].servo.write(90); // initialize all servos to 90 degrees
  }
  delay(500);*/
  //servo[0].setEaseTo(180, 120); // begin first sweep leg; advanced manually via servo.update()

}

void loop() {
  IBus.loop();    // must be called often to parse incoming iBUS data
  
  FL.update();
  FR.update();
  BL.update();
  BR.update();
 // return;


  FL.startEaseTo(90, 45);
  FR.startEaseTo(90, 45);
  BL.startEaseTo(90, 45);
  BR.startEaseTo(90, 45);
  updateAndWaitForAllServosToStop();

  FL.startEaseTo(90, 135);
  FR.startEaseTo(90, 135);
  BL.startEaseTo(90, 135);
  BR.startEaseTo(90, 135);
  updateAndWaitForAllServosToStop();
  
  FL.startEaseTo(0, 135);
  FR.startEaseTo(0, 135);
  BL.startEaseTo(0, 135);
  BR.startEaseTo(0, 135);
  updateAndWaitForAllServosToStop();

  FL.startEaseTo(0, 45);
  FR.startEaseTo(0, 45);
  BL.startEaseTo(0, 45);
  BR.startEaseTo(0, 45);
  updateAndWaitForAllServosToStop();

  for (int i=0; i<4; i++) {
  FL.startEaseTo(45, 45);
  FR.startEaseTo(45, 45);
  BL.startEaseTo(45, 135);
  BR.startEaseTo(45, 135);
  updateAndWaitForAllServosToStop();

  FL.startEaseTo(45, 135);
  FR.startEaseTo(45, 135);
  BL.startEaseTo(45, 45);
  BR.startEaseTo(45, 45);
  updateAndWaitForAllServosToStop();
  }

  // map the RC channel's raw pulse width (1000-2000us) to a servo speed of 0-500 degrees/second
  // uint16_t speed = 40;//map(constrain(IBus.readChannel(SPEED_CHANNEL), 1000, 2000), 1000, 2000, 200, 500);

  //setPos(0, 90+20);

  // if (!servos[0].servo.isMoving()) {
  //   // reverse direction once the current sweep leg finishes
  //   int nextTarget = (servos[0].servo.getCurrentAngle() >= 90) ? 90-5 : 90+5;
  //   for (uint8_t i = 0; i < NUM_SERVOS; i++) {
  //    //servos[i].servo.setEaseTo(nextTarget, speed);
  //   }
  // }

  // if (millis() - lastPrint >= 40) {
  //   Serial.print(speed);
  //   Serial.print("\n");
  //   lastPrint = millis();
  //   for (uint8_t i = 0; i < NUM_CHANNELS; i++) {
  //     uint16_t val = IBus.readChannel(i); // get latest value for servo channel i
  //     //Serial.print(val);
  //     //Serial.print(i < NUM_CHANNELS - 1 ? "\t" : "\n");
  //   }
  // }
}
