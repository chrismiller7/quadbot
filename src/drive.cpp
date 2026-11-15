#include "robot.h"

// ---- RC channel mapping (0-based iBUS channel index) -------------------
// FS-i6 in its default Mode 2 layout: right stick = aileron (channel 0,
// left/right) and elevator (channel 1, up/down). Both throttle and
// steering are on the right stick now - confirm on the bench (legs off
// the ground) and adjust before trusting it to actually walk, since
// elevator direction can also be reversed in the transmitter's setup.
const int THROTTLE_CHANNEL = 1; // right stick vertical: up = forward, down = backward
const int STEERING_CHANNEL = 0; // right stick horizontal: left/right turn
const int SPIN_CHANNEL     = 3; // left stick horizontal (rudder): spin in place (mode 0) / direct hip (mode 1)
const int MODE_CHANNEL     = 4; // 3-way switch: 0=drive (low), 1=manual leg control (mid), 2=reserved (high)

// Mode 1 reuses the left stick, but as direct joint control instead of a
// gait: SPIN_CHANNEL (left/right) sets hip directly, and this channel
// (up/down) sets foot directly.
const int MANUAL_FOOT_CHANNEL = SPEED_CHANNEL; // left stick vertical

const int STICK_DEADZONE_PCT = 12; // ignore small stick noise around center

// Maps a raw iBUS pulse width (~1000-2000us) to -100..100, no dead zone -
// every stick position maps continuously, including right through
// center. Used by mode 1's direct joint control, where the stick's
// position should always correspond 1:1 to a joint angle.
int readStickPercentRaw(int channel)
{
  int us = IBus.readChannel(channel);
  return map(constrain(us, 1000, 2000), 1000, 2000, -100, 100);
}

// Same as readStickPercentRaw(), but snaps anything near center to
// exactly 0, so the stick holds a firm neutral rest state instead of
// creeping from tiny stick noise: for steering that's straight ahead,
// for throttle that's stopped.
int readStickPercent(int channel)
{
  int pct = readStickPercentRaw(channel);
  if (abs(pct) < STICK_DEADZONE_PCT) return 0;
  return pct;
}

// Buckets a 3-way switch's raw pulse into 0 (low), 1 (mid), or 2 (high).
int readSwitchPosition(int channel)
{
  int us = IBus.readChannel(channel);
  if (us < 1300) return 0;
  if (us > 1700) return 2;
  return 1;
}

// Same as ServoEasing's updateAndWaitForAllServosToStop(), but keeps
// servicing IBus.loop() while it waits. The library version just calls
// delay(20) between servo updates, and IBusBM finds the start of each
// frame by spotting a >=3ms silence between bytes - if the UART is only
// drained every 20+ms, those gaps are gone from the buffered data and
// every frame gets discarded. That starves the receiver completely
// (no frames -> never arms -> keeps blocking -> no frames).
static void waitForServosServicingIBus()
{
  do {
    uint32_t start = millis();
    while (millis() - start < SERVO_REFRESH_INTERVAL_MILLIS) {
      IBus.loop();
    }
  } while (!updateAllServos());
}

// drive.cpp's version of robot.h's allLegsTo(), using the wait above.
static void driveLegsTo(int hip_ang, int foot_ang)
{
  FL.startEaseTo(hip_ang, foot_ang);
  FR.startEaseTo(hip_ang, foot_ang);
  BL.startEaseTo(hip_ang, foot_ang);
  BR.startEaseTo(hip_ang, foot_ang);
  waitForServosServicingIBus();
}

// Blends from HIP_MID toward leadVal (offsetPct > 0) or trailVal
// (offsetPct < 0), by |offsetPct| percent. Shared by spinStep()'s stepped
// rotation and manualLegControl()'s continuous one.
int blendHip(int leadVal, int trailVal, int offsetPct)
{
  if (offsetPct >= 0) return HIP_MID + (leadVal - HIP_MID) * offsetPct / 100;
  return HIP_MID + (trailVal - HIP_MID) * (-offsetPct) / 100;
}

// Mode 1: direct joint control, no automatic gait and no easing. Left
// stick up/down sets all 4 feet to that height directly; left stick
// left/right sets all 4 hips directly, mirrored left/right (same
// LEAD/TRAIL idea as spinStep()) so the body yaws in place without the
// feet needing to move. Uses Leg::writeNow() (a direct, unramped write)
// rather than the startEaseTo()/update() pattern the other modes use -
// for "directly control the joint" this needs to snap to the stick
// position immediately, not smoothly ease toward it over a couple
// hundred ms.
void manualLegControl()
{
  // Both axes come in reversed on this transmitter/receiver pairing, so
  // negate them here to match the physical stick direction. Uses the raw
  // (no dead zone) reading since this is direct 1:1 joint control, not a
  // stick that should rest at a fixed neutral value near center.
  int footStick = -readStickPercentRaw(MANUAL_FOOT_CHANNEL); // -100 (down) .. 0 (mid height) .. 100 (up)
  int hipStick  = -readStickPercentRaw(SPIN_CHANNEL);         // -100 (left) .. 0 (centered) .. 100 (right)

  int footAngle = map(footStick, -100, 100, 0, 180);

  // Full mechanical hip range (0..90, matching each leg's ServoConfig
  // min/max), not the narrower HIP_IN/HIP_OUT the gaits use - this mode
  // is meant to let the stick sweep the joint's whole travel.
  const int leadFront = 0,  trailFront = 90;
  const int leadBack  = 90, trailBack  = 0;

  // Positive hipStick rotates one way, negative the other - flip the
  // sign below if it turns out backwards on the hardware.
  int leftOffset  = hipStick;
  int rightOffset = -hipStick;

  FL.writeNow(blendHip(leadFront, trailFront, leftOffset), footAngle);
  BL.writeNow(blendHip(leadBack,  trailBack,  leftOffset), footAngle);
  FR.writeNow(blendHip(leadFront, trailFront, rightOffset), footAngle);
  BR.writeNow(blendHip(leadBack,  trailBack,  rightOffset), footAngle);
}

// Spin in place: all 4 feet plant together and push their hips in
// mirrored directions - left side sweeps LEAD->TRAIL (the "walk
// forward" direction) while the right side sweeps TRAIL->LEAD (the
// "walk backward" direction), so the left side of the body drags
// forward while the right side drags backward, yawing the body instead
// of translating it. Unlike the diagonal trot, all 4 legs move in
// unison here - plant, push (spin happens), lift, swing back to reset -
// since there's no need to keep a diagonal pair grounded for balance
// during a slow, low in-place turn.
void spinStep(int spinInput)
{
  bool cw = spinInput > 0; // which way "positive" spins - flip if backwards on your build

  int speed = map(abs(spinInput), 0, 100, SPEED_SLOW, SPEED_FAST);
  allLegsSpeed(speed);

  // LEAD/TRAIL per leg type, unscaled (spin doesn't blend per side like
  // walking's steering does - direction alone comes from `cw`).
  const int leadFront = HIP_IN,  trailFront = HIP_OUT;
  const int leadBack  = HIP_OUT, trailBack  = HIP_IN;

  // Left legs use the normal LEAD->TRAIL push direction for `cw`; right
  // legs use the mirrored TRAIL->LEAD push direction. Swapped for the
  // other spin direction.
  int startFL = cw ? leadFront : trailFront, endFL = cw ? trailFront : leadFront;
  int startBL = cw ? leadBack  : trailBack,  endBL = cw ? trailBack  : leadBack;
  int startFR = cw ? trailFront: leadFront,  endFR = cw ? leadFront : trailFront;
  int startBR = cw ? trailBack : leadBack,   endBR = cw ? leadBack  : trailBack;

  static int phase = 0; // 0: plant  1: push (spin)  2: lift  3: swing back
  switch (phase) {
    case 0: // all feet down at START, hip unchanged from last swing
      FL.startEaseTo(startFL, FOOT_DOWN);
      FR.startEaseTo(startFR, FOOT_DOWN);
      BL.startEaseTo(startBL, FOOT_DOWN);
      BR.startEaseTo(startBR, FOOT_DOWN);
      break;
    case 1: // planted, hip START->END - this is what actually spins the body
      FL.startEaseTo(endFL, FOOT_DOWN);
      FR.startEaseTo(endFR, FOOT_DOWN);
      BL.startEaseTo(endBL, FOOT_DOWN);
      BR.startEaseTo(endBR, FOOT_DOWN);
      break;
    case 2: // all feet up at END, hip unchanged
      FL.startEaseTo(endFL, FOOT_LIFT);
      FR.startEaseTo(endFR, FOOT_LIFT);
      BL.startEaseTo(endBL, FOOT_LIFT);
      BR.startEaseTo(endBR, FOOT_LIFT);
      break;
    case 3: // lifted, hip END->START to reset for the next plant
      FL.startEaseTo(startFL, FOOT_LIFT);
      FR.startEaseTo(startFR, FOOT_LIFT);
      BL.startEaseTo(startBL, FOOT_LIFT);
      BR.startEaseTo(startBR, FOOT_LIFT);
      break;
  }
  waitForServosServicingIBus();

  phase = (phase + 1) % 4;
}

// RC-driven walking. Each call advances the trot by exactly one sub-step
// and returns, so main.cpp's loop() can service IBus and re-read the
// sticks in between - that keeps it reasonably responsive instead of
// committing to a long blocking sequence like auto.cpp's tricks do.
//
// Each stride is 4 sub-steps (plant/push/lift/swing, mirroring auto.cpp's
// trot()) so a leg's hip and foot never move at the same time - the hip
// only drags while its foot is already planted, which is what actually
// pushes the body, instead of finishing its sweep mid-air where it does
// nothing. Steering biases how far each side swings, which curves the
// walk left or right.
//
// Safety: the robot stays disabled (holding a neutral stance, ignoring
// the sticks) until the throttle stick is centered at least once - a
// deliberate arming gesture so a receiver glitch or a stick that wasn't
// at a known position at power-on can't walk it off unexpectedly. Once
// armed it stays armed until the board is reset. Centering the throttle
// stick always stops the robot, armed or not. This applies regardless
// of the mode switch position.
void driveLoop()
{
  int throttle = readStickPercent(THROTTLE_CHANNEL); // -100 (full back) .. 0 (stopped) .. 100 (full forward)
  int steering = readStickPercent(STEERING_CHANNEL);
  int spin     = readStickPercent(SPIN_CHANNEL);      // left stick left/right: spin in place (mode 0 only)
  int mode     = readSwitchPosition(MODE_CHANNEL);    // 0=drive, 1=manual leg control, 2=reserved

  static bool armed = false;

  if (!armed) {
    allLegsSpeed(SPEED_NORMAL);
    driveLegsTo(HIP_MID, FOOT_STAND);
    if (throttle == 0) armed = true;
    return;
  }

  if (mode == 1) {
    manualLegControl();
    return;
  }

  if (mode == 2) {
    // Reserved for a future mode - hold neutral until it's defined.
    allLegsSpeed(SPEED_NORMAL);
    driveLegsTo(HIP_MID, FOOT_STAND);
    return;
  }

  if (spin != 0) {
    spinStep(spin);
    return;
  }

  static int phase = 0; // 0..3, one sub-step of the 4-phase stride per call

  if (throttle == 0) {
    allLegsSpeed(SPEED_NORMAL);
    driveLegsTo(HIP_MID, FOOT_STAND);
    phase = 0;
    return;
  }

  // Steering right (positive) shortens the right side's stride and
  // lengthens the left side's, curving the walk to the right.
  int leftScale  = constrain(100 - steering, 40, 100);
  int rightScale = constrain(100 + steering, 40, 100);

  int speed = map(abs(throttle), 0, 100, SPEED_SLOW, SPEED_FAST);
  allLegsSpeed(speed);

  int hipInLeft   = HIP_MID - (HIP_MID - HIP_IN) * leftScale  / 100;
  int hipOutLeft  = HIP_MID + (HIP_OUT - HIP_MID) * leftScale  / 100;
  int hipInRight  = HIP_MID - (HIP_MID - HIP_IN) * rightScale / 100;
  int hipOutRight = HIP_MID + (HIP_OUT - HIP_MID) * rightScale / 100;

  // hip=IN means "forward" for the front legs but "backward" for the
  // back legs (see robot.h), so front and back legs need opposite raw
  // hip targets to both drag the body the same way. LEAD = as far toward
  // the front of the robot as a leg can reach; TRAIL = as far toward the
  // back as it can reach.
  int leadFL = hipInLeft,   trailFL = hipOutLeft;
  int leadFR = hipInRight,  trailFR = hipOutRight;
  int leadBL = hipOutLeft,  trailBL = hipInLeft;
  int leadBR = hipOutRight, trailBR = hipInRight;

  // Walking forward plants each leg at LEAD and pushes it to TRAIL
  // (dragging the body forward), then swings back TRAIL->LEAD in the
  // air to reset. Walking backward is the same state machine run in
  // reverse: plant at TRAIL, push to LEAD (dragging the body backward),
  // swing LEAD->TRAIL in the air. START/END below picks which endpoint
  // is which for the current direction, so the phase switch itself
  // doesn't need to change.
  bool forward = throttle > 0;
  int startFL = forward ? leadFL : trailFL, endFL = forward ? trailFL : leadFL;
  int startFR = forward ? leadFR : trailFR, endFR = forward ? trailFR : leadFR;
  int startBL = forward ? leadBL : trailBL, endBL = forward ? trailBL : leadBL;
  int startBR = forward ? leadBR : trailBR, endBR = forward ? trailBR : leadBR;

  switch (phase) {
    case 0: // FL,BR plant; FR,BL lift
      FL.startEaseTo(startFL, FOOT_DOWN);
      BR.startEaseTo(startBR, FOOT_DOWN);
      FR.startEaseTo(endFR, FOOT_LIFT);
      BL.startEaseTo(endBL, FOOT_LIFT);
      break;
    case 1: // FL,BR push (drags body); FR,BL swing
      FL.startEaseTo(endFL, FOOT_DOWN);
      BR.startEaseTo(endBR, FOOT_DOWN);
      FR.startEaseTo(startFR, FOOT_LIFT);
      BL.startEaseTo(startBL, FOOT_LIFT);
      break;
    case 2: // FR,BL plant; FL,BR lift
      FR.startEaseTo(startFR, FOOT_DOWN);
      BL.startEaseTo(startBL, FOOT_DOWN);
      FL.startEaseTo(endFL, FOOT_LIFT);
      BR.startEaseTo(endBR, FOOT_LIFT);
      break;
    case 3: // FR,BL push (drags body); FL,BR swing
      FR.startEaseTo(endFR, FOOT_DOWN);
      BL.startEaseTo(endBL, FOOT_DOWN);
      FL.startEaseTo(startFL, FOOT_LIFT);
      BR.startEaseTo(startBR, FOOT_LIFT);
      break;
  }
  waitForServosServicingIBus();

  phase = (phase + 1) % 4;
}
