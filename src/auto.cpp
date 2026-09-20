#include "robot.h"

// Neutral standing pose - also doubles as the "reset" between tricks.
void standUp()
{
  allLegsSpeed(SPEED_NORMAL);
  allLegsTo(HIP_MID, FOOT_STAND);
}

// Diagonal-pair trot: (FL,BR) and (FR,BL) alternate roles, each stride
// broken into 4 sub-steps so a leg's hip and foot never move at the same
// time. That matters because the hip's sweep (HIP_OUT<->HIP_IN) is a
// smaller angle than the foot's (FOOT_LIFT<->FOOT_DOWN), so if both were
// eased together the hip would finish first - meaning the whole
// "forward" sweep happened while the foot was still airborne, and once
// the foot landed there was nothing left to drag the body with. Now the
// hip only ever moves while the foot is holding still: fully lifted
// (swing, just repositioning) or fully planted (push, which is what
// actually drags the body forward).
void trot(int cycles)
{
  allLegsSpeed(SPEED_NORMAL);
  for (int i = 0; i < cycles; i++) {
    // FL,BR: plant (foot down, hip holds at HIP_OUT)
    // FR,BL: lift  (foot up,   hip holds at HIP_IN)
    FL.startEaseTo(HIP_OUT, FOOT_DOWN);
    BR.startEaseTo(HIP_OUT, FOOT_DOWN);
    FR.startEaseTo(HIP_IN, FOOT_LIFT);
    BL.startEaseTo(HIP_IN, FOOT_LIFT);
    updateAndWaitForAllServosToStop();

    // FL,BR: push  (planted, hip drags OUT -> IN, dragging the body)
    // FR,BL: swing (lifted,  hip moves IN -> OUT to reposition)
    FL.startEaseTo(HIP_IN, FOOT_DOWN);
    BR.startEaseTo(HIP_IN, FOOT_DOWN);
    FR.startEaseTo(HIP_OUT, FOOT_LIFT);
    BL.startEaseTo(HIP_OUT, FOOT_LIFT);
    updateAndWaitForAllServosToStop();

    // FR,BL: plant; FL,BR: lift
    FR.startEaseTo(HIP_OUT, FOOT_DOWN);
    BL.startEaseTo(HIP_OUT, FOOT_DOWN);
    FL.startEaseTo(HIP_IN, FOOT_LIFT);
    BR.startEaseTo(HIP_IN, FOOT_LIFT);
    updateAndWaitForAllServosToStop();

    // FR,BL: push; FL,BR: swing
    FR.startEaseTo(HIP_IN, FOOT_DOWN);
    BL.startEaseTo(HIP_IN, FOOT_DOWN);
    FL.startEaseTo(HIP_OUT, FOOT_LIFT);
    BR.startEaseTo(HIP_OUT, FOOT_LIFT);
    updateAndWaitForAllServosToStop();
  }
}

// A few deep knee bends - all four legs squat and stand back up together.
void pushUps(int reps)
{
  allLegsSpeed(SPEED_SLOW);
  for (int i = 0; i < reps; i++) {
    allLegsTo(HIP_MID, FOOT_SQUAT);
    allLegsTo(HIP_MID, FOOT_STAND);
  }
}

// Play-bow: front legs retract (short leg -> chest drops low) while the
// back legs stay extended (long leg -> rear stays tall), holds, then
// everyone stands back up.
void bow()
{
  allLegsSpeed(SPEED_SLOW);
  FL.startEaseTo(HIP_MID, FOOT_LIFT);
  FR.startEaseTo(HIP_MID, FOOT_LIFT);
  BL.startEaseTo(HIP_MID, FOOT_DOWN);
  BR.startEaseTo(HIP_MID, FOOT_DOWN);
  updateAndWaitForAllServosToStop();
  delay(600);
  standUp();
}

// Lifts one leg and waggles its foot back and forth like a paw wave,
// while the other three legs hold a stable tripod stance.
void waveLeg(Leg &leg, int waves)
{
  leg.setSpeed(SPEED_FAST);
  leg.startEaseTo(HIP_MID, FOOT_LIFT);
  updateAndWaitForAllServosToStop();

  for (int i = 0; i < waves; i++) {
    leg.startEaseTo(HIP_IN, FOOT_LIFT);
    updateAndWaitForAllServosToStop();
    leg.startEaseTo(HIP_OUT, FOOT_LIFT);
    updateAndWaitForAllServosToStop();
  }

  leg.setSpeed(SPEED_NORMAL);
  leg.startEaseTo(HIP_MID, FOOT_STAND);
  updateAndWaitForAllServosToStop();
}

// Quick side-to-side hip shimmy on all four legs at once - a little dance.
void wiggle(int shakes)
{
  allLegsSpeed(SPEED_FAST);
  for (int i = 0; i < shakes; i++) {
    FL.startEaseTo(HIP_OUT, FOOT_STAND);
    BR.startEaseTo(HIP_OUT, FOOT_STAND);
    FR.startEaseTo(HIP_IN, FOOT_STAND);
    BL.startEaseTo(HIP_IN, FOOT_STAND);
    updateAndWaitForAllServosToStop();

    FL.startEaseTo(HIP_IN, FOOT_STAND);
    BR.startEaseTo(HIP_IN, FOOT_STAND);
    FR.startEaseTo(HIP_OUT, FOOT_STAND);
    BL.startEaseTo(HIP_OUT, FOOT_STAND);
    updateAndWaitForAllServosToStop();
  }
  standUp();
}

// Little choreographed show: stand, march, do some push-ups, wave a
// paw, shimmy, take a bow, then rest before starting over.
void autoLoop()
{
  standUp();
  delay(400);

  trot(6);
  delay(400);

  pushUps(3);
  delay(400);

  waveLeg(FL, 3);
  delay(400);

  wiggle(6);
  delay(400);

  bow();
  delay(1000);
}
