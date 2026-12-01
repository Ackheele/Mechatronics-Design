#pragma once
#include <Arduino.h>
#include "Motor.h"
#include "IMU.h"
#include "Ultrasonics.h"

// ---- General ----
const long move_del = 1000;            // pause after each move

// ---- Jolt tuning ----
const float JOLT_POWER = 0.6;
const unsigned long JOLT_MS = 40;

// ---- Turn tuning (smooth turns) ----
const float TURN_MAX_POWER   = 0.60;  // cruising power for big turns
const float TURN_MIN_POWER   = 0.32;  // power right at the target. Must still keep it rotating:
                                      // if turns stall just before the target, raise to 0.35-0.38
const float TURN_START_POWER = 0.40;  // power at the very start, ramps up to MAX over TURN_RAMP_MS
const unsigned long TURN_RAMP_MS = 200;
const float TURN_SLOW_DEG    = 45.0;  // start slowing down this many degrees before the target
const float TURN_COAST_S     = 0.08;  // cut power early by (turn speed x this). Overshoots -> raise,
                                      // stops short -> lower
const float TURN_DONE_DEG    = 3.0;   // close enough: no correction needed
const int   TURN_MAX_TRIES   = 3;     // main move + up to 2 small corrections
const float TURN_STUCK_RATE  = 5.0;   // deg/s: turning slower than this = stuck
const unsigned long TURN_STUCK_MS = 150;
const float TURN_BOOST_STEP  = 0.05;  // extra power added every TURN_STUCK_MS while stuck
const float TURN_MAX_BOOST   = 0.30;
const float TURN_ABS_MAX_POWER = 0.85;
const unsigned long TURN_MOVE_TIMEOUT_MS = 4000;
const float TOLERANCE  = 2.5;         // used by driveForward()

// ---- Straight-driving tuning ----
const float FORWARD_SPEED  = 0.50;
const float KP_DRIVE       = 0.03;
const float MAX_CORR       = 0.25;
const float DRIVE_DEADBAND = 1.0;

// ---- Drive-until-obstacle tuning ----
const unsigned long PING_INTERVAL_MS = 70;   // must be > US_SAME_SENSOR_MS (60), or every other
                                             // "confirming" reading is just a cached copy of the last one
const int CONFIRM_READINGS = 2;
const unsigned long DRIVE_TIMEOUT_MS = 15000;
const float SLOW_START_CM   = 35.0;   // begin slowing this far from the stop distance... (cm reading)
const float CREEP_SPEED     = 0.15;   // speed right at the target. MUST be below your drive speed.
                                      // If the robot stalls before reaching the wall, raise this a bit.
const float BRAKE_MARGIN_CM = 2.0;    // stop this much early to cover coast

// ======================================================

// Short equal-power kick. power < 0 = backward.
// stopAfter = false hands off straight into the next move.
void jolt(float power = JOLT_POWER, unsigned long ms = JOLT_MS, bool stopAfter = false) {
  unsigned long start = millis();
  while (millis() - start < ms) {
    motorMove(rightside, power);
    motorMove(leftside,  power);
    updateHeading();
  }
  if (stopAfter) {
    robotStop();
    pauseWithHeading(100);
  }
}

// ======================================================
//  Smooth turning
// ======================================================
// One "move" = ramp the power up, cruise, slow down over the last TURN_SLOW_DEG,
// and cut the power a little EARLY (turn speed x TURN_COAST_S) so the robot
// coasts onto the target instead of past it. Then it waits until it has
// stopped, checks, and only if it's more than TURN_DONE_DEG off does a small
// correction move (same smooth move, just short). No more shoving back and
// forth at 0.40 around a 2.5 deg window.
//
// Stuck handling: a skid-steer robot sometimes sticks for a moment. If it's
// turning slower than TURN_STUCK_RATE for TURN_STUCK_MS, power goes up a bit;
// as soon as it moves again, the extra power is dropped quickly (the old code
// kept it for ~0.5 s, which is what made it lurch).

// One smooth rotation toward target. Returns when power is cut.
void turnMove(float target) {
  unsigned long start = millis(), stuckSince = 0, lastPrint = 0;
  float boost = 0;

  while (millis() - start < TURN_MOVE_TIMEOUT_MS) {
    updateHeading();
    float err  = wrapAngle(target - heading);
    float aerr = fabs(err);
    float closing = (err > 0) ? headingRate : -headingRate;   // deg/s toward the target (+)

    // Cut power early: what's left will be covered by coasting.
    float coastDeg = max(0.0f, closing) * TURN_COAST_S;
    if (aerr <= TURN_DONE_DEG * 0.5 + coastDeg) break;

    // Power: cruise, then slow down linearly over the last TURN_SLOW_DEG
    float p = TURN_MAX_POWER;
    if (aerr < TURN_SLOW_DEG)
      p = TURN_MIN_POWER + (TURN_MAX_POWER - TURN_MIN_POWER) * (aerr / TURN_SLOW_DEG);

    // Soft start: don't slam from 0 to full power
    unsigned long el = millis() - start;
    if (el < TURN_RAMP_MS)
      p = min(p, TURN_START_POWER + (TURN_MAX_POWER - TURN_START_POWER) * (float)el / TURN_RAMP_MS);

    // Stuck? add a little power. Moving? drop the extra power fast.
    if (fabs(headingRate) < TURN_STUCK_RATE) {
      if (stuckSince == 0) stuckSince = millis();
      if (millis() - stuckSince >= TURN_STUCK_MS) {
        boost = min(boost + TURN_BOOST_STEP, TURN_MAX_BOOST);
        stuckSince = millis();
      }
    } else {
      stuckSince = 0;
      boost *= 0.98;                       // loop runs ~1-2 kHz: extra power fades in ~0.05 s
      if (boost < 0.01) boost = 0;
    }

    float s = min(p + boost, TURN_ABS_MAX_POWER);
    if (err < 0) s = -s;
    motorMove(leftside,   s);
    motorMove(rightside, -s);

    if (millis() - lastPrint > 200) {
      lastPrint = millis();
      Serial.print("Turning... heading: "); Serial.print(heading, 1);
      Serial.print("  error: ");  Serial.print(err, 1);
      Serial.print("  rate: ");   Serial.print(headingRate, 0);
      Serial.print("  power: ");  Serial.print(fabs(s), 2);
      Serial.print("  boost: ");  Serial.println(boost, 2);
    }
  }
  robotStop();
}

// Waits until the robot has stopped rotating (or maxMs).
void waitTurnStill(unsigned long maxMs = 400) {
  unsigned long t = millis(), stillSince = 0;
  while (millis() - t < maxMs) {
    updateHeading();
    if (fabs(headingRate) < 3.0) {
      if (stillSince == 0) stillSince = millis();
      if (millis() - stillSince > 60) break;
    } else stillSince = 0;
  }
}

void turnToHeading(float target) {
  int tries = 0;
  for (; tries < TURN_MAX_TRIES; tries++) {
    updateHeading();
    if (fabs(wrapAngle(target - heading)) <= TURN_DONE_DEG) break;
    turnMove(target);
    waitTurnStill();
  }
  robotStop();
  Serial.print("Turn done: error ");
  Serial.print(wrapAngle(target - heading), 1);
  Serial.print(" deg, moves used: ");
  Serial.println(tries);
  pauseWithHeading(move_del);
}

void driveForward(float targetHeading, unsigned long ms = 1000, float manSPEED = 0, int x_time = move_del) {
  unsigned long start = millis();
  unsigned long lastPrint = 0;
  updateHeading();
  float err = wrapAngle(targetHeading - heading);

  bool stopAtHeading = fabs(err) > TOLERANCE;

  while (millis() - start < ms) {
    updateHeading();
    err = wrapAngle(targetHeading - heading);

    if (stopAtHeading && fabs(err) <= TOLERANCE) {
      Serial.println("Reached target heading - stopping");
      break;
    }

    float corr = 0;
    if (fabs(err) > DRIVE_DEADBAND) {
      corr = constrain(err * KP_DRIVE, -MAX_CORR, MAX_CORR);
    }

    if (manSPEED == 100) {
      motorMove(leftside,  1 + corr);
      motorMove(rightside, 1 - corr);
    } else {
      motorMove(leftside,  FORWARD_SPEED + corr);
      motorMove(rightside, FORWARD_SPEED - corr);
    }

    if (millis() - lastPrint > 200) {
      lastPrint = millis();
      Serial.print("Driving... heading: ");
      Serial.print(heading, 1);
      Serial.print("  error: ");
      Serial.println(err, 1);
    }
  }
  robotStop();
  pauseWithHeading(x_time);
}

void driveUntilDistance(float targetHeading, float stopCm, int index, float manSpeed) {
  unsigned long start = millis();
  unsigned long lastPing = 0;
  unsigned long lastPrint = 0;
  int closeCount = 0;
  float distance = -1;
  float lastValid = 999;
  float speed = manSpeed;
  updateHeading();

  while (true) {
    updateHeading();
    float err = wrapAngle(targetHeading - heading);

    float corr = 0;
    if (fabs(err) > DRIVE_DEADBAND) {
      corr = constrain(err * KP_DRIVE, -MAX_CORR, MAX_CORR);
    }

    motorMove(leftside,  speed + corr);
    motorMove(rightside, speed - corr);

    if (millis() - lastPing >= PING_INTERVAL_MS) {
      lastPing = millis();

      distance = readUltrasonicCm(index);   // ultrasonic: 0 bottom, 1 front-top, 2 right, 3 left

      // No echo (-1) is ignored: it does NOT count as "close" any more.
      // (It used to be turned into a fake 1 cm, which stopped the robot
      //  whenever the sensor missed two pings with something ~20-30 cm ahead.)
      if (distance > 0) {
        lastValid = distance;
      }

      // Slow down as the wall gets closer: manSpeed far away -> CREEP_SPEED at stopCm.
      // Uses the last GOOD reading (a missed ping can't bounce it back to full speed)
      // and speed is only ever allowed to go DOWN during the approach.
      if (lastValid < SLOW_START_CM) {
        float t = constrain((lastValid - stopCm) / (SLOW_START_CM - stopCm), 0.0, 1.0);
        float target = CREEP_SPEED + t * (manSpeed - CREEP_SPEED);
        speed = min(speed, target);
      }

      if (distance > 0) {                      // only real readings change the count
        if (distance <= stopCm + BRAKE_MARGIN_CM) closeCount++;
        else closeCount = 0;
      }

      if (closeCount >= CONFIRM_READINGS) {
        robotStop();
        Serial.print("wall is in front  (");
        Serial.print(distance, 1);
        Serial.println(" cm)");
        break;
      }

      if (index == 2) {
        bool rightwall = distance < 20;
        Serial.println(rightwall);
        if (!rightwall) { break; }
      }
    }

    if (DRIVE_TIMEOUT_MS > 0 && millis() - start > DRIVE_TIMEOUT_MS) {
      Serial.println("Drive timeout - stopping");
      break;
    }

    if (millis() - lastPrint > 200) {
      lastPrint = millis();
      //Serial.print("Driving... heading: ");
      //Serial.print(heading, 1);
      //Serial.print("  dist: ");
      //Serial.print(lastValid, 0);
      //Serial.print("  speed: ");
      //Serial.println(speed, 2);
    }
  }
  robotStop();
  pauseWithHeading(move_del);
}



// ======================================================
//  Relative turning (To-Do #1)
// ======================================================
// Instead of zeroing the IMU after every turn, we remember which way the
// robot is SUPPOSED to face (goalHeading) and turn relative to that.
// Same simplicity (turnR / turnL / turnAround, no angles to track), but the
// 0-2.5 deg left over from each turn is corrected on the next move instead of
// being baked in forever - after 10 turns a hard reset could be ~20 deg off.
//
// If turnR() actually turns LEFT on your robot, change this to -90.0.
const float RIGHT_TURN_DEG = 90.0;

float goalHeading = 0;              // the direction the robot should be facing

void setGoal(float h)  { goalHeading = wrapAngle(h); }
void resetDirection()  { resetHeading(); goalHeading = 0; }   // "current way = straight"

void turnR()      { setGoal(goalHeading + RIGHT_TURN_DEG);       turnToHeading(goalHeading); }
void turnL()      { setGoal(goalHeading - RIGHT_TURN_DEG);       turnToHeading(goalHeading); }
void turnAround() { setGoal(goalHeading + 2 * RIGHT_TURN_DEG);   turnToHeading(goalHeading); }

// Turn by any angle relative to where the robot should be facing.
// + = right, - = left (same direction as turnR / turnL).
//   turnBy(15);    15 deg more to the right
//   turnBy(-15);   15 deg back to the left
void turnBy(float deg) {
  setGoal(goalHeading + deg * (RIGHT_TURN_DEG > 0 ? 1 : -1));
  turnToHeading(goalHeading);
}

// Drive along goalHeading - no angle argument needed.
void forwardUntil(float stopCm, int sensor = FRONT_SENSOR, float speed = FORWARD_SPEED) {
  driveUntilDistance(goalHeading, stopCm, sensor, speed);
}
void forwardFor(unsigned long ms, unsigned long pauseAfter = move_del) {
  driveForward(goalHeading, ms, 0, pauseAfter);
}

// Right-wall following moved to WallFollow.h (uses the encoders).
