#include "WallStage.h"
#include "CourseScript.h"
#include "Log.h"
#include "MotionCapsule.h"
#include "StageManager.h"
#include "WadiStage.h"
#include <Control.h>

namespace {
// Script position: wall ends count only once the inner corner is behind.
unsigned long wallStartMs = 0;
unsigned long cornerLastMs = 0;
bool armed = false;
bool endReached = false;
bool innerSeen = false;    // the front came within WALL_INNER_FRONT_CM
float iSteer = 0.0f;       // learned steer toward the wall that holds the line
int cornerHeld = 0;        // last corner steer, held through front dropouts
unsigned long cornerSeenMs = 0;
unsigned long resumedMs = 0;
bool resumed = false;      // a recovery just ended: no steering toward the wall yet
// Following state, reset after a recovery.
bool acquired = false;     // wall read close since the start or the last recovery
bool cornerActive = false; // inside-corner steering on
bool derivInit = false;
float prevErrorMm = 0.0f;
unsigned long prevDerivMs = 0;
float dErrFilt = 0.0f;     // low-passed approach rate, mm/s
int lastSteer = 0;
unsigned long lastSteerMs = 0;
unsigned long usableMs = 0;
unsigned long validMs = 0;
unsigned long farSinceMs = 0;
uint8_t farCount = 0;

void resetFollow(unsigned long now) {
  acquired = false;
  cornerActive = false;
  cornerHeld = 0;
  derivInit = false;
  dErrFilt = 0.0f;
  lastSteer = 0;
  lastSteerMs = now;
  usableMs = validMs = farSinceMs = now;
  farCount = 0;
}

// The raw reading reacts at once; the filtered one lags by several samples.
// A no-target code is a glancing beam, not a far wall.
bool rightReadsFar(const SensorData &d) {
  return d.rightRawMm >= WALL_END_RAW_MM && d.rightRawMm < LASER_NO_TARGET_MM;
}

bool rightUsable(const SensorData &d) { return d.rightWallValid && !rightReadsFar(d); }

void updateAcquired(const SensorData &d) {
  if (acquired || !rightUsable(d) || d.rightWallCm > WALL_ACQUIRE_CM) return;
  acquired = true;
  Serial.println(F("WALL3 wall found"));
}

// The funnel exit leaves the robot angled with the wall far: ease toward it.
float wallErrorMm(const SensorData &d) {
  if (!rightUsable(d)) return WALL_LOST_ERR_MM;
  const float errorMm = d.rightWallCm * 10.0f - (float)RIGHT_WALL_FOLLOW_TARGET_MM;
  if (armed) return min(errorMm, WALL_ARMED_ERR_CAP_MM);
  return constrain(errorMm, -WALL_ERR_CAP_MM, acquired ? WALL_ERR_CAP_MM : WALL_LOST_ERR_MM);
}

// A wall closing in ahead (nose) or ahead-right (45 deg) steers away early.
// The 45 deg one only with a wall ahead too: alone it fired along the straight
// wall (r45 11-15, front none) and held the robot at 20 cm. None once armed.
int cornerSteer(const SensorData &d) {
  const bool wallAhead = d.frontValid && d.frontCm <= CORNER_FRONT_START_CM;
  const int front = d.frontValid
      ? rampByProximity(d.frontCm, CORNER_FRONT_START_CM, CORNER_FRONT_FULL_CM, CORNER_MAX_STEER) : 0;
  const int diag = d.rightDiagValid && wallAhead && !armed
      ? rampByProximity(d.rightDiagCm, CORNER_R45_START_CM, CORNER_R45_FULL_CM, CORNER_MAX_STEER) : 0;
  return max(front, diag);
}

// The nose swings along the corner wall and loses its echo while the
// front-right still sees that wall close: the corner is not passed yet, so the
// PD must not steer back into it. Holding the full corner turn here instead
// over-turned it (user, 2026-12-13 untethered): it then drifted off the wall.
bool cornerWallBeside(const SensorData &d) {
  return !d.frontValid && d.rightDiagValid && d.rightDiagCm <= WALL_CORNER_DIAG_HOLD_CM;
}

// A clear front (valid and far) ends the turn at once; a dropout does not.
int heldCorner(const SensorData &d, int corner, unsigned long now) {
  if (corner > 0) { cornerHeld = corner; cornerSeenMs = now; return corner; }
  const bool frontClear = d.frontValid && d.frontCm > CORNER_FRONT_START_CM;
  if (frontClear || now - cornerSeenMs >= WALL_CORNER_HOLD_MS) cornerHeld = 0;
  return cornerHeld;
}

// The front-right corner of the robot near the wall: steer away, no reverse.
int diagGuard(const SensorData &d) {
  if (!d.rightDiagValid) return 0;
  return rampByProximity(d.rightDiagCm, WALL_DIAG_GUARD_START_CM, WALL_DIAG_GUARD_FULL_CM, WALL_DIAG_GUARD_STEER);
}

void updateArmed(const SensorData &d, int corner, unsigned long now) {
  if (corner > 0) cornerLastMs = now;
  if (d.frontValid && d.frontCm <= WALL_INNER_FRONT_CM) innerSeen = true;
  if (armed) return;
  const unsigned long elapsed = now - wallStartMs;
  if (elapsed < WALL_ARM_MAX_MS &&
      (!innerSeen || elapsed < WALL_ARM_MIN_MS || now - cornerLastMs < WALL_CORNER_QUIET_MS)) return;
  armed = true;
  Serial.print(F("WALL3 armed: inner corner behind after ")); Serial.print(elapsed);
  Serial.println(F("ms"));
}

// Leaving the inner corner the left yaw sweeps the laser out for up to a
// second, so a far reading during a left turn must last before it counts.
bool wallEnded(const SensorData &d, unsigned long now) {
  if (d.rightWallValid) validMs = now;
  const bool far = rightReadsFar(d);
  if (!far) farSinceMs = now;
  farCount = far && farCount < 255 ? farCount + 1 : 0;
  const bool confirmed = lastSteer > 0 ? now - farSinceMs >= WALL_END_LEFT_HOLD_MS
                                       : farCount >= WALL_LOST_CONFIRM_COUNT;
  return confirmed || now - validMs >= WALL_INVALID_HOLD_MS;
}

void updateDerivative(float errorMm, float maxRate, unsigned long now) {
  if (!derivInit) {
    derivInit = true;
    prevErrorMm = errorMm;
    prevDerivMs = now;
    dErrFilt = 0.0f;
  } else if (now - prevDerivMs >= WALL_FOLLOW_DERIV_INTERVAL_MS) {
    const float dt = (now - prevDerivMs) / 1000.0f;
    const float raw = constrain((errorMm - prevErrorMm) / dt, -maxRate, maxRate);
    dErrFilt = WALL_FOLLOW_DERIV_LPF_ALPHA * raw + (1.0f - WALL_FOLLOW_DERIV_LPF_ALPHA) * dErrFilt;
    prevErrorMm = errorMm;
    prevDerivMs = now;
  }
}

// Positive steer goes away from the right wall, so a far wall (error > 0) needs
// negative steer. Dead-zone help only while correcting the distance.
int pdSteer(float errorMm, unsigned long now) {
  const int planned = adjustedSpeed(DRIVE_SPEED);
  const float scale = speedGainScale(planned, DRIVE_SPEED, WALL_GAIN_SCALE_MIN, WALL_GAIN_SCALE_MAX);
  updateDerivative(errorMm, WALL_FOLLOW_DERR_MAX_MMPS * max(planned, DRIVE_SPEED) / DRIVE_SPEED, now);
  const int corr = steerFromPD(errorMm, dErrFilt, WALL_FOLLOW_GAIN * scale,
                               WALL_FOLLOW_DERIV_GAIN * scale, WALL_FOLLOW_MAX_STEER,
                               WALL_FOLLOW_DEADBAND_MM);
  return fabs(errorMm) > WALL_FOLLOW_DEADBAND_MM ? compensateDeadzone(-corr, STEER_DEADZONE_COMP) : -corr;
}

void logCorner(const SensorData &d, int corner) {
  if ((corner > 0) == cornerActive) return;
  cornerActive = corner > 0;
  if (!cornerActive) { Serial.println(F("WALL3 corner cleared")); return; }
  Serial.print(F("WALL3 inside corner ahead: front="));
  if (d.frontValid) Serial.print(d.frontCm, 1); else Serial.print(F("--"));
  Serial.print(F("cm r45="));
  if (d.rightDiagValid) Serial.print(d.rightDiagCm, 1); else Serial.print(F("--"));
  Serial.println(F("cm"));
}

void logFollow(const SensorData &d, float errorMm, int corner, int speed) {
  STAGE_LOG(
    Serial.print(F("WALL3 rWall=")); Serial.print(d.rightWallCm, 1);
    Serial.print(F("cm err=")); Serial.print(errorMm, 0);
    Serial.print(F("mm dErr=")); Serial.print(dErrFilt, 0);
    Serial.print(F(" steer=")); Serial.print(lastSteer);
    Serial.print(F(" crn=")); Serial.print(corner);
    Serial.print(F(" i=")); Serial.print(iSteer, 1);
    Serial.print(F(" spd=")); Serial.print(speed);
    Serial.print(F(" armed=")); Serial.println(armed));
}

// While a corner is ahead the more-away command wins, so the D term cannot
// cancel the turn; with none, PD alone, so it can still steer toward the wall.
// Only on a plain stretch of wall: not in a corner or just after a recovery.
void updateIntegral(const SensorData &d, float errorMm, bool plain, unsigned long now) {
  if (!plain || !acquired || !rightUsable(d) || fabs(errorMm) > WALL_I_BAND_MM) return;
  const float dt = min((now - lastSteerMs) / 1000.0f, 0.2f);
  iSteer = constrain(iSteer - WALL_KI * errorMm * dt, -WALL_I_MAX, WALL_I_MAX);
}

void followWall(const SensorData &d, int corner, unsigned long now) {
  const float errorMm = wallErrorMm(d);
  const bool holding = resumed && now - resumedMs < WALL_RESUME_NO_RIGHT_MS;
  updateIntegral(d, errorMm, corner == 0 && !holding, now);
  int pd = pdSteer(errorMm, now) + (int)lround(iSteer);
  if (holding || cornerWallBeside(d)) pd = max(pd, 0); // angled at a wall: never toward it
  const bool fallingAway = armed && errorMm >= WALL_ARMED_ERR_CAP_MM;
  if (fallingAway) pd = max(pd, -WALL_ARMED_MAX_IN_STEER); // past the wall end, not round it
  const int away = max(corner, diagGuard(d));
  const int target = constrain(away > 0 ? max(pd, away) : pd,
                               -WALL_FOLLOW_MAX_STEER, WALL_FOLLOW_MAX_STEER);
  lastSteer = slewLimit(lastSteer, target, WALL_FOLLOW_STEER_SLEW_PER_S, (now - lastSteerMs) / 1000.0f);
  lastSteerMs = now;
  logCorner(d, corner);
  const int speed = scaleSpeedBySteer(DRIVE_SPEED, WALL_FOLLOW_MIN_SPEED, lastSteer, WALL_FOLLOW_MAX_STEER);
  driveContinuous(speed, lastSteer);
  logFollow(d, errorMm, corner, speed);
}

uint8_t toWadi(bool atEnd, const __FlashStringHelper *why) {
  endReached = atEnd;
  Serial.print(F("WALL3 ")); Serial.print(why); Serial.println(F(" -> STAGE 4"));
  return STAGE_WADI;
}
} // namespace

void startWall(unsigned long now) {
  wallStartMs = cornerLastMs = now;
  armed = false;
  endReached = false;
  resumed = false;
  innerSeen = false;
  iSteer = 0.0f;
  resetFollow(now);
  resetWadiTilt();
}

// A recovery means something was in the way: the corner is not behind yet.
void resumeWall(unsigned long now) {
  resetFollow(now);
  cornerLastMs = resumedMs = now;
  resumed = true;
}

bool wallEndReached() { return endReached; }

uint8_t runWall(const SensorData &d, unsigned long now) {
  if (wadiTiltConfirmed(now)) return toWadi(false, F("sustained tilt"));
  const int corner = heldCorner(d, cornerSteer(d), now);
  updateArmed(d, corner, now);
  updateAcquired(d);
  const bool ended = wallEnded(d, now);
  if (armed && ended) return toWadi(true, F("wall end"));
  if (now - wallStartMs >= WALL_MAX_MS) return toWadi(true, F("wall time up"));
  if (rightUsable(d)) usableMs = now;
  else if (corner == 0 && now - usableMs < WALL_INVALID_HOLD_MS) return STAGE_WALL; // keep the last command
  followWall(d, corner, now);
  return STAGE_WALL;
}
