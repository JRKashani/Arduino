#include "WadiStage.h"
#include "CourseScript.h"
#include "ImuCapsule.h"
#include "Log.h"
#include "MotionCapsule.h"
#include "LightRef.h"
#include <Control.h>

namespace {
float rollFiltDeg = 0.0f;
float pitchFiltDeg = 0.0f;
unsigned long rollMs = 0;
unsigned long tiltSinceMs = 0;
unsigned long flatSinceMs = 0;
unsigned long wadiStartMs = 0;
unsigned long slopeStartMs = 0;
bool tilted = false;
bool slopeSeen = false; // flat before the first slope is the approach, not the end
bool mouthTurn = false;
bool bankSeen = false;      // a bank (roll) met: head-on climbs no longer default left
float bankTurn = 0.0f;      // steer x s turned on the banks, not yet undone
unsigned long steerMs = 0;
unsigned long pivotStartMs = 0; // 0 = no pivot running
bool pivoting = false;
bool pivotArmed = true;         // cleared by a pivot, set again once the climb ends
int pivotDir = 0;               // the pivot's steer, fixed at its start

// Bumps swing the angles by several degrees; a slope holds them.
void updateRoll(unsigned long now) {
  const ADXL335Reading &imu = latestImuReading();
  const float alpha = min(1.0f, (now - rollMs) / 1000.0f / WADI_ROLL_TAU_S);
  rollMs = now;
  if (!imu.valid) return;
  rollFiltDeg += alpha * (imu.robotRollDeg - rollFiltDeg);
  pitchFiltDeg += alpha * (imu.robotPitchDeg - pitchFiltDeg);
}

// The robot meets the wadi nose first, so pitch shows it before roll does.
float tiltDeg() { return max(fabs(rollFiltDeg), fabs(pitchFiltDeg)); }

void beginSlopes(unsigned long now, const __FlashStringHelper *why) {
  slopeSeen = true;
  slopeStartMs = flatSinceMs = steerMs = now;
  Serial.print(F("WADI4 ")); Serial.println(why);
}

// Only the crossing time counts from the first slope; steering does not wait for it.
void watchForSlope(unsigned long now) {
  if (slopeSeen) return;
  if (tiltDeg() >= WADI_ENTRY_TILT_DEG) beginSlopes(now, F("first slope"));
  else if (now - wadiStartMs >= WADI_FIND_MAX_MS) beginSlopes(now, F("no slope yet"));
}

// From the wall end: bear right into the mouth, unless already on a slope.
bool bearingIntoMouth(unsigned long now) {
  if (!mouthTurn || now - wadiStartMs >= WADI_MOUTH_MS || tiltDeg() >= WADI_ENTRY_TILT_DEG) return false;
  driveContinuous(WADI_SPEED, WADI_MOUTH_STEER);
  return true;
}

// Flat legs inside the wadi are short, so flat only ends it after the known crossing time.
bool crossed(unsigned long now) {
  if (tiltDeg() >= WADI_FLAT_TILT_DEG) flatSinceMs = now;
  const unsigned long onSlopes = now - slopeStartMs;
  const bool flatNow = tiltDeg() < WADI_HANDOVER_TILT_DEG; // the Stage 5 sweep needs flat floor (user)
  if (onSlopes >= WADI_MAX_MS + (flatNow ? 0UL : WADI_FLAT_GRACE_MS)) {
    Serial.println(F("WADI4 crossing time up -> STAGE 5"));
    return true;
  }
  if (onSlopes < WADI_MIN_MS || now - flatSinceMs < WADI_FLAT_END_MS || !flatNow) return false;
  Serial.println(F("WADI4 flat after the slopes -> STAGE 5"));
  return true;
}

// Back on the flat: steer the other way until the bank turn is undone.
int timedUnwind(float dt) {
  if (fabs(bankTurn) < WADI_UNWIND_STEER * dt) { bankTurn = 0.0f; return 0; }
  const int steer = bankTurn > 0.0f ? -WADI_UNWIND_STEER : WADI_UNWIND_STEER;
  bankTurn += steer * dt;
  return steer;
}

// Negative roll = right side low = riding the left bank, so steer right.
// Climbing one (steep pitch) turns at full steer, whatever the roll.
// Head-on, with little roll: toward the light (user), else to the low side.
// The first bank is the right one (downhill left), so before any bank it turns left.
// The light straight ahead reads about -0.8 (the right LDR is stronger), so 0
// is to the left of the light: steering to 0 ended Stage 4 aimed right of it.
float lightAheadError() { return lightBearing() - WADI_LIGHT_AHEAD_BEARING; }

int headOnSteer() {
  int steer = rollFiltDeg > 0.0f ? WADI_MAX_STEER : -WADI_MAX_STEER;
  if (lightRefUsable())
    steer = constrain((int)lround(WADI_CLIMB_LIGHT_GAIN * lightAheadError()), -WADI_MAX_STEER, WADI_MAX_STEER);
  return bankSeen ? steer : max(steer, WADI_FIRST_CLIMB_LEFT_STEER);
}

// On a bank (positive roll = the right bank, downhill is left). Nose up: still
// climbing it, turn downhill. Level: along it, drift down. Nose down: coming
// off, turn back toward it so it leaves the bank lined up with the wadi (user).
int slopeSteer() {
  const float downhill = rollFiltDeg > 0.0f ? 1.0f : -1.0f;
  const float steer = downhill * (WADI_DOWNHILL_STEER - WADI_PITCH_GAIN * pitchFiltDeg);
  return constrain((int)lround(steer), -WADI_MAX_STEER, WADI_MAX_STEER);
}

int rollSteer(bool climbing) {
  if (climbing && fabs(rollFiltDeg) < WADI_CLIMB_ROLL_DEG) return headOnSteer();
  return slopeSteer();
}

// On the flat: toward the light; the remembered turn is the fallback in the dark.
int unwindSteer(float dt) {
  if (!lightRefUsable()) return timedUnwind(dt);
  bankTurn = 0.0f;
  return constrain((int)lround(WADI_LIGHT_GAIN * lightAheadError()), -WADI_LIGHT_MAX_STEER, WADI_LIGHT_MAX_STEER);
}

bool climbing() { return fabs(pitchFiltDeg) >= WADI_CLIMB_PITCH_DEG; }
bool noseUpClimb() { return pitchFiltDeg <= -WADI_CLIMB_PITCH_DEG; } // negative pitch = nose up

int pivotSteer(int steer) {
  if (steer == 0) steer = rollFiltDeg >= 0.0f ? 1 : -1; // downhill
  return steer > 0 ? WADI_PIVOT_STEER : -WADI_PIVOT_STEER;
}

// Climbing a bank: one committed pivot of about 135 deg (user, 2026-12-15),
// timed (no gyro), its direction fixed at the start: the roll swings as it
// turns. Ending on the nose coming down stopped some pivots too soon and let
// one spin 6.7 s. Then it drives on IMU steering; the next pivot needs the
// climb to end first, so the same slope cannot start a second one.
bool pivotDue(unsigned long now) {
  if (pivotStartMs != 0 && now - pivotStartMs < WADI_PIVOT_MS) return true;
  pivotStartMs = 0;
  if (!noseUpClimb()) { pivotArmed = true; return false; }
  if (!pivotArmed) return false;
  pivotArmed = false;
  pivotStartMs = now;
  pivotDir = pivotSteer(rollSteer(true));
  Serial.print(F("WADI4 pivot 135 deg ")); Serial.println(pivotDir > 0 ? F("left") : F("right"));
  return true;
}

int bankSteer(unsigned long now) {
  const float dt = min((now - steerMs) / 1000.0f, 0.2f); // a front-stop wait is not turning
  steerMs = now;
  const bool climb = climbing();
  if (!climb && fabs(rollFiltDeg) < WADI_BANK_ROLL_DEG) return unwindSteer(dt);
  const int steer = rollSteer(climb);
  if (fabs(rollFiltDeg) >= WADI_BANK_ROLL_DEG) bankSeen = true;
  bankTurn = constrain(bankTurn + steer * dt * WADI_UNWIND_FRACTION, -WADI_TURN_MAX, WADI_TURN_MAX);
  return steer;
}

void steerOnRoll(unsigned long now) {
  pivoting = pivotDue(now);
  if (pivoting) steerMs = now; // the pivot is not counted as bank turn
  const int steer = pivoting ? pivotDir : bankSteer(now);
  driveContinuous(pivoting ? 0 : WADI_SPEED, steer);
  STAGE_LOG(
    Serial.print(F("WADI4 roll=")); Serial.print(rollFiltDeg, 1);
    Serial.print(F(" pitch=")); Serial.print(pitchFiltDeg, 1);
    Serial.print(F(" steer=")); Serial.print(steer);
    Serial.print(F(" owed=")); Serial.print(bankTurn, 1);
    Serial.print(F(" light=")); Serial.println(lightBearing(), 2));
}
} // namespace

void resetWadiTilt() {
  rollFiltDeg = 0.0f;
  pitchFiltDeg = 0.0f;
  rollMs = millis();
  tilted = false;
}

bool wadiTiltConfirmed(unsigned long now) {
  updateRoll(now);
  const bool tiltedNow = tiltDeg() >= WADI_ENTRY_TILT_DEG;
  if (tiltedNow && !tilted) tiltSinceMs = now;
  tilted = tiltedNow;
  return tilted && now - tiltSinceMs >= WADI_TILT_CONFIRM_MS;
}

void startWadi(unsigned long now, bool atWallEnd) {
  wadiStartMs = flatSinceMs = rollMs = steerMs = now;
  slopeSeen = false;
  mouthTurn = atWallEnd;
  bankSeen = false;
  bankTurn = 0.0f;
  pivotStartMs = 0;
  pivoting = false;
  pivotArmed = true;
}

bool wadiPivoting(unsigned long now) { return pivotStartMs != 0 && now - pivotStartMs < WADI_PIVOT_MS; }

bool runWadi(unsigned long now) {
  updateRoll(now);
  watchForSlope(now);
  if (slopeSeen && crossed(now)) return false;
  if (bearingIntoMouth(now)) return true;
  steerOnRoll(now);
  return true;
}
