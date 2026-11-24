#include "WadiStage.h"
#include "CourseScript.h"
#include "ImuCapsule.h"
#include "Log.h"
#include "MotionCapsule.h"
#include "SensorsCapsule.h"
#include "WadiLight.h"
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
float bankTurn = 0.0f;      // steer x s turned on the banks, not yet undone
unsigned long steerMs = 0;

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
  bankTurn = 0.0f;
  resetWadiLight();
  Serial.print(F("WADI4 ")); Serial.println(why);
}

// Wall end to the first slope: bear right into the mouth, then straight.
void findSlope(unsigned long now) {
  if (tiltDeg() >= WADI_ENTRY_TILT_DEG) { beginSlopes(now, F("first slope")); return; }
  if (now - wadiStartMs >= WADI_FIND_MAX_MS) { beginSlopes(now, F("no slope yet, steering on roll anyway")); return; }
  const bool bearing = mouthTurn && now - wadiStartMs < WADI_MOUTH_MS;
  driveContinuous(WADI_SPEED, bearing ? WADI_MOUTH_STEER : 0);
}

// Flat legs inside the wadi are short, so flat only ends it after the known crossing time.
bool crossed(unsigned long now) {
  if (tiltDeg() >= TILT_TOLERANCE_DEG) flatSinceMs = now;
  const unsigned long onSlopes = now - slopeStartMs;
  if (onSlopes >= WADI_MAX_MS) { Serial.println(F("WADI4 crossing time up -> STAGE 5")); return true; }
  if (onSlopes < WADI_MIN_MS || now - flatSinceMs < WADI_FLAT_END_MS) return false;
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
int rollSteer(bool climbing) {
  if (climbing) return rollFiltDeg > 0.0f ? WADI_MAX_STEER : -WADI_MAX_STEER;
  return steerFromRoll(rollFiltDeg, ROLL_CORRECTION_GAIN, WADI_ROLL_DEADBAND_DEG, WADI_MAX_STEER);
}

// The light knows the heading; the remembered turn is the fallback in the dark.
int unwindSteer(float dt) {
  if (!wadiLightUsable()) return timedUnwind(dt);
  bankTurn = 0.0f;
  return wadiLightSteer();
}

int bankSteer(unsigned long now) {
  const float dt = min((now - steerMs) / 1000.0f, 0.2f); // a front-stop wait is not turning
  steerMs = now;
  const bool climbing = fabs(pitchFiltDeg) >= WADI_CLIMB_PITCH_DEG;
  if (fabs(rollFiltDeg) <= WADI_ROLL_DEADBAND_DEG) return climbing ? 0 : unwindSteer(dt);
  const int steer = rollSteer(climbing);
  bankTurn = constrain(bankTurn + steer * dt * WADI_UNWIND_FRACTION, -WADI_TURN_MAX, WADI_TURN_MAX);
  return steer;
}

void steerOnRoll(unsigned long now) {
  const int steer = bankSteer(now);
  driveContinuous(WADI_SPEED, steer);
  STAGE_LOG(
    Serial.print(F("WADI4 roll=")); Serial.print(rollFiltDeg, 1);
    Serial.print(F(" pitch=")); Serial.print(pitchFiltDeg, 1);
    Serial.print(F(" steer=")); Serial.print(steer);
    Serial.print(F(" owed=")); Serial.print(bankTurn, 1);
    Serial.print(F(" light=")); Serial.println(wadiLightErr(), 2));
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
  wadiStartMs = flatSinceMs = rollMs = now;
  slopeSeen = false;
  mouthTurn = atWallEnd;
}

bool runWadi(unsigned long now) {
  updateRoll(now);
  if (!slopeSeen) { findSlope(now); return true; }
  if (crossed(now)) return false;
  updateWadiLight(latestSensorData());
  steerOnRoll(now);
  return true;
}
