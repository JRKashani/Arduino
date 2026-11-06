#include "WadiStage.h"
#include "CourseScript.h"
#include "ImuCapsule.h"
#include "Log.h"
#include "MotionCapsule.h"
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
  slopeStartMs = flatSinceMs = now;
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

// Negative roll = right side low = riding the left slope, so steer right.
void steerOnRoll() {
  const int steer = steerFromRoll(rollFiltDeg, ROLL_CORRECTION_GAIN, WADI_ROLL_DEADBAND_DEG, WADI_MAX_STEER);
  driveContinuous(WADI_SPEED, steer);
  STAGE_LOG(
    Serial.print(F("WADI4 roll=")); Serial.print(rollFiltDeg, 1);
    Serial.print(F(" pitch=")); Serial.print(pitchFiltDeg, 1);
    Serial.print(F(" steer=")); Serial.println(steer));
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
  steerOnRoll();
  return true;
}
