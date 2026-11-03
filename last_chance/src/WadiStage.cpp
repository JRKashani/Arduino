#include "WadiStage.h"
#include "DEFINE.h"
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
bool tilted = false;
bool slopeSeen = false; // flat before the first slope is the approach, not the end
bool crossed = false;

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

bool wadiFinished(unsigned long now) {
  if (!slopeSeen) return now - wadiStartMs >= WADI_APPROACH_MAX_MS;
  if (tiltDeg() >= TILT_TOLERANCE_DEG) flatSinceMs = now;
  return now - flatSinceMs >= FLAT_DURATION_REQUIRED_MS ||
         now - wadiStartMs >= WADI_TIMEOUT_MS;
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

void startWadi(unsigned long now) {
  wadiStartMs = now;
  flatSinceMs = now;
  rollMs = now;
  slopeSeen = false;
  crossed = false;
}

bool wadiCrossed() { return crossed; }

bool runWadi(unsigned long now) {
  updateRoll(now);
  if (!slopeSeen && tiltDeg() >= WADI_ENTRY_TILT_DEG) {
    slopeSeen = true;
    flatSinceMs = now;
    Serial.println(F("WADI4 first slope"));
  }
  if (wadiFinished(now)) {
    crossed = slopeSeen && now - flatSinceMs >= FLAT_DURATION_REQUIRED_MS;
    Serial.println(crossed ? F("WADI4 flat after the slopes -> done")
                           : (slopeSeen ? F("WADI4 timed out -> STOP") : F("WADI4 no slope -> STOP")));
    return false;
  }
  if (!slopeSeen) { driveContinuous(STAGE4_CLIMB_SPEED, WADI_ENTRY_STEER); return true; }
  // Negative roll = right side low = riding the left slope, so steer right.
  const int steer = steerFromRoll(rollFiltDeg, ROLL_CORRECTION_GAIN,
                                  WADI_ROLL_DEADBAND_DEG, WADI_MAX_STEER);
  driveContinuous(STAGE4_CLIMB_SPEED, steer);
  STAGE_LOG(
    Serial.print(F("WADI4 roll=")); Serial.print(rollFiltDeg, 1);
    Serial.print(F(" steer=")); Serial.println(steer));
  return true;
}
