#include "WadiStage.h"
#include "DEFINE.h"
#include "ImuCapsule.h"
#include "Log.h"
#include "MotionCapsule.h"
#include <Control.h>

namespace {
float rollFiltDeg = 0.0f;
unsigned long rollMs = 0;
unsigned long tiltSinceMs = 0;
unsigned long flatSinceMs = 0;
unsigned long wadiStartMs = 0;
bool tilted = false;

// Bumps swing roll by several degrees; a slope holds it.
void updateRoll(unsigned long now) {
  const ADXL335Reading &imu = latestImuReading();
  const float alpha = min(1.0f, (now - rollMs) / 1000.0f / WADI_ROLL_TAU_S);
  rollMs = now;
  if (imu.valid) rollFiltDeg += alpha * (imu.robotRollDeg - rollFiltDeg);
}

bool wadiFinished(unsigned long now) {
  if (fabs(rollFiltDeg) >= TILT_TOLERANCE_DEG) flatSinceMs = now;
  return now - flatSinceMs >= FLAT_DURATION_REQUIRED_MS ||
         now - wadiStartMs >= WADI_TIMEOUT_MS;
}
} // namespace

void resetWadiTilt() {
  rollFiltDeg = 0.0f;
  rollMs = millis();
  tilted = false;
}

bool wadiTiltConfirmed(unsigned long now) {
  updateRoll(now);
  const bool tiltedNow = fabs(rollFiltDeg) >= WADI_ENTRY_TILT_DEG;
  if (tiltedNow && !tilted) tiltSinceMs = now;
  tilted = tiltedNow;
  return tilted && now - tiltSinceMs >= WADI_TILT_CONFIRM_MS;
}

void startWadi(unsigned long now) {
  wadiStartMs = now;
  flatSinceMs = now;
  rollMs = now;
}

bool runWadi(unsigned long now) {
  updateRoll(now);
  if (wadiFinished(now)) {
    Serial.println(F("WADI4 flat or timed out -> STOP"));
    return false;
  }
  // Negative roll = right side low = riding the left slope, so steer right.
  const int steer = steerFromRoll(rollFiltDeg, ROLL_CORRECTION_GAIN,
                                  WADI_ROLL_DEADBAND_DEG, WADI_MAX_STEER);
  driveContinuous(STAGE4_CLIMB_SPEED, steer);
  STAGE_LOG(
    Serial.print(F("WADI4 roll=")); Serial.print(rollFiltDeg, 1);
    Serial.print(F(" steer=")); Serial.println(steer));
  return true;
}
