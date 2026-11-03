#include "LightStage.h"
#include "DEFINE.h"
#include "Log.h"
#include "MotionCapsule.h"
#include <Control.h>

namespace {
unsigned long lightStartMs = 0;

// The median lags while closing, so the current sample counts too.
bool lightReached(const SensorData &d) {
  const bool frontClose = d.frontValid &&
      min(d.frontCm, d.frontRawCm + ULTRASONIC_FRONT_FORWARD_OFFSET_CM) <= LIGHT_STOP_FRONT_CM;
  return frontClose || (d.rightDiagValid && d.rightDiagCm <= LIGHT_STOP_DIAG_CM);
}
} // namespace

void startLight(unsigned long now) { lightStartMs = now; }

bool runLight(const SensorData &d, unsigned long now) {
  if (lightReached(d)) {
    stopMotion();
    Serial.println(F("LIGHT5 at the light -> STOP"));
    return false;
  }
  if (now - lightStartMs >= LIGHT_TIMEOUT_MS) {
    stopMotion();
    Serial.println(F("LIGHT5 timed out -> STOP"));
    return false;
  }
  // The right LDR reads higher in ambient light; the offset levels them.
  const int diff = d.ldrLeft - d.ldrRight + LIGHT_SENSOR_OFFSET;
  const int steer = steerFromLight(diff, LIGHT_DIFFERENCE_TOLERANCE, LIGHT_STEER_GAIN, LIGHT_MAX_STEER);
  driveContinuous(LIGHT_SPEED, steer);
  STAGE_LOG(
    Serial.print(F("LIGHT5 L=")); Serial.print(d.ldrLeft);
    Serial.print(F(" R=")); Serial.print(d.ldrRight);
    Serial.print(F(" diff=")); Serial.print(diff);
    Serial.print(F(" steer=")); Serial.println(steer));
  return true;
}
