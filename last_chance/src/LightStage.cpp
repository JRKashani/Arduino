#include "LightStage.h"
#include "CourseScript.h"
#include "LightRef.h"
#include "LightSweep.h"
#include "Log.h"
#include "MotionCapsule.h"
#include "StageSensors.h"

namespace {
unsigned long phaseStartMs = 0;
bool aimed = false;

// Holding the ratio seen when aimed drifted: the room light's share shrinks as
// the light nears. The bearing has the room light taken off (LightRef).
int lightSteer() {
  if (!lightRefUsable()) return LIGHT5_STEER_TRIM;
  return LIGHT5_STEER_TRIM +
         constrain((int)lround(LIGHT5_LDR_GAIN * lightBearing()), -LIGHT5_LDR_MAX_STEER, LIGHT5_LDR_MAX_STEER);
}

// The target's face reads on both front sensors as it closes. Front-right far
// under the front is something else, off to the right: pass it on the left.
bool sideObstacle(const SensorData &d) {
  if (!diagWithin(d, LIGHT5_SIDE_CM)) return false;
  return !d.frontValid || d.rightDiagCm + LIGHT5_SIDE_GAP_CM <= frontNearCm(d);
}

bool atLight(const SensorData &d) {
  return frontWithin(d, LIGHT5_STOP_FRONT_CM) || diagWithin(d, LIGHT5_CONTACT_CM);
}

bool sweepDone(const SensorData &d, unsigned long now) {
  if (aimed) return true;
  if (!runLightSweep(d, now)) return false;
  aimed = true;
  phaseStartMs = now;
  Serial.println(F("LIGHT5 aimed at the brightest, driving"));
  return true;
}

bool finish(const __FlashStringHelper *why) {
  stopMotion();
  Serial.print(F("LIGHT5 ")); Serial.print(why); Serial.println(F(" -> STOP"));
  return false;
}

void logLight(const SensorData &d, int steer) {
  STAGE_LOG(
    Serial.print(F("LIGHT5 front=")); Serial.print(d.frontValid ? frontNearCm(d) : -1.0f, 1);
    Serial.print(F(" r45=")); Serial.print(d.rightDiagValid ? d.rightDiagCm : -1.0f, 1);
    Serial.print(F(" ldr=")); Serial.print(d.ldrLeft); Serial.print('/'); Serial.print(d.ldrRight);
    Serial.print(F(" steer=")); Serial.println(steer));
}
} // namespace

void startLight(unsigned long now) {
  phaseStartMs = now;
  aimed = false;
  startLightSweep(now);
}

bool runLight(const SensorData &d, unsigned long now) {
  if (!sweepDone(d, now)) return true;
  if (atLight(d)) return finish(F("at the light"));
  if (now - phaseStartMs >= LIGHT5_MAX_MS) return finish(F("timed out"));
  const int steer = sideObstacle(d) ? LIGHT5_SIDE_STEER : lightSteer();
  driveContinuous(LIGHT5_PWM, steer, MOTION_STRAIGHT_BIAS);
  logLight(d, steer);
  return true;
}
