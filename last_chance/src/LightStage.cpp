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
bool closeSeen = false;     // the front read the light close
float aimBearing = 0.0f;    // the bearing when the sweep aimed it: straight ahead

// The bearing (room light taken off, LightRef) still read -0.8 straight after a
// good aim, so it swung right and bowed in. Ahead is the bearing at the aim.
int lightSteer() {
  if (!lightRefUsable()) return LIGHT5_STEER_TRIM;
  const float err = lightBearing() - aimBearing;
  const float gain = err < 0.0f ? LIGHT5_LDR_GAIN * LIGHT5_RIGHT_WEIGHT : LIGHT5_LDR_GAIN; // right LDR brighter: turn right harder
  return LIGHT5_STEER_TRIM +
         constrain((int)lround(gain * err), -LIGHT5_LDR_MAX_STEER, LIGHT5_LDR_MAX_STEER);
}

// The target's face reads on both front sensors as it closes. Front-right far
// under the front is something else, off to the right: pass it on the left.
bool sideObstacle(const SensorData &d) {
  if (!diagWithin(d, LIGHT5_SIDE_CM)) return false;
  return !d.frontValid || d.rightDiagCm + LIGHT5_SIDE_GAP_CM <= frontNearCm(d);
}

// Very close and at an angle the front echo drops out (it hit the light at
// 22.2 cm with no stop), so losing it once close counts too.
bool atLight(const SensorData &d) {
  if (frontWithin(d, LIGHT5_CLOSE_CM)) closeSeen = true;
  return frontWithin(d, LIGHT5_STOP_FRONT_CM) || diagWithin(d, LIGHT5_CONTACT_CM) ||
         (closeSeen && !d.frontValid);
}

bool sweepDone(const SensorData &d, unsigned long now) {
  if (aimed) return true;
  if (!runLightSweep(d, now)) return false;
  aimed = true;
  aimBearing = lightBearing();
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
  closeSeen = false;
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
