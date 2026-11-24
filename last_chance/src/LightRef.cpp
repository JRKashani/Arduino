#include "LightRef.h"
#include "CourseScript.h"

namespace {
bool started = false;
int leftMin = 0;
int rightMin = 0;
int excess = 0;            // light above the room light, both LDRs
float bearing = 0.0f;      // low-passed
} // namespace

void resetLightRef() { started = false; }

void updateLightRef(const SensorData &d) {
  if (!started) {
    started = true;
    leftMin = d.ldrLeft;
    rightMin = d.ldrRight;
    bearing = 0.0f;
  }
  leftMin = min(leftMin, d.ldrLeft);
  rightMin = min(rightMin, d.ldrRight);
  const float left = d.ldrLeft - leftMin + LIGHT_REF_SOFT;
  const float right = d.ldrRight - rightMin + LIGHT_REF_SOFT;
  excess = (d.ldrLeft - leftMin) + (d.ldrRight - rightMin);
  bearing += LIGHT_REF_ALPHA * (logf(left / right) - bearing);
}

bool lightRefUsable() { return started && excess >= LIGHT_REF_MIN_EXCESS; }

float lightBearing() { return bearing; }
