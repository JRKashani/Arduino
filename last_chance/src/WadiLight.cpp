#include "WadiLight.h"
#include "CourseScript.h"

namespace {
bool baseSet = false;
float baseLog = 0.0f;
float logRatio = 0.0f;
int sum = 0;
} // namespace

void resetWadiLight() { baseSet = false; }

void updateWadiLight(const SensorData &d) {
  sum = d.ldrLeft + d.ldrRight;
  const float sample = logf((d.ldrLeft + 1.0f) / (d.ldrRight + 1.0f));
  if (!baseSet) { baseLog = logRatio = sample; baseSet = true; return; }
  logRatio += WADI_LIGHT_ALPHA * (sample - logRatio);
}

bool wadiLightUsable() { return baseSet && sum >= WADI_LIGHT_MIN_SUM; }

float wadiLightErr() { return baseSet ? logRatio - baseLog : 0.0f; }

// Light more to the left than on course means it turned right: steer left.
int wadiLightSteer() {
  return constrain((int)lround(WADI_LIGHT_GAIN * wadiLightErr()), -WADI_LIGHT_MAX_STEER, WADI_LIGHT_MAX_STEER);
}
