#include "FunnelHeading.h"
#include "CourseScript.h"
#include "StageSensors.h"

namespace {
bool started = false;
float offsetCm = 0.0f;
float prevOffsetCm = 0.0f;
unsigned long prevMs = 0;
float rateCmS = 0.0f;
} // namespace

void resetFunnelHeading() {
  started = false;
  rateCmS = 0.0f;
}

void updateFunnelHeading(const SensorData &d, unsigned long now) {
  offsetCm = cappedSideCm(d.leftWallValid, d.leftWallCm, FUNNEL_SIDE_CAP_CM) -
             cappedSideCm(d.rightWallValid, d.rightWallCm, FUNNEL_SIDE_CAP_CM);
  if (!started) {
    started = true;
    prevOffsetCm = offsetCm;
    prevMs = now;
    return;
  }
  if (now - prevMs < FUNNEL_RATE_INTERVAL_MS) return;
  const float raw = (offsetCm - prevOffsetCm) * 1000.0f / (now - prevMs);
  rateCmS += FUNNEL_RATE_ALPHA * (constrain(raw, -FUNNEL_RATE_MAX_CMS, FUNNEL_RATE_MAX_CMS) - rateCmS);
  prevOffsetCm = offsetCm;
  prevMs = now;
}

float funnelOffsetCm() { return offsetCm; }
float funnelRateCmS() { return rateCmS; }
