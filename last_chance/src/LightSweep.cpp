#include "LightSweep.h"
#include "CourseScript.h"
#include "MotionCapsule.h"

namespace {
enum class Phase : uint8_t { Right, Scan, Back, Done };
Phase phase = Phase::Done;
unsigned long phaseMs = 0;
unsigned long backMs = 0;
long bestSum = -1;
unsigned long bestAtMs = 0;

void enter(Phase next, unsigned long now) {
  phase = next;
  phaseMs = now;
}

// Positive steer pivots left.
bool pivotFor(unsigned long elapsed, unsigned long ms, int steer) {
  if (elapsed >= ms) return false;
  driveContinuous(0, steer);
  return true;
}

void scanSample(const SensorData &d, unsigned long elapsed) {
  const long sum = (long)d.ldrLeft + d.ldrRight;
  if (sum <= bestSum) return;
  bestSum = sum;
  bestAtMs = elapsed;
}

// The last sample can land past the scan time: an unsigned back time of
// -8 ms spun it for ever (2026-11-24).
void endScan(unsigned long now) {
  bestAtMs = min(bestAtMs, 2UL * LIGHT5_SWEEP_HALF_MS);
  // The scan turns left and the LDRs lag, so the peak is logged late: back further right.
  backMs = 2UL * LIGHT5_SWEEP_HALF_MS - bestAtMs + LIGHT5_SCAN_LAG_MS;
  Serial.print(F("LIGHT5 brightest ")); Serial.print(bestSum);
  Serial.print(F(" at ")); Serial.print(bestAtMs);
  Serial.print(F("ms of the scan, back ")); Serial.print(backMs); Serial.println(F("ms"));
  enter(Phase::Back, now);
}
// The timed back pivot can stop short of the peak: past its time it goes on
// while the light is still clearly under the peak, for a bounded extra time.
unsigned long backLimitMs(const SensorData &d, unsigned long elapsed) {
  const long sum = (long)d.ldrLeft + d.ldrRight;
  const bool stoppedShort = elapsed >= backMs && sum < LIGHT5_BACK_PEAK_FRACTION * bestSum;
  return stoppedShort ? backMs + LIGHT5_BACK_EXTRA_MAX_MS : backMs;
}
} // namespace

void startLightSweep(unsigned long now) {
  bestSum = -1;
  bestAtMs = 0;
  enter(Phase::Right, now);
}

bool runLightSweep(const SensorData &d, unsigned long now) {
  const unsigned long elapsed = now - phaseMs;
  switch (phase) {
    case Phase::Right:
      if (!pivotFor(elapsed, LIGHT5_SWEEP_HALF_MS, -LIGHT5_SWEEP_STEER)) enter(Phase::Scan, now);
      return false;
    case Phase::Scan:
      scanSample(d, elapsed);
      if (!pivotFor(elapsed, 2UL * LIGHT5_SWEEP_HALF_MS, LIGHT5_SWEEP_STEER)) endScan(now);
      return false;
    case Phase::Back:
      if (!pivotFor(elapsed, backLimitMs(d, elapsed), -LIGHT5_SWEEP_STEER)) { stopMotion(); enter(Phase::Done, now); }
      return false;
    default:
      return true;
  }
}
