#include "LightStage.h"
#include "DEFINE.h"
#include "Log.h"
#include "MotionCapsule.h"
#include <Control.h>

namespace {
enum class LightPhase : uint8_t { SweepRight, SweepLeft, Return, Drive };
LightPhase phase = LightPhase::SweepRight;
unsigned long lightStartMs = 0;
unsigned long phaseStartMs = 0;
int peakSum = 0;
int lowSum = 0;
int balance = -LIGHT_SENSOR_OFFSET; // L - R that means "light straight ahead"

// The median lags while closing, so the current sample counts too.
bool lightReached(const SensorData &d) {
  const bool frontClose = d.frontValid &&
      min(d.frontCm, d.frontRawCm + ULTRASONIC_FRONT_FORWARD_OFFSET_CM) <= LIGHT_STOP_FRONT_CM;
  return frontClose || (d.rightDiagValid && d.rightDiagCm <= LIGHT_STOP_DIAG_CM);
}

int lightSum(const SensorData &d) { return d.ldrLeft + d.ldrRight; }

void beginPhase(LightPhase next, unsigned long now) {
  phase = next;
  phaseStartMs = now;
}

void trackPeak(const SensorData &d) {
  const int sum = lightSum(d);
  if (sum > peakSum) peakSum = sum;
  if (sum < lowSum) lowSum = sum;
}

bool atPeak(const SensorData &d) {
  return lightSum(d) >= peakSum - LIGHT_PEAK_MARGIN * (peakSum - lowSum);
}

// Facing the lamp, L - R is the balance: it absorbs the sensor mismatch in this light.
void startDrive(const SensorData &d, unsigned long now) {
  const bool found = peakSum - lowSum >= LIGHT_SCAN_MIN_RANGE;
  balance = found ? d.ldrLeft - d.ldrRight : -LIGHT_SENSOR_OFFSET;
  beginPhase(LightPhase::Drive, now);
  Serial.print(found ? F("LIGHT5 facing the light, balance=") : F("LIGHT5 no lamp in the sweep, balance="));
  Serial.print(balance); Serial.print(F(" peak=")); Serial.print(peakSum);
  Serial.print(F(" low=")); Serial.println(lowSum);
}

// Right, then left across the start heading, then back right to the brightest point.
void runSweep(const SensorData &d, unsigned long now) {
  const unsigned long elapsed = now - phaseStartMs;
  trackPeak(d);
  if (phase == LightPhase::SweepRight && elapsed >= LIGHT_SCAN_HALF_MS) {
    beginPhase(LightPhase::SweepLeft, now);
  } else if (phase == LightPhase::SweepLeft && elapsed >= 2 * LIGHT_SCAN_HALF_MS) {
    beginPhase(LightPhase::Return, now);
  } else if (phase == LightPhase::Return && (atPeak(d) || elapsed >= 2 * LIGHT_SCAN_HALF_MS)) {
    stopMotion();
    startDrive(d, now);
    return;
  }
  driveContinuous(0, phase == LightPhase::SweepLeft ? LIGHT_SCAN_STEER : -LIGHT_SCAN_STEER);
}

void driveToLight(const SensorData &d) {
  const int diff = d.ldrLeft - d.ldrRight - balance;
  const int steer = steerFromLight(diff, LIGHT_DIFFERENCE_TOLERANCE, LIGHT_STEER_GAIN, LIGHT_MAX_STEER);
  driveContinuous(LIGHT_SPEED, steer);
  STAGE_LOG(
    Serial.print(F("LIGHT5 L=")); Serial.print(d.ldrLeft);
    Serial.print(F(" R=")); Serial.print(d.ldrRight);
    Serial.print(F(" diff=")); Serial.print(diff);
    Serial.print(F(" steer=")); Serial.println(steer));
}
} // namespace

void startLight(unsigned long now) {
  lightStartMs = now;
  peakSum = 0;
  lowSum = 2047;
  balance = -LIGHT_SENSOR_OFFSET;
  beginPhase(LightPhase::SweepRight, now);
}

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
  if (phase == LightPhase::Drive) driveToLight(d);
  else runSweep(d, now);
  return true;
}
