#ifndef STAGE_SENSORS_H
#define STAGE_SENSORS_H

#include "DEFINE.h"
#include "SensorsCapsule.h"

// The median lags while closing, so the current front sample counts too.
inline float frontNearCm(const SensorData &d) {
  return min(d.frontCm, d.frontRawCm + ULTRASONIC_FRONT_FORWARD_OFFSET_CM);
}

inline bool frontWithin(const SensorData &d, float cm) {
  return d.frontValid && frontNearCm(d) <= cm;
}

inline bool diagWithin(const SensorData &d, float cm) {
  return d.rightDiagValid && d.rightDiagCm <= cm;
}

// A laser with no return is looking at open space or a glancing wall.
inline float cappedSideCm(bool valid, float cm, float capCm) {
  return valid ? min(cm, capCm) : capCm;
}

#endif  // STAGE_SENSORS_H
