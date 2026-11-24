#ifndef LIGHT_SWEEP_H
#define LIGHT_SWEEP_H

#include "SensorsCapsule.h"

/* Stage 5 start: pivot right, scan left across the front while summing both
   LDRs, then pivot back to the brightest direction. The sum does not care that
   the two LDRs are unmatched. No gyro: angles are by time. */
void startLightSweep(unsigned long now);
bool runLightSweep(const SensorData &d, unsigned long now); // true once aimed

#endif  // LIGHT_SWEEP_H
