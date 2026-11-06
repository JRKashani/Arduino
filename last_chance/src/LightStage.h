#ifndef LIGHT_STAGE_H
#define LIGHT_STAGE_H

#include "SensorsCapsule.h"

/* Stage 5: the light stands straight ahead of the wadi exit, so drive at it on
   a fixed heading and stop on the front range. The LDRs are only logged. */
void startLight(unsigned long now);
bool runLight(const SensorData &d, unsigned long now); // false when stopped

#endif  // LIGHT_STAGE_H
