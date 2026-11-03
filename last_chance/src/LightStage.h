#ifndef LIGHT_STAGE_H
#define LIGHT_STAGE_H

#include "SensorsCapsule.h"

/* Stage 5: sweep for the brightest heading, drive at the light, stop short of its pole. */
void startLight(unsigned long now);
bool runLight(const SensorData &d, unsigned long now); // false when stopped

#endif  // LIGHT_STAGE_H
