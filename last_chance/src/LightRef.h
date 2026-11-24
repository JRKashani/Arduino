#ifndef LIGHT_REF_H
#define LIGHT_REF_H

#include "SensorsCapsule.h"

/* Where the light is, from the two unmatched LDRs. Each one's darkest reading
   since the reset stands for the room light and is taken off, so what is left
   is the light itself, which both LDRs see about alike (2026-11-24 runs). */
void resetLightRef();                     // Stage 3 start, or a stage started by key
void updateLightRef(const SensorData &d); // every stage loop
bool lightRefUsable();                    // enough light above the room light
float lightBearing();                     // ln(left/right) of the light; positive = to the left

#endif  // LIGHT_REF_H
