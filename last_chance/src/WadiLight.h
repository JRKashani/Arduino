#ifndef WADI_LIGHT_H
#define WADI_LIGHT_H

#include "SensorsCapsule.h"

/* The light beyond the wadi as a compass (user's idea, 2026-11-24). The LDRs
   are unmatched, so only the change of ln(left/right) from the first slope,
   where the robot points down the wadi, counts. */
void resetWadiLight();                     // the next reading is "on course"
void updateWadiLight(const SensorData &d); // every loop in Stage 4
bool wadiLightUsable();                    // bright enough to steer by
float wadiLightErr();                      // positive: light now more to the left
int wadiLightSteer();                      // back toward the on-course reading

#endif  // WADI_LIGHT_H
