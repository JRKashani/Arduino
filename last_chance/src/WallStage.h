#ifndef WALL_STAGE_H
#define WALL_STAGE_H

#include "SensorsCapsule.h"

/* Stage 3: follow the right wall through its one inner corner. The first wall
   end after that corner is the wadi mouth, and any sustained tilt is the wadi. */
void startWall(unsigned long now);
void resumeWall(unsigned long now);   // after a recovery: keeps the script position
uint8_t runWall(const SensorData &d, unsigned long now); // STAGE_WALL or STAGE_WADI
bool wallEndReached();                // after STAGE_WADI: at the wall end, not on a slope

#endif  // WALL_STAGE_H
