#ifndef ENTRY_STAGES_H
#define ENTRY_STAGES_H

#include "SensorsCapsule.h"

/* Stage 1 drives straight down the line the operator aimed; Stage 2 keeps going
   through the funnel with gentle centering. Each run returns the stage to run
   next (the same one to keep going, STAGE_NONE to stop). */
void startApproach(unsigned long now);
uint8_t runApproach(const SensorData &d, unsigned long now);

void startFunnel(unsigned long now);
void resumeFunnel(unsigned long now); // after a recovery
uint8_t runFunnel(const SensorData &d, unsigned long now);

#endif  // ENTRY_STAGES_H
