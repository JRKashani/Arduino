#ifndef STAGE_LEDS_H
#define STAGE_LEDS_H

#include <stdint.h>

/* On each new stage the white LED (and the board LED) blinks the stage number:
   1 blink for Stage 1 ... 5 for Stage 5. Stopping gives one long blink. */
void signalStage(uint8_t stage, unsigned long now);
void updateStageLeds(unsigned long now); // every loop

#endif  // STAGE_LEDS_H
