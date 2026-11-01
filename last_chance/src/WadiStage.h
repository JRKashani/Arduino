#ifndef WADI_STAGE_H
#define WADI_STAGE_H

/* Stage 4: the lasers see over the wadi sides, so roll is the only signal. */
void resetWadiTilt();
bool wadiTiltConfirmed(unsigned long now); // call each loop while looking for the wadi
void startWadi(unsigned long now);
bool runWadi(unsigned long now);           // false when the wadi is finished

#endif  // WADI_STAGE_H
