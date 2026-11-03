#ifndef WADI_STAGE_H
#define WADI_STAGE_H

/* Stage 4: the lasers see over the wadi sides, so the IMU is the only signal.
   Entry and the end use roll and pitch; steering uses roll. */
void resetWadiTilt();
bool wadiTiltConfirmed(unsigned long now); // roll or pitch; call each loop while looking for the wadi
void startWadi(unsigned long now);
bool runWadi(unsigned long now);           // false when the wadi is finished
bool wadiCrossed();                        // after runWadi returned false: crossed, not timed out

#endif  // WADI_STAGE_H
