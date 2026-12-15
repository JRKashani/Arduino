#ifndef WADI_STAGE_H
#define WADI_STAGE_H

/* Stage 4: the lasers see over the wadi sides, so the IMU is the only signal.
   From the wall end it bears right into the mouth; on the slopes it steers on
   roll for the known crossing time, then hands over once flat. */
void resetWadiTilt();
bool wadiTiltConfirmed(unsigned long now); // roll or pitch; call each loop while looking for the wadi
void startWadi(unsigned long now, bool atWallEnd);
bool runWadi(unsigned long now);           // false when crossed (or out of time): on to Stage 5
bool wadiPivoting(unsigned long now);      // a timed pivot is running: it does not drive forward

#endif  // WADI_STAGE_H
