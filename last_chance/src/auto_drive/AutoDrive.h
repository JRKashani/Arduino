#ifndef AUTO_DRIVE_H
#define AUTO_DRIVE_H

#include <ManualCommand.h>
#include "../SensorsCapsule.h"

void setupAutoDrive();
// Start, trim, stop or (with no stage running) drive by hand.
void handleAutoCommand(const ManualCommand &cmd);
// Watchdog, then the running stage or manual drive. Call every loop.
void updateAutoDrive(const SensorData &d);
int autoTrimSpeed();
int autoTrimSteer();

#endif
