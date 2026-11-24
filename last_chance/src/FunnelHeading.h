#ifndef FUNNEL_HEADING_H
#define FUNNEL_HEADING_H

#include "SensorsCapsule.h"

/* L - R across the funnel, and how fast it changes. With no gyro the rate is
   the heading: negative = closing on the left wall = pointing left. */
void resetFunnelHeading();
void updateFunnelHeading(const SensorData &d, unsigned long now);
float funnelOffsetCm();   // capped L - R: positive = nearer the right wall
float funnelRateCmS();    // low-passed d(L - R)/dt; kept while the stage is paused
float funnelNearestCm();  // the closer side, capped

#endif  // FUNNEL_HEADING_H
