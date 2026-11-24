#ifndef SELF_START_H
#define SELF_START_H

/* Cable-free start. The Mega's only button is RESET, so a reset (or power-on)
   counts down and then runs the whole course with no PC. A second reset before
   the countdown ends cancels it, and so does any line from the PC (opening the
   USB port also resets the board, so testing with the PC tool is unchanged). */
void armSelfStart();                   // first thing in setup(), motors already stopped
void cancelSelfStart();                // any line from the PC
bool selfStartDue(unsigned long now);  // true once, when the countdown ends

#endif  // SELF_START_H
