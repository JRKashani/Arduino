#ifndef MANUAL_COMMAND_H
#define MANUAL_COMMAND_H

// Line protocol for the manual drive logger (PC -> robot), plus the pure
// drive rules. Arduino-free so it can be unit-tested on the PC.
//
//   D,<speed>,<steer>   drive; also the heartbeat (positive steer = left)
//   START,<stage>       run an autonomous stage (auto_drive firmware)
//   TRIM,<speed>,<steer> live correction added to a running stage; also the heartbeat
//   STOP                stop motors
//   SAFETY,ON|OFF       front safety stop for forward motion
//   INFO                print firmware identity and configuration

enum class ManualCommandType { Drive, Stop, SafetyOn, SafetyOff, Info, Start, Trim, Invalid };

struct ManualCommand {
  ManualCommandType type;
  int speed; // clamped to +-maxSpeed (Drive and Trim)
  int steer; // clamped to +-maxSteer (Drive and Trim)
  int stage; // 1-9 (Start only)
};

// Parse one line without its newline. Out-of-range numbers are clamped;
// malformed text returns Invalid.
ManualCommand parseManualCommand(const char *line, int maxSpeed, int maxSteer);

// Forward motion is blocked while the front is valid and at/below the stop
// distance. Turning in place and reversing stay allowed.
bool frontBlocksForward(bool safetyOn, int speed, bool frontValid,
                        float frontCm, float stopCm);

// Stage output plus live trim. A stopped or reversing stage is left alone, so a
// trim can never restart motion that the stage or its safety stop has ended.
int trimmedSpeed(int speed, int trim, int minSpeed, int maxSpeed);
int trimmedSteer(int steer, int trim, int maxSteer);

// True once the PC has been silent for at least timeoutMs (wrap-safe).
bool watchdogExpired(unsigned long nowMs, unsigned long lastCommandMs,
                     unsigned long timeoutMs);

#endif
