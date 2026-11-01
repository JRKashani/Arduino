#ifndef RECOVERY_H
#define RECOVERY_H

// Back-and-turn recovery sequencing. Deliberately Arduino-free so it can be
// unit-tested on the host with `pio test -e native`. The caller owns the motors.

enum class RecoveryPhase : unsigned char { Idle, Backing, Turning };

struct RecoveryConfig {
  unsigned long holdMs;   // blocked this long before it counts
  unsigned long backMs;
  unsigned long turnMs;
  unsigned long windowMs; // a quiet gap this long clears the try count
  int maxTries;
};

class Recovery {
 public:
  explicit Recovery(const RecoveryConfig &config);
  void reset();
  // True once blocked has held for holdMs without a break.
  bool blockedConfirmed(bool blocked, unsigned long now);
  // Starts a sequence; false when the tries are used up.
  bool begin(bool turnLeft, unsigned long now);
  // Current phase, advancing with time. Idle again means the sequence ended.
  RecoveryPhase phase(unsigned long now);
  bool active() const { return current != RecoveryPhase::Idle; }
  bool turnLeft() const { return left; }
  int tries() const { return used; }

 private:
  RecoveryConfig cfg;
  RecoveryPhase current;
  bool left;
  bool blockedActive;
  unsigned long blockedSinceMs;
  unsigned long phaseStartMs;
  unsigned long lastEndMs;
  int used;
};

#endif
