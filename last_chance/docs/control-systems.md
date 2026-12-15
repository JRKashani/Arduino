# Control systems per stage

Final controllers on branch `course-script`. Numbers come from `src/CourseScript.h` and `src/DEFINE.h`.

## Overall structure

- **Plant:** differential-drive robot. Command = (speed PWM, steer). Positive steer = left.
- **Wheel balance:** a constant motor-balance bias scales the right wheel against the left. It is feed-forward that cancels the motor mismatch.
  - −10 in Stages 2 and 5 (straight-drive bias), −8 in Stage 1.
  - −8 in Stages 3 and 4.
- **Top level:** a finite state machine over Stages 1-5 (`src/StageManager.cpp`). Each stage runs its own controller every loop and returns the next stage when its exit event occurs.
- **Hand-overs are event-driven**, with a timeout as a fallback:
  - Held for a time: the Stage 2 left-wall exit (200 ms), the Stage 3 wall end (3 readings, or 1.2 s while turning left), and the tilt hand-over (0.3 s).
  - Instant: the Stage 1 exits and the Stage 2 corner-ahead exit.
- **Supervisory safety layer** above the stage controllers:
  - **Front stop** at 20 cm from center in Stages 3-4, and 25 cm in Stage 2 (readings near the wall flicker, so it needs room to confirm). Stage 1 and Stage 5 have their own front exits instead.
  - **Stage 4:** stop and wait until the front reads 30 cm or more, then resume.
  - **Stages 2-3: reverse recovery.** A timed sequence: confirm the block for 0.2 s (stopped meanwhile), back up at PWM 45 for 1.2 s, pivot (steer 20, speed 0) for 0.9 s (about 30°), resume.
    - Triggers in Stage 2: front ≤ 25 cm, front-right ≤ 10 cm or left ≤ 12 cm.
    - Trigger in Stage 3: the front only.
    - Pivot direction:
      - right if the left wall is close;
      - otherwise left if front-right is close or in Stage 3;
      - otherwise away from the side L − R was closing on (rate beyond ±2 cm/s);
      - otherwise toward the side with more room.
    - At most 3 tries; 20 s without one resets the count, and the count also resets at every stage change. When the tries run out, the run stops.
- **Sensor conditioning:**
  - **Side lasers:** median of the last 5 readings, then a linear calibration fit, then +1.2 cm so the distance is from the robot center.
  - **Front ultrasonic:** linear calibration fit, then median of 5, then +10 cm to the center. Stages 1, 2 and 5 use the lower of the median and the newest raw sample, so a close echo acts at once.
  - **Front-right 45° ultrasonic:** linear calibration fit, then median of 5. It is a slant distance from the sensor face, not from the center, and all front-right thresholds below use it.
  - **Accelerometer roll and pitch:** zeroed at boot (robot flat and still), then a first-order low-pass filter in the stages.
  - **LDRs:** each LDR's darkest reading counts as room light and is subtracted.
- **No gyro or encoders:** heading is estimated from how distances change over time (Stages 2-3), from tilt (Stage 4) or from light (Stages 4-5).

## Stage 1 – Open area: open-loop drive

- **Open-loop control.** Constant PWM 60, a constant steer trim of +2 and a wheel-balance bias of −8: feed-forward that cancels the measured drift to the right. The bias is the fine knob, about a quarter of a trim step per unit.
- No heading feedback; the operator aims the robot at the funnel.
- **Exit events (instant):**
  - Both side walls are seen with L + R ≤ 85 cm, or
  - front-right ≤ 18 cm, or
  - front ≤ 30 cm.
- **Timeout:** 15 s, then stop.

## Stage 2 – Funnel: PD centring

- **Error:** e = L − R from the side lasers. A missing reading or anything over 60 cm counts as 60 cm.
- **P term:**
  - Gentle 0.3 steer/cm, limited to ±7, when both walls are far. Only when both lasers have a return: angled at a wall, a laser glances off and reads nothing, which is not open space.
  - Stronger 0.8 steer/cm once a wall is within 15 cm.
  - 3 cm deadband.
- **D term (heading estimate):**
  - Signal: rate of change of L − R, sampled every 150 ms, low-pass filtered (α = 0.4) and clipped to ±30 cm/s.
  - The narrowing funnel alone changes L − R by up to about 6 cm/s, so 6 cm/s is subtracted first (a deadband). Only a real turn gets through.
  - Gain: 1.5 steer per cm/s.
- **Output:** limited to ±22, plus the Stage 1 trim of +2. PWM 50. (Gains were raised after a corner hit the wall with no recovery: the route fixing turns harder.)
- **Override rule:** front-right ≤ 11 cm → steer left 22 (keeps off the wall corner).
- **Exit events:**
  - After the funnel has narrowed (L + R ≤ 70): the left laser has had no valid return for 200 ms while the right is valid, or
  - after the funnel has narrowed: front ≤ 40 cm with L + R ≤ 50 (instant), or
  - 9 s of driving, recoveries not counted.

## Stage 3 – Right wall: PID wall following + avoidance override

- **Measured variable:** the right laser distance. Set-point 12 cm from the robot center.
- **PID on the distance error:**
  - P: Kp = 0.10 steer/mm, 5 mm deadband.
  - D: Kd = 0.15 steer per mm/s. The derivative is computed every 100 ms, clipped to the robot's forward speed (larger values are sensor artefacts) and low-pass filtered (α = 0.4). It damps the weave and serves as a heading estimate.
  - I: Ki = 0.07 steer per mm·s. It learns the steady drift, so this stage needs no steer trim.
    - Anti-windup: integrates only within ±40 mm of the set-point and only on a plain stretch (not in a corner or just after a recovery).
    - Clamped to ±6.
- **Error shaping:**
  - A missing wall, or a raw reading of 50 cm or more, counts as +100 mm.
  - A valid wall's error is capped at +100 mm until the wall is first read within 35 cm, then at ±80 mm, so a far wall cannot cause ±25 swings.
  - Once armed (see below) the cap is +60 mm, and the robot steers at most 6 toward a wall that falls away.
  - A dropout shorter than 0.8 s keeps the last command.
- **Actuator handling:**
  - Steering deadzone compensation: ±4 added while correcting the distance.
  - Slew-rate limit: 150 steer units/s.
  - Output limit: ±25 steer.
  - Speed scheduling: PWM goes from 50 when driving straight down to 30 at full steer.
- **Gain-scheduling hook:** Kp and Kd × 50 / base speed (limited to 0.5-1.5). In the self-run the base speed stays 50, so the factor is 1.0; it only changes with a live speed override from the PC.
- **Avoidance override, combined with the PID by a max-selector:** the stronger steer away from the wall wins.
  - **Inner corner:** steer away ramps up to 25 as the front falls from 45 to 28 cm.
    - Before arming, a second ramp on the 45° sensor (13.9 → 5.9 cm, up to 25) also counts while the front reads ≤ 45 cm; the larger of the two is used.
    - The turn is held through front echo dropouts for 0.8 s. A valid front above 45 cm ends it at once.
    - While the front is lost and front-right reads ≤ 20 cm (the robot is angled at a wall), the PID may not steer toward the wall; it can only go straight or away.
  - **Front-right guard:** steer away ramps up to 15 as front-right falls from 13 to 7 cm. It steers instead of reversing.
- **After a reverse recovery:** for 1.5 s no right steer, the integral is frozen, the follower state is reset, and the arming quiet timer restarts.
- **Script logic (state machine):**
  - **Armed** once the inner corner is behind: front ≤ 35 cm seen, at least 4 s into the stage, and 1.5 s with no corner steering; or 13 s into the stage.
  - **Wall end:** the right laser reads raw ≥ 50 cm for 3 readings (for 1.2 s if turning left, because the turn sweeps the beam off the wall), or has had no valid reading for 0.8 s.
  - Once armed, the first wall end hands over to Stage 4 (the wadi mouth).
  - Sustained tilt (max(|roll|, |pitch|) ≥ 6° for 0.3 s) hands over to Stage 4 at any time.
  - 25 s with no wall end → Stage 4.

## Stage 4 – Wadi: rules switched by tilt (accelerometer and light)

- **Sensors:** accelerometer roll and pitch, low-pass filtered (time constant 0.4 s) to remove bumps, plus the light bearing (Stage 5 section).
- **Sign convention:** roll > 0 = right bank (downhill is left); pitch < 0 = nose up.
- **Mouth entry (open loop):** steer −10 (right) for 1.5 s. It runs only after a wall-end or timeout hand-over, not after a tilt hand-over, and stops early once the tilt reaches 6°.
- **Mode selection by tilt:**
  - **On a bank (|roll| ≥ 7°):** steer = sign(roll) × (14 − 2.0 × pitch), limited to ±20.
    - The 14 is a constant drift downhill.
    - The pitch term acts as heading feedback: nose up (still climbing) turns more downhill; nose down (coming off the bank) turns back, so the robot leaves the bank lined up with the wadi.
  - **Head-on climb (|pitch| ≥ 8°, |roll| < 4°):** P control toward the light (gain 20 on the light-bearing error, limited to ±20), or full steer to the low side if the light is too weak.
    - Before any bank has been met, at least 10 to the left: the first bank is always the right one.
  - **Climb with roll (|pitch| ≥ 8°, |roll| ≥ 4°):** the same bank rule.
  - **Pivot on a nose-up climb (pitch ≤ −8°):** a committed open-loop turn of about 135°. The robot stops driving forward and pivots in place (wheels opposite, steer 25) for 2.7 s (about 50°/s; there is no gyro, so the angle is by time). The direction (downhill, or by the head-on rule) is fixed when the pivot starts, because the roll swings as it turns. The front stop does not interrupt it. After the pivot it drives on with the bank rule above; a new pivot needs the climb to end first.
  - **Flat or mild tilt:** P control toward the light (gain 6, limited to ±8).
    - Light-bearing error = b − (−0.8): with the light straight ahead the bearing reads about −0.8 (the right LDR is stronger). Steering to 0 left Stage 4 aimed right of the light.
    - In the dark: a timed unwind. On banks and climbs the controller stores 0.5 × ∫ steer dt (capped at ±30 steer·s). On the flat it steers 14 the opposite way until that is used up.
    - Usable light clears the stored turn.
- **Exit:** at least 12.5 s after the first slope (tilt ≥ 6°, or 6 s with none), 2 s with tilt < 5°, and an IMU check at the hand-over itself: tilt < 3.5° at that moment. Or 25 s after the first slope, with the same IMU check (up to 5 s more to get flat). So the Stage 5 scan never starts on a slope.

## Stage 5 – Light: scan, then P control on light bearing

- **Search (open loop, one-shot scan and pick the maximum):**
  - Pivot right 1.8 s, then scan left 4.6 s (ending about 115° left of the start heading) while recording when the raw LDR sum (L + R) peaks.
  - Pivot back for the time the scan ran past the peak, plus 0.15 s (about 6°) for LDR lag: the peak is logged late while turning left. Angles are by time.
  - Feedback check at the end: if the LDR sum is still under 92% of the peak, it keeps pivoting (at most 0.5 s more) until it gets there. Long timed pivots stopped short of the light.
- **Light bearing:** b = ln((L − Lmin + 10) / (R − Rmin + 10)).
  - Lmin and Rmin are each LDR's darkest reading since the start of Stage 3 (the room light). Subtracting them cancels the unmatched sensors.
  - Low-pass filtered (α = 0.3).
- **P controller:** error = b − b_aim; the bearing read right after the scan counts as "straight ahead".
  - Gain 55, limited to ±25, steer trim −2 (plus the −10 wheel-balance bias). PWM 45.
  - Asymmetric gain: × 1.4 when the light is to the right (the right LDR weighs more), because the runs kept ending left of the light.
  - Used only when (L − Lmin) + (R − Rmin) ≥ 40 counts. Otherwise it drives straight with the trim.
- **Override rule:** front-right ≤ 25 cm, and either the front is lost or front-right is at least 20 cm closer than the front → something off to the right: steer left 10.
- **Stop events** (checked only after the scan; Stage 5 has no supervisory front stop, its own stop replaces it):
  - front ≤ 22 cm from center (12 cm from the nose), or
  - front-right ≤ 6 cm (contact), or
  - the front echo is lost after reading ≤ 30 cm, or
  - 25 s of driving after the scan.

## Sensors used by each controller

| Sensor | Signal | Used in |
|---|---|---|
| 2 × VL53L0X lasers (left, right) | Side distances | Stage 1 exit (L + R); Stage 2 PD (L − R), exits, recovery; Stage 3 PID (R) and wall end |
| HC-SR04 front | Distance ahead | Stage 1 and 2 exits, Stage 3 inner corner, front stop, Stage 5 stop |
| HC-SR04 at 45° front-right | Slant distance | Stage 1 exit; Stage 2 override and recovery; Stage 3 corner ramp and guard; Stage 5 side override and contact stop |
| ADXL335 accelerometer | Roll and pitch, zeroed at boot | Stage 3 → 4 hand-over (tilt ≥ 6° for 0.3 s); Stage 4 |
| 2 × LDR | Light bearing (room light removed); raw sum for the scan | Stages 4 and 5; room light tracked from Stage 3 on |
