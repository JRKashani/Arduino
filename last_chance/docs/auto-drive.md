# Auto drive

Runs the autonomous stages on the robot from the PC keyboard, with live
overrides, while every sensor update is recorded. The stage code is the same
code the navigation firmware runs.

## 1. Upload

From the `last_chance` folder, with no serial monitor open:

```powershell
& "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe" run -e auto_drive -t upload --upload-port COM7
```

## 2. Run

Place the robot **flat and still**: connecting resets the board and zeroes the IMU.

```powershell
& .\.venv\Scripts\python.exe -u tools\manual_drive\manual_drive.py auto --port COM7 --note "stage 3 tuning"
```

Put the robot at the start of a stage and press its number:

| Key | Starts | Then |
|---|---|---|
| **1** | Open area | continues through every stage to the light |
| **2** | Funnel, robot aimed down it | continues to Stage 3 onward |
| **3** | Right-wall follow | continues to Stage 4, then Stage 5 |
| **4** | Wadi | continues to Stage 5 |
| **5** | Light | stops at the light |

## 3. Overrides

While a stage is running:

| Key | Action |
|---|---|
| **Space** | Stop the stage. Press a stage number to restart from where the robot is |
| W / Up, S / Down | Stage speed +10 / -10, up to ±40. Stays until you change it |
| A / Left, D / Right | Hold to steer left / right; on release the stage takes back over |
| C | Clear the speed change |
| M | Mark this moment |
| N | New run (stops first) |
| Q / Esc | Stop and finish |

While stopped, W A S D drive by hand as in the manual logger, so you can
reposition the robot without touching it, then press a stage number.

Limits of the overrides:

- Timed turns and timed moves ignore W, A, S and D. The status line shows
  `TIMED` during them. Space still stops them.
- Overrides cannot restart a stopped robot: a stage holding at zero stays there,
  including during its front safety stop.
- Trimmed speed stays between 30 and 100.
- A stopped stage does not resume. A cancelled timed turn cannot be counted as
  finished, so restart with a number key instead.

## 4. Safety

- **Watchdog:** if the PC goes silent for 0.6 s the stage stops by itself.
- **Front stop:** cannot be turned off here. Stages 2 and 3 back up and turn on it
  (section 10). Stage 4 waits and resumes when the path clears. Stages 1 and 5 end
  on their own front distance.
- The stop only acts on a valid front reading, so keep a hand ready. Space always stops.

## 4a. Cable-free run (reset button)

The final run has no USB cable. The Mega's only button is RESET, which the code cannot
read, so a reset starts the run:

1. Place the robot at the Stage 1 start, flat and aimed, and press RESET (or switch on).
2. The board boots (lasers, IMU zero), then counts down 3 s. LED 13 and the red LED blink,
   faster in the last second.
3. Stage 1 starts and the stages chain to the end of Stage 5 with no PC watchdog.

- **Cancel:** press RESET again before the countdown ends. Green LED on means
  cancelled and stopped. The next press arms it again.
- **Stop while driving:** lift the robot or switch off the power. RESET restarts
  the countdown, so press it twice.
- **With the PC tool:** opening the port resets the board, and the first line
  from the PC cancels the countdown, so testing works as before.
- **After an upload** it does not start: each build carries its time
  (`BUILD_STAMP` in `platformio.ini`). With a new one it stays off (green LED) until
  one boot has run 5 s with no reset, because the uploader resets the board more than
  once. Then the LED goes off and the next reset arms the countdown as usual.

## 5. Files

Sessions go to `auto_sessions/<UTC time>/` (ignored by git), in the same format as
the manual logger. `segment` is filled in automatically from the running stage.
`speed` and `steer` are the values actually applied, with the overrides included.
Extra sample fields:

| Field | Meaning |
|---|---|
| `stage` | running stage, 0 = stopped |
| `timed` | 1 during a timed turn or move (`speed` and `steer` read 0 then) |
| `trim_speed`, `trim_steer` | override in effect |

`serial.log` keeps every stage decision line. `summarize` and `plot` work on these
sessions too; leave out `--full-only`, which looks for segments 1 to 5.

## 6. The course script (branch `course-script`)

This branch drives the course as a script. Every fixed fact of the course is a
constant in `src/CourseScript.h`, taken from the manual full runs
(`manual_sessions/20261101T10*`) and the full auto runs
(`auto_sessions/20261103T11*`). Only the length of Stage 1 and the room light
change between runs. Each stage plays its part and uses the sensors mainly to see
where a step ends. When a step runs out of time the script goes on to the next
step instead of stopping. Space always stops.

Times in the script hold at the speeds given there. If you change a speed, change
its times with it.

## 7. Speed and wall gains

Stage 3 scales its wall-following gains with speed, including the W/S change:
`DRIVE_SPEED / speed`, limited to 0.5-1.5 (`WALL_GAIN_SCALE_*` in `src/DEFINE.h`).

## 8. Stages 1 and 2

Aim the robot down the funnel before starting Stage 1. It drives straight at PWM 60,
with `STAGE1_STEER_TRIM` as its only steering. It hands over to Stage 2, without
stopping, when L + R reaches 85 cm, front-right reaches 18 cm, or the front reaches
30 cm. With no funnel after 15 s it stops.

Stage 2 keeps going at PWM 50 and steers to the middle: 0.5 steer per cm of L - R
(nothing within 3 cm) plus 1.0 per cm/s that L - R changes, at most 15. With no gyro,
that rate is the heading: L - R falling means it points left. Each side counts as
40 cm at most or with no return (`src/FunnelHeading.*`). Front-right within 11 cm
steers left 15. It hands over to Stage 3 after L + R has been at or under 70 cm, when
the left wall has been gone for 0.5 s with the right still seen, or when the front
reads 40 cm while L + R is at most 50 (the exit; wider, the front sees a funnel wall).
After 9 s of driving, recoveries not counted, it hands over anyway.

## 9. Stage 3

The right wall runs from the funnel exit into one inner corner, about 90 degrees left
with the front falling to about 28 cm. Then 60-90 cm of straight wall run to its end,
and the wadi mouth is 30-45 degrees right of that end. The robot follows the wall at
`RIGHT_WALL_FOLLOW_TARGET_MM` with the PD controller, and steers away early from a
wall ahead or ahead-right.

Wall ends do not count until it is armed: 4 s into the stage and 1.5 s with no
corner steering, or 10 s in. The first wall end after that is the wadi, never a
corner to go round, and Stage 4 starts at the mouth. There is no outside-corner arc
on this branch. Once a corner turn starts it holds for 0.8 s through front dropouts,
and for 1.5 s after a recovery it may not steer toward the wall. A recovery also
restarts the corner-quiet time. Until the wall has read 35 cm or closer, a far or missing wall steers
as a 10 cm error. Sustained tilt hands over to Stage 4 at any time. After 25 s with
no wall end, Stage 4 starts anyway.

A replay of this rule over every logged Stage 3 run on the course found the first
armed wall end 8.5-10.8 s in, where the wall really ends, and none at the funnel
exit.

## 10. Reverse recovery

Stages 2 and 3 back up and turn about 30 degrees when blocked for 0.2 s: the front
stop, front-right at or under 10 cm, or left at or under 12 cm. The turn is right if
the left was close, otherwise left in Stage 3, where the wall is on the right. In
Stage 2 it turns away from the side L - R was closing on (2 cm/s or more), else to
the side with more room. After 3 tries, cleared by 20 s without
one, the stage stops. Constants are `RECOVERY_*` in `src/DEFINE.h`.

## 11. Stage 4, the wadi

From a wall end the robot bears right at steer -10 for 1.5 s (about 30 degrees), then
drives straight at 50 until roll or pitch holds 6 degrees for 0.3 s. On the slopes it
steers on roll: steer = roll times `ROLL_CORRECTION_GAIN` (2.5), up to 25. Negative
roll means the right side is low, so it is on the left bank and steers right. Back on
the flat (roll within 2 degrees) it steers the other way at 10 until the turn made on
the bank is undone (`WADI_UNWIND_*`, the user's rule; 20, sharper as the user asked).
Climbing a bank (pitch 8 degrees or more) turns at full steer to the low side. Once Stage 3 is armed,
the front-right corner steering is off, so it no longer turns left at the wall end. Crossing takes 11-16 s from the first
slope, and flat legs inside last up to 2 s. So flat ends it only after 10 s on the
slopes, once it has held 2 s. After 25 s it goes on anyway. With no slope 6 s after
the wall end it starts steering on roll regardless. Then Stage 5 starts.

## 12. Stage 5, the light

From the wadi exit the light stands straight ahead, 85-110 cm away. The front sensor
sees the base the whole way: 90 cm down to 16 in the manual runs, which held a slight
left. The robot drives at PWM 45 and steers on the LDRs: it holds ln(left/right) at
ln(`LIGHT5_AHEAD_RATIO`) (1.2), 20 steer per unit, at most 15. The two LDRs are not
matched (at rest the right reads 2-4x the left), so only that ratio is used. It stops when the
front reads 22 cm from center (12 cm from the nose) or front-right reads 6 cm. When
front-right is within 25 cm and at least 20 cm under the front, something off to the
right is not the target, and it steers left 10 past it. `LIGHT5_TURN_MS` adds a timed pivot first if the course
needs one (0 = none). It stops after 15 s.
