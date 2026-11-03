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
| **1** | Open area | continues to Stage 2, then Stage 3 |
| **2** | Funnel, robot already aligned | continues to Stage 3 |
| **3** | Right-wall follow | stops when the wall search times out |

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
- **Front stop:** always on during stages and cannot be turned off here. Stages 1
  and 2 cancel on it; Stage 3 waits and resumes when the path clears.
- The stop only acts on a valid front reading, so keep a hand ready. Space always stops.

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

## 6. Funnel exit

Stage 2 hands off to Stage 3 when the left laser has been invalid for 0.5 s with
the right laser valid (`FUNNEL_EXIT_CONFIRM_MS`). On the 8 post-fix manual runs this
fired about 1 s into segment 3 in 7 runs, and 3.4 s before it in one run.

## 7. Speed and wall gains

Stage 3 scales its wall-following gains with speed, including the W/S change:
`DRIVE_SPEED / speed`, limited to 0.5-1.5 (`WALL_GAIN_SCALE_*` in `src/DEFINE.h`).
At speed 50 nothing changes; at 80 the gains are 0.625 of their tuned values.

## 8. Outside corners

Stage 3 assumes no corner angle. Three far raw right-laser readings in a row, or
0.8 s with no valid reading, mean the wall has ended. The robot then arcs, steering
on the front-right sensor to hold about 30 cm from whatever surface it sees there:
right while that side is open, left when something closes in. With the front within
35 cm (raw reading included) it pivots on the spot, away from the front-right side if
that is blocked. The front stop is off for this step. It returns to wall following
when the right range to the next wall, within 50 cm, stops falling. With no wall
after 8 s it stops. Constants are `CORNER_*` in `src/DEFINE.h`.

Far readings while steering left do not count unless they last 1.2 s
(`WALL_END_LEFT_HOLD_MS`). Leaving an inside corner the left yaw sweeps the laser
out for up to 0.7 s, and turning right there aims the robot at the next wall.

No wall end counts until the right wall has read 35 cm or closer, or for 3 s, after
each Stage 3 start or recovery (`STAGE3_ACQUIRE_*`). Until then a far or missing
wall steers as a 10 cm error, and a close front still turns left. The robot
leaves the funnel turning left with the right wall far; reading that as a wall
end made it pivot right, back toward the funnel.

## 9. Entry stages

Aim the robot down the funnel before starting Stage 1. It drives straight at PWM 60,
with `STAGE1_STEER_TRIM` as its only steering, and does no centering. It hands over to
Stage 2, without stopping, when L + R reaches 85 cm, front-right reaches 18 cm, or the
front reaches 30 cm. A missing front echo is normal on the way. With no funnel after
15 s it stops. The front stop does not apply here, since Stage 2 can recover.

Stage 2 steers continuously on L - R, with each side capped at 45 cm and a missing
side counted as 45. The front-right sensor adds left steer as in Stage 3. It stops
only after 3 s with neither side. The funnel exit counts only after L + R has been at
or under 70 cm, because the wide mouth also loses the left laser.

## 10. Reverse recovery

Stage 3, and Stage 2 while centering, recover instead of freezing. The trigger is the
front stop, front-right at or under 10 cm, or left at or under 12 cm, held for 0.2 s;
the front stop stays off during a corner, but the other two still count. The robot
backs up about 13 cm with no rear sensor, rotates about 30 degrees, and resumes. It turns right when left was close,
otherwise left when front-right was close, otherwise against the way it has been
steering for about the last second, otherwise toward the side with more room. After 3 tries, cleared by 20 s
without one, the stage stops. Constants are `RECOVERY_*` in `src/DEFINE.h`. Stages 1,
4 and 5 do not use it.

## 12. Light (Stage 5)

Stage 4 hands over after 3 s flat following its slopes, or press 5. In a lit room
both LDRs read 780-980 of 1023 and the lamp adds only about 10%, and the mismatch
between them changes with the light, so a fixed offset does not work. The robot
first pivots about 60 degrees right, 120 left, then right again until the summed
brightness is back within 15% of the swept range from its peak. It takes left - right there as the
balance, then drives at speed 40 and steers when left - right is more than 80 off
that balance. With under 30 counts of contrast in the sweep it falls back to the
old 190 offset. It stops 12 cm from its nose (front 22 cm from center) or at
front-right 10 cm, and gives up after 30 s, sweep included. The front stop and
recovery are off here. Constants are `LIGHT_*` in `src/DEFINE.h`.

## 11. Wadi

Corners are taken wide (`CORNER_STEER` 11, about 30 cm radius, holding front-right at
40 cm), and any sustained tilt in Stage 3, in a corner or not, switches to Stage 4.
That is how the wadi is found now; corner counting is off (`STAGE3_COUNT_CORNERS`).

With counting on, Stage 3 uses the fixed course order: after
`STAGE3_INNER_CORNERS_BEFORE_WADI` inner corners and
`STAGE3_OUTER_CORNERS_BEFORE_WADI` outer ones, the next wall end is the wadi. It then
enters Stage 4 instead of arcing round. Inner-corner detections closer than 4 s
together count as one corner. Stage 4 drives in at speed 50 with `WADI_ENTRY_STEER`
(-5, a gentle right) until the first slope, and stops if none comes within 8 s.

The lasers see over the wadi sides, so Stage 4 runs on the IMU. Stage 3 hands over
when roll or pitch, each low-passed at 0.4 s, holds 6 degrees for 0.3 s, including
after a corner search has timed out. The robot meets the wadi nose first, so pitch
shows it 1-2 s before roll. In every Stage 3 log so far this fired only at the wadi.
The first slope and the flat end use roll and pitch too. Key 4 starts it directly.
Negative roll means the right side is low, so the robot is on the left slope and
steers right: steer = roll times `ROLL_CORRECTION_GAIN`, up to 18. It drives at 50
and stops after 5 s flat or 40 s. In a tilt the low-side laser reads the floor at
about 46 cm, which is not a wall.
