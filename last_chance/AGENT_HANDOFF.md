# Agent handoff

Short state for the next agent session. Update in place. Long human doc: `HANDOFF.md`.

## State (2026-11-01)

- Git root is the parent `Arduino/` folder, not `last_chance/`. Paths from `git ls-files` and the root `.gitignore` are relative to it.
- Branch `auto-drive` (base `0467bfa`). The auto-drive work is uncommitted: env `auto_drive`, `src/auto_drive/`, `tools/manual_drive/auto_drive.py`, `docs/auto-drive.md`, Stage 2 to 3 hand-off. Host tests pass. This file is also uncommitted.
- First Stage 3 hardware tests: `auto_sessions/20261101T105226Z` and `20261101T110021Z`. Straight wall following works (median R 29-31 cm for target 30). Out-corners fail.

## Out-corner work

- Old search arc failed 9 of 9 clean wall ends. User's "lost ground" means circling or head-butting the wall; both were this failure.
- User requirement: corners may be any angle up to 120-135 deg. Never assume 90.
- New in `src/StageManager.cpp` (uncommitted, also in the main firmware): `WallMode::Corner`. Far raw laser 3 times or 0.8 s invalid enters it. Arc speed 40, steer servoed on the front-right sensor to hold 30 cm (+-18). Pivots at front <= 35 cm, front stop skipped here, exits when right range <= 50 cm stops falling. 8 s timeout. Constants `CORNER_*` in `src/DEFINE.h`, values are untuned guesses.
- Builds pass. Detector replay caught all 9 corners 0.1-0.2 s sooner, plus false triggers mid-follow at R about 50 cm (`105226` t=200, 302; `110021` t=89, 121). Closed-loop behaviour is untested on hardware.
- `auto_sessions/20261101T112217Z` is old firmware: 4 more head-butts, no corner completed. Runs 1-3 show a fixed wall feature about 8.6 s after the start: R spikes to 60-75 cm, then PD weaves at R about 41-45 cm.
- `auto_sessions/20261101T112916Z` was the first run of `WallMode::Corner`, with the front-stop skip NOT applied (CRLF made a replace fail silently; `src/` files are CRLF). 5 reacquires; 2 head-butts; stuck pivot at t=168-170. The failures looked at had a surface ahead-right within 25 cm while R read 90+. Layout unexplained; the servo was added for this.
- `auto_sessions/20261101T114943Z`, `115058Z`, `115544Z` (6 runs, firmware built 13:43, default speed, no trim, no marks): no head-butt, circle, safety stop or timeout. Every run was stopped by operator STOP at +22 to +26 s, with R rising and steer going right, around where older runs lost the wall (+21 to +30 s). So that wall end, and any real out-corner, was not reached. Left turns at about +5.5 and +20 s are in-corners: D falls to 17-21, the laser sweeps R up to about 44, steer hits +25. This is the "fixed feature" noted above, not a wall end.
- Corner mode fired once in those runs (`114943` +9.2 s, raw peak 760 for about 0.5 s, back to R 29.9 in 0.83 s) and steer stayed at -18 throughout, so the front-right servo has not worked off its limit yet. The same spot did not fire in the other 5 passes. Peak raw at the in-corners is 450-459, only about 45 mm under `WALL_END_RAW_MM`.
- `DEFINE.h` now has `RIGHT_WALL_FOLLOW_TARGET_MM = 200` (user edit at 13:54), but every session so far logged `CONFIG,WALL_TARGET_MM,300`: that value was never uploaded. Check that CONFIG line first when a tuning change seems to do nothing. `HANDOFF.md` gives the course target as 30 cm. `CORNER_DIAG_TARGET_CM` is still 30 and does not follow it.
- `auto_sessions/20261101T120325Z` (target 20 cm, on the robot): user-marked fails at run 1 and 2, successes at 3 and 4. Cause found: a false Corner while still turning left out of an in-corner (raw far under 0.7 s) yaws about 45 deg right; `reacquired` then fires, and a real wall loss 1-2 s later ends at D 3-6 cm. All 9 Corner triggers during left steer since `112916` were false; all real ones had steer about -25 first. False then real happened 5 times: 4 head-butts, 1 stopped by the user at D 21. Run 4 had no false trigger and the D servo moved off its limit for the first time and recovered (D 17, R back to 22).
- Fix (not yet on hardware): `wallEnded` needs `WALL_END_LEFT_HOLD_MS` (1.2 s) of far readings when `lastSteerCmd > 0`.
- Stage 4 first version (not yet on hardware): `src/WadiStage.cpp`. Roll low-passed at 0.4 s; 6 deg for 0.3 s from Stage 3 or Corner enters it (replay: 9 of 9 manual entries, 0 false on all other logs). Steer = +1.0 * roll, speed 50, stops after 5 s flat or 40 s. Key 4 starts it directly. Roll sign proven: roll <= -9 has R about 46 cm (right laser on the floor) and roll >= +9 has L about 47; manual steer matches the roll sign 94% of the time. In a tilt the side laser reads floor, so R under 50 there is not a wall.
- Wadi layout from the user: mouth is a 30-45 deg right turn from the wall end, center about 10 cm from the wall line, and the path zigzags. Main risk: Corner keeps arcing right with no heading limit and the first slope may come 3-5 s later, so it can over-rotate. No gyro for a heading hold.
- `auto_sessions/20261101T124310Z` (Stage 1-3 runs): user says Stage 1 barely works, Stage 2 centers but turns are rough and overreach, Stage 3 OK. Stage 3 runs there were short and do not prove the false-Corner fix. All 3 Stage 2 attempts stalled for good on `STOP; invalid front` with L and R valid (front valid 17% of Stage 2 samples, 37% of Stage 1; 84% and 70% in manual runs, which keep moving). Stage 1 stalled the same way 5 times. Driving after the 90 deg turn, R rose 6-9 cm, so about 20-25 deg overshoot (estimate from 2 turns). In the funnel L - R went -2.6 to +13 after one 45/5/45 correction.
- Rework (not yet on hardware): Stage 2 steers continuously on L - R (`runCenterDrive`, `STAGE2_*`) and ignores the front range; the 45/5/45 correction is gone. Funnel exit needs L + R <= 70 cm seen first. Stage 1 keeps driving at PWM 45 with no front echo if the last range was >= 60 cm, for up to 5 s, unless front-right <= 25 cm. Timed turns scale by `ENTRY_TURN_SCALE` 0.8, a guess to refine. Manual funnel data: L + R narrows from about 80 to 50 cm, steer mostly 5-10.
- `auto_sessions/20261101T125614Z` (rework on robot): Stage 1 never reached Stage 2. It stalled in CHOOSE_SIDE (needed both sides; R had no return) and was close to walls the ultrasonic missed (D 3-14 cm with F 50+; 254 of 300 fresh front samples at D <= 18 had no echo or read >= 50). Raw front 58 cm is the top moving value in 3 sessions; cause unknown, ghost echo suspected, not proven. Stage 2 stopped on any missing side (R 50 went to raw 8190 while turning toward it), and open-left readings steered it hard left.
- Second rework (not yet on hardware): no return means far. Stage 1 turns toward the side that has a reading, and front-right <= 18 cm also ends a drive. In Stage 2 each side caps at 45 cm, the front-right sensor steers it left using the Stage 3 ramp, and it stops only after 3 s with neither side.
- Reverse recovery (not yet on hardware): `lib/Recovery`, wired in `StageManager.cpp`, `RECOVERY_*` in `DEFINE.h`. Stage 3 (not Done) and Stage 2 centering only. User agreed: no recovery in Stages 1, 4 and 5; reversing is not penalised. Trigger: front stop, or front-right <= 10 cm (also during Corner, where the front stop stays off), held 0.2 s. Backs 1.2 s, rotates about 30 deg, resumes; 3 tries, cleared by 20 s quiet, then stops the stage. Durations and angle are estimates. Recovery replaces the Stage 3 latch and the Stage 2 cancel in those states.
- `auto_sessions/20261101T131751Z` (5 user marks): recovery fired 3 times in Stage 2 and resumed each time, 2 of those ending in the Stage 3 hand-off; 3 hand-offs in all. Marks 3-5 and likely 1 are Stage 2 running into the LEFT wall. My bug: `max(pd, away)` with away 0 removed all right steer (right in `125614`, wrong after `175122a`). Fixed with `addAwaySteer`. Stage 1 still never reached Stage 2 itself: mark 2 drove into the wall during the match (turn left it about 13 deg in, 0.8 scale), t=91 stuck on `front blind too long` with both funnel walls in range, t=15 cancelled by the front stop mid-turn.
- Third rework (not yet on hardware): the match drive holds the post-turn side distance (`driveAlongSide`), L + R <= 70 during the match enters Stage 2 directly, and the front stop is off during timed entry turns.
- Stage 3 gains now scale by DRIVE_SPEED / speed (0.5-1.5), including W/S trim, via `speedGainScale` and `adjustedSpeed`. Native tests pass (16 of 16).
- User: after the failing wall end the right side is the wadi edge, then noise around 100 cm. The lasers see over its 10 cm sides (`HANDOFF.md` 2.2), so a far R there may be the end of Stage 3, not a corner. Manual runs entered the wadi from R 12-23 cm with gentle steer and D around 100 cm; auto arrives at R 30 cm and meets D under 25 cm. Likely the robot is offset from the mouth (unproven). The front-right servo may steer away from the wadi. Stage 3 to 4 hand-off does not exist yet.
- Known weak spot: `110021` t=133-135 shows the right range bottoming out at about 82 cm. `cornerParallel` ignores anything over 50 cm, so a turn that ends that wide keeps turning to the timeout. Raising the limit also needs `rightReadsFar` changed, or Follow re-enters Corner at once.

## Next

1. User uploads and re-tests stages 1-3. Tune `ENTRY_TURN_SCALE` from a turn test at a square wall, plus `STAGE2_CENTER_*`. Check the false Corner is gone, then let a run reach the wadi. Test trim to exercise gain scaling (not yet run with trim).
2. Tune `CORNER_*`, then re-test Stage 2 and Stage 1.
3. In the speed keys, Space then S is the way out of a front safety hold.

## Untested on hardware

Stage 1/2, Stage 4. Stage 5 is not implemented.

## Traps

- Host tests: `pio test -e native` needs g++ (WinLibs from winget, on the user PATH; a shell started before the install needs PATH reloaded). `run-msvc.cmd` scripts still work. Python is `.venv` only, not on PATH.
- IR sensor was physically removed; ignore it.
- History rule: agents never rewrite git history. The owner removes data from history manually.
- Privacy: `HANDOFF.md` lines 3 and 119 still contain the owner's name. Replacing them in the current version is allowed but not yet approved. Git `user.name` also still has it, so new commits add it.
- A leftover stash "privacy cleanup (staged)" duplicates what is on main. Never drop it without asking.
