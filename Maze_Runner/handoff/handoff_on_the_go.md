# Handoff: on-the-go (OTG) turns

Written 2026-12-03, updated 2026-12-04 (stage C results). Branch `steering-tuning`. Nothing from
this work is committed yet.

## Goal

Add a separate library and run mode where the robot takes 90° turns **without stopping**: it pivots on
the inner wheel while the outer wheel keeps driving. It is used for the maze goal run, to replace the
stop-and-turn.

Constraints from the user:
- Advise before implementing design choices.
- Do not change existing config files or variables. All OTG settings live in `lib/OtgTurn/OtgTurnConfig.h`.
- DIP SW2 only stays the stop-and-turn speed run. SW2+SW3 is the on-the-go run.
- The user does not want to read plots. All information comes through serial messages, logged to
  `tools/serial_log.txt`, which Claude reads.

Current phase: fine-tuning, because long runs at higher duty hit walls.

## Current status

Working at duty 40 (about 33 cm/s on straights):
- On-the-go turns work, left and right, in the maze and on open floor.
- The whole goal route was driven once in 11.4 s, against about 29.9 s with stop-and-turn.

Tuning stages (full guide: `Doc/otg_tuning.md`):

| Stage | Test env | Result |
|---|---|---|
| A: straight, centring | `otg_straight` | Passed (after the bug fix below). Stops within 0.4 cm of target, stays within about 1 cm of centre, small right bias. |
| B: right turn | `otg_turn_right` | Passed. No overshoot, yaw error -1.3 to -1.8° after stopping. No settings changed. |
| B: left turn | `otg_turn_left` | Turn itself passed (yaw error 0.1–0.2°). Two issues after the turn, see below. |
| C: whole route | `otg_goal` or SW2+SW3 | **2 of 2 runs reached the goal after fixes 1–4 (2026-12-04).** Margin is thin, see "Stage C after the fixes". |

Open issues from the left-turn runs:
1. **Run 1 probably caught a post.** About 62 cm into the exit the yaw drifts right by about 15° while
   the right wheel drives faster. Not confirmed with the user.
2. **Heading creeps left after a left turn.** In runs 2 and 3 both sides are open for about 20 cm after
   the turn, so only the gyro steers. The gyro reads -90.3° (straight) but the left wall then reads 2.0
   and 1.1 cm instead of 3, so the robot really points about 3° left. This is gyro drift. It is not a
   turn-setting problem. `OTG_WALL_YAW_KI` is the intended fix and is still 0.

## Stage C results (2026-12-04, duty 40, log lines ~15029-16066 of `serial_log.txt`)

Route (20 legs): `F1 R F2 R F1 L F1 L F2 R F1 L F2 L F2 R F1 L F1 R F1 R F1 L F1 R F4 R F1 L F2 ...`.
Leg 13 is the long F4 heading East along row 1 (col 2 to col 6). Turn 14 is R (South) at row 1 col 6.

| Run | KI | Result |
|---|---|---|
| 1 | 0.0 | ABORTED "heading lost", legs 13/20, 19.8 s, 47.9 cm into the F4, yawErr 22. |
| 2 | 0.5 | ABORTED "wall ahead that is not in the map", legs 14/20, 21.7 s, along 1.5 cm after turn 14, front 15.2, wallAt 16.8, corr 10.3, wallBias -3.1. |
| 3 | 0.5 | Same, along -0.7, front 13.1, corr 14.9, wallBias -4.1. Turn 14 was src=E (no front fix in the F4). |

All 13 turns before that were clean in every run (yaw at pivot within ±2°, corr within ±1 cm, except one 3.0).

**Diagnosis:**
- The gyro drifts about -0.2°/s: wallBias reaches -3 to -4° after about 20 s. The robot turns in
  both directions (net +90°), so a `GYRO_SCALE` error cannot explain this. It is a rate offset drift.
- With KI 0, nothing corrects the drift. In the F4 the robot is about 4° off the corridor and hits
  the wall or post (heading lost). This is the same failure as the old duty-45 turn-7 abort.
- With KI 0.5, the steering is corrected, but **dead reckoning still uses the raw gyro yaw**
  ([OtgRoute.cpp:139](../lib/OtgTurn/OtgRoute.cpp#L139): `h = yaw + dir0Deg`). The robot really drives
  straight down the F4, but the position estimate goes about 4° off it: 100 cm × sin 4° ≈ 7 cm
  sideways (to the North). The front-wall fixes only correct along the leg, so this sideways error
  is never removed. After the right turn it becomes a 7–15 cm error along the new leg. The real
  wall (at 37.5 cm, matching the map) then looks 10–15 cm too close, and the "not in the map" stop
  fires. The sign and size match both runs (corr +10.3 with bias -3.1, +14.9 with bias -4.1).
- The front-fix gate `fabs(yaw - hdg) < 5` and the heading-lost check also ignore `bias`. With a
  bias of -4.1 most F4 front readings were rejected (run 3: turn 14 src=E).
- The log keeps only the **first** 160 samples (12 s). Every failure was after 19 s, so no samples
  of the failures exist.

**Fixes (1–4 built 2026-12-04 with the user's OK; `otg_goal`, `maze_explore` and `otg_turn_right` compile, maze firmware RAM 66.4%):**
1. Dead reckoning with the corrected heading: `h = (yaw - bias + dir0Deg) * DEG_TO_RAD`.
2. Gates use the corrected target: front fix `fabs(yaw - (hdg + bias)) < 5`; heading lost
   `fabs(yaw - (hdg + bias)) > OTG_EXIT_MAX_YAW_ERR`.
3. At each turn start, clamp the dead-reckoned sideways offset from the leg centre line to
   ±`OTG_LATERAL_MAX_CM` (1.5 cm, the clearance; the robot got past the posts, so it cannot be further
   off). Nothing else corrects it. The turn report now prints `lat=` (the offset before the clamp) and
   `bias=` (wallBias at the turn start).
4. Ring-buffer log: keeps the **last** 160 samples. `otgLogFinish()` puts them in time order and is
   called in `otgPrintLog`, `otgPrintTeleplot` and the EEPROM save. `LOG_VERSION` is now 5 (the turn
   record grew). This also applies to the single-turn tests: they now keep the last 4 s, so the
   start ramp may be cut off.
5. Optional: check the gyro offset calibration (warm-up time, or re-zero while waiting for the
   hand signal), because 0.2°/s is large.

## Stage C after the fixes (2026-12-04, duty 40, KI 0.5, log lines ~16097-16527)

| Run | Result | Time | Final wallBias | Final yawErr |
|---|---|---|---|---|
| 1 | AT THE GOAL, 20/20 legs, stopped 49.7 of 50 cm | 29.77 s | -3.6 | -7.0 |
| 2 | AT THE GOAL, 20/20 legs, stopped 49.7 of 50 cm | 29.59 s | **-5.0 (at the limit)** | -9.9 |

For comparison, the stop-and-turn estimate for this route is 81 s.

- All 19 turns: src=F, corr within ±1.1 cm (turn 14: -0.3 and 0.0, before the fix +10 to +15),
  yaw at pivot within 0 to -4.6°. `lat` is within ±1.7 cm everywhere except turn 14 (end of the F4):
  -4.1 and -5.6. The clamp is what saves that turn.
- **The heading error grows mostly in the F4 (leg 13).** Run 2 bias: turn 13 -1.3, turn 14 -3.4, end
  -5.0. Run 1: -0.5, -2.0, -3.6.
- **In the F4 the robot runs against the right (South) wall:** R = 0.3–1.3 cm for about 60 cm
  (centred = 3, tyre clearance 1.5), while the gyro error goes to -9°. The robot travels parallel to
  the wall, but the gyro says it points 9° left. So the gyro's "straight" is about 8° off by then, and
  the bias (KI 0.5) only catches up partly. L = 25.5 over col 3, where the map has a wall: probably
  a lost echo because of the angle.
- Not yet known: whether the drift is per time (gyro offset changes after calibration) or per turn
  (CW/CCW scale asymmetry: the error adds up when turns alternate R/L). The bias grows a little on
  every leg, and most on the long F4 where the walls give it time.

Rough speed table: duty 35 is about 28 cm/s, 40 about 33, 45 about 38, 50 about 43.

## Gyro motion test + KI 1.0 runs (2026-12-04, log after line 18269)

**Gyro motion test: the gyro itself is fine.**
- Test A, wheels in the air, duty 40. DLPF 0: still 0.007, motors -0.006, still -0.015 deg/s.
  DLPF 3: 0.001 / 0.002 / -0.004 deg/s. So the motors running do not disturb it, and the DLPF
  makes no real difference.
- Test B, 8 on-the-spot turns between two squarings (gyroOff, deg):
  R 0.05, -0.60, -0.01, 0.59 (mean 0.01). L 1.62, 0.35, -0.12, -0.31 (mean 0.39 = 0.05°/turn).
  This is within the squaring repeatability. `GYRO_SCALE` is fine and needs no separate R/L value.
- The "gyro was off by -6.3 … +2.8" at the START of each test B run is not drift. The yaw is not
  updated while `waitForHandSignal()` runs, so the first `gyroUpdate()` multiplies one noisy rate
  sample by the whole wait (dt is not limited in `gyroUpdate`). It does no harm in the goal run,
  because `startOfRun()` recalibrates and resets the yaw.

**But in the goal runs the gyro "straight" is still about 4–6° off by the end.** Run 3 (KI 1.0): at
the end of the F4 the robot is centred between both walls (L 2.7, R 3.0) with yaw-hdg about -4.5.
The error grows about 0.2°/s: bias -1.2 already at turn 2 in run 3, -2.0 at turn 7, -5.2 at turn 14,
-5.8 at turn 16. It only happens while really driving. Candidates left: floor vibration at
speed (test A had the wheels in the air), or the pivot turns (test B was on-the-spot turns).

**KI 1.0, BIAS_MAX 8, duty 40:**
| Run | Result | Time | Final bias |
|---|---|---|---|
| 1 | AT THE GOAL | 29.82 s | -4.0 |
| 2 | AT THE GOAL | 30.02 s | -5.2 |
| 3 | User stopped it. Turn 17 (R, row 3 col 8, South → West) hit something at about 55°: rate fell to 34 then reversed while the outer wheel kept going at 35 cm/s, inner at 0. "turn timeout" only after 2.5 s. Bias -5.8, the largest so far. | 27.4 s | -5.8 |

The stall check did not fire because the outer wheel kept spinning (slipping or lifted). A turn
that stops rotating is not detected.

**Proposed next (waiting for the user):**
1. "Turn blocked" stop: during a turn, after the first 150 ms, if |rate| < 30°/s for 150 ms, stop at once.
2. Gyro test C (floor driving, no turns): dead end facing out with a straight corridor of at least 3
   cells. Square on the back wall, then 4 times: forward 2 cells and back at duty 40, gyro-held. Square
   again and print gyroOff, once with DLPF 0 and once with DLPF 3.
   - About 2° or more: floor vibration. Use DLPF 3 for the runs.
   - About 0: the pivot turns are the source; test them next.
3. Ask the user what turn 17 hit (front wall, inner post, outer wall).

**User (2026-12-04): the robot's back is not straight, so backing into a wall is not an accurate
reference.** Test B still compares two squarings. If the back seats the same way each time, the
difference is valid. Its spread (±0.6° over 8 turns) shows the seating repeats to about 0.6°, so a
per-turn error above about 0.1° would have shown. That is far below the 4–6° seen in the runs.
New reference proposed instead of squaring: the **wall-slope** method. Drive a gyro-held pass (no
wall steering) along a straight wall at least 3 cells long, and fit the side reading against the
distance driven. The slope gives the angle to the wall, to about 0.3° over 50 cm. Measure a pass
before and after the thing under test (floor driving, pivot turns), on the same heading. The
difference is the gyro error, and neither the start placement nor the robot's back matters.

## Speed-up runs (2026-12-04, log after line 19899)

The user raised `OTG_CRUISE_DUTY` in `OtgTurnConfig.h` (KI 1.0):

| Duty | Result | Time | Final wallBias |
|---|---|---|---|
| 50 | AT THE GOAL | 23.78 s | -5.0 |
| 60 | AT THE GOAL | 19.85 s | -3.4 (bias only -2.2 at turn 19, lower than at 40) |
| 70 | ABORTED "heading lost", leg 4, 4.0 s | - | 0.3 |

Duty 70 diagnosis:
- Every turn exit is 1.5–3 cm toward the OUTER side (leg 1 L=1.3, leg 3 R=0.8, leg 4 L=5.6–6.1, with
  the right sensor blind on the wall). In leg 4 at 26 cm the yaw jumped +15° with equal wheel
  speeds, which means a hit.
- Cause: at about 63 cm/s the inner wheel needs about 75 ms to stop, so the pivot really starts
  2–3 cm late. Turns spin at about 235°/s (about 120 at duty 40). One 4° overshoot (turn 1).

**Duty-70 profile (first estimate, untested):** `lib/OtgTurn/OtgTurnConfig70.h`, switched on by
`OTG_PROFILE_70 1` at the top of `OtgTurnConfig.h`. Each value is `#ifndef`-guarded, so build flags
still win. The user's own values are unchanged in `OtgTurnConfig.h`, plus an exact copy in
`OtgTurnConfig.h.bak` (the only edits to the original: the profile switch, and an `#ifndef` around
`OTG_DECEL_CM`). Profile values: cruise 70, `PIVOT_LEAD_CM` 0 → 2.0, `END_LEAD_S` 0.10 → 0.11,
`WALL_YAW_GAIN` 1.5 → 1.2, `HEAD_KD` 0.03 → 0.04, `DECEL_CM` 8 → 12. Next: run at 70. If the exits
still drift outward, raise the pivot lead to 2.5. If the inner tyre touches a post, lower it.

**Duty 70 with the profile: AT THE GOAL in 16.57 s** (final bias -2.3, all turn exits within
about 1 cm). Saved as `OtgTurnConfig70.h.bak` (identical copy).

**Duty 80 with the duty-70 values:** ABORTED "heading lost", leg 7, 5.7 s. The exits went outward
again (leg 1 L=1.3, leg 5 L=1.0, leg 6 R=0.1–0.5, leg 7 hit at about 20 cm). Turns spin at
270–298°/s, with about 5° overshoot after right turns.

**Duty-80 profile (first estimate, untested):** `OtgTurnConfig80.h`. The switch in `OtgTurnConfig.h`
is now `OTG_PROFILE` (0 = file only, 70, 80; currently 80). Values: cruise 80, `PIVOT_LEAD_CM` 3.0
(stopping distance about v²: 2.0 at 63 cm/s gives about 3.1 at 75 cm/s), `END_LEAD_S` 0.12,
`WALL_YAW_GAIN` 1.2, `HEAD_KD` 0.05, `DECEL_CM` 16. Tune the pivot lead first: 3.5 if the exits
still go outward, 2.5 if the inner tyre touches a post.

**Duty 80 with the first profile (log lines ~21332-21545): AT THE GOAL in 14.06 s, final bias -2.1.**
The user says it "sometimes hits the wall" (only this one duty-80 run was logged). Turn exits look
fine (within about 1.5 cm, mixed sides), so the pivot lead stays at 3.0. Problem: it rubs the RIGHT
wall on legs 6, 7 and 15 (R=0.5–0.9), and on leg 13 (the F4: R=0.0–0.1 for about 30 cm), while the gyro
reads yaw -3 to -7 (pointing away from the wall) and the wheel speeds are equal. So the robot is really
parallel to the wall, and the gyro heading is about 6° off by t=8.8 s. Dead reckoning agrees: lat -2 to -3
(it thinks it is LEFT of the line) at turns 10, 14 and 16. The centring offset sits at its 6° cap, and
the bias integrator reaches only -2.1° (legs take half the time of duty 40).
**Tune 2 (in `OtgTurnConfig80.h`, first estimate saved as `OtgTurnConfig80.h.bak`):**
`OTG_WALL_YAW_MAX` 6 → 8 (base got an `#ifndef` guard, value unchanged), `OTG_WALL_YAW_KI` 1.0 → 2.0.
The `OTG PARAMS` line now also prints `wallMax=`. Pass: R/L stay at 1.2 cm or more on the F4 and the
legs after left turns, and |bias| below 8. If it still rubs: cap 10. If it weaves between the
walls: KI 1.5, cap 7.

**New maze mapped (goal top-left, 19 legs).**
- **Tune-2 duty-80 run (log ~21781-22128): AT THE GOAL 12.36 s, but caught in turn 12 (R, F1, L).**
  The right-turn exit was still spinning right at 100–180°/s when the left pivot began 12 cm later.
  The robot was about 17° off and blocked for about 300 ms; the turn took 714 ms. It also came within
  0.5–0.8 cm of a wall on legs 1, 4, 6 and 7.
- **Duty-70 run on the new maze (log ~22152-22345): AT THE GOAL 14.10 s.** The user saw it touch the
  right wall on the last leg. Legs 15–18 ran about 2 cm right of centre (R=0.9–1.5) while the gyro
  read -3 to -6° (pointing away), so the gyro error was about 5°. Bias was only -1.1 (KI 1.0), and the
  close-wall push gave 0.6° at 1.3 cm.

**Tune 3 (`OtgTurnConfig80.h`; tune 2 saved as `OtgTurnConfig80_tune2.h.bak`):**
- `OTG_OUTER_DUTY` = cruise - 10 (70): turns spin at the duty-70 rate.
- `END_LEAD_S` 0.11.
- `OTG_CLOSE_WALL_CM` 1.5 → 2.0 and `OTG_CLOSE_WALL_GAIN` 3 → 4. The base file got `#ifndef`
  guards; its values are unchanged.
- KI 2.0 and cap 8 are kept.

**New log data (LOG_VERSION 6):**
- Each turn line now ends with `v=` (speed at the pivot start, cm/s) and `over=` (how far it rotated
  past the new heading in the first 500 ms after the turn).
- It also shows `legMinL=` and `legMinR=`, the closest side readings on the leg before that turn.
  These cover the whole run, unlike the 12 s sample buffer.
- The result line shows `lastLegMinL/R`.
- `OTG PARAMS` prints `closeCm` and `closeGain`.

**Tune-3 run (log ~22473-22666): ABORTED "heading lost" on the last leg (18/19, 13.41 s).**
- Turns are clean: no blocked turn, `over=` 0–3.4°, and bias stayed at 0.1–0.6, so there was no gyro
  drift this time.
- The right front hit the goal-cell post at d=17.9. The yaw jumped +20° (r=264) with equal wheel
  speeds. The robot was about 2.3 cm right of centre (L=4.7–5.2, right side open) after turn 18 R
  (v=36).
- Most turn exits in both directions come out about 2 cm to the RIGHT. The duty-70 run and the
  tune-2 run show the same. Centring then swings the robot into the left wall on F2 legs
  (leg 4 L=1.1, leg 15 L=0.8). That is the "drift in the last part".
- Right exits on the right side mean the right turns start early. Left exits on the right side mean
  the left turns start late.
- `v=` at the pivot is 36–52 cm/s on F1 legs and 73–75 on longer legs.

**Tune 4:**
- New `OTG_PIVOT_LEAD_SKEW_CM` (base 0 = no change; used in `OtgRoute.cpp` only): right turns use
  lead - skew, left turns lead + skew.
- Duty-80 profile: 1.5, so R lead 1.5 and L lead 4.5. Tune 3 is saved as `OtgTurnConfig80_tune3.h.bak`.
- `OTG PARAMS` prints `leadSkew=`.
- Next: if the exits still come out right, raise it to 2.0. If they go left, lower it to 1.0. If right
  exits are fine but left exits vary with `v=`, scale the lead with the speed at the pivot.

**Tune-4 duty-80 run (log ~22898-22950): ABORTED on leg 4 (3.5 s).** Right turn 2 ran at v=73 with
lead 1.5 (because of the skew). It came out on the outer side and got stuck at yaw -15 with r about 0,
so a fast right turn needs the full lead. **The user then switched to duty 70 for good.** The duty-80
files stay as they are (tune 4 is active in `OtgTurnConfig80.h`; tunes 2 and 3 are in `.bak` files).

**Duty 70, version 1, 3 runs on the new maze (log ~22985-24230):** 2 ABORTED on the last leg (13.8 s),
1 AT THE GOAL in 14.18 s.
- Both aborts happened at the final U-turn (turn 17 R, F1, turn 18 R). The exit of turn 17 crossed
  yaw 0 while still turning at 72–118°/s (`over=` 7.2 / 12.0; the good run had 46°/s, over 0.8).
  Turn 18 then started already rotated 7–12° and still spinning. The robot came out on the right and
  hit the goal-cell post.
- Left-turn exits mostly come out on the right, the outer side (legMinR 0.6–1.5). The good run still
  ended at R=0.9 with the gyro 5–7° off and the bias at about 0.

**Duty-70 tune 2 (`OtgTurnConfig70.h`; version 1 = `OtgTurnConfig70.h.bak`, unchanged):**
- `HEAD_KD` 0.04 → 0.08.
- `PIVOT_LEAD_CM` 2.5 with `SKEW` 0.5, so the right lead is 2.0 (unchanged) and the left lead is 3.0.
- `WALL_YAW_KI` 2.0, `WALL_YAW_MAX` 8.
- `CLOSE_WALL_CM` 2.0, `CLOSE_WALL_GAIN` 4.

## Active files

New, untracked:
- `lib/OtgTurn/OtgTurnConfig.h`: all OTG settings, overridable with build flags.
- `lib/OtgTurn/OtgTurn.h/.cpp`: single-turn driver `otgRun(dir, approachCells, exitCells, params, yaw0)`. `dir` 0 is the straight test.
- `lib/OtgTurn/OtgRoute.h/.cpp`: `otgDriveRoute()`, the whole goal route without stopping.
- `lib/OtgTurn/OtgGoal.h/.cpp`: `otgGoalRun()`, which plans, waits for the hand signal and drives.
- `lib/OtgTurn/OtgLogStore.h/.cpp`: saves the run log to EEPROM (address 128+) and dumps it at boot. `LOG_VERSION` is 4.
- `lib/OtgTurn/OtgInternal.h`: shared internals. `OTG_MAX_SAMPLES` is 160.
- `Arduino_Test/otg_turn_test/`, `otg_goal_test/`, `speed_test/`: test sketches.
- `tools/dump_log.ps1`: resets the board and captures the saved EEPROM run into `serial_log.txt`.
- `Doc/otg_tuning.md`: the tuning guide.

Modified:
- `platformio.ini`: envs `speed_test`, `otg_turn_right/left/right50/left50`, `otg_straight`, `otg_goal`, `otg_goal50`. The user also changed `maze_explore` to `GOAL_RUN_SPEED=SPEED_FAST3`.
- `lib/ModeSelect/ModeSelect.h/.cpp`: new `MODE_SPEED_RUN_OTG = 6`.
- `lib/MazeRun/GoalRun.cpp`: runs `otgGoalRun()` in mode 6.
- `Arduino_Test/maze_solve_test/maze_solver_small.cpp`: calls `otgLogDump()` at boot.
- `tools/serial_log.txt`: the run logs. Search it with `grep -a` (it contains binary bytes).

Tools: `pio` is at `~/.platformio/penv/Scripts/pio.exe` (not on the bash PATH). Log with
`powershell -File tools\watch_serial.ps1 -Seconds 180` (COM7, appends to `serial_log.txt`).

## Changes made

- OTG library, route driver, goal run, EEPROM log and the extra DIP mode (SW2+SW3).
- Controls: gyro heading hold (Kp 2.0, Kd 0.03, FF 1.0); side-wall centring as a heading offset (1.5°/cm, max 6°, readings above 5.5 cm ignored); front-wall position fix for where the turn starts; dead-reckoned pose; turn ends when `yaw + rate * OTG_END_LEAD_S >= 90`.
- Safety stops: wheel stall, heading lost after a turn, wall ahead, timeouts. "Wall not in the map" only triggers below 30 cm, because long-range ultrasonic echoes are unreliable.
- `OTG_WALL_YAW_KI` (default 0): slowly turns the wall error into a gyro heading correction, to cancel gyro drift on long runs.
- `OTG_CRUISE_DUTY` is 40 (the user edited it from 35).
- Memory: `OTG_MAX_SAMPLES` 200→160 and `OTG_MAX_TURNS` 40→24, because RAM reached 79% in the maze firmware (now 65%).
- **Straight-test bug fix, [OtgTurn.cpp:221](../lib/OtgTurn/OtgTurn.cpp#L221):** the front-wall trigger is now skipped when `dir == 0`.
- `env:otg_straight` drives 3 cells and stops on the centre of the 4th (a 4-cell corridor including the start cell). If the user meant 4 cells ahead, set `-DOTG_APPROACH_CELLS=4`.
- Teleplot output is optional (`OTG_TELEPLOT 0`). The same data is in the `o t=...` log lines.

## Failed attempts and corrections

- First clearance estimate ignored the sweep of the inner tyre around the pivot. Corrected, and added the front-wall trigger, side centring and start centring.
- The side sensor saw wall ends (7–11 cm) and swerved the robot 3–4° before a turn. Fixed by ignoring readings above 5.5 cm and stopping wall steering at the turn cell.
- First goal run aborted with "wall ahead that is not in the map" because of a long-range echo. Fixed with the 30 cm limit and a 3 cm cap on far-reading corrections.
- **Straight test turned left at the end.** The front-wall trigger fired at 67 cm, before the 75 cm stop, and started a turn with direction 0. Fixed (see above).
- Duty-45 run aborted at turn 7 with "heading lost". Diagnosed as gyro drift plus being off centre. Led to `OTG_WALL_YAW_KI`, not yet tuned.
- Several runs aborted about 1.3 s after the start with "left wheel stalled" (probably a hand in front of the robot).
- Old EEPROM logs become unreadable after a log-format change (expected, `LOG_VERSION` bumped).

## Next step

Stage C at duty 40: 2 of 2 runs reached the goal after fixes 1–4 (see "Stage C after the fixes").
`OTG_WALL_YAW_KI` is 0.5. Next (proposed to the user 2026-12-04):
1. Find where the gyro error comes from (no code change). (a) Robot still for 60 s with
   `gyro_test.cpp` (uncomment it in `env:motor_test`): if yaw moves more than about 2°/min, it is
   time drift. Calibrate longer, or warm up first. (b) If it stays still, it is per turn: check the
   CW and CCW scale separately with on-the-spot turns (`turn_test.cpp`).
2. Config-only change: `OTG_WALL_YAW_KI` 0.5 → 1.0 and `OTG_WALL_BIAS_MAX` 5 → 8, so the
   correction keeps up in the F4 and does not hit the limit. Then 3 runs at duty 40. Pass: reaches the
   goal every time, R in the F4 stays at 1.5 cm or more, |wallBias| below 6.
3. Only then raise `OTG_CRUISE_DUTY` to 45 and repeat stages A, B and C.

**Gyro still test done (2026-12-04, log after line 16554):** robot still for 86 s, yaw -0.09 to
-0.56°, so the drift is 0.0055°/s (0.33°/min). This is NOT plain time drift (that would be about
0.16° over a 30 s run, and the runs needed about 9°). The error must come from motion. Two candidates:
- (a) the gyro offset shifts while the motors run (vibration or supply noise). Note: `gyroBegin()`
  never sets the MPU DLPF (register 0x1A = 0, 260 Hz bandwidth), so vibration goes straight into the rate.
- (b) a per-turn scale error that differs for CW and CCW (`GYRO_SCALE` is one value for both).

Run 2 numbers: the gyro "straight" was about 9.4° off at t = 19 s (bias -3.4 plus the 6° wall offset,
robot parallel to the wall), after 13 turns (7 R, 6 L).
**Built 2026-12-04:** `Arduino_Test/gyro_motion_test/gyro_motion_test.cpp`, env `gyro_motion_test`.
Test A runs once at boot (one hand signal, DLPF 0 then DLPF 3, prints `GYRO A ...` lines). Then
test B repeats, alternating R and L, one hand signal each (prints `GYRO B dir=.. gyroOff=.. perTurn=..`;
+ = the gyro reads more clockwise than the robot is). Also built: `OTG_WALL_YAW_KI` 0.5 → 1.0 and
`OTG_WALL_BIAS_MAX` 5 → 8 in `OtgTurnConfig.h` (for the next stage C runs). Test design:
(A) Wheels lifted: 10 s still, 20 s motors at duty 40 with no steering, 10 s still. Print the yaw
change per phase. (B) On the floor in a dead end: square on the back wall (`squareOnBackWall`
prints "gyro was off by"), 8 right turns on the spot, square again. Then the same with 8 left turns.
The difference gives the CW and CCW scale errors.

Open questions for the user:
- Did the left-turn run 1 touch the post at about 62 cm into the exit?
- Should the work be committed to `steering-tuning`? They have not said yes.

## Duty-70 tune 3 + single-turn retest (2026-12-04)

**Tune-2 runs (log ~24462-25430):**
- Run 1: AT THE GOAL in 14.07 s. It ended at R=0.3, and the bias built up to +2.3.
- Run 2: ABORTED at the U-turn. Turn 18 started 7.5° rotated toward the turn.
- Run 3: "turn timeout" at leg 9. Left turn 9 (lead 3.0) came out on the INNER side (L=1.7), hit the
  post, then sat stuck for 2.5 s with the left wheel slipping.
- Over 6 duty-70 runs the same turn exits up to about 2 cm off on EITHER side. That is scatter, not a
  left/right bias, so the skew was a mistake. Damping 0.08 reduced the turn-17 overshoot only a
  little (5.7–7.5°).

**Tune 3 (`OtgTurnConfig70.h`; tune 2 = `OtgTurnConfig70_tune2.h.bak`):**
- Lead back to 2.0 with skew 0.
- New `OTG_PIVOT_YAW_COMP`, used in `OtgRoute.cpp` only (base 0 = off, max `OTG_PIVOT_YAW_COMP_MAX`
  2.5 cm). Each degree the robot is already rotated toward the turn (`yaw - hdg - bias`) at the turn
  point moves the turn start that many × COMP cm later. Rotated the other way, it moves earlier.
- Duty-70 value: 0.2 cm/deg. `OTG PARAMS` prints `yawComp=`.

**Proposed next (agreed with the user): retest single turns at duty 70 before more route runs.** The
user asked whether to retune straight, left and right from the start.
- The straights are fine: no weave, and the bias works.
- The open question is the turns. The route turns at two speeds: about 40 cm/s after one-cell legs and
  about 62 cm/s after longer legs, with one fixed lead.
- New envs `otg_turn_right_short` and `otg_turn_left_short` (`OTG_APPROACH_CELLS=1`, about 40 cm/s at
  the turn) sit next to `otg_turn_right` and `otg_turn_left` (2 cells, about 60 cm/s). All four use
  the duty-70 profile.
- Plan: 4 runs of each, at a turn cell WITH a front wall (a clean turn point).
- Compare the exit side readings and `yawError`/`peakRate` per speed. If the slow and fast leads
  differ, make the lead depend on the speed at the turn start.
