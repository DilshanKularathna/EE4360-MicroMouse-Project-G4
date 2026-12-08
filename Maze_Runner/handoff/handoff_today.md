# Handoff: 2026-12-08, full run, end cell centring, on-the-go tuning

Branch `220536U_Testing`. Last commit `05e127e` ("Line test+ Full run"). **Everything below is
uncommitted**, all builds pass (`mission_run`, `mission_line`, `maze_explore`), and nothing has
been run on the robot since these changes unless a note says so.

## 1. Where the run stands

`env:mission_run` is the competition firmware: 4x4 (any start cell, any facing) -> start special
cell -> line -> end special cell -> 9x9 mapping -> fast runs. DIP switch, read at reset. SW4 is
used again (it read ON by itself on 2026-12-07; if it does again, build with
`-DMISSION_IGNORE_SW4=1` and the SW4 rows below are not reachable):

| DIP | Run |
|---|---|
| all off | Mapping run: 4x4 -> line -> 9x9, maps saved |
| SW1 | Fast run from the 4x4 start cell (same facing as the mapping run), stop-and-turn |
| SW1 + SW3 | Same, 9x9 with on-the-go turns, profile 70 |
| SW2 + SW3 | Same, 9x9 with on-the-go turns, profile 80 (**changed**: was line start, 70) |
| SW4 | As SW1 + SW3 (70), no 90-turn sideways centring on the end cell |
| SW4 + SW1 | As SW2 + SW3 (80), no 90-turn sideways centring on the end cell |
| SW1 + SW2 | Fast run from the line start (4x4 skipped), stop-and-turn |
| SW4 + SW2 | Fast run from the line start, on-the-go 70 (tuning; the old SW2 + SW3) |
| SW4 + SW1 + SW2 | Fast run from the line start, on-the-go 80 (tuning) |
| SW2 | Line + 9x9 mapping |
| SW3 | 9x9 mapping only (robot on the end special cell) |
| SW1 + SW2 + SW3 | Erase the saved 9x9 map |

The 70 / 80 on-the-go profile is now picked at run time (`otgProfileParams()`), so `-DOTG_PROFILE`
is no longer needed for `mission_run`.

The maps stay in EEPROM across uploads: a speed or tuning change does **not** need a new mapping
run. Map again only if the maze, the goal or the start changes.

## 2. Speeds in use

| Run | Value | Where |
|---|---|---|
| Mapping (4x4 + 9x9) | duty 45, `SPEED_MAP` (**new, not tuned**) | `include/config.h` |
| Line following | duty 60, `LINE_BASE_DUTY` | `include/config.h` |
| Fast run, stop-and-turn | duty 80, `SPEED_FAST3` | `MISSION_GOAL_SPEED` in `lib/Mission/Mission.cpp` |
| Fast run, on-the-go 9x9 | duty 70, OTG profile 70 | `lib/OtgTurn/OtgTurnConfig70.h` |
| Turns on the spot | up to duty 45, `TURN_SPEED` | `include/config.h` |

- Change the fast-run row with a build flag, e.g. `-DMISSION_GOAL_SPEED=SPEED_FAST2` (duty 70).
- Back to the old mapping speed (35): `-DMISSION_MAP_SPEED=SPEED_EXPLORE`.
- On-the-go at 80: `-DOTG_PROFILE=80`.

`SPEED_MAP = {45, 2.0, 0.0, 1.2, 8.0, 1.0, -1.5, 240, 8.0, 6.0}`. Ramp (240 ms) and slow-down
(8 cm) keep the same acceleration and braking per duty as the tuned 35 row. Wall gain 1.2,
wall max 8 and steer max 6 are estimates between the 35 and 60 rows. Watch for weaving (lower
`wallGain`) or stopping past the centre (raise `decelCm`).

## 3. End special cell centring (`missionCentreEndCell()`, `lib/Mission/Mission.cpp`)

Runs after the line, before every 9x9 run (mapping and fast runs). Order:

1. **Roll to the centre (new).** After the second white strip is confirmed the robot keeps
   driving straight at `LINE_END_DUTY` until the axle is on the middle of the black square
   (`IR_ARRAY_AHEAD_CM` = 10.5 cm behind the IR array), then stops. Before, it stopped about 3 cm
   short and drove a separate correction. In `finishEndMarker()`, `lib/LineFollower/LineFollower.cpp`.
2. **Gyro.** 0.3 s settle, recalibrate, yaw = 0.
3. **Angle.** From the black square edges seen by the outer IR sensors. Turn only for 1 to 8 deg.
   `SKEW_MAX_DEG` **lowered from 20 to 8**: the robot enters nearly straight, and the edge
   readings scatter (one run read -24.6 / +11.4 / -6.9 deg on the same cell).
4. **Forward/back check.** Drives a correction only if still 0.5 cm or more off.
5. **Sideways (restored today, now conditional).** Reads L and R once. Both walls present and
   `|L - R| / 2 <= END_SIDE_OK_CM` (1.0 cm) = no turns. Otherwise turn left 90, set the left
   wall distance with the front sensor, turn right 90. Set `END_SIDE_OK_CM -1` to always do it.
6. **North.** The heading now becomes 9x9 North.

Removed today: the side-wall squaring (drive 5 cm back, 10 cm forward, 5 cm back, read the side
walls, turn). The `END_SQUARE_*` settings are gone.

Run log lines: `centre: skew ...`, `centre: L .. R .. ok` or `-> left wall`,
`centre: done, heading error ...`.

Why sideways came back: for a short time the sideways step was removed and left to the first
9x9 move (wall steering + hold fix + front-wall align). That works for mapping, but the
on-the-go run only nudges off the walls and has little room on its first leg.

## 4. Other changes today

- **No drive back to the goal after mapping.** New `mazeOpt.driveToGoal` (default true, in
  `lib/MazeRun/MazeNav.h`); the mission sets it false, so the 9x9 mapping stops where the last
  cell was mapped and saves the map there. Other maze firmwares are unchanged.
- **On-the-go turn log.** After an on-the-go 9x9 the run log gets one line per turn:
  `t3R o4.2 L1.3 R4.8 m0.9/2.6` = turn 3 right, overshoot 4.2 deg, side readings at the turn,
  closest left / right wall on the next leg (centred = about 3 cm).
- `env:mission_line` now uses the `config.h` IR values (`-DIR_CAL_FROM_EEPROM=0`), as `mission_run`.

Also uncommitted, from a separate change today (not described in detail here, see the code):

- `env:mission_run_fastmap`: `MISSION_PROVE_ROUTE=1` (stop once the fastest route is proven,
  `routeCandidateCells` in `lib/Maze/MazeSolve.cpp`) + `MISSION_FAST_BACKTRACK=1` (drive through
  visited cells without sensing in each).
- `env:mission_run_u180`: `DEADEND_U180=1`, dead end = end-wall centring + one 180 turn.
- `OtgTurnConfig70.h`: `OTG_PIVOT_LEAD_CM` 2.0 -> **1.7**, `OTG_PIVOT_YAW_COMP` 0.2 -> **0.3**.
  The comments next to them still describe the old values.

## 5. How to tune the on-the-go 9x9 at duty 70

1. Upload `mission_run` (maps are kept). DIP **SW4 + SW2** (80: SW4 + SW1 + SW2), reset.
2. Robot on the line, facing the end cell, **at least 30-40 cm before the end of the line**
   (no end check in the first 30 cm, `LINE_MIN_FOLLOW_CM`). A straight part is best.
3. Hand signal. Line -> end cell centring -> on-the-go 9x9.
4. Plug in, `powershell -File tools\dump_log.ps1`. Read after every one or two runs (the log is small).

Values in `lib/OtgTurn/OtgTurnConfig70.h`, one at a time, 2-3 runs each (the same turn scatters
up to ~2 cm by chance):

| Seen | Change |
|---|---|
| Exits on the outer side (late turn) | `OTG_PIVOT_LEAD_CM` up 0.3-0.5 |
| Exits on the inner side / clips the post (early) | `OTG_PIVOT_LEAD_CM` down 0.3-0.5 |
| Overshoot `o` above 5 deg | `OTG_HEAD_KD` 0.08 -> 0.10 |
| Weaving on straights | `OTG_HEAD_KD` 0.06, then `OTG_CLOSE_WALL_GAIN` 3 |
| U-turn second turn exits inner / outer | `OTG_PIVOT_YAW_COMP` up / down 0.1 |
| Stops past the goal | `OTG_DECEL_CM` 12 -> 14 |

If a run hits a wall on the first leg, check the `centre:` lines first: a bad start position is
not fixed by the turn settings.

## 6. Still to do

- Test the full run (DIP all off) with the new centring and `SPEED_MAP`.
- Tune `SPEED_MAP` if it weaves or overshoots.
- Tune the on-the-go 9x9 (section 5).
- Check `MARKER_CENTRE_OFFSET_CM` if the robot stops consistently off the end cell centre.
- Commit. Leave out `tools/serial_log.txt` and `tools/map.png` (test output).
