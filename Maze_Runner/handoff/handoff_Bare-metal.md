# Handoff: bare-metal PWM, maze solving research, fastest-route mapping (branch `steering-tuning`)

Last updated: 2026-12-01

## Goal

1. Understand and check the bare-metal PWM motor driver, and give it finer duty steps.
2. Find reliable methods to improve mapping accuracy, stability and speed-run time on the current
   hardware (Mega 2560, 3x HC-SR04, MPU-6050, wheel encoders, cells up to 9x9).
3. Implement two of those methods, keeping the code modular and clean:
   - (2) after the goal is found, explore only the cells that matter
   - (4) choose the goal-run route by estimated time, not cell count

## Current state

| Item | Status |
|---|---|
| Bare-metal PWM review | Done. It was correct before the change |
| Finer PWM duty (800 steps) | Done, committed in `7c9aa99`, builds. **Not tested on the robot** |
| Method research | Done (summary below) |
| Method 2 (targeted exploration) | Done, **uncommitted**, builds. **Not run on the Mega or robot** |
| Method 4 (time-based route) | Done, **uncommitted**, builds. **Not run on the Mega or robot** |
| Reverse out of dead ends | Discussed only, no code |

- All 16 PlatformIO environments I built after the route changes compiled.
- 13 files are modified and not committed.
- **Check before running:** `env:maze_explore` in `platformio.ini` has `-DMAZE_SIZE=3` (it was 9
  earlier in this session). A saved EEPROM map only loads if its size matches.

## Active files

| File | Role |
|---|---|
| `lib/MotorDriver/MotorDriver.cpp` / `.h` | `setPWM`, `setMotors` |
| `lib/Maze/MazeSolve.cpp` / `.h` | Exploration flood, time-based Dijkstra, route planning |
| `lib/Maze/Maze.h` / `.cpp` | Wall map, new cell-mask helpers |
| `lib/MazeRun/Explore.cpp` / `.h` | Mapping loop, `planGoalRoute()` |
| `lib/MazeRun/GoalRun.cpp` / `.h` | Goal run |
| `lib/MazeRun/MazeNav.cpp` / `.h` | `MazeRunOptions.routeCost`, per-move timing in `driveRoute` |
| `include/config.h` | `ROUTE_CELL_TIME`, `ROUTE_TURN90_TIME`, `ROUTE_TURN180_TIME` |
| `Arduino_Test/maze_test/maze_test.cpp` | On-Mega solver self-test (rewritten) |
| `Arduino_Test/maze_solve_test/maze_solver_small.cpp` | Build flags (comment change only) |

## Changes made

### 1. PWM (committed)

- `setPWM(pin, freq, float duty)` and `setMotors(float left, float right)`, duty in % (0-100).
- Smallest prescaler that fits: at 20 kHz it is /1, TOP = 799, 800 steps (was 100).
- `OCR = ticks - 1`; 0 % (or anything rounding to 0 ticks, or NaN) disconnects the pin and drives
  it LOW. 100 % keeps the pin high.
- Pins: 5 = Timer3 (OC3A), 6/7/8 = Timer4 (OC4A/B/C). Fast PWM mode 14. Timer0 untouched, so
  `millis()` is unaffected.
- Side effect: StraightMove and front alignment no longer lose the fraction of their duty, so on
  average about 0.5 % more duty than before.

### 2. Time-based route (uncommitted)

- Replaces "fewest cells, then fewest turns" with Dijkstra over (cell, heading).
- Route time = cells x cell + 90-degree turns x turn90 + U-turns x turn180.
- Units are 10 ms. Starting values: cell 80, turn90 300, turn180 400. These are estimates fitted
  from **one** goal-run log (11 cells + 7 turns in 29.9 s), not measured per move.
- `planRoute()` now takes a `RouteCost`. New: `routeTime()`, `fastestRouteProven()`
  (replaces `shortestRouteProven()`; `floodToCell()` was removed).

### 3. Targeted exploration (uncommitted)

- Before the goal is found: unchanged (nearest unvisited cell).
- After: `usefulUnvisited()` marks only unvisited cells a faster route could still pass through;
  `nextExploreDir()` heads to those. When none are left, the known route is proven fastest.
- `MAP_PROVE_SHORTEST` / `mazeOpt.proveShortest` keep their names (they now mean "fastest").
- EEPROM map format is unchanged.
- Peak stack of `usefulUnvisited()` is about 2 KB (calculated, not measured); static RAM use of
  the `maze_explore` build was about 21 % before this change.

## How it was verified

- The solver was checked with a **Python copy** of the new algorithm, not the C++ itself: 450
  random mazes (4x4, 6x6, 9x9), five cost settings, 0 failures. Targeted mapping always ended with
  the true fastest route, visiting 64 % of the cells and 51 % of the moves of **full**
  exploration (goal known from the start in that test).
- Old firmware logic vs new, random 9x9 mazes, white cell unknown at the start (estimates,
  sensing time excluded):

| Maze type | Mapping time | Goal run |
|---|---|---|
| No loops | no change | no change |
| Few loops | about 3 % less | about 0.5 % faster |
| Many loops | about 8 % less | about 3 % faster |

- The Python scripts were in the session scratchpad (temporary, assume they are gone).

## Failed or limited aspects

- No C++ compiler on the PC. Installing one into the scratchpad was blocked by the Claude Code
  permission check, so the C++ solver has only been compiled, never executed.
- Method 2 saves less than first predicted: the old code already stopped once the shortest route
  was proven, and most mapping happens before the white cell is found.
- Route planning time on the Mega was described as "a few milliseconds"; this was **not
  measured**. `maze_test` prints the real value.
- The web search returned no Reddit threads; research is based on forums, blogs, wikis and
  student reports.
- Ultrasonic sensors limit further gains: `EDGE_CORRECTION` stays 0 (edges are about +-5 cm).

## Next steps

1. `pio run -e maze_test -t upload`, serial monitor 115200. Must end with `ALL TESTS PASSED`.
   Note the printed route planning and `usefulUnvisited` times.
2. Run `tune3_gyro` and `tune4_walls` to check the PWM change: `MIN_DUTY_LEFT/RIGHT`,
   `MOVE_END_DUTY`, stopping distance.
3. Set `MAZE_SIZE` correctly, do a mapping run, and watch the
   "cells that could still give a faster route" lines.
4. Do a goal run and read the per-move times. Set `ROUTE_CELL_TIME` (long straights) and
   `ROUTE_TURN90_TIME` (prep+turn plus ramp/stop loss), then compare the estimated time with
   "At the goal in".
5. Tune `SPEED_FAST` (still marked untuned in `config.h`), then repeat step 4.
6. Commit once the tests pass.

### Remaining ideas (not implemented)

| Idea | Benefit | Notes |
|---|---|---|
| Weigh wall readings instead of "newest wins" (`Maze::setWall`) | Mapping accuracy | Highest priority of those left |
| Drive through already visited cells in one move while exploring | Mapping speed | `driveStraightCells()` exists, but it expects a finished map |
| Reverse out of dead ends (mapping only, 1-2 cells, only if the next move is a side turn) | Estimated 2-3 s per dead end (not measured) | Stop on front-sensor distance; `driveStraightCm()` accepts negative values. Keep end-wall centring |
| VL6180X side sensors | Accuracy and stability | Hardware change, then re-tune wall thresholds |
| Diagonals / smooth turns / sensing while moving | Speed | Not suitable with ultrasonic sensors |

### Minor, optional

- `setMotors` switches one side on before the other off when reversing (a brief brake, harmless).
- `Arduino_Test/motor_test/motor_driver_with_gyro.cpp` has its own old copy of `setPWM`.
