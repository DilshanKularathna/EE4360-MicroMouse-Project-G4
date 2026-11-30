# Handoff: maze library test and real-maze mapping (branch `steering-tuning`)

Last updated: 2026-11-27

Related: `handoff/handoff.md` (straight-line tuning), `handoff/handoff_ir.md` (IR array, special cell).

## Goal

1. Test the `lib/Maze` library on the Mega without motors.
2. Explore and map the real maze, then drive back to the start.
3. Next: full 9x9 mapping, then a speed run to the goal (not started).

## Constraints (from the user)

- **No more sensors can be added.** Available: 3 ultrasonics (front, left, right), MPU-6050 gyro, wheel encoders, IR array (line only).
- **Touching a wall while exploring may be penalised.** Use no-contact methods.
- The back of the robot is **not flat** (battery wire sticks out).
- The map **must not change on the way back**.
- The robot starts in the bottom-left cell facing North; the maze lies ahead and to the right.

## Current state

| Step | Status | Result |
|---|---|---|
| Library self-test (`env:maze_test`) | **Passed** | 1281 checks, 0 failed. 9x9 route planning 35 ms |
| 4x4 mapping + return | **Passed** (15:27 run, with no-touch centring) | 16 moves, 16/16 cells, ~49 s, shortest route proven, back at start |
| No-touch centring test (`env:centre_test`) | **Passed** | Side reading after centring within ±0.15 cm, heading change ≤ 0.5° |
| Right ultrasonic offset fix | **Verified** | Centred robot now reads L ≈ 3.0, R ≈ 3.0–3.1. **No mapping run since the change** |
| Ultrasonic noise | **Under investigation** | See Open issues 1 |
| 9x9 mapping | **Not run yet** | `-DMAZE_SIZE=9` is already set in `platformio.ini` |
| EEPROM save, speed run | Not started | `src/main.cpp` has no maze modes yet |

Nothing is committed. `lib/Maze/` and `Arduino_Test/maze_test/` are untracked.

## Files

| File | Contents |
|---|---|
| `lib/Maze/Maze.*` | Wall map (max 9x9), per-side "sensed" bit, visited cells. `MazeData` is ready for EEPROM |
| `lib/Maze/MazeSolve.*` | Flood fill, `nextExploreDir`, `shortestRouteProven`, `planRoute` (shortest, then fewest turns) |
| `lib/Maze/MazePrint.*` | Map and route printing (`---` `\|` wall, `.` `:` not sensed, `x` not visited, `G` goal) |
| `Arduino_Test/maze_test/maze_test.cpp` | Self-test with simulated mazes |
| `Arduino_Test/maze_solve_test/maze_solver_small.cpp` | Real-maze mapping, centring tests, old wall follower and tuning stages |
| `include/config.h` | All tuning values |
| `tools/serial_log.txt` | Serial logs, appended per session (`tools/watch_serial.ps1`, default COM7) |

## How to run

`pio` is not on the PATH. Use the PlatformIO terminal or `~/.platformio/penv/Scripts/pio.exe`. Close the serial monitor before uploading.

```
pio run -e maze_test -t upload        # library self-test, must end with ALL TESTS PASSED
pio run -e maze_explore -t upload     # real-maze mapping
pio run -e centre_test -t upload      # no-touch centring (robot in a dead end, facing out)
pio run -e megaatmega2560 -t upload   # DIP all off = idle mode, prints L/F/R
pio run -e deadend_test -t upload     # wall-bump test (touches the wall, not in use)
pio device monitor -b 115200
```

Start signal: cover the front sensor with a hand, then take it away. The robot starts 3 s later. Press reset for another run. At placement, push the robot gently against the back wall by hand to square it, then slide it to the centre.

Build flags: `MAZE_SIZE` (max 9), `MAZE_GOAL` (cell index `y*size+x`, default top-right; centre of 9x9 = 40), `DEADEND_CENTER`, `DEADEND_SQUARE`, `DEADEND_TEST` (1 = bump, 2 = centring), `HEADING_FROM_WALLS`.

## How mapping works

1. **Start:** centre on the back wall and the left wall with the front sensor, then face North (`startCentre`).
2. **Each cell:** gyro bias refresh, median of 3 readings per sensor, square on a front wall if present, record front/left/right, mark visited (`senseCell`).
3. A side reading of 9–18 cm (`SIDE_UNSURE_CM`) does not overwrite an already known side.
4. `nextExploreDir` picks the direction. The front is read again before driving; a wall there is added to the map and the route re-planned.
5. **Dead-end U-turn** (`deadEndCentre`): centre on the end wall (forward position), turn right, centre on the side wall (sideways position), turn right to the exit. No contact.
6. When every cell is visited: print map and route, drive back to the start with the map frozen. An unexpected wall stops the robot.
7. Safety stop after 400 moves.

## Current values

| Name | Value | Notes |
|---|---|---|
| `ULTRA_RIGHT_OFFSET` | 4.35 | Was 4.72; right sensor read 0.4 cm low |
| `ULTRA_LEFT_OFFSET` / `_FRONT_` | 4.39 / 2.34 | Unchanged |
| `WALL_THRESHOLD` / `FRONT_WALL_CM` | 9 / 15 cm | Walls read 0–8.5, side openings 22+ |
| `WALL_CENTER_CM` / `FRONT_CENTER_CM` | 3.0 / 2.3 | `FRONT_TARGET_CM` = 3.3 (1 cm gap); dead-end centring uses 2.3 |
| `TICKS_PER_CELL_25CM` | 1134 | |
| `GYRO_SCALE` | 1.030 | |
| `HEADING_KP` / `_KD` | 2.0 / 0.0 | |
| `WALL_YAW_GAIN` / `MAX_WALL_YAW` | 1.5 / 10 | Gain was 1.0 at the start of this work |
| `BUMP_TO_CENTER_CM` | 6.0 | Bump method only (off) |
| `WALL_FIT_*` (sketch) | both walls only, agree 2°, gain 0.3, max 2° | Side-wall heading fix |

## Heading and drift

- The gyro heading is **never reset** during a run (bump method off). `gyroCalibrate(100)` refreshes only the bias.
- Turns aim at absolute multiples of 90°, so turn errors do not add up.
- The only in-run correction is the side-wall fit (`applyWallHeadingFix`), now strict, so it rarely applies.
- The gyro keeps updating during sensor reads and front alignment (`gyroWait`, `readAllSensorsGyro`).

## Open issues

1. **Ultrasonic readings change a lot with small movements** in some cells. Idle log of 2026-11-27 15:55:
   - Mostly steady while still: L varies by up to about 0.5 cm, R by about 0.1 cm.
   - L+R ranged from about 6 to 8.5 cm between positions. This suggests an angle or wall-joint effect rather than random noise (inference: the movements made during the log were not recorded).
   - F jumps between about 40 and 51 cm at long range.
2. **Heading offset in the 4x4 run (15:27, before the offset fix):** the gyro read about −3.5° at the end of most moves, probably from crooked placement. All 56 side readings under 1 cm were on the right, mainly in the top row and on the return.
3. **While driving, a sensor fires every 25 ms** (`moveForwardPID`). Sources suggest at least ~29 ms to avoid hearing another sensor's echo.
4. `TICKS_PER_180_DEG` is provisional.

## Failed or rejected methods

| Method | Why |
|---|---|
| Updating the map on the return trip | Added a wrong wall. Map is now frozen on return |
| Trusting every side reading | One 11.7 cm reading removed a real wall; fixed with the unsure band |
| Side-wall heading fix from one wall, gain 0.5 | Errors up to 10°; added about 5° of drift between dead ends |
| Backing into the wall to square up (`DEADEND_SQUARE`) | Worked in test (heading error < 1°), but touching may be penalised and the back is not flat |
| Second front sensor / ToF sensors | No new sensors allowed |

## Next steps

1. **Classify the noise** with idle mode in the bad cell, 20 readings each: (a) robot still, (b) moved 0.5 cm sideways without rotating, (c) rotated about 3° without moving. Check that each sensor is level, firm and square to the wall.
2. **Filtering, depending on the result:** 30 ms between sensors while driving; median of 5 when still; reject readings under 1 cm or more than 2 cm from the median; median then moving average (factor about 0.5) while driving. Filtering will not fix angle effects.
3. **4x4 run** with the new right offset (set `-DMAZE_SIZE=4`). Expect fewer `walls disagree` lines, end-of-move `gyro=` near 0 and no side readings under 1 cm.
4. If a steady heading offset of 2° or more remains: **proposed, not written** — slowly move `headingRef` towards the average steering correction the wall centring keeps applying, only when near the centre with walls on both sides.
5. If drift grows over long runs: re-measure `GYRO_SCALE` (10 turns one way).
6. **9x9 run** (`-DMAZE_SIZE=9`, set `MAZE_GOAL`, charged battery; estimated 4–6 min plus return).
7. Later: save the map to EEPROM, speed run, connect to the DIP modes in `src/main.cpp`.
