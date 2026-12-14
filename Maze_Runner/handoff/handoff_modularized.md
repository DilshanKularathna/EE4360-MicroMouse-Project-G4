# Handoff: modular code, speed-run tuning and 3x3 maze test (branch `steering-tuning`)

Last updated: 2026-12-01

To resume: read this file first. Older notes: `handoff/handoff.md` (straight-line tuning),
`handoff/handoff_ir.md` (IR array), `handoff/handoff_maze_test_maze_mapping.md` (mapping),
`Doc/straight_tuning.md` (tuning procedure). Where they differ, this file is newer.

## 1. Goal

1. Map the maze, find the white special cell, stop on it and save the map to EEPROM.
2. From the start cell (hand signal or reset), drive the shortest route to the goal without
   stopping every 25 cm, at a higher speed (`SPEED_FAST`).
3. Keep the code modular and easy to tune, with separate tuned values per speed (the tuned
   35-duty values must not be lost).
4. Current focus: test on a **3x3 maze**: exploration, then goal run, then speed run.

## 2. Current state

| Item | Status | Notes |
|---|---|---|
| Library refactor (`Motion`, `MazeRun`, `Tuning`) | Done, builds | No full mapping + goal run confirmed on the robot since |
| `config.h` / `globals.h` clean-up | Done, builds | All values identical; only unused `MAX_DUTY` removed |
| Turns at duty 45 | **Passed by gyro data** (3 runs, errors within 0.7 deg) | Real (physical) angle **not confirmed**, see section 5 |
| Straight move, gyro only, duty 35 (`tune3_gyro`) | **Passed** (3 runs, yaw within +-0.7 deg) | Run after the gyro range change, before the front-wall slow-down |
| Front-wall slow-down | Written, builds | **Not tested on the robot** |
| Gyro + walls, duty 35 (`tune4_walls`) | 1 run passed (rmsWallErr 0.53) | Still wanted: 2 centred, 1 near left, 1 near right. That run was before the gyro range change |
| `SPEED_FAST` row (duty 60) | **Not tuned** | Starting values only |
| 3x3 mapping + goal run | **Set up, no result yet** | `maze_explore` has `MAZE_SIZE=3`, `GOAL_RUN_SPEED=SPEED_FAST` |
| Git | **Nothing committed** | Last commit `5477daf` "added speed profiles" |

### Current values

| Setting | File | Value | Was |
|---|---|---|---|
| `TURN_SPEED` | `include/config.h` section 6 | 45 | 30 |
| `TURN_KP` | same | 1.0 | 1.2 |
| `TURN_MIN_DUTY` / `TURN_TOLERANCE_DEG` / `TURN_BALANCE_GAIN` | same | 22 / 1.0 / 0.1 | unchanged |
| `GYRO_SCALE` | `config.h` section 2 | 1.030 | measured on the old +-250 range |
| Gyro range | `lib/Gyro/Gyro.cpp` | +-1000 deg/s (`0x1B = 0x10`, 32.8 LSB) | +-250 (`0x00`, 131.0) |
| `FRONT_BRAKE_CM` / `FRONT_CONFIRM_CM` | `config.h` section 3 | 20 / 2.0 | new |
| `TICKS_PER_CELL_25CM` | `config.h` section 2 | 1134 | unchanged |

Speed rows (`config.h` section 4):

| Row | topDuty | headingKp | headingKd | wallYawGain | maxWallYaw | ffHigh | ffLow | rampMs | decelCm | steerMax |
|---|---|---|---|---|---|---|---|---|---|---|
| `SPEED_EXPLORE` | 35 | 2.0 | 0.0 | 1.5 | 10 | 1.0 | -1.5 | 150 | 5 | 5 |
| `SPEED_FAST` | 60 | 2.0 | 0.03 | 0.8 | 6 | 1.0 | -1.5 | 400 | 12 | 8 |

Turn values are **not** part of the speed rows: mapping and the goal run share them.

## 3. Active files

| File | Contents |
|---|---|
| `include/config.h` | All tuning values, in 10 sections (list at the top of the file) |
| `include/globals.h` | Shared variables only |
| `platformio.ini` | Environments and build flags |
| `Arduino_Test/maze_solve_test/maze_solver_small.cpp` | Thin sketch that picks what runs (`maze_explore`, `tune*`, tests) |
| `lib/Motion/` | `Sensing`, `StraightMove` (straight move, speed rows, front slow-down), `HeadingFix`, `Turns` |
| `lib/MazeRun/` | `MazeNav`, `Explore` (mapping, white cell), `GoalRun` (goal run, DIP / EEPROM entry) |
| `lib/Tuning/` | Tuning stages 1-4, wall autotune, dead-end and centring tests |
| `lib/Maze/` | Wall map, flood fill, route planning, `MazeStore` (EEPROM) |
| `lib/LineFollower/` | Line follower, `WhiteCell` |
| `lib/MotorDriver/` | PWM, encoders, turn controller |
| `lib/Gyro/` | MPU-6050 yaw |
| `src/main.cpp` | `megaatmega2560` DIP-mode firmware (idle and turn test) |

To write a new test: copy the pattern of `maze_solver_small.cpp`, set `driveOpt` / `mazeOpt`,
and call the library functions.

## 4. Changes made

1. Split the large maze solver into `lib/Motion`, `lib/MazeRun` and `lib/Tuning`; removed the old
   wall follower (the `LINE_MODE` hook is kept). No values changed.
2. Reorganised `config.h` into one sectioned file; `globals.h` now holds shared variables only.
3. User's own change: new bare-metal PWM in `lib/MotorDriver` (float duty, 0.125 % steps at
   20 kHz). Effective duty may be up to about 1 % higher than before.
4. Gyro range widened to +-1000 deg/s, because turns at duty 45-60 exceeded 250 deg/s.
5. Turn test in `src/main.cpp` now plots to Teleplot (`tgt`, `yaw`, `enc`, `rate`, `duty`) and
   prints `encDeg` and `peakRate`.
6. Turn settings changed to 45 / 1.0.
7. Front-wall slow-down (`lib/Motion/StraightMove.cpp`): when two front readings agree on the
   wall position, the move is shortened so the normal slow-down ends at `FRONT_TARGET_CM`.
   It never lengthens a move or reverses. The immediate stop remains as a backup.
8. `platformio.ini`: `maze_explore` set to a 3x3 maze (it was 9x9).

## 5. Failed aspects and open problems

| Problem | Detail | Status |
|---|---|---|
| 180 turn at duty 60 failed | `error=12.1`, `TIMEOUT`: gyro clipped at 250 deg/s | Fixed by the range change |
| 180 turn at duty 45 physically wrong, gyro said fine | The range edit was not in the file during that run | Fixed (edit applied) |
| Encoders read 8-16 % more angle than the gyro | Wheel slip (harmless) **or** `GYRO_SCALE` too low on the new range | **Open.** Check the finishing angle on the floor. If off: `GYRO_SCALE` = 1.030 x real angle / 180 |
| Swing to the right when stopping at a front wall | `gyroEnd` 1.6-2.8 deg: motors cut at duty about 25-32 | Fix written, **untested** |
| `SPEED_FAST` wobbles and corrects late | Seen at 60; side sensors are read only every 75 ms | Open: needs tuning, maybe a code change |
| 9x9 runs on 2026-11-30 stopped early | "wall that is not in the map" / "move went wrong" | Re-test before relying on 9x9 |
| Accidental new goal run | Carrying the robot over the front sensor counts as a hand signal | Press reset before picking it up |
| Building all environments at once | Some fail at random (probably file locks), pass on rebuild | Not a code problem |

## 6. Next steps

1. **Check the front-wall slow-down:** upload `tune3_gyro`, 3 runs. Expect the log line
   `Front wall ahead - slowing, stop at cm=...`, `gyroEnd` under about 1 deg, no wall contact.
   If swing remains, try `decelCm` 7 in `SPEED_EXPLORE`.
2. **Check the real turn angle:** upload `megaatmega2560`, DIP SW4 + SW1, reset, hand signal.
   The robot should finish facing exactly opposite its start (+90, -90, 180), within about 3 deg.
3. **3x3 mapping and goal run at 35:** in `maze_explore` set
   `-DGOAL_RUN_SPEED=SPEED_EXPLORE` for the first test (see section 7).
4. **Commit** on `steering-tuning` once one mapping run and one goal run behave well.
5. Finish `tune4_walls` at 35 (2 centred, 1 near left, 1 near right; pass: `rmsWallErr` under
   about 0.7, `closeFrac` 0).
6. **Tune the speed run:** `tune3_gyro_fast` (`ffHigh`, `headingKd` 0.03 to 0.1, `headingKp`),
   then start/stop (`rampMs`, `decelCm`, `ffLow`), then `tune4_walls_fast` (`wallYawGain` 0.8 to
   0.6 to 0.5, `maxWallYaw`, `steerMax`). On a 3x3 maze set `TUNE_CELLS=2` (the `_fast`
   environments say 4).
7. Set `GOAL_RUN_SPEED=SPEED_FAST` again and do full goal runs, then return to 9x9
   (`-DMAZE_SIZE=9`).

Optional, offered but not approved: turn settings per speed row.

## 7. How to run the maze test

1. White patch in one cell (not the start). Without one, add `-DWHITE_CELL=0 -DMAZE_GOAL=8`.
2. DIP **SW1 + SW2 on** (new mapping), upload `maze_explore`, serial monitor 115200.
3. Robot centred in the bottom-left cell facing North, maze ahead and to the right. Reset, wait
   for calibration, hand signal. Expect `Map saved to EEPROM.`
4. **All DIP off** before any reset, otherwise it maps again.
5. Goal run: robot back on the start facing North, hand signal. The map survives re-uploads.

| DIP (read at reset) | `maze_explore` behaviour |
|---|---|
| All off | Saved map: goal runs. No map: mapping |
| SW2 | Goal runs |
| SW1 + SW2 | New mapping |
| All on | Erase the saved map |

Upload from PowerShell (`pio` is not on PATH):

```powershell
& "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe" run -e maze_explore -t upload
```

Serial logging to `tools/serial_log.txt`: `tools/watch_serial.ps1` (close other serial monitors).

## 8. Working agreements

- Ask before large changes; do not change tuned values during clean-ups.
- No separate environment per maze size: use `maze_explore` only.
- Revert unrequested changes when asked; commit only when asked.
- No more sensors can be added. Touching walls while exploring may be penalised.
