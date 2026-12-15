# Firmware code guide

This folder holds the reusable C++ code for the Maze Runner robot. Each subfolder is one library that handles one part of the robot. This guide explains what each library does, which functions matter, and where they are called.

For the project overview, see the [root README](../README.md).

> Describes the `mission_run` build. Check the current source when behaviour matters.

---

## 🤖 The Robot

![The Maze Runner robot](../Doc/robot.jpeg)

> **"No backup. One shot. Against all odds."**

---

---

## 📐 System Architecture

![System Architecture Overview](docs/01-system-architecture-overview.png)

*Complete system architecture showing hardware, drivers, sensing, motion control, navigation, and mission layers.*

---

## Contents

- [How the code is built](#how-the-code-is-built)
- [Where the code starts](#where-the-code-starts)
- [Library map](#library-map)
- [Mission, mapping, and route selection](#mission-mapping-and-route-selection)
- [Motion, sensors, and the line](#motion-sensors-and-the-line)
- [On-the-go turns, safety, tuning, and logs](#on-the-go-turns-safety-tuning-and-logs)
- [Call chains](#call-chains)
- [Key shared names](#key-shared-names)
- [Conventions](#conventions)
- [Finding things in VS Code](#finding-things-in-vs-code)
- [Tuning guides](#tuning-guides)

---

## How the code is built

This repository contains several programs for the same Arduino Mega 2560. Each PlatformIO environment in `platformio.ini` selects a starting file and build options.

| Setting | Meaning |
|---|---|
| `platform = atmelavr` | Selects the AVR toolchain |
| `board = megaatmega2560` | Selects the Arduino Mega 2560 |
| `framework = arduino` | Provides `pinMode()`, `analogRead()`, `Serial.print()`, and the `setup()`/`loop()` structure |
| `monitor_speed = 115200` | Serial monitor baud rate |
| `default_envs = megaatmega2560` | Environment used by `pio run` with no `-e` |
| `extends = env:mission_full` | Inherits settings from another environment |
| `build_src_filter` | Selects the program source. The mission builds exclude the normal sources with `-<*>` and add the mission sketch with `+<../Arduino_Test/mission_test/mission_test.cpp>` |
| `build_flags` | Compiler settings. `-Iinclude` adds a header search path. `-DMISSION_STAGE=6` defines a value before compilation |

PlatformIO uses `src/` as the normal source folder and searches `lib/` for project libraries. Its Library Dependency Finder follows `#include` lines to find the libraries a program needs.

A `.h` file gives the caller the declarations, types, or shared variables it needs. A `.cpp` file contains the function bodies. For example, `MazeNav.cpp` includes `StraightMove.h` so it can call `moveForwardPID()`. The body of `moveForwardPID()` is in `StraightMove.cpp`.

### Which program runs?

| Environment | Entry file | Purpose |
|---|---|---|
| `megaatmega2560` | `src/main.cpp` | Idle sensor display or the turn test, according to the DIP setting |
| `mission_run` | `Arduino_Test/mission_test/mission_test.cpp` | **Competition build.** `MISSION_STAGE=6` selects `missionRunMain()` |
| `mission_full` | Same mission sketch | `MISSION_STAGE=0` selects `missionMain()` |
| `mission_line` | Same mission sketch | `MISSION_STAGE=2` selects the line stage. `LINE_TRACE=1` enables detailed samples |
| `tune1_distance` to `tune4_walls` | `Arduino_Test/maze_solve_test/maze_solver_small.cpp` | `TUNE_STAGE` selects the controller parts to test |
| `otg_turn_right`, `otg_turn_left`, `otg_straight` | `Arduino_Test/otg_turn_test/otg_turn_test.cpp` | One turn or one straight test |
| `otg_goal`, `otg_goal80` | `Arduino_Test/otg_goal_test/otg_goal_test.cpp` | On-the-go route from a saved map, with a detailed log |

When a function name appears in several test sketches, check the active environment's source filter in `platformio.ini`. It tells you which `setup()` started the build.

> **Environment vs DIP mode.** The environment is chosen before compilation and builds a different firmware image. The DIP mode is chosen by the compiled program when the board starts.

---

## Where the code starts

```
mission_test.cpp  setup()
   ├─ initEncoders()        wheel encoders
   ├─ lineBegin()           IR array
   ├─ gyroBegin()           gyro check
   ├─ gyroCalibrate()       bias measurement (robot must be still)
   └─ motor and ultrasonic pin setup

mission_test.cpp  loop()
   └─ missionRunMain()      reads DIP switches, runs one mission
```

`loop()` sets a `done` flag on its first call, so a mission never starts twice. If `missionRunMain()` returns, `loop()` stops the motors.

---

## Hardware & Drivers

![Hardware and Drivers](docs/02-hardware-and-drivers.png)

*Hardware layer and driver modules showing MCU, sensors, motor driver, and EEPROM connections.*

---

## Library map

| Library | Layer | Summary |
|---|---|---|
| `Mission` | Mission | Selects and runs the stages |
| `ModeSelect` | Mission | Reads the DIP switches |
| `MazeRun` | Mapping | Exploration loop, navigation, goal run |
| `Maze` | Mapping | Grid data, solver, EEPROM storage, printing |
| `Motion` | Motion | Straight moves, wall sensing, turns, heading correction |
| `MotorDriver` | Hardware | Motor PWM, encoders, in-place turns |
| `Gyro` | Hardware | MPU-6050 driver |
| `Ultrasonic` | Hardware | Distance sensors |
| `LineFollower` | Hardware and line | IR array, line following, marker detection, white cell |
| `IRArray` | Hardware | Separate IR helper class (not used by `mission_run`) |
| `OtgTurn` | Fast run | On-the-go routes, turns, profiles, logs |
| `SafetyStop` | Fast run | Front-danger stop check |
| `Tuning` | Test | Straight-motion and centring tests |
| `EventLog` | Logging | Event log saved to EEPROM |
| `StatusLed` | Hardware | Timer5 ISR non-blocking blink (3× at special cells) |

---

## Mission, mapping, and route selection

### `Mission/`

| File | Role |
|---|---|
| `Mission.cpp/.h` | Main mission controller. `missionRunMain()` reads the DIP switches and selects the mapping or fast-run sequence. `missionSmallMaze()` and `missionMainMaze()` set different options and call the same `exploreMaze()`. `missionLine()` calls the line follower and centres the robot at the 9×9 entrance. Also contains `smallMazeFast()`, `mainMapLoad()`, `mainMapUse()`, and `fastRuns()` |
| `MissionFlow.cpp/.h` | `fastRunsFlow()` for the Flow mode. `flowIntoMaze()` checks the marker and axle position before a rolling start into the 9×9 |
| `MissionInternal.h` | Declares helpers shared by the two mission source files. The bodies are in `Mission.cpp` |

Mapping run order:

1. `missionSmallMaze(4, false)` explores the 4×4 maze. When it finds the exit it saves the map. `saveExitDir()` saves the direction the robot must face to leave that cell in a later fast run.
2. `missionLine(!mazeExitStart)` follows the line. On `LINE_DONE_END` it calls `missionCentreEndCell()` to position the robot at the 9×9 entrance.
3. `missionMainMaze(true, true)` maps the 9×9 maze into a separate EEPROM slot. `MISSION_PROVE_ROUTE` defaults to 1, so mapping can finish once the known route to the white goal is proven fastest under the route cost model.

If the 4×4 stage fails, line following is skipped. If line following fails, 9×9 mapping is skipped.

### `ModeSelect/`

| Function | What it does |
|---|---|
| `modeBegin()` | Sets the four switch pins as inputs |
| `modeReadRaw()` | Reads each switch and adds its value (SW1 = 1, SW2 = 2, SW3 = 4, SW4 = 8) |
| `modeReadStable()` | Samples every 5 ms. Each change restarts a 200 ms timer. Returns the value after 200 ms without change |

Used by `src/main.cpp`, the mission code, and the DIP test.

### `MazeRun/`

| File | Role |
|---|---|
| `Explore.cpp/.h` | Exploration loop. `senseCell()` reads the walls and writes them into the map. `exploreMaze()` calls the solver to choose a direction and `MazeNav` to execute it. Checks for the 4×4 exit (`findExit()`) or white goal, and calls `mazeSave()` |
| `MazeNav.cpp/.h` | Connects a maze instruction to a physical move. `faceDirSquaring()` turns toward a map direction. `driveOneCell()` checks the front and calls the straight controller. `driveRoute()` executes a list of turns and straight segments. `deadEndCentre()` controls the dead-end sequence. Defines `mazeMap`, `mazeCell`, `mazeHeading`, and `mazeOpt` |
| `GoalRun.cpp/.h` | `goalRun()` plans and drives a stop-and-turn route to the goal. The competition fast run calls `goalRun(true)` after the line stage. `mazeMain()` is a separate entry for standalone maze firmware |

---

## Maze Map & Algorithms

![Maze Map and Algorithms](docs/05-maze-map-and-algorithms.png)

*Map data structure, flood fill, Dijkstra route planning, and route proof algorithms.*

![Maze Navigation](docs/04-maze-navigation.png)

*Phase 1 exploration flow: BFS frontier search, exit detection, and map proof logic.*

---

### `Maze/`

| File | Role |
|---|---|
| `Maze.cpp/.h` | Grid data. `reset()`, `neighbour()`, `setWall()`, `hasWall()`, `isKnown()`, `setVisited()` |
| `MazeSolve.cpp/.h` | Algorithms. `nextExploreDir()` uses flood fill. `planRoute()` uses cell and heading to select a route over known openings. `routeTimes()` and `stepTime()` compute Dijkstra route costs. `routeCandidateCells()` decides whether more exploration could give a faster route |
| `MazeStore.cpp/.h` | Saves, loads, validates, and erases EEPROM map records |
| `MazePrint.cpp/.h` | Formats maps and route commands for serial output |

**Map model**

- Coordinates are `(x, y)`. `x` increases east and `y` increases north.
- Each cell is one number: `y * gridSize + x`.
- Each wall side has three states: unknown, known open, known wall.
- `setWall()` updates both cells that share the side.
- The software grid is 9×9 for both stages. For the 4×4 stage the start cell is placed in the middle, so the physical maze can lie in any direction.

**Exploration step**

1. `senseCell()` takes median readings. A front reading below 15 cm or a side reading below 9 cm counts as a wall.
2. Check for the 4×4 exit or the 9×9 white goal.
3. `nextExploreDir()` picks a direction using flood fill. Ties prefer straight, right, left, then back.
4. `faceDirSquaring()` turns the robot.
5. `driveOneCell(true)` rechecks the front, then calls `moveForwardPID()`.

**Route planning costs (planning estimates)**

| Action | Cost |
|---|---|
| One cell | 0.8 s |
| 90° turn | 3.0 s |
| U-turn | 4.0 s |

**EEPROM maps.** `mazeLoad()` checks the record identifier, format version, map size, and checksum. The 4×4 and 9×9 maps use separate slots.

---

## Motion Control

![Motion Control](docs/03-motion-control.png)

*Motion control layer: distance PID, gyro heading hold, wall centering, speed profiles, and heading fix.*

---

## Motion, sensors, and the line

### `Motion/`

| File | Role |
|---|---|
| `StraightMove.cpp/.h` | `moveForwardPID()` is a one-cell wrapper for `moveForwardCells(1)`. `moveForwardCells()` uses encoder distance, gyro yaw, and ultrasonic readings to compute motor duty. Also `useSpeed()` |
| `Sensing.cpp/.h` | `senseMedian()` filters the three ultrasonic distances. `wallError()` calculates the distance from the desired side-wall position. `waitForHandSignal()` currently starts the run after a fixed 3-second delay |
| `Turns.cpp/.h` | `turnBy()` works out the target angle and calls `turnDegreesWith()`. `alignToFrontWall()` corrects the distance from the front wall |
| `HeadingFix.cpp/.h` | `headingFixAfterMove()` applies a wall-based correction to the reference heading after a move, when samples permit |

**One forward move**

1. `driveOneCell(true)` checks the front distance.
2. `moveForwardCells(1)` sets a target of 1,134 encoder counts (25 cm). It compares the target with the average of both wheel counts.
3. The distance PID and speed profile set the motor duty. Two agreeing front readings can shorten the stop.
4. `wallError()` steers. With two walls, the robot shifts its desired yaw away from the closer wall. With one wall, it compares against the calibrated centre distance. In open sections the gyro alone supplies heading feedback.
5. The controller records whether it reached the target and the final heading error.
6. `headingFixAfterMove()` may correct the reference heading for the next move.

**What "centring" means**

| Type | Method |
|---|---|
| Corridor centring | Side ultrasonic steering while moving |
| Dead-end centring | Front ultrasonic sets the position along the corridor. In the two-turn version, a side wall sets the position across it |
| End-special-cell centring | IR marker edges estimate skew and forward position, with an optional sideways correction before the 9×9 |

### `MotorDriver/`

| Function | What it does |
|---|---|
| `setMotors(left, right)` | Signed duty percentage. Positive is forward. Uses 20 kHz PWM |
| `setPWM(pin, freq, duty)` | Sets the Mega hardware timers. A duty of zero holds the output LOW |
| `stopMotors()` | Sets all four motor outputs to zero |
| `initEncoders()` | Sets up channels A and B and registers interrupts |
| `leftEncoderISR()`, `rightEncoderISR()` | Compare the previous and new A/B state to find direction. Four edges per cycle. Forward gives a positive count on both wheels |
| `resetEncoders()` | Clears both counts with interrupts disabled |
| `turnDegreesWith()` | In-place gyro turn that reduces duty as the angle error shrinks. Can fall back to encoder counts if the gyro stops tracking |

Encoder counts are `volatile` because the interrupts change them outside normal program flow.

### `Gyro/`

| Function | What it does |
|---|---|
| `gyroBegin()` | Starts I²C, checks the sensor identity, sets ±1,000°/s range |
| `gyroCalibrate()` | Averages samples while still to find the bias. Keeps the previous bias if samples vary too much |
| `gyroUpdate()` | Reads Z rate, subtracts bias, multiplies by elapsed time, adds to yaw |
| `gyroYaw()`, `gyroRate()` | Return the stored angle and latest rate |
| `gyroResetYaw()` | Sets yaw to zero |
| `gyroCheck()` | Confirms the gyro is awake and in the right range, and reapplies settings if not |

### `Ultrasonic/`

| Function | What it does |
|---|---|
| `readUltrasonic(trig, echo)` | Sends a 10 µs trigger, times the echo, halves the round-trip. Returns `100.0` on timeout |
| `correctDistance()` | Applies the per-sensor offset and scale |

`readAllSensorsGyro()` reads front, right, and left in sequence and updates the gyro during the waits. `senseMedian()` in `Motion/` takes three readings per sensor and returns the median.

---

## Line Follower

![Line Follower](docs/06-line-follower.png)

*Line follower module: PID controller, corner pivot logic, marker detection state machine, and skew measurement.*

---

### `LineFollower/`

| File | Role |
|---|---|
| `LineFollower.cpp/.h` | Reads the eight IR channels directly with `analogRead()`. `lineReadSensors()`, `linePosition()` (centre is 3,500 on a 0–7,000 scale), `lineFollowStepAt()` (PID steering and corner recovery), `runLineMode()`, `finishEndMarker()`, `markerUpdate()`, `skewUpdate()`, `skewMeasure()`, `lineTraceSave()` |
| `WhiteCell.cpp/.h` | `whiteCellHere()` and `checkWhiteCell()` detect the white goal using the same IR readings. `StraightMove.cpp` samples it while entering a cell, and `Explore.cpp` checks it at the cell centre |

**End special cell.** `missionCentreEndCell()` can make three corrections: angle (turn by the skew estimate), forward position (middle of the black band), and optional sideways position (turn to the left wall, set distance with the front ultrasonic, turn back).

### `IRArray/`

A separate class with raw readings, threshold readings, and a line-position helper. `mission_run` does not use it. Trace IR readings through `lineReadSensors()` in `LineFollower.cpp`.

---

## On-the-go turns, safety, tuning, and logs

### OTG Turns - 3 Phase State Machine

![OTG Turn Phases](docs/08-otg-turn-phases.png)

*On-the-go turns: Cruise → Turn → Exit phases with pivot geometry, wall centring, and drift correction.*

---

### `OtgTurn/`

| File | Role |
|---|---|
| `OtgRoute.cpp/.h` | `otgDriveRoute()` executes a complete route. `otgRouteCheck()` checks the route fits the controller (for example, a rolling start needs a straight first move, and a U-turn between straights is not supported) |
| `OtgTurn.cpp/.h` | `otgRun()` executes a single-turn or straight test. Also shared wall-steering and sample-buffer helpers |
| `OtgGoal.cpp/.h` | `otgGoalRun()` is a standalone 9×9 run wrapper |
| `OtgLogStore.cpp/.h` | Saves or prints detailed test samples. `otgLogSaveRoute()` is used by the dedicated OTG test builds |
| `OtgTurnConfig.h`, `OtgTurnConfig60.h`, `OtgTurnConfig70.h`, `OtgTurnConfig80.h` | Defaults and profile values |
| `OtgProfile60.cpp`, `OtgProfile70.cpp`, `OtgProfile80.cpp`, `OtgParamsFill.h` | Make the profile values available as parameter sets. `otgProfileParams()` selects a set at runtime |
| `OtgInternal.h` | Helpers and sample format shared within the library |

Profile 60 is a starting point copied from profile 70. Its cruise duty is reduced and the other values still need retuning.

**One on-the-go turn**

1. Track progress along the straight using encoders and gyro heading.
2. Start the turn before the centre of the turn cell, using the turn radius, estimated speed, and heading error.
3. Drive the outer wheel faster than the inner wheel.
4. Add a small prediction from the gyro rate. When the predicted angle reaches 90°, return to straight control and ramp up the duty.

---

## Mission Control & Run Modes

![Mission Control and Run Modes](docs/07-mission-control-and-run-modes.png)

*Phase 2 mission control: DIP mode selection, 3-stage mapping, speed runs, and continuous flow mode.*

---

### `SafetyStop/`

`safetyFrontDanger()` uses estimated speed to compute stopping distance. It also checks whether the front reading matches the wall the map predicts. `otgDriveRoute()` calls it during front sensing. The controller can stop for an unexpectedly close wall, a stalled wheel, or a timeout.

### `Tuning/`

`stageRun()` runs the selected straight-motion test and prints encoder counts, distance, heading, and wall error. `centreTest()` and `deadEndTest()` exercise the centring routines. `maze_solver_small.cpp` selects and calls them.

### `EventLog/`

`elogStart()` and `elogDump()` start the saved event log and print it after reset. Log bytes are queued and written when the EEPROM is ready. `Sensing.cpp` starts the log, the mission sketch dumps it at startup, and `MazeStore.cpp` pauses logging during direct map access to EEPROM. Capture it on a computer with `tools/dump_log.ps1`.

### `StatusLed/`

`ledBegin()` and `ledSignal(3)` drive a status LED on pin 52 via Timer5 overflow ISR (~490 Hz). Blinks 3× (150 ms on/off) at each special cell: 4×4 exit, end special cell, white goal. Non-blocking, works during flow runs.

---

## Call chains

Start from the question and follow one function at a time.

**Where does a one-cell move start?**

```
missionRunMain()
  → missionSmallMaze() / missionMainMaze()
  → exploreMaze()
  → driveOneCell(true)
  → moveForwardPID()
  → moveForwardCells(1)
  → setMotors()
```

**Where does a wall reading enter the map?**

```
exploreMaze()
  → senseCell()
  → senseMedian()
  → readAllSensorsGyro()
  → readUltrasonic()
(back in senseCell) recordSide() → Maze::setWall()
```

**Where is the fast turn executed?**

```
missionRunMain()
  → fastRuns()
  → otgFastMaze()
  → otgDriveRoute()
  → setMotors()
```

In Flow mode, `fastRunsFlow()` can reach `otgDriveRoute()` through `flowIntoMaze()`.

---

## Key shared names

| Name | Meaning |
|---|---|
| `mazeCell` | The robot's current cell |
| `mazeHeading` | The direction the robot faces in the grid |
| `headingRef` | Target angle in degrees |
| `gyroYaw()` | Measured angle |
| `leftEncoderCount`, `rightEncoderCount` | Wheel counts. Defined in `MotorDriver.cpp`, declared `extern volatile long` elsewhere, and updated by the encoder interrupts |
| `MISSION_STAGE` | Compiler flag that selects which mission entry runs |
| `TICKS_PER_CELL_25CM` | Encoder counts per 25 cm cell (1,134) |
| `WALL_CENTER_CM`, `WALL_THRESHOLD` | Corridor centre distance and side-wall detection threshold |
| `driveOneCell(true)` | The `true` allows the function to update the map if its front check finds a wall |

All pins, thresholds, gains, and speed profiles are in `include/config.h`. Shared variable declarations are in `include/globals.h`.

---

## Conventions

- One folder per subsystem. Keep a library's `.h` as small as the callers need.
- Put pin numbers and tunable values in `include/config.h`, not in library code.
- Change one parameter at a time when tuning, and record the test and result in the commit message or in `Doc/`.
- Do not copy this guide's function names into new code without checking the source. Update this file when a function moves or is renamed.

---

## Finding things in VS Code

- **Go to Definition** opens the function body.
- **Find All References** lists every caller.
- To see what a build runs, check the active environment in `platformio.ini`.

---

## 📚 Tuning guides

| Guide | Location | Covers |
|---|---|---|
| **Straight-line tuning** | `Doc/straight_tuning.md` | 5 stages: distance → encoder sync → gyro only → gyro+walls → maze run |
| **OTG turn tuning** | `Doc/otg_tuning.md` | 3 stages: straight+centre → single turns → full route. Profiles 60/70/80 |
| **Phase 1 Integration** | `docs/Phase1_Integration_Guide.md` | Exploration loop, exit detection, map proof |

### Quick tuning reference

| Stage | Env | Key Parameters |
|---|---|---|
| Distance | `tune1_distance` | `TICKS_PER_CELL_25CM`, `kpL/R`, `MIN_DUTY_*` |
| Encoder sync | `tune2_encoder` | `ENC_SYNC_KP` |
| Gyro hold | `tune3_gyro` | `HEADING_KP`, `HEADING_KD` |
| Wall centring | `tune4_walls` | `WALL_CENTER_CM`, `WALL_YAW_GAIN`, `MAX_WALL_YAW` |
| OTG straight | `otg_straight` | `OTG_WALL_YAW_GAIN`, `OTG_HEAD_KP/KD`, `OTG_WALL_YAW_KI` |
| OTG turn | `otg_turn_right/left` | `OTG_PIVOT_LEAD_CM`, `OTG_END_LEAD_S` |
| Full OTG route | `otg_goal` | `OTG_CRUISE_DUTY`, `OTG_WALL_YAW_KI` |

---

## 📊 Simulation & Testing

![Simulation and Testing](docs/09-simulation-and-testing.png)

*PC simulator with spec-compliant arena generation, Unity acceptance tests, and stress runner.*

---

## 🔗 Quick links

| Resource | Link |
|---|---|
| Teleplot VS Code extension | https://marketplace.visualstudio.com/items?itemName=Teleplot.teleplot |
| PlatformIO docs | https://docs.platformio.org |
| MPU-6050 register map | https://invensense.tdk.com/wp-content/uploads/2015/02/MPU-6000-Register-Map1.pdf |