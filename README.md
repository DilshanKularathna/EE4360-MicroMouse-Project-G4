# EE4360-MicroMouse-Project-G4 
# The Maze Runner

<p align="center">
  <img src="Doc/robot.jpeg" alt="The Maze Runner robot" width="520">
</p>

**Autonomous maze-solving robot firmware for the Arduino Mega 2560.**  
The robot maps a 4×4 maze, follows a line across the bridge, maps a 9×9 maze, and then drives the fastest route it found.

---

### 🏆 Quick Stats

| Metric | Value |
|--------|-------|
| **MCU** | ATmega2560 (Arduino Mega 2560) |
| **Course** | 4×4 maze → Line bridge → 9×9 maze |
| **Mapping time** | ~3–5 min (full course) |
| **Fast run (9×9 only)** | 9.4 s @ profile 70 |
| **Maps stored** | 2 × 9×9 grids in EEPROM |
| **Sensors** | 3× US, 1× Gyro, 8× IR |
| **Firmware size** | ~65 KB flash / ~6 KB RAM |

---

## Demo video

<p align="center">
  <a href="Doc/video.mp4">
    <img src="Doc/robot.jpeg" alt="Maze Runner demo - click to download video" width="520">
  </a>
</p>

> **Video contents:** mapping run → line following → 9×9 mapping → fast run.  
> **Full video:** [`Doc/video.mp4`](Doc/video.mp4) (click to download)

---
 
## Contents
 
- [The challenge](#the-challenge)
- [Team](#team)
- [How the robot works](#how-the-robot-works)
- [Hardware](#hardware)
- [Repository layout](#repository-layout)
- [Getting started](#getting-started)
- [Running the robot](#running-the-robot)
- [Testing and tuning](#testing-and-tuning)
- [Results](#results)
- [Documentation](#documentation)
- [Acknowledgements](#acknowledgements)
 
---
 
## The challenge
 
Both runs follow the same physical course:
 
```
4×4 maze  →  line  →  9×9 maze
```
 
| Run | What the robot does |
|---|---|
| **Mapping run** | Explores the 4×4 maze until it finds the exit, follows the line to the 9×9 entrance, then explores the 9×9 maze until it finds the white goal cell. Both maps are saved to EEPROM. |
| **Fast run** | Loads the saved maps, plans the lowest-cost route over known openings, and drives it with the selected controller. |
 
## Team
 
<!-- TODO: replace names, index numbers, GitHub handles, and areas. -->
 
| Member | GitHub |
|---|---|
| Deshan Thrimanna | [@username](https://github.com/deshan0) |
| Sunath Rodrigo | [@username](https://github.com/SunathRodrigo) |
| Dunya Sesathi | [@username](https://github.com/sesathieD) |
| Dilshan Kularathna | [@username](https://github.com/DilshanKularathna) |
 
## How the robot works
 
```mermaid
flowchart LR
    A[Power on<br/>DIP switches] --> B{Mode}
    B -->|Mapping| C[Explore 4×4]
    C --> D[Follow line]
    D --> E[Explore 9×9]
    E --> F[(EEPROM<br/>saved maps)]
    B -->|Fast run| G[Load maps]
    F --> G
    G --> H[Plan route<br/>Dijkstra]
    H --> I[Drive route]
```
 
The firmware has eight main systems:
 
| # | System | What it does |
|---|---|---|
| 1 | **Mission control** | Reads the DIP switches, selects the run, and moves between stages. If a stage fails, the robot stops before the next stage. |
| 2 | **Hardware and sensor drivers** | Motor PWM, wheel encoders, three ultrasonic sensors, MPU-6050 gyro, and an eight-channel IR array. |
| 3 | **Mapping and exploration** | Stores walls in a grid and uses flood fill to choose the next cell to explore. Detects the 4×4 exit and the 9×9 white goal. |
| 4 | **Mapping motion and centring** | One-cell moves with encoder distance PID, gyro heading hold, side-wall steering, front-wall stopping, turns, and dead-end centring. |
| 5 | **Line following and special cells** | Weighted IR line position, PID steering, corner recovery, and white–black–white marker detection. |
| 6 | **Saved maps and route planning** | EEPROM save and load with validation. Dijkstra over cell and heading, with costs for forward travel and turns. |
| 7 | **Fast-run execution** | Stop-and-turn and on-the-go turns. Quick and Flow variants reduce time at the special cells. |
| 8 | **Calibration, tests, and logs** | Standalone hardware tests, tuning stages, and saved run logs. |
 
### Sensor fusion in one move
 
During a one-cell move, three sensors work together:
 
- **Encoders** measure the distance travelled. The target is 1,134 counts for one 25 cm cell.
- **Gyro** holds the heading.
- **Side ultrasonics** adjust the desired heading to pull the robot toward the corridor centre.
 
The front ultrasonic reading shortens the stop when a wall is closer than expected.
 
### Route planning
 
The planner finds the lowest-cost route over known openings. The cost model is a planning estimate:
 
| Action | Cost |
|---|---|
| One cell | 0.8 s |
| 90° turn | + 3.0 s |
| U-turn | + 4.0 s |
 
### Fast-run variants
 
| Variant | Behaviour |
|---|---|
| **Stop-and-turn** | Drives a straight segment, stops, and turns in place. |
| **On-the-go (OTG)** | Starts the corner early, drives the outer wheel faster than the inner wheel, and uses gyro angle and rate to time the exit. |
| **Quick** | Reduces time spent at the special cells. |
| **Flow** | Can keep moving from the 4×4 exit into line search, and from the line into the 9×9, when the handoff checks pass. |
 
## Hardware
 
| Part | Used for |
|---|---|
| Arduino Mega 2560 | Main controller |
| DC motors with quadrature encoders | Drive and distance measurement |
| 3 × ultrasonic sensors (front, left, right) | Wall detection and centring |
| MPU-6050 gyro (I²C) | Heading and turn rate |
| 8-channel IR array | Line following, special cells, white goal |
| 4-position DIP switch | Run mode selection |
 
Pin numbers, thresholds, gains, and speed profiles are in `include/config.h`.
 
## Repository layout
 
```
.
├── platformio.ini      Build environments (which program runs)
├── src/                Entry file for the default environment
├── include/            config.h (pins, thresholds, gains) and globals.h
├── lib/                All reusable robot code, one folder per subsystem
├── Arduino_Test/       Competition sketch and standalone test programs
├── Doc/                Tuning guides
├── handoff/            Development notes and decisions
└── tools/              Log capture and plotting scripts
```
 
See [`lib/README.md`](lib/README.md) for a library-by-library guide.
 
## Getting started
 
### Requirements
 
- [PlatformIO](https://platformio.org/) (VS Code extension or CLI)
- Arduino Mega 2560 and a USB cable
- Python 3 (only for the scripts in `tools/`)
 
### Build and upload
 
```bash
# Build the competition firmware
pio run -e mission_run
 
# Build and upload
pio run -e mission_run -t upload
 
# Open the serial monitor (115200 baud)
pio device monitor -e mission_run
```
 
The `-e` option selects the PlatformIO environment, and `-t upload` selects the upload target.
 
## Running the robot
 
The competition build starts in `Arduino_Test/mission_test/mission_test.cpp`, which calls `missionRunMain()`. That function reads the DIP switches and starts the selected run.
 
| DIP switches | Result |
|---|---|
| All OFF | Robot stays still |
| SW1 ON | Mapping run |
| Other combinations | Fast-run variants (see the `RUN_*` enum in `lib/Mission/Mission.cpp`) |
| All ON | **Erases** saved maps, logs, and calibration data from EEPROM |
 
SW1 = 1, SW2 = 2, SW3 = 4, SW4 = 8. The mode is the sum of the switches that are ON.
 
**Mapping run**
 
1. Place the robot in the 4×4 start cell.
2. Set SW1 ON and reset the board.
3. The run starts after a fixed 3-second delay.
 
**Fast run**
 
1. Complete a mapping run first.
2. Place the robot in the same start cell, facing the same direction as in the mapping run.
3. Set the switches for the fast-run variant and reset the board.
 
## Testing and tuning
 
Each subsystem has its own PlatformIO environment, so a problem can be traced to the change that caused it.
 
| Environment | What it checks |
|---|---|
| `tune1_distance` | One-cell distance against a tape measure |
| `tune2_encoder` | Left and right encoder balance, sideways drift |
| `tune3_gyro` | Gyro heading hold on an open straight |
| `tune4_walls` | Gyro and side walls together |
| `otg_straight`, `otg_turn_right`, `otg_turn_left` | On-the-go straight and individual turns |
| `otg_goal`, `otg_goal80` | A full on-the-go route with a detailed log |
| `mission_line` | Line-following trace |
 
Tuning guides:
 
- [`Doc/straight_tuning.md`](Doc/straight_tuning.md)
- [`Doc/otg_tuning.md`](Doc/otg_tuning.md)
 
Computer-side tools in `tools/`:
 
| Script | Purpose |
|---|---|
| `dump_log.ps1` | Captures the saved event log over USB |
| `plot_map.py` | Draws the recorded map and cell sequence |
| `line_trace.py` | Summarises line samples and exports CSV |
 
## Results
 
Measured values from the team's tests:
 
| Test | Result |
|---|---|
| Distance calibration | 24.5 cm measured with 1,111 counts → changed to 1,134 counts per cell → rechecked at 25 cm |
| Motor speed | 28.1, 43.8, and 54.3 cm/s at duty 35, 50, and 60 |
| Maze library check | 1,281 simulated checks against a reference solver, 0 failures |
| 9×9 section | One saved profile-70 run completed 11 of 11 legs in 9.4 s |
 
The 9.4 s figure is the 9×9 section time only, not a full-course time.

## Documentation
 
- [`lib/README.md`](lib/README.md): code structure, libraries, and call chains
- [`Doc/`](Doc/): tuning guides
- [`handoff/`](handoff/): development notes
 
## Acknowledgements

Built as a group project for **EE4360 - Embedded Systems** at **University of Moratuwa**.

## License

**MIT License** — see [LICENSE](LICENSE) for details.
 