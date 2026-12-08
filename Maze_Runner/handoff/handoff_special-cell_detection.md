# Handoff: 2026-12-08, special cell detection and time spent there

Branch `220536U_Testing`. **Uncommitted.** `mission_run` and `mission_full` build (RAM 75.3 %,
flash 33.0 %). **Nothing here has been run on the robot yet.** General run, DIP and tuning notes
are in `handoff/handoff_today.md`.

Goal: spend less time at the two special cells (4x4 exit -> line, and line -> 9x9).

## 1. How the special cells work

### Start special cell (4x4 exit)

- Mission mapping run (`mission_run`, DIP all off): found **from the map**, not from the IR pattern
  (`missionSmallMaze(4, false)`). It is the visited cell with an open side leading out of the 4x4
  (`findExit()`, `lib/MazeRun/Explore.cpp`). The IR array only logs the white seen there.
- The robot faces the opening and drives straight until 1 to 4 sensors are black for 1 cm
  (`LINE_FOUND_CM`). No line within 60 cm = stop.

### End special cell

1. End of line (at line-following speed): after 30 cm of line, 6+ sensors black and raw contrast
   below 60, for 3 cm.
2. Drive straight, encoder-synced, at `LINE_END_DUTY`. Pattern by encoder distance: white 2-6 cm,
   black 8.5-16 cm, second white confirmed after 1.5 cm. A band needs 6 of 8 sensors. Not found
   within 45 cm = stop.
3. Roll on until the axle is over the middle of the black square (IR array is 10.5 cm ahead).
4. Centring (`missionCentreEndCell()`): 300 ms wait + gyro recalibration, skew turn (1-8 deg),
   forward correction (0.5 cm or more), side-wall reading, and 90-degree side centring if more
   than 1 cm off or a side wall is not seen (skipped with DIP SW4 and SW4+SW1).

## 2. Changes made in this session

### Fast approach to the line (fast runs from the 4x4)

- The distance from the exit cell to the line is saved in EEPROM at 3992-3997 (`'L' 'D'` + float).
- Saved by: the mapping run (written after the 9x9 mapping), or a fast run from the 4x4 that finds
  no saved value (written after the 9x9 run, or on a line-stage failure).
- Later fast runs drive `saved - 5 cm` at `LINE_APPROACH_DUTY` (200 ms ramp up, 4 cm ramp down),
  then search at `LINE_SEARCH_DUTY`. The line check runs the whole time.
- Not used when the robot is placed by hand on the start cell (start position varies).

### Phase timing

Each phase prints `TIME <phase> +<ms>` on Serial. After centring, one summary line goes to Serial
and the EEPROM run log (`powershell -File tools\dump_log.ps1`):

`times ms: marker approach search follow endcell roll settle skew fwd walls side done total`

`marker` appears only when a half-seen pattern had to be finished; `approach` only with a fast
approach.

Files: `include/config.h` (`LINE_APPROACH_*`), `lib/LineFollower/LineFollower.{h,cpp}`
(`runLineMode(..., fastCm)`, `lineSearchFoundCm()`, `phaseBegin/Mark/Print`),
`lib/Mission/Mission.{h,cpp}` (`saveLineDist()`, `loadLineDist()`, timing marks).

## 3. Current values (`include/config.h`)

| Setting | Value | Note |
|---|---|---|
| `LINE_SEARCH_DUTY` | 50 | raised by hand from 20 |
| `LINE_END_DUTY` | 50 | raised by hand from 20 |
| `LINE_APPROACH_DUTY` | 50 | equal to the search duty, so **no gain yet** |
| `LINE_APPROACH_MARGIN_CM` | 5.0 | |
| `END_SIDE_OK_CM` | 1.0 | unchanged |

## 4. Mapping again?

**Not needed.** Maps and exit direction are unchanged. The first fast run from the 4x4 searches
without the approach and saves the line distance.

The saved distance is only replaced by a mapping run. If the start cell area of the maze changes,
map again. If a mapping run is reset before the 9x9 mapping ends, an older distance stays.

## 5. To do

1. Upload `mission_run`, do one fast run from the 4x4, note the `times ms:` line and the saved
   line distance.
2. Set `LINE_SEARCH_DUTY` to about 25-30 and keep the approach at 50. This also slows
   `marker` finishing, which uses the same value.
3. Watch the end cell at `LINE_END_DUTY` 50: there is no slow-down before the stop. Check `roll`,
   `fwd` and the `-> move X cm` print. If the robot overshoots, add a slow-down over the last
   ~5 cm in `finishEndMarker()` or lower the duty. Also check the marker is still detected and
   the skew is still measured at this speed.
4. Change one thing per test run.

## 6. Ideas discussed, not implemented

Estimated from the code, not measured. Use the timing line to choose.

- Skip the 90-degree side centring (about 3-4 s): try DIP SW4 / SW4+SW1, or raise
  `END_SIDE_OK_CM` to 1.5.
- Replace the skew turn with a heading offset and let the first 9x9 move correct it.
- Shorten `delay(300)` to about 150 ms; only do the forward correction from 1 cm.

## 7. Note on `handoff_today.md`

It gives the mapping duty (`SPEED_MAP`) as 45; `include/config.h` showed 40 when read in this
session. Check which one is intended.
