# Handoff: 2026-12-08, `mission_run` available modes

Branch `220536U_Testing`, last commit `05e127e`. **Everything is uncommitted.** `mission_run` builds
with the current working tree (RAM 75.3 %, flash 33.0 %). **The changes below have not been run on
the robot.**

Related notes: `handoff_today.md` (centring, speeds, on-the-go tuning) and
`handoff_special-cell_detection.md` (a separate change to the line approach and phase timing, also
uncommitted, in some of the same files).

## 1. DIP modes (`missionRunMain()`, `lib/Mission/Mission.cpp`)

Upload with `pio run -e mission_run -t upload`. The switch is read at reset.

| DIP | Starts from | Run | 4x4 | 9x9 | End cell turn centring |
|---|---|---|---|---|---|
| all off | any 4x4 cell, any facing | Mapping run, then fast runs | mapping | mapping | yes |
| SW1 | 4x4 start cell | Fast run | stop-and-turn | stop-and-turn | yes |
| SW1+SW3 | 4x4 start cell | Fast run | on-the-go 70 | on-the-go 70 | yes |
| SW2+SW3 | 4x4 start cell | Fast run | on-the-go 80 | on-the-go 80 | yes |
| SW4 | 4x4 start cell | Fast run | on-the-go 70 | on-the-go 70 | **no** |
| SW4+SW1 | 4x4 start cell | Fast run | on-the-go 80 | on-the-go 80 | **no** |
| SW1+SW2 | line | Fast run | skipped | stop-and-turn | yes |
| SW4+SW2 | line | Fast run (tuning) | skipped | on-the-go 70 | yes |
| SW4+SW1+SW2 | line | Fast run (tuning) | skipped | on-the-go 80 | yes |
| SW2 | line | Line + 9x9 mapping, then fast runs | skipped | mapping | yes |
| SW3 | end special cell | 9x9 mapping, then fast runs | skipped | mapping | n/a |
| SW1+SW2+SW3 | anywhere | Erase the saved 9x9 map (4x4 map kept) | | | |

Other SW4 combinations are not used.

- **Changed from before:** SW2+SW3 was the line-start on-the-go 70 run. That run is now SW4+SW2.
- "No turn centring" skips only the left 90 / left-wall centring / right 90 on the end special cell.
  The skew and forward/back corrections still run; sideways error is left to the 9x9 wall steering.
- The mode name printed after `DIP:` on serial comes from the old list in `lib/ModeSelect` and is
  wrong for this firmware. Use the `setting N` line (SW1 = 1, SW2 = 2, SW3 = 4, SW4 = 8).

### SW4

It was ignored because it read ON while switched off (2026-12-07). It is used again. Likely cause
(not checked): pin 43 or its external pull-down resistor. A false SW4 with all switches off starts
the SW4 fast run instead of the mapping run, so reset a few times and check `setting 0` first.
If it misreads, build with `-DMISSION_IGNORE_SW4=1`; the SW4 rows are then unreachable.

## 2. Saved data and placing the robot

Maps stay in EEPROM across uploads. No new mapping run is needed to test the modes.

| Modes | Needs |
|---|---|
| Start from the line | 9x9 map |
| Start from the 4x4 | 9x9 map, 4x4 map and exit direction (from a `mission_run` mapping run) |

- **4x4 start:** same cell and facing as the mapping run. There is **no start centring** now: put
  the axle on the cell centre, square to the cell.
- **Line start:** on the line facing the end cell, at least 30-40 cm before the line ends
  (`LINE_MIN_FOLLOW_CM`).

Every fast run starts on a hand signal and repeats on the next one.

## 3. Variables (top of the 4x4 fast-run section in `Mission.cpp`, or `-D` flags)

| Variable | Default | Meaning |
|---|---|---|
| `MISSION_OTG_4X4` | 1 | 0 = 4x4 stop-and-turn in the on-the-go modes too |
| `MISSION_OTG_4X4_PROFILE` | 0 | 0 = same as the 9x9; 70 or 80 = this profile for the 4x4 |
| `MISSION_START_CENTRE` | 0 | 1 = centre on the 4x4 start cell walls first |
| `MISSION_IGNORE_SW4` | 0 | 1 = SW1-SW3 only |
| `MISSION_GOAL_SPEED` | `SPEED_FAST3` (duty 80) | stop-and-turn fast run speed |

If the saved 4x4 route cannot be driven on-the-go (a U-turn in it), serial shows
`4x4 on-the-go refused: ...` and the 4x4 is driven stop-and-turn.

## 4. How 70 and 80 work in one firmware

`otgProfileParams(70 / 80)` returns either profile at run time, so `-DOTG_PROFILE` is not needed for
`mission_run`. `OtgProfile70.cpp` and `OtgProfile80.cpp` each compile their own config file, and the
values the profiles set are now fields of `OtgParams`. New files: `lib/OtgTurn/OtgParamsFill.h`,
`OtgProfile70.cpp`, `OtgProfile80.cpp`. A `-DOTG_...` build flag overrides **both** profiles.

A new profile value must be added to `OtgParams` and `OtgParamsFill.h`, or it will not follow the
DIP choice.

## 5. Things to know before tuning 80

The speed-scaled pivot lead (`OtgRoute.cpp`) applies to both profiles. For 80:

- `OTG_PIVOT_LEAD_CM` 3.0 was tuned (2026-12-04) before the scaling existed; only 70 was re-set for
  it (1.8). After short legs, 80 now starts turns later than in its tuning runs.
- `OTG_PIVOT_LEAD_SKEW_CM` 1.5 is not scaled: a slow right turn gets almost no lead.
- `OTG_PIVOT_YAW_COMP` is 0 for 80 (0.3 for 70), so a U-turn made of two quick turns has no
  correction.

The on-the-go settings were tuned in the 9x9, not the 4x4.

## 6. Comments that do not match the code

- Several comments say the "whole 9x9" is mapped. `MISSION_PROVE_ROUTE` is 1 by default, so mapping
  stops once the fastest route is proven. `env:mission_run_fastmap` is therefore the same build as
  `mission_run`.
- `SPEED_MAP` duty: `handoff_today.md` says 45, the special-cell note found 40 in `config.h`.

## 7. To test

1. All switches off, reset a few times: serial must show `setting 0` (SW4 check; do not give the
   hand signal).
2. SW1+SW2: stop-and-turn from the line, to confirm the saved 9x9 map.
3. SW4+SW2, then SW4+SW1+SW2: on-the-go 70 and 80 from the line.
4. SW1+SW3, then SW2+SW3: full on-the-go from the 4x4.
5. SW4 and SW4+SW1: the same without the end cell turn centring.

Read the run log after one or two runs: `powershell -File tools\dump_log.ps1`.
