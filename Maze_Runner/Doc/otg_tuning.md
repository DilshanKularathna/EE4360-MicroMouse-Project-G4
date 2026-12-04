# Tuning the on-the-go turns

All values are in `lib/OtgTurn/OtgTurnConfig.h`. Tune at the duty you will race at
(`OTG_CRUISE_DUTY`), and go through stages A, B and C again whenever you raise it.

| Duty | Speed on straights | Turn rate (pivot) |
|------|--------------------|-------------------|
| 35   | ~28 cm/s           | ~110-130 deg/s    |
| 40   | ~33 cm/s           | ~125-145 deg/s    |
| 45   | ~38 cm/s           | ~140-160 deg/s    |
| 50   | ~43 cm/s           | ~160-180 deg/s    |

## Why long runs hit walls

The robot is 21 cm wide over the tyres in a 24 cm corridor: 1.5 cm a side. At a turn the inner tyre
passes the inner post with (1.5 cm − how far the robot is off centre toward it). So anything that
moves the robot sideways before a turn uses up the clearance.

Run of 2026-12-03 at duty 45 (stopped with "heading lost" after turn 7): on the straight before
turn 7 the right side reading fell from 3.0 to 1.5 cm while the gyro said the robot pointed slightly
**left**. So the gyro's "straight" was a few degrees off the corridor. Over a long run the gyro picks
up an error on every turn (scale error), and the wall centring alone only cancels it by running the
robot off centre. The inner tyre then caught the post.

The fix is `OTG_WALL_YAW_KI`: it slowly turns the wall error into a heading correction
(`wallBias` in the result line), so the robot runs centred again. It is 0 (off) until stage A sets it.

## Seeing the data

Normal way: log every run with `tools\watch_serial.ps1` (cable connected) or `tools\dump_log.ps1`
(after an unplugged run). The `o t=... leg=.. ph=.. d=.. yaw=.. r=.. vL=.. vR=.. L=.. R=.. F=..`
lines in `tools\serial_log.txt` hold every sample, the same data Teleplot would plot.

### Optional: Teleplot

Set `OTG_TELEPLOT 1` in `OtgTurnConfig.h` (off by default).
After each run the robot prints every sample as Teleplot lines, so the run is not slowed down by
printing.

1. Install the **Teleplot** extension in VS Code.
2. Close every other serial program (PlatformIO monitor, `watch_serial.ps1`): only one can use the port.
3. In Teleplot pick the robot's COM port, 115200, **Open**.
4. Run the robot with the cable connected. When it stops, the plots appear:
   - `L`, `R`: side readings (clipped to 10 cm; centred = about 3)
   - `yawErr`: heading minus the target (deg); in the goal run it includes the wall correction
   - `F`: front reading (clipped to 60 cm)
   - `vL`, `vR`: wheel speeds (cm/s); `rate`: turn rate (deg/s)
   - `leg`, `phase`: which straight, and 0 = driving, 1 = turning

To keep a copy in the log file instead, use `tools\watch_serial.ps1` (the same lines go into
`tools\serial_log.txt`, and I can read them from there).

## Stage A: driving straight and centred (`env:otg_straight`)

Robot in a cell with a wall behind and a side wall, facing a straight corridor of 4 cells (start
cell included) with walls on both sides. It centres itself, drives 3 cells and stops on the centre
of the last one. A longer corridor: raise `-DOTG_APPROACH_CELLS=3` in `env:otg_straight`.

```
pio run -e otg_straight -t upload
```

**A1. Heading hold.** Set `OTG_WALL_YAW_GAIN 0` for a moment, so only the gyro steers.
- `yawErr` steadily on one side (e.g. always -1): change `OTG_FF_STEER` (+ turns left).
- `yawErr` wobbling: raise `OTG_HEAD_KD` (0.03 -> 0.05) or lower `OTG_HEAD_KP`.
- Goal: `yawErr` within ±0.5 deg once up to speed.

**A2. Wall centring.** Put `OTG_WALL_YAW_GAIN` back to 1.5. Place the robot about 1.5 cm toward one
wall before the hand signal. (It still centres on the walls at the start, so to test this, set
`OTG_START_CENTRE 0` on the build-flag line for this env.)
- `L`/`R` come back to about 3 within about 1 cell, with no overshoot: good.
- Too slow: raise `OTG_WALL_YAW_GAIN` (1.5 -> 2.0 -> 2.5).
- Swinging from side to side: lower it, or raise `OTG_HEAD_KD`.

**A3. Gyro drift correction.** Set `OTG_WALL_YAW_KI 1.0`. Start centred but turned 3 degrees by hand.
- Without it (0) `L` and `R` stay different by about 1-2 cm the whole way.
- With it they become equal within about 1-2 s. If they swing slowly from side to side, halve it.

## Stage B: single turns (`env:otg_turn_right` / `otg_turn_left`)

Same layout as before: wall behind the start cell, turn cell 2 cells ahead, 2 cells after.
Run each direction 3 times. In the `OTG RESULT` line and the plots look at:

- **End of the turn (`OTG_END_LEAD_S`).** After the turn `yawErr` should settle to 0 within about
  5 cm. It keeps turning well past the target, then comes back: raise `OTG_END_LEAD_S`
  (0.10 -> 0.12). It stops short and then creeps round: lower it. Faster turns need a larger value.
- **Where the turn starts (`OTG_PIVOT_LEAD_CM`).** Look at `L`/`R` after the turn (from about
  6 cm after it). The robot is off centre toward the **inner** wall: the turn started early, use a
  negative lead (e.g. -0.5). Toward the **outer** wall: started late, use a positive lead.
- **`src=F`** should appear whenever a wall is ahead of the turn cell, with `planFront` within
  1-2 cm of `planEnc`.
- Left turns are slower than right turns (the right motor is weaker as the outer wheel). If left
  and right need different settings, tell me: they can be split.

## Stage C: the whole route

Maze firmware with DIP SW2+SW3 (or `env:otg_goal`), `OTG_TELEPLOT 1`, cable connected.

In the `OTG ROUTE` block:
- every turn line: `L`/`R` at the turn start about 3 where there are walls (an open side reads 25+)
- `corr` small (under 1-2 cm)
- `wallBias`: how much gyro drift was corrected. If it reaches the 5 deg limit, the gyro scale
  (`GYRO_SCALE` in `include/config.h`) is off: recalibrate it.

When it reaches the goal 3 times in a row without touching, raise `OTG_CRUISE_DUTY` by 5 and
repeat A, B and C at the new speed.
