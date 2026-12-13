#ifndef OTG_TURN_CONFIG_80_H
#define OTG_TURN_CONFIG_80_H

// ======================================================================================
// ON-THE-GO RUN: DUTY-80 PROFILE (first estimate, 2026-12-04, not yet tested).
// Included at the top of OtgTurnConfig.h when OTG_PROFILE is 80. Every value here overrides the
// one in OtgTurnConfig.h; everything not listed here is taken from OtgTurnConfig.h unchanged.
// Duty-70 profile (worked, 16.57 s): OtgTurnConfig70.h, untouched copy in OtgTurnConfig70.h.bak.
//
// Why (duty-80 run with the duty-70 values, 2026-12-04: aborted "heading lost" in leg 7, hit a wall):
//  - turn exits again toward the OUTER side (leg 1 L=1.3, leg 5 L=1.0, leg 6 R=0.1-0.5 for 20 cm,
//    leg 7 hit at ~20 cm). At ~75 cm/s the inner wheel needs longer to stop, so the late pivot
//    start grows. The stopping distance grows ~ with speed squared: lead = 2.0 at 63 cm/s and
//    ~0 at 33 cm/s gives ~3.1 cm at 75 cm/s.
//  - turns spin at 270-298 deg/s (70: ~235): ~5 deg overshoot after the right turns.
//
// Tune 2 (2026-12-04). First run with this file: AT THE GOAL 14.06 s, but rubbing the RIGHT wall
// (R=0.0-0.9) on legs 6, 7, 13 (the F4, for ~30 cm) and 15, while the gyro said yaw -3..-7 (= away from
// the wall). The robot was really parallel to the wall: the gyro heading was ~6 deg off by leg 13
// (dead reckoning agrees: lat -2..-3 at turns 10, 14, 16 = it thought it was LEFT of the line).
//  - wall offset was at its cap (gain 1.2 * 2.5 cm + close-wall push > 6 deg) -> cap 6 -> 8
//  - wall bias integrator reached only -2.1 deg by the goal: at 75 cm/s each leg is half as long
//    in time as at duty 40, so the same KI corrects half as much per cm -> KI 1.0 -> 2.0
// Untouched copy of the first estimate: OtgTurnConfig80.h.bak
//
// Tune 3 (2026-12-04; tune 2 saved as OtgTurnConfig80_tune2.h.bak). Tune-2 run on the new maze: AT THE
// GOAL 12.36 s, but caught on a post in turn 12 (R - F1 - L): the right turn's exit was still
// spinning right at 100-180 deg/s when the left pivot began 12 cm later, robot ~17 deg off, 300 ms
// blocked. Turns spin at 270-300 deg/s at duty 80 (70: ~230, clean exits). Still 0.5-0.8 cm from a
// wall on legs 1, 4, 6, 7. Duty-70 run (14.10 s): legs 15-18 ran ~2 cm right of centre with a gyro
// error of 4-5 deg, and the close-wall push only starts at 1.5 cm (0.6 deg at 1.3 cm).
//  - outer wheel in the turn 80 -> cruise - 10 (= 70): turns spin at the duty-70 rate. With the inner
//    wheel stopped the turn path is the same, so the pivot lead (set by the approach speed) stays 3.0.
//  - end lead 0.12 -> 0.11 (the duty-70 value for ~230 deg/s)
//  - close-wall push from 2.0 cm (was 1.5) with gain 4 (was 3): 2.8 deg at 1.3 cm (was 0.6)
//
// Tune 4 (2026-12-04; tune 3 saved as OtgTurnConfig80_tune3.h.bak). Tune-3 run: turns clean (no block,
// overshoot <= 3.4 deg, bias stayed 0.1-0.6 = no gyro drift), but ABORTED on the last leg: right
// front hit the goal-cell post (+20 deg jolt with equal wheel speeds) while ~2.3 cm right of centre
// (L=4.7-5.2, right side open). Most turn exits, LEFT AND RIGHT, come out ~2 cm to the RIGHT (also in
// the duty-70 run): after slow right turns (v 36-52) L=5.8-7.8; after left turns L=6-9 / R=3.4-4.3.
// Centring then swings the robot into the left wall on the F2 legs (leg 4 L=1.1, leg 15 L=0.8).
// Right exits on the right = right turns start too early; left exits on the right = left turns
// start too late -> one skew value fixes both directions.
//  - OTG_PIVOT_LEAD_SKEW_CM 1.5: right turns lead 3.0 -> 1.5, left turns 3.0 -> 4.5 (half of the
//    ~2 cm seen; full 2.0 if the exits are still right, back to 1.0 if they go left)
//
// Tune 5 (2026-12-12): DIP 3 (FAST3, continuous run at 80) hit a wall during a 9x9 turn. Two of the
// 2026-12-08 duty-70 changes this file never got (OtgTurnConfig70.h):
//  - OTG_HEAD_KD 0.05 -> 0.08 (70 tune 2: stops the exit spin before yaw 0)
//  - OTG_PIVOT_YAW_COMP 0 -> 0.3 (70 tune 3: turn starts later when already rotated toward it)
// NOT tested yet. The pivot lead (3.0) is still the 12-04 value: the 12-08 duty-70 lead is "at
// cruise speed, scaled down with the speed at the turn" - retune it from a log if turns still hit.
// ======================================================================================

#ifndef OTG_CRUISE_DUTY
#define OTG_CRUISE_DUTY    80.0f   // ~75 cm/s (speed table: 1.05 * duty - 8.6)
#endif

#ifndef OTG_OUTER_DUTY
#define OTG_OUTER_DUTY     (OTG_CRUISE_DUTY - 10.0f)   // tune 2: = cruise (80). Turns still hit -> -15;
#endif                                                 // exits go outward / slow -> -5

#ifndef OTG_PIVOT_LEAD_CM
#define OTG_PIVOT_LEAD_CM  2.6f    // 70: 2.0. Exits still go outward -> 3.5; inner tyre touches the
#endif                             // post on the inside of a turn -> 2.5

#ifndef OTG_PIVOT_YAW_COMP
#define OTG_PIVOT_YAW_COMP 0.3f    // tune 5 (was 0 = base): as the duty-70 profile. U-turn still exits on
#endif                             // the inner side -> 0.3; on the outer side -> 0.1

#ifndef OTG_PIVOT_LEAD_SKEW_CM
#define OTG_PIVOT_LEAD_SKEW_CM 1.5f   // tune 3: 0. Right turns 1.5 cm later, left turns 1.5 cm earlier
#endif

#ifndef OTG_END_LEAD_S
#define OTG_END_LEAD_S     0.11f   // tune 3: turns at ~230 deg/s again (outer 70) -> the duty-70 value.
                                   // (tune 2: 0.12 for ~285 deg/s)
#endif

#ifndef OTG_WALL_YAW_GAIN
#define OTG_WALL_YAW_GAIN  1.2f    // same as 70 (lower would recover more slowly from a bad exit)
#endif

#ifndef OTG_WALL_YAW_MAX
#define OTG_WALL_YAW_MAX   8.0f    // base 6: a ~6 deg gyro error used up the whole cap, so no real push
#endif                             // off the wall was left. Still rubbing -> 10; weaving -> back to 7

#ifndef OTG_WALL_YAW_KI
#define OTG_WALL_YAW_KI    2.0f    // base 1.0 (per second): doubled because legs take half the time.
#endif                             // Bias swinging +-8 or weaving between walls -> 1.5

#ifndef OTG_CLOSE_WALL_CM
#define OTG_CLOSE_WALL_CM   2.0f   // base 1.5: extra push away from a wall closer than this
#endif
#ifndef OTG_CLOSE_WALL_GAIN
#define OTG_CLOSE_WALL_GAIN 4.0f   // base 3 (deg per cm closer than OTG_CLOSE_WALL_CM). Weaves -> 3
#endif

#ifndef OTG_HEAD_KD
#define OTG_HEAD_KD        0.08f   // tune 5: 0.05 -> 0.08 (as the duty-70 profile, stops the exit spin).
                                   // Weaving on the straights -> 0.06; over= still > 5 -> 0.10
#endif

#ifndef OTG_DECEL_CM
#define OTG_DECEL_CM       16.0f   // 70: 12. More room to slow down from ~75 cm/s for the goal stop
#endif

#endif // OTG_TURN_CONFIG_80_H
