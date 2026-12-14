#ifndef OTG_TURN_CONFIG_70_H
#define OTG_TURN_CONFIG_70_H

// ======================================================================================
// ON-THE-GO RUN: DUTY-70 PROFILE (first estimate, 2026-12-04, not yet tested).
// Included at the top of OtgTurnConfig.h when OTG_PROFILE is 70. Every value here overrides the
// one in OtgTurnConfig.h; everything not listed here is taken from OtgTurnConfig.h unchanged.
// Your own values: OtgTurnConfig.h (and an untouched copy in OtgTurnConfig.h.bak).
//
// Why (duty-70 run 2026-12-04, aborted "heading lost" in leg 4 after hitting the right wall):
//  - every turn came out 1.5-3 cm toward its OUTER side (leg 1: L=1.3, leg 3: R=0.8,
//    leg 4: L=5.6-6.1 = 2.6-3 cm off, right tyre on the wall). At ~63 cm/s the inner wheel takes
//    ~75 ms to stop, so the robot rolls ~2-3 cm further before it really pivots = late turn start.
//  - turns spin at ~235 deg/s (40: ~120): one overshoot of 4 deg after turn 1.
//  - heading wobble after the exits (leg 1: -13 -> +4.3 deg).
//
// Tune 2 (2026-12-04, new maze, goal top-left; version 1 = OtgTurnConfig70.h.bak, worked 16.57 s on
// the old maze). 3 runs with version 1: 2 ABORTED on the last leg (13.8 s), 1 AT THE GOAL 14.18 s.
//  - Both aborts = the final U-turn (turn 17 R, F1, turn 18 R). After turn 17 the exit kept turning
//    right: yaw crossed 0 still at 72-118 deg/s (over=7.2 / 12.0; the good run: 46 deg/s, over=0.8).
//    Turn 18 then started 7-12 deg rotated and still spinning, came out ~3 cm right and hit the
//    goal-cell post (yaw +15..+20 with the wheels steering left). Damping 0.04 x 100 deg/s = 4 duty
//    against 2 x 8 deg = 16: too weak for the ~100 ms the wheels need to react.
//  - Left-turn exits mostly come out on the right = OUTER side (late): legMinR 0.6-1.5 after
//    turns 4, 9, 12, 15, 16 L. Right turns are mixed (within ~1 cm).
//  - Good run still stopped with R=0.9 and the gyro 5-7 deg off at the goal; bias stayed ~0.
//  - Duty 80 with skew 1.5 (right lead 1.5) hit a wall after right turn 2 at 73 cm/s, so a fast
//    right turn needs its full lead: only left turns get more here.
//
// Tune 3 (2026-12-04; tune 2 saved as OtgTurnConfig70_tune2.h.bak). Tune-2 runs: 1 AT THE GOAL
// 14.07 s (ended R=0.3), 1 ABORTED at the U-turn again (turn 18 started 7.5 deg rotated), 1 turn
// timeout at leg 9: left turn 9 with the new 3.0 lead came out on the INNER side (L=1.7) and hit the
// post. Over 6 runs the same turn exits up to ~2 cm off on EITHER side: scatter, not a left/right
// bias -> skew removed. Damping 0.08 cut the turn-17 overshoot only a little (5.7-7.5 deg).
//  - lead back to 2.0 for both directions, skew 0
//  - OTG_PIVOT_YAW_COMP 0.2 cm/deg: turn 18 at 7.5 deg pre-rotation starts 1.5 cm later
// ======================================================================================

#ifndef OTG_CRUISE_DUTY
#define OTG_CRUISE_DUTY    70.0f   // ~63 cm/s (speed table: 1.05 * duty - 8.6)
#endif

#ifndef OTG_PIVOT_LEAD_CM
#define OTG_PIVOT_LEAD_CM  1.8f    // 2026-12-08: route run = lead AT CRUISE SPEED, scaled down with the speed at
                                   // the turn (40 cm/s -> x0.62). Tune it on turns after long legs.
                                   // tune 3: back to 2.0 (tune 2: 2.5 with skew 0.5 = left 3.0 hit the inner post).
                                   // version 1: 2.0. Was 0.0: start the turn earlier to cover the inner wheel's stop
                                   // (seen 2-3 cm late; kept at 2.0 because 1.0 at duty 40 made the
                                   // inner tyre touch the post - raise to 2.5 if exits still go outward)
#endif

#ifndef OTG_PIVOT_LEAD_SKEW_CM
#define OTG_PIVOT_LEAD_SKEW_CM 0.0f   // tune 3: 0 (tune 2: 0.5 = left turns 1 cm earlier, hit the inner post)
#endif

#ifndef OTG_PIVOT_YAW_COMP
#define OTG_PIVOT_YAW_COMP 0.3f    // tune 3: cm later per deg already rotated toward the turn (max 2.5 cm).
#endif                             // U-turn still exits on the inner side -> 0.3; on the outer side -> 0.1

#ifndef OTG_END_LEAD_S
#define OTG_END_LEAD_S     0.11f   // was 0.10: at 235 deg/s 0.01 s = 2.3 deg less overshoot
#endif

#ifndef OTG_WALL_YAW_GAIN
#define OTG_WALL_YAW_GAIN  1.2f    // was 1.5: at higher speed the same heading offset moves the robot
                                   // sideways ~1.7x faster - smaller gain keeps the centring calm
#endif

#ifndef OTG_HEAD_KD
#define OTG_HEAD_KD        0.08f   // tune 2: 0.04 -> 0.08, stops the exit spin before yaw 0 (U-turn hits).
                                   // Weaving on the straights -> 0.06; over= still > 5 -> 0.10
#endif

#ifndef OTG_WALL_YAW_KI
#define OTG_WALL_YAW_KI    2.0f    // tune 2 (base 1.0): bias stayed ~0 while the gyro was 5-7 deg off
#endif

#ifndef OTG_WALL_YAW_MAX
#define OTG_WALL_YAW_MAX   8.0f    // tune 2 (base 6): room for the stronger close-wall push below
#endif

#ifndef OTG_CLOSE_WALL_CM
#define OTG_CLOSE_WALL_CM   2.0f   // tune 2 (base 1.5): push away from a wall sooner (R 0.6-1.2 seen)
#endif
#ifndef OTG_CLOSE_WALL_GAIN
#define OTG_CLOSE_WALL_GAIN 4.0f   // tune 2 (base 3): 2.8 deg at 1.3 cm (was 0.6). Weaves -> 3
#endif

#ifndef OTG_DECEL_CM
#define OTG_DECEL_CM       12.0f   // was 8: more room to slow down from ~63 cm/s before the goal stop
#endif

#endif // OTG_TURN_CONFIG_70_H
