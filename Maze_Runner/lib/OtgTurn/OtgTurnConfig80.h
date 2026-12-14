#ifndef OTG_TURN_CONFIG_80_H
#define OTG_TURN_CONFIG_80_H

// On-the-go turns, duty-80 profile. Used when OTG_PROFILE is 80.
// Overrides the matching values in OtgTurnConfig.h.

#ifndef OTG_CRUISE_DUTY
#define OTG_CRUISE_DUTY        80.0f    // ~75 cm/s
#endif

#ifndef OTG_OUTER_DUTY
#define OTG_OUTER_DUTY         (OTG_CRUISE_DUTY - 15.0f)  // outer wheel duty in the turn
#endif

#ifndef OTG_PIVOT_LEAD_CM
#define OTG_PIVOT_LEAD_CM      3.5f     // start the turn this much earlier (cm)
#endif

#ifndef OTG_PIVOT_YAW_COMP
#define OTG_PIVOT_YAW_COMP     0.3f     // start later per deg already rotated (cm/deg)
#endif

#ifndef OTG_PIVOT_LEAD_SKEW_CM
#define OTG_PIVOT_LEAD_SKEW_CM 0.5f     // right turns later, left turns earlier (cm)
#endif

#ifndef OTG_END_LEAD_S
#define OTG_END_LEAD_S         0.11f    // end the turn this much earlier (s)
#endif

#ifndef OTG_WALL_YAW_GAIN
#define OTG_WALL_YAW_GAIN      1.2f     // wall centring gain (deg/cm)
#endif

#ifndef OTG_WALL_YAW_MAX
#define OTG_WALL_YAW_MAX       8.0f     // centring limit (deg)
#endif

#ifndef OTG_WALL_YAW_KI
#define OTG_WALL_YAW_KI        2.0f     // centring integral gain (1/s)
#endif

#ifndef OTG_CLOSE_WALL_CM
#define OTG_CLOSE_WALL_CM      2.0f     // extra push when closer than this (cm)
#endif
#ifndef OTG_CLOSE_WALL_GAIN
#define OTG_CLOSE_WALL_GAIN    4.0f     // extra push (deg/cm)
#endif

#ifndef OTG_HEAD_KD
#define OTG_HEAD_KD            0.08f    // heading damping
#endif

#ifndef OTG_DECEL_CM
#define OTG_DECEL_CM           16.0f    // slow-down distance before the goal (cm)
#endif

#endif // OTG_TURN_CONFIG_80_H
