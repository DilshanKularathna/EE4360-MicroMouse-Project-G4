#ifndef OTG_TURN_CONFIG_60_H
#define OTG_TURN_CONFIG_60_H

// ======================================================================================
// ON-THE-GO RUN: DUTY-60 PROFILE (2026-12-13, NOT TESTED YET).
// Starts as a copy of OtgTurnConfig70.h with only the cruise duty changed (70 -> 60). Every other value
// is the duty-70 value and is NOT retuned for the lower speed. Included at the top of OtgTurnConfig.h
// when OTG_PROFILE is 60, and by OtgProfile60.cpp (DIP setting 4 in env:mission_run).
// Every value here overrides the one in OtgTurnConfig.h; everything not listed is taken from there.
//
// Speed at duty 60: 1.05 * 60 - 8.6 = ~54 cm/s (duty 70 = ~65, duty 40 = ~33).
// What to retune first (all were tuned at 70):
//  - OTG_PIVOT_LEAD_CM: the inner wheel stops sooner from a lower speed, so the turn probably needs
//    less lead (70: 1.8; the lead is also scaled by the speed at the turn in route runs)
//  - OTG_END_LEAD_S: turns spin slower, so less lead is needed to end at 90 deg (70: 0.11)
//  - OTG_DECEL_CM: less room is needed to slow down for the goal stop (70: 12)
//  - OTG_WALL_YAW_GAIN / OTG_HEAD_KD: 70 values were chosen for 1.7x the sideways speed of duty 40
// ======================================================================================

#ifndef OTG_CRUISE_DUTY
#define OTG_CRUISE_DUTY    60.0f   // ~54 cm/s (speed table: 1.05 * duty - 8.6)
#endif

#ifndef OTG_PIVOT_LEAD_CM
#define OTG_PIVOT_LEAD_CM  1.8f    // copy of the 70 value (lead AT CRUISE SPEED, scaled with the speed at the turn)
#endif

#ifndef OTG_PIVOT_LEAD_SKEW_CM
#define OTG_PIVOT_LEAD_SKEW_CM 0.0f
#endif

#ifndef OTG_PIVOT_YAW_COMP
#define OTG_PIVOT_YAW_COMP 0.3f    // cm later per deg already rotated toward the turn (max 2.5 cm)
#endif

#ifndef OTG_END_LEAD_S
#define OTG_END_LEAD_S     0.11f
#endif

#ifndef OTG_WALL_YAW_GAIN
#define OTG_WALL_YAW_GAIN  1.2f
#endif

#ifndef OTG_HEAD_KD
#define OTG_HEAD_KD        0.08f
#endif

#ifndef OTG_WALL_YAW_KI
#define OTG_WALL_YAW_KI    2.0f
#endif

#ifndef OTG_WALL_YAW_MAX
#define OTG_WALL_YAW_MAX   8.0f
#endif

#ifndef OTG_CLOSE_WALL_CM
#define OTG_CLOSE_WALL_CM   2.0f
#endif
#ifndef OTG_CLOSE_WALL_GAIN
#define OTG_CLOSE_WALL_GAIN 4.0f
#endif

#ifndef OTG_DECEL_CM
#define OTG_DECEL_CM       12.0f   // copy of the 70 value; 60 may need less
#endif

#endif // OTG_TURN_CONFIG_60_H
