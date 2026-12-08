#ifndef OTG_PARAMS_FILL_H
#define OTG_PARAMS_FILL_H

#include "OtgTurn.h"
#include "config.h"      // WHEELBASE_CM (OTG_TURN_RADIUS_CM)

// OtgParams from the OTG_* macros of the profile THIS file was compiled with. Used by
// OtgTurn.cpp (OTG_PROFILE) and OtgProfile70.cpp / OtgProfile80.cpp (fixed profile each).
// static: each .cpp gets its own copy, with its own macro values. Not for sketches.
static inline OtgParams otgParamsFromConfig() {
    OtgParams p;
    p.profile       = OTG_PROFILE;
    p.cruiseDuty    = OTG_CRUISE_DUTY;
    p.outerDuty     = OTG_OUTER_DUTY;
    p.turnRadiusCm  = OTG_TURN_RADIUS_CM;
    p.pivotLeadCm   = OTG_PIVOT_LEAD_CM;
    p.endLeadS      = OTG_END_LEAD_S;
    p.leadSkewCm    = OTG_PIVOT_LEAD_SKEW_CM;
    p.yawComp       = OTG_PIVOT_YAW_COMP;
    p.exitStartDuty = OTG_EXIT_START_DUTY;
    p.exitRampMs    = OTG_EXIT_RAMP_MS;
    p.headKd        = OTG_HEAD_KD;
    p.decelCm       = OTG_DECEL_CM;
    p.wallGain      = OTG_WALL_YAW_GAIN;
    p.wallMax       = OTG_WALL_YAW_MAX;
    p.wallKi        = OTG_WALL_YAW_KI;
    p.closeWallCm   = OTG_CLOSE_WALL_CM;
    p.closeWallGain = OTG_CLOSE_WALL_GAIN;
    p.frontTrigger  = OTG_FRONT_TRIGGER;
    return p;
}

#endif // OTG_PARAMS_FILL_H
