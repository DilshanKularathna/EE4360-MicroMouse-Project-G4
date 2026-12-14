#ifndef OTG_TURN_H
#define OTG_TURN_H

#include <Arduino.h>
#include "OtgTurnConfig.h"

// On-the-go 90 degree turn: the robot does not stop, it turns on an arc around the inner wheel
// (radius 9.25 = pivot on the stopped inner wheel). Settings: OtgTurnConfig.h. The sketch must
// define frontDist / leftDist / rightDist (Ultrasonic library), set the ultrasonic pins as in
// Arduino_Test/otg_turn_test, and call gyroBegin() / gyroCalibrate() before otgRun().

// Every value a speed profile (OtgTurnConfig70.h / OtgTurnConfig80.h) can change is in here, so one
// firmware can run either profile (otgProfileParams). The rest stays as OTG_* macros.
struct OtgParams {
    uint8_t profile;           // 0, 70 or 80: the OtgTurnConfig file the values came from
    float cruiseDuty, outerDuty;
    float turnRadiusCm;        // axle path radius in the turn
    float pivotLeadCm, endLeadS;
    float leadSkewCm;          // OTG_PIVOT_LEAD_SKEW_CM (route only)
    float yawComp;             // OTG_PIVOT_YAW_COMP (route only)
    float exitStartDuty, exitRampMs;
    float headKd;              // OTG_HEAD_KD
    float decelCm;             // OTG_DECEL_CM
    float wallGain, wallMax, wallKi;          // OTG_WALL_YAW_GAIN / _MAX / _KI
    float closeWallCm, closeWallGain;         // OTG_CLOSE_WALL_CM / _GAIN
    bool  frontTrigger;        // let a wall ahead set the turn point
};

struct OtgResult {
    bool        aborted;
    const char *reason;        // why it stopped early (nullptr = completed)
    char  pivotSource;         // 'F' = front wall set the turn point, 'E' = encoders only
    float pivotPlanEnc;        // turn point from the encoders (cm driven)
    float pivotPlanFront;      // turn point from the front wall (cm driven, -1 = no wall)
    float pivotAtCm;           // where the turn really started (cm driven)
    float frontAtPivot;        // last front reading before the turn (cm; 100 = nothing seen)
    float leftAtPivot, rightAtPivot;   // side readings (median of 3) before the turn
    float yawAtPivot;          // heading error at the turn start (deg)
    float speedAtTurnStart;    // wheel speed average just before the turn (cm/s)
    float turnMs;              // duration of the turn
    float peakRate;            // fastest rotation in the turn (deg/s)
    float yawAtTurnEnd;        // gyro angle when the turn ended (deg, from the start heading)
    float finalYaw;            // gyro angle after settling (deg, from the start heading)
    float yawError;            // finalYaw - target (deg)
    float estX, estY;          // dead-reckoned position at the end (cm, +x right of start heading)
    float expX, expY;          // where it should be
    unsigned long totalMs;
};

OtgParams otgDefaultParams();                 // from OtgTurnConfig.h (profile OTG_PROFILE)
OtgParams otgProfileParams(uint8_t profile);  // 60, 70 or 80 whatever OTG_PROFILE is; other = default.
                                              // Build flags (-DOTG_...) still override both profiles.
void      otgPrintParams(const OtgParams &p);

// dir +1 = right, -1 = left, 0 = straight (no turn, stops on the centre of the approachCells-th
// cell: centring test). Axle starts on the centre of its cell, facing yaw0 (gyro degrees,
// e.g. headingRef after centring). The gyro is not reset.
OtgResult otgRun(int8_t dir, uint8_t approachCells, uint8_t exitCells, const OtgParams &p, float yaw0);

void otgPrintResult(const OtgResult &r, int8_t dir);   // one OTG RESULT line
void otgPrintLog();        // the sampled run: "o t=.. leg=.. ph=.. d=.. yaw=.. r=.. vL=.. vR=.. L=.. R=.. F=.."
void otgPrintTeleplot();   // the same samples as Teleplot lines (>name:time_ms:value)

#endif // OTG_TURN_H
