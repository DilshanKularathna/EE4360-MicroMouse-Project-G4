#ifndef OTG_ROUTE_H
#define OTG_ROUTE_H

#include <Arduino.h>
#include "OtgTurn.h"
#include "Maze.h"
#include "MazeSolve.h"

// Goal run with on-the-go turns: drives a planned route (Move list from planRoute) without
// stopping. Every 90 degree turn is an on-the-go turn (OtgTurn settings); the robot stops only
// at the goal. Routes with a U-turn or a zero-length leg in the middle are refused (use the
// normal goal run for those).
//
// Position: one dead-reckoned (x, y) for the whole run (encoders + gyro). A front reading of a
// wall the map says is ahead (up to OTG_ROUTE_FRONT_USE_CM) snaps the position along the
// corridor to the cell grid. Side walls keep the robot centred.

struct OtgTurnRecord {
    int8_t  dir;           // +1 right, -1 left
    char    src;           // 'F' = a front reading fixed the position on this leg, 'E' = encoders only
    float   corrCm;        // last front-wall correction on this leg (cm, + = robot was further than thought)
    float   pivotAlong;    // where the turn started, cm from the leg start cell centre
    float   yawAtPivot;    // heading error at the turn start (deg)
    float   sideL, sideR;  // side readings at the turn start
    int16_t lat10;         // dead-reckoned sideways offset at the turn start, x10 cm (+ = right),
                           // before it was clamped to OTG_LATERAL_MAX_CM
    int16_t bias10;        // wall heading correction (bias) at the turn start, x10 deg
    uint16_t turnMs;
    uint8_t  vPivot;       // robot speed at the turn start (cm/s, from the last log sample)
    uint8_t  minL10, minR10;   // closest side readings on the leg BEFORE this turn, x10 cm (255 = none)
    int16_t  over10;       // heading overshoot after this turn: how far it rotated past the new
                           // heading in the first 500 ms of the next leg, x10 deg (0 = none)
};

struct OtgRouteResult {
    bool          aborted;
    const char   *reason;
    uint8_t       legsDone;      // legs finished
    uint8_t       legs;
    uint8_t       turns;         // turns recorded
    OtgTurnRecord turn[OTG_MAX_TURNS];
    float         finalAlong;    // dead-reckoned stop point, cm past the last leg start cell centre
    float         finalLegCm;    // where it should have stopped
    float         finalYawErr;
    float         finalBias;     // heading correction built up from the walls (deg, OTG_WALL_YAW_KI)
    float         frontAtStop;   // last front reading when the run ended (cm)
    float         wallAtStop;    // abort "wall not in the map": where the sensor put the wall (cm from leg start)
    float         corrAtStop;    // ... and how far that is from the map's wall (cm)
    unsigned long totalMs;
    uint8_t       lastMinL10, lastMinR10;   // closest side readings on the last leg driven, x10 cm
};

// Robot stationary on the centre of startCell, facing startDir (headingRef = that direction).
// moves[0].turn is done on the spot first. The result is kept in a static (too big for the stack).
const OtgRouteResult &otgDriveRoute(const Maze &maze, uint8_t startCell, uint8_t startDir,
                             const Move moves[], int count, const OtgParams &p);

void otgPrintRouteResult(const OtgRouteResult &r);

OtgRouteResult &otgRouteResultBuffer();   // the static result store (OtgLogStore reloads into it)

#endif // OTG_ROUTE_H
