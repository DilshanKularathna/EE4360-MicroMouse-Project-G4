// CONTINUOUS fast run (mission_run DIP setting 10): no stop at the 4x4 exit and on the end special
// cell. What it does and the build flags: MissionFlow.h.
//
// Rule for the two hand-overs: nothing that waits may run between the moment the robot is handed
// over and the next control loop (the motors keep the last duty meanwhile, nothing steers):
//   - no EEPROM access (elogHold waits for the run log to drain): the 9x9 map is in RAM
//   - no long Serial prints (64-byte buffer, 115200 baud = 87 us a byte): everything is printed
//     after the robot has stopped at the goal
//   - no blocking ultrasonic reads before the 9x9 route starts (rolling start reads as it goes)

#include "MissionFlow.h"
#include "MissionInternal.h"
#include "Mission.h"
#include "config.h"
#include "MotorDriver.h"
#include "Gyro.h"
#include "Turns.h"          // headingRef
#include "MazeNav.h"
#include "MazePrint.h"
#include "Sensing.h"        // waitForHandSignal
#include "StraightMove.h"   // driveOpt, lineModePending
#include "EventLog.h"
#include "LineFollower.h"
#include "OtgRoute.h"
#include "SafetyStop.h"

#ifndef FLOW_ROLL_4X4
#define FLOW_ROLL_4X4 1     // 1 = exit straight ahead: roll on into the line search; 0 = stop there
#endif
#ifndef FLOW_ROLL_9X9
#define FLOW_ROLL_9X9 1     // 1 = hand over to the 9x9 route on the end special cell; 0 = stop + centre
#endif
// Axle further than this from the end cell centre when the marker is found = the bands were misread
// (expected about -3 cm: the marker is confirmed 1.5 cm into the 2nd white strip, the IR array is
// IR_ARRAY_AHEAD_CM in front of the axle): stop instead of handing over
#define FLOW_HANDOVER_MAX_CM 8.0f

// ---- gyro over the end special cell: zeroed when that drive starts, updated every step ----
static bool gyroLive = false;
static void flowEndStart() { gyroLive = false; if (gyroReady()) { gyroResetYaw(); gyroLive = true; } }
static void flowEndTick()  { if (gyroLive) gyroUpdate(); }

// Line mode: the std speeds (as runLineMode), plus the gyro hooks and the hand-over
static LineTuning flowTuning(bool handover, float baseDuty, float cornerDuty, int slowError) {
    LineTuning t = {LINE_SEARCH_DUTY, 0.0f, LINE_END_DUTY, 0.0f, 0.0f,
                    baseDuty, cornerDuty, slowError,
                    0.0f, 0.0f, 0.0f, flowEndStart, flowEndTick, handover};
    return t;
}

// What the end-cell hand-over measured (printed after the run)
struct HandNote {
    bool  tried;                          // marker found with the hand-over on
    bool  done;                           // the 9x9 route started rolling
    const __FlashStringHelper *why;       // why it stopped instead (nullptr = handed over)
    float along;                          // axle, cm past the end cell centre (- = before it)
    float skew;                           // deg, + = robot pointed right of the cell axis
    bool  skewOk;
    float yaw;                            // gyro yaw at the hand-over (0 = heading over the cell)
};
static HandNote hand;

// The robot is rolling over the end special cell at LINE_END_DUTY, the marker was just found, the
// gyro is live. true = the 9x9 route was driven from here (result reported, robot stopped).
// false = it stopped here without driving (the caller centres and starts from standing).
static bool flowIntoMaze(const OtgParams &p) {
    hand.tried = true;
    float blackCm, white2Cm;
    if (!markerBands(blackCm, white2Cm)) {
        stopMotors();
        hand.why = F("marker bands not known");
        return false;
    }
    uint8_t edges;
    hand.skewOk = skewMeasure(hand.skew, edges, false) && fabs(hand.skew) <= SKEW_MAX_DEG;
    if (!hand.skewOk) hand.skew = 0.0f;   // as the std centring: not corrected, the walls fix it
    const float centreCm = (blackCm + white2Cm) / 2.0f + MARKER_CENTRE_OFFSET_CM;
    mainMapUse();                         // RAM copy, no EEPROM
    mazeCell    = mazeStart;
    mazeHeading = DIR_NORTH;
    mazeAbort   = false;
    gyroUpdate();
    hand.yaw   = gyroYaw();
    hand.along = (lineOdoCm() - IR_ARRAY_AHEAD_CM) - centreCm;   // last: the route resets the encoders next
    if (fabs(hand.along) > FLOW_HANDOVER_MAX_CM) {
        stopMotors();
        hand.why = F("hand-over point too far from the cell centre (marker misread?)");
        return false;
    }
    headingRef = hand.yaw - hand.skew;    // 9x9 North in gyro degrees (the route holds it)
    OtgRouteStart how;
    how.startDuty  = LINE_END_DUTY;
    how.startAlong = hand.along;
    unsigned long t0 = millis();
    const OtgRouteResult &r = otgDriveRoute(mazeMap, mazeStart, DIR_NORTH, mainRouteMoves(), mainRouteCount(), p, how);
    stopMotors();
    if (r.aborted && r.legs == 0) {       // refused (checked before the run, so not expected): stopped
        Serial.print(F("9x9 rolling start refused: ")); Serial.println(r.reason);
        hand.why = F("route refused");
        return false;
    }
    hand.done = true;
    otgMazeReport(r, p.profile, millis() - t0);
    return true;
}

static void printSeconds(Print &out, const __FlashStringHelper *name, unsigned long ms) {
    out.print(name); out.print(ms / 1000.0f, 2); out.print(F("s "));
}

// After the run (robot stopped): what each part took and what the hand-overs measured
static void flowReport(Print &out, unsigned long t4x4, unsigned long tLine, unsigned long tAll, bool rolled4x4) {
    out.print(F("FLOW "));
    printSeconds(out, F("4x4 "), t4x4);
    printSeconds(out, F("line+endcell "), tLine - t4x4);
    printSeconds(out, F("9x9 "), tAll - tLine);
    printSeconds(out, F("total "), tAll);
    out.println();
    out.print(F("FLOW 4x4 exit: ")); out.print(rolled4x4 ? F("rolled on") : F("stopped"));
    if (smallRouteNote.valid) {
        out.print(F(", legs ")); out.print(smallRouteNote.legsDone); out.print('/'); out.print(smallRouteNote.legs);
        out.print(F(" in ")); out.print(smallRouteNote.ms / 1000.0f, 2); out.print('s');
    }
    out.println();
    if (hand.tried) {
        out.print(F("FLOW end cell: "));
        if (hand.done) out.print(F("handed over"));
        else { out.print(F("STOPPED: ")); out.print(hand.why); }
        out.print(F(", axle ")); out.print(hand.along, 1); out.print(F(" cm from centre, skew "));
        if (hand.skewOk) out.print(hand.skew, 1); else out.print(F("not measured"));
        out.print(F(", yaw ")); out.println(hand.yaw, 1);
    }
    out.print(F("FLOW safety stops so far: ")); out.println(safetyTrips());
}

void fastRunsFlow(uint8_t otgProfile, float lineBaseDuty, float lineCornerDuty, int lineSlowError) {
    if (!mainMapLoad()) while (true) {}    // 9x9 map + route, once (RAM copy for every run)
    printMaze(mazeMap, Serial);
    const OtgParams p = otgProfileParams(otgProfile);
    otgPrintParams(p);

    // The 9x9 route must be drivable from a rolling start (first move straight North); checked
    // here, so nothing is refused while the robot is moving
    const char *why = mainRouteFitsOtg()
        ? otgRouteCheck(mazeMap, mazeStart, DIR_NORTH, mainRouteMoves(), mainRouteCount(), true)
        : "route too long for on-the-go turns";
    if (!gyroReady()) why = "no gyro";
    const bool roll9 = FLOW_ROLL_9X9 && !why;
    Serial.print(F("FLOW: 4x4 exit hand-over ")); Serial.println(FLOW_ROLL_4X4 ? F("ON (when the exit is straight ahead)") : F("OFF (build flag)"));
    Serial.print(F("FLOW: end cell hand-over "));
    if (roll9) Serial.println(F("ON"));
    else if (!FLOW_ROLL_9X9) Serial.println(F("OFF (build flag)"));
    else { Serial.print(F("OFF: ")); Serial.println(why); }
    Serial.print(F("FLOW: safety stop ")); Serial.println(SAFETY_STOP ? F("ON") : F("OFF (build flag)"));

    while (true) {
        Serial.println(F("FLOW FAST RUN: robot in the 4x4 cell where the mapping run started, SAME facing, then hand signal."));
        waitForHandSignal();
        unsigned long start = millis();
        hand = HandNote();
        elog.print(F("FLOW FAST RUN, OTG ")); elog.print(otgProfile);
        elog.print(roll9 ? F(", end cell hand-over on") : F(", end cell hand-over OFF"));
        elog.println(FLOW_ROLL_4X4 ? F(", 4x4 roll-out on") : F(", 4x4 roll-out OFF"));

        // 1) 4x4: rolls out of the exit when it is straight ahead (motors still running then)
        bool rolled = false;
        if (!smallMazeFast(otgProfile, FLOW_ROLL_4X4 ? (float)LINE_SEARCH_DUTY : 0.0f, &rolled)) {
            stopMotors();
            Serial.println(F("=== FLOW RUN STOPPED in the 4x4 ==="));
            continue;
        }
        unsigned long t4x4 = millis() - start;

        // 2) line, std speeds. With the hand-over it returns LINE_DONE_END still moving.
        driveOpt.lineMarker = false;       // turns must not reset the marker bands
        LineTuning T = flowTuning(roll9, lineBaseDuty, lineCornerDuty, lineSlowError);
        LineModeResult lr = runLineModeQuick(0.0f, T);
        lineModePending = false;
        if (lr != LINE_DONE_END) {
            stopMotors();
            Serial.print(F("=== FLOW RUN STOPPED on the line: ")); Serial.println(lineModeResultName(lr));
            elog.print(F("FLOW line: ")); elog.println(lineModeResultName(lr));
            continue;
        }
        unsigned long tLine = millis() - start;

        // 3) 9x9: hand over rolling, or (hand-over off / not trusted) centre and start standing
        bool driven = roll9 && flowIntoMaze(p);
        if (!driven) {
            stopMotors();
            missionCentreEndCell(true);    // as setting 5
            mainMapUse();
            otgFastMaze(otgProfile);
        }
        stopMotors();
        unsigned long tAll = millis() - start;

        phasePrint(Serial);
        phasePrint(elog);
        flowReport(Serial, t4x4, tLine, tAll, rolled);
        flowReport(elog, t4x4, tLine, tAll, rolled);
    }
}
