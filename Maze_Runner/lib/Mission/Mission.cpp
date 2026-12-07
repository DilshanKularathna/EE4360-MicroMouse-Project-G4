#include "Mission.h"
#include "config.h"
#include "MotorDriver.h"
#include "MazeStore.h"
#include "StraightMove.h"
#include "MazeNav.h"
#include "Explore.h"
#include "Gyro.h"
#include "Turns.h"
#include "Sensing.h"

bool missionSmallMaze(uint8_t size) {
    Serial.println(F("=== STAGE 1: small maze, until the special cell ==="));
    driveOpt.whiteCheck  = false;          // no white goal cell in the small maze
    driveOpt.lineMarker  = true;           // watch for the special cell during every move
    mazeOpt.size          = size;
    mazeOpt.stopAtMarker  = true;
    mazeOpt.proveShortest = false;
    mazeOpt.storeSlot     = MAZE_SLOT_SMALL;

    bool ok = exploreMaze();
    stopMotors();
    if (!ok) Serial.println(F("STAGE 1 FAILED: special cell not reached (or map not saved)"));
    return ok;
}

LineModeResult missionLine(bool finishMarker) {
    Serial.println(F("=== STAGE 2: line following ==="));
    driveOpt.lineMarker = false;           // turns must not reset the marker bands (centring)
    LineModeResult r = runLineMode(finishMarker);
    stopMotors();
    lineModePending     = false;
    Serial.print(F("STAGE 2 result: ")); Serial.println(lineModeResultName(r));
    if (r == LINE_DONE_END) missionCentreEndCell();
    return r;
}

void missionCentreEndCell() {
    Serial.println(F("=== Centring on the end special cell ==="));
    delay(300);                            // let the robot coast to a stop

    float stopCm = lineOdoCm();             // where the array stopped (marker distance scale)

    // The gyro was not updated while following the line: start it fresh here (robot still).
    // yaw 0 = the heading the robot crossed the cell with. North = yaw -skew. The yaw is NOT reset
    // after any turn below, so turn errors stay measured and the next turns correct them.
    if (gyroReady()) { gyroCalibrate(100); gyroResetYaw(); }
    headingRef = 0.0f;

    // 1) Square up: turn by the skew measured on the marker edges
    float   skew;
    uint8_t edges;
    if (!skewMeasure(skew, edges)) {
        Serial.println(F("  skew: no edge seen by both outer sensors - not corrected"));
    } else {
        Serial.print(F("  skew ")); Serial.print(skew, 1);
        Serial.print(F(" deg (median of ")); Serial.print(edges); Serial.println(F(" edges, + = pointing right)"));
        if (fabs(skew) > SKEW_MAX_DEG) {
            Serial.println(F("  skew too large to trust - not corrected"));
        } else if (fabs(skew) >= SKEW_MIN_DEG) {
            turnBy(-skew);                 // headingRef = -skew = North
            stopMotors();
            if (gyroReady()) gyroWait(100);
            Serial.print(F("  squared up: target ")); Serial.print(headingRef, 1);
            Serial.print(F(" deg, yaw now "));      Serial.println(gyroYaw(), 1);
        }
    }

    // 2) Forward / back: axle onto the middle of the black square
    float blackCm, white2Cm;
    if (markerBands(blackCm, white2Cm)) {
        float centreCm = (blackCm + white2Cm) / 2.0f + MARKER_CENTRE_OFFSET_CM;   // where the array saw it
        float axleCm   = stopCm - IR_ARRAY_AHEAD_CM;                            // same distance scale
        float move     = centreCm - axleCm;
        Serial.print(F("  black square ")); Serial.print(blackCm, 1);
        Serial.print(F("-"));               Serial.print(white2Cm, 1);
        Serial.print(F(" cm, array stopped at ")); Serial.print(stopCm, 1);
        Serial.print(F(" cm -> move "));    Serial.print(move, 1); Serial.println(F(" cm"));
        if (fabs(move) > END_CENTRE_MAX_CM) {
            Serial.println(F("  correction too large - forward centring skipped (check IR_ARRAY_AHEAD_CM)"));
        } else if (fabs(move) >= 0.5f) {
            driveStraightCm(move);
        }
    } else {
        Serial.println(F("  marker bands not known - forward centring skipped"));
    }

    // 3) Sideways: the left wall with the front sensor (as the 9x9 start / dead-end centring)
    turnBy(-90.0f);
    Serial.print(F("  facing left wall: yaw ")); Serial.print(gyroYaw(), 1);
    Serial.print(F(" (target "));                Serial.print(headingRef, 1); Serial.println(')');
    centreOnFrontWall(F("left"));
    turnBy(90.0f);
    stopMotors();
    if (gyroReady()) gyroWait(100);
    // Make North = yaw 0 by moving the zero, not resetting: what is left of the turn error stays
    // in the yaw, and the 9x9's first moves hold the true North.
    float off = gyroYaw() - headingRef;    // + = robot still pointing right of North
    gyroShiftYaw(-headingRef);
    headingRef = 0.0f;
    Serial.print(F("Centred on the end special cell, facing 9x9 North (heading error "));
    Serial.print(off, 1); Serial.println(F(" deg)."));
}

bool missionSmallAndLine(uint8_t size) {
    unsigned long start = millis();
    if (!missionSmallMaze(size)) return false;
    // exploreMaze() ends on the marker: no new hand signal, go straight into line mode
    LineModeResult r = missionLine(true);
    Serial.print(F("Stages 1+2 time: ")); Serial.print((millis() - start) / 1000.0f, 1);
    Serial.println(F(" s (from the hand signal)"));
    return r == LINE_DONE_END;
}
