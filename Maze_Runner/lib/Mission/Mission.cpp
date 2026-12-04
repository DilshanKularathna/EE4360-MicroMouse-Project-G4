#include "Mission.h"
#include "config.h"
#include "MotorDriver.h"
#include "MazeStore.h"
#include "StraightMove.h"
#include "MazeNav.h"
#include "Explore.h"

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
    LineModeResult r = runLineMode(finishMarker);
    stopMotors();
    lineModePending     = false;
    driveOpt.lineMarker = false;           // the marker is behind us
    Serial.print(F("STAGE 2 result: ")); Serial.println(lineModeResultName(r));
    return r;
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
