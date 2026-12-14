#include "GoalRun.h"
#include "EventLog.h"
#include "config.h"
#include "MotorDriver.h"
#include "WhiteCell.h"
#include "ModeSelect.h"
#include "MazePrint.h"
#include "MazeStore.h"
#include "Sensing.h"
#include "StraightMove.h"
#include "MazeNav.h"
#include "Explore.h"
#include "OtgGoal.h"
#include "Turns.h"
#include "StatusLed.h"

// Goal run: map from EEPROM, robot placed in the start cell facing North. Drives the fastest
// known route to the goal and stops there. The map is not changed; an unexpected wall stops it.
void goalRun(bool fromHere) {
    Serial.println();
    Serial.println(F("=== GOAL RUN ==="));
    printMaze(mazeMap, Serial);
    int n = planGoalRoute();
    if (n < 0) {
        Serial.println(F("No known route to the goal - run the mapping again"));
        while (true) {}
    }
    if (fromHere) {
        mazeCell    = mazeStart;
        mazeHeading = DIR_NORTH;
        mazeAbort   = false;
        headingRef  = 0.0f;
    } else {
        Serial.println(F("Place the robot in the start cell (bottom-left) facing North, then hand signal."));
        waitForHandSignal();
        startOfRun();
    }

    unsigned long start = millis();
    useSpeed(*mazeOpt.goalSpeed);
    Serial.print(F("Goal run speed: top duty ")); Serial.println(activeSpeed->topDuty, 0);
    bool reached = driveRoute(mazeRoute, n);
    useSpeed(SPEED_EXPLORE);
    stopMotors();
    if (!reached) {
        Serial.println(mazeAbort ? F("Goal run stopped: move went wrong")
                                 : F("Goal run stopped: wall that is not in the map"));
        elog.println(mazeAbort ? F("SPEED RUN stopped: move went wrong")
                               : F("SPEED RUN stopped: wall not in the map"));
        return;
    }
    ledSignal();                           // reached the goal cell
    Serial.print(F("At the goal in ")); Serial.print((millis() - start) / 1000.0f, 1); Serial.println(F(" s"));
    elog.print(F("SPEED RUN at the goal in ")); elog.print((millis() - start) / 1000.0f, 1); elog.println('s');
    if (driveOpt.whiteCheck) {
        bool white = whiteCellHere();
        Serial.print(F("Floor check: ")); Serial.print(whiteLastReads()); Serial.print('/');
        Serial.print(WHITE_CELL_READS);
        Serial.println(white ? F(" white - on the white cell") : F(" white - NOT on the white cell?"));
    }
}

// Mapping firmware entry. DIP switch (read at reset):
//   all off  : saved map -> goal runs; no saved map -> mapping run
//   SW2 only : goal runs (needs a saved map)
//   SW2+SW3  : goal runs with on-the-go turns (needs a saved map; lib/OtgTurn)
//   SW1+SW2  : new mapping run (overwrites the saved map)
//   all on   : erase the saved map, then idle
// After mapping (or at reset with a saved map) every hand signal starts one goal run.
void mazeMain() {
    modeBegin();
    uint8_t mode = modeReadStable();
    Serial.print(F("DIP: ")); modePrint(mode);

    if (mode == MODE_ERASE_MAP) {
        mazeErase();
        Serial.println(F("Saved map erased. Set the DIP switch back and press reset."));
        return;
    }
    bool haveMap = mazeLoad(mazeMap) && mazeMap.goal() != MAZE_NO_CELL &&
                   mazeMap.size() == mazeOpt.size;
    bool doMap   = mode == MODE_EXPLORE_4X4 || mode == MODE_EXPLORE_FULL || mode == MODE_EXPLORE_9X9 ||
                   (mode != MODE_SPEED_RUN && mode != MODE_SPEED_RUN_OTG && !haveMap);
    Serial.println(haveMap ? F("Saved map found in EEPROM.") : F("No saved map in EEPROM."));

    if (doMap) {
        if (!exploreMaze()) {
            Serial.println(F("Mapping failed. Press reset to try again."));
            return;
        }
    } else if (!haveMap) {
        Serial.println(F("Goal run needs a saved map: map first (DIP all off or SW1+SW2)."));
        return;
    }
    if (mode == MODE_SPEED_RUN_OTG) {
        while (true) otgGoalRun();   // on-the-go turns; one run per hand signal
    }
    while (true) goalRun();   // one run per hand signal; place the robot on the start each time
}
