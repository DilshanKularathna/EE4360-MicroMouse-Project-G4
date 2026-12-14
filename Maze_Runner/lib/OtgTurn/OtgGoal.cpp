#include "OtgGoal.h"
#include "MotorDriver.h"
#include "Sensing.h"
#include "MazePrint.h"
#include "MazeNav.h"
#include "Explore.h"
#include "OtgRoute.h"
#include "OtgLogStore.h"
#include "StatusLed.h"

void otgGoalRun() {
    Serial.println();
    Serial.println(F("=== GOAL RUN WITH ON-THE-GO TURNS ==="));
    printMaze(mazeMap, Serial);
    int n = planGoalRoute();
    if (n < 0) {
        Serial.println(F("No known route to the goal - run the mapping again"));
        while (true) {}
    }
    OtgParams p = otgDefaultParams();
    otgPrintParams(p);
    Serial.println(F("Place the robot in the start cell (bottom-left) facing North, then hand signal."));
    waitForHandSignal();
    startOfRun();

    const OtgRouteResult &r = otgDriveRoute(mazeMap, 0, DIR_NORTH, mazeRoute, n, p);
    stopMotors();
    if (!r.aborted) ledSignal();           // reached the goal cell
    otgPrintLog();
    if (OTG_TELEPLOT) otgPrintTeleplot();
    otgPrintRouteResult(r);
    otgLogSaveRoute(r);   // EEPROM copy, read later with tools/dump_log.ps1
    Serial.println(F("Put the robot back on the start for another run (or press reset)."));
}
