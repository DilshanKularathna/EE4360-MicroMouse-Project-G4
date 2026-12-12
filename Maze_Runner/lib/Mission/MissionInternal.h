#ifndef MISSION_INTERNAL_H
#define MISSION_INTERNAL_H

// Shared by Mission.cpp and MissionFlow.cpp only. Not for sketches: use Mission.h.

#include <Arduino.h>
#include "MazeSolve.h"
#include "OtgRoute.h"

// ---- The saved 9x9 map in RAM (Mission.cpp) ----
bool        mainMapLoad();        // EEPROM -> RAM, route planned once; before the first hand signal.
                                  // false = no map / no route (message printed)
void        mainMapUse();         // RAM copy -> mazeMap + 9x9 options, before every 9x9 part (no EEPROM)
const Move *mainRouteMoves();     // the 9x9 route planned by mainMapLoad
int         mainRouteCount();
bool        mainRouteFitsOtg();   // short enough for on-the-go turns

// ---- Fast run parts (Mission.cpp) ----
bool smallMazeFast(uint8_t otgProfile, float rollOutDuty = 0.0f, bool *rolledOut = nullptr);
void otgFastMaze(uint8_t profile);   // 9x9 on-the-go from standing on the end cell, facing North
void otgMazeReport(const OtgRouteResult &r, uint8_t profile, unsigned long ms);

// The 4x4 route of a run that rolled out of the exit (nothing is printed while rolling)
struct SmallRouteNote {
    bool          valid;
    uint8_t       legsDone, legs;
    unsigned long ms;
};
extern SmallRouteNote smallRouteNote;

#endif // MISSION_INTERNAL_H
