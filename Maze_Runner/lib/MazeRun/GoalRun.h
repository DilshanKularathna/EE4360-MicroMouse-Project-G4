#ifndef GOAL_RUN_H
#define GOAL_RUN_H

#include <Arduino.h>

// Goal run (fastest route from the start cell to the saved goal) and the mapping-firmware
// entry point that picks mapping or goal runs from the DIP switch and the saved map.

void goalRun(bool fromHere = false);
                   // one goal run: waits for the hand signal, drives, stops on the goal.
                   // fromHere = true: no hand signal and no start centring - the robot is already
                   // centred on the start cell, facing North, gyro yaw 0 (after the line, lib/Mission)
void mazeMain();   // DIP + EEPROM: map if needed, then one goal run per hand signal (never returns
                   // after a successful start)

#endif // GOAL_RUN_H
