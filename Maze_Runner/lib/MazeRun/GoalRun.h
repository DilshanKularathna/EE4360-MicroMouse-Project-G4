#ifndef GOAL_RUN_H
#define GOAL_RUN_H

#include <Arduino.h>

// Goal run (shortest route from the start cell to the saved goal) and the mapping-firmware
// entry point that picks mapping or goal runs from the DIP switch and the saved map.

void goalRun();    // one goal run: waits for the hand signal, drives, stops on the goal
void mazeMain();   // DIP + EEPROM: map if needed, then one goal run per hand signal (never returns
                   // after a successful start)

#endif // GOAL_RUN_H
