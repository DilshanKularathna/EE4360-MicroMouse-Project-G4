#ifndef OTG_GOAL_H
#define OTG_GOAL_H

// Goal run with on-the-go turns on the map in mazeMap (MazeNav). Same route as goalRun()
// (GoalRun.cpp), but the robot does not stop at the turns. Speed and turn settings:
// lib/OtgTurn/OtgTurnConfig.h (OTG_CRUISE_DUTY). The run is also saved to EEPROM
// (read it with tools/dump_log.ps1).
// Used by mazeMain() for DIP SW2+SW3, and by Arduino_Test/otg_goal_test.

void otgGoalRun();   // one run: waits for the hand signal, drives, stops on the goal

#endif // OTG_GOAL_H
