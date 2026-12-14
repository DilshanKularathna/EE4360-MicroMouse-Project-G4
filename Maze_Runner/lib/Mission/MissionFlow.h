#ifndef MISSION_FLOW_H
#define MISSION_FLOW_H

#include <Arduino.h>
#include "config.h"

// CONTINUOUS fast run (mission_run DIP setting 10 = SW2+SW4): the robot does not stop at the two
// special cells. Same start and saved maps as the other fast runs (4x4 cell the mapping run started
// from, same facing). One run per hand signal; never returns.
//
//   4x4      on-the-go route to the exit cell (profile otgProfile, MISSION_OTG_4X4_PROFILE). When
//            the route arrives heading out of the exit (exit straight ahead), it does not stop on
//            the exit cell centre: it slows only to LINE_SEARCH_DUTY and the line search takes over
//            from there, still moving. Exit to the side: stops and turns, as setting 5.
//   line     std speeds (LINE_* in config.h), the gyro runs over the end special cell.
//   end cell the moment the marker is found (2nd white strip), the robot is ~3 cm before the cell
//            centre: the 9x9 on-the-go route starts from there without stopping (the end cell has
//            walls only left and right, so the first 9x9 move is always straight North). Heading
//            from the marker skew, position along from the marker bands, sideways left to the
//            first leg's wall steering (as setting 8).
//   safety   every route has the front-wall safety stop (lib/SafetyStop). If the hand-over cannot
//            be trusted (no marker bands, odd position, gyro missing, route not drivable rolling)
//            the robot stops at once, centres as setting 5 and starts the 9x9 from standing.
//
// Build flags to switch either hand-over off without editing code:
//   -DFLOW_ROLL_4X4=0   stop on the 4x4 exit cell (as setting 5)
//   -DFLOW_ROLL_9X9=0   stop and centre on the end special cell (as setting 5)
// After each run: time of each part, the hand-over measurements, the line phase times.
// lineBaseDuty: line following duty (FLOW_LINE_BASE_DUTY for DIP 10 and DIP 3).
// lineCornerDuty: duty in the sharpest curves (default LINE_CORNER_DUTY; FLOW_LINE_CORNER_DUTY_SLOW for DIP 12).
// lineSlowError: |error| at which the line speed has fallen to lineCornerDuty (default LINE_SLOW_ERROR).
__attribute__((noreturn)) void fastRunsFlow(uint8_t otgProfile, float lineBaseDuty, float lineCornerDuty = LINE_CORNER_DUTY,
                                            int lineSlowError = LINE_SLOW_ERROR);

#endif // MISSION_FLOW_H
