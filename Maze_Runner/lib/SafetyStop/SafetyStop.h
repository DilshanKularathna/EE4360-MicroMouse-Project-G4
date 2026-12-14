#ifndef SAFETY_STOP_H
#define SAFETY_STOP_H

#include <Arduino.h>

// Front-wall safety stop for the fast runs: stop at once when a front reading shows a wall the
// robot cannot stop for in time AND the map does not explain it. A mapped wall the route is about
// to turn at, or the goal wall it is slowing down for, never trips it.
//
// Used by the on-the-go route (lib/OtgTurn OtgRoute, OtgRouteStart::safetyStop) and by the
// continuous fast run (lib/Mission MissionFlow) at its hand-overs. Build flag -DSAFETY_STOP=0
// turns the check off in every route (the old checks, "wall ahead too close" at
// OTG_FRONT_ABORT_CM and "wall ahead that is not in the map", stay either way).
//
// Stopping distance = reaction + braking + margin:
//   reaction  v * SAFETY_REACT_S      the front sensor is read every 3rd 25 ms slot (75 ms) + loop
//   braking   v^2 / (2 * SAFETY_DECEL_CMS2)   stopMotors() brakes: speed_test 2026-12-03 rolled
//                                     0.6 cm at 28 cm/s, 0.9 at 44, 1.1 at 54 (about 1300 cm/s^2)
//   margin    SAFETY_MARGIN_CM
// At 63 cm/s (duty 70): 6.3 + 2.0 + 2.0 = 10.3 cm. At 44 cm/s: 7.4 cm.
//
// A reading trips the stop when it is below that distance and
//   - it is closer than SAFETY_UNEXPECTED_CM before the wall the map puts ahead (or the map has no
//     wall ahead at all), or
//   - it is below floorCm: on a leg that ends in a turn the robot never gets that close to the
//     wall ahead (logged on-the-go runs: closest reading at a turn 11 cm), so closer = it missed
//     the turn point.

#ifndef SAFETY_STOP
#define SAFETY_STOP 1                // 1 = on in every on-the-go route (fast runs), 0 = off
#endif
#define SAFETY_REACT_S          0.10f
#define SAFETY_DECEL_CMS2    1000.0f   // a little below the measured ~1300 (worn tyres, slope)
#define SAFETY_MARGIN_CM        2.0f
#define SAFETY_UNEXPECTED_CM    6.0f   // reading this much closer than the mapped wall = unexpected
#define SAFETY_FLOOR_MARGIN_CM  2.0f   // turn legs: floor = closest planned turn start reading - this

// Stopping distance (cm) at this speed (cm/s)
float safetyStopCm(float speedCms);

// true = stop now. frontCm: the reading (<= 0.5 or >= 99 = no echo, never trips).
// expectCm: the reading the map expects here (< 0 = no wall ahead in the map).
// floorCm: closer than this is never planned (0 = no floor, e.g. the last leg stopping at a wall).
bool safetyFrontDanger(float frontCm, float speedCms, float expectCm, float floorCm);

// Counts the trips since power-on (printed after a run)
void    safetyNoteTrip();
uint8_t safetyTrips();

#endif // SAFETY_STOP_H
