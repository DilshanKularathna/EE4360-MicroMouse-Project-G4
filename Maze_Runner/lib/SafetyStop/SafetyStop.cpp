#include "SafetyStop.h"

static uint8_t trips = 0;

float safetyStopCm(float v) {
    v = max(v, 0.0f);
    return v * SAFETY_REACT_S + v * v / (2.0f * SAFETY_DECEL_CMS2) + SAFETY_MARGIN_CM;
}

bool safetyFrontDanger(float f, float v, float expectCm, float floorCm) {
    if (f <= 0.5f || f >= 99.0f) return false;              // no echo / bad reading
    if (f >= safetyStopCm(v)) return false;                 // still room to stop
    if (floorCm > 0.0f && f < floorCm) return true;         // closer than any planned turn start
    if (expectCm < 0.0f) return true;                       // no wall ahead in the map
    return f < expectCm - SAFETY_UNEXPECTED_CM;             // well before the mapped wall
}

void    safetyNoteTrip() { if (trips < 255) trips++; }
uint8_t safetyTrips()    { return trips; }
