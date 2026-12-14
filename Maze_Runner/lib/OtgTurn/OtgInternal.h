#ifndef OTG_INTERNAL_H
#define OTG_INTERNAL_H

#include <Arduino.h>
#include "OtgTurn.h"

// Shared by OtgTurn.cpp (single-turn test), OtgRoute.cpp (goal run) and OtgLogStore.cpp
// (EEPROM copy of the last run). Not for sketches.

#ifndef OTG_MAX_SAMPLES          // env:mission_run* set it small: their fast runs never print or save the
#define OTG_MAX_SAMPLES 160      // samples (2.2 KB of RAM, needed as stack by the 9x9 mapping)
#endif                           // RAM: 14 bytes each; goal run: 75 ms each = the LAST 12 s (ring buffer)
struct OtgSample {
    uint16_t t;         // ms
    int16_t  d10;       // distance x10 (cm)
    int16_t  yaw10;     // yaw x10 (deg; route: heading error)
    int16_t  rate;      // deg/s
    uint8_t  phase;     // bits 0-1 phase, bits 2-7 leg
    uint8_t  vL, vR;    // wheel speeds, cm/s
    uint8_t  sL10, sR10;   // side readings x10 (cm, 255 = 25.5 or more)
    uint8_t  front;        // latest front reading (cm, whole; 255 = 255 or more / none yet)
};

void  otgReadCounts(long &l, long &r);
void  otgPushReading(float *buf, float d);       // add a side reading to a 3-reading buffer
float otgWallYawOffset(const OtgParams &p, float l, float r);   // heading offset (deg) from the side walls
void  otgWallBias(const OtgParams &p, float &bias, float l, float r, float rate, float dt);   // slow heading correction

OtgParams otgParams60();   // OtgProfile60.cpp
OtgParams otgParams70();   // OtgProfile70.cpp
OtgParams otgParams80();   // OtgProfile80.cpp

void       otgLogReset();
void       otgLogAdd(unsigned long t, float d, float yaw, float rate, uint8_t phase, uint8_t leg,
                     float vL, float vR, float sideL, float sideR, float front);
OtgSample *otgLogSamples();
uint16_t   otgLogCount();
void       otgLogSetCount(uint16_t n);
void       otgLogFinish();               // ring buffer -> time order (before print / save)

#endif // OTG_INTERNAL_H
