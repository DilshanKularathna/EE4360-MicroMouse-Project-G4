#ifndef SENSING_H
#define SENSING_H

#include <Arduino.h>

// Ultrasonic helpers shared by the straight move, mapping and tuning.
// Readings go into frontDist / leftDist / rightDist (Ultrasonic library); the sketch must
// define those three floats.

void  gyroWait(unsigned long ms);                    // wait, keeping the gyro heading updated
void  readAllSensorsGyro();                          // readAllSensors() with gyro updates in the gaps
float median3(const float *v);                       // median of 3 values
void  senseMedian(float &f, float &l, float &r);     // 3 readings per sensor, median of each
float wallError(float l, float r);                   // + = robot too close to the right wall
void  waitForHandSignal();                           // no hand signal: 3 s pause, once per reset (then halts)

#endif // SENSING_H
