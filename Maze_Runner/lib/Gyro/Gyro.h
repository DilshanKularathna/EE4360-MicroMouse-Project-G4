#ifndef GYRO_H
#define GYRO_H

#include <Arduino.h>

// MPU-6050 yaw (Z axis). Right turn = positive yaw.
bool  gyroBegin();        // start I2C and wake the sensor; false if not found
bool  gyroReady();        // true after a successful gyroBegin()
bool  gyroCalibrate(int samples = 500);   // measure bias (robot must be still); yaw is kept.
                                          // false if it moved (old bias is kept)
void  gyroUpdate();       // call often: integrates yaw
float gyroYaw();          // degrees
float gyroRate();         // deg/s
void  gyroResetYaw();
void  gyroShiftYaw(float delta);
bool  gyroCheck();        // sensor still awake and set up? if not, sets it up again. true = was fine
uint16_t gyroReadErrors();   // failed / impossible readings since power-on
uint16_t gyroResets();       // times gyroCheck() found the sensor reset (supply dip) and woke it   // yaw += delta (move the zero without losing the measured error)

#endif // GYRO_H
