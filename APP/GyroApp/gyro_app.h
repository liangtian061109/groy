#ifndef GYRO_APP_H
#define GYRO_APP_H

#include <stdint.h>

void GyroApp_Init(void);
void GyroApp_Run(void);

/* Pure H7 VQF + Att_Output getters (angles in degrees).
   "fused" is the dual-IMU VQF fused channel (primary).
   "bmi" is the BMI088 channel and "lsm" is the LSM6DSV16X channel
   remapped into the board frame. */
void GyroApp_GetFusedEuler(float *roll, float *pitch, float *yaw);
void GyroApp_GetBmiEuler(float *roll, float *pitch, float *yaw);
void GyroApp_GetLsmEuler(float *roll, float *pitch, float *yaw);
double GyroApp_GetFusedContinuousYaw(void);
double GyroApp_GetBmiContinuousYaw(void);
double GyroApp_GetLsmContinuousYaw(void);
uint8_t GyroApp_GetFusedSources(void);
uint8_t GyroApp_IsCalibrated(void);
uint8_t GyroApp_IsZeroReady(void);

#endif
