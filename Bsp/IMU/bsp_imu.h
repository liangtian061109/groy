#ifndef BSP_IMU_H
#define BSP_IMU_H

#include "imu.h"
#include "main.h"

uint8_t BSP_IMU_Init(void);
void BSP_IMU_ReadStatus(imu_status_t *status);
uint8_t BSP_IMU_ReadGyroscopes(gyro_raw_t *bmi, gyro_raw_t *lsm);
uint8_t BSP_IMU_ReadAccelerometers(accel_raw_t *bmi, accel_raw_t *lsm);
void BSP_IMU_BmiGyroToDps(const gyro_raw_t *raw, gyro_dps_t *rate);
void BSP_IMU_LsmGyroToDps(const gyro_raw_t *raw, gyro_dps_t *rate);
void BSP_IMU_BmiAccelToG(const accel_raw_t *raw, accel_g_t *accel);
void BSP_IMU_LsmAccelToG(const accel_raw_t *raw, accel_g_t *accel);

void BSP_IMU_ClearGyroSyncEvents(void);
uint8_t BSP_IMU_TakeBmiGyroReady(uint32_t *cycle);
uint8_t BSP_IMU_TakeLsmGyroReady(uint32_t *cycle);
void BSP_IMU_ExtiCallback(uint16_t gpio_pin);
uint8_t BSP_IMU_ReadBmiGyro(gyro_raw_t *raw);
uint8_t BSP_IMU_ReadLsmGyro(gyro_raw_t *raw);
uint8_t BSP_IMU_LsmGyroDataReady(void);
void BSP_IMU_GetDrdyStats(uint32_t *bmi_count, uint32_t *lsm_count,
                          uint32_t *frame_count, uint32_t *last_bmi_tick);

#endif
