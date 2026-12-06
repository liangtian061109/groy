/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    imu.h
  * @brief   Gyroscope acquisition over SPI for BMI088 (SPI1) and
  *          LSM6DSV16X (SPI2), with UART-friendly output helpers.
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef __IMU_H__
#define __IMU_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

/* Private defines -----------------------------------------------------------*/

/* --- BMI088 on SPI1 (shared SCK/MISO/MOSI, separate chip selects) ---------- */
/* CSB2 = gyroscope chip select  -> PA3  (label spi1_cs2)                     */
/* CSB1 = accelerometer CS       -> PC4  (label spi1_cs1)                     */
/* SDO2 (gyro) and SDO1 (accel) are tied together onto PA6 / SPI1_MISO.       */

/* --- LSM6DSV16X on SPI2 --------------------------------------------------- */
/* CS -> PC9 (label spi2_cs)                                                  */

/* Configuration constants (kept in sync with imu.c) */
#define IMU_BMI088_RANGE_DPS      2000   /* +-2000 dps -> 61.03515625 mdps/LSB */
#define IMU_BMI088_ODR_HZ         200    /* gyro ODR 200 Hz, 23 Hz filter */
#define IMU_LSM_RANGE_DPS         2000   /* +-2000 dps  -> 70   mdps/LSB */
#define IMU_LSM_ODR_HZ            200

/* Exported types ------------------------------------------------------------*/

/** Raw signed 16-bit gyroscope sample. */
typedef struct
{
  int16_t x;
  int16_t y;
  int16_t z;
} gyro_raw_t;

/** Angular rate converted to milli-degrees per second. */
typedef struct
{
  int32_t x_mdps;
  int32_t y_mdps;
  int32_t z_mdps;
} gyro_dps_t;

typedef struct
{
  int16_t x;
  int16_t y;
  int16_t z;
} accel_raw_t;

typedef struct
{
  float x_g;
  float y_g;
  float z_g;
} accel_g_t;

/** Register readback for a standalone BMI088 accelerometer SPI test. */
typedef struct
{
  uint8_t chip_id;
  uint8_t pwr_ctrl;
  uint8_t pwr_conf;
  uint8_t range;
  uint8_t conf;
} bmi088_accel_diagnostic_t;

/** Result of the start-up identification sequence. */
typedef struct
{
  uint8_t bmi088_gyro_found;
  uint8_t bmi088_gyro_chip_id;
  uint8_t bmi088_accel_found;
  uint8_t bmi088_accel_chip_id;
  uint8_t bmi088_accel_tries;   /* accel SPI-mode switch attempts consumed   */
  uint8_t lsm_found;
  uint8_t lsm_who_am_i;
  uint8_t lsm_who_am_i_tries;   /* WHO_AM_I attempts consumed                 */
  uint8_t lsm_ctrl3_readback;   /* CTRL3(0x12) default is 0x44                */
  uint8_t lsm_ctrl1_readback;   /* accel ODR / FS                            */
  uint8_t lsm_ctrl2_readback;   /* gyro ODR                                 */
  uint8_t lsm_ctrl4_readback;   /* pulsed DRDY: 0x02                       */
  uint8_t lsm_ctrl6_readback;   /* CTRL6(0x15): BW=110, FS=2000 => 0x64      */
  uint8_t lsm_ctrl7_readback;   /* gyro LPF1 enable                          */
  uint8_t lsm_ctrl8_readback;
  uint8_t lsm_ctrl9_readback;
  uint8_t bmi_gyro_bw_readback;
  uint8_t bmi_accel_conf_readback;
  uint8_t lsm_int1_ctrl_readback; /* INT1 gyro DRDY routing                  */
  uint8_t lsm_haodr_cfg_readback; /* HAODR_SEL=2 selects exact 200 Hz        */
} imu_status_t;

/* Exported functions prototypes ---------------------------------------------*/

/** Configure both gyroscopes (soft reset, range, ODR, filter, power mode). */
void imu_init(void);

/** Initialise only the BMI088 accelerometer; return 1 on matching ID/readback. */
uint8_t imu_bmi088_accel_start(bmi088_accel_diagnostic_t *diagnostic);

/** Read the chip identification registers of both devices. */
void imu_probe(imu_status_t *st);

/** Burst-read the BMI088 gyroscope X/Y/Z output registers. */
uint8_t imu_read_bmi088_gyro_raw(gyro_raw_t *out);

/** Burst-read the BMI088 accelerometer X/Y/Z output registers. */
uint8_t imu_read_bmi088_accel_raw(accel_raw_t *out);

/** Burst-read the LSM6DSV16X gyroscope X/Y/Z output registers. */
uint8_t imu_read_lsm_gyro_raw(gyro_raw_t *out);

/** Return 1 when STATUS_REG reports a new gyroscope sample. */
uint8_t imu_lsm_gyro_data_ready(void);

/** Burst-read the LSM6DSV16X accelerometer X/Y/Z output registers. */
uint8_t imu_read_lsm_accel_raw(accel_raw_t *out);

/** Read the BMI088 temperature sensor (accel die, same LGA as the gyro).
    Register 0x22-0x23: 11-bit two's complement, 0.125 degC/LSB, 23 degC at 0. */
uint8_t imu_read_bmi088_temp(float *celsius);

/** Read the LSM6DSV16X temperature sensor.
    OUT_TEMP_L/H (0x20-0x21): 16-bit two's complement, 256 LSB/degC, 0 at 25 degC. */
uint8_t imu_read_lsm_temp(float *celsius);

/** Scale raw BMI088 counts to mdps using the configured full scale. */
void imu_bmi088_to_mdps(const gyro_raw_t *raw, gyro_dps_t *out);

/** Scale BMI088 accelerometer counts to g (configured at +/-3 g). */
void imu_bmi088_to_g(const accel_raw_t *raw, accel_g_t *out);

/** Scale raw LSM6DSV16X counts to mdps using the configured full scale. */
void imu_lsm_to_mdps(const gyro_raw_t *raw, gyro_dps_t *out);

/** Scale LSM6DSV16X accelerometer counts to g (configured at +/-2 g). */
void imu_lsm_to_g(const accel_raw_t *raw, accel_g_t *out);

#ifdef __cplusplus
}
#endif

#endif /* __IMU_H__ */
