/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    imu.c
  * @brief   Gyroscope acquisition over SPI.
  *
  *          BMI088    : SPI1, gyro CS = PA3 (CSB2), accel CS = PC4 (CSB1)
  *                      - SPI read frame: [addr|0x80][data...]      (no dummy)
  *                      - accel reads need one extra dummy byte
  *                      - needs >= 2 us idle between write accesses
  *                      - supports SPI mode 0 and 3 (auto-detected from SCK
  *                        level right after the CSB falling edge)
  *
  *          LSM6DSV16X: SPI2, CS = PC9
  *                      - SPI read frame: [addr|0x80][data...]
  *                      - CTRL3 default BDU=1 / IF_INC=1, so a 6-byte burst
  *                        read from OUTX_L_G auto-increments the address
  ******************************************************************************
  */
/* USER CODE END Header */

#include "imu.h"
#include "spi.h"
#include <string.h>

/* ============================ BMI088 definitions ========================== */

#define BMI088_GYRO_CS_LOW()    HAL_GPIO_WritePin(spi1_cs2_GPIO_Port, spi1_cs2_Pin, GPIO_PIN_RESET)
#define BMI088_GYRO_CS_HIGH()   HAL_GPIO_WritePin(spi1_cs2_GPIO_Port, spi1_cs2_Pin, GPIO_PIN_SET)
#define BMI088_ACCEL_CS_LOW()   HAL_GPIO_WritePin(spi1_cs1_GPIO_Port, spi1_cs1_Pin, GPIO_PIN_RESET)
#define BMI088_ACCEL_CS_HIGH()  HAL_GPIO_WritePin(spi1_cs1_GPIO_Port, spi1_cs1_Pin, GPIO_PIN_SET)

#define BMI088_SPI_TIMEOUT_MS   100u

/* Gyroscope register map */
#define BMI088_GYRO_CHIP_ID_REG    0x00u
#define BMI088_GYRO_RATE_X_LSB     0x02u   /* 0x02..0x07: X/Y/Z, LSB first    */
#define BMI088_GYRO_RANGE_REG      0x0Fu
#define BMI088_GYRO_BANDWIDTH_REG  0x10u
#define BMI088_GYRO_LPM1_REG       0x11u
#define BMI088_GYRO_SOFTRESET_REG  0x14u
#define BMI088_GYRO_INT_CTRL_REG   0x15u
#define BMI088_INT3_INT4_IO_CONF   0x16u
#define BMI088_INT3_INT4_IO_MAP    0x18u

#define BMI088_GYRO_CHIP_ID_VALUE  0x0Fu
#define BMI088_SOFTRESET_CMD       0xB6u

/* Field values (see datasheet 5.5.5 / 5.5.6 / 5.5.7) */
#define BMI088_GYRO_RANGE_2000DPS     0x00u  /* 16.384 LSB/dps = 61.0 mdps/LSB */
#define BMI088_GYRO_BW_200HZ_23HZ     0x04u  /* ODR 200 Hz, filter 23 Hz       */
#define BMI088_GYRO_PM_NORMAL         0x00u
#define BMI088_GYRO_INT_DATA_READY    0x80u
#define BMI088_INT3_PUSH_PULL_HIGH    0x01u
#define BMI088_INT3_MAP_DATA_READY    0x01u

/* Accelerometer register map (only used for the SPI-mode switch + ID check) */
#define BMI088_ACCEL_CHIP_ID_REG      0x00u
#define BMI088_ACCEL_CHIP_ID_VALUE    0x1Eu
#define BMI088_ACCEL_DATA_REG         0x12u
#define BMI088_ACCEL_CONF_REG         0x40u
#define BMI088_ACCEL_RANGE_REG        0x41u
#define BMI088_ACCEL_PWR_CONF_REG     0x7Cu
#define BMI088_ACCEL_PWR_CTRL_REG     0x7Du
/* acc_bwp[7:4]=0x8 => OSR4, acc_odr[3:0]=0x9 => 200 Hz.  Note the nibble
   order: bwp is the HIGH nibble, odr the LOW one, so OSR4 at 200 Hz is 0x89.
   Table 8 gives the OSR4 cutoff as 5 Hz at 100 Hz ODR and 10 Hz at 200 Hz, so
   200 Hz is what makes this a 10 Hz filter -- matching the LSM6DSV16X
   accelerometer (CTRL8=0x40 => LPF2 ODR/20 => 10 Hz at 200 Hz ODR). It also
   puts the accelerometer ODR 1:1 with the gyroscope instead of 100 vs 200 Hz,
   so no gyroscope sample reuses a stale acceleration value. */
#define BMI088_ACCEL_CONF_200HZ_OSR4  0x89u  /* 200 Hz, OSR4, 10 Hz cutoff */
#define BMI088_ACCEL_RANGE_3G         0x00u
#define BMI088_ACCEL_PWR_NORMAL       0x04u
#define BMI088_ACCEL_PWR_CONF_ACTIVE  0x00u

/* 16.384 LSB/dps: do not truncate sensitivity to 61 mdps/LSB.
   That alone undercounts five turns by about 1.04 degrees. */

/* =========================== LSM6DSV16X definitions ======================= */

#define LSM_CS_LOW()   HAL_GPIO_WritePin(spi2_cs_GPIO_Port, spi2_cs_Pin, GPIO_PIN_RESET)
#define LSM_CS_HIGH()  HAL_GPIO_WritePin(spi2_cs_GPIO_Port, spi2_cs_Pin, GPIO_PIN_SET)

#define LSM_SPI_TIMEOUT_MS    100u

#define LSM_WHO_AM_I_REG      0x0Fu
#define LSM_CTRL2_REG         0x11u   /* gyro ODR / operating mode            */
#define LSM_CTRL1_REG         0x10u   /* accel ODR / full scale                */
#define LSM_CTRL3_REG         0x12u   /* reset value 0x44 (BDU=1, IF_INC=1)   */
#define LSM_CTRL4_REG         0x13u   /* DRDY pulse/latched selection         */
#define LSM_CTRL6_REG         0x15u   /* gyro full scale / LPF1 bandwidth     */
#define LSM_CTRL7_REG         0x16u   /* gyro LPF1 enable                     */
#define LSM_CTRL8_REG         0x17u   /* accel LPF2 bandwidth / full scale   */
#define LSM_CTRL9_REG         0x18u   /* accel LPF2 enable                    */
#define LSM_INT1_CTRL_REG     0x0Du   /* data-ready routing                   */
#define LSM_HAODR_CFG_REG     0x62u   /* HAODR_SEL: 2 => code 7 is 200 Hz     */
#define LSM_OUTX_L_G_REG      0x22u   /* 0x22..0x27: X/Y/Z, LSB first         */
#define LSM_STATUS_REG        0x1Eu
#define LSM_OUTX_L_A_REG      0x28u   /* 0x28..0x2D: X/Y/Z, LSB first         */

#define LSM_WHO_AM_I_VALUE    0x70u

/* Identification retry counts: an absent or unpowered chip must not be
   mistaken for a transient read error. */
#define LSM_WHO_AM_I_ATTEMPTS        5u
#define BMI088_ACCEL_SWITCH_ATTEMPTS 3u

/* HAODR mode (OP_MODE=001) with HAODR_SEL=10 maps ODR code 0111 to
   exactly 200 Hz. The sensor requires both UI channels to use HAODR. */
#define LSM_HAODR_SEL_200HZ       0x02u
#define LSM_CTRL2_ODR_G_200HZ     0x17u /* OP_MODE_G[6:4]=001, ODR[3:0]=0111 */
#define LSM_CTRL1_ODR_XL_200HZ_2G 0x17u /* OP_MODE_XL[6:4]=001, ODR[3:0]=0111 */
#define LSM_INT1_DRDY_G           0x02u /* INT1_CTRL bit1: gyro DRDY */
#define LSM_DRDY_PULSED           0x02u /* CTRL4 bit1: data-ready pulse      */
/* CTRL6: LPF1_G_BW[6:4]=110, FS_G[3:0]=0100 (+-2000 dps).
   Table 64 specifies 27.3 Hz at 240 Hz; no exact 200 Hz cutoff is tabulated. */
#define LSM_CTRL6_FS_G_2000DPS    0x64u

/* Sensitivity: 1 LSB = 70 mdps at +-2000 dps (datasheet Table on p.12) */
#define LSM_MDPS_PER_LSB          70

/* ============================== local helpers ============================= */

/**
  * @brief  Small busy-wait covering the BMI088 2 us inter-write idle time.
  */
static void bmi088_bus_idle(void)
{
  for (volatile uint32_t i = 0u; i < 120u; i++)
  {
    __NOP();
  }
}

/**
  * @brief  BMI088 gyroscope register read (no dummy byte).
  * @note   Frame: [addr|0x80] [data ...], so the first received byte is
  *         discarded and valid data starts at index 1.
  */
static HAL_StatusTypeDef bmi088_gyro_read(uint8_t reg, uint8_t *buf, uint16_t len)
{
  uint8_t tx[8];
  uint8_t rx[8];
  HAL_StatusTypeDef st;
  uint16_t i;

  if ((buf == NULL) || (len == 0u) || (len > (sizeof(tx) - 1u)))
  {
    return HAL_ERROR;
  }

  tx[0] = (uint8_t)(reg | 0x80u);          /* bit0 = 1 -> read */
  for (i = 1u; i <= len; i++)
  {
    tx[i] = 0x00u;
  }

  BMI088_GYRO_CS_LOW();
  st = HAL_SPI_TransmitReceive(&hspi1, tx, rx, (uint16_t)(len + 1u), BMI088_SPI_TIMEOUT_MS);
  BMI088_GYRO_CS_HIGH();

  if (st == HAL_OK)
  {
    memcpy(buf, &rx[1], len);
  }
  return st;
}

/**
  * @brief  BMI088 gyroscope register write.
  */
static HAL_StatusTypeDef bmi088_gyro_write(uint8_t reg, uint8_t val)
{
  uint8_t tx[2];
  HAL_StatusTypeDef st;

  tx[0] = (uint8_t)(reg & 0x7Fu);          /* bit0 = 0 -> write */
  tx[1] = val;

  BMI088_GYRO_CS_LOW();
  st = HAL_SPI_Transmit(&hspi1, tx, 2u, BMI088_SPI_TIMEOUT_MS);
  BMI088_GYRO_CS_HIGH();

  bmi088_bus_idle();
  return st;
}

/**
  * @brief  BMI088 accelerometer register read.
  * @note   The accel part inserts a dummy byte before the payload, so a
  *         "len" byte read needs len+2 clocks and data starts at index 2.
  */
static HAL_StatusTypeDef bmi088_accel_read(uint8_t reg, uint8_t *buf, uint16_t len)
{
  uint8_t tx[8];
  uint8_t rx[8];
  HAL_StatusTypeDef st;
  uint16_t i;

  if ((buf == NULL) || (len == 0u) || (len > (sizeof(tx) - 2u)))
  {
    return HAL_ERROR;
  }

  tx[0] = (uint8_t)(reg | 0x80u);          /* address + read bit  */
  for (i = 1u; i <= (len + 1u); i++)
  {
    tx[i] = 0x00u;                         /* dummy byte + payload clocks */
  }

  BMI088_ACCEL_CS_LOW();
  st = HAL_SPI_TransmitReceive(&hspi1, tx, rx, (uint16_t)(len + 2u), BMI088_SPI_TIMEOUT_MS);
  BMI088_ACCEL_CS_HIGH();

  if (st == HAL_OK)
  {
    memcpy(buf, &rx[2], len);
  }
  return st;
}

static HAL_StatusTypeDef bmi088_accel_write(uint8_t reg, uint8_t val)
{
  uint8_t tx[2];
  HAL_StatusTypeDef st;

  tx[0] = (uint8_t)(reg & 0x7Fu);
  tx[1] = val;
  BMI088_ACCEL_CS_LOW();
  st = HAL_SPI_Transmit(&hspi1, tx, 2u, BMI088_SPI_TIMEOUT_MS);
  BMI088_ACCEL_CS_HIGH();
  bmi088_bus_idle();
  return st;
}

/**
  * @brief  LSM6DSV16X register read. Frame: [addr|0x80][data ...].
  */
static HAL_StatusTypeDef lsm_read(uint8_t reg, uint8_t *buf, uint16_t len)
{
  uint8_t tx[8];
  uint8_t rx[8];
  HAL_StatusTypeDef st;
  uint16_t i;

  if ((buf == NULL) || (len == 0u) || (len > (sizeof(tx) - 1u)))
  {
    return HAL_ERROR;
  }

  tx[0] = (uint8_t)(reg | 0x80u);
  for (i = 1u; i <= len; i++)
  {
    tx[i] = 0x00u;
  }

  LSM_CS_LOW();
  st = HAL_SPI_TransmitReceive(&hspi2, tx, rx, (uint16_t)(len + 1u), LSM_SPI_TIMEOUT_MS);
  LSM_CS_HIGH();

  if (st == HAL_OK)
  {
    memcpy(buf, &rx[1], len);
  }
  return st;
}

/**
  * @brief  LSM6DSV16X register write.
  */
static HAL_StatusTypeDef lsm_write(uint8_t reg, uint8_t val)
{
  uint8_t tx[2];
  HAL_StatusTypeDef st;

  tx[0] = (uint8_t)(reg & 0x7Fu);
  tx[1] = val;

  LSM_CS_LOW();
  st = HAL_SPI_Transmit(&hspi2, tx, 2u, LSM_SPI_TIMEOUT_MS);
  LSM_CS_HIGH();

  return st;
}

/* =============================== public API =============================== */

uint8_t imu_bmi088_accel_start(bmi088_accel_diagnostic_t *diagnostic)
{
  uint8_t dummy = 0u;
  uint8_t i;

  if (diagnostic == NULL) {
    return 0u;
  }
  memset(diagnostic, 0, sizeof(*diagnostic));
  BMI088_GYRO_CS_HIGH();
  BMI088_ACCEL_CS_HIGH();
  LSM_CS_HIGH();
  HAL_Delay(1u);

  /* The first CSB1 rising edge switches this die from I2C to SPI. */
  (void)bmi088_accel_read(BMI088_ACCEL_CHIP_ID_REG, &dummy, 1u);
  for (i = 0u; i < 3u; ++i) {
    if ((bmi088_accel_read(BMI088_ACCEL_CHIP_ID_REG,
                           &diagnostic->chip_id, 1u) == HAL_OK) &&
        (diagnostic->chip_id == BMI088_ACCEL_CHIP_ID_VALUE)) {
      break;
    }
    HAL_Delay(1u);
  }
  if (diagnostic->chip_id != BMI088_ACCEL_CHIP_ID_VALUE) {
    return 0u;
  }

  /* The datasheet initialization order is important: power the sensor on
     first, wait for its analog section, then leave suspend mode. */
  if (bmi088_accel_write(BMI088_ACCEL_PWR_CTRL_REG,
                         BMI088_ACCEL_PWR_NORMAL) != HAL_OK) return 0u;
  HAL_Delay(1u); /* Datasheet requires at least 450 us after ACC_PWR_CTRL. */
  if (bmi088_accel_write(BMI088_ACCEL_PWR_CONF_REG,
                         BMI088_ACCEL_PWR_CONF_ACTIVE) != HAL_OK) return 0u;
  HAL_Delay(1u);
  if (bmi088_accel_write(BMI088_ACCEL_RANGE_REG,
                         BMI088_ACCEL_RANGE_3G) != HAL_OK) return 0u;
  if (bmi088_accel_write(BMI088_ACCEL_CONF_REG,
                         BMI088_ACCEL_CONF_200HZ_OSR4) != HAL_OK) return 0u;
  /* Allow the configured output data path to settle before readback/data. */
  HAL_Delay(40u);

  if (bmi088_accel_read(BMI088_ACCEL_PWR_CTRL_REG,
                        &diagnostic->pwr_ctrl, 1u) != HAL_OK) return 0u;
  if (bmi088_accel_read(BMI088_ACCEL_PWR_CONF_REG,
                        &diagnostic->pwr_conf, 1u) != HAL_OK) return 0u;
  if (bmi088_accel_read(BMI088_ACCEL_RANGE_REG,
                        &diagnostic->range, 1u) != HAL_OK) return 0u;
  if (bmi088_accel_read(BMI088_ACCEL_CONF_REG,
                        &diagnostic->conf, 1u) != HAL_OK) return 0u;

  return ((diagnostic->pwr_ctrl == BMI088_ACCEL_PWR_NORMAL) &&
          (diagnostic->pwr_conf == BMI088_ACCEL_PWR_CONF_ACTIVE) &&
          (diagnostic->range == BMI088_ACCEL_RANGE_3G) &&
          (diagnostic->conf == BMI088_ACCEL_CONF_200HZ_OSR4)) ? 1u : 0u;
}

void imu_init(void)
{
  uint8_t dummy = 0u;
  /* Park every chip select high before the first transfer. */
  BMI088_GYRO_CS_HIGH();
  BMI088_ACCEL_CS_HIGH();
  LSM_CS_HIGH();

  /* ---------------- BMI088 gyroscope ---------------- */
  (void)bmi088_gyro_write(BMI088_GYRO_SOFTRESET_REG, BMI088_SOFTRESET_CMD);
  HAL_Delay(50u);                            /* datasheet requires >= 30 ms */
  (void)bmi088_gyro_write(BMI088_GYRO_RANGE_REG, BMI088_GYRO_RANGE_2000DPS);
  (void)bmi088_gyro_write(BMI088_GYRO_BANDWIDTH_REG, BMI088_GYRO_BW_200HZ_23HZ);
  (void)bmi088_gyro_write(BMI088_GYRO_LPM1_REG, BMI088_GYRO_PM_NORMAL);
  /* BMI088 INT3 (PA4): gyro data-ready, active-high push-pull. */
  (void)bmi088_gyro_write(BMI088_GYRO_INT_CTRL_REG, BMI088_GYRO_INT_DATA_READY);
  (void)bmi088_gyro_write(BMI088_INT3_INT4_IO_CONF, BMI088_INT3_PUSH_PULL_HIGH);
  (void)bmi088_gyro_write(BMI088_INT3_INT4_IO_MAP, BMI088_INT3_MAP_DATA_READY);
  HAL_Delay(10u);

  /* ---------------- BMI088 accelerometer ---------------- */
  /* A CS rising edge is required to switch the accel die from I2C to SPI. */
  (void)bmi088_accel_read(BMI088_ACCEL_CHIP_ID_REG, &dummy, 1u);
  (void)bmi088_accel_write(BMI088_ACCEL_PWR_CTRL_REG, BMI088_ACCEL_PWR_NORMAL);
  HAL_Delay(1u);
  (void)bmi088_accel_write(BMI088_ACCEL_PWR_CONF_REG, BMI088_ACCEL_PWR_CONF_ACTIVE);
  HAL_Delay(1u);
  (void)bmi088_accel_write(BMI088_ACCEL_RANGE_REG, BMI088_ACCEL_RANGE_3G);
  (void)bmi088_accel_write(BMI088_ACCEL_CONF_REG, BMI088_ACCEL_CONF_200HZ_OSR4);
  HAL_Delay(5u);

  /* ---------------- LSM6DSV16X gyroscope ------------- */
  /* HAODR must be selected while both UI channels are powered down. */
  /* Explicitly preserve coherent 16-bit reads and burst address increment,
     including after an MCU-only reset. CTRL3 readback must be 0x44. */
  (void)lsm_write(LSM_CTRL3_REG, 0x44u);
  (void)lsm_write(LSM_CTRL2_REG, 0x00u);
  (void)lsm_write(LSM_CTRL1_REG, 0x00u);
  (void)lsm_write(LSM_HAODR_CFG_REG, LSM_HAODR_SEL_200HZ);
  (void)lsm_write(LSM_CTRL2_REG, LSM_CTRL2_ODR_G_200HZ);
  (void)lsm_write(LSM_CTRL1_REG, LSM_CTRL1_ODR_XL_200HZ_2G);
  (void)lsm_write(LSM_CTRL6_REG, LSM_CTRL6_FS_G_2000DPS);
  (void)lsm_write(LSM_CTRL7_REG, 0x01u); /* LPF1_G_EN */
  (void)lsm_write(LSM_CTRL8_REG, 0x40u); /* XL LPF2 bandwidth = ODR/20 */
  (void)lsm_write(LSM_CTRL9_REG, 0x08u); /* LPF2_XL_EN */
  /* LSM6DSV16X INT1 (PB2): gyro data-ready. */
  (void)lsm_write(LSM_CTRL4_REG, LSM_DRDY_PULSED);
  (void)lsm_write(LSM_INT1_CTRL_REG, LSM_INT1_DRDY_G);
  HAL_Delay(100u);                           /* gyro turn-on / settling */
}

void imu_probe(imu_status_t *st)
{
  uint8_t id;
  uint8_t i;

  if (st == NULL)
  {
    return;
  }

  st->bmi088_gyro_found = 0u;
  st->bmi088_gyro_chip_id = 0u;
  st->bmi088_accel_found = 0u;
  st->bmi088_accel_chip_id = 0u;
  st->bmi088_accel_tries = 0u;
  st->lsm_found = 0u;
  st->lsm_who_am_i = 0u;
  st->lsm_who_am_i_tries = 0u;
  st->lsm_ctrl3_readback = 0u;
  st->lsm_ctrl1_readback = 0u;
  st->lsm_ctrl2_readback = 0u;
  st->lsm_ctrl4_readback = 0u;
  st->lsm_ctrl6_readback = 0u;
  st->lsm_ctrl7_readback = 0u;
  st->lsm_ctrl8_readback = 0u;
  st->lsm_ctrl9_readback = 0u;
  st->bmi_gyro_bw_readback = 0u;
  st->bmi_accel_conf_readback = 0u;
  st->lsm_int1_ctrl_readback = 0u;
  st->lsm_haodr_cfg_readback = 0u;

  /* The BMI088 accelerometer die always boots in I2C mode and only switches to
     SPI on a rising edge of CSB1, so a dummy read comes first. One dummy read
     is not always enough, hence the retry loop (the gyroscope is unaffected). */
  for (i = 0u; i < BMI088_ACCEL_SWITCH_ATTEMPTS; i++)
  {
    id = 0u;
    (void)bmi088_accel_read(BMI088_ACCEL_CHIP_ID_REG, &id, 1u);   /* dummy */
    id = 0u;
    (void)bmi088_accel_read(BMI088_ACCEL_CHIP_ID_REG, &id, 1u);
    st->bmi088_accel_tries = (uint8_t)(i + 1u);
    st->bmi088_accel_chip_id = id;
    if (id == BMI088_ACCEL_CHIP_ID_VALUE)
    {
      st->bmi088_accel_found = 1u;
      break;
    }
  }

  /* BMI088 gyroscope */
  id = 0u;
  if (bmi088_gyro_read(BMI088_GYRO_CHIP_ID_REG, &id, 1u) == HAL_OK)
  {
    st->bmi088_gyro_chip_id = id;
    if (id == BMI088_GYRO_CHIP_ID_VALUE)
    {
      st->bmi088_gyro_found = 1u;
    }
  }

  /* LSM6DSV16X: WHO_AM_I is hard-wired to 0x70, so it is the cleanest
     "is there any chip on SPI2?" test. Retry a few times first. */
  for (i = 0u; i < LSM_WHO_AM_I_ATTEMPTS; i++)
  {
    id = 0u;
    (void)lsm_read(LSM_WHO_AM_I_REG, &id, 1u);
    st->lsm_who_am_i_tries = (uint8_t)(i + 1u);
    st->lsm_who_am_i = id;
    if (id == LSM_WHO_AM_I_VALUE)
    {
      st->lsm_found = 1u;
      break;
    }
  }

  /* Two probes that do not depend on the WHO_AM_I value:
       CTRL3 reset value is 0x44 (BDU = 1, IF_INC = 1);
       CTRL6 is written and read back.
     Reading 0x00 from both proves that nothing drives MISO on SPI2. */
  id = 0u;
  if (lsm_read(LSM_CTRL3_REG, &id, 1u) == HAL_OK)
  {
    st->lsm_ctrl3_readback = id;
  }
  id = 0u;
  if (lsm_read(LSM_CTRL1_REG, &id, 1u) == HAL_OK)
  {
    st->lsm_ctrl1_readback = id;
  }
  id = 0u;
  if (lsm_read(LSM_CTRL2_REG, &id, 1u) == HAL_OK)
  {
    st->lsm_ctrl2_readback = id;
  }
  id = 0u;
  if (lsm_read(LSM_CTRL4_REG, &id, 1u) == HAL_OK)
  {
    st->lsm_ctrl4_readback = id;
  }
  id = 0u;
  if (lsm_read(LSM_CTRL6_REG, &id, 1u) == HAL_OK)
  {
    st->lsm_ctrl6_readback = id;
  }
  id = 0u;
  if (lsm_read(LSM_CTRL7_REG, &id, 1u) == HAL_OK)
  {
    st->lsm_ctrl7_readback = id;
  }
  (void)lsm_read(LSM_CTRL8_REG, &st->lsm_ctrl8_readback, 1u);
  (void)lsm_read(LSM_CTRL9_REG, &st->lsm_ctrl9_readback, 1u);
  (void)bmi088_gyro_read(BMI088_GYRO_BANDWIDTH_REG, &st->bmi_gyro_bw_readback, 1u);
  (void)bmi088_accel_read(BMI088_ACCEL_CONF_REG, &st->bmi_accel_conf_readback, 1u);
  id = 0u;
  if (lsm_read(LSM_INT1_CTRL_REG, &id, 1u) == HAL_OK)
  {
    st->lsm_int1_ctrl_readback = id;
  }
  id = 0u;
  if (lsm_read(LSM_HAODR_CFG_REG, &id, 1u) == HAL_OK)
  {
    st->lsm_haodr_cfg_readback = id;
  }
}

uint8_t imu_read_bmi088_gyro_raw(gyro_raw_t *out)
{
  uint8_t buf[6];

  if (out == NULL)
  {
    return 0u;
  }
  if (bmi088_gyro_read(BMI088_GYRO_RATE_X_LSB, buf, 6u) != HAL_OK)
  {
    return 0u;
  }

  /* Reading the LSB locks the matching MSB, so the 6-byte burst is coherent. */
  out->x = (int16_t)((uint16_t)buf[0] | ((uint16_t)buf[1] << 8));
  out->y = (int16_t)((uint16_t)buf[2] | ((uint16_t)buf[3] << 8));
  out->z = (int16_t)((uint16_t)buf[4] | ((uint16_t)buf[5] << 8));
  return 1u;
}

uint8_t imu_read_bmi088_accel_raw(accel_raw_t *out)
{
  uint8_t buf[6];
  if (out == NULL) {
    return 0u;
  }
  if (bmi088_accel_read(BMI088_ACCEL_DATA_REG, buf, 6u) != HAL_OK) {
    return 0u;
  }
  out->x = (int16_t)((uint16_t)buf[0] | ((uint16_t)buf[1] << 8));
  out->y = (int16_t)((uint16_t)buf[2] | ((uint16_t)buf[3] << 8));
  out->z = (int16_t)((uint16_t)buf[4] | ((uint16_t)buf[5] << 8));
  return 1u;
}

uint8_t imu_read_lsm_gyro_raw(gyro_raw_t *out)
{
  uint8_t buf[6];

  if (out == NULL)
  {
    return 0u;
  }
  /* IF_INC defaults to 1, so the address auto-increments across the burst. */
  if (lsm_read(LSM_OUTX_L_G_REG, buf, 6u) != HAL_OK)
  {
    return 0u;
  }

  out->x = (int16_t)((uint16_t)buf[0] | ((uint16_t)buf[1] << 8));
  out->y = (int16_t)((uint16_t)buf[2] | ((uint16_t)buf[3] << 8));
  out->z = (int16_t)((uint16_t)buf[4] | ((uint16_t)buf[5] << 8));
  return 1u;
}

uint8_t imu_lsm_gyro_data_ready(void)
{
  uint8_t status = 0u;
  return (uint8_t)((lsm_read(LSM_STATUS_REG, &status, 1u) == HAL_OK) &&
                   ((status & 0x02u) != 0u));
}

uint8_t imu_read_lsm_accel_raw(accel_raw_t *out)
{
  uint8_t buf[6];
  if (out == NULL) {
    return 0u;
  }
  if (lsm_read(LSM_OUTX_L_A_REG, buf, 6u) != HAL_OK) {
    return 0u;
  }
  out->x = (int16_t)((uint16_t)buf[0] | ((uint16_t)buf[1] << 8));
  out->y = (int16_t)((uint16_t)buf[2] | ((uint16_t)buf[3] << 8));
  out->z = (int16_t)((uint16_t)buf[4] | ((uint16_t)buf[5] << 8));
  return 1u;
}

void imu_bmi088_to_mdps(const gyro_raw_t *raw, gyro_dps_t *out)
{
  if ((raw == NULL) || (out == NULL))
  {
    return;
  }
  const int64_t x = (int64_t)raw->x * 2000000;
  const int64_t y = (int64_t)raw->y * 2000000;
  const int64_t z = (int64_t)raw->z * 2000000;
  out->x_mdps = (int32_t)((x + (x >= 0 ? 16384 : -16384)) / 32768);
  out->y_mdps = (int32_t)((y + (y >= 0 ? 16384 : -16384)) / 32768);
  out->z_mdps = (int32_t)((z + (z >= 0 ? 16384 : -16384)) / 32768);
}

void imu_bmi088_to_g(const accel_raw_t *raw, accel_g_t *out)
{
  if ((raw == NULL) || (out == NULL)) {
    return;
  }
  out->x_g = (float)raw->x * (3.0f / 32768.0f);
  out->y_g = (float)raw->y * (3.0f / 32768.0f);
  out->z_g = (float)raw->z * (3.0f / 32768.0f);
}

void imu_lsm_to_mdps(const gyro_raw_t *raw, gyro_dps_t *out)
{
  if ((raw == NULL) || (out == NULL))
  {
    return;
  }
  out->x_mdps = (int32_t)raw->x * LSM_MDPS_PER_LSB;
  out->y_mdps = (int32_t)raw->y * LSM_MDPS_PER_LSB;
  out->z_mdps = (int32_t)raw->z * LSM_MDPS_PER_LSB;
}

void imu_lsm_to_g(const accel_raw_t *raw, accel_g_t *out)
{
  if ((raw == NULL) || (out == NULL)) {
    return;
  }
  out->x_g = (float)raw->x * 0.000061f;
  out->y_g = (float)raw->y * 0.000061f;
  out->z_g = (float)raw->z * 0.000061f;
}

