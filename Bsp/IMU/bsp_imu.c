#include "bsp_imu.h"

static volatile uint8_t bmi_gyro_ready;
static volatile uint8_t lsm_gyro_ready;
static volatile uint32_t bmi_drdy_count;
static volatile uint32_t lsm_drdy_count;
static volatile uint32_t sync_frame_count;
static volatile uint32_t last_bmi_drdy_tick;
static volatile uint32_t bmi_drdy_cycle;
static volatile uint32_t lsm_drdy_cycle;

uint8_t BSP_IMU_Init(void)
{
  bmi_gyro_ready = 0u;
  lsm_gyro_ready = 0u;
  bmi_drdy_count = 0u;
  lsm_drdy_count = 0u;
  sync_frame_count = 0u;
  last_bmi_drdy_tick = 0u;
  bmi_drdy_cycle = 0u;
  lsm_drdy_cycle = 0u;
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0u;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  imu_init();
  return 1u;
}

void BSP_IMU_ClearGyroSyncEvents(void)
{
  __disable_irq();
  bmi_gyro_ready = 0u;
  lsm_gyro_ready = 0u;
  bmi_drdy_count = 0u;
  lsm_drdy_count = 0u;
  sync_frame_count = 0u;
  last_bmi_drdy_tick = 0u;
  bmi_drdy_cycle = 0u;
  lsm_drdy_cycle = 0u;
  __enable_irq();
}

uint8_t BSP_IMU_TakeBmiGyroReady(uint32_t *cycle)
{
  uint8_t ready;
  __disable_irq();
  /* BMI088 is the 200 Hz frame clock. LSM is also configured for nominal
     200 Hz, but its independent oscillator still makes edge coincidence
     unsuitable as a hard blocking condition. */
  ready = bmi_gyro_ready;
  if (ready != 0u) {
    if (cycle != NULL) *cycle = bmi_drdy_cycle;
    bmi_gyro_ready = 0u;
    sync_frame_count++;
  }
  __enable_irq();
  return ready;
}

uint8_t BSP_IMU_TakeLsmGyroReady(uint32_t *cycle)
{
  uint8_t ready;
  __disable_irq();
  ready = lsm_gyro_ready;
  if ((ready != 0u) && (cycle != NULL)) *cycle = lsm_drdy_cycle;
  lsm_gyro_ready = 0u;
  __enable_irq();
  return ready;
}

uint8_t BSP_IMU_ReadBmiGyro(gyro_raw_t *raw)
{
  return imu_read_bmi088_gyro_raw(raw);
}

uint8_t BSP_IMU_ReadLsmGyro(gyro_raw_t *raw)
{
  return imu_read_lsm_gyro_raw(raw);
}

uint8_t BSP_IMU_LsmGyroDataReady(void)
{
  return imu_lsm_gyro_data_ready();
}

void BSP_IMU_ExtiCallback(uint16_t gpio_pin)
{
  if (gpio_pin == GPIO_PIN_4) {
    bmi_gyro_ready = 1u;
    bmi_drdy_count++;
    bmi_drdy_cycle = DWT->CYCCNT;
    last_bmi_drdy_tick = HAL_GetTick();
  } else if (gpio_pin == GPIO_PIN_2) {
    lsm_gyro_ready = 1u;
    lsm_drdy_count++;
    lsm_drdy_cycle = DWT->CYCCNT;
  }
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  BSP_IMU_ExtiCallback(GPIO_Pin);
}

void BSP_IMU_GetDrdyStats(uint32_t *bmi_count, uint32_t *lsm_count,
                          uint32_t *frame_count, uint32_t *last_bmi_tick)
{
  __disable_irq();
  if (bmi_count != NULL) *bmi_count = bmi_drdy_count;
  if (lsm_count != NULL) *lsm_count = lsm_drdy_count;
  if (frame_count != NULL) *frame_count = sync_frame_count;
  if (last_bmi_tick != NULL) *last_bmi_tick = last_bmi_drdy_tick;
  __enable_irq();
}

void BSP_IMU_ReadStatus(imu_status_t *status)
{
  imu_probe(status);
}

uint8_t BSP_IMU_ReadGyroscopes(gyro_raw_t *bmi, gyro_raw_t *lsm)
{
  uint8_t ok = 1u;
  if ((bmi == NULL) || (imu_read_bmi088_gyro_raw(bmi) == 0u)) ok = 0u;
  if ((lsm == NULL) || (imu_read_lsm_gyro_raw(lsm) == 0u)) ok = 0u;
  return ok;
}

uint8_t BSP_IMU_ReadAccelerometers(accel_raw_t *bmi, accel_raw_t *lsm)
{
  uint8_t ok = 1u;
  if ((bmi != NULL) && (imu_read_bmi088_accel_raw(bmi) == 0u)) ok = 0u;
  if ((lsm != NULL) && (imu_read_lsm_accel_raw(lsm) == 0u)) ok = 0u;
  if ((bmi == NULL) && (lsm == NULL)) ok = 0u;
  return ok;
}

void BSP_IMU_BmiGyroToDps(const gyro_raw_t *raw, gyro_dps_t *rate)
{
  imu_bmi088_to_mdps(raw, rate);
}

void BSP_IMU_LsmGyroToDps(const gyro_raw_t *raw, gyro_dps_t *rate)
{
  imu_lsm_to_mdps(raw, rate);
}

void BSP_IMU_BmiAccelToG(const accel_raw_t *raw, accel_g_t *accel)
{
  imu_bmi088_to_g(raw, accel);
}

void BSP_IMU_LsmAccelToG(const accel_raw_t *raw, accel_g_t *accel)
{
  imu_lsm_to_g(raw, accel);
}
