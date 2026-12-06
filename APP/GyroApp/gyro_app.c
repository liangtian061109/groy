#include "gyro_app.h"
#include "att_output.h"
#include "attitude.h"
#include "bsp_imu.h"
#include "bsp_uart.h"
#include <stdio.h>
#include <string.h>

#define GYRO_PI             3.14159265358979323846f
#define DEG_TO_RAD          (GYRO_PI / 180.0f)
#define RAD_TO_DEG          (180.0f / GYRO_PI)
#define GRAVITY_MPS2        9.80665f

#define SAMPLE_RATE_HZ      200.0f
#define SAMPLE_PERIOD_S     (1.0f / SAMPLE_RATE_HZ)
#define MAX_PERIOD_S        0.1f
#define PRINT_PERIOD_MS     10u

/* 移植自 H7 BMI088_Calibrate_Gyro：20 段均值取中位数标定陀螺静态零偏。
   200 Hz 下 20 × 25 = 500 帧（约 2.5 s），超时 15 s。 */
#define CALIB_BLOCKS        20u
#define CALIB_PER_BLOCK     25u
#define CALIB_TIMEOUT_MS    15000u

/* 灵敏度微调（与 H7 BMI088_GYRO_TRIM_* 一致，默认 1.0） */
#define BMI_GYRO_TRIM_X     1.0f
#define BMI_GYRO_TRIM_Y     1.0f
#define BMI_GYRO_TRIM_Z     1.0f
#define LSM_GYRO_TRIM_X     1.0f
#define LSM_GYRO_TRIM_Y     1.0f
#define LSM_GYRO_TRIM_Z     1.0f

typedef struct {
  Attitude_VQF vqf;
  Att_Output out;
  uint8_t is_lsm;
  uint8_t seeded;
  uint32_t previous_cycle;
  float gyro_trim[3];
  float gyro_offset[3];   /* 标定得到的静态零偏，rad/s（机体系） */
  uint8_t gyro_calibrated;
  uint32_t updates;
} ImuChannel;

static ImuChannel bmi;
static ImuChannel lsm;
static uint32_t last_print_ms;

static float sample_period(ImuChannel *ch, uint32_t cycle, uint32_t hclk)
{
  float period;
  if (ch->seeded == 0u) {
    ch->seeded = 1u;
    ch->previous_cycle = cycle;
    return SAMPLE_PERIOD_S;
  }
  period = (float)(uint32_t)(cycle - ch->previous_cycle) / (float)hclk;
  ch->previous_cycle = cycle;
  if ((period <= 0.0f) || (period > MAX_PERIOD_S)) {
    return SAMPLE_PERIOD_S;
  }
  return period;
}

/* 读取一帧原始 IMU 数据并换算为 H7 VQF 所需的 SI 单位（rad/s, m/s^2），
   LSM6DSV16X 按板载安装方向重映射 (-Y, +X, +Z) 到与 BMI088 一致的机体系。 */
static uint8_t read_imu_si(const ImuChannel *ch, uint8_t subtract_offset,
                           float gyro_rad[3], float accel_mps2[3])
{
  gyro_raw_t gyro_raw;
  accel_raw_t accel_raw;
  gyro_dps_t rate;
  accel_g_t acc;
  float gx, gy, gz;
  float ax, ay, az;

  if (ch->is_lsm != 0u) {
    if (BSP_IMU_LsmGyroDataReady() == 0u) return 0u;
    if (BSP_IMU_ReadLsmGyro(&gyro_raw) == 0u) return 0u;
    if (BSP_IMU_ReadAccelerometers(NULL, &accel_raw) == 0u) return 0u;
    BSP_IMU_LsmGyroToDps(&gyro_raw, &rate);
    BSP_IMU_LsmAccelToG(&accel_raw, &acc);
    gx = -(rate.y_mdps * 0.001f);
    gy =  (rate.x_mdps * 0.001f);
    gz =  (rate.z_mdps * 0.001f);
    ax = -acc.y_g;
    ay =  acc.x_g;
    az =  acc.z_g;
  } else {
    if (BSP_IMU_ReadBmiGyro(&gyro_raw) == 0u) return 0u;
    if (BSP_IMU_ReadAccelerometers(&accel_raw, NULL) == 0u) return 0u;
    BSP_IMU_BmiGyroToDps(&gyro_raw, &rate);
    BSP_IMU_BmiAccelToG(&accel_raw, &acc);
    gx = rate.x_mdps * 0.001f;
    gy = rate.y_mdps * 0.001f;
    gz = rate.z_mdps * 0.001f;
    ax = acc.x_g;
    ay = acc.y_g;
    az = acc.z_g;
  }

  gyro_rad[0] = gx * ch->gyro_trim[0] * DEG_TO_RAD;
  gyro_rad[1] = gy * ch->gyro_trim[1] * DEG_TO_RAD;
  gyro_rad[2] = gz * ch->gyro_trim[2] * DEG_TO_RAD;
  if (subtract_offset != 0u) {
    gyro_rad[0] -= ch->gyro_offset[0];
    gyro_rad[1] -= ch->gyro_offset[1];
    gyro_rad[2] -= ch->gyro_offset[2];
  }

  accel_mps2[0] = ax * GRAVITY_MPS2;
  accel_mps2[1] = ay * GRAVITY_MPS2;
  accel_mps2[2] = az * GRAVITY_MPS2;
  return 1u;
}

static void channel_init(ImuChannel *ch, uint8_t is_lsm,
                         float trim_x, float trim_y, float trim_z)
{
  memset(ch, 0, sizeof(*ch));
  ch->is_lsm = is_lsm;
  ch->gyro_trim[0] = trim_x;
  ch->gyro_trim[1] = trim_y;
  ch->gyro_trim[2] = trim_z;
  Att_Output_Init(&ch->out);
  Attitude_Init(&ch->vqf);
}

/* 移植自 H7 BMI088_Calibrate_Gyro：20 段均值中位数标定。 */
static uint8_t calibrate_channel_median(ImuChannel *ch)
{
  float block_mean[CALIB_BLOCKS][3];
  uint32_t start_ms = HAL_GetTick();
  uint32_t cycle;

  ch->gyro_calibrated = 0u;
  ch->gyro_offset[0] = 0.0f;
  ch->gyro_offset[1] = 0.0f;
  ch->gyro_offset[2] = 0.0f;

  for (uint32_t b = 0u; b < CALIB_BLOCKS; b++) {
    float sum[3] = {0.0f, 0.0f, 0.0f};
    uint32_t count = 0u;

    while (count < CALIB_PER_BLOCK) {
      float gyro_rad[3];
      float accel_mps2[3];
      uint8_t ready;

      if ((HAL_GetTick() - start_ms) >= CALIB_TIMEOUT_MS) {
        return 0u;
      }

      ready = (ch->is_lsm != 0u) ? BSP_IMU_TakeLsmGyroReady(&cycle)
                                 : BSP_IMU_TakeBmiGyroReady(&cycle);
      if (ready == 0u) {
        continue;
      }
      if (read_imu_si(ch, 0u, gyro_rad, accel_mps2) == 0u) {
        continue;
      }
      sum[0] += gyro_rad[0];
      sum[1] += gyro_rad[1];
      sum[2] += gyro_rad[2];
      count++;
    }

    const float inv = 1.0f / (float)CALIB_PER_BLOCK;
    block_mean[b][0] = sum[0] * inv;
    block_mean[b][1] = sum[1] * inv;
    block_mean[b][2] = sum[2] * inv;
  }

  for (uint8_t k = 0u; k < 3u; k++) {
    float v[CALIB_BLOCKS];
    for (uint32_t b = 0u; b < CALIB_BLOCKS; b++) {
      v[b] = block_mean[b][k];
    }
    for (uint32_t a = 1u; a < CALIB_BLOCKS; a++) {
      const float key = v[a];
      int32_t j = (int32_t)a - 1;
      while ((j >= 0) && (v[j] > key)) {
        v[j + 1] = v[j];
        j--;
      }
      v[j + 1] = key;
    }
    ch->gyro_offset[k] = 0.5f * (v[CALIB_BLOCKS / 2u - 1u] + v[CALIB_BLOCKS / 2u]);
  }

  ch->gyro_calibrated = 1u;
  return 1u;
}

static void channel_step(ImuChannel *ch, uint32_t cycle, uint32_t hclk)
{
  float gyro_rad[3];
  float accel_mps2[3];
  float roll_rad = 0.0f;
  float pitch_rad = 0.0f;
  float yaw_rad = 0.0f;
  float dt;
  uint8_t rest;

  if (ch->gyro_calibrated == 0u) {
    return;
  }
  if (read_imu_si(ch, 1u, gyro_rad, accel_mps2) == 0u) {
    return;
  }

  dt = sample_period(ch, cycle, hclk);
  Attitude_Update(&ch->vqf, gyro_rad, accel_mps2, dt);
  Attitude_Get_Euler(&ch->vqf, &roll_rad, &pitch_rad, &yaw_rad);
  rest = Attitude_Get_Rest_Detected(&ch->vqf);

  Att_Output_Update(&ch->out,
                    roll_rad * RAD_TO_DEG,
                    pitch_rad * RAD_TO_DEG,
                    yaw_rad * RAD_TO_DEG,
                    rest, dt);
  ch->updates++;
}

void GyroApp_GetBmiEuler(float *roll, float *pitch, float *yaw)
{
  if (roll != NULL) *roll = bmi.out.roll_deg;
  if (pitch != NULL) *pitch = bmi.out.pitch_deg;
  if (yaw != NULL) *yaw = bmi.out.yaw_deg;
}

void GyroApp_GetLsmEuler(float *roll, float *pitch, float *yaw)
{
  if (roll != NULL) *roll = lsm.out.roll_deg;
  if (pitch != NULL) *pitch = lsm.out.pitch_deg;
  if (yaw != NULL) *yaw = lsm.out.yaw_deg;
}

double GyroApp_GetBmiContinuousYaw(void)
{
  return (double)bmi.out.yaw_total_deg;
}

double GyroApp_GetLsmContinuousYaw(void)
{
  return (double)lsm.out.yaw_total_deg;
}

uint8_t GyroApp_IsCalibrated(void)
{
  return (uint8_t)((bmi.gyro_calibrated != 0u) && (lsm.gyro_calibrated != 0u));
}

uint8_t GyroApp_IsZeroReady(void)
{
  return bmi.out.zero_ready;
}

void GyroApp_Init(void)
{
  imu_status_t status = {0};
  gyro_raw_t discard_gyro;
  accel_raw_t discard_accel;

  BSP_UART_Init();
  BSP_IMU_Init();
  BSP_IMU_ReadStatus(&status);

  channel_init(&bmi, 0u, BMI_GYRO_TRIM_X, BMI_GYRO_TRIM_Y, BMI_GYRO_TRIM_Z);
  channel_init(&lsm, 1u, LSM_GYRO_TRIM_X, LSM_GYRO_TRIM_Y, LSM_GYRO_TRIM_Z);

  printf("\r\n=== Pure H7 VQF Attitude (BMI088 / LSM6DSV16X) ===\r\n");
  printf("ID BMI_G=0x%02X BMI_A=0x%02X LSM=0x%02X\r\n",
         status.bmi088_gyro_chip_id, status.bmi088_accel_chip_id,
         status.lsm_who_am_i);

  (void)BSP_IMU_ReadLsmGyro(&discard_gyro);
  (void)BSP_IMU_ReadAccelerometers(NULL, &discard_accel);
  BSP_IMU_ClearGyroSyncEvents();

  (void)calibrate_channel_median(&bmi);
  (void)calibrate_channel_median(&lsm);

  printf("CAL BMI=%s offset_mdps=%ld,%ld,%ld\r\n",
         bmi.gyro_calibrated != 0u ? "OK" : "FAIL",
         (long)(bmi.gyro_offset[0] * RAD_TO_DEG * 1000.0f),
         (long)(bmi.gyro_offset[1] * RAD_TO_DEG * 1000.0f),
         (long)(bmi.gyro_offset[2] * RAD_TO_DEG * 1000.0f));
  printf("CAL LSM=%s offset_mdps=%ld,%ld,%ld\r\n",
         lsm.gyro_calibrated != 0u ? "OK" : "FAIL",
         (long)(lsm.gyro_offset[0] * RAD_TO_DEG * 1000.0f),
         (long)(lsm.gyro_offset[1] * RAD_TO_DEG * 1000.0f),
         (long)(lsm.gyro_offset[2] * RAD_TO_DEG * 1000.0f));

  BSP_IMU_ClearGyroSyncEvents();
  last_print_ms = HAL_GetTick();
}

#define FRAME_HEADER_0             0x5Au
#define FRAME_HEADER_1             0xA5u
#define FRAME_TAIL_0               0x0Du
#define FRAME_TAIL_1               0x0Au
#define FRAME_LENGTH               23u
#define FRAME_CH_PRIMARY           0u
#define FRAME_CH_BMI               1u
#define FRAME_CH_LSM               2u
#define FRAME_STATUS_READY         0x01u
#define FRAME_STATUS_REJECTED      0x02u

static void frame_put_float(uint8_t *out, float value)
{
  union { float f; uint8_t b[4]; } u;
  u.f = value;
  out[0] = u.b[0];
  out[1] = u.b[1];
  out[2] = u.b[2];
  out[3] = u.b[3];
}

static void frame_build(uint8_t *out, uint8_t channel_id, const ImuChannel *ch)
{
  uint32_t sum = 0u;
  uint8_t status = 0u;

  if ((ch->gyro_calibrated != 0u) && (ch->out.zero_ready != 0u)) {
    status |= FRAME_STATUS_READY;
  }
  if (ch->vqf.rejected_count != 0u) {
    status |= FRAME_STATUS_REJECTED;
  }

  out[0] = FRAME_HEADER_0;
  out[1] = FRAME_HEADER_1;
  out[2] = channel_id;
  frame_put_float(&out[3], ch->out.roll_deg);
  frame_put_float(&out[7], ch->out.pitch_deg);
  frame_put_float(&out[11], ch->out.yaw_deg);
  frame_put_float(&out[15], ch->out.yaw_total_deg);
  out[19] = status;

  for (unsigned int i = 0u; i < 20u; i++) {
    sum += out[i];
  }
  out[20] = (uint8_t)(sum & 0xFFu);
  out[21] = FRAME_TAIL_0;
  out[22] = FRAME_TAIL_1;
}

void GyroApp_Run(void)
{
  uint32_t cycle;
  uint32_t hclk;
  uint32_t now_ms;
  uint8_t frame_tx[FRAME_LENGTH * 3u];

  hclk = HAL_RCC_GetHCLKFreq();

  if (BSP_IMU_TakeBmiGyroReady(&cycle) != 0u) {
    channel_step(&bmi, cycle, hclk);
  }
  if (BSP_IMU_TakeLsmGyroReady(&cycle) != 0u) {
    channel_step(&lsm, cycle, hclk);
  }

  now_ms = HAL_GetTick();
  if ((now_ms - last_print_ms) < PRINT_PERIOD_MS) {
    return;
  }
  last_print_ms = now_ms;

  frame_build(&frame_tx[0u], FRAME_CH_PRIMARY, &bmi);
  frame_build(&frame_tx[FRAME_LENGTH], FRAME_CH_BMI, &bmi);
  frame_build(&frame_tx[FRAME_LENGTH * 2u], FRAME_CH_LSM, &lsm);
  (void)BSP_UART_SendAsync((const char *)frame_tx,
                           (uint16_t)sizeof(frame_tx));
}
