#include "gyro_app.h"
#include "att_output.h"
#include "attitude.h"
#include "bsp_imu.h"
#include "bsp_uart.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

#define GYRO_PI                3.14159265358979323846f
#define DEG_TO_RAD             (GYRO_PI / 180.0f)
#define RAD_TO_DEG             (180.0f / GYRO_PI)
#define GRAVITY_MPS2           9.80665f

#define SAMPLE_RATE_HZ         200.0f
#define SAMPLE_PERIOD_S        (1.0f / SAMPLE_RATE_HZ)
#define MAX_PERIOD_S           0.1f
#define PRINT_PERIOD_MS        10u

/* 移植自 H7 BMI088_Calibrate_Gyro：20 段均值取中位数标定陀螺静态零偏。
   200 Hz 下 20 × 25 = 500 帧（约 2.5 s），超时 15 s。 */
#define CALIB_BLOCKS           20u
#define CALIB_PER_BLOCK        25u
#define CALIB_TIMEOUT_MS       15000u

/* 灵敏度微调（与 H7 BMI088_GYRO_TRIM_* 一致，默认 1.0） */
#define BMI_GYRO_TRIM_X        1.0f
#define BMI_GYRO_TRIM_Y        1.0f
#define BMI_GYRO_TRIM_Z        1.0f
#define LSM_GYRO_TRIM_X        1.0f
#define LSM_GYRO_TRIM_Y        1.0f
#define LSM_GYRO_TRIM_Z        1.0f

/* 双 IMU 极简角速度融合参数（基于已通过各自 VQF ZARU 去偏的角速度） */
#define FUSE_BMI_WEIGHT        0.2f
#define FUSE_LSM_WEIGHT        0.8f
#define FUSE_MAX_DISAGREE_DPS  50.0f
#define FUSE_MAX_AGE_S         0.05f

typedef struct {
  Attitude_VQF vqf;
  Att_Output out;
  uint8_t is_lsm;
  uint8_t is_fused;
  uint8_t seeded;
  uint32_t previous_cycle;
  float gyro_trim[3];
  float gyro_offset[3];    /* 标定得到的静态零偏，rad/s（机体系） */
  uint8_t gyro_calibrated;
  uint32_t updates;

  /* 单传感器发布给融合通道的最新已去偏数据 */
  float pub_gyro_rad[3];
  float pub_accel_mps2[3];
  uint32_t pub_cycle;
  uint32_t pub_seq;
  uint8_t pub_valid;

  /* 融合通道专用状态 */
  uint32_t consumed_seq_bmi;
  uint32_t consumed_seq_lsm;
  float prev_fused_gyro_rad[3];
  uint8_t has_prev_fused;
  uint8_t fused_sources;
  uint8_t fused_diverged;
} ImuChannel;

static ImuChannel bmi;
static ImuChannel lsm;
static ImuChannel fused;
static uint32_t last_print_ms;

static float sample_period(ImuChannel *ch, uint32_t cycle, uint32_t hclk)
{
  int32_t delta;
  float period;
  if (ch->seeded == 0u) {
    ch->seeded = 1u;
    ch->previous_cycle = cycle;
    return SAMPLE_PERIOD_S;
  }
  delta = (int32_t)(cycle - ch->previous_cycle);
  if (delta <= 0) {
    return SAMPLE_PERIOD_S;
  }
  ch->previous_cycle = cycle;
  period = (float)(uint32_t)delta / (float)hclk;
  if ((period <= 0.0f) || (period > MAX_PERIOD_S)) {
    return SAMPLE_PERIOD_S;
  }
  return period;
}

static float max_axis_diff_dps(const float a_rad[3], const float b_rad[3])
{
  float worst = 0.0f;
  for (unsigned int i = 0u; i < 3u; i++) {
    float d = fabsf(a_rad[i] - b_rad[i]) * RAD_TO_DEG;
    if (d > worst) worst = d;
  }
  return worst;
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

static void channel_init(ImuChannel *ch, uint8_t is_lsm, uint8_t is_fused,
                         float trim_x, float trim_y, float trim_z)
{
  memset(ch, 0, sizeof(*ch));
  ch->is_lsm = is_lsm;
  ch->is_fused = is_fused;
  ch->gyro_trim[0] = trim_x;
  ch->gyro_trim[1] = trim_y;
  ch->gyro_trim[2] = trim_z;
  Att_Output_Init(&ch->out);
  Attitude_Init(&ch->vqf);
  if (is_fused != 0u) {
    /* 融合通道的输入已由各自单路的 VQF ZARU 扣过零偏，避免重复吸收 */
    ch->vqf.rest_bias_enable = 0u;
  }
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

static uint8_t channel_step(ImuChannel *ch, uint32_t cycle, uint32_t hclk)
{
  float gyro_rad[3];
  float accel_mps2[3];
  float vqf_bias[3];
  float roll_rad = 0.0f;
  float pitch_rad = 0.0f;
  float yaw_rad = 0.0f;
  float dt;
  uint8_t rest;

  if (ch->gyro_calibrated == 0u) {
    return 0u;
  }
  if (read_imu_si(ch, 1u, gyro_rad, accel_mps2) == 0u) {
    return 0u;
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

  /* 发布已扣除静态零偏 + VQF ZARU 零偏的角速度与加速度给融合通道 */
  Attitude_Get_Bias(&ch->vqf, vqf_bias);
  for (unsigned int i = 0u; i < 3u; i++) {
    ch->pub_gyro_rad[i] = gyro_rad[i] - vqf_bias[i];
    ch->pub_accel_mps2[i] = accel_mps2[i];
  }
  ch->pub_cycle = cycle;
  ch->pub_seq++;
  ch->pub_valid = 1u;
  ch->updates++;
  return 1u;
}

/* 极简双 IMU 角速度/加速度融合 + 纯 H7 VQF 解算。
   两路一致时按 0.2 BMI + 0.8 LSM 加权；若差值超过 FUSE_MAX_DISAGREE_DPS
   （如单路 SPI 毛刺），自动切换至与上一帧轨迹更接近的健康传感器。 */
static void fused_step(ImuChannel *f, const ImuChannel *a, const ImuChannel *b,
                       uint32_t cycle, uint32_t hclk)
{
  float gyro_rad[3];
  float accel_mps2[3];
  float roll_rad = 0.0f;
  float pitch_rad = 0.0f;
  float yaw_rad = 0.0f;
  float dt;
  uint8_t a_new, b_new, a_ok, b_ok, rest;
  uint32_t max_age_cycles;

  a_new = (uint8_t)(a->pub_seq != f->consumed_seq_bmi);
  b_new = (uint8_t)(b->pub_seq != f->consumed_seq_lsm);
  if ((a_new == 0u) && (b_new == 0u)) {
    return;
  }

  max_age_cycles = (uint32_t)(FUSE_MAX_AGE_S * (float)hclk);
  a_ok = (uint8_t)((a->pub_valid != 0u) &&
                   ((uint32_t)(cycle - a->pub_cycle) <= max_age_cycles));
  b_ok = (uint8_t)((b->pub_valid != 0u) &&
                   ((uint32_t)(cycle - b->pub_cycle) <= max_age_cycles));

  f->fused_diverged = 0u;

  if ((a_ok != 0u) && (b_ok != 0u)) {
    const float disagree = max_axis_diff_dps(a->pub_gyro_rad, b->pub_gyro_rad);
    if (disagree <= FUSE_MAX_DISAGREE_DPS) {
      for (unsigned int i = 0u; i < 3u; i++) {
        gyro_rad[i] = FUSE_BMI_WEIGHT * a->pub_gyro_rad[i] +
                      FUSE_LSM_WEIGHT * b->pub_gyro_rad[i];
        accel_mps2[i] = FUSE_BMI_WEIGHT * a->pub_accel_mps2[i] +
                        FUSE_LSM_WEIGHT * b->pub_accel_mps2[i];
      }
      f->fused_sources = 2u;
      rest = (uint8_t)((Attitude_Get_Rest_Detected(&a->vqf) != 0u) &&
                       (Attitude_Get_Rest_Detected(&b->vqf) != 0u));
    } else {
      const ImuChannel *chosen = a;
      if (f->has_prev_fused != 0u) {
        const float da = max_axis_diff_dps(a->pub_gyro_rad, f->prev_fused_gyro_rad);
        const float db = max_axis_diff_dps(b->pub_gyro_rad, f->prev_fused_gyro_rad);
        chosen = (da <= db) ? a : b;
      }
      memcpy(gyro_rad, chosen->pub_gyro_rad, sizeof(gyro_rad));
      memcpy(accel_mps2, chosen->pub_accel_mps2, sizeof(accel_mps2));
      f->fused_sources = 1u;
      f->fused_diverged = 1u;
      rest = Attitude_Get_Rest_Detected(&chosen->vqf);
    }
  } else if (a_ok != 0u) {
    memcpy(gyro_rad, a->pub_gyro_rad, sizeof(gyro_rad));
    memcpy(accel_mps2, a->pub_accel_mps2, sizeof(accel_mps2));
    f->fused_sources = 1u;
    rest = Attitude_Get_Rest_Detected(&a->vqf);
  } else if (b_ok != 0u) {
    memcpy(gyro_rad, b->pub_gyro_rad, sizeof(gyro_rad));
    memcpy(accel_mps2, b->pub_accel_mps2, sizeof(accel_mps2));
    f->fused_sources = 1u;
    rest = Attitude_Get_Rest_Detected(&b->vqf);
  } else {
    f->fused_sources = 0u;
    return;
  }

  f->consumed_seq_bmi = a->pub_seq;
  f->consumed_seq_lsm = b->pub_seq;
  memcpy(f->prev_fused_gyro_rad, gyro_rad, sizeof(gyro_rad));
  f->has_prev_fused = 1u;

  dt = sample_period(f, cycle, hclk);
  Attitude_Update(&f->vqf, gyro_rad, accel_mps2, dt);
  Attitude_Get_Euler(&f->vqf, &roll_rad, &pitch_rad, &yaw_rad);
  Att_Output_Update(&f->out,
                    roll_rad * RAD_TO_DEG,
                    pitch_rad * RAD_TO_DEG,
                    yaw_rad * RAD_TO_DEG,
                    rest, dt);
  f->updates++;
}

void GyroApp_GetFusedEuler(float *roll, float *pitch, float *yaw)
{
  if (roll != NULL) *roll = fused.out.roll_deg;
  if (pitch != NULL) *pitch = fused.out.pitch_deg;
  if (yaw != NULL) *yaw = fused.out.yaw_deg;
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

double GyroApp_GetFusedContinuousYaw(void)
{
  return (double)fused.out.yaw_total_deg;
}

double GyroApp_GetBmiContinuousYaw(void)
{
  return (double)bmi.out.yaw_total_deg;
}

double GyroApp_GetLsmContinuousYaw(void)
{
  return (double)lsm.out.yaw_total_deg;
}

uint8_t GyroApp_GetFusedSources(void)
{
  return fused.fused_sources;
}

uint8_t GyroApp_IsCalibrated(void)
{
  return (uint8_t)((bmi.gyro_calibrated != 0u) && (lsm.gyro_calibrated != 0u));
}

uint8_t GyroApp_IsZeroReady(void)
{
  return fused.out.zero_ready;
}

void GyroApp_Init(void)
{
  imu_status_t status = {0};
  gyro_raw_t discard_gyro;
  accel_raw_t discard_accel;

  BSP_UART_Init();
  BSP_IMU_Init();
  BSP_IMU_ReadStatus(&status);

  channel_init(&bmi, 0u, 0u, BMI_GYRO_TRIM_X, BMI_GYRO_TRIM_Y, BMI_GYRO_TRIM_Z);
  channel_init(&lsm, 1u, 0u, LSM_GYRO_TRIM_X, LSM_GYRO_TRIM_Y, LSM_GYRO_TRIM_Z);
  channel_init(&fused, 0u, 1u, 1.0f, 1.0f, 1.0f);

  printf("\r\n=== Pure H7 VQF Attitude + Dual-IMU Fused ===\r\n");
  printf("ID BMI_G=0x%02X BMI_A=0x%02X LSM=0x%02X\r\n",
         status.bmi088_gyro_chip_id, status.bmi088_accel_chip_id,
         status.lsm_who_am_i);

  (void)BSP_IMU_ReadLsmGyro(&discard_gyro);
  (void)BSP_IMU_ReadAccelerometers(NULL, &discard_accel);
  BSP_IMU_ClearGyroSyncEvents();

  (void)calibrate_channel_median(&bmi);
  (void)calibrate_channel_median(&lsm);
  fused.gyro_calibrated = (uint8_t)((bmi.gyro_calibrated != 0u) || (lsm.gyro_calibrated != 0u));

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
#define FRAME_CH_FUSED             0u
#define FRAME_CH_BMI               1u
#define FRAME_CH_LSM               2u
#define FRAME_STATUS_READY         0x01u
#define FRAME_STATUS_REJECTED      0x02u
#define FRAME_STATUS_SOURCES_SHIFT 2u
#define FRAME_STATUS_SOURCES_MASK  0x0Cu
#define FRAME_STATUS_DIVERGED      0x10u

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
  if (ch->is_fused != 0u) {
    status |= (uint8_t)((ch->fused_sources << FRAME_STATUS_SOURCES_SHIFT) &
                        FRAME_STATUS_SOURCES_MASK);
    if (ch->fused_diverged != 0u) {
      status |= FRAME_STATUS_DIVERGED;
    }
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
  uint32_t fused_cycle = 0u;
  uint32_t hclk;
  uint32_t now_ms;
  uint8_t fused_pending = 0u;
  uint8_t frame_tx[FRAME_LENGTH * 3u];

  hclk = HAL_RCC_GetHCLKFreq();

  if (BSP_IMU_TakeBmiGyroReady(&cycle) != 0u) {
    if (channel_step(&bmi, cycle, hclk) != 0u) {
      if ((fused_pending == 0u) || ((int32_t)(cycle - fused_cycle) > 0)) {
        fused_cycle = cycle;
      }
      fused_pending = 1u;
    }
  }
  if (BSP_IMU_TakeLsmGyroReady(&cycle) != 0u) {
    if (channel_step(&lsm, cycle, hclk) != 0u) {
      if ((fused_pending == 0u) || ((int32_t)(cycle - fused_cycle) > 0)) {
        fused_cycle = cycle;
      }
      fused_pending = 1u;
    }
  }

  if (fused_pending != 0u) {
    fused_step(&fused, &bmi, &lsm, fused_cycle, hclk);
  }

  now_ms = HAL_GetTick();
  if ((now_ms - last_print_ms) < PRINT_PERIOD_MS) {
    return;
  }
  last_print_ms = now_ms;

  frame_build(&frame_tx[0u], FRAME_CH_FUSED, &fused);
  frame_build(&frame_tx[FRAME_LENGTH], FRAME_CH_BMI, &bmi);
  frame_build(&frame_tx[FRAME_LENGTH * 2u], FRAME_CH_LSM, &lsm);
  (void)BSP_UART_SendAsync((const char *)frame_tx,
                           (uint16_t)sizeof(frame_tx));
}
