#include "gyro_app.h"
#include "attitude.h"
#include "bsp_imu.h"
#include "bsp_uart.h"
#include <math.h>
#include <stdio.h>

#define GYRO_PI             3.14159265358979323846f
#define DEG_TO_RAD          (GYRO_PI / 180.0f)
#define RAD_TO_DEG          (180.0f / GYRO_PI)
#define GRAVITY_MPS2        9.80665f

#define SAMPLE_RATE_HZ      200.0f
#define SAMPLE_PERIOD_S     (1.0f / SAMPLE_RATE_HZ)
/* This output filter only smooths published angles. The separate input gyro
   filter below smooths the rates used by VQF. */
#define OUTPUT_LPF_HZ       8.0f
/* The sensors already use about 23/27 Hz hardware LPF. This conservative
   20 Hz software pole removes residual high-frequency noise before VQF
   integration while keeping the added delay near 6 ms at 200 Hz. */
#define GYRO_INPUT_LPF_HZ   20.0f
/* Additional accelerometer smoothing after board-frame calibration. First
   sample seeds the XYZ state directly, preserving gravity at startup.
   The sensors already use 10 Hz hardware LPF; this software pole adds about
   14 ms of low-frequency delay at 200 Hz and reduces residual vibration. */
#define ACCEL_INPUT_LPF_HZ  10.0f
/* Output rate only. Three 23-byte frames per tick is 6900 B/s at 100 Hz,
   about 60% of the 11520 B/s available at 115200 8N1, and 6 ms of each 10 ms
   tick. At 200 Hz it would be 13800 B/s and overrun. VQF still integrates
   every 200 Hz sample, so throttling this does not cost solution accuracy. */
#define PRINT_PERIOD_MS     10u
/* Upper bound for a measured interval, so a missed loop cannot hand the
   integrator an absurd step. Timestamps only; no sensor data is discarded. */
#define MAX_PERIOD_S        0.1f

/* Static gyroscope offset calibration. The board must be still and level
   throughout: settle first so the sensors and the mounting have stopped
   ringing, then average a window of samples. */
#define CAL_SETTLE_MS       30000u
#define CAL_SAMPLES         12000u /* 60 s at 200 Hz */
#define CAL_TIMEOUT_MS      180000u
#define CAL_MAX_RATE_DPS    5.0f

/* Corrupted gyroscope frame rejection thresholds. */
#define MAX_STEP_DPS        600.0f
#define MAX_CROSS_DPS       400.0f
#define CROSS_MAX_AGE_S     0.05f

/* Disagreement above which the two gyros must NOT be averaged. */
#define FUSE_MAX_DISAGREE_DPS      50.0f

/* Base fusion weights. The LSM channel has lower measured white noise on this
   board, so it gets the larger nominal share. All weights are normalised
   before use. */
#define FUSE_BMI_BASE_WEIGHT       0.2f
#define FUSE_LSM_BASE_WEIGHT       0.8f
#define FUSE_INNOVATION_SCALE_DPS  5.0f
#define FUSE_MIN_WEIGHT            0.05f

/* Representable full scale of each channel. */
#define BMI_GYRO_RANGE_DPS  2000.0f
#define LSM_GYRO_RANGE_DPS  (32768.0f * 0.070f) /* 2293.76 dps */

/* Per-channel gyroscope Z-axis scale factor (1.0f until measured). */
#define BMI_GYRO_Z_SCALE    1.0f
#define LSM_GYRO_Z_SCALE    1.0f

/* Level and still, NWU convention: +1 g on Z. */
#define GRAVITY_G           1.0f
#define CAL_MAX_ACCEL_DEV_G 0.05f

typedef struct {
  float v[3];
} Vec3;

typedef struct {
  float roll;
  float pitch;
  float yaw;
} EulerDeg;

static const Vec3 VEC3_ZERO = {{0.0f, 0.0f, 0.0f}};
static const Vec3 ACCEL_SENSITIVITY = {{1.0f, 1.0f, 1.0f}};

static Vec3 vec3_add(const Vec3 a, const Vec3 b)
{
  return (Vec3){{a.v[0] + b.v[0], a.v[1] + b.v[1], a.v[2] + b.v[2]}};
}

static Vec3 vec3_sub(const Vec3 a, const Vec3 b)
{
  return (Vec3){{a.v[0] - b.v[0], a.v[1] - b.v[1], a.v[2] - b.v[2]}};
}

static Vec3 vec3_scale(const Vec3 a, const float s)
{
  return (Vec3){{a.v[0] * s, a.v[1] * s, a.v[2] * s}};
}

static float vec3_norm(const Vec3 a)
{
  return sqrtf(a.v[0] * a.v[0] + a.v[1] * a.v[1] + a.v[2] * a.v[2]);
}

static float clamp_unit(const float x)
{
  if (x > 1.0f) return 1.0f;
  if (x < -1.0f) return -1.0f;
  return x;
}

/* Remap sensor axes into the BMI board frame (NWU).
   BMI088 is already aligned (+X, +Y, +Z).
   LSM6DSV16X is rotated +90 deg about Z: x' = -y, y' = +x, z' = +z. */
static Vec3 remap_to_board(const Vec3 in, const uint8_t is_lsm)
{
  if (is_lsm != 0u) {
    return (Vec3){{-in.v[1], in.v[0], in.v[2]}};
  }
  return in;
}

static Vec3 apply_model(const Vec3 in, const Vec3 sensitivity, const Vec3 offset)
{
  return (Vec3){{
      sensitivity.v[0] * (in.v[0] - offset.v[0]),
      sensitivity.v[1] * (in.v[1] - offset.v[1]),
      sensitivity.v[2] * (in.v[2] - offset.v[2]),
  }};
}

typedef struct {
  Attitude_VQF vqf;
  EulerDeg euler;
  EulerDeg filtered_euler;
  uint8_t output_filter_seeded;
  uint8_t lsm;
  float gyro_range_dps;
  uint32_t previous_cycle;
  uint32_t updates;
  uint32_t dt_us;
  uint8_t seeded;
  /* Static offset calibration state. */
  Vec3 cal_sum;
  Vec3 accel_cal_sum;
  uint32_t cal_samples;
  uint32_t cal_moved;
  Vec3 offset;        /* measured gyro offset, board frame, dps */
  Vec3 accel_offset;  /* measured accel offset, board frame, g */
  Vec3 sensitivity;   /* per-channel gyro scale, see BMI/LSM_GYRO_Z_SCALE */
  /* Unwrapped yaw for multi-turn testing. */
  double continuous_yaw;
  float previous_yaw;
  uint8_t yaw_unwrap_seeded;
  /* Consecutive rejections. */
  uint32_t reject_streak;
  uint32_t reject_streak_max;
  /* Latest accepted sample, published for the fused channel. Held in board
     frame and already bias-corrected (static offset + VQF ZARU). */
  Vec3 pub_rate;
  Vec3 pub_accel;
  uint32_t pub_cycle;
  uint32_t pub_seq;
  uint8_t pub_have;
  uint32_t consumed_seq_a;
  uint32_t consumed_seq_b;
  uint8_t is_fused;
  uint8_t fused_sources;
  uint32_t fused_stale;
  /* Divergence handling. */
  uint8_t fused_diverged;
  uint32_t fused_diverge_count;
  float fused_disagree_dps;
  float fused_last_disagree_dps;
  uint8_t calibrated;
  /* Diagnostics. */
  uint32_t overrange_events;
  uint8_t prev_overrange;
  float peak_rate_dps;
  /* Corrupted-frame rejection & input LPF state. */
  Vec3 previous_rate;
  Vec3 previous_raw_rate;
  uint32_t previous_cycle_at;
  Vec3 gyro_lpf_rate;
  uint8_t gyro_lpf_seeded;
  Vec3 accel_lpf;
  uint8_t accel_lpf_seeded;
  uint8_t have_previous;
  uint32_t rejected_step;
  uint32_t rejected_cross;
  uint32_t cross_stale;
} Channel;

static Channel bmi, lsm;
static Channel fused;
static uint32_t last_print_ms;

/* newlib-nano is linked without -u _printf_float, so %f is unavailable. */
static void fixed2(char *out, size_t size, float value)
{
  int32_t centi = (int32_t)(value * 100.0f);
  uint8_t negative = (uint8_t)(centi < 0);
  if (negative != 0u) centi = -centi;
  (void)snprintf(out, size, "%s%ld.%02ld", negative != 0u ? "-" : "",
                 (long)(centi / 100), (long)(centi % 100));
}

static float sample_period(Channel *channel, uint32_t cycle, uint32_t hclk)
{
  float period;
  if (channel->seeded == 0u) {
    channel->seeded = 1u;
    channel->previous_cycle = cycle;
    return SAMPLE_PERIOD_S;
  }
  period = (float)(uint32_t)(cycle - channel->previous_cycle) / (float)hclk;
  channel->previous_cycle = cycle;
  if ((period <= 0.0f) || (period > MAX_PERIOD_S)) return SAMPLE_PERIOD_S;
  return period;
}

static void channel_init(Channel *channel, uint8_t lsm_flag,
                         const float gyroscope_range_dps,
                         const Vec3 gyroscope_sensitivity)
{
  Attitude_Init(&channel->vqf);
  channel->euler = (EulerDeg){0.0f, 0.0f, 0.0f};
  channel->filtered_euler = (EulerDeg){0.0f, 0.0f, 0.0f};
  channel->output_filter_seeded = 0u;
  channel->lsm = lsm_flag;
  channel->gyro_range_dps = gyroscope_range_dps;
  channel->previous_cycle = 0u;
  channel->updates = 0u;
  channel->dt_us = 0u;
  channel->seeded = 0u;
  channel->cal_sum = VEC3_ZERO;
  channel->accel_cal_sum = VEC3_ZERO;
  channel->cal_samples = 0u;
  channel->cal_moved = 0u;
  channel->offset = VEC3_ZERO;
  channel->accel_offset = VEC3_ZERO;
  channel->sensitivity = gyroscope_sensitivity;
  channel->continuous_yaw = 0.0;
  channel->previous_yaw = 0.0f;
  channel->yaw_unwrap_seeded = 0u;
  channel->reject_streak = 0u;
  channel->reject_streak_max = 0u;
  channel->pub_rate = VEC3_ZERO;
  channel->pub_accel = VEC3_ZERO;
  channel->pub_cycle = 0u;
  channel->pub_seq = 0u;
  channel->pub_have = 0u;
  channel->consumed_seq_a = 0u;
  channel->consumed_seq_b = 0u;
  channel->is_fused = 0u;
  channel->fused_sources = 0u;
  channel->fused_stale = 0u;
  channel->fused_diverged = 0u;
  channel->fused_diverge_count = 0u;
  channel->fused_disagree_dps = 0.0f;
  channel->fused_last_disagree_dps = 0.0f;
  channel->calibrated = 0u;
  channel->overrange_events = 0u;
  channel->prev_overrange = 0u;
  channel->peak_rate_dps = 0.0f;
  channel->previous_rate = VEC3_ZERO;
  channel->previous_raw_rate = VEC3_ZERO;
  channel->previous_cycle_at = 0u;
  channel->gyro_lpf_rate = VEC3_ZERO;
  channel->gyro_lpf_seeded = 0u;
  channel->accel_lpf = VEC3_ZERO;
  channel->accel_lpf_seeded = 0u;
  channel->have_previous = 0u;
  channel->rejected_step = 0u;
  channel->rejected_cross = 0u;
  channel->cross_stale = 0u;
}

static uint8_t read_channel(Channel *channel, const Vec3 gyro_offset,
                            const Vec3 accel_offset,
                            Vec3 *gyro, Vec3 *accel)
{
  gyro_raw_t gyro_raw;
  accel_raw_t accel_raw;
  gyro_dps_t rate;
  accel_g_t acc;

  if (channel->lsm != 0u) {
    if (BSP_IMU_LsmGyroDataReady() == 0u) return 0u;
    if (BSP_IMU_ReadLsmGyro(&gyro_raw) == 0u) return 0u;
    if (BSP_IMU_ReadAccelerometers(NULL, &accel_raw) == 0u) return 0u;
    BSP_IMU_LsmGyroToDps(&gyro_raw, &rate);
    BSP_IMU_LsmAccelToG(&accel_raw, &acc);
  } else {
    if (BSP_IMU_ReadBmiGyro(&gyro_raw) == 0u) return 0u;
    if (BSP_IMU_ReadAccelerometers(&accel_raw, NULL) == 0u) return 0u;
    BSP_IMU_BmiGyroToDps(&gyro_raw, &rate);
    BSP_IMU_BmiAccelToG(&accel_raw, &acc);
  }

  *gyro = remap_to_board((Vec3){{rate.x_mdps * 0.001f,
                                 rate.y_mdps * 0.001f,
                                 rate.z_mdps * 0.001f}},
                         channel->lsm);
  *accel = remap_to_board((Vec3){{acc.x_g, acc.y_g, acc.z_g}},
                          channel->lsm);

  *gyro = apply_model(*gyro, channel->sensitivity, gyro_offset);
  *accel = apply_model(*accel, ACCEL_SENSITIVITY, accel_offset);
  return 1u;
}

static void calibrate_one(Channel *channel)
{
  Vec3 gyro, accel;
  unsigned int i;
  if (read_channel(channel, VEC3_ZERO, VEC3_ZERO, &gyro, &accel) == 0u) return;
  for (i = 0u; i < 3u; i++) {
    if (fabsf(gyro.v[i]) > CAL_MAX_RATE_DPS) {
      channel->cal_sum = VEC3_ZERO;
      channel->accel_cal_sum = VEC3_ZERO;
      channel->cal_samples = 0u;
      channel->cal_moved++;
      return;
    }
  }
  if (fabsf(vec3_norm(accel) - GRAVITY_G) > CAL_MAX_ACCEL_DEV_G) {
    channel->cal_sum = VEC3_ZERO;
    channel->accel_cal_sum = VEC3_ZERO;
    channel->cal_samples = 0u;
    channel->cal_moved++;
    return;
  }
  channel->cal_sum = vec3_add(channel->cal_sum, gyro);
  channel->accel_cal_sum = vec3_add(channel->accel_cal_sum, accel);
  channel->cal_samples++;
}

static void calibrate_finish(Channel *channel)
{
  const Vec3 gravity = {{0.0f, 0.0f, GRAVITY_G}};
  if (channel->cal_samples < CAL_SAMPLES) {
    channel->calibrated = 0u;
    return;
  }
  channel->offset = vec3_scale(channel->cal_sum,
                               1.0f / (float)channel->cal_samples);
  channel->accel_offset = vec3_sub(
      vec3_scale(channel->accel_cal_sum, 1.0f / (float)channel->cal_samples),
      gravity);
  channel->calibrated = 1u;
}

static void calibrate_channels(void)
{
  gyro_raw_t discard_gyro;
  accel_raw_t discard_accel;
  uint32_t start_ms;
  uint32_t cycle;

  printf("Hold still: settling %lus, then averaging %u samples (~%lus).\r\n",
         (unsigned long)(CAL_SETTLE_MS / 1000u), (unsigned)CAL_SAMPLES,
         (unsigned long)(CAL_SAMPLES / (uint32_t)SAMPLE_RATE_HZ));
  HAL_Delay(CAL_SETTLE_MS);
  (void)BSP_IMU_ReadLsmGyro(&discard_gyro);
  (void)BSP_IMU_ReadAccelerometers(NULL, &discard_accel);
  BSP_IMU_ClearGyroSyncEvents();

  start_ms = HAL_GetTick();
  while (((bmi.cal_samples < CAL_SAMPLES) || (lsm.cal_samples < CAL_SAMPLES)) &&
         ((HAL_GetTick() - start_ms) < CAL_TIMEOUT_MS)) {
    if ((BSP_IMU_TakeBmiGyroReady(&cycle) != 0u) &&
        (bmi.cal_samples < CAL_SAMPLES)) calibrate_one(&bmi);
    if ((BSP_IMU_TakeLsmGyroReady(&cycle) != 0u) &&
        (lsm.cal_samples < CAL_SAMPLES)) calibrate_one(&lsm);
  }
  calibrate_finish(&bmi);
  calibrate_finish(&lsm);
  if ((bmi.calibrated == 0u) || (lsm.calibrated == 0u)) {
    printf("CAL incomplete: BMI=%lu/%u LSM=%lu/%u; calibration not accepted.\r\n",
           (unsigned long)bmi.cal_samples, (unsigned)CAL_SAMPLES,
           (unsigned long)lsm.cal_samples, (unsigned)CAL_SAMPLES);
  }

  fused.calibrated = (uint8_t)((bmi.calibrated != 0u) && (lsm.calibrated != 0u));
}

static uint8_t frame_is_valid(Channel *channel, const Channel *other,
                              const Vec3 rate,
                              const uint32_t cycle, const uint32_t max_age_cycles)
{
  unsigned int i;

  if (channel->have_previous != 0u) {
    for (i = 0u; i < 3u; i++) {
      if (fabsf(rate.v[i] - channel->previous_raw_rate.v[i]) > MAX_STEP_DPS) {
        channel->rejected_step++;
        return 0u;
      }
    }
  }

  if (other->have_previous != 0u) {
    if ((uint32_t)(cycle - other->previous_cycle_at) <= max_age_cycles) {
      for (i = 0u; i < 3u; i++) {
        if (fabsf(rate.v[i] - other->previous_raw_rate.v[i]) > MAX_CROSS_DPS) {
          channel->rejected_cross++;
          return 0u;
        }
      }
    } else {
      channel->cross_stale++;
    }
  }

  return 1u;
}

/* Integrate one sample using the H7 VQF algorithm and publish filtered Euler
   angles plus continuous unwrapped yaw. */
static void integrate(Channel *channel, Vec3 gyroscope,
                      Vec3 accelerometer,
                      const uint32_t cycle, const uint32_t hclk)
{
  float period;
  float peak;
  float alpha;
  float gyro_rad[3];
  float accel_mps2[3];
  float roll_rad = 0.0f, pitch_rad = 0.0f, yaw_rad = 0.0f;
  uint8_t overrange_now;
  EulerDeg raw_euler;

  period = sample_period(channel, cycle, hclk);
  if (channel->is_fused == 0u) {
    unsigned int i;
    alpha = 1.0f - expf(-2.0f * GYRO_PI * GYRO_INPUT_LPF_HZ * period);
    if (alpha < 0.0f) alpha = 0.0f;
    if (alpha > 1.0f) alpha = 1.0f;
    if (channel->gyro_lpf_seeded == 0u) {
      channel->gyro_lpf_rate = gyroscope;
      channel->gyro_lpf_seeded = 1u;
    } else {
      for (i = 0u; i < 3u; i++) {
        channel->gyro_lpf_rate.v[i] +=
            alpha * (gyroscope.v[i] - channel->gyro_lpf_rate.v[i]);
      }
    }
    gyroscope = channel->gyro_lpf_rate;

    alpha = 1.0f - expf(-2.0f * GYRO_PI * ACCEL_INPUT_LPF_HZ * period);
    if (alpha < 0.0f) alpha = 0.0f;
    if (alpha > 1.0f) alpha = 1.0f;
    if (channel->accel_lpf_seeded == 0u) {
      channel->accel_lpf = accelerometer;
      channel->accel_lpf_seeded = 1u;
    } else {
      for (i = 0u; i < 3u; i++) {
        channel->accel_lpf.v[i] +=
            alpha * (accelerometer.v[i] - channel->accel_lpf.v[i]);
      }
    }
    accelerometer = channel->accel_lpf;
  }

  peak = fabsf(gyroscope.v[0]);
  if (fabsf(gyroscope.v[1]) > peak) peak = fabsf(gyroscope.v[1]);
  if (fabsf(gyroscope.v[2]) > peak) peak = fabsf(gyroscope.v[2]);
  if (peak > channel->peak_rate_dps) channel->peak_rate_dps = peak;

  overrange_now = (uint8_t)(peak > (0.98f * channel->gyro_range_dps));
  if ((overrange_now != 0u) && (channel->prev_overrange == 0u)) {
    channel->overrange_events++;
  }
  channel->prev_overrange = overrange_now;

  channel->dt_us = (uint32_t)(period * 1000000.0f + 0.5f);

  /* Convert board-frame dps & g into VQF's SI inputs (rad/s & m/s^2). */
  gyro_rad[0] = gyroscope.v[0] * DEG_TO_RAD;
  gyro_rad[1] = gyroscope.v[1] * DEG_TO_RAD;
  gyro_rad[2] = gyroscope.v[2] * DEG_TO_RAD;

  accel_mps2[0] = accelerometer.v[0] * GRAVITY_MPS2;
  accel_mps2[1] = accelerometer.v[1] * GRAVITY_MPS2;
  accel_mps2[2] = accelerometer.v[2] * GRAVITY_MPS2;

  Attitude_Update(&channel->vqf, gyro_rad, accel_mps2, period);

  channel->previous_rate = gyroscope;
  channel->previous_cycle_at = cycle;
  channel->have_previous = 1u;

  Attitude_Get_Euler(&channel->vqf, &roll_rad, &pitch_rad, &yaw_rad);
  raw_euler.roll = roll_rad * RAD_TO_DEG;
  raw_euler.pitch = pitch_rad * RAD_TO_DEG;
  raw_euler.yaw = yaw_rad * RAD_TO_DEG;

  /* Filter only the published Euler angles. */
  alpha = 1.0f - expf(-2.0f * GYRO_PI * OUTPUT_LPF_HZ * period);
  if (alpha < 0.0f) alpha = 0.0f;
  if (alpha > 1.0f) alpha = 1.0f;
  if (channel->output_filter_seeded == 0u) {
    channel->filtered_euler = raw_euler;
    channel->output_filter_seeded = 1u;
  } else {
    float yaw_delta = raw_euler.yaw - channel->filtered_euler.yaw;
    if (yaw_delta > 180.0f) yaw_delta -= 360.0f;
    if (yaw_delta < -180.0f) yaw_delta += 360.0f;
    channel->filtered_euler.roll +=
        alpha * (raw_euler.roll - channel->filtered_euler.roll);
    channel->filtered_euler.pitch +=
        alpha * (raw_euler.pitch - channel->filtered_euler.pitch);
    channel->filtered_euler.yaw += alpha * yaw_delta;
    if (channel->filtered_euler.yaw > 180.0f) {
      channel->filtered_euler.yaw -= 360.0f;
    } else if (channel->filtered_euler.yaw < -180.0f) {
      channel->filtered_euler.yaw += 360.0f;
    }
  }
  channel->euler = channel->filtered_euler;

  /* Unwrap raw VQF yaw into a running total. */
  if (channel->yaw_unwrap_seeded == 0u) {
    channel->previous_yaw = raw_euler.yaw;
    channel->continuous_yaw = (double)raw_euler.yaw;
    channel->yaw_unwrap_seeded = 1u;
  } else {
    float yaw = raw_euler.yaw;
    float delta = yaw - channel->previous_yaw;
    if (delta > 180.0f) {
      delta -= 360.0f;
    } else if (delta < -180.0f) {
      delta += 360.0f;
    }
    channel->continuous_yaw += (double)delta;
    channel->previous_yaw = yaw;
  }

  channel->updates++;
}

static uint8_t channel_update(Channel *channel, const Channel *other,
                              const uint32_t cycle, const uint32_t hclk)
{
  Vec3 gyroscope, accelerometer;
  uint32_t max_age_cycles;
  float vqf_bias_rad[3];

  if (read_channel(channel, channel->offset, channel->accel_offset,
                   &gyroscope, &accelerometer) == 0u) return 0u;

  max_age_cycles = (uint32_t)(CROSS_MAX_AGE_S * (float)hclk);
  if (frame_is_valid(channel, other, gyroscope, cycle, max_age_cycles) == 0u) {
    channel->reject_streak++;
    if (channel->reject_streak > channel->reject_streak_max) {
      channel->reject_streak_max = channel->reject_streak;
    }
    return 0u;
  }
  channel->reject_streak = 0u;

  /* Keep the unfiltered accepted sample for corruption and cross-channel checks. */
  channel->previous_raw_rate = gyroscope;

  integrate(channel, gyroscope, accelerometer, cycle, hclk);

  /* Publish the static-offset + VQF ZARU bias-corrected, filtered pair for
     the fused channel. */
  Attitude_Get_Bias(&channel->vqf, vqf_bias_rad);
  channel->pub_rate = (Vec3){{
      channel->previous_rate.v[0] - vqf_bias_rad[0] * RAD_TO_DEG,
      channel->previous_rate.v[1] - vqf_bias_rad[1] * RAD_TO_DEG,
      channel->previous_rate.v[2] - vqf_bias_rad[2] * RAD_TO_DEG,
  }};
  channel->pub_accel = channel->accel_lpf;
  channel->pub_cycle = cycle;
  channel->pub_seq++;
  channel->pub_have = 1u;
  return 1u;
}

static float rate_disagreement(const Vec3 x, const Vec3 y)
{
  float worst = 0.0f;
  unsigned int i;
  for (i = 0u; i < 3u; i++) {
    const float d = fabsf(x.v[i] - y.v[i]);
    if (d > worst) worst = d;
  }
  return worst;
}

static Vec3 fuse_vectors(const Vec3 a, const Vec3 b,
                         const float wa, const float wb)
{
  const float sum = wa + wb;
  if (sum <= 0.0f) return VEC3_ZERO;
  return vec3_scale(
      vec3_add(vec3_scale(a, wa), vec3_scale(b, wb)),
      1.0f / sum);
}

static Vec3 fuse_adaptive(const Vec3 a, const Vec3 b,
                          const float error_a, const float error_b)
{
  const float scale2 = FUSE_INNOVATION_SCALE_DPS * FUSE_INNOVATION_SCALE_DPS;
  float wa = FUSE_BMI_BASE_WEIGHT / (1.0f + (error_a * error_a) / scale2);
  float wb = FUSE_LSM_BASE_WEIGHT / (1.0f + (error_b * error_b) / scale2);
  if (wa < FUSE_MIN_WEIGHT) wa = FUSE_MIN_WEIGHT;
  if (wb < FUSE_MIN_WEIGHT) wb = FUSE_MIN_WEIGHT;
  return fuse_vectors(a, b, wa, wb);
}

static void fused_update(Channel *fused_ch, const Channel *a, const Channel *b,
                         const uint32_t cycle, const uint32_t hclk,
                         const uint32_t max_age_cycles)
{
  Vec3 gyroscope, accelerometer;
  uint8_t a_new, b_new, a_usable, b_usable;

  a_new = (uint8_t)(a->pub_seq != fused_ch->consumed_seq_a);
  b_new = (uint8_t)(b->pub_seq != fused_ch->consumed_seq_b);

  if ((a_new == 0u) && (b_new == 0u)) {
    fused_ch->fused_sources = 0u;
    fused_ch->fused_stale++;
    return;
  }

  a_usable = (uint8_t)((a->pub_have != 0u) &&
                       ((uint32_t)(cycle - a->pub_cycle) <= max_age_cycles));
  b_usable = (uint8_t)((b->pub_have != 0u) &&
                       ((uint32_t)(cycle - b->pub_cycle) <= max_age_cycles));

  fused_ch->fused_diverged = 0u;

  if ((a_usable != 0u) && (b_usable != 0u)) {
    const float disagree = rate_disagreement(a->pub_rate, b->pub_rate);
    if (disagree > fused_ch->fused_disagree_dps) fused_ch->fused_disagree_dps = disagree;
    fused_ch->fused_last_disagree_dps = disagree;

    if (disagree <= FUSE_MAX_DISAGREE_DPS) {
      float error_a = 0.0f;
      float error_b = 0.0f;
      if (fused_ch->have_previous != 0u) {
        error_a = rate_disagreement(a->pub_rate, fused_ch->previous_rate);
        error_b = rate_disagreement(b->pub_rate, fused_ch->previous_rate);
      }
      gyroscope = fuse_adaptive(a->pub_rate, b->pub_rate, error_a, error_b);
      accelerometer = fuse_adaptive(a->pub_accel, b->pub_accel,
                                    error_a, error_b);
      fused_ch->fused_sources = 2u;
    } else {
      const Channel *chosen;
      if (fused_ch->have_previous == 0u) {
        chosen = a;
      } else {
        const float da = rate_disagreement(a->pub_rate, fused_ch->previous_rate);
        const float db = rate_disagreement(b->pub_rate, fused_ch->previous_rate);
        chosen = (da <= db) ? a : b;
      }
      gyroscope = chosen->pub_rate;
      accelerometer = chosen->pub_accel;
      fused_ch->fused_sources = 1u;
      fused_ch->fused_diverged = 1u;
      fused_ch->fused_diverge_count++;
    }
  } else if (a_usable != 0u) {
    gyroscope = a->pub_rate;
    accelerometer = a->pub_accel;
    fused_ch->fused_sources = 1u;
  } else if (b_usable != 0u) {
    gyroscope = b->pub_rate;
    accelerometer = b->pub_accel;
    fused_ch->fused_sources = 1u;
  } else {
    fused_ch->fused_sources = 0u;
    fused_ch->fused_stale++;
    return;
  }

  fused_ch->consumed_seq_a = a->pub_seq;
  fused_ch->consumed_seq_b = b->pub_seq;

  integrate(fused_ch, gyroscope, accelerometer, cycle, hclk);
}

void GyroApp_GetBmiEuler(float *roll, float *pitch, float *yaw)
{
  if (roll != NULL) *roll = bmi.euler.roll;
  if (pitch != NULL) *pitch = bmi.euler.pitch;
  if (yaw != NULL) *yaw = bmi.euler.yaw;
}

void GyroApp_GetLsmEuler(float *roll, float *pitch, float *yaw)
{
  if (roll != NULL) *roll = lsm.euler.roll;
  if (pitch != NULL) *pitch = lsm.euler.pitch;
  if (yaw != NULL) *yaw = lsm.euler.yaw;
}

double GyroApp_GetBmiContinuousYaw(void)
{
  return bmi.continuous_yaw;
}

double GyroApp_GetLsmContinuousYaw(void)
{
  return lsm.continuous_yaw;
}

void GyroApp_GetFusedEuler(float *roll, float *pitch, float *yaw)
{
  if (roll != NULL) *roll = fused.euler.roll;
  if (pitch != NULL) *pitch = fused.euler.pitch;
  if (yaw != NULL) *yaw = fused.euler.yaw;
}

double GyroApp_GetFusedContinuousYaw(void)
{
  return fused.continuous_yaw;
}

uint8_t GyroApp_GetFusedSources(void)
{
  return fused.fused_sources;
}

void GyroApp_GetRejectStreaks(uint32_t *bmi_streak, uint32_t *lsm_streak)
{
  if (bmi_streak != NULL) *bmi_streak = bmi.reject_streak_max;
  if (lsm_streak != NULL) *lsm_streak = lsm.reject_streak_max;
}

uint8_t GyroApp_IsCalibrated(void)
{
  return (uint8_t)((bmi.calibrated != 0u) && (lsm.calibrated != 0u));
}

void GyroApp_GetDiagnostics(uint32_t *bmi_updates, uint32_t *lsm_updates,
                            uint32_t *bmi_rejected, uint32_t *lsm_rejected,
                            uint32_t *bmi_overrange, uint32_t *lsm_overrange)
{
  if (bmi_updates != NULL) *bmi_updates = bmi.updates;
  if (lsm_updates != NULL) *lsm_updates = lsm.updates;
  if (bmi_rejected != NULL) *bmi_rejected = bmi.rejected_step + bmi.rejected_cross;
  if (lsm_rejected != NULL) *lsm_rejected = lsm.rejected_step + lsm.rejected_cross;
  if (bmi_overrange != NULL) *bmi_overrange = bmi.overrange_events;
  if (lsm_overrange != NULL) *lsm_overrange = lsm.overrange_events;
}

static void report_calibration(const char *name, const Channel *channel)
{
  float ax = channel->accel_offset.v[0];
  float ay = channel->accel_offset.v[1];
  float az = channel->accel_offset.v[2];
  char tilt[16], gz[16];

  fixed2(tilt, sizeof(tilt),
         asinf(clamp_unit(sqrtf(ax * ax + ay * ay))) * RAD_TO_DEG);
  fixed2(gz, sizeof(gz), az * 1000.0f);

  printf("CAL %s=%lu/%u %s MOVED=%lu\r\n",
         name, (unsigned long)channel->cal_samples, (unsigned)CAL_SAMPLES,
         channel->calibrated != 0u ? "OK" : "FAIL",
         (unsigned long)channel->cal_moved);
  printf("  GYRO mdps=%ld,%ld,%ld  ACCEL mg=%ld,%ld,%ld\r\n",
         (long)(channel->offset.v[0] * 1000.0f),
         (long)(channel->offset.v[1] * 1000.0f),
         (long)(channel->offset.v[2] * 1000.0f),
         (long)(ax * 1000.0f), (long)(ay * 1000.0f), (long)(az * 1000.0f));
  printf("  TILT=%s deg, Z gain error %s mg\r\n", tilt, gz);
}

void GyroApp_Init(void)
{
  imu_status_t status = {0};
  BSP_UART_Init();
  BSP_IMU_Init();
  BSP_IMU_ReadStatus(&status);
  channel_init(&bmi, 0u, BMI_GYRO_RANGE_DPS,
               (Vec3){{1.0f, 1.0f, BMI_GYRO_Z_SCALE}});
  channel_init(&lsm, 1u, LSM_GYRO_RANGE_DPS,
               (Vec3){{1.0f, 1.0f, LSM_GYRO_Z_SCALE}});
  channel_init(&fused, 0u, BMI_GYRO_RANGE_DPS,
               (Vec3){{1.0f, 1.0f, 1.0f}});
  fused.is_fused = 1u;
  /* Both inputs to fused are already bias-corrected by their own VQF ZARU. */
  fused.vqf.rest_bias_enable = 0u;

  printf("\r\n=== BMI088 / LSM6DSV16X VQF Attitude (H7 Algorithm) ===\r\n");
  printf("ID BMI_G=0x%02X BMI_A=0x%02X LSM=0x%02X\r\n",
         status.bmi088_gyro_chip_id, status.bmi088_accel_chip_id,
         status.lsm_who_am_i);
  printf("VQF: tau_accel=3.0s rest_tau=0.5s rest_min=1.5s ZARU=ON EKF=OFF\r\n");
  printf("sampleRate=%ld Hz, output LPF=%ld Hz, input gyro/accel LPF=%ld/%ld Hz\r\n",
         (long)SAMPLE_RATE_HZ, (long)OUTPUT_LPF_HZ,
         (long)GYRO_INPUT_LPF_HZ, (long)ACCEL_INPUT_LPF_HZ);
  printf("fusion: base BMI=%ld%% LSM=%ld%%, adaptive scale=%ld dps, floor=%ld%%\r\n",
         (long)(FUSE_BMI_BASE_WEIGHT * 100.0f),
         (long)(FUSE_LSM_BASE_WEIGHT * 100.0f),
         (long)FUSE_INNOVATION_SCALE_DPS,
         (long)(FUSE_MIN_WEIGHT * 100.0f));
  printf("reject: step>%ld dps or cross>%ld dps, cross peer age<%ld ms\r\n",
         (long)MAX_STEP_DPS, (long)MAX_CROSS_DPS,
         (long)(CROSS_MAX_AGE_S * 1000.0f));
  printf("LPF BMI gyro=23Hz accel_conf=%02X (want 89: 200Hz OSR4 = 10Hz)\r\n",
         status.bmi_accel_conf_readback);
  printf("    LSM gyro BW=27.3Hz accel CTRL8=%02X (want 40: ODR/20 = 10Hz)\r\n",
         status.lsm_ctrl8_readback);

  calibrate_channels();
  report_calibration("BMI", &bmi);
  report_calibration("LSM", &lsm);

  printf("Output is now binary, 3 frames per tick at 100 Hz (fused, BMI, LSM).\r\n");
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

#define FRAME_STATUS_CALIBRATED    0x01u
#define FRAME_STATUS_OVERRANGE     0x02u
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

static void frame_build(uint8_t *out, uint8_t channel_id,
                        const Channel *channel)
{
  uint32_t sum = 0u;
  unsigned int i;
  uint8_t status = 0u;

  if (channel->calibrated != 0u) status |= FRAME_STATUS_CALIBRATED;
  if (channel->overrange_events != 0u) status |= FRAME_STATUS_OVERRANGE;
  if (channel->is_fused != 0u) {
    status |= (uint8_t)((channel->fused_sources << FRAME_STATUS_SOURCES_SHIFT) &
                        FRAME_STATUS_SOURCES_MASK);
    if (channel->fused_diverged != 0u) status |= FRAME_STATUS_DIVERGED;
  }

  out[0] = FRAME_HEADER_0;
  out[1] = FRAME_HEADER_1;
  out[2] = channel_id;
  frame_put_float(&out[3], channel->euler.roll);
  frame_put_float(&out[7], channel->euler.pitch);
  frame_put_float(&out[11], channel->euler.yaw);
  frame_put_float(&out[15], (float)channel->continuous_yaw);
  out[19] = status;

  for (i = 0u; i < 20u; i++) sum += out[i];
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
  uint32_t fused_age_cycles;
  uint8_t frame_tx[FRAME_LENGTH * 3u];

  hclk = HAL_RCC_GetHCLKFreq();
  fused_age_cycles = (uint32_t)(CROSS_MAX_AGE_S * (float)hclk);

  if (BSP_IMU_TakeBmiGyroReady(&cycle) != 0u) {
    if (channel_update(&bmi, &lsm, cycle, hclk) != 0u) {
      fused_cycle = cycle;
      fused_pending = 1u;
    }
  }
  if (BSP_IMU_TakeLsmGyroReady(&cycle) != 0u) {
    if (channel_update(&lsm, &bmi, cycle, hclk) != 0u) {
      fused_cycle = cycle;
      fused_pending = 1u;
    }
  }

  if (fused_pending != 0u) {
    fused_update(&fused, &bmi, &lsm, fused_cycle, hclk, fused_age_cycles);
    fused_pending = 0u;
  }

  now_ms = HAL_GetTick();
  if ((now_ms - last_print_ms) < PRINT_PERIOD_MS) return;
  last_print_ms = now_ms;

  frame_build(&frame_tx[0u], FRAME_CH_FUSED, &fused);
  frame_build(&frame_tx[FRAME_LENGTH], FRAME_CH_BMI, &bmi);
  frame_build(&frame_tx[FRAME_LENGTH * 2u], FRAME_CH_LSM, &lsm);
  (void)BSP_UART_SendAsync((const char *)frame_tx,
                           (uint16_t)sizeof(frame_tx));
}
