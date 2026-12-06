#include "gyro_app.h"
#include "bsp_imu.h"
#include "bsp_uart.h"
#include "Fusion.h"
#include <math.h>
#include <stdio.h>

#define SAMPLE_RATE_HZ    200.0f
#define SAMPLE_PERIOD_S   (1.0f / SAMPLE_RATE_HZ)
/* This output filter only smooths published angles. The separate input gyro
   filter below smooths the rates used by the AHRS. */
#define OUTPUT_LPF_HZ      8.0f
/* The sensors already use about 23/27 Hz hardware LPF. This conservative
   20 Hz software pole removes residual high-frequency noise before AHRS
   integration while keeping the added delay near 6 ms at 200 Hz. */
#define GYRO_INPUT_LPF_HZ  20.0f
/* Additional accelerometer smoothing after board-frame calibration. First
   sample seeds the XYZ state directly, preserving gravity at startup.
   The sensors already use 10 Hz hardware LPF; this software pole adds about
   14 ms of low-frequency delay at 200 Hz and reduces residual vibration. */
#define ACCEL_INPUT_LPF_HZ 10.0f
/* Output rate only. Three 23-byte frames per tick is 6900 B/s at 100 Hz,
   about 60% of the 11520 B/s available at 115200 8N1, and 6 ms of each 10 ms
   tick. At 200 Hz it would be 13800 B/s and overrun. The AHRS still integrates
   every 200 Hz sample, so throttling this does not cost solution accuracy. */
#define PRINT_PERIOD_MS   10u
/* Upper bound for a measured interval, so a missed loop cannot hand the
   integrator an absurd step. Timestamps only; no sensor data is discarded. */
#define MAX_PERIOD_S      0.1f

/* Static gyroscope offset calibration. The board must be still and level
   throughout: settle first so the sensors and the mounting have stopped
   ringing, then average a window of samples.

   Allow 30 s for warm-up before measuring a full 60 s stationary window.
   Longer averaging reduces uncertainty in the zero-rate mean; it cannot
   compensate later temperature changes or a board moving during calibration.
   Timeout applies only to sampling, allowing retries after movement. */
#define CAL_SETTLE_MS     30000u
#define CAL_SAMPLES       12000u /* 60 s at 200 Hz */
#define CAL_TIMEOUT_MS    180000u
/* A still board reads well under 1 dps. Anything above this means the board
   moved, so the whole window is discarded rather than averaged into the
   offset: yaw drift is the integral of this error, so a contaminated window
   is worse than no calibration at all. */
#define CAL_MAX_RATE_DPS  5.0f

/* Corrupted gyroscope frames. The board-level SPI fault recorded in the
   2026-10-06 five-turn logs loses the sign bit of the Z high byte, so a
   corrupted frame reads +32768 LSB = +2293.76 dps above the truth. One such
   frame is doubly destructive: it injects 2293.76 dps * 5 ms = 11.5 deg of
   yaw, and because the value exceeds Fusion's overrange threshold it calls
   SoftRestart(), which in the no-magnetometer path pins heading to zero for
   STARTUP_PERIOD (3 s) and discards all accumulated yaw. Confirmed by the
   2026-10-07 log: LSM PK=2293.28 dps while BMI PK=226.70 dps on the same
   board, OV=0/1, ST=1/2, LSM Y driven to 0.00.

   A static magnitude threshold cannot catch this: a truth below -343.8 dps
   lands the corrupted value inside +-2000 dps and passes silently. Detect the
   step instead. 600 dps between consecutive 5 ms samples is ~120000 dps/s of
   angular acceleration, far beyond any hand or rig motion; the worst genuine
   single-step bound measured on this board was 294 dps, and that pessimistically
   assumes a whole 100 ms print interval changed within one sample. */
#define MAX_STEP_DPS        600.0f
/* Cross-check against the other gyroscope on the same board. The two channels
   are read on separate DRDY edges and so differ by up to one sample (5 ms),
   which during genuine fast rotation is a real difference -- at the observed
   226 dps and any plausible angular acceleration that is single-digit dps.
   The threshold is therefore set far above any timing-induced disagreement and
   only catches a gross fault (the observed corruption is a 10x disagreement). */
#define MAX_CROSS_DPS       400.0f
/* Freshness limit on the peer reference used by the cross test, 10 samples at
   200 Hz. The disagreement between two gyros sampled this far apart is bounded
   by rate * age: at 1000 dps and 50 ms that is 50 dps, still well inside
   MAX_CROSS_DPS, so a healthy peer never trips the test on age alone. Past
   this the peer is presumed not updating and the test is skipped. */
#define CROSS_MAX_AGE_S     0.05f

/* Disagreement above which the two gyros must NOT be averaged.

   Averaging is only justified when the difference is noise. The budget here:
     white noise      0.086 dps combined (BMI 84 mdps + LSM 18 mdps per sample)
     sampling skew    the two channels are read on separate DRDY edges, up to
                      one 5 ms apart, so a real difference of alpha*dt appears
                      even in perfect hardware: 5 dps at 1000 dps/s, 25 dps at
                      5000 dps/s. The worst genuine rate seen on this board is
                      226 dps, and reaching 50 dps of skew would need
                      10000 dps/s of angular acceleration.
     a corrupted frame +2293.76 dps
   50 dps therefore sits above any legitimate skew with margin and far below a
   corruption.

   Above this threshold averaging is actively harmful: it drags the healthy
   channel halfway to the faulty one, so the fused result is worse than the
   good sensor alone. With only two sensors there is no vote to cast -- neither
   channel can be shown wrong from this pair alone -- so the fused channel
   falls back to the one with the better track record and reports that it
   degraded, instead of publishing a blend of a good number and a bad one. */
#define FUSE_MAX_DISAGREE_DPS  50.0f

/* Base fusion weights.  The LSM channel has lower measured white noise on this
   board, so it gets the larger nominal share.  The adaptive stage below can
   still reduce either channel when it departs from the recent fused trajectory.
   All weights are normalised before use. */
#define FUSE_BMI_BASE_WEIGHT   0.2f
#define FUSE_LSM_BASE_WEIGHT   0.8f
/* Innovation scale for the smooth confidence reduction.  Errors much smaller
   than this leave the base weights nearly unchanged; larger errors reduce that
   channel's confidence as 1/(1+error^2). */
#define FUSE_INNOVATION_SCALE_DPS  5.0f
#define FUSE_MIN_WEIGHT            0.05f

/* Representable full scale of each channel, which is what Fusion derives its
   overrange threshold from (0.98 * gyroscopeRange). It must be the largest
   value our conversion can emit, not the nominal full scale, or a genuine
   reading near full scale trips Overrange() -> SoftRestart() -> heading zeroed
   for 3 s.

   The datasheets do not state whether either ADC clips at its nominal range, so
   this is taken from the conversions in imu.c rather than asserted as a sensor
   property:
     BMI088:      raw * 2000000 / 32768 mdps  => int16 spans exactly +-2000.0
     LSM6DSV16X:  raw * 70 mdps               => int16 spans +-2293.76
   The LSM figure is confirmed empirically: the corrupted frame above logged
   PK=2293.28 dps, matching raw code 32761 * 70 mdps = 2293.27.

   Passing 2000.0f for the LSM put its threshold at 1960 dps, below what that
   conversion can legitimately emit, so a genuine fast spin could zero yaw too.
   The BMI value is unchanged: 2000.0f is exactly its span. */
#define BMI_GYRO_RANGE_DPS  2000.0f
#define LSM_GYRO_RANGE_DPS  (32768.0f * 0.070f)   /* 2293.76 dps */

/* Calibration parameters, exactly as Examples/C/Advanced/main.c passes them.
   Misalignment and sensitivity are factory-calibration slots and stay const.
   Both offsets are measured at start-up instead, so they live in the Channel:
   the gyroscope offset goes to FusionBiasSetOffset, the accelerometer offset
   to the FusionModelInertial argument below. */
static const FusionMatrix gyroscope_misalignment =
    {{1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f}};

/* Per-channel gyroscope sensitivity. This is the single largest multi-turn
   error source by far -- see the budget in GyroApp_Init's printout -- and it
   cannot be shared between the two sensors because their factory tolerances
   differ by more than 3x:
       BMI088 Sensitivity tolerance, 25 C, RFS2000 : +/-1.0  %
       LSM6DSV16X G_So% sensitivity tolerance      : +/-0.3  %
   Over five turns (1800 deg) that is 18.0 deg and 5.4 deg of yaw error,
   against 0.11 deg and 0.025 deg for the zero-rate drift that dominates the
   static case. Scale error grows with angle travelled; offset error grows with
   time elapsed. They are different failures and need different calibration.

   Sensitivity is the reciprocal of the error: if a sensor reads k times the
   true rate, set this to 1/k. FusionModelInertial applies it as
   misalignment * (sensitivity x (reading - offset)), so it multiplies the
   offset-corrected reading.

   Both are 1.0f until measured. Measuring needs a known rotation reference --
   a turntable, or the five-turn procedure in docs/yaw_test.md, where
       new = old * true_signed_angle / (true_signed_angle + E)
   and E is the end-minus-start yaw error normalised to -180..+180. Firmware
   compilation and simulation cannot substitute for that reference. */
#define BMI_GYRO_Z_SCALE    1.0f
#define LSM_GYRO_Z_SCALE    1.0f
static const FusionMatrix accelerometer_misalignment =
    {{1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f}};
static const FusionVector accelerometer_sensitivity = {{1.0f, 1.0f, 1.0f}};
/* Stays zero: the gyroscope offset is FusionBias's job. Folding it in here too
   would subtract it twice. */
static const FusionVector gyroscope_offset = {{0.0f, 0.0f, 0.0f}};

/* Level and still, NWU convention: HalfGravity() returns the third column of
   the transposed rotation matrix scaled by 0.5, which for an identity
   quaternion is (0, 0, +0.5). Residual() drives the normalised accelerometer
   onto that, so a level board must read +1 g on Z, not -1 g. */
#define GRAVITY_G           1.0f
/* Vibration and linear acceleration both inflate the norm. Per-sample noise is
   0.75 mg (BMI, 190 ug/sqrtHz at the 10 Hz filter), so 50 mg is ~65 sigma: it
   never false-triggers on noise but does catch the board being handled or a
   fan on the bench. */
#define CAL_MAX_ACCEL_DEV_G 0.05f

/* BMI088 axes are the board frame. The LSM6DSV16X sits rotated +90 deg about
   Z, which FusionRemapAlignmentNYPXPZ (x'=-y, y'=+x, z'=+z) expresses. */
#define BMI_ALIGNMENT FusionRemapAlignmentPXPYPZ
#define LSM_ALIGNMENT FusionRemapAlignmentNYPXPZ

typedef struct {
  FusionAhrs ahrs;
  FusionBias bias;
  FusionEuler euler;
  FusionEuler filtered_euler;
  uint8_t output_filter_seeded;
  FusionRemapAlignment alignment;
  uint8_t lsm;
  uint32_t previous_cycle;
  uint32_t updates;
  uint32_t dt_us;
  uint8_t seeded;
  /* Static offset calibration state. */
  FusionVector cal_sum;
  FusionVector accel_cal_sum;
  uint32_t cal_samples;
  uint32_t cal_moved;
  FusionVector offset;        /* measured gyro offset, board frame, dps */
  FusionVector accel_offset;  /* measured accel offset, board frame, g */
  FusionVector sensitivity;   /* per-channel gyro scale, see BMI/LSM_GYRO_Z_SCALE */
  /* Unwrapped yaw for multi-turn testing. The library returns -180..+180, so
     five turns wrap five times and the end-minus-start error cannot be read
     off directly. This accumulates turns so the total can be read instead. */
  double continuous_yaw;
  float previous_yaw;
  /* Consecutive rejections. If this grows without bound while yaw freezes, the
     channel has latched out: frame_is_valid() compares against the last
     ACCEPTED frame, so a corruption lasting many samples keeps the reference
     stale and nothing is ever re-acquired. Worth watching, not worth
     "fixing" speculatively -- re-seeding would integrate the corrupt value
     and inject 11.5 deg per sample. */
  uint32_t reject_streak;
  uint32_t reject_streak_max;
  /* Latest accepted sample, published for the fused channel. Held in board
     frame and already bias-corrected, so the fused channel must NOT run its
     own FusionBias: that would subtract a second time and, during genuine slow
     rotation, absorb real rate as offset.

     pub_seq increments on every published sample. The fused channel records
     which sequence it has consumed from each sensor, so a sample is integrated
     exactly once. Without that, a sample can be integrated twice: the two
     gyros run on independent oscillators, so their DRDY edges drift, and
     occasionally two ticks of one sensor fall between two ticks of the other.
     The second tick then re-integrates the other sensor's still-held sample,
     which inflates that sensor's contribution by the clock ratio and makes the
     fused angle EXCEED both of its inputs -- an average cannot do that, so it
     is a reliable signature of this bug rather than of any sensor error. */
  FusionVector pub_rate;
  FusionVector pub_accel;
  uint32_t pub_cycle;
  uint32_t pub_seq;
  uint8_t pub_have;
  uint32_t consumed_seq_a;   /* fused: last pub_seq taken from channel a */
  uint32_t consumed_seq_b;   /* fused: last pub_seq taken from channel b */
  uint8_t is_fused;
  uint8_t fused_sources;    /* sensors contributing to the last fused update */
  uint32_t fused_stale;     /* fused updates skipped: neither sensor fresh */
  /* Divergence handling: the two gyros disagreed badly, so they were not
     averaged and one was used alone. */
  uint8_t fused_diverged;   /* 1 while diverged, sticky-free so it can clear */
  uint32_t fused_diverge_count;
  float fused_disagree_dps; /* largest disagreement seen, any axis */
  float fused_last_disagree_dps;
  uint8_t calibrated;
  /* Observability for the Fusion recovery mechanisms. These only read the
     library's own flags; nothing here alters the solution. */
  FusionAhrsFlags flags;
  uint32_t overrange_events;  /* rising edges of flags.overrangeRecovery */
  uint32_t startup_events;    /* rising edges of flags.startup */
  uint8_t prev_overrange;
  uint8_t prev_startup;
  float peak_rate_dps;        /* largest |rate| on any axis, post-remap */
  /* Corrupted-frame rejection state. */
  FusionVector previous_rate;
  FusionVector previous_raw_rate;
  uint32_t previous_cycle_at; /* DRDY cycle stamp of previous_rate */
  FusionVector gyro_lpf_rate;
  uint8_t gyro_lpf_seeded;
  FusionVector accel_lpf;
  uint8_t accel_lpf_seeded;
  uint8_t have_previous;
  uint32_t rejected_step;     /* frames failing the consecutive-step test */
  uint32_t rejected_cross;    /* frames failing the cross-channel test */
  uint32_t cross_stale;       /* cross tests skipped: peer reference too old */
} Channel;

static Channel bmi, lsm;
/* Third solution: the average of the two gyros. Both sensors sit on the same
   board, so their rates are already in one frame and can be averaged directly.
   It runs no FusionBias and reads no sensor of its own; fused_update() feeds it
   from the two channels' published samples. */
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

/* Interval since the previous accepted sample of this channel, from the DWT
   cycle count latched at the DRDY edge. This is the deltaTime the upstream
   example measures to compensate for gyroscope sample clock errors. */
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

static void channel_init(Channel *channel, uint8_t lsm,
                         const FusionRemapAlignment alignment,
                         const float gyroscope_range_dps,
                         const FusionVector gyroscope_sensitivity)
{
  FusionAhrsSettings settings = fusionAhrsDefaultSettings;
  FusionBiasSettings bias_settings = fusionBiasDefaultSettings;
  FusionAhrsInitialise(&channel->ahrs);
  settings.sampleRate = SAMPLE_RATE_HZ;
  settings.convention = FusionConventionNwu;
  settings.gain = 0.5f;
  settings.gyroscopeRange = gyroscope_range_dps;
  settings.accelerationRejection = 10.0f;
  settings.rejectionTimeout = 5.0f;
  FusionAhrsSetSettings(&channel->ahrs, &settings);
  FusionBiasInitialise(&channel->bias);
  bias_settings.sampleRate = SAMPLE_RATE_HZ;
  FusionBiasSetSettings(&channel->bias, &bias_settings);
  channel->euler = (FusionEuler){{0.0f, 0.0f, 0.0f}};
  channel->filtered_euler = (FusionEuler){{0.0f, 0.0f, 0.0f}};
  channel->output_filter_seeded = 0u;
  channel->alignment = alignment;
  channel->lsm = lsm;
  channel->previous_cycle = 0u;
  channel->updates = 0u;
  channel->dt_us = 0u;
  channel->seeded = 0u;
  channel->cal_sum = FUSION_VECTOR_ZERO;
  channel->accel_cal_sum = FUSION_VECTOR_ZERO;
  channel->cal_samples = 0u;
  channel->cal_moved = 0u;
  channel->offset = FUSION_VECTOR_ZERO;
  channel->accel_offset = FUSION_VECTOR_ZERO;
  channel->sensitivity = gyroscope_sensitivity;
  channel->continuous_yaw = 0.0;
  channel->previous_yaw = 0.0f;
  channel->reject_streak = 0u;
  channel->reject_streak_max = 0u;
  channel->pub_rate = FUSION_VECTOR_ZERO;
  channel->pub_accel = FUSION_VECTOR_ZERO;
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
  channel->flags = FusionAhrsGetFlags(&channel->ahrs);
  channel->overrange_events = 0u;
  channel->startup_events = 0u;
  channel->prev_overrange = 0u;
  channel->prev_startup = 0u;
  channel->peak_rate_dps = 0.0f;
  channel->previous_rate = FUSION_VECTOR_ZERO;
  channel->previous_raw_rate = FUSION_VECTOR_ZERO;
  channel->previous_cycle_at = 0u;
  channel->gyro_lpf_rate = FUSION_VECTOR_ZERO;
  channel->gyro_lpf_seeded = 0u;
  channel->accel_lpf = FUSION_VECTOR_ZERO;
  channel->accel_lpf_seeded = 0u;
  channel->have_previous = 0u;
  channel->rejected_step = 0u;
  channel->rejected_cross = 0u;
  channel->cross_stale = 0u;
}

/* Read one gyroscope/accelerometer pair, remapped into the board frame and
   passed through the Fusion sensor model. Both the run-time path and the
   calibration path go through here, because FusionBiasUpdate subtracts its
   offset from an already-remapped gyroscope: averaging un-remapped samples
   would put the LSM offset on the wrong axes. */
static uint8_t read_channel(Channel *channel, const FusionVector accel_offset,
                            FusionVector *gyro, FusionVector *accel)
{
  gyro_raw_t gyro_raw;
  accel_raw_t accel_raw;
  gyro_dps_t rate;
  accel_g_t acc;

  if (channel->lsm != 0u) {
    /* The EXTI flag is a single bit and PB2 carries spurious edges on this
       board, so confirm the sensor's own data-ready bit before reading. */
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

  *gyro = FusionRemap((FusionVector){{rate.x_mdps * 0.001f,
                                      rate.y_mdps * 0.001f,
                                      rate.z_mdps * 0.001f}},
                      channel->alignment);
  *accel = FusionRemap((FusionVector){{acc.x_g, acc.y_g, acc.z_g}},
                       channel->alignment);

  *gyro = FusionModelInertial(*gyro, gyroscope_misalignment,
                              channel->sensitivity, gyroscope_offset);
  /* The offset comes in as an argument rather than being read from a global,
     because calibration accumulates from this same path: folding a stored
     offset in would make a later calibration average away the one already
     measured and silently undo it. Calibration passes FUSION_VECTOR_ZERO, the
     run path passes channel->accel_offset. */
  *accel = FusionModelInertial(*accel, accelerometer_misalignment,
                               accelerometer_sensitivity, accel_offset);
  return 1u;
}

/* Add one still sample to the calibration window. Both sensors are averaged
   over the same accepted frames, so the gyroscope offset and the accelerometer
   offset describe the same window. */
static void calibrate_one(Channel *channel)
{
  FusionVector gyro, accel;
  unsigned int i;
  if (read_channel(channel, FUSION_VECTOR_ZERO, &gyro, &accel) == 0u) return;
  for (i = 0u; i < 3u; i++) {
    if (fabsf(gyro.array[i]) > CAL_MAX_RATE_DPS) {
      channel->cal_sum = FUSION_VECTOR_ZERO;
      channel->accel_cal_sum = FUSION_VECTOR_ZERO;
      channel->cal_samples = 0u;
      channel->cal_moved++;
      return;
    }
  }
  /* A vibration spike passes the rate gate (it is brief and small) but biases
     the acceleration mean, and that mean sets roll and pitch directly. Reject
     the whole window on it, same as for motion. */
  if (fabsf(FusionVectorNorm(accel) - GRAVITY_G) > CAL_MAX_ACCEL_DEV_G) {
    channel->cal_sum = FUSION_VECTOR_ZERO;
    channel->accel_cal_sum = FUSION_VECTOR_ZERO;
    channel->cal_samples = 0u;
    channel->cal_moved++;
    return;
  }
  channel->cal_sum = FusionVectorAdd(channel->cal_sum, gyro);
  channel->accel_cal_sum = FusionVectorAdd(channel->accel_cal_sum, accel);
  channel->cal_samples++;
}

/* Apply the averaged window. The gyroscope mean goes to FusionBiasSetOffset;
   FusionBias keeps refining it at run time, so thermal drift is still tracked.
   The accelerometer mean has gravity removed and is applied as the offset
   argument to FusionModelInertial in channel_update(). */
static void calibrate_finish(Channel *channel)
{
  FusionVector gravity = {{0.0f, 0.0f, GRAVITY_G}};
  if (channel->cal_samples < CAL_SAMPLES) {
    channel->calibrated = 0u;
    return;
  }
  channel->offset = FusionVectorScale(channel->cal_sum,
                                      1.0f / (float)channel->cal_samples);
  FusionBiasSetOffset(&channel->bias, channel->offset);
  /* Expected reading of a level, still board in NWU. Subtracting it leaves the
     sensor's own error: zero-g offset plus whatever mounting tilt exists. This
     assumes the board WAS level during calibration; if it was not, the tilt is
     baked in here as though it were a sensor fault. */
  channel->accel_offset = FusionVectorSubtract(
      FusionVectorScale(channel->accel_cal_sum, 1.0f / (float)channel->cal_samples),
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
  /* LSM DRDY is latched and stays high until the output registers are read, so
     release that first event; otherwise PB2 has no new rising edge after the
     settling wait and the window never fills. */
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

  /* The fused channel calibrates nothing of its own -- it integrates the two
     bias-corrected streams -- so it inherits their verdict. Without this its
     status byte would report "not calibrated" forever, which would read as a
     fault in the fused solution when it is actually a consequence of either
     sensor failing. It is only as good as the weaker of the two, so it claims
     calibrated only when both did. */
  fused.calibrated = (uint8_t)((bmi.calibrated != 0u) && (lsm.calibrated != 0u));
}

/* Returns nonzero when this frame is consistent with both its own recent
   history and the other gyroscope on the same board.

   A rejected frame is dropped before FusionBiasUpdate and before
   sample_period(), so its elapsed time is never consumed: the next accepted
   frame integrates over the whole interval. Rejected samples therefore cost
   resolution, not accumulated angle. Updating the timestamp first would
   silently delete the time of every rejected frame, which is the defect the
   2026-10-06 log pinned three missing degrees of yaw on. */
static uint8_t frame_is_valid(Channel *channel, const Channel *other,
                              const FusionVector rate,
                              const uint32_t cycle, const uint32_t max_age_cycles)
{
  unsigned int i;

  /* Step test. The corruption adds a constant +2293.76 dps to the truth, so it
     always exceeds MAX_STEP_DPS whatever the real rate was -- including the
     blind spot where a magnitude test fails (truth below -343.8 dps puts the
     corrupted value inside the nominal range). */
  if (channel->have_previous != 0u) {
    for (i = 0u; i < 3u; i++) {
      if (fabsf(rate.array[i] - channel->previous_raw_rate.array[i]) > MAX_STEP_DPS) {
        channel->rejected_step++;
        return 0u;
      }
    }
  }

  /* Cross test. The two channels are sampled on separate DRDY edges and so can
     legitimately differ by one sample period; at the observed 226 dps that is
     single-digit dps, and reaching MAX_CROSS_DPS would take ~80000 dps/s of
     angular acceleration. This adds two things the step test cannot: coverage
     of the first frame, when there is no history yet, and sensitivity in the
     MAX_CROSS_DPS..MAX_STEP_DPS band.

     previous_raw_rate only ever stores accepted frames, so a corruption cannot
     poison the reference the other channel is checked against -- a bad LSM
     frame cannot cause a good BMI frame to be rejected.

     The age gate matters as much as the threshold. A peer that has stopped
     updating (its sensor absent, or every frame failing the step test) freezes
     its reference, and during real fast rotation this channel would then differ
     from that stale value by more than MAX_CROSS_DPS. That rejects good frames
     and silently stops the yaw, which is worse than the corruption it guards
     against. Skipping the test when the peer is stale degrades to the step
     test alone rather than to a dead channel. */
  if (other->have_previous != 0u) {
    if ((uint32_t)(cycle - other->previous_cycle_at) <= max_age_cycles) {
      for (i = 0u; i < 3u; i++) {
        if (fabsf(rate.array[i] - other->previous_raw_rate.array[i]) > MAX_CROSS_DPS) {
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

/* Integrate one bias-corrected sample and publish the result. Shared by the
   single-sensor channels and the fused channel, so the two cannot drift apart
   in how they unwrap yaw or count recovery events.

   The gyroscope passed in must already be bias-corrected. The fused channel
   deliberately runs no FusionBias of its own: both its inputs are corrected
   upstream, so a second pass would subtract twice and, during genuine slow
   rotation, absorb real rate as offset. */
static void integrate(Channel *channel, FusionVector gyroscope,
                      FusionVector accelerometer,
                      const uint32_t cycle, const uint32_t hclk)
{
  float period;
  float peak;
  float alpha;
  FusionEuler raw_euler;

  period = sample_period(channel, cycle, hclk);
  if (channel->is_fused == 0u) {
    unsigned int i;
    alpha = 1.0f - expf(-2.0f * (float)M_PI * GYRO_INPUT_LPF_HZ * period);
    if (alpha < 0.0f) alpha = 0.0f;
    if (alpha > 1.0f) alpha = 1.0f;
    if (channel->gyro_lpf_seeded == 0u) {
      channel->gyro_lpf_rate = gyroscope;
      channel->gyro_lpf_seeded = 1u;
    } else {
      for (i = 0u; i < 3u; i++) {
        channel->gyro_lpf_rate.array[i] +=
            alpha * (gyroscope.array[i] - channel->gyro_lpf_rate.array[i]);
      }
    }
    gyroscope = channel->gyro_lpf_rate;
    alpha = 1.0f - expf(-2.0f * (float)M_PI * ACCEL_INPUT_LPF_HZ * period);
    if (alpha < 0.0f) alpha = 0.0f;
    if (alpha > 1.0f) alpha = 1.0f;
    if (channel->accel_lpf_seeded == 0u) {
      channel->accel_lpf = accelerometer;
      channel->accel_lpf_seeded = 1u;
    } else {
      for (i = 0u; i < 3u; i++) {
        channel->accel_lpf.array[i] +=
            alpha * (accelerometer.array[i] - channel->accel_lpf.array[i]);
      }
    }
    accelerometer = channel->accel_lpf;
  }

  /* Overrange() compares this exact vector, the one handed to FusionAhrsUpdate
     after bias correction, so the peak has to be taken here to be comparable
     with the 0.98 * gyroscopeRange threshold. */
  peak = fabsf(gyroscope.axis.x);
  if (fabsf(gyroscope.axis.y) > peak) peak = fabsf(gyroscope.axis.y);
  if (fabsf(gyroscope.axis.z) > peak) peak = fabsf(gyroscope.axis.z);
  if (peak > channel->peak_rate_dps) channel->peak_rate_dps = peak;

  channel->dt_us = (uint32_t)(period * 1000000.0f + 0.5f);
  FusionAhrsSetSamplePeriod(&channel->ahrs, period);

  FusionAhrsUpdateNoMagnetometer(&channel->ahrs, gyroscope, accelerometer);

  channel->previous_rate = gyroscope;
  channel->previous_cycle_at = cycle;
  channel->have_previous = 1u;

  /* Count rising edges, not samples: one overrange event holds the flags for
     the whole recovery, and it is the event that zeroes heading for 3 s. */
  channel->flags = FusionAhrsGetFlags(&channel->ahrs);
  if ((channel->flags.overrangeRecovery != 0u) && (channel->prev_overrange == 0u)) {
    channel->overrange_events++;
  }
  if ((channel->flags.startup != 0u) && (channel->prev_startup == 0u)) {
    channel->startup_events++;
  }
  channel->prev_overrange = (uint8_t)(channel->flags.overrangeRecovery != 0u);
  channel->prev_startup = (uint8_t)(channel->flags.startup != 0u);
  raw_euler = FusionQuaternionToEuler(FusionAhrsGetQuaternion(&channel->ahrs));

  /* Filter only the published Euler angles.  Use the measured sample period
     so the cutoff stays the same when the DRDY clocks jitter.  Yaw uses the
     shortest signed difference, otherwise a normal -179 -> +179 wrap would
     create a false 358 degree spike. */
  alpha = 1.0f - expf(-2.0f * (float)M_PI * OUTPUT_LPF_HZ * period);
  if (alpha < 0.0f) alpha = 0.0f;
  if (alpha > 1.0f) alpha = 1.0f;
  if (channel->output_filter_seeded == 0u) {
    channel->filtered_euler = raw_euler;
    channel->output_filter_seeded = 1u;
  } else {
    float yaw_delta = raw_euler.angle.yaw - channel->filtered_euler.angle.yaw;
    if (yaw_delta > 180.0f) yaw_delta -= 360.0f;
    if (yaw_delta < -180.0f) yaw_delta += 360.0f;
    channel->filtered_euler.angle.roll +=
        alpha * (raw_euler.angle.roll - channel->filtered_euler.angle.roll);
    channel->filtered_euler.angle.pitch +=
        alpha * (raw_euler.angle.pitch - channel->filtered_euler.angle.pitch);
    channel->filtered_euler.angle.yaw += alpha * yaw_delta;
    if (channel->filtered_euler.angle.yaw > 180.0f) {
      channel->filtered_euler.angle.yaw -= 360.0f;
    } else if (channel->filtered_euler.angle.yaw < -180.0f) {
      channel->filtered_euler.angle.yaw += 360.0f;
    }
  }
  channel->euler = channel->filtered_euler;

  /* Unwrap into a running total. The library's yaw is -180..+180, so five
     turns wrap five times; a genuine wrap is a jump of almost exactly 360 deg
     between two 5 ms samples, and no real motion can do that -- at the
     2000 dps full scale a single sample spans only 10 deg. Anything larger
     than 180 deg is therefore a wrap, and correcting by 360 deg is safe
     without having to know which way it wrapped.

     A reset is the one thing this cannot distinguish: Overrange() pins heading
     to 0, which is a jump of up to 180 deg and stays inside the window, so it
     is absorbed as if it were motion. That is why OV/ST are reported next to
     this -- a nonzero OV means continuous_yaw is no longer trustworthy and the
     multi-turn result has to be discarded, not just corrected. */
  {
    /* Continuous yaw is deliberately based on the raw AHRS output.  The
       display filter must not remove real rotation from the multi-turn test. */
    float yaw = raw_euler.angle.yaw;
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

/* Returns nonzero only if this sensor actually integrated a sample. The fused
   channel must be driven from that result: driving it unconditionally on every
   BMI DRDY made it integrate on ticks where BMI had rejected its frame, so the
   three channels accumulated different sample counts -- and STARTUP_PERIOD is
   counted in SAMPLES, not seconds, so they left the heading-pinned startup
   window at different wall-clock instants and each discarded a different amount
   of real rotation. That is what let the fused angle fall outside the range of
   its own two inputs, which averaging alone can never do. */
static uint8_t channel_update(Channel *channel, const Channel *other,
                              const uint32_t cycle, const uint32_t hclk)
{
  FusionVector gyroscope, accelerometer;
  uint32_t max_age_cycles;

  if (read_channel(channel, channel->accel_offset,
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

  /* Keep the unfiltered accepted sample for corruption and cross-channel
     checks. Comparing a raw sample with filtered history would turn the
     filter's normal step response into a false motion rejection. */
  channel->previous_raw_rate = gyroscope;
  gyroscope = FusionBiasUpdate(&channel->bias, gyroscope);

  integrate(channel, gyroscope, accelerometer, cycle, hclk);

  /* Publish the bias-corrected, filtered pair for the fused channel. Only accepted
     frames reach here, so a corrupted sample never enters the average. The
     sequence number lets the fused channel tell a new sample from one it has
     already integrated. */
  channel->pub_rate = channel->previous_rate;
  channel->pub_accel = channel->accel_lpf;
  channel->pub_cycle = cycle;
  channel->pub_seq++;
  channel->pub_have = 1u;
  return 1u;
}

/* Largest absolute axis disagreement between two rates, in dps. */
static float rate_disagreement(const FusionVector x, const FusionVector y)
{
  float worst = 0.0f;
  unsigned int i;
  for (i = 0u; i < 3u; i++) {
    const float d = fabsf(x.array[i] - y.array[i]);
    if (d > worst) worst = d;
  }
  return worst;
}

/* Return (wa*a + wb*b) / (wa + wb).  This helper is deliberately shared by
   gyro and accelerometer fusion: a missing normalisation is the easiest way
   to make a fused value larger than both inputs. */
static FusionVector fuse_vectors(const FusionVector a, const FusionVector b,
                                 const float wa, const float wb)
{
  const float sum = wa + wb;
  if (sum <= 0.0f) return FUSION_VECTOR_ZERO;
  return FusionVectorScale(
      FusionVectorAdd(FusionVectorScale(a, wa), FusionVectorScale(b, wb)),
      1.0f / sum);
}

/* Fuse two samples using both their nominal sensor quality and their current
   innovation relative to the fused track.  The result is always a convex
   combination, so it cannot exceed the component range merely because the
   weights were applied. */
static FusionVector fuse_adaptive(const FusionVector a, const FusionVector b,
                                  const float error_a, const float error_b)
{
  const float scale2 = FUSE_INNOVATION_SCALE_DPS * FUSE_INNOVATION_SCALE_DPS;
  float wa = FUSE_BMI_BASE_WEIGHT / (1.0f + (error_a * error_a) / scale2);
  float wb = FUSE_LSM_BASE_WEIGHT / (1.0f + (error_b * error_b) / scale2);
  if (wa < FUSE_MIN_WEIGHT) wa = FUSE_MIN_WEIGHT;
  if (wb < FUSE_MIN_WEIGHT) wb = FUSE_MIN_WEIGHT;
  return fuse_vectors(a, b, wa, wb);
}

/* Fuse the two gyros into one solution by combining their rates.

   Combining happens at the rate level rather than on the two quaternions,
   because that is where the independent error actually lives: each sensor has
   its own zero-rate offset and its own white noise. The adaptive confidence
   weights retain the noise reduction when both agree and reduce the influence
   of a channel that departs from the recent trajectory. Combining quaternions
   would combine two solutions whose headings have each already drifted apart,
   and with no magnetometer there is nothing to bring them back together.

   The smooth combination is only valid while the two agree. Above
   FUSE_MAX_DISAGREE_DPS it is safer to avoid blending: two sensors cannot vote
   one another out,
   so the arbiter is the fused channel's own trajectory -- the channel that
   stayed near where the fusion was already pointing is the plausible one, and
   the one that jumped away is the suspect. That works because a single-sample
   corruption moves one channel instantly while the fusion's integrated state
   cannot, but it does mean the FIRST divergent sample is a coin flip, which is
   why the condition is reported rather than hidden.

   Degradation is deliberate throughout. One sensor stale: integrate the other
   alone, which costs sqrt(2) in noise but keeps running -- freezing instead
   would turn a single corrupted LSM frame into a dead output, the very failure
   the rejection path exists to prevent. Neither fresh: skip and count it.

   CONSUMPTION IS SEQUENCE-GUARDED, and that guard is what keeps this channel
   honest. Each sensor publishes a monotonically increasing pub_seq whenever it
   actually integrates, and this function records the last sequence it consumed
   from each. It integrates only when at least one sequence has advanced, so a
   sample can never be counted twice -- even if the caller runs it more often
   than the sensors produce.

   Without that, two independent failure modes both inflate the fused angle
   past its own inputs, which a plain average can never do:

     - The two gyros run on separate oscillators, so their DRDY edges drift.
       Occasionally two ticks of one fall between two ticks of the other, and a
       tick driven by the faster sensor would re-integrate the slower sensor's
       still-held sample, scaling that sensor's contribution by the clock ratio.
     - A rejected frame makes its sensor SKIP integration while a fused update
       keyed only on the DRDY flag would still integrate the stale held value.
       Over a rejection streak the fused channel keeps accumulating rotation
       that neither sensor accumulated.

   The held value of a sensor that has not produced a new sample is used as a
   zero-order hold, which is correct: it is a Riemann sum of that sensor's rate
   over this channel's own time grid, and the time grid is measured, so the
   total elapsed time is right regardless of how the ticks interleave. */
static void fused_update(Channel *fused, const Channel *a, const Channel *b,
                         const uint32_t cycle, const uint32_t hclk,
                         const uint32_t max_age_cycles)
{
  FusionVector gyroscope, accelerometer;
  uint8_t a_new, b_new, a_usable, b_usable;

  /* "new" = this sensor integrated a sample we have not consumed yet.
     "usable" = we have a value for it and it is not too old. A sensor can be
     usable without being new, and that is the zero-order hold case. */
  a_new = (uint8_t)(a->pub_seq != fused->consumed_seq_a);
  b_new = (uint8_t)(b->pub_seq != fused->consumed_seq_b);

  if ((a_new == 0u) && (b_new == 0u)) {
    /* Nothing to integrate. Guarding here is what makes double-counting
       impossible no matter how often the caller invokes this. */
    fused->fused_sources = 0u;
    fused->fused_stale++;
    return;
  }

  a_usable = (uint8_t)((a->pub_have != 0u) &&
                       ((uint32_t)(cycle - a->pub_cycle) <= max_age_cycles));
  b_usable = (uint8_t)((b->pub_have != 0u) &&
                       ((uint32_t)(cycle - b->pub_cycle) <= max_age_cycles));

  fused->fused_diverged = 0u;

  if ((a_usable != 0u) && (b_usable != 0u)) {
    const float disagree = rate_disagreement(a->pub_rate, b->pub_rate);
    if (disagree > fused->fused_disagree_dps) fused->fused_disagree_dps = disagree;
    fused->fused_last_disagree_dps = disagree;

    if (disagree <= FUSE_MAX_DISAGREE_DPS) {
      float error_a = 0.0f;
      float error_b = 0.0f;
      if (fused->have_previous != 0u) {
        error_a = rate_disagreement(a->pub_rate, fused->previous_rate);
        error_b = rate_disagreement(b->pub_rate, fused->previous_rate);
      }
      /* Fuse calibrated rates once, then integrate the single fused stream.
         A channel that suddenly disagrees with the recent trajectory loses
         confidence smoothly instead of causing an immediate 50/50 jump.
         Accelerometer fusion follows the same sensor confidence weights. */
      gyroscope = fuse_adaptive(a->pub_rate, b->pub_rate, error_a, error_b);
      accelerometer = fuse_adaptive(a->pub_accel, b->pub_accel,
                                    error_a, error_b);
      fused->fused_sources = 2u;
    } else {
      /* Too far apart to blend. Trust whichever agrees better with the
         trajectory this channel was already following; with no history yet
         (the very first sample) prefer a, the BMI088, since it is the board
         frame and the tighter-range sensor. */
      const Channel *chosen;
      if (fused->have_previous == 0u) {
        chosen = a;
      } else {
        const float da = rate_disagreement(a->pub_rate, fused->previous_rate);
        const float db = rate_disagreement(b->pub_rate, fused->previous_rate);
        chosen = (da <= db) ? a : b;
      }
      gyroscope = chosen->pub_rate;
      accelerometer = chosen->pub_accel;
      /* Reported as 1 source, not 2: the consumer must know this output came
         from a single sensor and carries no averaging benefit. */
      fused->fused_sources = 1u;
      fused->fused_diverged = 1u;
      fused->fused_diverge_count++;
    }
  } else if (a_usable != 0u) {
    gyroscope = a->pub_rate;
    accelerometer = a->pub_accel;
    fused->fused_sources = 1u;
  } else if (b_usable != 0u) {
    gyroscope = b->pub_rate;
    accelerometer = b->pub_accel;
    fused->fused_sources = 1u;
  } else {
    fused->fused_sources = 0u;
    fused->fused_stale++;
    return;
  }

  /* Mark consumed only after committing to integrate, so a skipped update does
     not silently drop the sample. */
  fused->consumed_seq_a = a->pub_seq;
  fused->consumed_seq_b = b->pub_seq;

  integrate(fused, gyroscope, accelerometer, cycle, hclk);
}

/* Publishes the most recent solved attitude. GyroApp_Run() writes these at
   200 Hz; the getters below let a timer, a control loop or the UART task read
   at whatever rate suits it. */
void GyroApp_GetBmiEuler(float *roll, float *pitch, float *yaw)
{
  if (roll != NULL) *roll = bmi.euler.angle.roll;
  if (pitch != NULL) *pitch = bmi.euler.angle.pitch;
  if (yaw != NULL) *yaw = bmi.euler.angle.yaw;
}

void GyroApp_GetLsmEuler(float *roll, float *pitch, float *yaw)
{
  if (roll != NULL) *roll = lsm.euler.angle.roll;
  if (pitch != NULL) *pitch = lsm.euler.angle.pitch;
  if (yaw != NULL) *yaw = lsm.euler.angle.yaw;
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
  if (roll != NULL) *roll = fused.euler.angle.roll;
  if (pitch != NULL) *pitch = fused.euler.angle.pitch;
  if (yaw != NULL) *yaw = fused.euler.angle.yaw;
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

/* Print one calibration result. GYRO is the offset handed to FusionBias, in
   mdps. ACCEL is the measured accelerometer offset in mg, and TILT converts it
   to the angle it would have caused, which is the number to compare against
   the roll/pitch the periodic line reports.

   TILT is derived from the same offset, so it is a sanity check on scale rather
   than an independent measurement: if roll/pitch after calibration still read
   close to TILT, the offset was not applied; if they read near zero, it was. */
static void report_calibration(const char *name, const Channel *channel)
{
  float ax = channel->accel_offset.axis.x;
  float ay = channel->accel_offset.axis.y;
  float az = channel->accel_offset.axis.z;
  char tilt[16], gz[16];

  /* FusionArcSin clamps to +-90 deg, so a gross offset cannot produce NaN the
     way a bare asinf would. Only the horizontal component tilts the solution;
     the Z component is a gain error and is reported separately. */
  fixed2(tilt, sizeof(tilt),
         FusionArcSin(sqrtf(ax * ax + ay * ay)) * (180.0f / (float)M_PI));
  fixed2(gz, sizeof(gz), az * 1000.0f);

  printf("CAL %s=%lu/%u %s MOVED=%lu\r\n",
         name, (unsigned long)channel->cal_samples, (unsigned)CAL_SAMPLES,
         channel->calibrated != 0u ? "OK" : "FAIL",
         (unsigned long)channel->cal_moved);
  printf("  GYRO mdps=%ld,%ld,%ld  ACCEL mg=%ld,%ld,%ld\r\n",
         (long)(channel->offset.axis.x * 1000.0f),
         (long)(channel->offset.axis.y * 1000.0f),
         (long)(channel->offset.axis.z * 1000.0f),
         (long)(ax * 1000.0f), (long)(ay * 1000.0f), (long)(az * 1000.0f));
  printf("  TILT=%s deg, Z gain error %s mg\r\n", tilt, gz);
  printf("    TILT is what this offset caused before correction, so roll and\r\n");
  printf("    pitch should now read near 0, and the BMI/LSM pair should agree\r\n");
  printf("    far better than the 0.37/1.28 deg split seen uncorrected.\r\n");
}

void GyroApp_Init(void)
{
  imu_status_t status = {0};
  BSP_UART_Init();
  BSP_IMU_Init();
  BSP_IMU_ReadStatus(&status);
  channel_init(&bmi, 0u, BMI_ALIGNMENT, BMI_GYRO_RANGE_DPS,
               (FusionVector){{1.0f, 1.0f, BMI_GYRO_Z_SCALE}});
  channel_init(&lsm, 1u, LSM_ALIGNMENT, LSM_GYRO_RANGE_DPS,
               (FusionVector){{1.0f, 1.0f, LSM_GYRO_Z_SCALE}});
  /* Averaging two sensors cannot exceed the wider of the two spans, so the
     tighter BMI range is the correct overrange basis here. Sensitivity is 1.0f
     because both inputs are already scaled; averaging two scale-corrected
     rates needs no further correction of its own. */
  channel_init(&fused, 0u, BMI_ALIGNMENT, BMI_GYRO_RANGE_DPS,
               (FusionVector){{1.0f, 1.0f, 1.0f}});
  fused.is_fused = 1u;
  printf("\r\n=== BMI088 / LSM6DSV16X Fusion AHRS ===\r\n");
  printf("Upstream Fusion unmodified. Project side: static offset calibration,\r\n");
  printf("  measured dt, and corrupted-frame rejection before the library.\r\n");
  printf("ID BMI_G=0x%02X BMI_A=0x%02X LSM=0x%02X\r\n",
         status.bmi088_gyro_chip_id, status.bmi088_accel_chip_id,
         status.lsm_who_am_i);
  printf("settings sampleRate=%ld Hz gain=0.5 NWU\r\n",
         (long)SAMPLE_RATE_HZ);
  printf("output RPY low-pass=%ld Hz (display only)\r\n",
         (long)OUTPUT_LPF_HZ);
  printf("input gyro low-pass=%ld Hz (sensor channels before AHRS/fusion)\r\n",
         (long)GYRO_INPUT_LPF_HZ);
  printf("input accel low-pass=%ld Hz (sensor channels before AHRS/fusion)\r\n",
         (long)ACCEL_INPUT_LPF_HZ);
  printf("  accelerationRejection=10 deg rejectionTimeout=5 s\r\n");
  /* gyroscopeRange is per channel now, because it sets Fusion's overrange
     threshold at 0.98 * range and the two sensors have different spans. */
  printf("  gyroscopeRange BMI=%ld LSM=%ld dps -> overrangeThreshold BMI=%ld\r\n",
         (long)BMI_GYRO_RANGE_DPS, (long)LSM_GYRO_RANGE_DPS,
         (long)(0.98f * BMI_GYRO_RANGE_DPS));
  printf("  LSM=%ld dps. PK must stay below both, else OV increments and each\r\n",
         (long)(0.98f * LSM_GYRO_RANGE_DPS));
  printf("  OV event pins heading to 0 for STARTUP_PERIOD (3 s).\r\n");
  printf("bias: static start-up offset + FusionBias run-time refinement\r\n");
  printf("  threshold=3 dps period=3 s\r\n");
  printf("fusion: base BMI=%ld%% LSM=%ld%%, adaptive scale=%ld dps, floor=%ld%%\r\n",
         (long)(FUSE_BMI_BASE_WEIGHT * 100.0f),
         (long)(FUSE_LSM_BASE_WEIGHT * 100.0f),
         (long)FUSE_INNOVATION_SCALE_DPS,
         (long)(FUSE_MIN_WEIGHT * 100.0f));
  printf("reject: step>%ld dps or cross>%ld dps, cross peer age<%ld ms\r\n",
         (long)MAX_STEP_DPS, (long)MAX_CROSS_DPS,
         (long)(CROSS_MAX_AGE_S * 1000.0f));
  printf("LSM axes remapped into the BMI board frame by FusionRemap (-Y+X+Z).\r\n");
  /* Both accelerometers must read back their intended filter, since a failed
     write leaves the ODR at the 5 Hz OSR4 default and no other symptom. */
  printf("LPF BMI gyro=23Hz accel_conf=%02X (want 89: 200Hz OSR4 = 10Hz)\r\n",
         status.bmi_accel_conf_readback);
  printf("    LSM gyro BW=27.3Hz accel CTRL8=%02X (want 40: ODR/20 = 10Hz)\r\n",
         status.lsm_ctrl8_readback);

  calibrate_channels();
  report_calibration("BMI", &bmi);
  report_calibration("LSM", &lsm);

  /* The banner above is printed with blocking printf through __io_putchar,
     and the run loop sends frames with BSP_UART_SendAsync. They cannot
     interleave: this all completes before the first frame is built. */
  printf("Output is now binary, 3 frames per tick at 100 Hz (fused, BMI, LSM).\r\n");
  printf("  Frame, 23 bytes little-endian:\r\n");
  printf("    [0..1]   0x5A 0xA5   header\r\n");
  printf("    [2]      channel     0=fused 1=BMI 2=LSM\r\n");
  printf("    [3..6]   roll  deg   float32\r\n");
  printf("    [7..10]  pitch deg   float32\r\n");
  printf("    [11..14] yaw   deg   float32, wrapped -180..+180\r\n");
  printf("    [15..18] yaw   deg   float32, UNWRAPPED total since start-up\r\n");
  printf("    [19]     status      bit0 calibrated, bit1 overrange occurred,\r\n");
  printf("                         bit2-3 sensors feeding the fused channel,\r\n");
  printf("                         bit4 the two gyros diverged: not averaged,\r\n");
  printf("                              the fused channel used ONE sensor alone\r\n");
  printf("    [20]     checksum    low byte of the sum of bytes 0..19\r\n");
  printf("    [21..22] 0x0D 0x0A   tail\r\n");
  printf("  Sync on the header, not the tail: 0x0D 0x0A can occur inside a float.\r\n");
  printf("  For multi-turn error read byte 15 (unwrapped total), end minus start.\r\n");
  printf("  The wrapped yaw at byte 11 cannot express several turns.\r\n");
  printf("  Status bit1 is sticky and is the one to act on: it means\r\n");
  printf("  FusionAhrsSetHeading(0) fired, which zeroes heading in a way the unwrap\r\n");
  printf("  cannot detect. The totals from that point are wrong -- discard the run,\r\n");
  printf("  do not try to correct it.\r\n");
  printf("Multi-turn error is dominated by SCALE, not drift: BMI tolerance is\r\n");
  printf("  +-1.0%% and LSM +-0.3%%, i.e. 18.0 and 5.4 deg over 1800 deg, versus\r\n");
  printf("  0.11 and 0.025 deg for offset drift. Set BMI/LSM_GYRO_Z_SCALE from\r\n");
  printf("  a measured five-turn result: new = old * true / (true + E).\r\n");
  printf("Yaw has no absolute reference on a 6-axis AHRS: residual drift is the\r\n");
  printf("  integral of whatever Z offset survives calibration.\r\n");
  BSP_IMU_ClearGyroSyncEvents();
  last_print_ms = HAL_GetTick();
}

/* Binary output frame, 23 bytes, little-endian. Chosen over the earlier text
   line because the text form was already close to the UART ceiling and could
   not carry the fused channel as well.

   offset  size  field
     0       2   header, 0x5A 0xA5
     2       1   channel: 0 = fused, 1 = BMI088, 2 = LSM6DSV16X
     3       4   roll, degrees, float32
     7       4   pitch, degrees, float32
    11       4   yaw, degrees, float32, wrapped to -180..+180
    15       4   yaw total, degrees, float32, unwrapped since start-up
    19       1   status: bit0 calibrated, bit1 overrange has occurred,
                     bit2-3 sensors contributing (fused channel only),
                     bit4 diverged -- the two gyros disagreed by more than
                     FUSE_MAX_DISAGREE_DPS so they were NOT averaged and the
                     fused channel used whichever matched its own trajectory.
                     bits 2-4 are meaningful only for the fused channel.
    20       1   checksum, low byte of the sum of bytes 0..19
    21       2   tail, 0x0D 0x0A

   Synchronise on the header, not the tail: the 0x0D 0x0A pair can occur inside
   a float. On a bad checksum, drop to the next 0x5A 0xA5.

   Bit1 of status is the one to act on. It is sticky, and it means
   FusionAhrsSetHeading(0) fired, which zeroes heading in a way the unwrap
   cannot detect -- the yaw total from that point is wrong and the measurement
   must be discarded rather than corrected.

   At 100 Hz for three channels this is 6900 B/s, about 60% of the 11520 B/s
   available at 115200 8N1. All three channels are sent every tick as one
   buffer: the alternative, one frame per tick round-robin, would deliver each
   channel at only 33 Hz. */
#define FRAME_HEADER_0      0x5Au
#define FRAME_HEADER_1      0xA5u
#define FRAME_TAIL_0        0x0Du
#define FRAME_TAIL_1        0x0Au
#define FRAME_LENGTH        23u
#define FRAME_CH_FUSED      0u
#define FRAME_CH_BMI        1u
#define FRAME_CH_LSM        2u

#define FRAME_STATUS_CALIBRATED   0x01u
#define FRAME_STATUS_OVERRANGE    0x02u
#define FRAME_STATUS_SOURCES_SHIFT 2u
#define FRAME_STATUS_SOURCES_MASK  0x0Cu
/* Set when the two gyros disagreed by more than FUSE_MAX_DISAGREE_DPS and the
   fused channel therefore used one sensor alone instead of their average. */
#define FRAME_STATUS_DIVERGED      0x10u

/* Fill one frame. The float fields are written byte by byte through a union
   rather than by casting the buffer, so the frame stays correctly packed on a
   target with strict alignment and does not depend on the host endianness of
   anything but the wire order defined here. */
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
  frame_put_float(&out[3], channel->euler.angle.roll);
  frame_put_float(&out[7], channel->euler.angle.pitch);
  frame_put_float(&out[11], channel->euler.angle.yaw);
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
  /* Three frames per tick, sent as one buffer so all channels leave at the
     same instant. Sending them one per tick round-robin would deliver each
     channel at only a third of the rate. */
  uint8_t frame_tx[FRAME_LENGTH * 3u];

  hclk = HAL_RCC_GetHCLKFreq();
  /* Each channel is checked against the other, so both rates must already be
     in the same frame: read_channel() remaps the LSM into the BMI board frame,
     which is what makes the per-axis comparison meaningful. */
  fused_age_cycles = (uint32_t)(CROSS_MAX_AGE_S * (float)hclk);
  if (BSP_IMU_TakeBmiGyroReady(&cycle) != 0u) {
    /* Drive the fused channel from whether a sensor ACTUALLY integrated, not
       from the DRDY flag. Keying on the flag made the fused channel integrate
       on ticks where BMI had rejected its frame, so it accumulated samples
       neither sensor did. STARTUP_PERIOD counts samples, not seconds, so the
       three then left the heading-pinned startup window at different wall-clock
       instants and each discarded a different amount of real rotation -- which
       is how the fused angle came to exceed both of its inputs. */
    if (channel_update(&bmi, &lsm, cycle, hclk) != 0u) {
      fused_cycle = cycle;
      fused_pending = 1u;
    }
  }
  if (BSP_IMU_TakeLsmGyroReady(&cycle) != 0u) {
    if (channel_update(&lsm, &bmi, cycle, hclk) != 0u) {
      /* LSM must be able to drive the fused channel too. It could not before,
         so whenever the two clocks drifted such that two BMI ticks fell between
         two LSM ticks, one LSM sample was consumed twice and the other zero
         times -- weighting LSM by the clock ratio instead of by one half. */
      fused_cycle = cycle;
      fused_pending = 1u;
    }
  }

  /* Run once per loop iteration, after both sensors, using the DRDY cycle of
     whichever sensor last integrated. That keeps sample_period() on a sensor's
     clock rather than the loop rate: the fused channel inherits the frame clock
     instead of inventing one, which matters because jitter in the loop (UART
     work) is not jitter in the rotation. fused_update() is additionally
     sequence-guarded, so a sample it has already consumed is never integrated
     twice even if this runs more often than the sensors produce. */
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
