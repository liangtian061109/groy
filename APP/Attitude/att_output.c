#include "att_output.h"

#include <math.h>
#include <string.h>

/* 200 Hz 下 500 帧 ≈ 2.5 s（与 H7 1.2 kHz 下 3000 帧 ≈ 2.5 s 一致） */
#define ATT_ZERO_WARMUP_FRAMES 500u
#define ATT_ZERO_CALIB_SAMPLES 200u
#define ATT_ZERO_TRACK_TAU     10.0f

static float Att_Wrap180(float deg)
{
  deg = fmodf(deg + 180.0f, 360.0f);
  if (deg < 0.0f) {
    deg += 360.0f;
  }
  return deg - 180.0f;
}

static void Att_Unwrap_Yaw(Att_Output *out, float yaw_deg)
{
  if (out->yaw_started == 0u) {
    out->yaw_prev = yaw_deg;
    out->yaw_unwrapped = yaw_deg;
    out->yaw_started = 1u;
    return;
  }

  float d = yaw_deg - out->yaw_prev;
  if (d > 180.0f) {
    d -= 360.0f;
  } else if (d < -180.0f) {
    d += 360.0f;
  }

  out->yaw_unwrapped += d;
  out->yaw_prev = yaw_deg;
}

static void Att_Zero_Update(Att_Output *out, float roll_deg, float pitch_deg,
                            uint8_t rest, float dt)
{
  if (out->zero_ready == 0u) {
    if ((out->frame_count >= ATT_ZERO_WARMUP_FRAMES) && (rest != 0u)) {
      out->zero_sum[0] += roll_deg;
      out->zero_sum[1] += pitch_deg;
      out->zero_sum[2] += out->yaw_unwrapped;
      out->zero_count++;

      if (out->zero_count >= ATT_ZERO_CALIB_SAMPLES) {
        const float inv = (float)out->zero_count;
        out->roll_zero_deg = out->zero_sum[0] / inv;
        out->pitch_zero_deg = out->zero_sum[1] / inv;
        out->yaw_zero_deg = out->zero_sum[2] / inv;
        out->zero_progress = 100u;
        out->zero_ready = 1u;
      } else {
        out->zero_progress =
            (uint8_t)((out->zero_count * 100u) / ATT_ZERO_CALIB_SAMPLES);
      }
    } else {
      out->zero_count = 0u;
      out->zero_sum[0] = 0.0f;
      out->zero_sum[1] = 0.0f;
      out->zero_sum[2] = 0.0f;
      out->zero_progress = 0u;
    }

    out->roll_deg = 0.0f;
    out->pitch_deg = 0.0f;
    out->yaw_deg = 0.0f;
    out->yaw_total_deg = 0.0f;
    return;
  }

  if (rest != 0u) {
    const float alpha = dt / (ATT_ZERO_TRACK_TAU + dt);
    out->roll_zero_deg += alpha * (roll_deg - out->roll_zero_deg);
    out->pitch_zero_deg += alpha * (pitch_deg - out->pitch_zero_deg);
  }

  out->roll_deg = roll_deg - out->roll_zero_deg;
  out->pitch_deg = pitch_deg - out->pitch_zero_deg;
  out->yaw_total_deg = out->yaw_unwrapped - out->yaw_zero_deg;
  out->yaw_deg = Att_Wrap180(out->yaw_total_deg);
}

void Att_Output_Init(Att_Output *out)
{
  if (out == NULL) {
    return;
  }
  memset(out, 0, sizeof(Att_Output));
}

void Att_Output_Update(Att_Output *out, float roll_deg, float pitch_deg,
                       float yaw_deg, uint8_t rest, float dt)
{
  if (out == NULL) {
    return;
  }

  out->frame_count++;
  Att_Unwrap_Yaw(out, yaw_deg);
  Att_Zero_Update(out, roll_deg, pitch_deg, rest, dt);
}
