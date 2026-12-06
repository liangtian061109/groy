#ifndef ATT_OUTPUT_H
#define ATT_OUTPUT_H

#include <stdint.h>

/* 移植自 H7 工程 att_output：姿态后处理
 *   1. yaw 展开 —— atan2 结果恒在 ±180，连续转圈会跳
 *   2. 零位标定 —— 上电暖机后静止采 200 帧取平均，之后静止时追踪 roll/pitch 温漂
 */

typedef struct {
  /* 跨帧内部状态 */
  uint32_t frame_count;
  uint32_t zero_count;
  float zero_sum[3];    /* [0]=roll [1]=pitch [2]=yaw */
  float yaw_prev;
  float yaw_unwrapped;
  uint8_t yaw_started;

  /* 零位基准（度） */
  float roll_zero_deg;
  float pitch_zero_deg;
  float yaw_zero_deg;
  uint8_t zero_progress;
  uint8_t zero_ready;

  /* 最终输出（度） */
  float roll_deg;
  float pitch_deg;
  float yaw_deg;        /* 归一化到 [-180, +180] */
  float yaw_total_deg;  /* 展开后的连续 yaw */
} Att_Output;

void Att_Output_Init(Att_Output *out);

/* 每帧调用：roll/pitch/yaw 单位为度（yaw 为 ±180 范围），rest 为 1 表示静止。 */
void Att_Output_Update(Att_Output *out, float roll_deg, float pitch_deg,
                       float yaw_deg, uint8_t rest, float dt);

#endif
