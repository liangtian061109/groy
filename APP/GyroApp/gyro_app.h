#ifndef GYRO_APP_H
#define GYRO_APP_H

#include <stdint.h>

void GyroApp_Init(void);
void GyroApp_Run(void);

/* Attitude getters. GyroApp_Run() publishes into the channel state on every
   accepted sample (200 Hz); these read the most recent published value, so a
   timer, a control loop or the UART task can poll at any rate it likes without
   driving the solver itself.

   Both sensors are solved independently. "bmi" is the BMI088 channel and
   "lsm" the LSM6DSV16X channel, remapped into the same board frame, so the
   two are directly comparable. Angles are degrees; yaw is -180..+180 and is
   not unwrapped.

   Values are floats written by the main loop. On Cortex-M4 a 32-bit aligned
   load is atomic, so a reader in a higher-priority context sees either the
   previous or the current value, never a torn one -- but it can see roll from
   one sample and yaw from the next. Read all three inside a critical section
   if they must be mutually consistent. */

/** BMI088 channel roll, pitch, yaw in degrees. */
void GyroApp_GetBmiEuler(float *roll, float *pitch, float *yaw);

/** LSM6DSV16X channel roll, pitch, yaw in degrees, board frame. */
void GyroApp_GetLsmEuler(float *roll, float *pitch, float *yaw);

/** Total yaw in degrees since start-up, unwrapped past +-180, for multi-turn
    testing. GetBmiEuler/GetLsmEuler return the library's wrapped -180..+180,
    which cannot express five turns of accumulated rotation.

    Read this together with the overrange counter: an overrange event pins
    heading to zero, which this cannot detect, so a nonzero counter means the
    total is wrong and the measurement must be discarded rather than corrected.

    Returns a double because it accumulates without bound. A float32 would keep
    0.01 deg resolution to about 65536 deg (182 turns), so it is ample for a
    five-turn test; the double is for repeated testing that never resets, and
    costs nothing here. */
double GyroApp_GetBmiContinuousYaw(void);
double GyroApp_GetLsmContinuousYaw(void);

/** The fused solution: the average of the two gyros, integrated by its own
    AHRS. This is the channel to read for normal use.

    Averaging happens on the rates, not on the two quaternions, because that is
    where the independent error lives -- each sensor has its own zero-rate
    offset and its own white noise, and averaging two uncorrelated sources cuts
    both by sqrt(2). It runs no FusionBias of its own; both inputs are already
    bias-corrected by their own channel. */
void GyroApp_GetFusedEuler(float *roll, float *pitch, float *yaw);
double GyroApp_GetFusedContinuousYaw(void);

/** How many sensors fed the most recent fused update: 2 when both had a fresh
    sample, 1 when only one did (the fused channel keeps running on it rather
    than freezing), 0 when neither did and the update was skipped. Also
    available in the status byte of the output frame. */
uint8_t GyroApp_GetFusedSources(void);

/** Largest number of consecutive frames either channel rejected. A large and
    growing value while the angles freeze means that channel has latched out:
    the step test compares against the last accepted frame, so a fault lasting
    many samples keeps the reference stale. Zero or single digits is normal. */
void GyroApp_GetRejectStreaks(uint32_t *bmi, uint32_t *lsm);

/** Returns 1 once both channels have completed static offset calibration. */
uint8_t GyroApp_IsCalibrated(void);

/** Diagnostic counters. Any of the pointers may be NULL.
    rejected: frames dropped by the corruption step/cross tests.
    overrange: Fusion overrange recoveries, each of which pins heading to zero
    for STARTUP_PERIOD (3 s) in the no-magnetometer path. This is the counter
    that explained the LSM yaw resets, so a rising value means a corrupted
    frame still got through. */
void GyroApp_GetDiagnostics(uint32_t *bmi_updates, uint32_t *lsm_updates,
                            uint32_t *bmi_rejected, uint32_t *lsm_rejected,
                            uint32_t *bmi_overrange, uint32_t *lsm_overrange);

#endif
