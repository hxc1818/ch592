/*******************************************************************************
 * File Name   : madgwick_ahrs.h
 * Description : On-chip 6-DOF Madgwick AHRS + automatic stationary gyro zero-bias
 *               calibration & temperature drift tracking for CH592F TX.
 *******************************************************************************/

#ifndef __MADGWICK_AHRS_H__
#define __MADGWICK_AHRS_H__

#include <stdint.h>

typedef struct
{
    float qw;
    float qx;
    float qy;
    float qz;

    float gx_bias;
    float gy_bias;
    float gz_bias;

    float gx_acc;
    float gy_acc;
    float gz_acc;
    float ax_acc;
    float ay_acc;
    float az_acc;

    uint16_t cal_count;
    uint16_t still_count;
    uint8_t  calibrated;
} madgwick_state_t;

void madgwick_init(madgwick_state_t *st);

/* Trigger fresh stationary gyro zero-bias calibration. */
void madgwick_recalibrate(madgwick_state_t *st);

/* Run one 6-DOF fusion step from raw BMI270/BMI220 counts (+/-8g, +/-2000dps). */
void madgwick_update_raw(madgwick_state_t *st,
                         int16_t ax_raw, int16_t ay_raw, int16_t az_raw,
                         int16_t gx_raw, int16_t gy_raw, int16_t gz_raw,
                         float dt_sec);

/* Pack unit quaternion into Q15 int16_t (32767 = 1.0). */
void madgwick_get_q15(const madgwick_state_t *st,
                      int16_t *qw, int16_t *qx, int16_t *qy, int16_t *qz);

#endif /* __MADGWICK_AHRS_H__ */
