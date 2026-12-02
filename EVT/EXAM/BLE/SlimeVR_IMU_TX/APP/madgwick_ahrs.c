/*******************************************************************************
 * File Name   : madgwick_ahrs.c
 * Description : On-chip 6-DOF Madgwick AHRS executed in SRAM (__HIGH_CODE)
 *               on CH592F at full 1600Hz IMU rate.
 *******************************************************************************/

#include "CH59x_common.h"
#include "madgwick_ahrs.h"
#include <string.h>

#define ACC_INV_SCALE       (1.0f / 4096.0f)
#define GYR_RAD_SCALE       (0.017453292519943295f / 16.384f)
#define MADGWICK_BETA       0.045f

#define CAL_STILL_LSB       40      /* ~2.4 deg/s stationary threshold */
#define CAL_TARGET_SAMPLES  400u    /* ~0.25s @ 1600Hz */
#define DRIFT_STILL_LSB     18      /* ~1.1 deg/s online drift tracking */
#define DRIFT_HOLD_SAMPLES  800u    /* ~0.5s stationary before online bias nudge */
#define DRIFT_EMA_ALPHA     0.0005f

__HIGH_CODE
static inline int16_t i16_abs(int16_t v)
{
    return (v < 0) ? (int16_t)(-v) : v;
}

__HIGH_CODE
static inline float fast_inv_sqrt(float x)
{
    if(x <= 0.0f)
    {
        return 0.0f;
    }
    union {
        float    f;
        uint32_t i;
    } u;
    float halfx = 0.5f * x;
    u.f = x;
    u.i = 0x5f3759dfu - (u.i >> 1);
    u.f = u.f * (1.5f - (halfx * u.f * u.f));
    u.f = u.f * (1.5f - (halfx * u.f * u.f));
    return u.f;
}

/* Align initial quaternion with measured gravity vector (+Z = up) */
static void init_quat_from_gravity(madgwick_state_t *st, float ax, float ay, float az)
{
    float norm_inv = fast_inv_sqrt(ax * ax + ay * ay + az * az);
    if(norm_inv <= 0.0f)
    {
        st->qw = 1.0f; st->qx = 0.0f; st->qy = 0.0f; st->qz = 0.0f;
        return;
    }

    /* Normalized measured gravity direction in sensor frame (target is [0, 0, 1]) */
    float nx = ax * norm_inv;
    float ny = ay * norm_inv;
    float nz = az * norm_inv;

    /* Half-angle rotation from v1=[nx, ny, nz] to v2=[0, 0, 1]:
     * cross(v1, v2) = [ny, -nx, 0], dot(v1, v2) = nz */
    if(nz < -0.9995f)
    {
        /* Upside down (180 deg around X) */
        st->qw = 0.0f; st->qx = 1.0f; st->qy = 0.0f; st->qz = 0.0f;
        return;
    }

    float qw = 1.0f + nz;
    float qx = ny;
    float qy = -nx;
    float qz = 0.0f;
    float q_inv = fast_inv_sqrt(qw * qw + qx * qx + qy * qy);
    st->qw = qw * q_inv;
    st->qx = qx * q_inv;
    st->qy = qy * q_inv;
    st->qz = qz * q_inv;
}

void madgwick_init(madgwick_state_t *st)
{
    memset(st, 0, sizeof(*st));
    st->qw = 1.0f;
}

void madgwick_recalibrate(madgwick_state_t *st)
{
    st->cal_count = 0;
    st->still_count = 0;
    st->calibrated = 0;
    st->gx_acc = 0.0f;
    st->gy_acc = 0.0f;
    st->gz_acc = 0.0f;
    st->ax_acc = 0.0f;
    st->ay_acc = 0.0f;
    st->az_acc = 0.0f;
}

__HIGH_CODE
void madgwick_update_raw(madgwick_state_t *st,
                         int16_t ax_raw, int16_t ay_raw, int16_t az_raw,
                         int16_t gx_raw, int16_t gy_raw, int16_t gz_raw,
                         float dt_sec)
{
    float ax = (float)ax_raw * ACC_INV_SCALE;
    float ay = (float)ay_raw * ACC_INV_SCALE;
    float az = (float)az_raw * ACC_INV_SCALE;
    float gx = (float)gx_raw * GYR_RAD_SCALE;
    float gy = (float)gy_raw * GYR_RAD_SCALE;
    float gz = (float)gz_raw * GYR_RAD_SCALE;

    /* Initial stationary gyro zero-bias calibration */
    if(!st->calibrated)
    {
        if(i16_abs(gx_raw) < CAL_STILL_LSB &&
           i16_abs(gy_raw) < CAL_STILL_LSB &&
           i16_abs(gz_raw) < CAL_STILL_LSB)
        {
            st->gx_acc += gx;
            st->gy_acc += gy;
            st->gz_acc += gz;
            st->ax_acc += ax;
            st->ay_acc += ay;
            st->az_acc += az;
            st->cal_count++;

            if(st->cal_count >= CAL_TARGET_SAMPLES)
            {
                float inv_n = 1.0f / (float)CAL_TARGET_SAMPLES;
                st->gx_bias = st->gx_acc * inv_n;
                st->gy_bias = st->gy_acc * inv_n;
                st->gz_bias = st->gz_acc * inv_n;
                init_quat_from_gravity(st, st->ax_acc * inv_n, st->ay_acc * inv_n, st->az_acc * inv_n);
                st->calibrated = 1;
            }
        }
        else
        {
            /* Reset window if user moved the tracker before calibration finished */
            madgwick_recalibrate(st);
        }
        return;
    }

    /* Slow online temperature-drift tracking when completely stationary */
    float gxb = gx - st->gx_bias;
    float gyb = gy - st->gy_bias;
    float gzb = gz - st->gz_bias;

    if(i16_abs(gx_raw) < DRIFT_STILL_LSB &&
       i16_abs(gy_raw) < DRIFT_STILL_LSB &&
       i16_abs(gz_raw) < DRIFT_STILL_LSB)
    {
        if(st->still_count < DRIFT_HOLD_SAMPLES)
        {
            st->still_count++;
        }
        else
        {
            st->gx_bias += DRIFT_EMA_ALPHA * gxb;
            st->gy_bias += DRIFT_EMA_ALPHA * gyb;
            st->gz_bias += DRIFT_EMA_ALPHA * gzb;
            gxb = gx - st->gx_bias;
            gyb = gy - st->gy_bias;
            gzb = gz - st->gz_bias;
        }
    }
    else
    {
        st->still_count = 0;
    }

    /* 6-DOF Madgwick AHRS update */
    float q0 = st->qw, q1 = st->qx, q2 = st->qy, q3 = st->qz;

    float qDot1 = 0.5f * (-q1 * gxb - q2 * gyb - q3 * gzb);
    float qDot2 = 0.5f * ( q0 * gxb + q2 * gzb - q3 * gyb);
    float qDot3 = 0.5f * ( q0 * gyb - q1 * gzb + q3 * gxb);
    float qDot4 = 0.5f * ( q0 * gzb + q1 * gyb - q2 * gxb);

    float aSq = ax * ax + ay * ay + az * az;
    if(aSq > 0.01f)
    {
        float invA = fast_inv_sqrt(aSq);
        ax *= invA;
        ay *= invA;
        az *= invA;

        float _2q0 = 2.0f * q0, _2q1 = 2.0f * q1, _2q2 = 2.0f * q2, _2q3 = 2.0f * q3;
        float _4q0 = 4.0f * q0, _4q1 = 4.0f * q1, _4q2 = 4.0f * q2;
        float _8q1 = 8.0f * q1, _8q2 = 8.0f * q2;
        float q0q0 = q0 * q0, q1q1 = q1 * q1, q2q2 = q2 * q2, q3q3 = q3 * q3;

        float s0 = _4q0 * q2q2 + _2q2 * ax + _4q0 * q1q1 - _2q1 * ay;
        float s1 = _4q1 * q3q3 - _2q3 * ax + 4.0f * q0q0 * q1 - _2q0 * ay - _4q1 + _8q1 * q1q1 + _8q1 * q2q2 + _4q1 * az;
        float s2 = 4.0f * q0q0 * q2 + _2q0 * ax + _4q2 * q3q3 - _2q3 * ay - _4q2 + _8q2 * q1q1 + _8q2 * q2q2 + _4q2 * az;
        float s3 = 4.0f * q1q1 * q3 - _2q1 * ax + 4.0f * q2q2 * q3 - _2q2 * ay;

        float sSq = s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3;
        if(sSq > 0.0f)
        {
            float invS = MADGWICK_BETA * fast_inv_sqrt(sSq);
            qDot1 -= s0 * invS;
            qDot2 -= s1 * invS;
            qDot3 -= s2 * invS;
            qDot4 -= s3 * invS;
        }
    }

    q0 += qDot1 * dt_sec;
    q1 += qDot2 * dt_sec;
    q2 += qDot3 * dt_sec;
    q3 += qDot4 * dt_sec;

    float qInv = fast_inv_sqrt(q0 * q0 + q1 * q1 + q2 * q2 + q3 * q3);
    if(qInv > 0.0f)
    {
        st->qw = q0 * qInv;
        st->qx = q1 * qInv;
        st->qy = q2 * qInv;
        st->qz = q3 * qInv;
    }
}

__HIGH_CODE
static inline int16_t float_to_q15(float v)
{
    float scaled = v * 32767.0f;
    if(scaled >= 32767.0f) return 32767;
    if(scaled <= -32767.0f) return -32767;
    return (int16_t)((scaled >= 0.0f) ? (scaled + 0.5f) : (scaled - 0.5f));
}

__HIGH_CODE
void madgwick_get_q15(const madgwick_state_t *st,
                      int16_t *qw, int16_t *qx, int16_t *qy, int16_t *qz)
{
    *qw = float_to_q15(st->qw);
    *qx = float_to_q15(st->qx);
    *qy = float_to_q15(st->qy);
    *qz = float_to_q15(st->qz);
}
