/*******************************************************************************
 * File Name   : imu_rf_protocol.h
 * Description : Shared 2.4GHz proprietary RF protocol between SlimeVR CH592F
 *               IMU transmitter (with on-chip AHRS) and CH592F USB CDC receiver.
 *******************************************************************************/

#ifndef __IMU_RF_PROTOCOL_H__
#define __IMU_RF_PROTOCOL_H__

#include <stdint.h>

/* 2.4GHz RF_PHY shared link parameters (TX and RX must match exactly) */
#define IMU_RF_ACCESS_ADDR      0x71764129UL
#define IMU_RF_CRC_INIT         0x555555UL
#define IMU_RF_CHANNEL          39          /* BLE ch39 = 2480 MHz (above Wi-Fi ch1-11) */
#define IMU_RF_FREQ_KHZ         2480000UL
#define IMU_RF_PKT_TYPE         0xAA

#define IMU_PKT_MAGIC           0xA5
#define IMU_STATUS_IMU_OK       (1u << 0)
#define IMU_STATUS_DRDY_SYNC    (1u << 1)
#define IMU_STATUS_QUAT_OK      (1u << 2)   /* On-chip AHRS calibrated & valid */

/* 32-byte packed binary RF payload (~170 us on air at 2Mbps PHY) */
typedef struct __attribute__((packed))
{
    uint8_t  magic;       /* 0xA5 frame header */
    uint8_t  flags;       /* Reserved / flags (0) */
    uint16_t seq;         /* Monotonic packet counter */
    uint32_t tracker_uid; /* Unique ID derived from CH592 hardware 6-byte MAC */
    int16_t  ax;          /* Accel X raw (+/-8g -> 4096 LSB/g) */
    int16_t  ay;          /* Accel Y raw */
    int16_t  az;          /* Accel Z raw */
    int16_t  gx;          /* Gyro  X raw (+/-2000dps -> 16.384 LSB/dps) */
    int16_t  gy;          /* Gyro  Y raw */
    int16_t  gz;          /* Gyro  Z raw */
    int16_t  qw;          /* Fused unit quaternion W (Q15: 32767 = 1.0) */
    int16_t  qx;          /* Fused unit quaternion X (Q15) */
    int16_t  qy;          /* Fused unit quaternion Y (Q15) */
    int16_t  qz;          /* Fused unit quaternion Z (Q15) */
    uint16_t vbat_mv;     /* Battery voltage in mV (e.g. 4080 = 4.08V) */
    uint8_t  status;      /* Bitmask: IMU_STATUS_* */
    uint8_t  reserved;    /* Reserved (0) */
} imu_rf_pkt_t;

/* 36-byte USB CDC binary frame forwarded from receiver to PC */
typedef struct __attribute__((packed))
{
    uint8_t      sync0;   /* 0xAA */
    uint8_t      sync1;   /* 0x55 */
    imu_rf_pkt_t pkt;     /* 32-byte RF payload */
    int8_t       rssi;    /* RF RSSI in dBm */
    uint8_t      xor_chk; /* XOR checksum over pkt + rssi */
} imu_usb_frame_t;

#endif /* __IMU_RF_PROTOCOL_H__ */
