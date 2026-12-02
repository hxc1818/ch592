/*******************************************************************************
 * File Name   : imu_rf_protocol.h
 * Description : Shared 2.4GHz proprietary RF protocol between SlimeVR CH592F
 *               IMU transmitter and CH592F USB dongle receiver.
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

/* Tracker node identifier (change per tracker: 0, 1, 2, ...) */
#ifndef IMU_NODE_ID
#define IMU_NODE_ID             0
#endif

#define IMU_PKT_MAGIC           0xA5
#define IMU_STATUS_IMU_OK       (1u << 0)
#define IMU_STATUS_DRDY_SYNC    (1u << 1)

/* 20-byte packed binary payload (~120 us on air at 2Mbps PHY) */
typedef struct __attribute__((packed))
{
    uint8_t  magic;      /* 0xA5 frame header */
    uint8_t  node_id;    /* Tracker ID (0..15) */
    uint16_t seq;        /* Monotonic packet counter for loss & rate tracking */
    int16_t  ax;         /* Accel X raw (+/-8g  -> 4096 LSB/g) */
    int16_t  ay;         /* Accel Y raw */
    int16_t  az;         /* Accel Z raw */
    int16_t  gx;         /* Gyro  X raw (+/-2000dps -> 16.384 LSB/dps) */
    int16_t  gy;         /* Gyro  Y raw */
    int16_t  gz;         /* Gyro  Z raw */
    uint16_t vbat_mv;    /* Battery voltage in mV (e.g. 4080 = 4.08V) */
    uint8_t  status;     /* Bitmask: IMU_STATUS_* */
    uint8_t  reserved;   /* Reserved (0) */
} imu_rf_pkt_t;

#endif /* __IMU_RF_PROTOCOL_H__ */
