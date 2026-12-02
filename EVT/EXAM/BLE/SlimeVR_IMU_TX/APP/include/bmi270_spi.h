/*******************************************************************************
 * File Name   : bmi270_spi.h
 * Description : High-speed 10MHz SPI0 driver for Bosch BMI270 on CH592F
 *               Pinout:
 *                 PA12 -> SPI0_CS   (BMI270 CSB)
 *                 PA13 -> SPI0_SCK  (BMI270 SCx)
 *                 PA14 -> SPI0_MOSI (BMI270 SDx)
 *                 PA15 -> SPI0_MISO (BMI270 SDO)
 *                 PA5  -> IMU_INT1  (BMI270 INT1, DRDY active-high push-pull)
 *******************************************************************************/

#ifndef __BMI270_SPI_H__
#define __BMI270_SPI_H__

#include <stdint.h>

typedef struct
{
    int16_t ax;
    int16_t ay;
    int16_t az;
    int16_t gx;
    int16_t gy;
    int16_t gz;
} bmi270_raw_t;

/* Initialize SPI0 (10MHz) + BMI270 + upload official 8KB config + 1600Hz ODR.
 * Returns 0 on success, negative error code on failure. */
int bmi270_init(void);

/* Returns non-zero when BMI270 INT1 (PA5) indicates new data ready. */
uint8_t bmi270_drdy(void);

/* Fast 12-byte burst read of ACC + GYR raw data (0x0C..0x17). */
void bmi270_read_raw(bmi270_raw_t *out);

/* Diagnostic getters populated during bmi270_init(). */
uint8_t bmi270_get_chip_id(void);
uint8_t bmi270_get_internal_status(void);

#endif /* __BMI270_SPI_H__ */
