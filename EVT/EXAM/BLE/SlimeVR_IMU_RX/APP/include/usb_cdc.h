/*******************************************************************************
 * File Name   : usb_cdc.h
 * Description : Driverless USB CDC-ACM virtual serial port for CH592F.
 *******************************************************************************/

#ifndef __USB_CDC_H__
#define __USB_CDC_H__

#include <stdint.h>

/* Initialize USB Device in CDC-ACM mode (EP1 Bulk IN/OUT, EP4 Int IN). */
void usb_cdc_init(void);

/* Non-blocking enqueue into 2KB TX ring buffer (safe to call from ISR/main). */
uint8_t usb_cdc_write(const uint8_t *data, uint16_t len);

/* Flush pending TX ring buffer bytes to USB EP1 IN when ready. */
void usb_cdc_poll(void);

/* Pop 1 received command byte from host if available (returns 1 if read, 0 if empty). */
uint8_t usb_cdc_read_byte(uint8_t *out);

/* Non-zero when USB is configured by host. */
uint8_t usb_cdc_is_ready(void);

#endif /* __USB_CDC_H__ */
