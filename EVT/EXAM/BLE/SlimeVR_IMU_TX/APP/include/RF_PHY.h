/*******************************************************************************
 * File Name   : RF_PHY.h
 * Description : High-speed 2.4GHz proprietary RF IMU transmitter interface.
 *******************************************************************************/

#ifndef __RF_PHY_H__
#define __RF_PHY_H__

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define LLE_MODE_ORIGINAL_RX       (0x80)

extern void RF_Init(void);
extern void RF_ImuTxPoll(void);

#ifdef __cplusplus
}
#endif

#endif /* __RF_PHY_H__ */
