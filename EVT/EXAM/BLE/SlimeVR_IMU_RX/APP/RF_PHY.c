/*******************************************************************************
 * File Name   : RF_PHY.c
 * Description : High-speed 2.4GHz (2Mbps) proprietary RF IMU receiver for
 *               CH592F USB dongle -> streams packets over USB CDC-ACM to PC.
 *
 *               Host commands over USB COM port:
 *                 'b' -> Binary mode (28-byte imu_usb_frame_t @ full rate, default)
 *                 't' -> Human-readable text mode (throttled ~32Hz for serial monitor)
 *******************************************************************************/

#include "CONFIG.h"
#include "RF_PHY.h"
#include "imu_rf_protocol.h"
#include "usb_cdc.h"
#include <stdio.h>
#include <string.h>

#define SBP_RF_REARM_RX_EVT     (1u << 2)
#define SBP_RF_USB_TEXT_EVT     (1u << 5)

static uint8_t            s_task_id = 0;
static uint8_t            s_rx_dummy_tx[4] = {0};
static volatile uint8_t   s_text_mode = 0;  /* 0 = binary (full speed), 1 = ASCII text */
static volatile uint8_t   s_rearm_needed = 0;

/* Latest packet snapshot for throttled text-mode printing */
static volatile uint8_t      s_text_pending = 0;
static volatile int8_t       s_text_rssi = 0;
static imu_rf_pkt_t          s_text_pkt;
static uint16_t              s_text_div = 0;

__HIGH_CODE
static void RF_2G4StatusCallBack(uint8_t sta, uint8_t crc, uint8_t *rxBuf)
{
    if(sta == RX_MODE_RX_DATA)
    {
        if(crc == 0 && rxBuf[1] == sizeof(imu_rf_pkt_t))
        {
            const imu_rf_pkt_t *pkt = (const imu_rf_pkt_t *)&rxBuf[2];
            if(pkt->magic == IMU_PKT_MAGIC)
            {
                int8_t rssi = (int8_t)rxBuf[0];

                if(!s_text_mode)
                {
                    imu_usb_frame_t frame;
                    frame.sync0 = 0xAA;
                    frame.sync1 = 0x55;
                    memcpy(&frame.pkt, pkt, sizeof(imu_rf_pkt_t));
                    frame.rssi = rssi;

                    const uint8_t *p = (const uint8_t *)&frame.pkt;
                    uint8_t x = 0;
                    for(uint8_t i = 0; i < sizeof(imu_rf_pkt_t) + 1u; i++)
                    {
                        x ^= p[i];
                    }
                    frame.xor_chk = x;
                    usb_cdc_write((const uint8_t *)&frame, sizeof(frame));
                }
                else
                {
                    s_text_div++;
                    if(s_text_div >= 50u)
                    {
                        s_text_div = 0;
                        memcpy(&s_text_pkt, pkt, sizeof(imu_rf_pkt_t));
                        s_text_rssi = rssi;
                        s_text_pending = 1;
                    }
                }
            }
        }
        s_rearm_needed = 1;
        tmos_set_event(s_task_id, SBP_RF_REARM_RX_EVT);
    }
}

static uint16_t RF_ProcessEvent(uint8_t task_id, uint16_t events)
{
    if(events & SYS_EVENT_MSG)
    {
        uint8_t *pMsg = tmos_msg_receive(task_id);
        if(pMsg != NULL)
        {
            tmos_msg_deallocate(pMsg);
        }
        return (events ^ SYS_EVENT_MSG);
    }

    if(events & SBP_RF_REARM_RX_EVT)
    {
        if(s_rearm_needed)
        {
            s_rearm_needed = 0;
            RF_Shut();
            RF_Rx(s_rx_dummy_tx, 1, 0xFF, 0xFF);
        }
        return (events ^ SBP_RF_REARM_RX_EVT);
    }

    return 0;
}

void RF_Init(void)
{
    uint8_t    state;
    rfConfig_t rf_cfg;

    tmos_memset(&rf_cfg, 0, sizeof(rfConfig_t));
    s_task_id = TMOS_ProcessEventRegister(RF_ProcessEvent);

    rf_cfg.accessAddress = IMU_RF_ACCESS_ADDR;
    rf_cfg.CRCInit       = IMU_RF_CRC_INIT;
    rf_cfg.Channel       = IMU_RF_CHANNEL;
    rf_cfg.Frequency     = IMU_RF_FREQ_KHZ;
    rf_cfg.LLEMode       = LLE_MODE_BASIC | LLE_MODE_PHY_2M | LLE_MODE_EX_CHANNEL;
    rf_cfg.rfStatusCB    = RF_2G4StatusCallBack;
    rf_cfg.RxMaxlen      = 64;

    state = RF_Config(&rf_cfg);
    PRINT("RX RF_Config(2Mbps, %lu kHz, AA=0x%08lX) -> %u\n",
          (unsigned long)rf_cfg.Frequency,
          (unsigned long)rf_cfg.accessAddress,
          state);

    state = RF_Rx(s_rx_dummy_tx, 1, 0xFF, 0xFF);
    PRINT("RF_Rx start -> %u\n", state);
}

__HIGH_CODE
void RF_ImuRxPoll(void)
{
    uint8_t cmd;

    /* Immediate re-arm in main loop for minimum blind window between packets */
    if(s_rearm_needed)
    {
        s_rearm_needed = 0;
        RF_Shut();
        RF_Rx(s_rx_dummy_tx, 1, 0xFF, 0xFF);
    }

    /* Check host commands over USB CDC */
    while(usb_cdc_read_byte(&cmd))
    {
        if(cmd == 't' || cmd == 'T')
        {
            s_text_mode = 1;
            const char msg[] = "\r\n[SlimeVR RX] Text mode ON (send 'b' for binary)\r\n";
            usb_cdc_write((const uint8_t *)msg, sizeof(msg) - 1);
        }
        else if(cmd == 'b' || cmd == 'B')
        {
            s_text_mode = 0;
        }
    }

    /* Print throttled text line when in text mode */
    if(s_text_mode && s_text_pending)
    {
        char line[128];
        s_text_pending = 0;
        int n = snprintf(line, sizeof(line),
                         "UID=%08lX seq=%u q=[%d,%d,%d,%d] acc=[%d,%d,%d] gyr=[%d,%d,%d] vbat=%umV rssi=%d\r\n",
                         (unsigned long)s_text_pkt.tracker_uid,
                         s_text_pkt.seq,
                         s_text_pkt.qw, s_text_pkt.qx, s_text_pkt.qy, s_text_pkt.qz,
                         s_text_pkt.ax, s_text_pkt.ay, s_text_pkt.az,
                         s_text_pkt.gx, s_text_pkt.gy, s_text_pkt.gz,
                         s_text_pkt.vbat_mv,
                         s_text_rssi);
        if(n > 0)
        {
            usb_cdc_write((const uint8_t *)line, (uint16_t)n);
        }
    }

    usb_cdc_poll();
}
