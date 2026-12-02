/*******************************************************************************
 * File Name   : RF_PHY.c
 * Description : High-speed 2.4GHz (2Mbps) proprietary RF IMU transmitter for
 *               SlimeVR CH592F + BMI270 tracker board.
 *
 *               - 10MHz SPI0 burst read of BMI270 (1600Hz ODR, DRDY on PA5)
 *               - 2Mbps LLE_MODE_BASIC RF_Tx (20-byte packed imu_rf_pkt_t)
 *               - Periodic battery voltage sampling on PA4 (300k/150k = 1/3)
 *               - Status LED2 toggle on PB4 every 800 packets (~0.5s @ 1600Hz)
 *******************************************************************************/

#include "CONFIG.h"
#include "RF_PHY.h"
#include "bmi270_spi.h"
#include "imu_rf_protocol.h"
#include "madgwick_ahrs.h"

/* Status LED2 on PB4 (active high), optional recalibrate button SW2 on PB22 */
#define STATUS_LED_PIN          GPIO_Pin_4
#define CAL_BTN_PIN             GPIO_Pin_22
#define VBAT_SAMPLE_INTERVAL    800u    /* Sample VBAT & toggle LED every ~0.5s */
#define SYSTICK_INV_FREQ        (1.0f / (float)FREQ_SYS)

static uint8_t            s_task_id = 0;
static volatile uint8_t   s_tx_done = 0;
static uint8_t            s_imu_ok = 0;
static int8_t             s_imu_init_ret = 0;
static int16_t            s_adc_rough_calib = 0;
static uint16_t           s_vbat_mv = 0;
static uint16_t           s_pkt_seq = 0;
static uint16_t           s_vbat_div_cnt = 0;
static uint32_t           s_fallback_cnt = 0;
static uint32_t           s_tracker_uid = 0;
static uint32_t           s_last_systick = 0;
static uint8_t            s_has_systick = 0;
static madgwick_state_t   s_ahrs;

/* 4-byte aligned TX buffer for RF DMA */
__attribute__((aligned(4))) static imu_rf_pkt_t s_tx_pkt;

/*********************************************************************
 * @fn      RF_Wait_Tx_End
 * @brief   Wait for RF_Tx completion strictly from RAM (__HIGH_CODE)
 *          so Flash fetches do not disturb 2.4GHz RF timing.
 */
__HIGH_CODE
__attribute__((noinline))
static void RF_Wait_Tx_End(void)
{
    uint32_t timeout = 0;

    while(!s_tx_done)
    {
        timeout++;
        __nop();
        __nop();
        /* ~3ms safety timeout */
        if(timeout > (FREQ_SYS / 1500))
        {
            s_tx_done = TRUE;
        }
    }
}

/*********************************************************************
 * @fn      RF_2G4StatusCallBack
 * @brief   RF ISR callback (must stay minimal and non-blocking).
 */
__HIGH_CODE
static void RF_2G4StatusCallBack(uint8_t sta, uint8_t crc, uint8_t *rxBuf)
{
    (void)crc;
    (void)rxBuf;

    switch(sta)
    {
        case TX_MODE_TX_FINISH:
        case TX_MODE_TX_FAIL:
            s_tx_done = TRUE;
            break;
        default:
            break;
    }
}

/*********************************************************************
 * @fn      vbat_adc_sample_mv
 * @brief   Read battery voltage on PA4 (AIN0, 300k/150k divider -> VBAT = 3*Vadc).
 *          CH592 single-ended ADC_PGA_0: Vadc(mV) = code * 1050 / 2048.
 *          Therefore VBAT(mV) = code * 3150 / 2048.
 */
static uint16_t vbat_adc_sample_mv(void)
{
    int raw;

    ADC_ExtSingleChSampInit(SampleFreq_3_2, ADC_PGA_0);
    ADC_ChannelCfg(CH_EXTIN_0);
    (void)ADC_ExcutSingleConver(); /* Discard first conversion after channel switch */

    raw = (int)ADC_ExcutSingleConver() + (int)s_adc_rough_calib;
    if(raw < 0)
    {
        raw = 0;
    }
    else if(raw > 0x0FFF)
    {
        raw = 0x0FFF;
    }

    return (uint16_t)(((uint32_t)raw * 3150UL) >> 11);
}

/*********************************************************************
 * @fn      RF_ProcessEvent
 * @brief   TMOS event handler (kept minimal for BLE lib housekeeping).
 */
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
    return 0;
}

/*********************************************************************
 * @fn      RF_Init
 * @brief   Initialize LED, Battery ADC, BMI270 IMU, and 2Mbps 2.4GHz RF.
 */
void RF_Init(void)
{
    uint8_t    state;
    rfConfig_t rf_cfg;
    int        imu_ret;

    /* Derive unique 32-bit tracker ID from factory 6-byte chip MAC */
    uint8_t mac[6] = {0};
    GetMACAddress(mac);
    s_tracker_uid = ((uint32_t)mac[0]) |
                    ((uint32_t)mac[1] << 8) |
                    ((uint32_t)mac[2] << 16) |
                    ((uint32_t)mac[3] << 24);
    s_tracker_uid ^= ((uint32_t)mac[4] << 8) | ((uint32_t)mac[5] << 16);

    /* Status LED2 (PB4) & SW2 recalibrate input (PB22) */
    GPIOB_ResetBits(STATUS_LED_PIN);
    GPIOB_ModeCfg(STATUS_LED_PIN, GPIO_ModeOut_PP_5mA);
    GPIOB_ModeCfg(CAL_BTN_PIN, GPIO_ModeIN_PU);

    madgwick_init(&s_ahrs);

    /* Battery voltage ADC on PA4 (AIN0) */
    GPIOA_ModeCfg(GPIO_Pin_4, GPIO_ModeIN_Floating);
    ADC_ExtSingleChSampInit(SampleFreq_3_2, ADC_PGA_0);
    s_adc_rough_calib = ADC_DataCalib_Rough();
    s_vbat_mv = vbat_adc_sample_mv();

    /* Initialize BMI270 over SPI0 */
    imu_ret = bmi270_init();
    s_imu_init_ret = (int8_t)imu_ret;
    s_imu_ok = (imu_ret == 0) ? 1 : 0;
    PRINT("BMI270 init=%d chip_id=0x%02X status=0x%02X vbat=%umV\n",
          imu_ret, bmi270_get_chip_id(), bmi270_get_internal_status(), s_vbat_mv);

    /* Configure 2.4GHz 2Mbps proprietary RF */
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
    PRINT("RF_Config(2Mbps, %lu kHz, AA=0x%08lX) -> %u\n",
          (unsigned long)rf_cfg.Frequency,
          (unsigned long)rf_cfg.accessAddress,
          state);
}

/*********************************************************************
 * @fn      RF_ImuTxPoll
 * @brief   Called continuously from Main_Circulation().
 *          Triggers immediately on BMI270 INT1 (PA5) DRDY (~1600Hz),
 *          or falls back periodically if IMU is absent so RF link can
 *          still be verified on the receiver side.
 */
__HIGH_CODE
void RF_ImuTxPoll(void)
{
    uint8_t drdy = 0;

    if(s_imu_ok)
    {
        drdy = bmi270_drdy();
        if(!drdy)
        {
            s_fallback_cnt++;
            /* Safety fallback (~2ms) if INT1 edge was missed */
            if(s_fallback_cnt < 8000u)
            {
                return;
            }
        }
        s_fallback_cnt = 0;
    }
    else
    {
        /* IMU failed init: still transmit diagnostic packets at ~200Hz */
        s_fallback_cnt++;
        if(s_fallback_cnt < 30000u)
        {
            return;
        }
        s_fallback_cnt = 0;
    }

    bmi270_raw_t raw;
    int16_t qw_q15 = 32767, qx_q15 = 0, qy_q15 = 0, qz_q15 = 0;

    if(s_imu_ok)
    {
        uint32_t now_ticks = SYS_GetSysTickCnt();
        float dt = 1.0f / 1600.0f;
        if(s_has_systick)
        {
            uint32_t delta = now_ticks - s_last_systick;
            float meas = (float)delta * SYSTICK_INV_FREQ;
            if(meas > 0.0001f && meas < 0.05f)
            {
                dt = meas;
            }
        }
        s_last_systick = now_ticks;
        s_has_systick = 1;

        bmi270_read_raw(&raw);

        /* Hold SW2 (PB22) low during operation to re-zero gyro bias */
        if(GPIOB_ReadPortPin(CAL_BTN_PIN) == 0)
        {
            madgwick_recalibrate(&s_ahrs);
        }

        madgwick_update_raw(&s_ahrs,
                            raw.ax, raw.ay, raw.az,
                            raw.gx, raw.gy, raw.gz,
                            dt);
        madgwick_get_q15(&s_ahrs, &qw_q15, &qx_q15, &qy_q15, &qz_q15);
    }
    else
    {
        /* Pack diagnostics into acc fields so COM10 shows exact failure reason */
        raw.ax = (int16_t)s_imu_init_ret;
        raw.ay = (int16_t)bmi270_get_chip_id();
        raw.az = (int16_t)bmi270_get_internal_status();
        raw.gx = 0;
        raw.gy = 0;
        raw.gz = 0;
    }

    s_vbat_div_cnt++;
    if(s_vbat_div_cnt >= VBAT_SAMPLE_INTERVAL)
    {
        s_vbat_div_cnt = 0;
        s_vbat_mv = vbat_adc_sample_mv();
        GPIOB_InverseBits(STATUS_LED_PIN);
    }

    s_tx_pkt.magic       = IMU_PKT_MAGIC;
    s_tx_pkt.flags       = 0;
    s_tx_pkt.seq         = s_pkt_seq++;
    s_tx_pkt.tracker_uid = s_tracker_uid;
    s_tx_pkt.ax          = raw.ax;
    s_tx_pkt.ay          = raw.ay;
    s_tx_pkt.az          = raw.az;
    s_tx_pkt.gx          = raw.gx;
    s_tx_pkt.gy          = raw.gy;
    s_tx_pkt.gz          = raw.gz;
    s_tx_pkt.qw          = qw_q15;
    s_tx_pkt.qx          = qx_q15;
    s_tx_pkt.qy          = qy_q15;
    s_tx_pkt.qz          = qz_q15;
    s_tx_pkt.vbat_mv     = s_vbat_mv;
    s_tx_pkt.status      = (s_imu_ok         ? IMU_STATUS_IMU_OK    : 0) |
                           (drdy             ? IMU_STATUS_DRDY_SYNC : 0) |
                           (s_ahrs.calibrated ? IMU_STATUS_QUAT_OK  : 0);
    s_tx_pkt.reserved    = 0;

    /* Micro-jitter (0..63 us) seeded by UID + seq to prevent phase-locked collisions */
    uint32_t jitter_us = ((s_tracker_uid ^ ((uint32_t)s_tx_pkt.seq * 2654435761UL)) >> 24) & 0x3Fu;
    if(jitter_us > 0)
    {
        DelayUs(jitter_us);
    }

    s_tx_done = FALSE;
    if(RF_Tx((uint8_t *)&s_tx_pkt, sizeof(imu_rf_pkt_t), IMU_RF_PKT_TYPE, 0xFF) == 0)
    {
        RF_Wait_Tx_End();
    }
}
