/*******************************************************************************
 * File Name   : RF_main.c
 * Description : SlimeVR CH592F 2.4GHz IMU Receiver -> USB CDC-ACM Dongle.
 *******************************************************************************/

#include "CONFIG.h"
#include "HAL.h"
#include "RF_PHY.h"
#include "usb_cdc.h"

__attribute__((aligned(4))) uint32_t MEM_BUF[BLE_MEMHEAP_SIZE / 4];

#if(defined(BLE_MAC)) && (BLE_MAC == TRUE)
const uint8_t MacAddr[6] = {0x84, 0xC2, 0xE4, 0x03, 0x02, 0x02};
#endif

__HIGH_CODE
__attribute__((noinline))
void Main_Circulation(void)
{
    uint32_t led_cnt = 0;

    while(1)
    {
        TMOS_SystemProcess();
        RF_ImuRxPoll();

        led_cnt++;
        if(led_cnt >= 250000UL)
        {
            led_cnt = 0;
            GPIOA_InverseBits(GPIO_Pin_8);
        }
    }
}

int main(void)
{
#if(defined(DCDC_ENABLE)) && (DCDC_ENABLE == TRUE)
    PWR_DCDCCfg(ENABLE);
#endif
    SetSysClock(CLK_SOURCE_PLL_60MHz);

    /* PA8 LED test (active-low on most CH592 dev boards; blinks in main loop) */
    GPIOA_ResetBits(GPIO_Pin_8);
    GPIOA_ModeCfg(GPIO_Pin_8, GPIO_ModeOut_PP_5mA);

#ifdef DEBUG
    GPIOA_SetBits(bTXD1);
    GPIOA_ModeCfg(bTXD1, GPIO_ModeOut_PP_5mA);
    UART1_DefInit();
#endif
    PRINT("SlimeVR CH592F IMU RX (USB CDC) start.\n");
    PRINT("BLE LIB: %s\n", VER_LIB);

    CH59x_BLEInit();
    HAL_Init();
    RF_RoleInit();
    RF_Init();
    usb_cdc_init();

    Main_Circulation();
}
