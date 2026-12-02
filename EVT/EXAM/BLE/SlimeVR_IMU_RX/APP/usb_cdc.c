/*******************************************************************************
 * File Name   : usb_cdc.c
 * Description : Standard USB CDC-ACM virtual COM port using CH59x_usbdev.
 *               Works driverless on Windows 10/11, Linux, and macOS.
 *******************************************************************************/

#include "CH59x_common.h"
#include "usb_cdc.h"
#include <string.h>

#define DEV_EP0_SIZE        64
#define CDC_MAX_PKT_SIZE    64
#define CDC_TX_RING_SIZE    2048    /* Power of 2 */
#define CDC_RX_RING_SIZE    128     /* Power of 2 */

/* CDC Class-Specific Requests */
#define CDC_SET_LINE_CODING         0x20
#define CDC_GET_LINE_CODING         0x21
#define CDC_SET_CONTROL_LINE_STATE  0x22

/* Endpoint DMA buffers (4-byte aligned) */
__attribute__((aligned(4))) static uint8_t s_ep0_buf[64 + 64 + 64]; /* EP0 + EP4 OUT/IN */
__attribute__((aligned(4))) static uint8_t s_ep1_buf[64 + 64];      /* EP1 OUT + IN */
__attribute__((aligned(4))) static uint8_t s_ep2_buf[64 + 64];
__attribute__((aligned(4))) static uint8_t s_ep3_buf[64 + 64];

/* TX / RX ring buffers */
static volatile uint8_t  s_tx_ring[CDC_TX_RING_SIZE];
static volatile uint16_t s_tx_head = 0;
static volatile uint16_t s_tx_tail = 0;

static volatile uint8_t  s_rx_ring[CDC_RX_RING_SIZE];
static volatile uint16_t s_rx_head = 0;
static volatile uint16_t s_rx_tail = 0;

/* USB enumeration state */
static volatile uint8_t s_dev_config = 0;
static volatile uint8_t s_cdc_dtr = 0;
static uint8_t          s_setup_req = 0;
static uint8_t          s_setup_type = 0;
static uint16_t         s_setup_len = 0;
static const uint8_t   *s_pdescr = NULL;

/* Default 921600 8N1 line coding (virtual, USB runs at 12Mbps Full-Speed) */
static uint8_t s_line_coding[7] = { 0x00, 0x10, 0x0E, 0x00, 0x00, 0x00, 0x08 };

/* USB CDC Device Descriptor */
static const uint8_t s_dev_descr[18] = {
    0x12, 0x01, 0x10, 0x01,
    0x02, 0x00, 0x00, DEV_EP0_SIZE,
    0x86, 0x1A, /* VID: WCH 0x1A86 */
    0x40, 0x80, /* PID: 0x8040 */
    0x00, 0x30, /* bcdDevice */
    0x01, 0x02, 0x03, 0x01
};

/* USB CDC Configuration Descriptor (67 bytes) */
static const uint8_t s_cfg_descr[67] = {
    0x09, 0x02, 0x43, 0x00, 0x02, 0x01, 0x00, 0x80, 0x32,
    /* Interface 0: CDC Control */
    0x09, 0x04, 0x00, 0x00, 0x01, 0x02, 0x02, 0x01, 0x00,
    0x05, 0x24, 0x00, 0x10, 0x01, /* Header Functional */
    0x05, 0x24, 0x01, 0x00, 0x01, /* Call Management (data if = 1) */
    0x04, 0x24, 0x02, 0x02,       /* ACM Functional */
    0x05, 0x24, 0x06, 0x00, 0x01, /* Union Functional */
    0x07, 0x05, 0x84, 0x03, 0x08, 0x00, 0x01, /* EP4 IN Interrupt */
    /* Interface 1: CDC Data */
    0x09, 0x04, 0x01, 0x00, 0x02, 0x0A, 0x00, 0x00, 0x00,
    0x07, 0x05, 0x01, 0x02, 0x40, 0x00, 0x00, /* EP1 OUT Bulk 64B */
    0x07, 0x05, 0x81, 0x02, 0x40, 0x00, 0x00  /* EP1 IN  Bulk 64B */
};

static const uint8_t s_lang_descr[] = { 0x04, 0x03, 0x09, 0x04 };
static const uint8_t s_manu_descr[] = { 0x0E, 0x03, 'w',0,'c',0,'h',0,'.',0,'c',0,'n',0 };
static const uint8_t s_prod_descr[] = {
    0x20, 0x03,
    'S',0,'l',0,'i',0,'m',0,'e',0,'V',0,'R',0,' ',0,
    'I',0,'M',0,'U',0,' ',0,'R',0,'X',0
};
static const uint8_t s_ser_descr[] = {
    0x12, 0x03,
    'C',0,'H',0,'5',0,'9',0,'2',0,'_',0,'R',0,'X',0
};

void usb_cdc_init(void)
{
    pEP0_RAM_Addr = s_ep0_buf;
    pEP1_RAM_Addr = s_ep1_buf;
    pEP2_RAM_Addr = s_ep2_buf;
    pEP3_RAM_Addr = s_ep3_buf;

    USB_DeviceInit();
    PFIC_EnableIRQ(USB_IRQn);
}

uint8_t usb_cdc_is_ready(void)
{
    return (s_dev_config != 0) ? 1 : 0;
}

__HIGH_CODE
uint8_t usb_cdc_write(const uint8_t *data, uint16_t len)
{
    if(s_dev_config == 0 || len == 0)
    {
        return 0;
    }

    uint16_t head = s_tx_head;
    uint16_t tail = s_tx_tail;
    uint16_t free_space = (CDC_TX_RING_SIZE - 1u) - ((head - tail) & (CDC_TX_RING_SIZE - 1u));
    if(len > free_space)
    {
        return 0; /* Drop whole frame rather than corrupting alignment */
    }

    for(uint16_t i = 0; i < len; i++)
    {
        s_tx_ring[head] = data[i];
        head = (head + 1u) & (CDC_TX_RING_SIZE - 1u);
    }
    s_tx_head = head;
    return 1;
}

__HIGH_CODE
void usb_cdc_poll(void)
{
    if(s_dev_config == 0)
    {
        return;
    }

    /* Check if EP1 IN is idle (NAK) and there is data to send */
    if((R8_UEP1_CTRL & MASK_UEP_T_RES) == UEP_T_RES_ACK)
    {
        return;
    }

    uint16_t head = s_tx_head;
    uint16_t tail = s_tx_tail;
    uint16_t avail = (head - tail) & (CDC_TX_RING_SIZE - 1u);
    if(avail == 0)
    {
        return;
    }

    /* Avoid sending exact 64B unless more follows; cap at 63B if single chunk */
    uint8_t chunk = (avail > 63u) ? 63u : (uint8_t)avail;
    for(uint8_t i = 0; i < chunk; i++)
    {
        pEP1_IN_DataBuf[i] = s_tx_ring[tail];
        tail = (tail + 1u) & (CDC_TX_RING_SIZE - 1u);
    }
    s_tx_tail = tail;
    DevEP1_IN_Deal(chunk);
}

uint8_t usb_cdc_read_byte(uint8_t *out)
{
    if(s_rx_head == s_rx_tail)
    {
        return 0;
    }
    *out = s_rx_ring[s_rx_tail];
    s_rx_tail = (s_rx_tail + 1u) & (CDC_RX_RING_SIZE - 1u);
    return 1;
}

__HIGH_CODE
static void usb_dev_trans_process(void)
{
    uint8_t len, chtype;
    uint8_t intflag = R8_USB_INT_FG;
    uint8_t errflag = 0;

    if(intflag & RB_UIF_TRANSFER)
    {
        if((R8_USB_INT_ST & MASK_UIS_TOKEN) != MASK_UIS_TOKEN)
        {
            switch(R8_USB_INT_ST & (MASK_UIS_TOKEN | MASK_UIS_ENDP))
            {
                case UIS_TOKEN_IN:
                {
                    switch(s_setup_req)
                    {
                        case USB_GET_DESCRIPTOR:
                            len = (s_setup_len >= DEV_EP0_SIZE) ? DEV_EP0_SIZE : (uint8_t)s_setup_len;
                            memcpy(pEP0_DataBuf, s_pdescr, len);
                            s_setup_len -= len;
                            s_pdescr += len;
                            R8_UEP0_T_LEN = len;
                            R8_UEP0_CTRL ^= RB_UEP_T_TOG;
                            break;
                        case USB_SET_ADDRESS:
                            R8_USB_DEV_AD = (R8_USB_DEV_AD & RB_UDA_GP_BIT) | (uint8_t)s_setup_len;
                            R8_UEP0_CTRL = UEP_R_RES_ACK | UEP_T_RES_NAK;
                            break;
                        default:
                            R8_UEP0_T_LEN = 0;
                            R8_UEP0_CTRL = UEP_R_RES_ACK | UEP_T_RES_NAK;
                            break;
                    }
                    break;
                }

                case UIS_TOKEN_OUT:
                {
                    len = R8_USB_RX_LEN;
                    if((s_setup_type & USB_REQ_TYP_MASK) == USB_REQ_TYP_CLASS &&
                       s_setup_req == CDC_SET_LINE_CODING && len == 7)
                    {
                        memcpy(s_line_coding, pEP0_DataBuf, 7);
                    }
                    break;
                }

                case UIS_TOKEN_OUT | 1:
                {
                    if(R8_USB_INT_ST & RB_UIS_TOG_OK)
                    {
                        len = R8_USB_RX_LEN;
                        for(uint8_t i = 0; i < len; i++)
                        {
                            uint16_t next = (s_rx_head + 1u) & (CDC_RX_RING_SIZE - 1u);
                            if(next != s_rx_tail)
                            {
                                s_rx_ring[s_rx_head] = pEP1_OUT_DataBuf[i];
                                s_rx_head = next;
                            }
                        }
                    }
                    break;
                }

                case UIS_TOKEN_IN | 1:
                    R8_UEP1_CTRL = (R8_UEP1_CTRL & ~MASK_UEP_T_RES) | UEP_T_RES_NAK;
                    break;

                case UIS_TOKEN_IN | 4:
                    R8_UEP4_CTRL ^= RB_UEP_T_TOG;
                    R8_UEP4_CTRL = (R8_UEP4_CTRL & ~MASK_UEP_T_RES) | UEP_T_RES_NAK;
                    break;

                default:
                    break;
            }
            R8_USB_INT_FG = RB_UIF_TRANSFER;
        }

        if(R8_USB_INT_ST & RB_UIS_SETUP_ACT)
        {
            R8_UEP0_CTRL = RB_UEP_R_TOG | RB_UEP_T_TOG | UEP_R_RES_ACK | UEP_T_RES_NAK;
            s_setup_len  = pSetupReqPak->wLength;
            s_setup_req  = pSetupReqPak->bRequest;
            s_setup_type = pSetupReqPak->bRequestType;
            chtype       = pSetupReqPak->bRequestType;
            len = 0;

            if((chtype & USB_REQ_TYP_MASK) != USB_REQ_TYP_STANDARD)
            {
                if((chtype & USB_REQ_TYP_MASK) == USB_REQ_TYP_CLASS)
                {
                    switch(s_setup_req)
                    {
                        case CDC_GET_LINE_CODING:
                            s_pdescr = s_line_coding;
                            len = sizeof(s_line_coding);
                            if(s_setup_len > len) s_setup_len = len;
                            memcpy(pEP0_DataBuf, s_pdescr, s_setup_len);
                            break;
                        case CDC_SET_LINE_CODING:
                            break;
                        case CDC_SET_CONTROL_LINE_STATE:
                            s_cdc_dtr = (pSetupReqPak->wValue & 0x01) ? 1 : 0;
                            break;
                        default:
                            errflag = 0xFF;
                            break;
                    }
                }
                else
                {
                    errflag = 0xFF;
                }
            }
            else
            {
                switch(s_setup_req)
                {
                    case USB_GET_DESCRIPTOR:
                        switch(pSetupReqPak->wValue >> 8)
                        {
                            case USB_DESCR_TYP_DEVICE:
                                s_pdescr = s_dev_descr;
                                len = sizeof(s_dev_descr);
                                break;
                            case USB_DESCR_TYP_CONFIG:
                                s_pdescr = s_cfg_descr;
                                len = sizeof(s_cfg_descr);
                                break;
                            case USB_DESCR_TYP_STRING:
                                switch(pSetupReqPak->wValue & 0xFF)
                                {
                                    case 0: s_pdescr = s_lang_descr; len = s_lang_descr[0]; break;
                                    case 1: s_pdescr = s_manu_descr; len = s_manu_descr[0]; break;
                                    case 2: s_pdescr = s_prod_descr; len = s_prod_descr[0]; break;
                                    case 3: s_pdescr = s_ser_descr;  len = s_ser_descr[0];  break;
                                    default: errflag = 0xFF; break;
                                }
                                break;
                            default:
                                errflag = 0xFF;
                                break;
                        }
                        if(errflag == 0)
                        {
                            if(s_setup_len > len) s_setup_len = len;
                            len = (s_setup_len >= DEV_EP0_SIZE) ? DEV_EP0_SIZE : (uint8_t)s_setup_len;
                            memcpy(pEP0_DataBuf, s_pdescr, len);
                            s_pdescr += len;
                        }
                        break;

                    case USB_SET_ADDRESS:
                        s_setup_len = pSetupReqPak->wValue & 0xFF;
                        break;

                    case USB_GET_CONFIGURATION:
                        pEP0_DataBuf[0] = s_dev_config;
                        if(s_setup_len > 1) s_setup_len = 1;
                        break;

                    case USB_SET_CONFIGURATION:
                        s_dev_config = pSetupReqPak->wValue & 0xFF;
                        break;

                    case USB_CLEAR_FEATURE:
                        if((chtype & USB_REQ_RECIP_MASK) == USB_REQ_RECIP_ENDP)
                        {
                            switch(pSetupReqPak->wIndex & 0xFF)
                            {
                                case 0x81:
                                    R8_UEP1_CTRL = (R8_UEP1_CTRL & ~(RB_UEP_T_TOG | MASK_UEP_T_RES)) | UEP_T_RES_NAK;
                                    break;
                                case 0x01:
                                    R8_UEP1_CTRL = (R8_UEP1_CTRL & ~(RB_UEP_R_TOG | MASK_UEP_R_RES)) | UEP_R_RES_ACK;
                                    break;
                                case 0x84:
                                    R8_UEP4_CTRL = (R8_UEP4_CTRL & ~(RB_UEP_T_TOG | MASK_UEP_T_RES)) | UEP_T_RES_NAK;
                                    break;
                                default:
                                    errflag = 0xFF;
                                    break;
                            }
                        }
                        else
                        {
                            errflag = 0xFF;
                        }
                        break;

                    case USB_GET_INTERFACE:
                        pEP0_DataBuf[0] = 0x00;
                        if(s_setup_len > 1) s_setup_len = 1;
                        break;

                    case USB_GET_STATUS:
                        pEP0_DataBuf[0] = 0x00;
                        pEP0_DataBuf[1] = 0x00;
                        if(s_setup_len > 2) s_setup_len = 2;
                        break;

                    default:
                        errflag = 0xFF;
                        break;
                }
            }

            if(errflag == 0xFF)
            {
                R8_UEP0_CTRL = RB_UEP_R_TOG | RB_UEP_T_TOG | UEP_R_RES_STALL | UEP_T_RES_STALL;
            }
            else
            {
                if(chtype & 0x80)
                {
                    len = (s_setup_len > DEV_EP0_SIZE) ? DEV_EP0_SIZE : (uint8_t)s_setup_len;
                    s_setup_len -= len;
                }
                else
                {
                    len = 0;
                }
                R8_UEP0_T_LEN = len;
                R8_UEP0_CTRL = RB_UEP_R_TOG | RB_UEP_T_TOG | UEP_R_RES_ACK | UEP_T_RES_ACK;
            }
            R8_USB_INT_FG = RB_UIF_TRANSFER;
        }
    }
    else if(intflag & RB_UIF_BUS_RST)
    {
        s_dev_config = 0;
        s_cdc_dtr = 0;
        R8_USB_DEV_AD = 0;
        R8_UEP0_CTRL = UEP_R_RES_ACK | UEP_T_RES_NAK;
        R8_UEP1_CTRL = UEP_R_RES_ACK | UEP_T_RES_NAK | RB_UEP_AUTO_TOG;
        R8_UEP4_CTRL = UEP_R_RES_ACK | UEP_T_RES_NAK;
        R8_USB_INT_FG = RB_UIF_BUS_RST;
    }
    else if(intflag & RB_UIF_SUSPEND)
    {
        R8_USB_INT_FG = RB_UIF_SUSPEND;
    }
    else
    {
        R8_USB_INT_FG = intflag;
    }
}

__attribute__((interrupt("WCH-Interrupt-fast")))
__attribute__((section(".highcode")))
void USB_IRQHandler(void)
{
    usb_dev_trans_process();
}
