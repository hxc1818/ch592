/*******************************************************************************
 * File Name   : bmi270_spi.c
 * Description : High-speed 10MHz SPI0 driver for Bosch BMI270 on CH592F.
 *******************************************************************************/

#include "CH59x_common.h"
#include "bmi270_spi.h"

/* Official Bosch 8192-byte config images in APP/bmi270_config_file.c & APP/bmi220_config_file.c */
extern const uint8_t  bmi270_config_file[];
extern const uint16_t bmi270_config_file_len;
extern const uint8_t  bmi220_config_file[];
extern const uint16_t bmi220_config_file_len;

/* Verified PCB pin mapping (CH592F QFN28) */
#define BMI_PIN_CS          GPIO_Pin_12     /* PA12 */
#define BMI_PIN_SCK         GPIO_Pin_13     /* PA13 */
#define BMI_PIN_MOSI        GPIO_Pin_14     /* PA14 */
#define BMI_PIN_MISO        GPIO_Pin_15     /* PA15 */
#define BMI_PIN_INT1        GPIO_Pin_5      /* PA5  */

#define BMI_CS_LOW()        GPIOA_ResetBits(BMI_PIN_CS)
#define BMI_CS_HIGH()       GPIOA_SetBits(BMI_PIN_CS)

/* BMI270 Register Map */
#define BMI270_REG_CHIP_ID          0x00
#define BMI270_REG_DATA_8           0x0C    /* ACC_X_LSB..GYR_Z_MSB (12 bytes) */
#define BMI270_REG_INTERNAL_STATUS  0x21
#define BMI270_REG_ACC_CONF         0x40
#define BMI270_REG_ACC_RANGE        0x41
#define BMI270_REG_GYR_CONF         0x42
#define BMI270_REG_GYR_RANGE        0x43
#define BMI270_REG_INT1_IO_CTRL     0x53
#define BMI270_REG_INT_MAP_DATA     0x58
#define BMI270_REG_INIT_CTRL        0x59
#define BMI270_REG_INIT_ADDR_0      0x5B
#define BMI270_REG_INIT_ADDR_1      0x5C
#define BMI270_REG_INIT_DATA        0x5E
#define BMI270_REG_PWR_CONF         0x7C
#define BMI270_REG_PWR_CTRL         0x7D
#define BMI270_REG_CMD              0x7E

#define BMI270_CHIP_ID_VAL          0x24
#define BMI270_CHIP_ID_ALT          0x26    /* Alternate BMI270/BMI260 silicon revision */
#define BMI270_CMD_SOFTRESET        0xB6
#define BMI270_CONFIG_CHUNK_SIZE    32      /* Must be even and <= 256 */

static uint8_t s_chip_id = 0;
static uint8_t s_internal_status = 0;

static inline void spi0_wait_idle(void)
{
    while(!(R8_SPI0_INT_FLAG & RB_SPI_FREE));
}

static void bmi_write_reg(uint8_t reg, uint8_t val)
{
    BMI_CS_LOW();
    SPI0_MasterSendByte(reg & 0x7F);
    SPI0_MasterSendByte(val);
    spi0_wait_idle();
    BMI_CS_HIGH();
    DelayUs(2);
}

static void bmi_write_burst(uint8_t reg, const uint8_t *buf, uint16_t len)
{
    uint8_t tx[1 + BMI270_CONFIG_CHUNK_SIZE];
    if(len > BMI270_CONFIG_CHUNK_SIZE)
    {
        len = BMI270_CONFIG_CHUNK_SIZE;
    }
    tx[0] = reg & 0x7F;
    for(uint16_t i = 0; i < len; i++)
    {
        tx[1 + i] = buf[i];
    }

    BMI_CS_LOW();
    SPI0_MasterTrans(tx, (uint16_t)(len + 1));
    spi0_wait_idle();
    BMI_CS_HIGH();
    DelayUs(5);
}

static uint8_t bmi_read_reg(uint8_t reg)
{
    uint8_t val;

    BMI_CS_LOW();
    SPI0_MasterSendByte(reg | 0x80);
    (void)SPI0_MasterRecvByte(); /* BMI270 SPI requires 1 dummy byte after read addr */
    val = SPI0_MasterRecvByte();
    spi0_wait_idle();
    BMI_CS_HIGH();
    DelayUs(2);
    return val;
}

__HIGH_CODE
static void bmi_read_burst(uint8_t reg, uint8_t *buf, uint16_t len)
{
    BMI_CS_LOW();
    SPI0_MasterSendByte(reg | 0x80);
    (void)SPI0_MasterRecvByte(); /* Dummy byte */
    SPI0_MasterRecv(buf, len);
    spi0_wait_idle();
    BMI_CS_HIGH();
}

static void bmi_spi0_hw_init(void)
{
    /* CS high (idle) before enabling SPI lines */
    GPIOA_SetBits(BMI_PIN_CS);
    GPIOA_ModeCfg(BMI_PIN_CS | BMI_PIN_SCK | BMI_PIN_MOSI, GPIO_ModeOut_PP_5mA);
    GPIOA_ModeCfg(BMI_PIN_MISO, GPIO_ModeIN_PU);
    GPIOA_ModeCfg(BMI_PIN_INT1, GPIO_ModeIN_PD);

    SPI0_MasterDefInit();
    SPI0_DataMode(Mode0_HighBitINFront);
    /* Start at safe 2MHz (60MHz / 30) during init & 8KB config upload */
    SPI0_CLKCfg(30);
}

static int bmi_upload_config(const uint8_t *cfg_buf, uint16_t cfg_len)
{
    uint16_t offset = 0;

    /* 1. Disable advanced power save before config upload */
    bmi_write_reg(BMI270_REG_PWR_CONF, 0x00);
    DelayUs(500);

    /* 2. Prepare config load */
    bmi_write_reg(BMI270_REG_INIT_CTRL, 0x00);

    /* 3. Burst write 8192-byte official Bosch config image */
    while(offset < cfg_len)
    {
        uint16_t chunk = cfg_len - offset;
        if(chunk > BMI270_CONFIG_CHUNK_SIZE)
        {
            chunk = BMI270_CONFIG_CHUNK_SIZE;
        }

        /* INIT_ADDR is in 16-bit words (offset / 2) */
        uint16_t word_addr = offset >> 1;
        bmi_write_reg(BMI270_REG_INIT_ADDR_0, (uint8_t)(word_addr & 0x0F));
        bmi_write_reg(BMI270_REG_INIT_ADDR_1, (uint8_t)((word_addr >> 4) & 0xFF));
        bmi_write_burst(BMI270_REG_INIT_DATA, &cfg_buf[offset], chunk);

        offset += chunk;
    }

    /* 4. Complete config load and wait for internal_status == 0x01 */
    bmi_write_reg(BMI270_REG_INIT_CTRL, 0x01);

    for(uint8_t retry = 0; retry < 50; retry++)
    {
        DelayMs(5);
        s_internal_status = bmi_read_reg(BMI270_REG_INTERNAL_STATUS);
        if((s_internal_status & 0x0F) == 0x01)
        {
            return 0;
        }
    }
    return -2;
}

int bmi270_init(void)
{
    bmi_spi0_hw_init();
    DelayMs(5);

    /* Dummy read switches BMI270 from default I2C mode into SPI mode */
    (void)bmi_read_reg(BMI270_REG_CHIP_ID);
    DelayUs(200);

    /* Soft reset to guarantee clean state */
    bmi_write_reg(BMI270_REG_CMD, BMI270_CMD_SOFTRESET);
    DelayMs(5);

    /* Re-trigger SPI mode after soft reset */
    (void)bmi_read_reg(BMI270_REG_CHIP_ID);
    DelayUs(200);

    s_chip_id = bmi_read_reg(BMI270_REG_CHIP_ID);
    if(s_chip_id == BMI270_CHIP_ID_VAL)
    {
        if(bmi_upload_config(bmi270_config_file, bmi270_config_file_len) != 0)
        {
            return -2;
        }
    }
    else if(s_chip_id == BMI270_CHIP_ID_ALT)
    {
        if(bmi_upload_config(bmi220_config_file, bmi220_config_file_len) != 0)
        {
            return -2;
        }
    }
    else
    {
        return -1;
    }

    /* Enable ACC + GYR + TEMP, disable AUX */
    bmi_write_reg(BMI270_REG_PWR_CTRL, 0x0E);

    /* ACC_CONF: filter_perf=1 (bit7), bwp=normal(0x2<<4), ODR=1600Hz(0x0C) -> 0xAC */
    bmi_write_reg(BMI270_REG_ACC_CONF, 0xAC);
    /* ACC_RANGE: +/-8g (0x02) -> 4096 LSB/g */
    bmi_write_reg(BMI270_REG_ACC_RANGE, 0x02);

    /* GYR_CONF: filter_perf=1(bit7), noise_perf=1(bit6), bwp=normal(0x2<<4), ODR=1600Hz(0x0C) -> 0xEC */
    bmi_write_reg(BMI270_REG_GYR_CONF, 0xEC);
    /* GYR_RANGE: +/-2000dps (0x00) -> 16.384 LSB/dps */
    bmi_write_reg(BMI270_REG_GYR_RANGE, 0x00);

    /* INT1_IO_CTRL: output_en=1(bit3), push-pull(bit2=0), active-high(bit1=1) -> 0x0A */
    bmi_write_reg(BMI270_REG_INT1_IO_CTRL, 0x0A);
    /* INT_MAP_DATA: map DRDY interrupt to INT1 (bit2 = 1) -> 0x04 */
    bmi_write_reg(BMI270_REG_INT_MAP_DATA, 0x04);

    /* Keep advanced power save off for minimum latency */
    bmi_write_reg(BMI270_REG_PWR_CONF, 0x02); /* fifo_self_wake_up=1, adv_power_save=0 */

    /* Switch SPI0 to 10MHz (60MHz / 6) for high-speed 1600Hz burst reads */
    SPI0_CLKCfg(6);

    DelayMs(2);
    return 0;
}

__HIGH_CODE
uint8_t bmi270_drdy(void)
{
    return (GPIOA_ReadPortPin(BMI_PIN_INT1) != 0) ? 1 : 0;
}

__HIGH_CODE
void bmi270_read_raw(bmi270_raw_t *out)
{
    uint8_t buf[12];

    bmi_read_burst(BMI270_REG_DATA_8, buf, sizeof(buf));

    out->ax = (int16_t)((uint16_t)buf[0]  | ((uint16_t)buf[1]  << 8));
    out->ay = (int16_t)((uint16_t)buf[2]  | ((uint16_t)buf[3]  << 8));
    out->az = (int16_t)((uint16_t)buf[4]  | ((uint16_t)buf[5]  << 8));
    out->gx = (int16_t)((uint16_t)buf[6]  | ((uint16_t)buf[7]  << 8));
    out->gy = (int16_t)((uint16_t)buf[8]  | ((uint16_t)buf[9]  << 8));
    out->gz = (int16_t)((uint16_t)buf[10] | ((uint16_t)buf[11] << 8));
}

uint8_t bmi270_get_chip_id(void)
{
    return s_chip_id;
}

uint8_t bmi270_get_internal_status(void)
{
    return s_internal_status;
}
