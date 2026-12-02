# Makefile for SlimeVR_IMU_TX (CH592F + BMI270 2.4GHz RF Transmitter)
# Compatible with xPack riscv-none-elf-gcc and WCH MRS riscv-none-embed-gcc

PROJECT := SlimeVR_IMU_TX
BUILD_DIR := obj

PREFIX ?= riscv-none-elf-
CC      := $(PREFIX)gcc
OBJCOPY := $(PREFIX)objcopy
OBJDUMP := $(PREFIX)objdump
SIZE    := $(PREFIX)size

# Relative paths from EVT/EXAM/BLE/SlimeVR_IMU_TX
HAL_DIR  := ../HAL
LIB_DIR  := ../LIB
SRC_DIR  := ../../SRC
STD_DIR  := $(SRC_DIR)/StdPeriphDriver
LD_FILE  := $(SRC_DIR)/Ld/Link.ld

C_SRCS := \
	APP/RF_main.c \
	APP/RF_PHY.c \
	APP/madgwick_ahrs.c \
	APP/bmi270_spi.c \
	APP/bmi270_config_file.c \
	APP/bmi220_config_file.c \
	$(HAL_DIR)/MCU.c \
	$(HAL_DIR)/RTC.c \
	$(HAL_DIR)/SLEEP.c \
	$(SRC_DIR)/RVMSIS/core_riscv.c \
	$(STD_DIR)/CH59x_adc.c \
	$(STD_DIR)/CH59x_clk.c \
	$(STD_DIR)/CH59x_flash.c \
	$(STD_DIR)/CH59x_gpio.c \
	$(STD_DIR)/CH59x_i2c.c \
	$(STD_DIR)/CH59x_lcd.c \
	$(STD_DIR)/CH59x_pwr.c \
	$(STD_DIR)/CH59x_spi0.c \
	$(STD_DIR)/CH59x_sys.c \
	$(STD_DIR)/CH59x_uart1.c

ASM_SRCS := \
	$(SRC_DIR)/Startup/startup_CH592.S \
	$(LIB_DIR)/ble_task_scheduler.S

INCLUDES := \
	-IAPP/include \
	-I$(HAL_DIR)/include \
	-I$(LIB_DIR) \
	-I$(SRC_DIR)/Startup \
	-I$(SRC_DIR)/RVMSIS \
	-I$(STD_DIR)/inc \
	-I$(SRC_DIR)/Ld

DEFS := \
	-DINT_SOFT \
	-DDEBUG=1 \
	-DCLK_OSC32K=0 \
	-DDCDC_ENABLE=TRUE \
	-DBLE_TX_POWER=LL_TX_PWR_4_DBM

ARCH_FLAGS := -march=rv32imac_zicsr_zifencei -mabi=ilp32 -msmall-data-limit=8

CFLAGS := $(ARCH_FLAGS) $(INCLUDES) $(DEFS) \
	-Os -std=gnu99 -Wall \
	-ffunction-sections -fdata-sections -fno-common -fmessage-length=0

ASFLAGS := $(ARCH_FLAGS) $(INCLUDES) $(DEFS) -x assembler-with-cpp

LDFLAGS := $(ARCH_FLAGS) \
	-T$(LD_FILE) \
	-nostartfiles \
	-Wl,--gc-sections \
	-Wl,--print-memory-usage \
	-Wl,-Map=$(BUILD_DIR)/$(PROJECT).map \
	--specs=nano.specs --specs=nosys.specs

LIBS := \
	$(LIB_DIR)/LIBCH59xBLE.a \
	$(STD_DIR)/libISP592.a

OBJS := \
	$(patsubst %.c,$(BUILD_DIR)/%.o,$(notdir $(C_SRCS))) \
	$(patsubst %.S,$(BUILD_DIR)/%.o,$(notdir $(ASM_SRCS)))

VPATH := APP:$(HAL_DIR):$(LIB_DIR):$(SRC_DIR)/RVMSIS:$(STD_DIR):$(SRC_DIR)/Startup

.PHONY: all clean

all: $(BUILD_DIR)/$(PROJECT).hex $(BUILD_DIR)/$(PROJECT).bin
	$(SIZE) $(BUILD_DIR)/$(PROJECT).elf

$(BUILD_DIR):
	mkdir -p $(BUILD_DIR)

$(BUILD_DIR)/%.o: %.c | $(BUILD_DIR)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD_DIR)/%.o: %.S | $(BUILD_DIR)
	$(CC) $(ASFLAGS) -c $< -o $@

$(BUILD_DIR)/$(PROJECT).elf: $(OBJS)
	$(CC) $(LDFLAGS) $(OBJS) $(LIBS) -o $@

$(BUILD_DIR)/$(PROJECT).hex: $(BUILD_DIR)/$(PROJECT).elf
	$(OBJCOPY) -O ihex $< $@

$(BUILD_DIR)/$(PROJECT).bin: $(BUILD_DIR)/$(PROJECT).elf
	$(OBJCOPY) -O binary $< $@

clean:
	rm -rf $(BUILD_DIR)
