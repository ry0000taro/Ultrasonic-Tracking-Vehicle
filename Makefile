# STM32F446RE ファームウェアのビルド確認用 Makefile（Issue #45）
#
# CubeIDE の Debug 構成と同じコンパイルオプションで、arm-none-eabi-gcc を使ってビルド・リンクする。
# CI（.github/workflows/c-cpp.yml）と、CubeIDE を使わないローカルのビルド確認に使う。
# 書き込み・デバッグは CubeIDE で行う（この Makefile は書き込みを扱わない）。
#
#   make            ... build/Ultrasonic-Tracking-Vehicle.elf を作る
#   make clean      ... build/ を消す
#
# 必要なもの: gcc-arm-none-eabi、libnewlib-arm-none-eabi（nano.specs 用）、make
# CubeIDE が生成する Debug/ とは別に、build/ に出力する（どちらも .gitignore 済み）。

TARGET   := Ultrasonic-Tracking-Vehicle
BUILD    := build
PREFIX   ?= arm-none-eabi-
CC       := $(PREFIX)gcc
SIZE     := $(PREFIX)size

LDSCRIPT := STM32F446RETX_FLASH.ld
STARTUP  := Core/Startup/startup_stm32f446retx.s

# Core/Src は全部、HAL ドライバは Drivers/STM32F4xx_HAL_Driver/Src の全部をビルドする
# （stm32f4xx_hal_conf.h で無効にしているモジュールは中身が空になる）
C_SRCS   := $(wildcard Core/Src/*.c) \
            $(filter-out %_template.c,$(wildcard Drivers/STM32F4xx_HAL_Driver/Src/*.c))
OBJS     := $(addprefix $(BUILD)/,$(C_SRCS:.c=.o) $(STARTUP:.s=.o))

DEFS     := -DUSE_HAL_DRIVER -DSTM32F446xx
INCS     := -ICore/Inc \
            -IDrivers/STM32F4xx_HAL_Driver/Inc \
            -IDrivers/STM32F4xx_HAL_Driver/Inc/Legacy \
            -IDrivers/CMSIS/Device/ST/STM32F4xx/Include \
            -IDrivers/CMSIS/Include
MCU      := -mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard -mthumb
CFLAGS   := $(MCU) -std=gnu11 $(DEFS) $(INCS) -Og -g -Wall \
            -ffunction-sections -fdata-sections -MMD -MP
ASFLAGS  := $(MCU) -x assembler-with-cpp -g
LDFLAGS  := $(MCU) -T$(LDSCRIPT) --specs=nano.specs -static \
            -Wl,-Map=$(BUILD)/$(TARGET).map,--cref -Wl,--gc-sections

.PHONY: all clean
all: $(BUILD)/$(TARGET).elf

$(BUILD)/$(TARGET).elf: $(OBJS) $(LDSCRIPT)
	$(CC) $(OBJS) $(LDFLAGS) -o $@
	$(SIZE) $@

$(BUILD)/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD)/%.o: %.s
	@mkdir -p $(dir $@)
	$(CC) $(ASFLAGS) -c $< -o $@

clean:
	rm -rf $(BUILD)

-include $(OBJS:.o=.d)
