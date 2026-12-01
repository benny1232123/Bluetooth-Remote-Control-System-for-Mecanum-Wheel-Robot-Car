# Reproducible GCC build for the bluetooth mecanum-wheel car firmware.
#
# Keil MDK remains the primary toolchain (PROJECT/TOUCH.uvprojx); this
# Makefile is an equivalent build path for CI and for anyone without MDK:
#
#   make            -> build/TOUCH.elf / .hex / .bin + memory report
#   make clean
#
# Requires arm-none-eabi-gcc on PATH (Arm GNU Toolchain 10+).

TARGET    := TOUCH
BUILD_DIR := build
PREFIX    ?= arm-none-eabi-

CC      := $(PREFIX)gcc
AS      := $(PREFIX)gcc -x assembler-with-cpp
OBJCOPY := $(PREFIX)objcopy
SIZE    := $(PREFIX)size

MCU      := -mcpu=cortex-m3 -mthumb -mfloat-abi=soft
OPT      := -Os
DEFS     := -DSTM32F10X_HD -DUSE_STDPERIPH_DRIVER
INCLUDES := -IUSER -ICORE -IHARDWARE -ISTM32F10x_FWLib/inc -ISYSTEM/sys -ISYSTEM/delay -Ilogic

CFLAGS   := $(MCU) $(DEFS) $(INCLUDES) $(OPT) \
            -ffunction-sections -fdata-sections -fcommon \
            -fno-strict-aliasing -Wall
ASFLAGS  := $(MCU) $(DEFS) $(INCLUDES) -g

LDSCRIPT := platform/STM32F103ZE_FLASH.ld
LDFLAGS  := $(MCU) -specs=nano.specs -specs=nosys.specs -T$(LDSCRIPT) \
            -Wl,-Map=$(BUILD_DIR)/$(TARGET).map -Wl,--gc-sections \
            -u _printf_float -Wl,--print-memory-usage -lm

# SYSTEM/sys/sys.c is intentionally excluded: it is unused 正点原子-style glue
# whose __asm function definitions only ARM Compiler understands.
# CORE/core_cm3.c is excluded too: CMSIS 1.x's LDREX/STREX inline asm uses a
# constraint pattern modern GCC rejects ("registers may not be the same"), and
# none of its out-of-line helpers are called; CORE is still on the include path.
C_SOURCES := \
  USER/main.c \
  USER/stm32f10x_it.c \
  USER/system_stm32f10x.c \
  SYSTEM/delay/delay.c \
  $(wildcard logic/*.c) \
  $(wildcard HARDWARE/*.c) \
  $(wildcard STM32F10x_FWLib/src/*.c)

ASM_SOURCES := platform/startup_stm32f103ze.s

# Objects mirror the source tree (build/HARDWARE/Button.o, build/logic/pid.o).
# Flat names would collide on case-insensitive file systems: HARDWARE/PID.c and
# logic/pid.c would both map to build/pid.o.
OBJECTS := $(addprefix $(BUILD_DIR)/,$(C_SOURCES:.c=.o) $(ASM_SOURCES:.s=.o))

.PHONY: all clean size test

all: $(BUILD_DIR)/$(TARGET).elf $(BUILD_DIR)/$(TARGET).hex $(BUILD_DIR)/$(TARGET).bin
	$(SIZE) $(BUILD_DIR)/$(TARGET).elf

# Host-side unit tests for logic/ (no cross compiler involved).
test:
	"$(MAKE)" -C tests/host

$(BUILD_DIR):
	@mkdir -p $@

$(BUILD_DIR)/%.o: %.c Makefile
	@mkdir -p $(dir $@)
	$(CC) -c $(CFLAGS) -MMD -MP $< -o $@

$(BUILD_DIR)/%.o: %.s Makefile
	@mkdir -p $(dir $@)
	$(AS) -c $(ASFLAGS) $< -o $@

$(BUILD_DIR)/$(TARGET).elf: $(OBJECTS) $(LDSCRIPT) Makefile
	$(CC) $(OBJECTS) $(LDFLAGS) -o $@

$(BUILD_DIR)/%.hex: $(BUILD_DIR)/%.elf
	$(OBJCOPY) -O ihex $< $@

$(BUILD_DIR)/%.bin: $(BUILD_DIR)/%.elf
	$(OBJCOPY) -O binary $< $@

size: $(BUILD_DIR)/$(TARGET).elf
	$(SIZE) $<

clean:
	rm -rf $(BUILD_DIR)

-include $(OBJECTS:.o=.d)
