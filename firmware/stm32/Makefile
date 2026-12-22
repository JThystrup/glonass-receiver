# firmware/stm32 -- the carrier's STM32G474 USB bridge (USB CDC on J4 <-> SPI link to the ECP5, docs/MCU_LINK.md).
#
#   make -C firmware/stm32                     # -> <build-root>/stm32/fw/stm32_bridge.{elf,bin,hex,map,sizes.txt}
#   make -C firmware/stm32 MCU=G473            # the order-day fall-back part (FW-13): same pinout, no HRTIM
#   make -C firmware/stm32 CLOCK_PLAN=168      # FW-8 literally: 168 MHz boost, USB from HSI48 + CRS (README)
#   make -C firmware/stm32 OUT=<dir> ARM_GCC_DIR=<xpack dir> STM32_DEPS_DIR=<deps dir>
#   make -C firmware/stm32 V=1                 # show the compiler command lines
#   make -C firmware/stm32 EPD=0               # no e-ink status display: J6's STM32 pins stay in their reset state
#   make -C firmware/stm32 BMS=1               # the battery + e-paper top board (hardware/bms_display) on J6 instead of
#                                              # the e-ink breakout: SSD1680 panel, MAX17048 gauge, PGOOD#, PA3 an input
#                                              # (-> <build-root>/stm32/fw_bms/).  Never run the breakout build with
#                                              # that board fitted (PA3 drives against the gauge's ALRT#).
#   make -C firmware/stm32 USB_VID=0x1209 USB_PID=0x....   # another USB identity (README, "USB identity")
#   make -C firmware/stm32 flash               # SWD (J5) with J-Link Commander: load, verify, run
#   make -C firmware/stm32 status              # read the status block (src/status.h) over SWD
#
# Run with GNU make (glonass/devpaths.py xpack_make_bin(); its busybox sh first on PATH, as gateware/litex/env.sh
# does).  The repo path has a space: sources are referenced relative to this directory (run with make -C) and
# every output goes to OUT (no spaces).  Toolchain and libraries (scripts/fetch_stm32_deps.py checks them):
#   ARM_GCC_DIR     xPack arm-none-eabi-gcc 15.2.1-1.1
#   STM32_DEPS_DIR  tinyusb-0.21.0 (MIT), cmsis-device-g4-1.2.6 (Apache-2.0), CMSIS_6-6.4.0 (Apache-2.0)

HOMEDIR            := $(or $(subst \,/,$(USERPROFILE)),$(HOME))
GLONASS_BUILD_ROOT ?= $(or $(GLONASS_BUILD),$(HOMEDIR)/glonass-build)
ARM_GCC_DIR        ?= $(HOMEDIR)/arm-toolchain/xpack-arm-none-eabi-gcc-15.2.1-1.1
STM32_DEPS_DIR     ?= $(HOMEDIR)/stm32-deps
OUT                ?= $(GLONASS_BUILD_ROOT)/stm32/fw$(if $(filter-out G474,$(MCU)),_$(MCU))$(if $(filter-out 144,$(CLOCK_PLAN)),_plan$(CLOCK_PLAN))$(if $(filter 1,$(BMS)),_bms)
MCU                ?= G474
CLOCK_PLAN         ?= 144
EPD                ?= 1
BMS                ?= 0

fwd     = $(subst \,/,$(1))
GCCBIN  := $(call fwd,$(ARM_GCC_DIR))/bin
CC      := $(GCCBIN)/arm-none-eabi-gcc
OBJCOPY := $(GCCBIN)/arm-none-eabi-objcopy
SIZE    := $(GCCBIN)/arm-none-eabi-size
DEPS    := $(call fwd,$(STM32_DEPS_DIR))
TUSB    := $(DEPS)/tinyusb-0.21.0
CMSISD  := $(DEPS)/cmsis-device-g4-1.2.6
CMSIS6  := $(DEPS)/CMSIS_6-6.4.0

ifeq ($(MCU),G474)
DEVICE_DEF := STM32G474xx
else ifeq ($(MCU),G473)
DEVICE_DEF := STM32G473xx
else
$(error MCU must be G474 or G473)
endif
ifeq ($(filter 144 168,$(CLOCK_PLAN)),)
$(error CLOCK_PLAN must be 144 or 168)
endif
ifeq ($(filter 0 1,$(BMS)),)
$(error BMS must be 0 or 1)
endif
ifeq ($(BMS)$(EPD),10)
$(error BMS=1 is the top board's display build: it cannot go with EPD=0)
endif

ARCH    := -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
DEFS    := -D$(DEVICE_DEF) -DCLOCK_PLAN=$(CLOCK_PLAN) $(if $(filter 0,$(EPD)),-DNO_EPD) $(if $(EPD_BITBANG),-DEPD_BITBANG=$(EPD_BITBANG)) $(if $(USB_VID),-DUSB_VID=$(USB_VID)u) $(if $(USB_PID),-DUSB_PID=$(USB_PID)u) $(if $(filter 1,$(BMS)),-DBMS_BOARD)
INC     := -Isrc -I$(TUSB)/src -I$(CMSISD)/Include -I$(CMSIS6)/CMSIS/Core/Include -I../lib/engine -I../lib/nav -I../gnss
# no loop -> memcpy / memset rewriting: the NSS interrupt path in CCM SRAM must not call into the flash
COMMON  := $(ARCH) $(DEFS) $(INC) -std=gnu11 -O2 -g3 -ffunction-sections -fdata-sections -fno-common \
           -fno-tree-loop-distribute-patterns -MMD -MP
CFLAGS  := $(COMMON) -Wall -Wextra -Werror -Wno-unused-parameter
TFLAGS  := $(COMMON) -Wall -Wno-unused-parameter
# the receiver's libraries as the receiver builds them (-fwrapv -ffp-contract=off: firmware/gnss/Makefile); GNSS_MAX_CH
# as the receiver's (engine.c sizes its view by it); GNSS_KF: this engine runs the navigation filter (gnss_cfg.h)
EFLAGS  := $(COMMON) -fwrapv -ffp-contract=off -Wall -Wno-unused-parameter -DGNSS_MAX_CH=10 -DTRK_MAX_CHANNELS=10 \
           -DGNSS_KF=1
LDBASE  := $(ARCH) -T stm32g474ce.ld -nostartfiles --specs=nano.specs --specs=nosys.specs -Wl,--gc-sections \
           -Wl,--no-warn-rwx-segments -Wl,--print-memory-usage
LDFLAGS := $(LDBASE) -Wl,-Map=$(OUT)/stm32_bridge.map

APP_SRCS  := startup.c main.c clock.c spi_link.c link.c usb_descriptors.c engine_port.c settings.c settings_flash.c \
             merge.c display.c epd.c epd_font.c $(if $(filter 1,$(BMS)),battery.c)
# the position engine (firmware/lib/engine) and the solver it runs (firmware/lib/nav)
ENG_LIB   := ../lib/engine/engine.c ../lib/engine/engine_msg.c ../lib/engine/nmea_text.c \
             ../lib/nav/ephemeris.c ../lib/nav/pvt.c ../lib/nav/geoid.c ../lib/nav/nmea.c ../lib/nav/nav_report.c \
             ../lib/nav/navmsg.c ../lib/nav/nav_kf.c
TUSB_SRCS := $(TUSB)/src/tusb.c $(TUSB)/src/common/tusb_fifo.c $(TUSB)/src/device/usbd.c \
             $(TUSB)/src/class/cdc/cdc_device.c $(TUSB)/src/portable/st/stm32_fsdev/dcd_stm32_fsdev.c \
             $(TUSB)/src/portable/st/stm32_fsdev/fsdev_common.c
APP_OBJS  := $(patsubst %.c,$(OUT)/app/%.o,$(APP_SRCS))
TUSB_OBJS := $(patsubst %.c,$(OUT)/tusb/%.o,$(notdir $(TUSB_SRCS)))
ENG_OBJS  := $(patsubst %.c,$(OUT)/eng/%.o,$(notdir $(ENG_LIB)))

vpath %.c $(sort $(dir $(TUSB_SRCS))) ../lib/engine ../lib/nav

ELF := $(OUT)/stm32_bridge.elf
Q   := $(if $(filter 1,$(V)),,@)

all: $(ELF) $(OUT)/stm32_bridge.bin $(OUT)/stm32_bridge.hex $(OUT)/stm32_bridge.sizes.txt

$(OUT)/app $(OUT)/tusb $(OUT)/eng:
	mkdir -p $@

$(OUT)/app/%.o: src/%.c Makefile | $(OUT)/app
	@echo CC $<
	$(Q)$(CC) $(CFLAGS) -c $< -o $@

$(OUT)/tusb/%.o: %.c Makefile | $(OUT)/tusb
	@echo CC $(notdir $<)
	$(Q)$(CC) $(TFLAGS) -c $< -o $@

$(OUT)/eng/%.o: %.c Makefile | $(OUT)/eng
	@echo CC $(notdir $<)
	$(Q)$(CC) $(EFLAGS) -c $< -o $@

$(ELF): $(APP_OBJS) $(TUSB_OBJS) $(ENG_OBJS) stm32g474ce.ld
	@echo LD $@
	$(Q)$(CC) $(LDFLAGS) -o $@ $(APP_OBJS) $(TUSB_OBJS) $(ENG_OBJS) -lm

$(OUT)/stm32_bridge.bin: $(ELF)
	$(Q)$(OBJCOPY) -O binary $< $@

$(OUT)/stm32_bridge.hex: $(ELF)
	$(Q)$(OBJCOPY) -O ihex $< $@

$(OUT)/stm32_bridge.sizes.txt: $(ELF)
	$(Q)$(SIZE) -A -x $< > $@
	$(Q)$(SIZE) $<

# SWD on J5 with a SEGGER J-Link (J-Link Commander; the J-Link needs its 10-pin 1.27 mm Cortex-M
# adapter).  The board must be powered: J1 enumerated (or R8 shorted), HW-5.  Not run by the tests.
JLINK        ?= C:/Program Files/SEGGER/JLink_V986a/JLink.exe
JLINK_DEVICE := STM32$(MCU)CE
JLINK_SPEED  ?= 4000

FLASH_CMDS  := "si SWD" "speed $(JLINK_SPEED)" "device $(JLINK_DEVICE)" "connect" "r" "h" \
               "loadfile $(OUT)/stm32_bridge.hex" "verifybin $(OUT)/stm32_bridge.bin 0x08000000" "r" "g" "qc"
STATUS_CMDS := "si SWD" "speed $(JLINK_SPEED)" "device $(JLINK_DEVICE)" "connect" "mem32 0x20000000 1F" "qc"

flash: $(OUT)/stm32_bridge.hex
	printf '%s\n' $(FLASH_CMDS) > $(OUT)/flash.jlink
	"$(JLINK)" -NoGui 1 -ExitOnError 1 -CommandFile $(OUT)/flash.jlink

# the status block (src/status.h) of the running firmware, without halting it
status:
	mkdir -p $(OUT)
	printf '%s\n' $(STATUS_CMDS) > $(OUT)/status.jlink
	"$(JLINK)" -NoGui 1 -ExitOnError 1 -CommandFile $(OUT)/status.jlink

clean:
	rm -rf $(OUT)

# The position solver timed on this MCU and checked against the host build (bench/nav_bench.c).
# A separate image: bench-flash replaces the bridge until `make flash`.
#   .venv/Scripts/python firmware/stm32/host/nav_bench.py --write-epoch   # -> $(BENCH_OUT)/epoch.c
#   make -C firmware/stm32 MCU=G473 bench bench-flash
#   .venv/Scripts/python firmware/stm32/host/nav_bench.py                 # reads the results over SWD, compares
NAV         := ../lib/nav
BENCH_OUT   ?= $(OUT)_nav_bench
BENCH_EPOCH ?= $(BENCH_OUT)/epoch.c
BENCH_SRCS  := src/startup.c src/clock.c src/settings_flash.c bench/nav_bench.c $(NAV)/ephemeris.c $(NAV)/pvt.c \
               $(NAV)/nav_kf.c
# the nav library as the receiver builds it (-fwrapv -ffp-contract=off: firmware/gnss/Makefile)
BENCH_FLAGS := $(ARCH) $(DEFS) $(INC) -I$(NAV) -std=gnu11 -O2 -g3 -ffunction-sections -fdata-sections -fno-common \
               -fwrapv -ffp-contract=off -Wall -Wno-unused-parameter
BENCH_CMDS  := "si SWD" "speed $(JLINK_SPEED)" "device $(JLINK_DEVICE)" "connect" "r" "h" \
               "loadfile $(BENCH_OUT)/nav_bench.hex" "verifybin $(BENCH_OUT)/nav_bench.bin 0x08000000" "r" "g" "qc"

bench: $(BENCH_OUT)/nav_bench.hex $(BENCH_OUT)/nav_bench.bin

$(BENCH_OUT)/nav_bench.elf: $(BENCH_SRCS) $(BENCH_EPOCH) stm32g474ce.ld Makefile
	mkdir -p $(BENCH_OUT)
	@echo LD $@
	$(Q)$(CC) $(BENCH_FLAGS) $(LDBASE) -Wl,-Map=$(BENCH_OUT)/nav_bench.map -o $@ $(BENCH_SRCS) $(BENCH_EPOCH) -lm

$(BENCH_OUT)/nav_bench.hex: $(BENCH_OUT)/nav_bench.elf
	$(Q)$(OBJCOPY) -O ihex $< $@

$(BENCH_OUT)/nav_bench.bin: $(BENCH_OUT)/nav_bench.elf
	$(Q)$(OBJCOPY) -O binary $< $@

bench-flash: $(BENCH_OUT)/nav_bench.hex $(BENCH_OUT)/nav_bench.bin
	printf '%s\n' $(BENCH_CMDS) > $(BENCH_OUT)/flash.jlink
	"$(JLINK)" -NoGui 1 -ExitOnError 1 -CommandFile $(BENCH_OUT)/flash.jlink

.PHONY: all clean flash status bench bench-flash
-include $(APP_OBJS:.o=.d) $(TUSB_OBJS:.o=.d) $(ENG_OBJS:.o=.d)
