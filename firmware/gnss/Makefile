# firmware/gnss -- the GLONASS L1OF receiver application for the carrier's LiteX SoC (SDRAM or XIP build).
#
#   . gateware/litex/env.sh
#   make -C firmware/gnss ENGINE=mcu                       # the primary image: the position engine on the STM32
#   make -C firmware/gnss BUILD_DIR=<build-root>/<soc> OUT=...    # for another SoC build
#   make -C firmware/gnss HARNESS=1 BUILD_DIR=... OUT=...  # for a --target harness SoC: scenario player instead of RF
#
# BUILD_DIR is a LiteX SoC output directory (gateware/litex/soc.py --output-dir): an SDRAM build (it has
# generated/glonass_sdram.ld; linked with linker_sdram.ld, the BIOS copies the image into the SDRAM) or an
# XIP build (generated/glonass_xip.ld; linked with linker.ld, code executed from the flash).  Outputs go to
# OUT (no spaces: a checkout path may have one, so sources are referenced relative to this directory --
# run with make -C).  gnss.bin is the image for the firmware slot (scripts/carrier_load.py and
# scripts/carrier_update.py write it there, with its length and CRC); gnss.bin.soc records which SoC build it
# belongs to and how it was built.  docs/firmware/build.md has the commands of every image.
# The host build of the same sources is firmware/gnss/host/gnss_host.py (mingw DLL + Python models).

# <build-root>: GLONASS_BUILD_ROOT (or the older GLONASS_BUILD) from the environment, default as in
# glonass/devpaths.py.  `. gateware/litex/env.sh` exports it.
GLONASS_BUILD_ROOT ?= $(or $(GLONASS_BUILD),$(or $(subst \,/,$(USERPROFILE)),$(HOME))/glonass-build)

BUILD_DIR ?= $(GLONASS_BUILD_ROOT)/carrier_live48_sdram_mcu
HARNESS   ?= 0
# SRAM_OVERRIDE=0xC000: link as if the SoC's sram were that large (does the code fit another block-RAM
# split?) by overriding generated/regions.ld; never flash such an image onto a SoC whose sram is smaller.
SRAM_OVERRIDE ?=
# TRACK_MAX: channels active at once (gnss_cfg.h GNSS_TRACK_MAX, the CPU budget): 8 for the carrier's primary
# image (SDRAM, ENGINE=mcu: the solve is the STM32's), 6 for every other; at most GNSS_TRACK_MAX_LIMIT
# -- 7 for XIP images, 8 for the carrier's SDRAM images (GNSS_CODE_IN_SDRAM below)
TRACK_MAX ?= $(if $(and $(filter mcu,$(ENGINE)),$(filter 0,$(XIP))),8,6)
# UART_BAUD: the receiver's baud after boot (gnss_cfg.h GNSS_UART_BAUD, default 115200; the BIOS keeps the
# SoC's reset baud).  Empty = gnss_cfg.h.  Recorded in gnss.bin.soc as uart_baud=; the host tools' default
# is glonass/host_proto.py RECEIVER_BAUD.  'make clean' after changing it.
UART_BAUD ?=
UART_BAUD_EFF := $(or $(UART_BAUD),$(shell sed -n 's/^\#define GNSS_UART_BAUD \([0-9][0-9]*\)u.*/\1/p' gnss_cfg.h))
PYTHON    ?= python
OUT       ?= $(GLONASS_BUILD_ROOT)/gnss/$(if $(filter 1,$(HARNESS)),harness,live)$(if $(SRAM_OVERRIDE),_sram$(SRAM_OVERRIDE))

include $(BUILD_DIR)/software/include/generated/variables.mak
# variables.mak names the directory LiteX generated it in, which may be another copy of the build
# (a seed sweep directory).  Compile against BUILD_DIR's own headers: its soc.h is the one the gnss.bin.soc
# sidecar and the install tools' checks look at, and it decides the board name in the ID reply (proto.h).
override BUILDINC_DIRECTORY := $(BUILD_DIR)/software/include
include $(SOC_DIRECTORY)/software/common.mak
# XIP or SDRAM: the linker fragment soc.py wrote for this SoC build decides the linker script
LDSCRIPT  := $(if $(wildcard $(BUILD_DIR)/software/include/generated/glonass_sdram.ld),linker_sdram.ld,linker.ld)
XIP       := $(if $(filter linker.ld,$(LDSCRIPT)),1,0)

fwd = $(subst //,/,$(subst \,/,$(1)))
LIBM      := $(call fwd,$(shell $(TARGET_PREFIX)gcc $(CPUFLAGS) -print-file-name=libm.a))
SRAM_SIZE := $(shell sed -n 's/^\#define SRAM_SIZE \(0x[0-9a-fA-F]*\).*/\1/p' $(BUILD_DIR)/software/include/generated/mem.h)
ifneq ($(SRAM_OVERRIDE),)
SRAM_SIZE  := $(SRAM_OVERRIDE)
REGIONS_LD := $(OUT)/override/generated/regions.ld
LD_SEARCH  := -L$(OUT)/override
endif

LIBDIR    = ../lib
APP_SRCS  = gnss.c rx.c fix.c acqmgr.c corr.c vfe.c player.c nmea_out.c proto.c uart.c hal_litex.c main_litex.c led_status.c timing.c update.c
TRK_SRCS  = track.c trk_math.c trk_nav.c trk_nco.c
NAV_SRCS  = navmsg.c ephemeris.c pvt.c geoid.c nmea.c nav_report.c
ACQ_SRCS  = acq.c acq_fft.c
# ENGINE: where the position engine runs (gnss_cfg.h GNSS_ENGINE): local (here), mcu (the carrier's STM32), shadow
ENGINE    ?= local
ifeq ($(ENGINE),local)
ENGINE_DEF := 0
ENG_SRCS  = engine.c nmea_text.c
else ifeq ($(ENGINE),mcu)
ENGINE_DEF := 1
ENG_SRCS  = nmea_text.c engine_msg.c
else ifeq ($(ENGINE),shadow)
ENGINE_DEF := 2
ENG_SRCS  = engine.c nmea_text.c engine_msg.c
else
$(error ENGINE must be local, mcu or shadow)
endif

APP_OBJS  = $(patsubst %.c,$(OUT)/%.o,$(APP_SRCS))
LIB_OBJS  = $(patsubst %.c,$(OUT)/%.o,$(TRK_SRCS) $(NAV_SRCS) $(ACQ_SRCS) $(ENG_SRCS)) $(OUT)/meas_fit.o
OBJECTS   = $(OUT)/crt0.o $(APP_OBJS) $(LIB_OBJS)

CFLAGS += -I. -I$(LIBDIR)/track -I$(LIBDIR)/nav -I$(LIBDIR)/meas -I$(LIBDIR)/acq -I$(LIBDIR)/engine \
          -fwrapv -ffp-contract=off -Wno-missing-prototypes -fstack-usage \
          -DPVT_LINEARIZE=0 -DGNSS_HAL_LITEX_INLINE -DGNSS_HARNESS=$(HARNESS) -DGNSS_ENGINE=$(ENGINE_DEF) -DGNSS_MAX_CH=10 -DTRK_MAX_CHANNELS=10 -DGNSS_TRACK_MAX=$(TRACK_MAX) -DACQ_LOG2N=10 \
          $(if $(SRAM_SIZE),-DGNSS_SRAM_SIZE=$(SRAM_SIZE)) $(if $(UART_BAUD),-DGNSS_UART_BAUD=$(UART_BAUD)u) \
          $(if $(filter 0,$(XIP)),-DGNSS_CODE_IN_SDRAM=1)

HDRS = $(wildcard *.h) $(wildcard $(LIBDIR)/*/*.h)

all: $(OUT)/gnss.bin $(OUT)/gnss.bin.soc $(OUT)/gnss.sizes.txt

$(OUT):
	mkdir -p $(OUT)

$(OUT)/crt0.o: crt0.S | $(OUT)
	$(assemble)
$(OUT)/%.o: %.c $(HDRS) | $(OUT)
	$(compile)
# firmware/lib/track: compiled with TRK_HOT empty so each per-epoch function gets its own section,
# then exactly the per-epoch set is renamed into .ramtext.trk_hot (trk_manager_service, which this
# application does not call, stays in flash and is dropped by --gc-sections: 248 B less hot code)
TRK_HOT_FUNCS = trk_channel_process trk_bitlen32 trk_bitlen64 trk_isqrt32 \
                trk_atan_q29 trk_ratio_q15 trk_nav_push trk_code_fcw_for
TRK_RENAMES   = $(foreach f,$(TRK_HOT_FUNCS),--rename-section .text.$(f)=.ramtext.trk_hot)
$(OUT)/%.o: $(LIBDIR)/track/%.c $(HDRS) | $(OUT)
	$(CC) -c $(CFLAGS) -DTRK_HOT= $< -o $@.tmp
	$(OBJCOPY) $(TRK_RENAMES) $@.tmp $@
	rm -f $@.tmp
$(OUT)/%.o: $(LIBDIR)/nav/%.c $(HDRS) | $(OUT)
	$(compile)
$(OUT)/%.o: $(LIBDIR)/acq/%.c $(HDRS) | $(OUT)
	$(compile)
$(OUT)/%.o: $(LIBDIR)/engine/%.c $(HDRS) | $(OUT)
	$(compile)
# meas_fit_push / meas_fit_reset run once per record in the correlator interrupt: into block RAM
$(OUT)/meas_fit.o: $(LIBDIR)/meas/meas_fit.c $(HDRS) | $(OUT)
	$(CC) -c $(CFLAGS) $< -o $@.tmp
	$(OBJCOPY) --rename-section .text.meas_fit_push=.ramtext.meas \
	           --rename-section .text.meas_fit_reset=.ramtext.meas $@.tmp $@
	rm -f $@.tmp

$(OUT)/override/generated/regions.ld: $(BUILD_DIR)/software/include/generated/regions.ld | $(OUT)
	mkdir -p $(OUT)/override/generated
	sed 's/\(sram : ORIGIN = 0x[0-9a-fA-F]*, LENGTH = \)0x[0-9a-fA-F]*/\1$(SRAM_OVERRIDE)/' $< > $@

$(OUT)/gnss.elf: $(OBJECTS) $(LDSCRIPT) $(REGIONS_LD)
	$(CC) $(LD_SEARCH) $(LDFLAGS) -T $(LDSCRIPT) -N -o $@ $(OBJECTS) \
		$(PACKAGES:%=-L$(BUILD_DIR)/software/%) \
		-Wl,--start-group $(LIBM) -lcompiler_rt -lbase -lc -Wl,--end-group \
		-Wl,--gc-sections -Wl,-Map,$@.map
	$(PYTHON) check_ramtext.py $(TARGET_PREFIX)objdump $@ || (rm -f $@; exit 1)

$(OUT)/gnss.bin: $(OUT)/gnss.elf
	$(OBJCOPY) -O binary $< $@
	$(TARGET_PREFIX)size $<

$(OUT)/gnss.sizes.txt: $(OUT)/gnss.elf
	$(TARGET_PREFIX)nm -S --size-sort $< > $@

# Which SoC build this binary belongs to (scripts/carrier_load.py and scripts/carrier_update.py refuse a mismatch)
$(OUT)/gnss.bin.soc: $(OUT)/gnss.bin $(BUILD_DIR)/software/include/generated/soc.h
	sed -n 's/^#define CONFIG_IDENTIFIER "\(.*\)"$$/identifier=\1/p' $(BUILD_DIR)/software/include/generated/soc.h > $@
	echo "build_dir=$(BUILD_DIR)" >> $@
	echo "xip=$(XIP)" >> $@
	echo "app=gnss" >> $@
	echo "harness=$(HARNESS)" >> $@
	echo "engine=$(ENGINE)" >> $@
	echo "uart_baud=$(UART_BAUD_EFF)" >> $@

-include $(OBJECTS:.o=.d)

clean:
	$(RM) $(OUT)/*.o $(OUT)/*.d $(OUT)/*.su $(OUT)/gnss.*

.PHONY: all clean
