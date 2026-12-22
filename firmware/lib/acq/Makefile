# firmware/lib/acq: freestanding C99 acquisition (see acq.h, docs/reference/ACQUISITION_DESIGN.md)
#
#   make -C firmware/lib/acq host     # host DLLs for the ctypes tests (MinGW gcc)
#   make -C firmware/lib/acq size     # rv32im object sizes, -O2 and -Os (no hardware, no LiteX)
#   make -C firmware/lib/acq tables   # regenerate acq_tables_<N>.h from the Python model
#
# Outputs go to OUT (no spaces in the path; the repo path has one, so run with make -C).
# To link into the receiver firmware add acq.c and acq_fft.c to its SRCS and -I firmware/lib/acq;
# ACQ_LOG2N defaults to 10 (1024 bins/ms). The const tables (6.8 KiB) must live in RAM on the
# XIP build: data reads from the memory-mapped flash are uncached.

# <build-root>: GLONASS_BUILD_ROOT (or the older GLONASS_BUILD) from the environment, default as in
# glonass/devpaths.py.  `. gateware/litex/env.sh` exports it.
GLONASS_BUILD_ROOT ?= $(or $(GLONASS_BUILD),$(or $(subst \,/,$(USERPROFILE)),$(HOME))/glonass-build)

OUT       ?= $(GLONASS_BUILD_ROOT)/host_tests/acq
MINGW_GCC_DIR ?= $(or $(subst \,/,$(USERPROFILE)),$(HOME))/host-toolchain/xpack-mingw-w64-gcc-15.2.0-2
RISCV_GCC_DIR ?= $(or $(subst \,/,$(USERPROFILE)),$(HOME))/riscv-toolchain/xpack-riscv-none-elf-gcc-15.2.0-1
HOST_GCC  ?= $(MINGW_GCC_DIR)/bin/x86_64-w64-mingw32-gcc.exe
RV_PREFIX ?= $(RISCV_GCC_DIR)/bin/riscv-none-elf-
# PYTHON: the repo venv (relative to this directory: run with make -C), else the python on PATH
PYTHON    ?= $(firstword $(wildcard ../../../.venv/Scripts/python.exe ../../../.venv/bin/python) python)

SRCS   = acq.c acq_fft.c
HDRS   = acq.h acq_tables.h acq_tables_1024.h acq_tables_2048.h
CFLAGS = -std=c99 -Wall -Wextra -pedantic -Werror
RVFLAGS = -march=rv32im -mabi=ilp32 -ffreestanding -fno-builtin

.PHONY: all host size tables clean
all: host size

$(OUT):
	mkdir -p $(OUT)

host: $(OUT)/acq_10.dll $(OUT)/acq_11.dll

$(OUT)/acq_%.dll: $(SRCS) $(HDRS) | $(OUT)
	$(HOST_GCC) $(CFLAGS) -O2 -shared -static-libgcc -DACQ_LOG2N=$* -o $@ $(SRCS)

size: | $(OUT)
	@for opt in -O2 -Os; do \
	  for n in 10 11; do \
	    for s in $(SRCS); do \
	      $(RV_PREFIX)gcc $(CFLAGS) $(RVFLAGS) $$opt -DACQ_LOG2N=$$n -c $$s -o $(OUT)/$${s%.c}_rv$$n$$opt.o; \
	    done; \
	    echo "== N=$$((1<<n)) $$opt (text includes the const tables)"; \
	    $(RV_PREFIX)size $(OUT)/acq_rv$$n$$opt.o $(OUT)/acq_fft_rv$$n$$opt.o; \
	  done; \
	done

tables:
	$(PYTHON) -c "import sys; sys.path.insert(0, '../../..'); from glonass import acquire_fw_model as m; m.write_c_tables('acq_tables_1024.h', m.P1024); m.write_c_tables('acq_tables_2048.h', m.P2048)"

clean:
	$(RM) -r $(OUT)
