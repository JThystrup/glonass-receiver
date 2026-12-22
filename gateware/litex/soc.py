#!/usr/bin/env python3
"""GLONASS-L1 LiteX SoC for the GLONASS carrier board (LFE5U-25F-6BG256C).

VexRiscv 'standard' (RV32IM, 4 KiB I-cache + 4 KiB D-cache, 32-byte lines) plus the GLONASS
peripherals (gateware/litex/cores/glonass.py) wrapping the plain-Verilog RTL in gateware/rtl.
Three memory variants (--main-ram):

    sdram  the primary image: the 32 MiB W9825G6KB SDRAM is the main RAM at 0x40000000 (cores/sdram.py:
           LiteDRAM at sys, CAS latency 2, FW-12 start-up, SDRAM clock = the PLL's CLKOS2 at
           --sdram-phase, default 90 deg).  No integrated ROM (it would cost ~14 block RAMs): the CPU
           resets into the LiteX BIOS in the SPI flash (spiflash base + memmap.XIP_BIOS_OFFSET), which
           starts and memtests the SDRAM, COPIES the firmware from its flash slot (memmap.XIP_FW_OFFSET,
           LiteX flash-boot header + CRC check) into it and jumps there (firmware/gnss/linker_sdram.ld:
           code in SDRAM behind the 8 KiB L2 cache; .ramtext, data and stack in --xip-sram-size of block
           RAM).  After that only a harness build's scenario player reads the flash -- and a live build's
           update service writes it, through LiteSPI's CSR master (on by default for live SDRAM builds,
           --no-flash-master; firmware/gnss/update.h).  Captures go to the SDRAM (LiteDRAM DMA, 28 MiB).
    xip    (default) no main RAM: the BIOS starts the firmware IN PLACE from the same flash slot, so the
           CPU executes it from the flash.  The fallback for a board whose SDRAM does not work: an
           instruction-cache miss costs far more.  Captures in the BRAM buffer (--capture-bram-size, 32 KiB).
    bram   a self-test SoC that needs nothing in the flash (--main-ram bram --capture-ram bram): BIOS in
           integrated ROM, 16 KiB of BRAM main RAM; it stays at the BIOS console.

    max2769b   MAX2769B 3-wire config master (max2769b_spi.v + generated max2769b_regs.vh), CSR re-start,
               8 frames per sequence (FW-10), the first five words readable as CSRs (ROM constants: the
               chip's own bus is write-only).  It sits inside max2769b_wdog.v on the FPGA's gated OSCG, with
               a CLKOUT watchdog that writes the chip again until CLKOUT returns (cores/glonass.py);
               --no-clkout-wdog: on sys, auto-start 10 ms after the PLL's first lock
    clkmon     CLKOUT_19M2 frequency / present and a clk96 counter (clk_counter.v), the PLL's lock, PLL_LD /
               ANTFLAG inputs, uptime seconds
    capture    ADC / test-pattern / zero samples -> FW-7 nibble packing -> async FIFO -> SDRAM
               DMA (LiteDRAM native write port) or the BRAM buffer (memmap.py)
    LED        the green DS1 (ball B5): heartbeat, the firmware's codes, one flash per watchdog attempt
    uart       --host-link: uart = the test points TP6 (TX, D5) / TP7 (RX, E5) at 115200 (the BIOS too),
               or mcu_spi = the FPGA <-> STM32 SPI link (cores/mculink.py, docs/MCU_LINK.md: the same CSRs
               and interrupt, so the BIOS and the firmware use it unchanged; SCK 12 MHz, FW-9-checked like
               the flash clock); the STM32 forwards the stream to the PC's USB

Clocks (FW-9): the board has no oscillator.  sys (48 MHz) and clk96 (96 MHz) come from the RF module's
CLKOUT_19M2 through one EHXPLLL pinned to VCO 576 MHz (cores/crg.py), so nothing runs without the RF
module; a copy of CLKOUT on A3 is the STM32's HSE.  The SDRAM runs at sys (1:1), its clock = sys_ps at
--sdram-phase.  SPI flash clock (litespi clkgen -> USRMCLK; sys / even divisor only), checked by
gateware/build.py fw9_check_litex_flash against FW9_FLASH_CLOCKS before ecppack:
  * xip, sdram: 1-1-2 reads at sys/2 = 24 MHz (the W25Q16RV's IO2 / IO3 are not wired: FW-14).  XIP: in
    bursts (one per cache-line refill) whenever the CPU misses its caches, so also during RF sampling;
    sdram: at boot only.  Its only in-window harmonic, x67 = 1608.0 MHz, lies 2.11 MHz above the occupied
    GLONASS channels (1597.55..1605.89 MHz incl. the main lobes); 12 MHz (x133 = 1596.0, 1.55 MHz below)
    is the only other clean choice (memmap.fw9_flash_clock_table).  --xip-flash-36mhz (XIP, opt-in, not
    yet tried on a board): 36 MHz from the PLL's 72 MHz CLKOS2.
  * bram: litespi 1x at sys/4 = 12 MHz, only while the BIOS reads the flash (--no-flash-boot removes it).
SPIFLASH_SKIP_FREQ_INIT pins the divider in every variant (the BIOS never re-tunes it).

CSR locations of ctrl, identifier_mem, uart and timer0 are PINNED (csr_map) so they never move
when a core is added: the receiver firmware compares its compiled-in CONFIG_IDENTIFIER with the
identifier_mem CSR before touching anything else, and that check must itself stay addressable.
The flash window is pinned at memmap.SPIFLASH_BASE (the BIOS / XIP firmware are linked there).
soc.h gets GLONASS_BOARD* / GLONASS_LED_SINGLE / GLONASS_SCENARIO_FLASH_* for the firmware
(glonass/boards.py has the board's facts: pins, flash map, clocks, LED).

Receiver build targets (--target; each adds the sample hub + correlator bank, 2 engines = 10 channels,
on clk96; gateware/litex/glonass_map.md is the firmware-facing register map; memmap.TARGETS holds the
presets):
    live     the RF module's samples
    harness  a virtual front end (sim_frontend, 10 channels) in place of the RF module's samples; its clocks
             still come from the module's CLKOUT
Every receiver SoC with --host-link mcu_spi also carries the PPS output (cores/pps.py, CSR bank "pps"
pinned at location 12): an edge on a chosen sample index, compared and registered on CLKOUT (live) or sys
(harness), on TP6 = D5, which is the UART's TX otherwise; --pps-pin none leaves it out.

Build (source gateware/litex/env.sh or env.ps1 first; outputs must be on a path WITHOUT spaces):

    python gateware/litex/soc.py --build --target live --main-ram sdram --host-link mcu_spi \\
           --xip-sram-size 0xC000              # the primary image -> <build-root>/carrier_live_sdram_mcu
    python gateware/litex/soc.py --build --target live    # code in the flash -> <build-root>/carrier_live
    python gateware/litex/soc.py --build --main-ram bram --capture-ram bram   # -> <build-root>/carrier_bram
    (add --no-compile-gateware for the BIOS/software + headers only)

docs/fpga/build.md walks through a build, docs/fpga/README.md lists the images; programming:
scripts/carrier_load.py (J-Link), docs/CARRIER_BRINGUP.md.

The driver generates the LiteX project, runs yosys / nextpnr-ecp5 / ecppack itself (capturing
their output in <out>/gateware/build.log, because LiteX's .bat can exit 0 after a tool failed to
load), refuses stale or missing outputs, reruns ecppack on the Windows heap-crash exit
(0xC0000374) and accepts the .bit only if two runs are byte-identical.  The FW-9 gate
(gateware/build.py fw9_check on the yosys JSON + nextpnr log, plus the flash clock) and the
timing check run right after nextpnr and BEFORE ecppack: a violating design never gets a .bit
(any old .bit is deleted when the build starts).  Then it prints utilisation / Fmax.
"""

from __future__ import annotations

import argparse
import hashlib
import importlib.util
import re
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
RTL = REPO / "gateware" / "rtl"
sys.path.insert(0, str(HERE))

import memmap  # noqa: E402

BUILD_NAME = "glonass_soc"
BOARDS = sorted(memmap.boards_module().BOARDS)


def default_output_dir(board: str, target: str | None, main_ram: str, host_link: str | None = None) -> str:
    """<build-root>/<board>_<target or main-ram> (<build-root> = GLONASS_BUILD_ROOT, memmap.py); ..._sdram: a
    receiver target on SDRAM main RAM; ..._mcu: --host-link mcu_spi."""
    return (f"{memmap.BUILD_ROOT}/{board}_{target or main_ram}" + ("_sdram" if target and main_ram == "sdram" else "")
            + ("_mcu" if host_link == "mcu_spi" else ""))


def _load_buildpy():
    spec = importlib.util.spec_from_file_location("glonass_gateware_build", REPO / "gateware" / "build.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules["glonass_gateware_build"] = mod
    spec.loader.exec_module(mod)
    return mod


# --------------------------------------------------------------------------------------------- SoC
# CSR locations that must never move (see the module docstring); the rest are allocated after them.
CSR_PINNED = {"ctrl": 0, "identifier_mem": 1, "uart": 2, "timer0": 3}
# (the receiver builds also pin the GLONASS cores: memmap.CSR_PINNED_GLONASS)


def make_soc(main_ram: str = "xip", bram_main_ram_size: int = 0x4000, sdram_phase: float | None = None, with_glonass: bool = True, l2_size: int = 8192,
             rom_size: int = 0x20000, sram_size: int = 0x2000, capture_fifo_depth: int = 512,
             rtl_copy_dir: Path | None = None, capture_ram: str = "auto", uart_fifo_depth: int = 64,
             uart_baud: int | None = None, flash_boot: bool = True,
             xip_sram_size: int = memmap.XIP_SRAM_SIZE, xip_flash_mode: str | None = None,
             xip_flash_div: int = memmap.XIP_SPIFLASH_DIV, capture_bram_size: int = memmap.CAPTURE_BRAM_SIZE,
             corr_engines: int = 0, vfe_channels: int = 0,
             ident_tag: str = "", board: str = "carrier", xip_flash_36mhz: bool = False,
             host_link: str | None = None, pps_pin: str | None = None, clkout_wdog: bool = True,
             flash_master: bool | None = None):
    """uart_baud / xip_flash_mode / sdram_phase / host_link: None = the board's (glonass/boards.py host_link,
    flash.xip_mode, sdram.phase_deg).  pps_pin (receiver SoCs, corr_engines > 0): the PPS output's ball
    (cores/pps.py, glonass/boards.py Board.pps); None = the board's default for the host link (TP6 = D5 with
    --host-link mcu_spi, none with the test-point UART, whose TX it is); "none" = no PPS output.
    xip_flash_36mhz (XIP only): the flash PHY on the PLL's 72 MHz CLKOS2, SCK 36 MHz -- see main()'s
    --xip-flash-36mhz.  host_link mcu_spi: the "uart" is the STM32 SPI link (cores/mculink.py), whose reset
    frame resets the SoC (add_soc_reset_request).  flash_master (None = on for the live SDRAM SoC, off
    elsewhere): a LiteSPI CSR master beside the memory-mapped flash, for the firmware's update service
    (firmware/gnss/update.h); never on an XIP SoC, whose CPU fetches from the flash."""
    from litex.soc.integration.soc_core import SoCCore

    from cores.crg import CarrierCRG

    B = memmap.board(board)
    link = B.host_link_of(host_link)  # KeyError: the board has no such link
    mcu_link = link.kind == "mcu_spi"
    uart_baud = uart_baud or link.baud
    xip_flash_mode = xip_flash_mode or B.flash.xip_mode
    sdram_phase = B.sdram.phase_deg if sdram_phase is None else sdram_phase
    xl = memmap.xip_layout(B.name)
    xip = main_ram == "xip"  # the firmware executes in place from the flash
    # the BIOS executes from the flash (no integrated ROM): the XIP SoCs and the SDRAM SoC, whose BIOS copies the
    # firmware into the SDRAM (block RAM is short: an integrated ROM for its ~27 KB BIOS would take ~14 EBR)
    flash_bios = xip or main_ram == "sdram"
    # the flash master (firmware/gnss/update.h): the live SDRAM SoC only -- an XIP CPU executes from the flash the
    # master would hold, and a harness build's scenario player reads it in an interrupt (a held chip select stalls it)
    if flash_master is None:
        flash_master = main_ram == "sdram" and not vfe_channels
    if flash_master and not (main_ram == "sdram" and not vfe_channels):
        raise ValueError("flash_master: only the live SDRAM SoC (not XIP, not a harness build)")
    if main_ram not in B.main_ram:
        raise ValueError(f"--main-ram {main_ram}: the {B.title} supports {', '.join(B.main_ram)}")
    if flash_bios and xip_flash_mode not in B.flash.read_modes:
        raise ValueError(f"--xip-flash-mode {xip_flash_mode}: the {B.title}'s {B.flash.part} is wired for "
                         f"{', '.join(B.flash.read_modes)}")
    if xip and not flash_boot:
        raise ValueError("--main-ram xip executes the BIOS and the firmware from the SPI flash: it needs the flash core")
    if flash_bios and not flash_boot:
        raise ValueError("--main-ram sdram executes its BIOS from the SPI flash: it needs the flash core")
    if flash_bios and (xip_sram_size % 2048 or not 8192 <= xip_sram_size <= 64 * 1024):
        raise ValueError(f"--xip-sram-size {xip_sram_size}: a multiple of 2 KiB (one DP16KD pair per 4 KiB), 8..64 KiB")

    if (corr_engines or vfe_channels) and not with_glonass:
        raise ValueError("the correlator / VFE are GLONASS peripherals: not with --bare")
    if xip_flash_36mhz and not xip:
        raise ValueError("--xip-flash-36mhz is for the XIP SoC (its CRG makes the 72 MHz PHY clock)")
    if corr_engines and with_glonass:
        pps = B.pps_pin(pps_pin, host_link)  # KeyError / ValueError: not a PPS ball / taken by the host link
    elif pps_pin is not None and pps_pin.lower() != "none":
        raise ValueError(f"--pps-pin {pps_pin}: the PPS output counts the sample hub's samples -- receiver SoCs only")
    else:
        pps = None

    class GlonassSoC(SoCCore):
        csr_map = dict(CSR_PINNED)  # SoCCore reserves these locations before allocating any other
        if corr_engines:
            csr_map.update(memmap.CSR_PINNED_GLONASS)
        # the MCU link replaces LiteX's UART: keep its interrupt line where the UART's is (uart 0, timer0 1)
        interrupt_map = {"uart": 0} if mcu_link else {}
        # the SPI flash window: pinned because the BIOS (and an XIP firmware) are LINKED at absolute addresses
        # inside it
        mem_map = {**SoCCore.mem_map, "spiflash": memmap.SPIFLASH_BASE}

        def __init__(self):
            # platforms/carrier.py: every ball, I/O standard and pull from gateware/boards/carrier.lpf;
            # the CRG runs from clkout_19m2, so the J1 pads are requested here and handed on
            from platforms.carrier import Platform as CarrierPlatform

            platform = CarrierPlatform(B)
            j1 = platform.request("j1")
            # clkout_wdog: the MAX2769B master on the gated OSCG with the CLKOUT watchdog (cores/crg.py)
            self.crg = CarrierCRG(platform, B, j1.clkout_19m2, with_flash_clock=xip_flash_36mhz,
                                  with_sdram_clock=(main_ram == "sdram"), sdram_phase=sdram_phase,
                                  with_clkout_wdog=clkout_wdog)

            SoCCore.__init__(
                self, platform, memmap.SYS_CLK_HZ,
                # ident_tag: e.g. 'seed 3' -- two P&R seeds of one configuration otherwise share
                # CONFIG_IDENTIFIER / BUILD_ID and no identity check can tell them apart
                ident=f"GLONASS-L1 LiteX SoC on {B.id_tag}" + (f" {ident_tag}" if ident_tag else ""),
                ident_version=True,
                cpu_type="vexriscv", cpu_variant="standard",
                # xip and sdram: no integrated ROM -- the CPU resets into the BIOS in the flash
                integrated_rom_size=0 if flash_bios else rom_size,
                cpu_reset_address=(memmap.SPIFLASH_BASE + xl["bios_offset"]) if flash_bios else None,
                integrated_sram_size=xip_sram_size if flash_bios else sram_size,
                integrated_main_ram_size=(bram_main_ram_size if main_ram == "bram" else 0),
                with_uart=not mcu_link, uart_name="serial", uart_baudrate=uart_baud,
                uart_fifo_depth=uart_fifo_depth,
                # runtime tuning word (CSR uart_phy_tuning_word): the firmware's UART_BAUD register
                uart_with_dynamic_baudrate=True,
            )
            if mcu_link:
                # the FPGA <-> STM32 link as the SoC's "uart": same CSR location and interrupt as LiteX's UART,
                # so the BIOS console and the firmware's UART driver run over it unchanged (docs/MCU_LINK.md)
                from cores.mculink import MCULink

                self.add_module("uart", MCULink(platform.request("mcu_spi"), memmap.SYS_CLK_HZ,
                                                tx_depth=uart_fifo_depth))
                self.irq.add("uart", use_loc_if_exists=True)
                # the STM32's reset frame (a break on its USB port): the same SoC reset as REBOOT / BIOS 'reboot'
                self.add_soc_reset_request("mcu_link", self.uart.reset_req)
                self.add_constant("GLONASS_MCU_LINK_RESET", 1)
                self.add_constant("GLONASS_HOST_LINK_MCU_SPI", 1)
                self.add_constant("GLONASS_MCU_SPI_SCK_HZ", int(self.uart.sck_hz))  # FW-9 gate (gateware/build.py)
            self.add_constant("GLONASS_UART_BAUD", uart_baud)
            self.add_constant("GLONASS_UART_BAUD_MIN", memmap.UART_BAUD_MIN)
            self.add_constant("GLONASS_UART_BAUD_MAX", memmap.UART_BAUD_MAX)
            # What the firmware must know about this board (glonass/boards.py).
            scn = B.flash.region("scenario")
            self.add_constant("GLONASS_BOARD", B.name)
            self.add_constant("GLONASS_BOARD_CARRIER", 1)
            self.add_constant("GLONASS_BOARD_ID_TAG", B.id_tag)  # firmware/gnss/proto.h ID string
            self.add_constant("GLONASS_LED_SINGLE", 1)  # firmware/gnss/led_status.h blink codes
            self.add_constant("GLONASS_CLKMON_SELF_REFERENCED", 1)  # cores/crg.py CarrierCRG
            self.add_constant("GLONASS_MCU_CLK_HZ", B.clock("clkout_19m2").hz)
            self.add_constant("GLONASS_FLASH_SIZE", B.flash.size)
            self.add_constant("GLONASS_SCENARIO_FLASH_OFFSET", scn.offset)  # firmware/gnss/hal_litex.c
            self.add_constant("GLONASS_SCENARIO_FLASH_MAX", scn.size)

            if flash_bios:
                # litespi memory-mapped, READ_1_1_2 (0x3B, 8 dummy clocks) at sys / xip_flash_div on IO0 / IO1:
                # the W25Q16RV's IO2 / IO3 are not wired (FW-14).  XIP: the CPU fetches from the flash all the
                # time; the SDRAM SoC reads it only while the BIOS runs (boot, firmware copy).  The flash is
                # written over JTAG (scripts/carrier_load.py) or by the live SDRAM SoC's update service.
                from litespi.opcodes import SpiNorFlashOpCodes as Codes
                from litex.soc.integration.soc import SoCRegion

                clk_hz = memmap.SYS_CLK_HZ // xip_flash_div
                # LiteX's add_spi_flash builds 1x / 4x PHYs only: the 1-1-2 PHY is made here and handed
                # over (mode="1x" then only names a pad set it does not request).
                # --xip-flash-36mhz (opt-in, not yet tried on a board): the PHY on the PLL's CLKOS2 (72 MHz,
                # domain "spiflash") behind LiteSPI's async FIFOs, so SCK = 72 / 2 = 36 MHz -- no harmonic
                # in the FW-9 window (x44 = 1584, x45 = 1620), a refill ~2/3 as long as at 24 MHz -- and the
                # data sampled one PHY cycle later (extra_latency 1): 3 x 13.9 ns = 41.7 ns after the rising
                # edge, the instant the 24 MHz PHY (2 x 20.8 ns) samples at.  (The PHY on clk96 for 48 MHz
                # does not close timing: 86 - 95 MHz over four seeds.)
                from litespi.phy.generic import LiteSPIPHY

                from platforms.carrier import W25Q16RV

                module = W25Q16RV(Codes.READ_1_1_2 if xip_flash_mode == "2x" else Codes.READ_1_1_1,
                                  program_cmd=Codes.PP_1_1_1)
                pads = platform.request("spiflash2x" if xip_flash_mode == "2x" else "spiflash")
                domain = "spiflash" if xip_flash_36mhz else "sys"
                phy = LiteSPIPHY(pads, module, device=platform.device, default_divisor=xip_flash_div, rate="1:1",
                                 clock_domain=domain, extra_latency=int(xip_flash_36mhz))
                # the CSR master (the live SDRAM SoC's default): firmware/gnss/update.h rewrites the flash with
                # it while the CPU runs from the SDRAM; its clk_divisor CSR stays 0 = the PHY's divisor, the
                # boot reads' SCK (FW-9 unchanged)
                self.add_spi_flash(mode="1x", phy=phy, module=module, clk_freq=clk_hz, with_master=flash_master,
                                   clock_domain=domain)
                if flash_master:
                    self.add_constant("GLONASS_FLASH_MASTER", 1)
                if xip_flash_36mhz:
                    # add_spi_flash computes the constant from sys; the PHY divides the 72 MHz clock
                    clk_hz = B.sys_pll.role_hz("flash")[0] // xip_flash_div
                    self.constants.pop("SPIFLASH_PHY_FREQUENCY")
                    self.add_constant("SPIFLASH_PHY_FREQUENCY", int(clk_hz))
                got = self.constants["SPIFLASH_PHY_FREQUENCY"]
                got = getattr(got, "value", got)
                if got != clk_hz:
                    raise ValueError(f"litespi picked a {got} Hz flash clock, not {clk_hz} (sys / even divisor only)")
                # never a quad-capable flag: with the CSR master the BIOS would then run liblitespi's generic
                # "01 43 07" status write, which on this Winbond part sets SR2.SRL and the OTP lock bit LB1
                self.constants.pop("SPIFLASH_MODULE_QUAD_CAPABLE", None)
                self.add_constant("SPIFLASH_SKIP_FREQ_INIT")  # never re-tune the divisor (FW-9, and XIP)
                flash_base = self.bus.regions["spiflash"].origin
                assert flash_base == memmap.SPIFLASH_BASE
                # the board's flash map (memmap.xip_layout)
                self.bus.add_region("rom", SoCRegion(origin=flash_base + xl["bios_offset"],
                                                     size=xl["bios_max"], linker=True))
                # the CPU must reset INTO the rom region, or LiteX silently builds no BIOS for it
                assert self.cpu.reset_address == flash_base + xl["bios_offset"], hex(self.cpu.reset_address)
                # the BIOS's flash boot: XIP jumps to the image in place, the SDRAM SoC copies it into main RAM
                self.add_constant("FLASH_BOOT_ADDRESS", flash_base + xl["fw_offset"])
                self.add_constant("FLASH_BOOT_MAX_SIZE", xl["fw_max"] - 8)
                # GLONASS_XIP_*: the flash map (BIOS slot, firmware slot); GLONASS_XIP = 0: the firmware runs
                # from the SDRAM it was copied to (firmware/gnss/linker_sdram.ld)
                self.add_constant("GLONASS_XIP", int(xip))
                self.add_constant("GLONASS_XIP_BIOS_OFFSET", xl["bios_offset"])
                self.add_constant("GLONASS_XIP_BIOS_MAX", xl["bios_max"])
                self.add_constant("GLONASS_XIP_FW_OFFSET", xl["fw_offset"])
                self.add_constant("GLONASS_XIP_FW_MAX", xl["fw_max"])
                if xip:
                    self.add_constant("GLONASS_XIP_FW_ENTRY", flash_base + xl["fw_offset"] + 8)
                self.add_constant("GLONASS_SPIFLASH_QUAD", 0)
                self.add_constant("GLONASS_SPIFLASH_DUAL", int(xip_flash_mode == "2x"))
                self.add_constant("GLONASS_SPIFLASH_CLK_HZ", clk_hz)
            elif flash_boot:
                # W25Q16RV on the configuration SPI pins (clock through USRMCLK), 1x, 3-byte READ;
                # memory-mapped + CSR master (the BIOS flash_erase_range / flash_write commands).
                # FW-9: 12 MHz, only while the flash is read or written (memmap.SPIFLASH_* note).
                # No FLASH_BOOT_ADDRESS: this ROM BIOS boots nothing from the flash and stays at the console.
                from litespi.opcodes import SpiNorFlashOpCodes as Codes

                from platforms.carrier import W25Q16RV

                self.add_spi_flash(mode="1x", module=W25Q16RV(Codes.READ_1_1_1, program_cmd=Codes.PP_1_1_1),
                                   clk_freq=memmap.SPIFLASH_CLK_HZ, with_master=True)
                self.add_constant("SPIFLASH_SKIP_FREQ_INIT")  # keep sys/SPIFLASH_DIV, no auto-tune

            if main_ram == "sdram":
                # SDRAM: W9825G6KB-6, full rate at sys (48 MHz), CAS latency 2, clock = sys_ps (CLKOS2 at
                # sdram_phase).  cores/sdram.py: the FW-12 module class and start-up sequence, DQM high and
                # nothing but DESELECT from configuration until the BIOS has run that start-up.
                from cores.sdram import CarrierSDRPHY, W9825G6KB, start_in_software_control

                self.sdrphy = CarrierSDRPHY(platform.request("sdram"), memmap.SYS_CLK_HZ)
                self.add_sdram("sdram", phy=self.sdrphy, module=W9825G6KB(memmap.SYS_CLK_HZ, "1:1"),
                               l2_cache_size=l2_size)
                start_in_software_control(self.sdram.dfii)
                self.comb += self.sdrphy.dqm_hold.eq(~self.sdram.dfii._control.fields.sel)
                self.add_constant("GLONASS_SDRAM_CL", self.sdrphy.settings.cl)
                assert self.bus.regions["main_ram"].origin == memmap.MAIN_RAM_BASE
                assert self.bus.regions["main_ram"].size == memmap.MAIN_RAM_SIZE
            elif main_ram == "bram":
                # a small BRAM main_ram at the same address, for the BIOS's memory commands
                assert self.bus.regions["main_ram"].origin == memmap.MAIN_RAM_BASE
            else:
                assert "main_ram" not in self.bus.regions  # XIP: firmware in flash, data in sram
            self.add_constant("GLONASS_MAIN_RAM_SDRAM", int(main_ram == "sdram"))
            # Where captures land and how much of each one the CPU can read back:
            #   sdram: LiteDRAM DMA, the whole 28 MiB buffer; bram: first CAPTURE_BRAM_SIZE bytes
            #   (BRAM at GLONASS_CAPTURE_BASE); none: null sink (checksum / checker CSRs only).
            cap = capture_ram if capture_ram != "auto" else {"sdram": "sdram", "xip": "bram"}.get(main_ram, "none")
            if (cap == "sdram") != (main_ram == "sdram"):
                raise ValueError(f"--capture-ram {cap} needs --main-ram {'sdram' if cap == 'sdram' else 'bram'}")
            self.capture_ram = cap
            if cap == "bram" and not (0 < capture_bram_size <= memmap.CAPTURE_BRAM_SIZE and capture_bram_size % 2048 == 0):
                raise ValueError(f"capture BRAM size {capture_bram_size}: 2 KiB steps up to {memmap.CAPTURE_BRAM_SIZE}")
            buf_size = {"sdram": memmap.CAPTURE_SIZE, "bram": capture_bram_size, "none": 0}[cap]
            self.add_constant("GLONASS_CAPTURE_BUF_SIZE", buf_size)
            self.add_constant("GLONASS_CAPTURE_RAM_" + cap.upper(), 1)

            for name in ("FIRMWARE_BASE", "FIRMWARE_SIZE", "CAPTURE_BASE", "CAPTURE_SIZE",
                         "CAPTURE_MAX_SAMPLES", "SAMPLE_RATE_HZ"):
                self.add_constant(f"GLONASS_{name}", getattr(memmap, name))
            if main_ram == "sdram":
                self.add_constant("GLONASS_SDRAM_PHASE_DEG", int(sdram_phase))

            led = platform.request("user_led")  # B5, polarity from the board profile
            if with_glonass:
                from cores.glonass import add_glonass_peripherals

                pps_pad = None
                if pps is not None:
                    pps_pad = platform.request("pps", B.pps.index(pps))  # platforms/carrier.py: an alias of TP6's port
                add_glonass_peripherals(self, platform, led, RTL, rtl_copy_dir, capture_fifo_depth,
                                        capture_bram_bytes=buf_size if cap == "bram" else 0,
                                        corr_engines=corr_engines, vfe_channels=vfe_channels, pads=j1,
                                        led_active_high=B.leds[0].active_high,
                                        pps_pad=pps_pad, pps_ball=pps.pin.ball if pps is not None else None)
            else:
                from litex.soc.cores.led import LedChaser
                from migen import Cat

                self.leds = LedChaser(pads=Cat(led), sys_clk_freq=memmap.SYS_CLK_HZ)

    return GlonassSoC()


# ------------------------------------------------------------------------------------ build driver
def run_logged(cmd: str, cwd: Path, log, timeout: float = 3600) -> int:
    log.write(f"\n$ {cmd}\n")
    log.flush()
    p = subprocess.Popen(cmd, cwd=str(cwd), shell=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                         text=True, errors="replace")
    t0 = time.monotonic()
    for line in p.stdout:
        log.write(line)
        if re.search(r"Max frequency for clock|ERROR|error:|Program finished|"
                     r"^Info:\s+(TRELLIS_\w+|DP16KD|MULT18X18D|EHXPLLL):\s+\d+/", line):
            sys.stdout.write("  | " + line)
    p.wait(timeout=max(1, timeout - (time.monotonic() - t0)))
    log.flush()
    return p.returncode


FMAX_RE = re.compile(r"Max frequency for clock\s+'([^']+)': ([0-9.]+) MHz \((PASS|FAIL) at ([0-9.]+) MHz\)")


def pre_bitstream_gate(gw: Path, name: str, log_text: str, timing_strict: bool, board: str = "carrier") -> None:
    """FW-9 + timing, after nextpnr and before ecppack: raise SystemExit on a violation so no bitstream is
    ever produced for it.  ``board``: whose FW-9 allowlist applies (gateware/build.py FW9_BOARDS)."""
    build = _load_buildpy()
    probs = build.fw9_check(board, str(gw / f"{name}.json"), log_text)
    # the SPI flash clock is made by logic (litespi clkgen -> USRMCLK), not a PLL / derived net:
    # checked from the build's own constants (csr.csv) against FW9_FLASH_CLOCKS
    probs += build.fw9_check_litex_flash(gw.parent, board)
    if probs:
        raise SystemExit("soc.py: FW-9 clock rule violated -- no bitstream produced:\n  " + "\n  ".join(probs))
    # nextpnr prints an estimate after placement and the real figure after routing: judge each
    # clock on its LAST report (the post-route one), not on the placement estimate
    last = {}
    for m in FMAX_RE.finditer(log_text):
        last[m.group(1)] = m.group(3)
    fails = [clk for clk, verdict in last.items() if verdict == "FAIL"]
    if fails and timing_strict:
        raise SystemExit(f"soc.py: timing FAILED on {sorted(set(fails))} -- no bitstream produced "
                         f"(--timing-allow-fail to build anyway)")


def build_gateware(gw: Path, name: str, seed: int, timing_strict: bool, nextpnr_args: str = "",
                   board: str = "carrier") -> Path:
    """Run LiteX's generated yosys/nextpnr/ecppack commands ourselves, with checks."""
    bat = gw / f"build_{name}.bat"
    sh = gw / f"build_{name}.sh"
    script = bat if bat.exists() else sh
    cmds = [l.strip() for l in script.read_text().splitlines()
            if l.strip().startswith(("yosys", "nextpnr-ecp5", "ecppack"))]
    cmds = [re.sub(r"\s*\|\|\s*exit( /b)?\s*$", "", c) for c in cmds]
    t_start = time.time() - 2
    logp = gw / "build.log"
    bit = gw / f"{name}.bit"
    for stale in (bit, gw / f"{name}.svf"):  # a failed build must not leave an older .bit behind
        if stale.exists():
            stale.unlink()
    ran: list[str] = []
    with open(logp, "w", encoding="utf-8") as log:
        for c in cmds:
            if c.startswith("nextpnr-ecp5"):
                c = re.sub(r"--seed \d+", f"--seed {seed}", c)
                if "--router" not in c:
                    c += " --router router1"  # router2 crashes in this nextpnr build
                if nextpnr_args:
                    c += " " + nextpnr_args
                if timing_strict:
                    c = c.replace("--timing-allow-fail", "")
            ran.append(c if not c.startswith("ecppack") else
                       f"(build.py run_ecppack, uncompressed) {name}.config -> {name}.bit / {name}.svf")
            if c.startswith("ecppack"):
                log.flush()
                pre_bitstream_gate(gw, name, logp.read_text(encoding="utf-8", errors="replace"), timing_strict,
                                   board)
                # gateware/build.py run_ecppack: absolute exe path, several equivalent forms, and a
                # crashed run (0xC0000374 / 0xC0000005 on Windows) accepted only if a second run
                # reproduces the .bit byte-for-byte.  Uncompressed.
                log.write("\n$ (build.py run_ecppack) " + c + "\n")
                build = _load_buildpy()
                ok = build.run_ecppack(gw, gw / f"{name}.config", bit, gw / f"{name}.svf")
                rc = 0 if ok else 1
            else:
                rc = run_logged(c, gw, log)
            if rc != 0:
                raise SystemExit(f"build step failed (exit {rc:#x}): {c}\n  log: {logp}")
    for f in (gw / f"{name}.json", gw / f"{name}.config", bit):
        if not f.exists() or f.stat().st_mtime < t_start:
            raise SystemExit(f"{f} missing or stale after the build (a tool failed silently?) -- see {logp}")
    replace_litex_script(gw, name, ran)
    return logp


def replace_litex_script(gw: Path, name: str, ran: list[str]) -> None:
    """LiteX's generated build_<name>.bat/.sh says '--timing-allow-fail --seed 1' with the
    default router (router2 crashes in this nextpnr build; seed 1 may be the seed that fails timing),
    and it writes no build.log -- a hand rebuild with it would produce a new .bit next to the old PASS
    log.  Once soc.py's own run has finished, the script is replaced by one that REFUSES to run and
    records, as comments, the commands that were actually run (the FW-9 + timing gate runs before
    ecppack only in soc.py).  Rebuild with soc.py (--seed / --timing-allow-fail as needed)."""
    for script in (gw / f"build_{name}.bat", gw / f"build_{name}.sh"):
        if not script.exists():
            continue
        bat = script.suffix == ".bat"
        rem = "rem " if bat else "# "
        lines = ["@echo off"] if bat else ["#!/bin/sh"]
        lines.append(f"{rem}Replaced by gateware/litex/soc.py after its own build: LiteX's")
        lines.append(f"{rem}generated script ran nextpnr with --timing-allow-fail --seed 1 and the default router")
        lines.append(f"{rem}and wrote no build.log.  The commands soc.py actually ran (log: build.log):")
        for c in ran:
            lines.append(f"{rem}  {c}")
        msg = "this build was made by gateware/litex/soc.py: rebuild with soc.py, not this script"
        lines.append(f"echo {msg}")
        lines.append("exit /b 1" if bat else "exit 1")
        eol = "\r\n" if bat else "\n"
        script.write_text(eol.join(lines) + eol, encoding="utf-8", newline="")


def report(gw: Path, name: str, logp: Path, board: str = "carrier") -> dict:
    text = logp.read_text(encoding="utf-8", errors="replace")
    out: dict = {"log": str(logp)}
    # utilisation block (last one)
    blocks = text.split("Info: Device utilisation:")
    if len(blocks) > 1:
        util = {}
        for l in blocks[-1].splitlines()[1:40]:
            m = re.match(r"Info:\s+(\S+):\s+(\d+)/\s*(\d+)\s+(\d+)%", l)
            if m:
                util[m.group(1)] = (int(m.group(2)), int(m.group(3)), int(m.group(4)))
            elif util and not l.startswith("Info:  "):
                break
        out["utilisation"] = util
    fmax = {}
    for m in FMAX_RE.finditer(text):
        fmax[m.group(1)] = (float(m.group(2)), m.group(3), float(m.group(4)))
    out["fmax"] = fmax
    build = _load_buildpy()
    probs = build.fw9_check(board, str(gw / f"{name}.json"), text)
    out["fw9_problems"] = probs
    out["fw9_summary"] = build.fw9_summary(str(gw / f"{name}.json"), text) + build.fw9_flash_summary(gw.parent)
    out["fw9_problems"] += build.fw9_check_litex_flash(gw.parent, board)
    return out


def write_memmap_header(out: Path, xip: bool = False, receiver: dict | None = None,
                        board: str = "carrier", sdram_fw: bool = False) -> Path:
    inc = out / "software" / "include" / "generated"
    inc.mkdir(parents=True, exist_ok=True)
    p = inc / "glonass_memmap.h"
    p.write_text(memmap.c_header(), encoding="utf-8", newline="\n")
    if receiver:
        # correlator / VFE register offsets + the build's channel counts (glonass_map.md)
        (inc / "glonass_regs.h").write_text(memmap.c_regs_header(**receiver), encoding="utf-8", newline="\n")
    if xip:
        # linker fragment for the XIP firmware (firmware/gnss/linker.ld INCLUDEs it): the image is
        # executed where the BIOS finds it, just after the 8-byte flash-boot header
        xl = memmap.xip_layout(board)
        entry = memmap.SPIFLASH_BASE + xl["fw_offset"] + 8
        (inc / "glonass_xip.ld").write_text(
            "/* Auto-generated by gateware/litex/soc.py from memmap.py -- do not edit. */\n"
            "MEMORY {\n"
            f"\txipflash : ORIGIN = 0x{entry:08x}, LENGTH = 0x{xl['fw_max'] - 8:08x}\n"
            "}\n", encoding="utf-8", newline="\n")
    if sdram_fw:
        # linker fragment for the SDRAM firmware (firmware/gnss/linker_sdram.ld INCLUDEs it): linked where the
        # BIOS copies the image (the start of main RAM), at most the firmware slot less its 8-byte header
        xl = memmap.xip_layout(board)
        size = min(xl["fw_max"] - 8, memmap.FIRMWARE_SIZE)
        (inc / "glonass_sdram.ld").write_text(
            "/* Auto-generated by gateware/litex/soc.py from memmap.py -- do not edit. */\n"
            "MEMORY {\n"
            f"\tfwram : ORIGIN = 0x{memmap.FIRMWARE_BASE:08x}, LENGTH = 0x{size:08x}\n"
            "}\n", encoding="utf-8", newline="\n")
    return p


def _ident_tag(args, corr_engines: int) -> str:
    """CONFIG_IDENTIFIER tag of a receiver P&R build: target, sram size and seed, e.g. 'live sram48k sdram
    mcu seed 3'.  Builds started together (seed_sweep.sh) share LiteX's timestamp, so without it two seeds
    -- or a harness and a live build -- would share CONFIG_IDENTIFIER / BUILD_ID and no identity check
    (carrier_load.py, the BUILD_ID register) could tell them apart."""
    if not (args.build and not args.no_compile_gateware and corr_engines):
        return ""
    tag = args.target or "custom"
    if args.xip_sram_size != memmap.XIP_SRAM_SIZE:
        tag += f" sram{args.xip_sram_size // 1024}k"
    if getattr(args, "xip_flash_36mhz", False):
        tag += " flash36"
    if getattr(args, "main_ram", "xip") == "sdram":
        tag += " sdram"
        if getattr(args, "sdram_phase", None) is not None:  # a phase-sweep image (docs/CARRIER_BRINGUP.md)
            tag += f" ph{args.sdram_phase:g}"
    if getattr(args, "host_link", None) == "mcu_spi":
        tag += " mcu"
    if getattr(args, "pps_pin", None) is not None:  # --pps-pin given: an alternative ball, or none
        tag += f" pps-{args.pps_pin.lower()}"
    if getattr(args, "no_clkout_wdog", False):  # the MAX2769B master on sys
        tag += " no-wdog"
    if getattr(args, "no_flash_master", False):  # the SDRAM SoC without the update path
        tag += " no-fm"
    return f"{tag} seed {args.seed}"


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--board", default="carrier", choices=BOARDS,
                    help="glonass/boards.py profile (default carrier, the Rev D board)")
    ap.add_argument("--output-dir", default=None,
                    help="default <build-root>/carrier_<target or main-ram>, + _sdram for a target on --main-ram "
                         "sdram, + _mcu for --host-link mcu_spi")
    ap.add_argument("--target", default=None, choices=sorted(memmap.TARGETS),
                    help="receiver build: live (the RF module's samples) or harness (a virtual front end in their "
                         "place); presets in memmap.TARGETS; --main-ram sdram or xip")
    ap.add_argument("--corr-engines", type=int, default=None,
                    help="correlator engines x 5 channels (0 = no correlator / sample hub; target default 2)")
    ap.add_argument("--vfe-channels", type=int, default=None,
                    help="virtual front end channels (even, 0 = none; harness default 10)")
    ap.add_argument("--build", action="store_true", help="generate + compile software + gateware")
    ap.add_argument("--no-compile-gateware", action="store_true")
    ap.add_argument("--no-compile-software", action="store_true")
    ap.add_argument("--main-ram", default="xip", choices=("xip", "sdram", "bram"),
                    help="sdram (the primary image): 32 MiB SDRAM, BIOS in the flash, firmware copied into the "
                         "SDRAM; xip (default): no main RAM -- BIOS + firmware execute in place from the SPI flash, "
                         "data in --xip-sram-size of BRAM; bram: small BRAM main RAM with the BIOS in integrated "
                         "ROM (a self-test SoC that needs nothing in the flash)")
    ap.add_argument("--xip-sram-size", type=lambda x: int(x, 0), default=memmap.XIP_SRAM_SIZE,
                    help="sdram / xip: BRAM for firmware .data/.bss/.ramtext/stack (default 44 KiB; multiple of "
                         "2 KiB; the images for the board take 0xC000 = 48 KiB)")
    ap.add_argument("--xip-flash-mode", default=None, choices=("2x", "1x"),
                    help="sdram / xip: flash read mode, default the board's: 2x = READ_1_1_2 (IO2 / IO3 are not "
                         "wired, FW-14)")
    ap.add_argument("--xip-flash-36mhz", action="store_true",
                    help="xip: read the flash at 36 MHz (PHY on the PLL's 72 MHz CLKOS2) instead of sys/2 = "
                         "24 MHz; opt-in, not yet tried on a board (docs/CARRIER_BRINGUP.md 'CPU budget')")
    ap.add_argument("--xip-flash-div", type=int, default=memmap.XIP_SPIFLASH_DIV,
                    help="sdram / xip: flash clock = sys / this even divisor (FW-9: only 2 = 24 MHz and 4 = 12 MHz "
                         "keep every harmonic off the GLONASS channels)")
    ap.add_argument("--capture-bram-size", type=lambda x: int(x, 0), default=memmap.CAPTURE_BRAM_SIZE,
                    help="BRAM capture buffer bytes (2 KiB steps, max 32 KiB)")
    ap.add_argument("--bram-main-ram-size", type=lambda x: int(x, 0), default=0x4000)
    ap.add_argument("--capture-ram", default="auto", choices=("auto", "sdram", "bram", "none"),
                    help="capture sink: sdram (LiteDRAM DMA, needs --main-ram sdram), bram (32 KiB BRAM "
                         "buffer the CPU reads at GLONASS_CAPTURE_BASE), none (null sink); auto = sdram with "
                         "--main-ram sdram, bram with xip, none with bram")
    ap.add_argument("--uart-fifo-depth", type=int, default=64)
    ap.add_argument("--host-link", default=None, choices=("uart", "mcu_spi"),
                    help="the SoC's uart (BIOS console + receiver stream): uart (default) = the test points TP6 / "
                         "TP7; mcu_spi = the STM32 SPI link, which the STM32 forwards to the PC's USB "
                         "(docs/MCU_LINK.md; the primary image)")
    ap.add_argument("--pps-pin", default=None,
                    help="PPS output ball of a receiver SoC (glonass/boards.py Board.pps; cores/pps.py): default the "
                         "board's -- TP6 = D5, with --host-link mcu_spi only; 'none' = no PPS output")
    ap.add_argument("--uart-baud", type=int, default=None,
                    help="UART reset/BIOS baud, default the board's (115,200); the firmware can change it at run time")
    ap.add_argument("--no-flash-boot", action="store_true",
                    help="bram: no SPI flash core")
    ap.add_argument("--sdram-phase", type=float, default=None,
                    help="SDRAM clock phase vs sys, degrees; default the board's, 90 (cores/sdram.py; sweep 45 / 135)")
    ap.add_argument("--bare", action="store_true", help="no GLONASS peripherals")
    ap.add_argument("--l2-size", type=int, default=8192)
    ap.add_argument("--capture-fifo-depth", type=int, default=None, help="default 512 (targets: memmap.TARGETS)")
    ap.add_argument("--no-clkout-wdog", action="store_true",
                    help="the MAX2769B configuration master on sys (auto-start 10 ms after the PLL's first lock), "
                         "without the CLKOUT watchdog on the gated OSCG (gateware/rtl/max2769b_wdog.v)")
    ap.add_argument("--no-flash-master", action="store_true",
                    help="--main-ram sdram: no LiteSPI CSR master beside the flash, so the firmware's update service "
                         "answers NO_FLASH (firmware/gnss/update.h)")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--nextpnr-args", default="", help="extra nextpnr-ecp5 arguments (e.g. --tmg-ripup)")
    ap.add_argument("--timing-allow-fail", action="store_true", help="do not fail on nextpnr timing")
    ap.add_argument("--libc-mode", default="minimal", choices=("minimal", "full"))
    args = ap.parse_args(argv)
    tgt = memmap.TARGETS.get(args.target, {}) if args.target else {}
    if tgt and args.main_ram == "bram":
        ap.error("--target builds need --main-ram sdram or xip")
    if args.no_flash_master and args.main_ram != "sdram":
        ap.error("--no-flash-master: only the SDRAM SoC has the flash master")
    links = [h.kind for h in memmap.board(args.board).host_links]
    if args.host_link and args.host_link not in links:
        ap.error(f"--host-link {args.host_link}: the {args.board} has no host link {args.host_link!r} ({', '.join(links)})")
    corr_engines = args.corr_engines if args.corr_engines is not None else tgt.get("corr_engines", 0)
    vfe_channels = args.vfe_channels if args.vfe_channels is not None else tgt.get("vfe_channels", 0)
    fifo_depth = args.capture_fifo_depth or tgt.get("capture_fifo_depth", 512)

    out = Path(args.output_dir or default_output_dir(args.board, args.target, args.main_ram, args.host_link)).resolve()
    if " " in str(out):
        ap.error(f"--output-dir {out}: LiteX cannot build under a path with spaces")
    from litex.soc.integration.builder import Builder

    soc = make_soc(main_ram=args.main_ram, bram_main_ram_size=args.bram_main_ram_size, sdram_phase=args.sdram_phase, with_glonass=not args.bare, l2_size=args.l2_size,
                   capture_fifo_depth=fifo_depth, rtl_copy_dir=out / "gateware" / "rtl_glonass",
                   capture_ram=args.capture_ram, uart_fifo_depth=args.uart_fifo_depth,
                   uart_baud=args.uart_baud, flash_boot=not args.no_flash_boot,
                   xip_sram_size=args.xip_sram_size, xip_flash_mode=args.xip_flash_mode,
                   xip_flash_div=args.xip_flash_div, capture_bram_size=args.capture_bram_size,
                   corr_engines=corr_engines, vfe_channels=vfe_channels,
                   ident_tag=_ident_tag(args, corr_engines), board=args.board,
                   xip_flash_36mhz=args.xip_flash_36mhz, host_link=args.host_link, pps_pin=args.pps_pin,
                   clkout_wdog=not args.no_clkout_wdog,
                   flash_master=False if args.no_flash_master else None)
    builder = Builder(soc, output_dir=str(out), csr_csv=str(out / "csr.csv"), csr_json=str(out / "csr.json"),
                      compile_software=not args.no_compile_software, compile_gateware=False,
                      libc_mode=args.libc_mode)
    t_start = time.time() - 2
    builder.build(build_name=BUILD_NAME, run=False)
    receiver = ({"corr_engines": corr_engines, "vfe_channels": vfe_channels,
                 "target": args.target or "custom"} if corr_engines else None)
    hdr = write_memmap_header(out, xip=args.main_ram == "xip", receiver=receiver, board=args.board,
                              sdram_fw=args.main_ram == "sdram")
    print(f"soc.py: headers in {out / 'software' / 'include' / 'generated'} (+ {hdr.name}); csr map {out / 'csr.csv'}")
    if not args.no_compile_software:
        bios = out / "software" / "bios" / "bios.bin"
        if not bios.exists() or bios.stat().st_mtime < t_start:
            raise SystemExit(f"{bios} missing or stale")
        print(f"soc.py: BIOS {bios} ({bios.stat().st_size} B)")
    if args.build and not args.no_compile_gateware:
        gw = out / "gateware"
        logp = build_gateware(gw, BUILD_NAME, args.seed, timing_strict=not args.timing_allow_fail,
                              nextpnr_args=args.nextpnr_args, board=args.board)
        r = report(gw, BUILD_NAME, logp, args.board)
        bit = gw / f"{BUILD_NAME}.bit"
        print(f"soc.py: bitstream {bit} ({bit.stat().st_size} B, md5 {hashlib.md5(bit.read_bytes()).hexdigest()})")
        for k, (u, n, pct) in r.get("utilisation", {}).items():
            if k in ("TRELLIS_COMB", "TRELLIS_FF", "DP16KD", "MULT18X18D", "EHXPLLL", "TRELLIS_IO", "TRELLIS_RAMW"):
                print(f"  {k:<14} {u:>6}/{n:<6} {pct}%")
        for clk, (f, verdict, want) in r["fmax"].items():
            print(f"  Fmax {clk}: {f:.2f} MHz ({verdict} at {want:.2f})")
        for l in r["fw9_summary"]:
            print("  FW-9: " + l)
        if r["fw9_problems"]:
            print("soc.py: FW-9 FAILED:\n  " + "\n  ".join(r["fw9_problems"]))
            return 3
        print("soc.py: FW-9 PASS")
        if any(v[1] == "FAIL" for v in r["fmax"].values()) and not args.timing_allow_fail:
            print("soc.py: timing FAILED")
            return 4
    return 0


if __name__ == "__main__":
    sys.exit(main())
