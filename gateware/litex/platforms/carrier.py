"""LiteX platform of the GLONASS carrier, Rev D (glonass/boards.py CARRIER), from gateware/boards/carrier.lpf.

Balls, I/O standards and pulls are the generated constraint file's (gateware/tools/gen_carrier_lpf.py
from hardware/lib/carrier_pin_allocation.json): this module PARSES it, so a pin change on the hardware
side reaches the SoC through the one regenerated file.  It groups the ports into the resources soc.py
and cores/glonass.py request and adds what the .lpf does not carry:

    j1            the ten RF-module signals: clkout_19m2 on A7 (PCLKT0_0), the seven module outputs on
                  bank 0 (LVCMOS33, PULLMODE=DOWN), spi_cs_n / spi_sclk / spi_sdata on bank 7 (LVCMOS25)
    serial        the bring-up UART on the test points: tx = fpga_tp1 (D5, TP6), rx = fpga_tp2 (E5, TP7)
                  with a pull-up added here -- an unconnected RX must idle at mark, or the BIOS reads
                  breaks
    user_led      the green LED DS1 (B5)
    btn_n         SW1 (C5; R31 10 k pull-up on the board)
    mcu_clk_19m2  the STM32's HSE input (A3, DRIVE=4 SLEWRATE=SLOW from the .lpf)
    spiflash      the configuration flash U9, 1x: cs_n N8, mosi T8, miso T7 (sysCONFIG pins, not in the .lpf)
    spiflash2x    the same flash, 1-1-2: dq = T8 T7 (IO2 / IO3 reach only pull-ups: FW-14)
    sdram, sdram_clock
                  the W9825G6KB (soc.py --main-ram sdram, cores/sdram.py)
    mcu_spi       the FPGA <-> STM32 SPI link (soc.py --host-link mcu_spi, cores/mculink.py), MISO pulled up
    pps           the PPS output (cores/pps.py) on the board profile's PPS balls (TP6 = fpga_tp1, D5):
                  an ALIAS of the serial resource's tx, with DRIVE / SLEWRATE from the profile; soc.py requests
                  it only in --host-link mcu_spi builds, which do not request serial
    ft245, ft_clk12
                  the FT2232H FIFO, not used (the PC link is the STM32's USB);
                  a SoC requests only what it uses, the rest stays tristated (FW-12: SDRAM DQ undriven in
                  the XIP / bram SoCs; FW-9: G16 (ft_clk12) static)

SYSCONFIG: MCCLK 38.8 MHz instead of the 2.4 MHz default (1.94 s -> 0.12 s to load an uncompressed
bitstream; 38.8 x 41 = 1590.8, x 42 = 1629.6 MHz: no harmonic in the FW-9 window, and the W25Q16RV reads
03h up to 66 MHz) and CONFIG_IOVOLTAGE=3.3 (bank 8 is on +3V3_DIG).  The SPI read mode stays the default
single-bit read: never QUAD (FW-14; ecppack is never given --spimode).

A bitstream for another board must never run on the carrier, nor the reverse: its outputs may land on balls
that something else drives.  scripts/carrier_load.py checks the board of a build before it writes
(glonass/boards.py build_board).
"""

from __future__ import annotations

import re
from pathlib import Path

from litex.build.generic_platform import IOStandard, Misc, Pins, Subsignal
from litex.build.lattice import LatticeECP5Platform
from litespi.ids import SpiNorFlashManufacturerIDs
from litespi.opcodes import SpiNorFlashOpCodes as Codes
from litespi.spi_nor_flash_module import SpiNorFlashModule

REPO = Path(__file__).resolve().parents[3]

# the J1 contract (hardware/INTERFACE.md)
J1_PORTS = ("clkout_19m2", "adc_i1", "adc_i0", "adc_q1", "adc_q0", "spi_cs_n", "spi_sclk", "spi_sdata",
            "pll_ld", "antflag")
FLASH_IO_TYPE = "LVCMOS33"  # bank 8 = +3V3_DIG (SYSCONFIG CONFIG_IOVOLTAGE=3.3)


def lpf_ports(path) -> dict[str, tuple[str, str, dict[str, str]]]:
    """{port: (ball, IO_TYPE, {other IOBUF attribute: value})} from the LOCATE / IOBUF lines of an .lpf."""
    text = Path(path).read_text(encoding="utf-8")
    sites = dict(re.findall(r'^LOCATE COMP "([^"]+)" SITE "([^"]+)";', text, re.M))
    out = {}
    for port, attrs in re.findall(r'^IOBUF PORT "([^"]+)" ([^;]*);', text, re.M):
        kv = dict(a.split("=", 1) for a in attrs.split())
        out[port] = (sites[port], kv.pop("IO_TYPE"), kv)
    if set(out) != set(sites):
        raise ValueError(f"{path}: LOCATE without IOBUF or IOBUF without LOCATE: {sorted(set(out) ^ set(sites))}")
    return out


def _cons(io_type: str, attrs: dict, **override) -> list:
    return [IOStandard(io_type)] + [Misc(f"{k}={v}") for k, v in {**attrs, **override}.items()]


def _sub(name: str, ports: dict, port: str, **override) -> Subsignal:
    ball, io_type, attrs = ports.pop(port)
    return Subsignal(name, Pins(ball), *_cons(io_type, attrs, **override))


def _bus(name: str, ports: dict, members: list[str]) -> Subsignal:
    """A multi-bit Subsignal from single-bit .lpf ports, which must share one I/O standard."""
    got = [ports.pop(p) for p in members]
    kinds = {(t, tuple(sorted(a.items()))) for _, t, a in got}
    if len(kinds) != 1:
        raise ValueError(f"{name}: the .lpf gives its bits different I/O settings: {kinds}")
    _, io_type, attrs = got[0]
    return Subsignal(name, Pins(" ".join(b for b, _, _ in got)), *_cons(io_type, attrs))


def _single(name: str, ports: dict, port: str, **override) -> tuple:
    ball, io_type, attrs = ports.pop(port)
    return (name, 0, Pins(ball), *_cons(io_type, attrs, **override))


def io(board, lpf=None) -> list:
    """The platform's resources for board profile ``board`` (glonass.boards.CARRIER).  Every port of the
    .lpf lands in exactly one resource (ValueError otherwise), so the platform covers the whole board."""
    ports = lpf_ports(lpf or REPO / board.lpf)
    bits = lambda stem: sorted((p for p in ports if p.startswith(stem + "[")),  # noqa: E731
                               key=lambda p: int(p[len(stem) + 1:-1]))
    hl, flash = board.host_link, board.flash
    # the PPS balls: aliases of ports another resource takes (read, not popped), so built first
    pps = [("pps", i, Pins(ports[p.pin.port][0]),
            *_cons(ports[p.pin.port][1], ports[p.pin.port][2], DRIVE=str(p.drive_ma), SLEWRATE=p.slew))
           for i, p in enumerate(board.pps)]
    res = [
        ("j1", 0, *[_sub(p, ports, p) for p in J1_PORTS]),
        ("serial", 0, _sub("tx", ports, hl.tx.port), _sub("rx", ports, hl.rx.port, PULLMODE="UP")),
        _single("user_led", ports, board.leds[0].port),
        _single(board.reset.port, ports, board.reset.port),
        _single("mcu_clk_19m2", ports, "mcu_clk_19m2"),
        _single("sdram_clock", ports, "sdram_clk"),
        ("sdram", 0,
            _bus("a", ports, bits("sdram_a")), _bus("dq", ports, bits("sdram_dq")),
            _sub("we_n", ports, "sdram_we_n"), _sub("ras_n", ports, "sdram_ras_n"),
            _sub("cas_n", ports, "sdram_cas_n"), _sub("cs_n", ports, "sdram_cs_n"),
            _sub("cke", ports, "sdram_cke"), _bus("ba", ports, bits("sdram_ba")),
            _bus("dm", ports, ["sdram_dqml", "sdram_dqmh"])),
        ("ft245", 0,
            _sub("clk", ports, "ft_clk60"), _bus("data", ports, bits("ft_d")),
            _sub("rxf_n", ports, "ft_rxf_n"), _sub("txe_n", ports, "ft_txe_n"),
            _sub("rd_n", ports, "ft_rd_n"), _sub("wr_n", ports, "ft_wr_n"),
            _sub("oe_n", ports, "ft_oe_n"), _sub("siwua", ports, "ft_siwu_n")),
        _single("ft_clk12", ports, "ft_clk12"),
        # the FPGA <-> STM32 link (soc.py --host-link mcu_spi): a pull-up on MISO, so a missing / silent MCU
        # reads 0xFF (bad magic) instead of a floating input
        ("mcu_spi", 0,
            _sub("nss", ports, "mcu_spi_nss"), _sub("sck", ports, "mcu_spi_sck"),
            _sub("miso", ports, "mcu_spi_miso", PULLMODE="UP"), _sub("mosi", ports, "mcu_spi_mosi")),
        # the configuration flash (bank 8 sysCONFIG balls, so not in the .lpf); clock through USRMCLK
        ("spiflash", 0,
            Subsignal("cs_n", Pins(flash.cs_n)), Subsignal("mosi", Pins(flash.dq[0])),
            Subsignal("miso", Pins(flash.dq[1])), IOStandard(FLASH_IO_TYPE)),
        ("spiflash2x", 0,
            Subsignal("cs_n", Pins(flash.cs_n), Misc("PULLMODE=UP")),
            Subsignal("dq", Pins(" ".join(flash.dq[:2])), Misc("PULLMODE=UP")),
            IOStandard(FLASH_IO_TYPE)),
    ]
    if ports:
        raise ValueError(f"{board.lpf}: ports without a platform resource: {sorted(ports)}")
    return res + pps


class Platform(LatticeECP5Platform):
    """The carrier (no default clock: cores/crg.py CarrierCRG makes every clock from CLKOUT_19M2)."""

    def __init__(self, board, toolchain: str = "trellis"):
        LatticeECP5Platform.__init__(self, board.device, io(board), toolchain=toolchain)
        self.board = board
        if board.sysconfig:
            self.add_platform_command(f"SYSCONFIG {board.sysconfig};")


class W25Q16RV(SpiNorFlashModule):
    """Winbond W25Q16RV, U9 (the -Q part: QE = 1 fixed, IO2 / IO3 only reach pull-ups R41 / R42).  JEDEC
    EF 40 15, 2 MiB, 03h up to 66 MHz; 3Bh = 1-1-2 with 8 dummy clocks for XIP (data sheet Rev K)."""

    manufacturer_id = SpiNorFlashManufacturerIDs.WINBOND
    device_id = 0x4015
    name = "w25q16rv"

    total_size = 2097152  # bytes
    page_size = 256  # bytes
    total_pages = 8192

    supported_opcodes = [
        Codes.READ_1_1_1,
        Codes.READ_1_1_1_FAST,
        Codes.READ_1_1_2,
        Codes.PP_1_1_1,
    ]
    dummy_bits = 8
