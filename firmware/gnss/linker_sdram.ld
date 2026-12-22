/* linker_sdram.ld -- receiver application, SDRAM build (gateware/litex/soc.py --board carrier --main-ram sdram).
 *
 * The carrier's SDRAM SoC keeps its BIOS in the flash; the BIOS starts and memtests the SDRAM, then copies
 * this image from the flash firmware slot (<u32 len><u32 crc32><image>, the same slot and format as the XIP
 * build) to the start of main RAM and jumps to its first byte.  Code and read-only data therefore run from
 * the SDRAM ('fwram' from generated/glonass_sdram.ld: main RAM base, at most the flash slot less its
 * header), through the 4 KiB I-cache and the SoC's 8 KiB L2 cache: an I-cache refill costs tens of cycles
 * instead of the XIP build's hundreds (docs/CARRIER_BRINGUP.md 'CPU budget').
 *
 * Block RAM ('sram') holds exactly what it holds in the XIP build (linker.ld): .ramtext first -- the
 * per-record interrupt path, trap entry, tick, rare interrupt-side work -- then initialised data, .bss and
 * the stack, so the interrupt timing and the stack budget are the XIP build's.  crt0 copies .data/.ramtext
 * from the image in SDRAM.  The section list below is linker.ld's; keep the two in step.
 */
INCLUDE generated/output_format.ld
ENTRY(_start)

__DYNAMIC = 0;

INCLUDE generated/regions.ld
INCLUDE generated/glonass_sdram.ld

GNSS_STACK_MIN = 0x2000;

SECTIONS
{
	.text ORIGIN(fwram) :
	{
		_ftext = .;
		KEEP(*crt0*.o(.text.start))
		*crt0*.o(.text.crt_init)
		*(.text .stub .text.* .gnu.linkonce.t.*)
		_etext = .;
	} > fwram

	.rodata :
	{
		. = ALIGN(8);
		_frodata = .;
		*(.rodata .rodata.* .gnu.linkonce.r.*)
		*(.rodata1)
		*(.srodata .srodata.*)
		*(.got .got.*)
		*(.toc .toc.*)
		FILL(0);
		. = ALIGN(8);
		_erodata = .;
	} > fwram

	.data :
	{
		. = ALIGN(32);
		_fdata = .;
		_framtext = .;
		_trk_hot_start = .;
		*(.ramtext.trk_hot)
		_trk_hot_end = .;
		*(.ramtext.gnss_rec)
		_rec_end = .;
		*(.ramtext.isr_entry)
		*(.ramtext.trk_cold)
		_trk_cold_end = .;
		*(.ramtext.gnss_isr)
		*(.ramtext.meas)
		*(.ramtext .ramtext.*)
		. = ALIGN(8);
		_eramtext = .;
		*(.data .data.* .gnu.linkonce.d.*)
		*(.data1)
		_gp = ALIGN(16);
		*(.sdata .sdata.* .gnu.linkonce.s.*)
		FILL(0);
		. = ALIGN(8);
		_edata = .;
	} > sram AT > fwram

	.bss :
	{
		. = ALIGN(8);
		_fbss = .;
		*(.dynsbss)
		*(.sbss .sbss.* .gnu.linkonce.sb.*)
		*(.scommon)
		*(.dynbss)
		*(.bss .bss.* .gnu.linkonce.b.*)
		*(COMMON)
		. = ALIGN(8);
		_ebss = .;
		_end = .;
	} > sram

	/* The SDRAM work area (gnss.c bg_scratch: the background search's scratch and the nav cache):
	 * behind the image slot in the firmware's 4 MiB of SDRAM (memmap.py FIRMWARE_SIZE), before the capture
	 * area at +4 MiB.  Never loaded, NOT zeroed by crt0 (gnss.c initialises what needs it). */
	.sdram_bss ALIGN(ORIGIN(fwram) + LENGTH(fwram), 4096) (NOLOAD) :
	{
		_fsdram_bss = .;
		*(.sdram_bss .sdram_bss.*)
		. = ALIGN(8);
		_esdram_bss = .;
	} > main_ram
}

ASSERT(_esdram_bss <= ORIGIN(main_ram) + 0x400000, "SDRAM work area overruns the capture area (GLONASS_CAPTURE_BASE)")

PROVIDE(_fstack = ORIGIN(sram) + LENGTH(sram));
PROVIDE(_fdata_rom = LOADADDR(.data));
PROVIDE(_edata_rom = LOADADDR(.data) + SIZEOF(.data));

ASSERT(_trk_hot_end - _trk_hot_start <= 0x1000, "tracking hot path larger than the 4 KiB I-cache")
ASSERT(_rec_end - _trk_hot_start <= 0x1180, "per-record interrupt path grew: re-check the I-cache (README)")
ASSERT(_ebss + GNSS_STACK_MIN <= _fstack, "sram: .ramtext + .data + .bss leave less than 8 KiB of stack")
ASSERT(LOADADDR(.data) + SIZEOF(.data) <= ORIGIN(fwram) + LENGTH(fwram),
       "firmware image exceeds the flash firmware slot it is copied from")
ASSERT(_ftext == ORIGIN(fwram), "the image must start with crt0's _start (the BIOS jumps to its first byte)")
