/* linker.ld -- receiver application, execute-in-place build (gateware/litex/soc.py --main-ram xip).
 *
 * Code and read-only data are linked at, and executed from, the memory-mapped SPI flash (XIP
 * firmware slot 'xipflash' from generated/glonass_xip.ld, just after the BIOS flash-boot header).
 * Block RAM ('sram') holds, in this order:
 *   .data   = .ramtext (copied by crt0 with .data):
 *               .ramtext.trk_hot   tracking per-epoch path, FIRST and contiguous
 *               .ramtext.isr_entry trap entry (crt0.S)          } everything a correlator record runs,
 *               .ramtext.gnss_rec  isr(), the record service    } right behind trk_hot: ~4.3 KiB for
 *                                  (rx_record, corr_read_record,} the 4 KiB direct-mapped I-cache
 *                                  corr_commit)                 } (few conflicts, see README)
 *               .ramtext.trk_cold  rare tracking work (C/N0 block close, probe, string decode)
 *               .ramtext.gnss_isr  the 1 kHz tick (batched meas_fit_push, scenario player refill,
 *                                  UART drain), the rare interrupt-side work, park_spin
 *               .ramtext.meas      meas_fit_push / meas_fit_reset (renamed by the Makefile)
 *             then initialised data
 *   .bss    the sram union (acquisition scratch XOR tracking state), rings, state
 *   stack   the rest, >= GNSS_STACK_MIN (pvt_solve peaks at 6.5 KB: firmware/lib/nav/README.md)
 * Everything else (acquisition, navigation decoding, ephemeris, PVT, NMEA, protocol, soft-float and
 * libm) runs from the flash through the I-cache.
 */
INCLUDE generated/output_format.ld
ENTRY(_start)

__DYNAMIC = 0;

INCLUDE generated/regions.ld
INCLUDE generated/glonass_xip.ld

GNSS_STACK_MIN = 0x2000;

SECTIONS
{
	.text ORIGIN(xipflash) :
	{
		_ftext = .;
		KEEP(*crt0*.o(.text.start))
		*crt0*.o(.text.crt_init)
		*(.text .stub .text.* .gnu.linkonce.t.*)
		_etext = .;
	} > xipflash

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
	} > xipflash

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
	} > sram AT > xipflash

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
}

PROVIDE(_fstack = ORIGIN(sram) + LENGTH(sram));
PROVIDE(_fdata_rom = LOADADDR(.data));
PROVIDE(_edata_rom = LOADADDR(.data) + SIZEOF(.data));

ASSERT(_trk_hot_end - _trk_hot_start <= 0x1000, "tracking hot path larger than the 4 KiB I-cache")
ASSERT(_rec_end - _trk_hot_start <= 0x1180, "per-record interrupt path grew: re-check the I-cache (README)")
ASSERT(_ebss + GNSS_STACK_MIN <= _fstack, "sram: .ramtext + .data + .bss leave less than 8 KiB of stack")
ASSERT(LOADADDR(.data) + SIZEOF(.data) <= ORIGIN(xipflash) + LENGTH(xipflash),
       "firmware image exceeds the XIP flash slot")
ASSERT(_ftext == ORIGIN(xipflash), "the image must start with crt0's _start (the BIOS jumps to its first byte)")
