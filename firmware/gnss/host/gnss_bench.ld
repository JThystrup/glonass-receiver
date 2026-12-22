/* gnss_bench.ld -- flat image for rv32sim.py.  The block-RAM code comes first, in the SAME order as
 * the target's linker.ld (.ramtext.trk_hot, .trk_cold, the rest of the interrupt path) from a 4 KiB
 * aligned origin, so its lines map onto the same sets of the 4 KiB direct-mapped I-cache as on the
 * SoC; then everything that runs from the flash there. */
OUTPUT_ARCH(riscv)
ENTRY(bench_isr)

MEMORY
{
	RAM (rwx) : ORIGIN = 0x00010000, LENGTH = 4M
}

SECTIONS
{
	.ramtext : {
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
		_eramtext = .;
	} > RAM
	/* _ftext/_etext: host_tests/rv32sim.py charges a flash refill (gnss_cycles.FLASH_REFILL) for
	 * every I-cache miss in here -- this code runs from the flash on an XIP SoC */
	.text : { _ftext = .; *(.text*) _etext = .; } > RAM
	.rodata : { *(.rodata*) *(.srodata*) } > RAM
	.data : { *(.data*) *(.sdata*) } > RAM
	.bss : { *(.bss*) *(.sbss*) *(COMMON) } > RAM
	_end = .;
}
