/* rv_bench.ld -- flat RAM image for rv32sim.py (no start-up code; entry points are called
 * directly by the simulator).  The tracking module's hot section comes first and contiguous,
 * as the SoC linker script must place it in block RAM (.ramtext); then the cold section, then
 * everything else (bench glue, libgcc).  The data start at a 4 KiB boundary: the D-cache is 4 KiB
 * direct-mapped, so with the data right behind the code every change in code size moved them
 * against the (fixed) stack and changed the conflict misses: +8 B of code once put bench_hal
 * on the stack's sets, 4 extra misses per epoch that had nothing to do with the code. */
OUTPUT_ARCH(riscv)
ENTRY(bench_step)

MEMORY
{
	RAM (rwx) : ORIGIN = 0x00010000, LENGTH = 1M
}

SECTIONS
{
	.text : {
		_trk_hot_start = .;
		*(.ramtext.trk_hot*)
		_trk_hot_end = .;
		*(.ramtext.trk_cold*)
		_trk_cold_end = .;
		*(.text*)
	} > RAM
	.rodata ALIGN(4096) : { *(.rodata*) *(.srodata*) } > RAM
	.data : { *(.data*) *(.sdata*) } > RAM
	.bss : { *(.bss*) *(.sbss*) *(COMMON) } > RAM
	_end = .;
	_stack_top = ORIGIN(RAM) + LENGTH(RAM);
}
