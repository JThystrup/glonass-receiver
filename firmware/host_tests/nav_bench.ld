/* nav_bench.ld -- flat RAM image for rv32sim.py (no start-up code; the simulator calls the
 * bench_* entry points directly and puts the stack above the image). */
OUTPUT_ARCH(riscv)
ENTRY(bench_solve)

MEMORY
{
	RAM (rwx) : ORIGIN = 0x00010000, LENGTH = 2M
}

SECTIONS
{
	.text : { *(.text*) } > RAM
	.rodata : { *(.rodata*) *(.srodata*) } > RAM
	.data : { *(.data*) *(.sdata*) } > RAM
	.bss : { *(.bss*) *(.sbss*) *(COMMON) } > RAM
	_end = .;
}
