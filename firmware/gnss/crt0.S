/* crt0.S -- start-up code of the receiver application (VexRiscv, LiteX XIP SoC).
 *
 * Differs from LiteX's cores/cpu/vexriscv/crt0.S in two ways: the trap entry lives in block RAM
 * (.ramtext.isr_entry, so a 1 kHz interrupt never waits for an I-cache refill from the SPI flash),
 * and fence.i follows the .data/.ramtext copy (the code just written into block RAM must not be
 * shadowed by stale I-cache lines).  No litex_startup_init: nothing from libbase is used.
 */
	.global main
	.global isr
	.global _start
	.global trap_entry

	.section .text.start, "ax"
_start:
	j crt_init

	.section .ramtext.isr_entry, "ax"
	.balign 4
trap_entry:
	sw x1,  - 1*4(sp)
	sw x5,  - 2*4(sp)
	sw x6,  - 3*4(sp)
	sw x7,  - 4*4(sp)
	sw x10, - 5*4(sp)
	sw x11, - 6*4(sp)
	sw x12, - 7*4(sp)
	sw x13, - 8*4(sp)
	sw x14, - 9*4(sp)
	sw x15, -10*4(sp)
	sw x16, -11*4(sp)
	sw x17, -12*4(sp)
	sw x28, -13*4(sp)
	sw x29, -14*4(sp)
	sw x30, -15*4(sp)
	sw x31, -16*4(sp)
	addi sp, sp, -16*4
	call isr
	lw x1 , 15*4(sp)
	lw x5,  14*4(sp)
	lw x6,  13*4(sp)
	lw x7,  12*4(sp)
	lw x10, 11*4(sp)
	lw x11, 10*4(sp)
	lw x12,  9*4(sp)
	lw x13,  8*4(sp)
	lw x14,  7*4(sp)
	lw x15,  6*4(sp)
	lw x16,  5*4(sp)
	lw x17,  4*4(sp)
	lw x28,  3*4(sp)
	lw x29,  2*4(sp)
	lw x30,  1*4(sp)
	lw x31,  0*4(sp)
	addi sp, sp, 16*4
	mret

	.section .text.crt_init, "ax"
crt_init:
	la sp, _fstack
	la a0, trap_entry
	csrw mtvec, a0

	la a0, _fdata
	la a1, _edata
	la a2, _fdata_rom
1:	beq a0, a1, 2f
	lw a3, 0(a2)
	sw a3, 0(a0)
	addi a0, a0, 4
	addi a2, a2, 4
	j 1b
2:
	la a0, _fbss
	la a1, _ebss
3:	beq a0, a1, 4f
	sw zero, 0(a0)
	addi a0, a0, 4
	j 3b
4:
	/* fill the stack with a pattern so the high-water mark can be read (status register) */
	la a0, _ebss
	la a1, _fstack
	li a2, 0x5354434B
5:	bgeu a0, a1, 6f
	sw a2, 0(a0)
	addi a0, a0, 4
	j 5b
6:
	.word 0x100F          /* fence.i: forget any I-cache line of the block RAM just written */
	li a0, 0x880          /* machine timer + external interrupt sources (MIE still 0) */
	csrw mie, a0
	call main
7:	j 7b
