/* STM32G474CE / STM32G473CE (FW-13 fall-back): 512 KiB flash, SRAM1 80 KiB + SRAM2 16 KiB contiguous at
 * 0x20000000, CCM SRAM 32 KiB at 0x10000000 (on the Cortex-M4 I-bus: the NSS interrupt runs from it with no flash
 * wait states). */
ENTRY(Reset_Handler)

MEMORY
{
    /* the top 4 KB (bank 2 pages 126-127, 0x0807F000) hold the kept settings: src/settings.h */
    FLASH (rx)  : ORIGIN = 0x08000000, LENGTH = 508K
    RAM   (rwx) : ORIGIN = 0x20000000, LENGTH = 96K
    CCM   (rwx) : ORIGIN = 0x10000000, LENGTH = 32K
}

_estack = ORIGIN(RAM) + LENGTH(RAM);
_min_stack = 0x1000;

SECTIONS
{
    .isr_vector :
    {
        . = ALIGN(512);
        KEEP(*(.isr_vector))
    } > FLASH

    .text :
    {
        . = ALIGN(4);
        *(.text .text.*)
        *(.rodata .rodata.*)
        *(.glue_7) *(.glue_7t) *(.eh_frame)
        KEEP(*(.init)) KEEP(*(.fini))
        . = ALIGN(4);
    } > FLASH

    .ARM.exidx :
    {
        *(.ARM.exidx* .gnu.linkonce.armexidx.*)
    } > FLASH

    .preinit_array : { KEEP(*(.preinit_array*)) } > FLASH
    .init_array : { KEEP(*(SORT(.init_array.*))) KEEP(*(.init_array*)) } > FLASH
    .fini_array : { KEEP(*(SORT(.fini_array.*))) KEEP(*(.fini_array*)) } > FLASH

    /* the NSS-interrupt path and the CRC table, copied to CCM SRAM by Reset_Handler */
    .ramfunc :
    {
        . = ALIGN(4);
        _sramfunc = .;
        *(.ramfunc .ramfunc.*)
        *(.ramdata .ramdata.*)
        . = ALIGN(4);
        _eramfunc = .;
    } > CCM AT > FLASH
    _siramfunc = LOADADDR(.ramfunc);

    /* the status block first in SRAM1: J-Link "mem32 0x20000000 1F" (src/status.h) */
    .status (NOLOAD) :
    {
        KEEP(*(.status))
        . = ALIGN(4);
    } > RAM

    .data :
    {
        . = ALIGN(4);
        _sdata = .;
        *(.data .data.*)
        . = ALIGN(4);
        _edata = .;
    } > RAM AT > FLASH
    _sidata = LOADADDR(.data);

    .bss (NOLOAD) :
    {
        . = ALIGN(4);
        _sbss = .;
        *(.bss .bss.*)
        *(COMMON)
        . = ALIGN(4);
        _ebss = .;
    } > RAM

    .noinit (NOLOAD) :
    {
        . = ALIGN(4);
        *(.noinit .noinit.*)
        . = ALIGN(4);
        end = .;
        _end = .;
    } > RAM

    ASSERT(ORIGIN(RAM) == ADDR(.status), "the status block must be first in SRAM1")
    ASSERT(_end + _min_stack <= _estack, "RAM: no room left for a 4 KiB stack")
}
