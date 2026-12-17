/* ============================================================================
 * stm32g0b1cb.ld - hand-written linker script for the STM32G0B1CB
 * (128 KB flash at 0x0800_0000 in ONE bank - RM0444 3.3.2, table 12's
 * note 3: "The 128 Kbyte device always operates in single-bank mode",
 * table 9's 128 KB column - and 144 KB SRAM at 0x2000_0000 with the
 * parity check disabled, which is the option byte's default - RM0444
 * table 7's G0B1 row, the same for every flash size of the class).
 *
 * The G0B1RE script's twin (ld/stm32g0b1re.ld carries the reasoning for
 * every section, the NOLOAD .noinit above all), with what differs:
 *
 *  - THERE IS NO BANK 2. The device header is the G0B1RE's, but the
 *    128 KB member of the class has one bank, so the storage attic
 *    brio/stm32g0/nvm_flash.hpp gives the NvHeap and the NvJournal on the
 *    512 KB part does not exist here - the header refuses itself on this
 *    part at compile time (BRIO_STM32G0_FLASH_KB, stm32g0-parts.cmake) -
 *    and the image may use the whole 128 K. `__brio_rom_end` stops at
 *    0x0802 0000. One bank is also what keeps the prefetch safe under
 *    erratum ES0548 2.2.10: no branch can cross a bank boundary.
 *  - The same 144 K of RAM as the 512 KB part.
 * ==========================================================================*/

MEMORY
{
    rom (rx)  : ORIGIN = 0x08000000, LENGTH = 128K
    ram (rwx) : ORIGIN = 0x20000000, LENGTH = 144K
}
ENTRY(Reset_Handler)

SECTIONS
{
    .text :
    {
        KEEP(*(.vectors))
        *(.text .text.*)
        *(.rodata .rodata.*)

        . = ALIGN(4);
        __preinit_array_start = .;
        KEEP(*(.preinit_array))
        __preinit_array_end = .;
        __init_array_start = .;
        KEEP(*(SORT(.init_array.*)))
        KEEP(*(.init_array))
        __init_array_end = .;
    } > rom

    .ARM.exidx :
    {
        *(.ARM.exidx* .gnu.linkonce.armexidx.*)
    } > rom

    /* Code that MAY run from SRAM (`.fast_text`, util/placement.hpp) and
     * code that MUST (`.ram_text`), first in .data as ld/stm32g0b1re.ld
     * says why. */
    .data :
    {
        . = ALIGN(4);
        __data_start = .;
        *(.fast_text .fast_text.*)
        *(.ram_text .ram_text.*)
        . = ALIGN(4);
        *(.data .data.*)
        . = ALIGN(4);
        __data_end = .;
    } > ram AT > rom
    __data_load_start = LOADADDR(.data);

    .bss (NOLOAD) :
    {
        . = ALIGN(4);
        __bss_start = .;
        *(.bss .bss.*)
        *(COMMON)
        . = ALIGN(4);
        __bss_end = .;
    } > ram

    /* Survives reset: the crt neither loads nor zeroes it (PanicRecord). */
    .noinit (NOLOAD) :
    {
        . = ALIGN(4);
        *(.noinit .noinit.*)
    } > ram

    __stack_top = ORIGIN(ram) + LENGTH(ram);

    /* One past the last byte the linker may place: the end of the one
       bank. brio/stm32g0/nvm_flash.hpp reads it as a value. */
    __brio_rom_end = ORIGIN(rom) + LENGTH(rom);
}
