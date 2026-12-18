/* ============================================================================
 * sections.ld - the STM32G4 project's hand-written section layout, INCLUDEd
 * by every part's script (ld/<part>.ld) after the part's memories: one
 * layout for every part, its memories the part's own.
 *
 * What a part's script states before including this file: `rom` (rx), the
 * flash at 0x0800_0000; `ram` (rwx), the SRAM the image's data and stack
 * live in, SRAM1 first; `noinit` (rw), the few bytes no reset but a
 * power-on clears and no parity guards.
 *
 * Sections: the vector table at the start of flash (the boot address with
 * nBOOT0/BOOT0 selecting the main flash, RM0440 2.6); .data and .bss from
 * the bottom of `ram`; the stack at the top of `ram`, no heap; .noinit
 * NOLOAD for kernel/platform.hpp's PanicRecord in `noinit`. No .fast_text:
 * this stratum places no code in SRAM (its platform does not state
 * `places_fast_text`, so util/placement.hpp's InRam does not compile here).
 * ==========================================================================*/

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

    .data :
    {
        . = ALIGN(4);
        __data_start = .;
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
        . = ALIGN(4);
    } > noinit

    __stack_top = ORIGIN(ram) + LENGTH(ram);

    __brio_rom_end = ORIGIN(rom) + LENGTH(rom);
}
