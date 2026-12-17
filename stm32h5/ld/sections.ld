/* ============================================================================
 * sections.ld - the STM32H5 project's hand-written section layout, INCLUDEd
 * by every part's script (ld/<part>.ld) after the part's two memories:
 * one layout for every part, its memories the part's own.
 *
 * What a part's script states before including this file: `rom` (rx), the
 * flash at 0x0800_0000, the Non-secure alias the image runs at with
 * TrustZone disabled; `ram` (rwx), the SRAMs at 0x2000_0000, SRAM1 first.
 *
 * Sections: the vector table at the start of flash (the boot address the
 * option bytes hold, 0x0800_0000 with TrustZone off, RM0481 table 25);
 * .landing, eight bytes at the bottom of SRAM1 holding no object (below);
 * .noinit NOLOAD for kernel/platform.hpp's PanicRecord, right after it, at
 * the bottom of SRAM1 - the SRAM that has no ECC and that no tamper or
 * backup-domain reset clears (RM0481 6.3.1 tables 42 and 43; the part's
 * errata sheet's item on SRAM2 and the backup-domain reset); .data, which
 * carries the code that MAY run from SRAM (.fast_text, util/placement.hpp's
 * InRam) and the code that MUST (.ram_text - the clock's voltage-scale
 * switch, stm32h5/pwr.hpp, which runs from SRAM on every part); .bss; the
 * stack at the top of `ram`; no heap. Whether a system reset clears SRAM1
 * is the option bit SRAM1_3_RST (RM0481 7.11.23): a part provisioned to
 * erase it loses the panic record across a reset and nothing else.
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

    /* THE LANDING: SRAM1's first eight bytes, reserved and holding no
       object (test_stm32h5_reset only reads and clears them at boot), so
       that nothing that must survive a reset sits at SRAM1's base. A
       PRECAUTION against a write across a watchdog reset that once landed
       on SRAM1's first word (docs/stm32h5/reset.md, bench findings), its
       cause not established; test_stm32h5_reset's letters l and m probe
       it. Eight bytes: the bus matrix moves 32-bit beats (RM0481 2.1), and
       the core's widest store, STRD, is two of them. */
    .landing (NOLOAD) :
    {
        __brio_landing_start = .;
        . = . + 8;
        __brio_landing_end = .;
    } > ram

    /* Survives reset: the crt neither loads nor zeroes it (PanicRecord).
       At the bottom of SRAM1, after the landing (the header above). */
    .noinit (NOLOAD) :
    {
        . = ALIGN(4);
        *(.noinit .noinit.*)
        . = ALIGN(4);
    } > ram

    .data :
    {
        . = ALIGN(4);
        __data_start = .;
        *(.fast_text .fast_text.*)
        *(.ram_text .ram_text.*)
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

    __stack_top = ORIGIN(ram) + LENGTH(ram);

    __brio_rom_end = ORIGIN(rom) + LENGTH(rom);
}
