/* ============================================================================
 * stm32h562rg.ld - hand-written linker script for the STM32H562RG (LQFP64)
 * and, through stm32h562vg.ld, the STM32H562VG (LQFP100): the two G-size
 * parts have the same memories.
 *
 * FLASH. 1 Mbyte at 0x0800_0000, the Non-secure alias the image runs at
 * with TrustZone disabled: two banks of 512 Kbyte back to back (RM0481
 * 7.3.3, 8-Kbyte sectors). The flash size register at 0x08FFF80C reads
 * 0x0400 Kbyte on both bench chips, checked over SWD before this file was
 * written. ROM is the whole array: the storage partition is
 * docs/design/nv-heap.md's decision; __brio_rom_end is how a storage
 * backend will check it.
 *
 * SRAM. SRAM1 (256 Kbyte at 0x2000_0000), SRAM2 (64 Kbyte at
 * 0x2004_0000) and SRAM3 (320 Kbyte at 0x2005_0000) are contiguous
 * (RM0481 2.3.2, 6.3.1 table 42), and the image uses them as ONE region of
 * 640 Kbyte. The three differ in what the option bytes can make of them
 * (RM0481 6.3.1 table 43; 7.11.24 programs the bits, 7.11.23 reads them
 * back): SRAM2 and SRAM3 may carry ECC, each
 * SRAM may be erased at a system reset, SRAM2 is erased on a tamper event
 * and - ES0565 2.2.14 - on a backup-domain reset. None of it splits the
 * region: ECC changes the cost of a byte write and nothing a program sees,
 * and data, bss and the stack are written before they are read. The one
 * thing that must not move is the panic record, which a reset must not
 * erase: .noinit is therefore placed at the bottom of SRAM1 - the one
 * SRAM that has no ECC and that no tamper or backup-domain reset clears -
 * right after the eight bytes of .landing (below). Whether a system reset clears SRAM1 is the option bit
 * SRAM1_3_RST; the bench chips read 1 there (not erased: FLASH_OPTSR2_CUR
 * 0xC300017C, with SRAM2_RST 1 and both ECC bits 1, ECC off), and a part
 * provisioned otherwise loses the record across a reset and nothing else.
 *
 * Sections: the vector table at the start of flash (the boot address the
 * option bytes hold, 0x0800_0000 on the bench chips with TrustZone off,
 * RM0481 table 25); .data carries the code that MAY run from SRAM
 * (.fast_text, util/placement.hpp's InRam) and the code that MUST
 * (.ram_text - the clock's voltage-scale switch, stm32h5/pwr.hpp, which
 * ES0565 2.2.18 forbids from running out of the flash on the revisions it
 * concerns); .noinit NOLOAD for kernel/platform.hpp's PanicRecord; the
 * stack at the top of the region; no heap.
 * ==========================================================================*/

MEMORY
{
    rom (rx)  : ORIGIN = 0x08000000, LENGTH = 1024K
    ram (rwx) : ORIGIN = 0x20000000, LENGTH = 640K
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
