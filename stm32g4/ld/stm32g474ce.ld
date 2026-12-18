/* ============================================================================
 * stm32g474ce.ld - hand-written linker script for the STM32G474CE: its
 * memories, then the project's section layout (sections.ld).
 *
 * FLASH. 512 Kbyte at 0x0800_0000 (RM0440 3.3.1, category 3). The option
 * bit DBANK splits it into two banks of 256 Kbyte with 2-Kbyte pages, or
 * keeps one bank of 4-Kbyte pages (3.3.1, table 7 and 8); the address
 * range the image is linked into is the same under both, so this script
 * does not care which the option bytes chose. ROM is the whole array: the
 * storage partition is docs/design/nv-heap.md's decision; __brio_rom_end
 * is how a storage backend will check it.
 *
 * SRAM (RM0440 2.4 and table 3, category 3). SRAM1 is 80 Kbyte at
 * 0x2000_0000 and SRAM2 16 Kbyte at 0x2001_4000, contiguous: the image
 * uses them as ONE region of 96 Kbyte, less the 256 bytes at its very top
 * that `noinit` takes. The CCM SRAM (32 Kbyte at 0x1000_0000, aliased at
 * 0x2001_8000 right after SRAM2) is NOT used by the image:
 *  - with the option bit SRAM_PE cleared, a parity bit guards the first 32
 *    Kbyte of SRAM1 and the whole CCM SRAM, and a read of a word never
 *    written since power-on is an NMI (2.4.1); the CCM SRAM may also be
 *    erased at every system reset (option bit CCMSRAM_RST, 2.4.4) and
 *    write-protected page by page until the next reset (2.4.2). An image
 *    that spans it must zero it at boot and give up a breadcrumb there;
 *  - its use is to run code at full speed over the core's I-bus at
 *    0x1000_0000 (2.4) - the home of `.fast_text` when a driver asks for
 *    it, a decision not taken (docs/stm32g4/platform.md, "Not covered yet").
 *
 * The NOINIT region (the panic record, kernel/platform.hpp) is the top
 * 256 bytes of SRAM2: outside the parity-guarded first 32 Kbyte of SRAM1,
 * so a read of the record after a power-on, before anything wrote it, is
 * no NMI whatever SRAM_PE says; and kept by a system reset (2.4 gives an
 * erase on reset to the CCM SRAM alone, 2.4.4). The stack starts just
 * below it and grows down.
 * ==========================================================================*/

MEMORY
{
    rom    (rx)  : ORIGIN = 0x08000000, LENGTH = 512K
    ram    (rwx) : ORIGIN = 0x20000000, LENGTH = 96K - 256
    noinit (rw)  : ORIGIN = 0x20017F00, LENGTH = 256
}

INCLUDE sections.ld
