/* ============================================================================
 * stm32h523ce.ld - hand-written linker script for the STM32H523CE (LQFP48):
 * its two memories, then the project's section layout (sections.ld).
 *
 * FLASH. 512 Kbyte at 0x0800_0000, the Non-secure alias the image runs at
 * with TrustZone disabled: two banks of 256 Kbyte back to back, 8-Kbyte
 * sectors (RM0481 7.3.3; the device header's FLASH_SECTOR_NB, 32 a bank).
 * ROM is the whole array: the storage partition is docs/design/nv-heap.md's
 * decision; __brio_rom_end is how a storage backend will check it.
 *
 * SRAM. SRAM1 (128 Kbyte at 0x2000_0000), SRAM2 (80 Kbyte at 0x2002_0000)
 * and SRAM3 (64 Kbyte at 0x2003_4000) are contiguous (RM0481 2.3.3 and
 * 6.3.1 table 42; the device header's SRAMn_BASE_NS and SRAMn_SIZE), and
 * the image uses them as ONE region of 272 Kbyte. On this class SRAM2
 * alone may carry ECC - SRAM3 has none (table 43's note 2, 6.3.2's note a;
 * the header declares no SRAM3_ECC option bit) - and SRAM2 is erased on a
 * tamper event and, ES0621 2.2.6, on a backup-domain reset. None of it
 * splits the region, for the reasons sections.ld gives: the panic record
 * sits at the bottom of SRAM1, which neither event clears. The bench chip's
 * FLASH_OPTSR2 reads 0xC300015C: SRAM1_3_RST 1 (a system reset leaves
 * SRAM1 and SRAM3 as they were), SRAM2_RST 1, SRAM2's and the backup
 * SRAM's ECC off.
 *
 * The stack is at the top of SRAM3. stm32h5/sleep.hpp's Stop
 * configuration never shuts off the SRAM the stack lies in (pwr.hpp,
 * stop_config()), whatever map the part has.
 * ==========================================================================*/

MEMORY
{
    rom (rx)  : ORIGIN = 0x08000000, LENGTH = 512K
    ram (rwx) : ORIGIN = 0x20000000, LENGTH = 272K
}

INCLUDE sections.ld
