/*
 * fmc_v1.hpp
 *
 * The registers of ST's flexible memory controller, version 1: the block of
 * the STM32F427/F437 and the STM32F429/F439, with four banks for static
 * memories, two for NAND flashes, one for a PC Card and two for SDRAMs. This
 * file is the description the driver (brio/st/fmc_v1.hpp), the host's model
 * (brio/host/sim_fmc_v1.hpp) and the suite are written against, in the words
 * of util/register.hpp. Version 2 (regs/fmc_v2.hpp) lost a NAND bank and the PC
 * Card and gained a bit.
 *
 * The source is the manual, RM0090 Rev 22 sections 37.5.6, 37.6.8 and 37.7.5.
 * The device headers and the SVD files were compared with it field by field
 * (test/st_registers).
 */

#pragma once

#include <stddef.h>

#include "util/register.hpp"

namespace brio {

struct FmcV1Regs {
    /// What the block has beside the four static banks and the two for SDRAMs.
    static constexpr uint8_t first_nand_bank = 2;
    static constexpr uint8_t nand_banks = 2;
    static constexpr bool has_pc_card = true;
    static constexpr bool has_wrapmod = true;
    /// The most auto-refresh cycles one command asks for: NRFS's last code is reserved.
    static constexpr uint8_t most_refreshes = 15;

    /// The control register of a static bank, banks 1 to 4 (37.5.6). Bank 1's has a
    /// reset value of its own and one bit that counts for all four banks; the manual
    /// calls it "don't care" in the other three, and the description leaves it
    /// out there. Bit 7 is reserved and holds 1 after a reset, where software
    /// leaves it.
    struct Bcr1 {
        static constexpr Field mbken{"MBKEN", 0};           ///< the bank answers in its window
        static constexpr Field muxen{"MUXEN", 1};           ///< address and data share the bus
        static constexpr Field mtyp{"MTYP", 2, 2};          ///< 0 SRAM, 1 PSRAM, 2 NOR
        static constexpr Field mwid{"MWID", 4, 2};          ///< 0 8 bits, 1 16, 2 32
        static constexpr Field faccen{"FACCEN", 6};
        static constexpr Field bursten{"BURSTEN", 8};
        static constexpr Field waitpol{"WAITPOL", 9};
        static constexpr Field wrapmod{"WRAPMOD", 10};
        static constexpr Field waitcfg{"WAITCFG", 11};
        static constexpr Field wren{"WREN", 12};
        static constexpr Field waiten{"WAITEN", 13};
        static constexpr Field extmod{"EXTMOD", 14};        ///< writes have timings of their own, BWTR's
        static constexpr Field asyncwait{"ASYNCWAIT", 15};
        static constexpr Field cpsize{"CPSIZE", 16, 3};
        static constexpr Field cburstrw{"CBURSTRW", 19};
        static constexpr Field cclken{"CCLKEN", 20};        ///< FMC_CLK runs all the time, for the four banks
        static constexpr Field fields[]{mbken,   muxen, mtyp,   mwid,   faccen,    bursten, waitpol, wrapmod,
                                        waitcfg, wren,  waiten, extmod, asyncwait, cpsize,  cburstrw, cclken};
        static constexpr Register reg{"BCR1", 0x00, 0x0000'30DB, fields};
    };
    struct Bcr {
        static constexpr Field fields[]{Bcr1::mbken, Bcr1::muxen, Bcr1::mtyp, Bcr1::mwid, Bcr1::faccen,
                                        Bcr1::bursten, Bcr1::waitpol, Bcr1::wrapmod, Bcr1::waitcfg, Bcr1::wren,
                                        Bcr1::waiten, Bcr1::extmod, Bcr1::asyncwait, Bcr1::cpsize, Bcr1::cburstrw};
        static constexpr Register reg{"BCR", 0x08, 0x0000'30D2, fields, {.count = 3, .stride = 8, .first = 2}};
    };

    /// The bank's timings (37.5.6), in cycles of HCLK but for DATLAT; the reads'
    /// alone when EXTMOD is set.
    struct Btr {
        static constexpr Field addset{"ADDSET", 0, 4};
        static constexpr Field addhld{"ADDHLD", 4, 4};      ///< 0 is reserved
        static constexpr Field datast{"DATAST", 8, 8};      ///< 0 is reserved
        static constexpr Field busturn{"BUSTURN", 16, 4};
        static constexpr Field clkdiv{"CLKDIV", 20, 4};     ///< FMC_CLK's period less one; 0 is reserved
        static constexpr Field datlat{"DATLAT", 24, 4};     ///< cycles of FMC_CLK less two
        static constexpr Field accmod{"ACCMOD", 28, 2};     ///< mode A to D, with EXTMOD
        static constexpr Field fields[]{addset, addhld, datast, busturn, clkdiv, datlat, accmod};
        static constexpr Register reg{"BTR", 0x04, 0x0FFF'FFFF, fields, {.count = 4, .stride = 8}};
    };

    /// The NAND flash's banks 2 and 3 and the PC Card's bank 4 (37.6.8): control,
    /// the FIFO's status with the interrupts, the timings of the common and of the
    /// attribute space, the error correction code. No driver of brio uses them.
    struct Pcr {
        static constexpr Field pwaiten{"PWAITEN", 1};
        static constexpr Field pbken{"PBKEN", 2};
        static constexpr Field ptyp{"PTYP", 3};
        static constexpr Field pwid{"PWID", 4, 2};
        static constexpr Field eccen{"ECCEN", 6};
        static constexpr Field tclr{"TCLR", 9, 4};
        static constexpr Field tar{"TAR", 13, 4};
        static constexpr Field eccps{"ECCPS", 17, 3};
        static constexpr Field fields[]{pwaiten, pbken, ptyp, pwid, eccen, tclr, tar, eccps};
        static constexpr Register reg{"PCR", 0x60, 0x0000'0018, fields, {.count = 3, .stride = 0x20, .first = 2}};
    };
    struct Sr {
        static constexpr Field irs{"IRS", 0};
        static constexpr Field ils{"ILS", 1};
        static constexpr Field ifs{"IFS", 2};
        static constexpr Field iren{"IREN", 3};
        static constexpr Field ilen{"ILEN", 4};
        static constexpr Field ifen{"IFEN", 5};
        static constexpr Field fempt{"FEMPT", 6, 1, Access::r};
        static constexpr Field fields[]{irs, ils, ifs, iren, ilen, ifen, fempt};
        static constexpr Register reg{"SR", 0x64, 0x0000'0040, fields, {.count = 3, .stride = 0x20, .first = 2}};
    };
    struct Pmem {
        static constexpr Field memset{"MEMSET", 0, 8};
        static constexpr Field memwait{"MEMWAIT", 8, 8};
        static constexpr Field memhold{"MEMHOLD", 16, 8};
        static constexpr Field memhiz{"MEMHIZ", 24, 8};
        static constexpr Field fields[]{memset, memwait, memhold, memhiz};
        static constexpr Register reg{"PMEM", 0x68, 0xFCFC'FCFC, fields, {.count = 3, .stride = 0x20, .first = 2}};
    };
    struct Patt {
        static constexpr Field attset{"ATTSET", 0, 8};
        static constexpr Field attwait{"ATTWAIT", 8, 8};
        static constexpr Field atthold{"ATTHOLD", 16, 8};
        static constexpr Field atthiz{"ATTHIZ", 24, 8};
        static constexpr Field fields[]{attset, attwait, atthold, atthiz};
        static constexpr Register reg{"PATT", 0x6C, 0xFCFC'FCFC, fields, {.count = 3, .stride = 0x20, .first = 2}};
    };
    struct Eccr {
        static constexpr Field ecc{"ECC", 0, 32, Access::r};
        static constexpr Field fields[]{ecc};
        static constexpr Register reg{"ECCR", 0x74, 0x0000'0000, fields, {.count = 2, .stride = 0x20, .first = 2}};
    };

    /// The PC Card's I/O space, bank 4 alone.
    struct Pio4 {
        static constexpr Field ioset{"IOSET", 0, 8};
        static constexpr Field iowait{"IOWAIT", 8, 8};
        static constexpr Field iohold{"IOHOLD", 16, 8};
        static constexpr Field iohiz{"IOHIZ", 24, 8};
        static constexpr Field fields[]{ioset, iowait, iohold, iohiz};
        static constexpr Register reg{"PIO4", 0xB0, 0xFCFC'FCFC, fields};
    };

    /// The bank's write timings (37.5.6), read while EXTMOD is set.
    struct Bwtr {
        static constexpr Field addset{"ADDSET", 0, 4};
        static constexpr Field addhld{"ADDHLD", 4, 4};
        static constexpr Field datast{"DATAST", 8, 8};
        static constexpr Field busturn{"BUSTURN", 16, 4};
        static constexpr Field accmod{"ACCMOD", 28, 2};
        static constexpr Field fields[]{addset, addhld, datast, busturn, accmod};
        static constexpr Register reg{"BWTR", 0x104, 0x0FFF'FFFF, fields, {.count = 4, .stride = 8}};
    };

    /// The SDRAM bank's control register (37.7.5). SDCLK, RBURST and RPIPE count
    /// in SDCR1 alone, for both banks: in SDCR2 they are read-only or "don't
    /// care".
    struct Sdcr {
        static constexpr Field nc{"NC", 0, 2};              ///< column bits less eight
        static constexpr Field nr{"NR", 2, 2};              ///< row bits less eleven; 3 is reserved
        static constexpr Field mwid{"MWID", 4, 2};          ///< 0 8 bits, 1 16, 2 32
        static constexpr Field nb{"NB", 6};                 ///< 0 two internal banks, 1 four
        static constexpr Field cas{"CAS", 7, 2};            ///< memory clock cycles; 0 is reserved
        static constexpr Field wp{"WP", 9};
        static constexpr Field sdclk{"SDCLK", 10, 2};       ///< 0 off, 2 HCLK/2, 3 HCLK/3; 1 is reserved
        static constexpr Field rburst{"RBURST", 12};
        static constexpr Field rpipe{"RPIPE", 13, 2};       ///< cycles of HCLK; 3 is reserved
        static constexpr Field fields[]{nc, nr, mwid, nb, cas, wp, sdclk, rburst, rpipe};
        static constexpr Register reg{"SDCR", 0x140, 0x0000'02D0, fields, {.count = 2, .stride = 4}};
    };

    /// The SDRAM bank's timings (37.7.5): each field is a number of memory clock
    /// cycles less one. TRC and TRP count in SDTR1 alone, for both banks.
    struct Sdtr {
        static constexpr Field tmrd{"TMRD", 0, 4};
        static constexpr Field txsr{"TXSR", 4, 4};
        static constexpr Field tras{"TRAS", 8, 4};
        static constexpr Field trc{"TRC", 12, 4};
        static constexpr Field twr{"TWR", 16, 4};
        static constexpr Field trp{"TRP", 20, 4};
        static constexpr Field trcd{"TRCD", 24, 4};
        static constexpr Field fields[]{tmrd, txsr, tras, trc, twr, trp, trcd};
        static constexpr Register reg{"SDTR", 0x148, 0x0FFF'FFFF, fields, {.count = 2, .stride = 4}};
    };

    /// The command register (37.7.5): writing MODE issues the command to the banks
    /// CTB1 and CTB2 name.
    struct Sdcmr {
        static constexpr Field mode{"MODE", 0, 3, Access::w};
        static constexpr Field ctb2{"CTB2", 3, 1, Access::w};
        static constexpr Field ctb1{"CTB1", 4, 1, Access::w};
        static constexpr Field nrfs{"NRFS", 5, 4};          ///< auto-refresh cycles less one
        static constexpr Field mrd{"MRD", 9, 13};           ///< the memory's own mode register
        static constexpr Field fields[]{mode, ctb2, ctb1, nrfs, mrd};
        static constexpr Register reg{"SDCMR", 0x150, 0x0000'0000, fields};
    };

    /// The refresh timer (37.7.5).
    struct Sdrtr {
        static constexpr Field cre{"CRE", 0, 1, Access::w};
        static constexpr Field count{"COUNT", 1, 13};
        static constexpr Field reie{"REIE", 14};
        static constexpr Field fields[]{cre, count, reie};
        static constexpr Register reg{"SDRTR", 0x154, 0x0000'0000, fields};
    };

    /// The SDRAM controller's status (37.7.5).
    struct Sdsr {
        static constexpr Field re{"RE", 0, 1, Access::r};
        static constexpr Field modes1{"MODES1", 1, 2, Access::r};   ///< 0 normal, 1 self-refresh, 2 power-down
        static constexpr Field modes2{"MODES2", 3, 2, Access::r};
        static constexpr Field busy{"BUSY", 5, 1, Access::r};
        static constexpr Field fields[]{re, modes1, modes2, busy};
        static constexpr Register reg{"SDSR", 0x158, 0x0000'0000, fields};
    };

    static constexpr Register registers[]{Bcr1::reg, Btr::reg, Bcr::reg, Pcr::reg, Sr::reg, Pmem::reg, Patt::reg, Eccr::reg,
                                          Pio4::reg, Bwtr::reg, Sdcr::reg, Sdtr::reg, Sdcmr::reg, Sdrtr::reg, Sdsr::reg};
    static constexpr RegisterBlock block{"fmc_v1", 0x15C, registers};

    /// The block's map: `Word` is a memory-mapped register on a chip and a
    /// model's word on the host.
    template <typename Word>
    struct Block {
        struct Bank {
            Word BCR;
            Word BTR;
        };
        struct WriteTiming {
            Word BWTR;
            uint32_t reserved;
        };
        struct Nand {            ///< banks 2 and 3, and the PC Card's bank 4
            Word PCR;
            Word SR;
            Word PMEM;
            Word PATT;
            Word PIO;            ///< bank 4's alone
            Word ECCR;           ///< banks 2 and 3
            uint32_t reserved[2];
        };
        Bank BANK[4];
        uint32_t reserved0[16];
        Nand NAND[3];
        uint32_t reserved1[17];
        WriteTiming WRITE[4];
        uint32_t reserved2[7];
        Word SDCR[2];
        Word SDTR[2];
        Word SDCMR;
        Word SDRTR;
        Word SDSR;
    };
};

static_assert(well_formed(FmcV1Regs::block));
static_assert(offsetof(FmcV1Regs::Block<MmioWord>, BANK[1]) == FmcV1Regs::Bcr::reg.offset &&
              offsetof(FmcV1Regs::Block<MmioWord>, NAND) == FmcV1Regs::Pcr::reg.offset &&
              offsetof(FmcV1Regs::Block<MmioWord>, WRITE) == FmcV1Regs::Bwtr::reg.offset &&
              offsetof(FmcV1Regs::Block<MmioWord>, SDCR) == FmcV1Regs::Sdcr::reg.offset &&
              offsetof(FmcV1Regs::Block<MmioWord>, SDCMR) == FmcV1Regs::Sdcmr::reg.offset &&
              sizeof(FmcV1Regs::Block<MmioWord>) == FmcV1Regs::block.size,
              "the map and the description put a register at one offset");

} // namespace brio
