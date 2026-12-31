/*
 * tamp_h5.hpp
 *
 * The registers of ST's tamper block, the version of the STM32H5: what the
 * STM32G0's has (brio/st/regs/tamp_g0.hpp), with eight inputs, more
 * internal tampers, the potential mode that blocks the backup registers
 * instead of erasing them, a software erase and a software block, a
 * counter that only goes up, the active tampers, and the security and the
 * privilege of its registers. This file is the description the driver
 * (brio/st/tamp_g0.hpp), the host's model (brio/host/sim_tamp_g0.hpp) and
 * the suite are written against, in the words of util/register.hpp.
 *
 * The source is the manual: RM0481 Rev 5 section 52.7, one copy for the
 * STM32H523/H533/H543/H553/H562/H563/H573. The device headers and the SVD file were
 * compared with it field by field (test/st_registers says how, and lists
 * where one of them disagrees and which source is right). The STM32H503
 * has a block with fewer inputs and no security in a manual of its own;
 * its header is compared here, and what it lacks is listed there.
 *
 * The bits of CR1, IER, SR, MISR, SMISR and SCR are laid out alike:
 * tamper input n at bit n - 1, internal tamper n at bit 15 + n.
 */

#pragma once

#include <stddef.h>

#include "util/register.hpp"

namespace brio {

struct TampH5Regs {
    /// "Tamper detection mode must be configured before enabling the tamper
    /// detection" (52.7.1): one input's own enable, and any of them.
    static constexpr Lock tamp_on[]{{"TAMP1E", 0x00, 1u << 0}, {"TAMP2E", 0x00, 1u << 1}, {"TAMP3E", 0x00, 1u << 2},
                                    {"TAMP4E", 0x00, 1u << 3}, {"TAMP5E", 0x00, 1u << 4}, {"TAMP6E", 0x00, 1u << 5},
                                    {"TAMP7E", 0x00, 1u << 6}, {"TAMP8E", 0x00, 1u << 7}};
    static constexpr Lock any_on{"TAMPxE", 0x00, 0xFFu};

    /// Control register 1 (52.7.1): the enables, all off after a backup
    /// domain reset.
    struct Cr1 {
        static constexpr Field fields[]{
            {"TAMP1E", 0}, {"TAMP2E", 1}, {"TAMP3E", 2}, {"TAMP4E", 3}, {"TAMP5E", 4},
            {"TAMP6E", 5}, {"TAMP7E", 6}, {"TAMP8E", 7}, {"ITAMP1E", 16}, {"ITAMP2E", 17},
            {"ITAMP3E", 18}, {"ITAMP4E", 19}, {"ITAMP5E", 20}, {"ITAMP6E", 21}, {"ITAMP7E", 22},
            {"ITAMP8E", 23}, {"ITAMP9E", 24}, {"ITAMP11E", 26}, {"ITAMP12E", 27}, {"ITAMP13E", 28},
            {"ITAMP15E", 30},
        };
        static constexpr Register reg{"CR1", 0x00, 0x0000'0000, fields};
    };

    /// Control register 2 (52.7.2). An input in the potential mode blocks
    /// the backup registers and leaves them their words.
    struct Cr2 {
        static constexpr Field bkblock{"BKBLOCK", 22};               ///< the backup registers read 0 and take nothing
        static constexpr Field bkerase{"BKERASE", 23, 1, Access::w};
        static constexpr Field fields[]{
            {"TAMP1POM", 0}, {"TAMP2POM", 1}, {"TAMP3POM", 2}, {"TAMP4POM", 3}, {"TAMP5POM", 4},
            {"TAMP6POM", 5}, {"TAMP7POM", 6}, {"TAMP8POM", 7}, {"TAMP1MSK", 16}, {"TAMP2MSK", 17},
            {"TAMP3MSK", 18},
            bkblock, bkerase,
            {"TAMP1TRG", 24, 1, tamp_on[0]}, {"TAMP2TRG", 25, 1, tamp_on[1]}, {"TAMP3TRG", 26, 1, tamp_on[2]},
            {"TAMP4TRG", 27, 1, tamp_on[3]}, {"TAMP5TRG", 28, 1, tamp_on[4]}, {"TAMP6TRG", 29, 1, tamp_on[5]},
            {"TAMP7TRG", 30, 1, tamp_on[6]}, {"TAMP8TRG", 31, 1, tamp_on[7]},
        };
        static constexpr Register reg{"CR2", 0x04, 0x0000'0000, fields};
    };

    /// Control register 3 (52.7.3): the potential mode of the internal ones.
    struct Cr3 {
        static constexpr Field fields[]{
            {"ITAMP1POM", 0}, {"ITAMP2POM", 1}, {"ITAMP3POM", 2}, {"ITAMP4POM", 3}, {"ITAMP5POM", 4},
            {"ITAMP6POM", 5}, {"ITAMP7POM", 6}, {"ITAMP8POM", 7}, {"ITAMP9POM", 8}, {"ITAMP11POM", 10},
            {"ITAMP12POM", 11}, {"ITAMP13POM", 12}, {"ITAMP15POM", 14},
        };
        static constexpr Register reg{"CR3", 0x08, 0x0000'0000, fields};
    };

    /// Filter control register (52.7.4): one filter for every input.
    struct Fltcr {
        static constexpr Field tampfreq{"TAMPFREQ", 0, 3, any_on};   ///< a sample every RTCCLK / 2^(15 - n)
        static constexpr Field tampflt{"TAMPFLT", 3, 2, any_on};     ///< 0 = on an edge; 2, 4, 8 samples
        static constexpr Field tampprch{"TAMPPRCH", 5, 2, any_on};   ///< the pull-up before a sample: 1, 2, 4, 8 RTCCLK
        static constexpr Field tamppudis{"TAMPPUDIS", 7, 1, any_on};
        static constexpr Field fields[]{tampfreq, tampflt, tampprch, tamppudis};
        static constexpr Register reg{"FLTCR", 0x0C, 0x0000'0000, fields};
    };

    /// The active tampers: their two control registers, the generator's
    /// seed and its output (52.7.5 to 52.7.8).
    struct Atcr1 {
        static constexpr Field fields[]{
            {"TAMP1AM", 0, 1, tamp_on[0]}, {"TAMP2AM", 1, 1, tamp_on[1]}, {"TAMP3AM", 2, 1, tamp_on[2]},
            {"TAMP4AM", 3, 1, tamp_on[3]}, {"TAMP5AM", 4, 1, tamp_on[4]}, {"TAMP6AM", 5, 1, tamp_on[5]},
            {"TAMP7AM", 6, 1, tamp_on[6]}, {"TAMP8AM", 7, 1, tamp_on[7]},
            {"ATOSEL1", 8, 2}, {"ATOSEL2", 10, 2}, {"ATOSEL3", 12, 2}, {"ATOSEL4", 14, 2},
            {"ATCKSEL", 16, 4}, {"ATPER", 24, 3}, {"ATOSHARE", 30}, {"FLTEN", 31},
        };
        static constexpr Register reg{"ATCR1", 0x10, 0x0007'0000, fields};
    };
    struct Atseedr {
        static constexpr Field seed{"SEED", 0, 32, Access::w};
        static constexpr Field fields[]{seed};
        static constexpr Register reg{"ATSEEDR", 0x14, 0x0000'0000, fields};
    };
    struct Ator {
        static constexpr Field prng{"PRNG", 0, 8, Access::r};
        static constexpr Field seedf{"SEEDF", 14, 1, Access::r};
        static constexpr Field inits{"INITS", 15, 1, Access::r};
        static constexpr Field fields[]{prng, seedf, inits};
        static constexpr Register reg{"ATOR", 0x18, 0x0000'0000, fields};
    };
    struct Atcr2 {
        static constexpr Field fields[]{
            {"ATOSEL1", 8, 3}, {"ATOSEL2", 11, 3}, {"ATOSEL3", 14, 3}, {"ATOSEL4", 17, 3},
            {"ATOSEL5", 20, 3}, {"ATOSEL6", 23, 3}, {"ATOSEL7", 26, 3}, {"ATOSEL8", 29, 3},
        };
        static constexpr Register reg{"ATCR2", 0x1C, 0x0000'0000, fields};
    };

    /// Who may write what: the secure world and the privileged one
    /// (52.7.9, 52.7.10).
    struct Seccfgr {
        static constexpr Field bkprwsec{"BKPRWSEC", 0, 8};
        static constexpr Field cnt1sec{"CNT1SEC", 15};
        static constexpr Field bkpwsec{"BKPWSEC", 16, 8};
        static constexpr Field bhklock{"BHKLOCK", 30, 1, Access::rs};
        static constexpr Field tampsec{"TAMPSEC", 31};
        static constexpr Field fields[]{bkprwsec, cnt1sec, bkpwsec, bhklock, tampsec};
        static constexpr Register reg{"SECCFGR", 0x20, 0x0000'0000, fields};
    };
    struct Privcfgr {
        static constexpr Field cnt1priv{"CNT1PRIV", 15};
        static constexpr Field bkprwpriv{"BKPRWPRIV", 29};
        static constexpr Field bkpwpriv{"BKPWPRIV", 30};
        static constexpr Field tamppriv{"TAMPPRIV", 31};
        static constexpr Field fields[]{cnt1priv, bkprwpriv, bkpwpriv, tamppriv};
        static constexpr Register reg{"PRIVCFGR", 0x24, 0x0000'0000, fields};
    };

    /// Interrupt enables (52.7.11).
    struct Ier {
        static constexpr Field fields[]{
            {"TAMP1IE", 0}, {"TAMP2IE", 1}, {"TAMP3IE", 2}, {"TAMP4IE", 3}, {"TAMP5IE", 4},
            {"TAMP6IE", 5}, {"TAMP7IE", 6}, {"TAMP8IE", 7}, {"ITAMP1IE", 16}, {"ITAMP2IE", 17},
            {"ITAMP3IE", 18}, {"ITAMP4IE", 19}, {"ITAMP5IE", 20}, {"ITAMP6IE", 21}, {"ITAMP7IE", 22},
            {"ITAMP8IE", 23}, {"ITAMP9IE", 24}, {"ITAMP11IE", 26}, {"ITAMP12IE", 27}, {"ITAMP13IE", 28},
            {"ITAMP15IE", 30},
        };
        static constexpr Register reg{"IER", 0x2C, 0x0000'0000, fields};
    };

    /// The flags (52.7.12), the same through the interrupt enables for the
    /// non-secure and the secure world (52.7.13, 52.7.14), and the ones
    /// that clear them (52.7.15).
    struct Sr {
        static constexpr Field fields[]{
            {"TAMP1F", 0, 1, Access::r}, {"TAMP2F", 1, 1, Access::r}, {"TAMP3F", 2, 1, Access::r},
            {"TAMP4F", 3, 1, Access::r}, {"TAMP5F", 4, 1, Access::r}, {"TAMP6F", 5, 1, Access::r},
            {"TAMP7F", 6, 1, Access::r}, {"TAMP8F", 7, 1, Access::r}, {"ITAMP1F", 16, 1, Access::r},
            {"ITAMP2F", 17, 1, Access::r}, {"ITAMP3F", 18, 1, Access::r}, {"ITAMP4F", 19, 1, Access::r},
            {"ITAMP5F", 20, 1, Access::r}, {"ITAMP6F", 21, 1, Access::r}, {"ITAMP7F", 22, 1, Access::r},
            {"ITAMP8F", 23, 1, Access::r}, {"ITAMP9F", 24, 1, Access::r}, {"ITAMP11F", 26, 1, Access::r},
            {"ITAMP12F", 27, 1, Access::r}, {"ITAMP13F", 28, 1, Access::r}, {"ITAMP15F", 30, 1, Access::r},
        };
        static constexpr Register reg{"SR", 0x30, 0x0000'0000, fields};
    };
    struct Misr {
        static constexpr Field fields[]{
            {"TAMP1MF", 0, 1, Access::r}, {"TAMP2MF", 1, 1, Access::r}, {"TAMP3MF", 2, 1, Access::r},
            {"TAMP4MF", 3, 1, Access::r}, {"TAMP5MF", 4, 1, Access::r}, {"TAMP6MF", 5, 1, Access::r},
            {"TAMP7MF", 6, 1, Access::r}, {"TAMP8MF", 7, 1, Access::r}, {"ITAMP1MF", 16, 1, Access::r},
            {"ITAMP2MF", 17, 1, Access::r}, {"ITAMP3MF", 18, 1, Access::r}, {"ITAMP4MF", 19, 1, Access::r},
            {"ITAMP5MF", 20, 1, Access::r}, {"ITAMP6MF", 21, 1, Access::r}, {"ITAMP7MF", 22, 1, Access::r},
            {"ITAMP8MF", 23, 1, Access::r}, {"ITAMP9MF", 24, 1, Access::r}, {"ITAMP11MF", 26, 1, Access::r},
            {"ITAMP12MF", 27, 1, Access::r}, {"ITAMP13MF", 28, 1, Access::r}, {"ITAMP15MF", 30, 1, Access::r},
        };
        static constexpr Register reg{"MISR", 0x34, 0x0000'0000, fields};
    };
    struct Smisr {
        static constexpr Register reg{"SMISR", 0x38, 0x0000'0000, Misr::fields};
    };
    struct Scr {
        static constexpr Field fields[]{
            {"CTAMP1F", 0, 1, Access::w}, {"CTAMP2F", 1, 1, Access::w}, {"CTAMP3F", 2, 1, Access::w},
            {"CTAMP4F", 3, 1, Access::w}, {"CTAMP5F", 4, 1, Access::w}, {"CTAMP6F", 5, 1, Access::w},
            {"CTAMP7F", 6, 1, Access::w}, {"CTAMP8F", 7, 1, Access::w}, {"CITAMP1F", 16, 1, Access::w},
            {"CITAMP2F", 17, 1, Access::w}, {"CITAMP3F", 18, 1, Access::w}, {"CITAMP4F", 19, 1, Access::w},
            {"CITAMP5F", 20, 1, Access::w}, {"CITAMP6F", 21, 1, Access::w}, {"CITAMP7F", 22, 1, Access::w},
            {"CITAMP8F", 23, 1, Access::w}, {"CITAMP9F", 24, 1, Access::w}, {"CITAMP11F", 26, 1, Access::w},
            {"CITAMP12F", 27, 1, Access::w}, {"CITAMP13F", 28, 1, Access::w}, {"CITAMP15F", 30, 1, Access::w},
        };
        static constexpr Register reg{"SCR", 0x3C, 0x0000'0000, fields};
    };

    /// Monotonic counter (52.7.16): a write adds one, whatever it writes.
    struct Count1r {
        static constexpr Field count{"COUNT", 0, 32, Access::port};
        static constexpr Field fields[]{count};
        static constexpr Register reg{"COUNT1R", 0x40, 0x0000'0000, fields};
    };

    /// Option register (52.7.17): second pads of the inputs and outputs.
    struct Or {
        static constexpr Field out3_rmp{"OUT3_RMP", 1, 2};
        static constexpr Field out5_rmp{"OUT5_RMP", 3};
        static constexpr Field in2_rmp{"IN2_RMP", 8};
        static constexpr Field in3_rmp{"IN3_RMP", 9};
        static constexpr Field in4_rmp{"IN4_RMP", 10};
        static constexpr Field fields[]{out3_rmp, out5_rmp, in2_rmp, in3_rmp, in4_rmp};
        static constexpr Register reg{"OR", 0x50, 0x0000'0000, fields};
    };

    /// Resources protection (52.7.18): what else a tamper erases. Resource
    /// 0 is the backup SRAM (Table 569).
    struct Rpcfgr {
        static constexpr Field rpcfg0{"RPCFG0", 0};
        static constexpr Field fields[]{rpcfg0};
        static constexpr Register reg{"RPCFGR", 0x54, 0x0000'0000, fields};
    };

    /// The thirty-two backup registers (52.7.19).
    struct Bkpr {
        static constexpr Field bkp{"BKP", 0, 32};
        static constexpr Field fields[]{bkp};
        static constexpr Register reg{"BKPR", 0x100, 0x0000'0000, fields, Repeat{32, 0x04, 0}};
    };

    static constexpr Register registers[]{Cr1::reg,     Cr2::reg,   Cr3::reg,     Fltcr::reg, Atcr1::reg, Atseedr::reg, Ator::reg,
                                          Atcr2::reg,   Seccfgr::reg, Privcfgr::reg, Ier::reg, Sr::reg,    Misr::reg,    Smisr::reg,
                                          Scr::reg,     Count1r::reg, Or::reg,     Rpcfgr::reg, Bkpr::reg};
    static constexpr RegisterBlock block{"tamp_h5", 0x180, registers};

    /// The block's map: `Word` is a memory-mapped register on a chip and a
    /// model's word on the host.
    template <typename Word>
    struct Block {
        Word CR1;
        Word CR2;
        Word CR3;
        Word FLTCR;
        Word ATCR1;
        Word ATSEEDR;
        Word ATOR;
        Word ATCR2;
        Word SECCFGR;
        Word PRIVCFGR;
        Word RESERVED0;
        Word IER;
        Word SR;
        Word MISR;
        Word SMISR;
        Word SCR;
        Word COUNT1R;
        Word RESERVED1[3];
        Word OR;
        Word RPCFGR;
        Word RESERVED2[42];
        Word BKPR[32];
    };
};

static_assert(well_formed(TampH5Regs::block));
static_assert(offsetof(TampH5Regs::Block<MmioWord>, IER) == TampH5Regs::Ier::reg.offset &&
              offsetof(TampH5Regs::Block<MmioWord>, COUNT1R) == TampH5Regs::Count1r::reg.offset &&
              offsetof(TampH5Regs::Block<MmioWord>, RPCFGR) == TampH5Regs::Rpcfgr::reg.offset &&
              offsetof(TampH5Regs::Block<MmioWord>, BKPR) == TampH5Regs::Bkpr::reg.offset &&
              sizeof(TampH5Regs::Block<MmioWord>) == TampH5Regs::block.size,
              "the map and the description put a register at one offset");

} // namespace brio
