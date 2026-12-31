/*
 * rng_v3.hpp
 *
 * The registers of ST's random number generator, version 3: the one whose
 * conditioning is configured by software, under a reset of its own. The
 * STM32H5 parts of RM0481 chapter 36 carry it (H523, H533, H562, H563 and
 * H573). This file is the description the driver (brio/st/rng_v3.hpp), the
 * host's model (brio/host/sim_rng_v3.hpp) and the suite are written against,
 * in the words of util/register.hpp. The source is RM0481 Rev 5 section 36.7.
 *
 * TWO RULES OF TIME are not locks of the usual kind, a bit that forbids while
 * it stands, so no field carries them. The configuration bits of RNG_CR
 * ([29:4]) and the whole of RNG_NSCR and RNG_HTCR are taken only while
 * CONDRST is set, for RNG_CR in the same write, and ignored otherwise; and
 * once CONFIGLOCK is set they are ignored until the generator's reset
 * (36.7.1, 36.7.4, 36.7.5). The driver's order serves both and the model
 * holds it to them.
 */

#pragma once

#include <stddef.h>

#include "util/register.hpp"

namespace brio {

struct RngV3Regs {
    static constexpr Lock disabled{"RNGEN", 0x00, 1u << 2};

    /// Control register (36.7.1).
    struct Cr {
        static constexpr Field rngen{"RNGEN", 2};
        static constexpr Field ie{"IE", 3};               ///< one enable for DRDY, SEIS and CEIS
        static constexpr Field ced{"CED", 5};             ///< 1 = no clock check; only with RNGEN clear
        static constexpr Field ardis{"ARDIS", 7};         ///< 1 = a seed error waits for software
        static constexpr Field config3{"RNG_CONFIG3", 8, 4};
        static constexpr Field nistc{"NISTC", 12};        ///< 1 = CONFIG3 gives the conditioning loops
        static constexpr Field config2{"RNG_CONFIG2", 13, 3};
        static constexpr Field clkdiv{"CLKDIV", 16, 4};   ///< the RNG clock over 2^n
        static constexpr Field config1{"RNG_CONFIG1", 20, 6};
        static constexpr Field condrst{"CONDRST", 30};    ///< written 1 then 0; falls when the reset is done
        static constexpr Field configlock{"CONFIGLOCK", 31, 1, Access::rs};   ///< until the generator's reset
        static constexpr Field fields[]{rngen, ie, ced, ardis, config3, nistc, config2, clkdiv, config1, condrst,
                                        configlock};
        static constexpr Register reg{"CR", 0x00, 0x0080'0D00, fields};
        /// Bits [29:4], the configuration.
        static constexpr uint32_t configuration = ced | ardis | config3 | nistc | config2 | clkdiv | config1;
    };

    /// Status register (36.7.2).
    struct Sr {
        static constexpr Field drdy{"DRDY", 0, 1, Access::r};
        static constexpr Field cecs{"CECS", 1, 1, Access::r};       ///< the clock is too slow at this moment
        static constexpr Field secs{"SECS", 2, 1, Access::r};       ///< the noise is faulty at this moment
        static constexpr Field ceis{"CEIS", 5, 1, Access::rc_w0};   ///< set with CECS, kept until cleared
        static constexpr Field seis{"SEIS", 6, 1, Access::rc_w0};   ///< set with SECS, kept until cleared
        static constexpr Field fields[]{drdy, cecs, secs, ceis, seis};
        static constexpr Register reg{"SR", 0x04, 0x0000'0000, fields};
    };

    /// Data register (36.7.3).
    struct Dr {
        static constexpr Field rndata{"RNDATA", 0, 32, Access::r};
        static constexpr Field fields[]{rndata};
        static constexpr Register reg{"DR", 0x08, 0x0000'0000, fields};
    };

    /// Noise source control register (36.7.4): a bit for each input of the six
    /// oscillators.
    struct Nscr {
        static constexpr Field osc1{"EN_OSC1", 0, 3};
        static constexpr Field osc2{"EN_OSC2", 3, 3};
        static constexpr Field osc3{"EN_OSC3", 6, 3};
        static constexpr Field osc4{"EN_OSC4", 9, 3};
        static constexpr Field osc5{"EN_OSC5", 12, 3};
        static constexpr Field osc6{"EN_OSC6", 15, 3};
        static constexpr Field fields[]{osc1, osc2, osc3, osc4, osc5, osc6};
        static constexpr Register reg{"NSCR", 0x0C, 0x0003'FFFF, fields};
    };

    /// Health test control register (36.7.5): one word, only the values the
    /// manual recommends.
    struct Htcr {
        static constexpr Field htcfg{"HTCFG", 0, 32};
        static constexpr Field fields[]{htcfg};
        static constexpr Register reg{"HTCR", 0x10, 0x0000'72AC, fields};
    };

    static constexpr Register registers[]{Cr::reg, Sr::reg, Dr::reg, Nscr::reg, Htcr::reg};
    static constexpr RegisterBlock block{"rng_v3", 0x14, registers};

    /// The block's map: `Word` is a memory-mapped register on a chip and a
    /// model's word on the host.
    template <typename Word>
    struct Block {
        Word CR;
        Word SR;
        Word DR;
        Word NSCR;
        Word HTCR;
    };
};

static_assert(well_formed(RngV3Regs::block));
static_assert(offsetof(RngV3Regs::Block<MmioWord>, SR) == RngV3Regs::Sr::reg.offset &&
              offsetof(RngV3Regs::Block<MmioWord>, NSCR) == RngV3Regs::Nscr::reg.offset &&
              offsetof(RngV3Regs::Block<MmioWord>, HTCR) == RngV3Regs::Htcr::reg.offset &&
              sizeof(RngV3Regs::Block<MmioWord>) == RngV3Regs::block.size,
              "the map and the description put a register at one offset");

} // namespace brio
