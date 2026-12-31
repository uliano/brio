/*
 * rng_v1.hpp
 *
 * The registers of ST's random number generator, version 1: a control, a
 * status and a data register. The STM32F4, the STM32G4 and the STM32G0 parts
 * with cryptography carry it. This file is the description the driver
 * (brio/st/rng_v1.hpp), the host's model (brio/host/sim_rng_v1.hpp) and the
 * suite are written against, in the words of util/register.hpp.
 *
 * The source is the manual, read in three copies: RM0090 Rev 22 section 24.4
 * (STM32F4), RM0440 Rev 9 section 26.7 (STM32G4) and RM0444 Rev 6 section
 * 19.7 (STM32G0). Section numbers below are RM0440's; 26.7.n is 19.7.n and
 * 24.4.n.
 *
 * ONE BIT IS NOT ON EVERY PART: RNG_CR.CED, which switches the clock check
 * off, is reserved on the STM32F4. What the three chapters say the generator
 * does behind these registers differs more than the registers do; the driver
 * states it.
 */

#pragma once

#include <stddef.h>

#include "util/register.hpp"

namespace brio {

struct RngV1Regs {
    /// "The clock error detection cannot be enabled nor disabled on-the-fly
    /// when the RNG is enabled" (26.7.1).
    static constexpr Lock disabled{"RNGEN", 0x00, 1u << 2};

    /// Control register (26.7.1).
    struct Cr {
        static constexpr Field rngen{"RNGEN", 2};
        static constexpr Field ie{"IE", 3};               ///< one enable for DRDY, SEIS and CEIS
        static constexpr Field ced{"CED", 5, 1, disabled};  ///< 1 = no clock check; not on the STM32F4
        static constexpr Field fields[]{rngen, ie, ced};
        static constexpr Register reg{"CR", 0x00, 0x0000'0000, fields};
    };

    /// Status register (26.7.2).
    struct Sr {
        static constexpr Field drdy{"DRDY", 0, 1, Access::r};
        static constexpr Field cecs{"CECS", 1, 1, Access::r};       ///< the clock is too slow at this moment
        static constexpr Field secs{"SECS", 2, 1, Access::r};       ///< the noise is faulty at this moment
        static constexpr Field ceis{"CEIS", 5, 1, Access::rc_w0};   ///< set with CECS, kept until cleared
        static constexpr Field seis{"SEIS", 6, 1, Access::rc_w0};   ///< set with SECS, kept until cleared
        static constexpr Field fields[]{drdy, cecs, secs, ceis, seis};
        static constexpr Register reg{"SR", 0x04, 0x0000'0000, fields};
    };

    /// Data register (26.7.3).
    struct Dr {
        static constexpr Field rndata{"RNDATA", 0, 32, Access::r};
        static constexpr Field fields[]{rndata};
        static constexpr Register reg{"DR", 0x08, 0x0000'0000, fields};
    };

    static constexpr Register registers[]{Cr::reg, Sr::reg, Dr::reg};
    static constexpr RegisterBlock block{"rng_v1", 0x0C, registers};

    /// The block's map: `Word` is a memory-mapped register on a chip and a
    /// model's word on the host.
    template <typename Word>
    struct Block {
        Word CR;
        Word SR;
        Word DR;
    };
};

static_assert(well_formed(RngV1Regs::block));
static_assert(offsetof(RngV1Regs::Block<MmioWord>, SR) == RngV1Regs::Sr::reg.offset &&
              offsetof(RngV1Regs::Block<MmioWord>, DR) == RngV1Regs::Dr::reg.offset &&
              sizeof(RngV1Regs::Block<MmioWord>) == RngV1Regs::block.size,
              "the map and the description put a register at one offset");

} // namespace brio
