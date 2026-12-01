/*
 * sim_st_wwdg.hpp
 *
 * ST's window watchdog made of RAM, and the chip traits over it: what
 * brio/st_wwdg/wwdg.hpp asks of a family (`StWwdgChip`), answered by no
 * family at all. `SimStWwdg` is the traits type the STM32G0 and the
 * STM32H5 supply for their silicon in stm32g0/reset.hpp and
 * stm32h5/reset.hpp; here it stands over a register block that is plain
 * memory, so the IP's resource runs in a host test with no chip anywhere
 * (docs/st_wwdg/README.md, "The proof that it knows no chip").
 *
 *     using W = brio::StWwdg<brio::SimStWwdg>;
 *     brio::SimStWwdg::reset_all();
 *     W::bus_clock(true);
 *     (void)W::configure(brio::WwdgConfig{.window = 0x5F});
 *     // SimStWwdg::block.CFR now holds what the silicon would
 *
 * Contexts: a single-threaded test is the program and the silicon at
 * once. Nothing counts by itself - the down-counter is a word the test
 * writes - and the status register is memory: a store of 0 clears EWIF
 * because memory takes the 0, not because the model knows rc_w0, so the
 * suite judges the WORD a verb stores, which is what the IP decides.
 * What it records beside the registers: the bus clock gate and the debug
 * freeze bit as two booleans.
 */
#pragma once

#include <stdint.h>

namespace brio {

/// The three registers at the IP's offsets (0x0, 0x4, 0x8).
struct SimWwdgRegs {
    volatile uint32_t CR;
    volatile uint32_t CFR;
    volatile uint32_t SR;
};

struct SimStWwdg {
    SimStWwdg() = delete;

    using Regs = SimWwdgRegs;
    using Irq = int;

    static inline SimWwdgRegs block{};
    static inline bool gate = false;
    static inline bool frozen = false;

    /// Power-on: the reset values of both manuals' register maps (CR and
    /// CFR 0x7F, SR 0), the gate closed, the freeze bit clear.
    static void reset_all() {
        block.CR = 0x7Fu;
        block.CFR = 0x7Fu;
        block.SR = 0u;
        gate = false;
        frozen = false;
    }

    static SimWwdgRegs& regs() { return block; }
    static constexpr int irq() { return 0; }
    static void bus_clock(bool on) { gate = on; }
    static bool bus_clock() { return gate; }
    static void debug_freeze(bool on) { frozen = on; }
    static bool debug_freeze() { return frozen; }
};

} // namespace brio
