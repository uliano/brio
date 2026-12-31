// copy_load_h5.hpp - the GPDMA copy load the STM32H5 suites run their
// engines under (item 7b of the definition of done): copy engines, one per
// channel a suite leaves free, each copying one 2-Kbyte block over another
// again and again at a priority the letter chooses, then waited out and
// checked word for word. APP-LEVEL BENCH TOOLING, shared by the suites
// beside it (test_stm32h5_spi, _i2c, _analog, _usb, _serial), so that the
// load's one wait is bounded once.
//
// THE BOUND. A copy that never ends (a channel suspended, a bus that never
// answers) must fail the letter, not hang the suite: settle_and_check()
// waits at most copy_settle_cycles for the last block, then abandons it
// and answers false. The figure is the longest a running 2-Kbyte block
// takes: docs/st/gpdma_v1.md's slowest word rate, 1.00 byte a cycle (word
// single from SRAM1 to SRAM3 on one port; the load's arrays are wherever
// the linker puts them in the three SRAMs), times the two thirds a channel
// with an 8-byte FIFO keeps of a 32-byte one's (the same table, 1.33
// against 1.99): 0.67 byte a cycle, 3 072 cycles alone. Under the load in
// force the block shares the SRAM it copies with every master that can
// request it, the bus matrix serving them in turn: whatever the load's
// size, every channel of both controllers (sixteen: the load's copies and
// the suite's engines on the channels it leaves) and the core's two buses
// (the fetch and the data), eighteen, so a block takes at most eighteen
// times its time alone: 55 296 cycles, 221 us at 250 MHz. The USB suite's
// load, all sixteen channels, is the largest a suite runs, and keeps the
// core's share as its margin.

#pragma once

#include <stdint.h>

#include "stm32h5/dma.hpp"
#include "util/test_wait.hpp"

namespace h5load {

inline constexpr uint32_t words = 512;   // 2 Kbytes a block

/// The longest a running block of the load takes (the header).
inline constexpr uint32_t copy_settle_cycles = 55'296u;

/// One copy engine of the load on GPDMA n, channel ch; Ruler the suite's
/// cycle ruler (util/test_wait.hpp's CycleRuler).
template <typename Ruler, uint8_t n, uint8_t ch>
struct Load {
    using Engine = brio::DmaCopyEngine<n, ch>;
    alignas(16) static inline uint32_t src[words];
    alignas(16) static inline uint32_t dst[words];
    static inline uint32_t blocks = 0;
    static inline uint32_t faults0 = 0;   // the engine's count before this load (earlier letters share it)

    /// The wait's budget in whole microseconds of the ruler, rounded up.
    static constexpr uint32_t settle_us = copy_settle_cycles / (Ruler::hz() / 1'000'000u) + 1u;

    static void prime(uint32_t seed) {
        faults0 = Engine::faults();
        uint32_t x = seed;
        for (uint32_t& w : src) {
            x ^= x << 13;
            x ^= x >> 17;
            x ^= x << 5;
            w = x;
        }
        blocks = 0;
    }
    /// The next block, when the last one is done: a load and a compare
    /// while it runs.
    static void pump() {
        if (!Engine::busy() && Engine::copy(dst, src, words)) {
            blocks = blocks + 1u;
        }
    }
    /// The last block waited out, at most settle_us (the header), and every
    /// word compared, no transfer error counted since prime(). A block still
    /// running at the bound is abandoned (counted in the engine's faults)
    /// and the answer is false.
    static bool settle_and_check() {
        if (!brio::wait_until<Ruler>([] { return !Engine::busy(); }, settle_us)) {
            (void)Engine::abandon();
            return false;
        }
        for (uint32_t i = 0; i < words; ++i) {
            if (dst[i] != src[i]) {
                return false;
            }
        }
        return Engine::faults() == faults0;
    }
};

/// The load's engines together.
template <typename... L>
struct LoadSet {
    static void arm(brio::DmaPriority p = brio::DmaPriority::low_weight_low) { (L::Engine::arm(p), ...); }
    static void prime() {
        uint32_t seed = 0x1234'5678u;
        ((L::prime(seed), seed += 0x9E37'79B9u), ...);
    }
    static void pump() { (L::pump(), ...); }
    /// Every engine's settle runs, each bounded, and all must pass.
    static bool settle_and_check() { return (static_cast<uint8_t>(L::settle_and_check()) & ...) != 0u; }
    static uint32_t blocks() { return (L::blocks + ...); }
    static constexpr uint32_t count = sizeof...(L);
};

}  // namespace h5load
