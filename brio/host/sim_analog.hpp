/*
 * sim_analog.hpp
 *
 * The voltages of a simulated board, in microvolts: what a model of a
 * converter samples. A pad is driven by a source that moves in a straight
 * line, as an amplifier's output does; VREF+, the battery, the core's supply
 * and the die's temperature are plain numbers a test may change. What an
 * internal source makes of them (VREFINT, the sensor's line) is a chip's, and
 * the converter's model's.
 *
 *     brio::SimAnalog::reset();                              // with the machine
 *     brio::SimAnalog::drive({'A', 4}, 1'650'000);           // PA4 at 1.65 V, now
 *     brio::SimAnalog::drive_code({'A', 5}, 3300, 64);       // 3300 / 4096 of VREF+, after 64 cycles
 *
 * Static, like the simulated bus whose time it reads.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <array>

#include "host/sim_bus.hpp"
#include "host/sim_pads.hpp"

namespace brio {

namespace sim_detail {
/// A pad's voltage on its way from one level to another.
struct AnalogPad {
    uint32_t from = 0;
    uint32_t to = 0;
    uint64_t begun = 0;
    uint32_t settle = 0;
};
} // namespace sim_detail

struct SimAnalog {
    SimAnalog() = delete;

    static inline uint32_t vref_uv = 3'300'000;       ///< VREF+, which is VDDA
    static inline uint32_t battery_uv = 3'000'000;
    static inline uint32_t core_uv = 1'350'000;
    static inline int32_t celsius = 27;
    static inline uint32_t noise = 1;                 ///< counts of 4096, either way

    static void reset() {
        vref_uv = 3'300'000;
        battery_uv = 3'000'000;
        core_uv = 1'350'000;
        celsius = 27;
        noise = 1;
        pad_ = {};
    }

    /// A source on a pad moves to `uv` over `settle` cycles.
    static void drive(SimPadName pad, uint32_t uv, uint32_t settle = 0) {
        Pad& p = pad_[index(pad)];
        p = {.from = pad_uv(pad), .to = uv, .begun = SimBus::now(), .settle = settle};
    }
    /// The same in 4096ths of VREF+.
    static void drive_code(SimPadName pad, uint32_t code, uint32_t settle = 0) {
        drive(pad, static_cast<uint32_t>(static_cast<uint64_t>(vref_uv) * code / 4096u), settle);
    }
    static uint32_t pad_uv(SimPadName pad) {
        const Pad& p = pad_[index(pad)];
        const uint64_t gone = SimBus::now() - p.begun;
        if (gone >= p.settle) {
            return p.to;
        }
        const int64_t step = static_cast<int64_t>(p.to) - static_cast<int64_t>(p.from);
        return static_cast<uint32_t>(static_cast<int64_t>(p.from) + step * static_cast<int64_t>(gone) / p.settle);
    }

private:
    using Pad = sim_detail::AnalogPad;
    static constexpr size_t index(SimPadName pad) { return static_cast<size_t>(pad.port - 'A') * 16u + pad.pin; }
    static inline std::array<Pad, 128> pad_{};
};

} // namespace brio
