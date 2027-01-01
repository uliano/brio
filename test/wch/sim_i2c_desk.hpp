/*
 * sim_i2c_desk.hpp
 *
 * The desk of the CH32's I2C suite (i2c_v1_suite.hpp) on the model: the pads of
 * brio/host/sim_wch_i2c_v1.hpp with their two wires, and the cores a letter is
 * run on. On the parts with one instance the wires stand on the hand's own
 * pull-ups, as on their boards; on the CH32V203 and the CH32V303 resistors off
 * the chip raise them.
 */

#pragma once

#include <doctest.h>

#include <stddef.h>
#include <stdint.h>

#include <array>
#include <string>
#include <vector>

#include "../st/sim_bench.hpp"
#include "../st/sim_orders.hpp"
#include "host/sim_wch_i2c_v1.hpp"
#include "i2c_v1_suite.hpp"
#include "wch/dma_engines.hpp"

namespace brio {

template <SimWchI2cPart part>
struct SimWchI2cDesk {
    using Chip = SimWchI2cChip<part>;
    using Dma = typename Chip::Dma;
    using Clock = SimClock<Chip::large ? 96'000'000u : 48'000'000u>;
    static constexpr Clock clock{};
    using Pull = SimPull;

    static constexpr uint8_t bus = 1;
    static constexpr SimWchI2cPins pins = Chip::pads(1, 0);
    static constexpr SimPinSel hand_scl{'B', 10};
    static constexpr SimPinSel hand_sda{'B', 11};
    using Tx = WchDmaTxEngine<Dma, 1, Chip::template dma_tx_channel<1>(), uint8_t>;
    using Rx = WchDmaRxEngine<Dma, 1, Chip::template dma_rx_channel<1>(), uint8_t>;

    static uint32_t cycles() {
        SimBus::idle();
        return static_cast<uint32_t>(SimBus::now());
    }
    static void idle() { SimBus::advance(32); }
    static const uint8_t* nowhere() { return reinterpret_cast<const uint8_t*>(SimAddresses::hole); }

    using Console = SimConsole;
    static inline SimBench bench{};

    /// The wires' rise when asked for: a pull-up of 40 kOhm over 110 pF, in cycles.
    static constexpr uint32_t slow_rise = static_cast<uint32_t>(92ULL * 40'000u * 110u * (Clock::hz / 1'000'000u) / 100'000'000u);

    /// The machine at time zero, its two wires on, its vectors bound.
    template <typename Suite>
    static void power(const SimPace& pace, const SimDmaPace& dma = {.beat = 2}, bool slow = false) {
        Chip::reset(pace, dma);
        SimPads::join(pins.scl.name(), hand_scl.name());
        SimPads::join(pins.sda.name(), hand_sda.name());
        if constexpr (Chip::large) {
            SimPads::lean(pins.scl.name(), SimPull::up);
            SimPads::lean(pins.sda.name(), SimPull::up);
        }
        if (slow) {
            SimPads::slow(pins.scl.name(), slow_rise);
            SimPads::slow(pins.sda.name(), slow_rise);
        }
        SimBus::handler(Chip::template event_irq<1>(), [] { Suite::event_isr(); });
        SimBus::handler(Chip::template error_irq<1>(), [] { Suite::error_isr(); });
        if constexpr (Chip::large) {
            SimBus::handler(Chip::template event_irq<2>(), [] { Suite::other_event_isr(); });
            SimBus::handler(Chip::template error_irq<2>(), [] { Suite::other_error_isr(); });
        }
        for (uint8_t line = 0; line < Dma::dma1_channels + Dma::dma2_channels; ++line) {
            SimBus::handler(static_cast<uint8_t>(Dma::first_line + line), [] { Suite::dma_isr(); });
        }
    }
};

/// The CH32V203 and the CH32V303: a second instance on the hand's pads, and a DMA
/// that refuses a run across 64 KB.
struct SimWchI2cPairDesk : SimWchI2cDesk<SimWchI2cPart::v303> {
    static constexpr uint8_t other = 2;
    static constexpr SimWchI2cPins other_pins = Chip::pads(2, 0);
    static inline SimBench bench{};
    static const uint8_t* across() {
        constexpr size_t page = Dma::page;
        const auto at = reinterpret_cast<uintptr_t>(pages_.data());
        return pages_.data() + (page - at % page) % page + page;
    }

private:
    static inline std::array<uint8_t, 3u * Dma::page> pages_{};
};

/// A desk with no DMA: the letters that need one say so.
template <SimWchI2cPart part>
struct SimWchI2cPlainDesk : SimWchI2cDesk<part> {
    using Tx = SimNoEngine;
    using Rx = SimNoEngine;
    static inline SimBench bench{};
};

struct SimI2cCore {
    const char* name;
    SimPace pace;
    SimDmaPace dma;
};
inline constexpr SimI2cCore sim_i2c_cores[] = {
    {"a register a cycle", {.access = 1}, {.beat = 2}},
    {"a CH32's pace", {.access = 6, .jitter = 3, .latency = 6, .seed = 11}, {.beat = 4}},
    {"the same, another seed", {.access = 6, .jitter = 3, .latency = 6, .seed = 1234567}, {.beat = 6, .jitter = 3}},
    {"slow", {.access = 20, .jitter = 10, .latency = 40, .seed = 5}, {.beat = 6}},
};

inline std::string sim_i2c_lines(const std::vector<std::string>& lines) {
    std::string all;
    for (const std::string& l : lines) {
        all += "  " + l + "\n";
    }
    return all;
}

template <typename Desk>
SimScore sim_i2c_exact(const SimLetter& l) {
    const SimScore s = Desk::bench.run(l);
    CAPTURE(l.key);
    INFO(s.text);
    CHECK(s.fail == 0u);
    CHECK(s.pass + s.skipped > 0u);
    const auto broken = SimBus::take_breaches();
    INFO("breaches:\n" << sim_i2c_lines(broken));
    CHECK(broken.empty());
    return s;
}

} // namespace brio
