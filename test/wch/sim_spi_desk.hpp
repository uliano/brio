/*
 * sim_spi_desk.hpp
 *
 * The desk of the CH32's SPI suites (spi_v1_suite.hpp, i2s_v1_suite.hpp) on
 * the model: the pads of brio/host/sim_wch_spi_v1.hpp with their one wire, a
 * timer for the hand, and the cores a letter is run on.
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
#include "host/sim_wch_spi_v1.hpp"
#include "i2s_v1_suite.hpp"
#include "spi_v1_suite.hpp"
#include "wch/dma_engines.hpp"

namespace brio {

/// A timer that interrupts every so many cycles, and is acknowledged by its
/// own entry.
class SimMetronome {
public:
    void power_on(uint32_t cycles, uint8_t line) {
        cycles_ = cycles;
        line_ = line;
        due_ = cycles;
        SimBus::attach(*this);
        SimBus::enable(line);
    }
    uint32_t read(uint32_t, uint8_t) { return 0; }
    void write(uint32_t, uint32_t, uint8_t) {}
    uint64_t next() const { return due_; }
    void run() {
        due_ += cycles_;
        SimBus::set_pending(line_);
    }

private:
    uint64_t cycles_ = 0;
    uint64_t due_ = SimBus::never;
    uint8_t line_ = 0;
};

template <SimWchPart part>
struct SimWchSpiDesk {
    using Chip = SimWchSpiChip<part>;
    using Dma = typename Chip::Dma;
    using Clock = SimClock<48'000'000>;
    static constexpr Clock clock{};
    using Pull = SimPull;
    static constexpr SimPinSpeed speed = SimPinSpeed::medium;

    static constexpr WchSpiV1Clock exact_from = WchSpiV1Clock::div2;

    static constexpr uint8_t spi = 1;
    static constexpr auto pins = Chip::spi_pins(1, 0);
    static constexpr SimPinSel cs{'F', 0};
    static constexpr SimPinSel dc{'F', 1};
    using Tx = WchDmaTxEngine<Dma, 1, Chip::template dma_tx_channel<1>(), uint16_t>;
    using Rx = WchDmaRxEngine<Dma, 1, Chip::template dma_rx_channel<1>(), uint16_t>;

    static inline uint32_t hand_cycles = 0;
    static constexpr uint32_t line_us = 0;
    static inline uint32_t loop_cycles = 0;
    static constexpr uint32_t beat_cycles = 32;

    static uint32_t cycles() {
        SimBus::idle();
        return static_cast<uint32_t>(SimBus::now());
    }
    static void idle() { SimBus::idle(); }
    static volatile void* reserved() { return reinterpret_cast<volatile void*>(SimAddresses::hole); }
    static const uint8_t* across() {
        constexpr size_t page = Dma::page;
        const uintptr_t at = reinterpret_cast<uintptr_t>(pages_.data());
        return pages_.data() + (page - at % page) % page + page;
    }

    using Console = SimConsole;
    static inline SimBench bench{};

    static constexpr uint8_t timer_line = 20;

    /// The machine at time zero, its wire on, its vectors bound.
    template <typename Suite>
    static void power(const SimPace& pace, const SimDmaPace& dma = {.beat = 2}) {
        Chip::reset(pace, dma);
        SimPads::join(pins.mosi.name(), pins.miso.name());
        // An access of this core's: ten of them a frame's turn of a loop,
        // forty the work between two entries of the hand.
        const uint32_t access = pace.access + pace.jitter;
        loop_cycles = 10u * access;
        hand_cycles = 40u * access + 300u;
        SimBus::wire(timer_line, [](const void*) { return false; }, nullptr);
        metronome_.power_on(hand_cycles, timer_line);
        SimBus::handler(timer_line, &Suite::hand);
        SimBus::handler(Chip::template irq<1>(), [] { Suite::spi_isr(); });
        for (uint8_t line = 0; line < Dma::dma1_channels + Dma::dma2_channels; ++line) {
            SimBus::handler(static_cast<uint8_t>(Dma::first_line + line), [] { Suite::dma_isr(); });
        }
    }

private:
    static inline std::array<uint8_t, 3u * Dma::page> pages_{};
    static inline SimMetronome metronome_{};
};

/// The same with no DMA: the letters that need one say so.
template <SimWchPart part>
struct SimWchSpiPlainDesk : SimWchSpiDesk<part> {
    using Tx = SimNoEngine;
    using Rx = SimNoEngine;
    static inline SimBench bench{};
};

/// SPI3 and SPI2 of the larger die in their audio face, on three wires. The
/// board's roles are the same (ch32vx03/src/apps/test_wch_i2s_v1.cpp).
struct SimWchI2sDesk {
    using Chip = SimWchSpiChip<SimWchPart::v303>;
    using Dma = Chip::Dma;
    using Clock = SimClock<48'000'000>;
    static constexpr Clock clock{};
    using Pull = SimPull;
    static constexpr SimPinSpeed speed = SimPinSpeed::medium;

    static constexpr uint8_t host = 3;
    static constexpr uint8_t client = 2;
    static constexpr SimWchI2sPins host_pins = [] {
        SimWchI2sPins p = Chip::i2s_pins(host);
        p.mck = {};
        return p;
    }();
    static constexpr SimWchI2sPins client_pins = [] {
        SimWchI2sPins p = Chip::i2s_pins(client);
        p.mck = {};
        return p;
    }();
    static constexpr uint32_t fastest_ck_hz = Clock::hz / 4u;
    static uint32_t i2s_kernel_hz() { return Clock::hz / SimI2sV2::kernel_cycles; }

    using HostRx = WchDmaRxEngine<Dma, 2, Chip::dma_rx_channel<3>(), uint16_t>;
    using HostTx = WchDmaTxEngine<Dma, 2, Chip::dma_tx_channel<3>(), uint16_t>;
    using ClientRx = WchDmaRxEngine<Dma, 1, Chip::dma_rx_channel<2>(), uint16_t>;
    using ClientTx = WchDmaTxEngine<Dma, 1, Chip::dma_tx_channel<2>(), uint16_t>;

    static uint32_t cycles() {
        SimBus::idle();
        return static_cast<uint32_t>(SimBus::now());
    }
    static void idle() { SimBus::idle(); }

    using Console = SimConsole;
    static inline SimBench bench{};

    template <typename Suite>
    static void power(const SimPace& pace, const SimDmaPace& dma = {.beat = 2}) {
        Chip::reset(pace, dma);
        SimPads::join(host_pins.ck.name(), client_pins.ck.name());
        SimPads::join(host_pins.ws.name(), client_pins.ws.name());
        SimPads::join(host_pins.sd.name(), client_pins.sd.name());
        SimBus::handler(Chip::irq<host>(), [] { Suite::host_isr(); });
        SimBus::handler(Chip::irq<client>(), [] { Suite::client_isr(); });
        for (uint8_t line = 0; line < Dma::dma1_channels + Dma::dma2_channels; ++line) {
            SimBus::handler(static_cast<uint8_t>(Dma::first_line + line), [] { Suite::dma_isr(); });
        }
    }
};

struct SimCore {
    const char* name;
    SimPace pace;
    SimDmaPace dma;
};
inline constexpr SimCore sim_cores[] = {
    {"a register a cycle", {.access = 1}, {.beat = 2}},
    {"a CH32's pace", {.access = 6, .jitter = 3, .latency = 6, .seed = 11}, {.beat = 4}},
    {"the same, another seed", {.access = 6, .jitter = 3, .latency = 6, .seed = 1234567}, {.beat = 6, .jitter = 3}},
    {"slow", {.access = 20, .jitter = 10, .latency = 40, .seed = 5}, {.beat = 6}},
};

inline std::string sim_lines(const std::vector<std::string>& lines) {
    std::string all;
    for (const std::string& l : lines) {
        all += "  " + l + "\n";
    }
    return all;
}

template <typename Desk>
SimScore sim_exact(const SimLetter& l) {
    const SimScore s = Desk::bench.run(l);
    CAPTURE(l.key);
    INFO(s.text);
    CHECK(s.fail == 0u);
    CHECK(s.pass + s.skipped > 0u);
    const auto broken = SimBus::take_breaches();
    INFO("breaches:\n" << sim_lines(broken));
    CHECK(broken.empty());
    return s;
}

} // namespace brio
