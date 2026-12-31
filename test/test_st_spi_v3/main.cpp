// The suite of ST's SPI, version 3 (test/st/spi_v3_suite.hpp, and its I2S
// half, test/st/spi_v3_i2s_suite.hpp), on the block's model
// (brio/host/sim_spi_v3.hpp): the letters a board runs, on a machine of
// three instances, under cores from one that polls a register in a cycle to
// one that takes two hundred. A letter must pass on all of them, and the
// driver must break no rule of the manual on the way: the model lists each
// one broken (SimBus::breaches()).

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include <string>

#include "host/sim_spi_v3.hpp"
#include "../st/sim_bench.hpp"
#include "../st/spi_v3_i2s_suite.hpp"
#include "../st/spi_v3_suite.hpp"

using namespace brio;

namespace {

struct SimDesk {
    using Chip = SimSpi;
    using Clock = SimClock<64'000'000>;
    static constexpr Clock clock{};
    static constexpr uint8_t host = 1;
    static constexpr uint8_t client = 2;
    static constexpr StSpiPins<SimPinSel> host_pins{.sck = {'A', 5, SimPinFunction::af5},
                                                    .miso = {'A', 6, SimPinFunction::af5},
                                                    .mosi = {'A', 7, SimPinFunction::af5},
                                                    .nss = {'A', 4, SimPinFunction::af5}};
    static constexpr StSpiPins<SimPinSel> client_pins{.sck = {'B', 13, SimPinFunction::af5},
                                                      .miso = {'B', 14, SimPinFunction::af5},
                                                      .mosi = {'B', 15, SimPinFunction::af5},
                                                      .nss = {'B', 12, SimPinFunction::af5}};
    static constexpr SimPinSel dc{'C', 0};
    static constexpr SimPull pull_up = SimPull::up;
    static constexpr SimPull pull_down = SimPull::down;
    static constexpr SimPinSpeed speed = SimPinSpeed::very_high;
    static constexpr SpiClock fastest = SpiClock::div2;

    using HostTx = SimDmaTx<1, uint16_t>;
    using HostRx = SimDmaRx<2, uint16_t>;
    using ClientTx = SimDmaTx<3, uint16_t>;
    using ClientRx = SimDmaRx<4, uint16_t>;
    /// Four beats of two cycles inside the sixteen of a frame of 8 bits at
    /// PCLK/2.
    static constexpr SpiClock dma_fastest = SpiClock::div2;

    static uint32_t cycles() { return static_cast<uint32_t>(SimBus::now()); }
    static void idle() { SimBus::idle(); }
    static bool pending(uint8_t line) { return SimBus::pending(line); }
    static void clear_pending(uint8_t line) { SimBus::clear_pending(line); }

    using Console = SimConsole;
    static inline SimBench bench{};

    /// The machine at time zero, the four wires on it and the vectors bound.
    static void power(const SimPace& pace, const SimDmaPace& dma);
};

using Suite = SpiV3Suite<SimDesk>;
using I2sSuite = SpiV3I2sSuite<SimDesk>;

void SimDesk::power(const SimPace& pace, const SimDmaPace& dma) {
    SimSpi::reset(pace, dma);
    SimPads::join({'A', 5}, {'B', 13});
    SimPads::join({'A', 6}, {'B', 14});
    SimPads::join({'A', 7}, {'B', 15});
    SimPads::join({'A', 4}, {'B', 12});
    SimBus::handler(SpiV3<SimSpi, host>::irq(), [] {
        if (!I2sSuite::host_isr()) {
            Suite::host_isr();
        }
    });
    SimBus::handler(SpiV3<SimSpi, client>::irq(), [] {
        if (!I2sSuite::client_isr()) {
            Suite::client_isr();
        }
    });
    for (uint8_t channel = 1; channel <= 4u; ++channel) {
        SimDma::wire(channel, static_cast<uint8_t>(8u + channel));
        SimBus::handler(static_cast<uint8_t>(8u + channel), &Suite::dma_isr);
    }
}

struct Core {
    const char* name;
    SimPace pace;
    SimDmaPace dma;
};
constexpr Core cores[] = {
    {"a register a cycle", {.access = 1}, {.beat = 2}},
    {"a Cortex-M's pace", {.access = 8, .jitter = 3, .latency = 6, .seed = 11}, {.beat = 2}},
    {"the same, another seed", {.access = 8, .jitter = 3, .latency = 6, .seed = 1234567}, {.beat = 2}},
    {"slow", {.access = 24, .jitter = 12, .latency = 40, .seed = 5}, {.beat = 2}},
    {"slower than the fast rates", {.access = 48, .seed = 9}, {.beat = 2}},
    {"slower than most of them", {.access = 200, .jitter = 50, .seed = 3}, {.beat = 2}},
};

std::string joined(const std::vector<std::string>& lines) {
    std::string all;
    for (const std::string& l : lines) {
        all += "  " + l + "\n";
    }
    return all;
}

/// The same machine with a client that has no I2S.
struct SpiOnlyDesk : SimDesk {
    static constexpr uint8_t client = 3;
    static inline SimBench bench{};
};

} // namespace

TEST_CASE("the I2S letters are not there on an instance without an I2S, and the console says so") {
    SimConsole::text.clear();
    SpiV3I2sSuite<SpiOnlyDesk>::letters();
    CHECK(SpiOnlyDesk::bench.letters().empty());
    CHECK(SimConsole::text == "    no I2S letters: instance 3 has no I2S\r\n");
}

TEST_CASE("the suite of the SPI, version 3, on the model") {
    if (SimDesk::bench.letters().empty()) {
        Suite::letters();
        I2sSuite::letters();
    }
    for (const SimLetter& l : SimDesk::bench.letters()) {
        for (const Core& core : cores) {
            const std::string name = std::string("[") + l.key + "] " + l.title + ", on a core: " + core.name;
            SUBCASE(name.c_str()) {
                SimDesk::power(core.pace, core.dma);
                const SimScore s = SimDesk::bench.run(l);
                INFO(s.text);
                CHECK(s.fail == 0u);
                CHECK(s.pass + s.skipped > 0u);
                const auto broken = SimBus::take_breaches();
                INFO("breaches:\n" << joined(broken));
                CHECK(broken.empty());
            }
        }
    }
}
