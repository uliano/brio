/*
 * sim_dma_desk.hpp
 *
 * The desk of the DMA's suites on a PC chip laid out as a CH32
 * (brio/host/sim_dma_wch.hpp), in either size, and the run of every letter
 * under cores of different speeds. The size a program names is the only one
 * it may: the channels are claimed by number, one owner to a program
 * (util/dma_owner.hpp), so each size has a test of its own,
 * test/test_wch_dma_one and test/test_wch_dma_two.
 */

#pragma once

#include <doctest.h>

#include <stddef.h>
#include <stdint.h>

#include <array>
#include <string>
#include <vector>

#include "host/sim_dma_wch.hpp"
#include "../st/sim_bench.hpp"
#include "dma_engines_suite.hpp"
#include "sim_wired_port.hpp"

namespace brio {

template <bool large>
struct SimWchDmaDesk {
    using Chip = SimWchDmaChip<large>;
    using Clock = SimClock<64'000'000>;
    static constexpr Clock clock{};
    using Port = SimWiredPort<Chip>;
    static volatile void* reserved() { return reinterpret_cast<volatile void*>(SimAddresses::hole); }
    static volatile void* silent() { return reinterpret_cast<volatile void*>(SimAddresses::silence); }

    static uint32_t cycles() { return static_cast<uint32_t>(SimBus::now()); }
    static void idle() { SimBus::idle(); }
    static void clear_pending(uint8_t line) { SimBus::clear_pending(line); }
    static bool line_enabled(uint8_t line) { return SimBus::enabled(line); }
    template <uint8_t n, uint8_t ch>
    static bool told() {
        return Chip::template dma_told<n, ch>();
    }
    /// The end of a page in the middle of memory of ours, a whole page of it
    /// on either side: what a wrap would reach is there to be read.
    static const uint8_t* across() {
        constexpr size_t page = Chip::page;
        const uintptr_t at = reinterpret_cast<uintptr_t>(pages_.data());
        const size_t edge = (page - at % page) % page + page;
        for (size_t i = edge - 64u; i < edge + 64u; ++i) {
            pages_[i] = static_cast<uint8_t>(i * 31u + 7u);
        }
        return pages_.data() + edge;
    }

    /// The rules `f` breaks on purpose leave the list as it was.
    template <typename F>
    static void against_the_rules(F f) {
        const auto before = SimBus::take_breaches();
        f();
        (void)SimBus::take_breaches();
        for (const std::string& b : before) {
            SimBus::breach(b);
        }
    }

    using Console = SimConsole;
    static inline SimBench bench{};

    /// The machine from nothing, every channel's vector on `body`.
    static void power(const SimPace& pace, const SimDmaPace& dma, void (*body)()) {
        Chip::reset(pace, dma);
        Port::attach();
        for (uint8_t line = 0; line < Chip::dma1_channels + Chip::dma2_channels; ++line) {
            SimBus::handler(static_cast<uint8_t>(Chip::first_line + line), body);
        }
    }

private:
    static inline std::array<uint8_t, 3u * SimWchDmaChip<large>::page> pages_{};
};

inline std::string sim_joined(const std::vector<std::string>& lines) {
    std::string all;
    for (const std::string& l : lines) {
        all += "  " + l + "\n";
    }
    return all;
}

/// Every letter on every core, then all of them on one machine that is not
/// reset between two, last to first: a letter right only from power-on shows.
template <typename Desk, typename Suite>
void sim_run_letters() {
    struct Core {
        const char* name;
        SimPace pace;
        SimDmaPace dma;
    };
    static constexpr Core cores[] = {
        {"a register a cycle", {.access = 1}, {.beat = 2}},
        {"a CH32's pace", {.access = 6, .jitter = 3, .latency = 6, .seed = 11}, {.beat = 6}},
        {"the same, another seed", {.access = 6, .jitter = 3, .latency = 6, .seed = 1234567}, {.beat = 6, .jitter = 3}},
        {"slow", {.access = 24, .jitter = 12, .latency = 40, .seed = 5}, {.beat = 6}},
        {"slower than a frame", {.access = 200, .jitter = 50, .seed = 3}, {.beat = 6}},
    };
    if (Desk::bench.letters().empty()) {
        Suite::letters();
    }
    const auto run = [](const SimLetter& l) {
        const SimScore s = Desk::bench.run(l);
        INFO(s.text);
        CHECK(s.fail == 0u);
        CHECK(s.pass + s.skipped > 0u);
        const auto broken = SimBus::take_breaches();
        INFO("breaches:\n" << sim_joined(broken));
        CHECK(broken.empty());
    };
    for (const SimLetter& l : Desk::bench.letters()) {
        for (const Core& core : cores) {
            const std::string name = std::string("[") + l.key + "] " + l.title + ", on a core: " + core.name;
            SUBCASE(name.c_str()) {
                Desk::power(core.pace, core.dma, &Suite::isr);
                run(l);
            }
        }
    }
    SUBCASE("last to first and again, on one machine") {
        Desk::power(cores[1].pace, cores[1].dma, &Suite::isr);
        for (int again = 0; again < 2; ++again) {
            for (size_t i = Desk::bench.letters().size(); i-- > 0u;) {
                INFO("letter " << Desk::bench.letters()[i].key);
                run(Desk::bench.letters()[i]);
            }
        }
    }
}

} // namespace brio
