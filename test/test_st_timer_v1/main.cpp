// The suite of ST's general timer, versions 1, 2 and 3
// (test/st/timer_v1_suite.hpp), on the block's model
// (brio/host/sim_timer_v1.hpp): the letters a board runs, on a chip of each
// version, under cores from one that reaches a register in a cycle to one
// that takes two hundred. A letter must pass on all of them, and the driver
// must break no rule of the manual on the way: the model lists each one
// broken (SimBus::breaches()).

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include <span>
#include <string>
#include <type_traits>
#include <utility>

#include "host/sim_timer_v1.hpp"
#include "../st/sim_bench.hpp"
#include "../st/timer_v1_suite.hpp"

using namespace brio;

namespace {

/// One chip of a version, its timers in their roles and the three wires. Where
/// `shared`, the counter is the meter, as on a chip with fewer timers. `ch32`
/// is a chip of WCH's, whose counter has TI1 and ETR on one pad, so that the
/// first wire and the third are one. `wide`, with `shared`, is the desk of the
/// STM32F411CE and the STM32G474CE: a meter of 32 bits, so a burst of words,
/// the waves on the source's first two channels and the gate on its fourth.
template <typename Regs, bool shared, bool ch32, bool wide = false>
struct SimDesk {
    static_assert(!wide || shared);
    using Chip = SimTimers<Regs, ch32>;
    using Clock = SimClock<64'000'000>;
    static constexpr Clock clock{};
    using Af = SimPinFunction;

    static constexpr uint8_t source = wide ? 3 : 2;
    static constexpr uint8_t meter = wide ? 2 : 3;
    static constexpr uint8_t counter = shared ? meter : 8;
    static constexpr uint8_t pair = Chip::version1 ? 1 : 15;
    static constexpr uint8_t advanced = 1;
    static constexpr uint8_t basic = 6;
    static constexpr uint8_t twin_a = ch32 ? 0 : 6;
    static constexpr uint8_t twin_b = ch32 ? 0 : 14;
    static constexpr uint32_t cr1_beyond = Chip::habits.cr1_kept;
    static constexpr uint8_t watcher = shared ? 1 : 3;
    static constexpr uint8_t ruler = 0;

    static constexpr uint8_t wave = wide ? 0 : 3;
    static constexpr uint8_t gate = wide ? 3 : ch32 ? wave : 1;
    static constexpr SimPinSel source_wave{'A', 3, Af::af1};
    static constexpr SimPinSel source_wave2{'A', 2, Af::af1};
    static constexpr SimPinSel source_gate = ch32 ? source_wave : SimPinSel{'A', 1, Af::af1};
    static constexpr SimPinSel source_1{'A', 0, Af::af1};
    static constexpr SimPinSel meter_1{'C', 6, Af::af2};
    static constexpr SimPinSel meter_2{'C', 7, Af::af2};
    static constexpr SimPinSel meter_3{'C', 8, Af::af2};
    static constexpr SimPinSel counter_1{'C', 6, shared ? Af::af2 : Af::af3};
    static constexpr SimPinSel counter_2{'C', 7, shared ? Af::af2 : Af::af3};
    static constexpr SimPinSel counter_etr{'A', 0, Af::af3};
    static constexpr SimPinSel pair_out{'A', 2, Af::af4};
    static constexpr SimPinSel pair_out_n{'A', 1, Af::af4};
    static constexpr SimPinSel pair_break{'A', 0, Af::af4};
    static constexpr SimPinSel break_drive{'A', 1};
    static constexpr SimPinSpeed speed = SimPinSpeed::very_high;

    static constexpr uint8_t inner_reader = Chip::version1 ? 0 : 15;
    static constexpr uint8_t inner_code = 1;
    static constexpr uint8_t inner_source = 0;
    static constexpr SimPinSel inner_pad = source_1;

    using Burst = SimDmaTx<1, std::conditional_t<wide, uint32_t, uint16_t>>;
    static constexpr uint8_t burst_request = Chip::template dma_request<meter>(SimTimerV1<Regs>::update_request);
    static constexpr bool may_write_reserved = false;

    static constexpr TimTrigger link(uint8_t slave, uint8_t master) {
        for (uint8_t k = 0; k < 16u; ++k) {
            if (Chip::master_of(slave, k) == master) {
                return tim_itr(k);
            }
        }
        return TimTrigger::ti1_edge;
    }
    static constexpr uint32_t timer_hz(uint8_t) { return Clock::hz; }

    static uint32_t cycles() { return static_cast<uint32_t>(SimBus::now()); }
    static void idle() { SimBus::idle(); }

    /// The first wire has a resistor to the supply, as one shared with an I2C.
    static inline bool pulled_up = false;

    using Console = SimConsole;
    static inline SimBench bench{};

    using Suite = TimerV1Suite<SimDesk>;

    static void power(const SimPace& pace, const SimDmaPace& dma) {
        Chip::reset(pace, dma);
        auto& s = Chip::template model<source>();
        auto& m = Chip::template model<meter>();
        auto& c = Chip::template model<counter>();
        auto& p = Chip::template model<pair>();
        route(source_wave, s.ch[wave]);
        route(source_wave2, s.ch[wave ^ 1u]);
        if constexpr (!ch32) {
            route(source_gate, s.ch[gate]);
        }
        route(source_1, s.ch[0]);
        route(meter_1, m.ch[0]);
        route(meter_2, m.ch[1]);
        // No manual says what an input reads with no pad held for it: high
        // here, which only a letter that relies on it would notice.
        route(meter_3, m.ch[2]);
        m.ch[2].seen = true;
        if constexpr (!shared) {
            route(counter_1, c.ch[0]);
            route(counter_2, c.ch[1]);
        }
        route(counter_etr, c.etr);
        route(pair_out, p.ch[0]);
        route(pair_out_n, p.chn[0]);
        route(pair_break, p.bkin[0]);
        SimPads::join({'A', 3}, {'C', 6});
        SimPads::join({'A', 2}, {'C', 7});
        SimPads::join({'A', 1}, {'A', 0});
        if constexpr (ch32) {
            SimPads::join({'A', 3}, {'A', 0});
        }
        if (pulled_up) {
            SimPads::lean(source_wave.name(), SimPull::up);
        }
        if constexpr (inner_reader != 0u) {
            s.feeds(inner_source, Chip::template model<inner_reader>(), 0, inner_code);
        }
        [&]<size_t... line>(std::index_sequence<line...>) {
            (SimBus::handler(static_cast<uint8_t>(40u + line), [] { Suite::isr(static_cast<uint8_t>(40u + line)); }), ...);
        }(std::make_index_sequence<40>{});
        SimDma::wire(1, 9);
        SimBus::handler(9, &Suite::dma_isr);
    }

private:
    static void route(const SimPinSel& at, SimSignal& signal) {
        SimPads::route(at.name(), static_cast<uint8_t>(at.function), signal);
    }
};

struct Core {
    const char* name;
    SimPace pace;
    SimDmaPace dma;
};
constexpr Core cores[] = {
    {"a register a cycle", {.access = 1}, {.beat = 2}},
    {"a Cortex-M's pace", {.access = 8, .jitter = 3, .latency = 6, .seed = 11}, {.beat = 2}},
    {"the same, another seed", {.access = 8, .jitter = 3, .latency = 6, .seed = 1234567}, {.beat = 4}},
    {"slow", {.access = 24, .jitter = 12, .latency = 40, .seed = 5}, {.beat = 2}},
    {"slower", {.access = 48, .seed = 9}, {.beat = 9, .jitter = 5}},
    {"slower than any of these chips", {.access = 200, .jitter = 50, .seed = 3}, {.beat = 2}},
};

std::string joined(const std::vector<std::string>& lines) {
    std::string all;
    for (const std::string& l : lines) {
        all += "  " + l + "\n";
    }
    return all;
}

template <typename Regs, bool shared = false, bool ch32 = false, bool wide = false>
void run_suite(std::span<const Core> on = cores, bool pulled_up = false) {
    using Desk = SimDesk<Regs, shared, ch32, wide>;
    Desk::pulled_up = pulled_up;
    if (Desk::bench.letters().empty()) {
        Desk::Suite::letters();
    }
    // As a board is given them, no power cycle between, on a console that takes
    // a board's time: a letter that prints while a timer it counts runs on, and
    // then reads it, fails here. A character lasts as many ticks as on the
    // fastest board, 250 MHz: fewer, and the console's ring has room again
    // after a wait, so that a print costs nothing.
    SUBCASE("the letters in a row, a line costing what it costs on a board") {
        Desk::power(cores[1].pace, cores[1].dma);
        SimConsole::take_time(250'000'000);
        for (const SimLetter& l : Desk::bench.letters()) {
            const SimScore s = Desk::bench.run(l);
            INFO(l.key << "\n" << s.text);
            CHECK(s.fail == 0u);
        }
        SimConsole::take_no_time();
        const auto broken = SimBus::take_breaches();
        INFO("breaches:\n" << joined(broken));
        CHECK(broken.empty());
    }
    for (const SimLetter& l : Desk::bench.letters()) {
        for (const Core& core : on) {
            const std::string name = std::string("[") + l.key + "] " + l.title + ", on a core: " + core.name;
            SUBCASE(name.c_str()) {
                Desk::power(core.pace, core.dma);
                const SimScore s = Desk::bench.run(l);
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

} // namespace

TEST_CASE("the suite of the timer, version 1, on the model") { run_suite<TimerV1Regs>(); }
TEST_CASE("the suite of the timer, version 2, on the model") { run_suite<TimerV2Regs>(); }
TEST_CASE("the suite of the timer, version 3, on the model") { run_suite<TimerV3Regs>(); }
TEST_CASE("the suite of the timer, version 1, on the model of a CH32's") { run_suite<TimerV1Regs, false, true>(); }
TEST_CASE("the same, version 1 of a CH32's, a pull-up on the first wire") {
    run_suite<TimerV1Regs, false, true>(cores, true);
}
TEST_CASE("the same, version 1, a pull-up on the first wire") {
    run_suite<TimerV1Regs>(std::span{cores}.subspan(1, 1), true);
}
TEST_CASE("the same, version 1, where the counter is the meter") {
    run_suite<TimerV1Regs, true>(std::span{cores}.subspan(1, 1));
}
TEST_CASE("the same, version 2, where the counter is the meter") {
    run_suite<TimerV2Regs, true>(std::span{cores}.subspan(1, 1));
}
TEST_CASE("the same, version 3, where the counter is the meter") {
    run_suite<TimerV3Regs, true>(std::span{cores}.subspan(1, 1));
}
// Version 2 has the output modes of channels 3 and 4 alone, and here the waves
// are on 1 and 2: letter n says so, and skips those and no others.
TEST_CASE("version 1, the meter of 32 bits, the waves from channel 1") { run_suite<TimerV1Regs, true, false, true>(); }
TEST_CASE("version 2, the meter of 32 bits, the waves from channel 1") { run_suite<TimerV2Regs, true, false, true>(); }
TEST_CASE("version 3, the meter of 32 bits, the waves from channel 1") { run_suite<TimerV3Regs, true, false, true>(); }
// What no desk has in a role.
TEST_CASE("an STM32G4 turns ARR into sixteenths by itself, and the period is the one asked for") {
    using Chip = SimTimers<TimerV2Regs>;
    using T3 = TimerV1<Chip, 3>;
    Chip::reset();
    Chip::model<3>().power_on(Chip::features(3), {.dithering_converts = true});
    T3::init();
    CHECK(T3::configure({.period = 999u * 16u + 5u, .dithering = true}));
    CHECK(T3::period() == 999u * 16u + 5u);
    CHECK(T3::configure({.period = 500, .auto_reload_preload = true}));
    CHECK(T3::period() == 500u);
    CHECK(SimBus::take_breaches().empty());
}
TEST_CASE("a slave mode is preloaded where SMSPE is: not on TIM12") {
    using Chip = SimTimers<TimerV2Regs>;
    Chip::reset();
    TimerV1<Chip, 12>::init();
    CHECK(!TimerV1<Chip, 12>::slave({.mode = TimSlaveMode::gated, .trigger = TimTrigger::ti1, .mode_preload = true}));
    CHECK(TimerV1<Chip, 12>::regs().SMCR == 0u);
}
TEST_CASE("the roles of that desk: words in the burst, and letter n's skip on version 2 alone") {
    const auto text_of_n = []<typename Regs>(std::type_identity<Regs>) {
        using Desk = SimDesk<Regs, true, false, true>;
        static_assert(TimerV1<typename Desk::Chip, Desk::meter>::counter_bits == 32u);
        if (Desk::bench.letters().empty()) {
            Desk::Suite::letters();
        }
        Desk::power(cores[1].pace, cores[1].dma);
        for (const SimLetter& l : Desk::bench.letters()) {
            if (l.key == 'n') {
                return Desk::bench.run(l);
            }
        }
        return SimScore{};
    };
    CHECK(text_of_n(std::type_identity<TimerV1Regs>{}).skipped == 0u);
    CHECK(text_of_n(std::type_identity<TimerV2Regs>{}).skipped == 1u);
    CHECK(text_of_n(std::type_identity<TimerV3Regs>{}).skipped == 0u);
}
