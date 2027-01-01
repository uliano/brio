// The suite of ST's low-power timer, version 2a (test/st/lptim_v2a_suite.hpp),
// on the block's model (brio/host/sim_lptim_v2a.hpp): the letters a board
// runs, on a machine of three instances, under cores from one that polls a
// register in a cycle to one that takes two hundred. A letter must pass on
// all of them, and the driver must break no rule of the manual on the way:
// the model lists each one broken (SimBus::breaches()).
//
// After the suite, what no board can stage: an oscillator that stops, a
// write that never lands, a comparator's edge, an event at every instant of
// a read.

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include <string>
#include <utility>

#include "host/sim_lptim_v2a.hpp"
#include "../st/lptim_v2a_suite.hpp"
#include "../st/sim_bench.hpp"

using namespace brio;

namespace {

constexpr SimPinSel af1(char port, uint8_t pin) { return {port, pin, SimPinFunction::af1}; }

struct SimDesk {
    using Chip = SimLptimV2a;
    using Clock = SimClock<64'000'000>;
    static constexpr Clock clock{};
    static constexpr uint8_t timer = 1;
    static constexpr uint8_t other = 2;
    static constexpr uint8_t plain = 3;
    using Instances = std::integer_sequence<uint8_t, 1, 2, 3>;

    static constexpr SimPinSel in1 = af1('A', 0);
    static constexpr SimPinSel in2 = af1('A', 1);
    static constexpr uint8_t out_channel = 1;
    static constexpr SimPinSel out = af1('A', 4);
    static constexpr bool has_etr = true;
    static constexpr uint8_t etr_timer = 2;
    static constexpr SimPinSel etr = af1('B', 2);
    static constexpr SimPull pull_up = SimPull::up;
    static constexpr SimPull pull_down = SimPull::down;
    static constexpr SimLptimTrigger alarm = SimLptimTrigger::alarm;
    static constexpr SimLptimTrigger not_on_other = SimLptimTrigger::only_first;
    static constexpr SimLptimCapture2 capture_lse = SimLptimCapture2::lse;
    static constexpr SimLptimCapture2 capture_lsi = SimLptimCapture2::lsi;

    static bool lse_up() { return true; }
    static bool lsi_up() { return true; }
    static bool hsi16_up() { return true; }

    static uint32_t cycles() { return static_cast<uint32_t>(SimBus::now()); }
    /// A turn of a wait is a microsecond, so that the long ones cost the PC
    /// little.
    static void idle() { SimBus::advance(64); }
    static bool pending(uint8_t line) { return SimBus::pending(line); }
    static void clear_pending(uint8_t line) { SimBus::clear_pending(line); }

    using Console = SimConsole;
    static inline SimBench bench{};

    static void power(const SimPace& pace);
};

/// The same machine with the output on channel 1 and no external trigger's
/// pad, and an instance without channels nowhere: a smaller board.
struct SmallDesk : SimDesk {
    static constexpr uint8_t plain = 0;
    static constexpr uint8_t out_channel = 0;
    static constexpr SimPinSel out = af1('A', 3);
    static constexpr bool has_etr = false;
    static inline SimBench bench{};
};

using Suite = LptimV2aSuite<SimDesk>;
using SmallSuite = LptimV2aSuite<SmallDesk>;
using L1 = LptimV2a<SimLptimV2a, 1>;
using L2 = LptimV2a<SimLptimV2a, 2>;
using L3 = LptimV2a<SimLptimV2a, 3>;
using Flag = LptimV2aFlag;

void SimDesk::power(const SimPace& pace) {
    SimLptimV2a::reset(pace);
    SimBus::handler(L1::irq(), &Suite::timer_isr);
}

constexpr SimPace cores[] = {
    {.access = 1},                                             // a register a cycle
    {.access = 8, .jitter = 3, .latency = 6, .seed = 11},      // a Cortex-M's pace
    {.access = 8, .jitter = 3, .latency = 6, .seed = 1234567},
    {.access = 24, .jitter = 12, .latency = 40, .seed = 5},
    {.access = 48, .seed = 9},
    {.access = 200, .jitter = 50, .seed = 3},                  // slower than one count in ten of the crystal's
};

std::string joined(const std::vector<std::string>& lines) {
    std::string all;
    for (const std::string& l : lines) {
        all += "  " + l + "\n";
    }
    return all;
}

template <typename Desk, typename S>
void run_all(void (*vector)()) {
    S::letters();
    for (const SimPace& pace : cores) {
        for (const SimLetter& l : Desk::bench.letters()) {
            CAPTURE(l.key);
            CAPTURE(pace.access);
            CAPTURE(pace.seed);
            Desk::power(pace);
            SimBus::handler(L1::irq(), vector);
            const SimScore s = Desk::bench.run(l);
            CHECK_MESSAGE(s.fail == 0, s.text);
            CHECK(s.pass + s.skipped > 0);
            const auto broken = SimBus::take_breaches();
            CHECK_MESSAGE(broken.empty(), joined(broken));
        }
    }
}

/// As a board is given the letters: one after another, again, and backwards,
/// no power cycle between, and a console that takes a board's time. A letter
/// that prints between an event's source under way and what it counts of it
/// fails here.
template <typename Desk>
void run_in_a_row(void (*vector)()) {
    Desk::power(cores[1]);
    SimBus::handler(L1::irq(), vector);
    SimConsole::take_time(Desk::Clock::hz);
    const auto& all = Desk::bench.letters();
    std::vector<SimLetter> order(all.begin(), all.end());
    order.insert(order.end(), all.begin(), all.end());
    order.insert(order.end(), all.rbegin(), all.rend());
    for (const SimLetter& l : order) {
        CAPTURE(l.key);
        const SimScore s = Desk::bench.run(l);
        CHECK_MESSAGE(s.fail == 0, s.text);
    }
    SimConsole::take_no_time();
    const auto broken = SimBus::take_breaches();
    CHECK_MESSAGE(broken.empty(), joined(broken));
}

} // namespace

TEST_CASE("the suite passes on every core") { run_all<SimDesk, Suite>(&Suite::timer_isr); }

TEST_CASE("and with the output on channel 1, no trigger's pad and no instance without channels") {
    run_all<SmallDesk, SmallSuite>(&SmallSuite::timer_isr);
}

TEST_CASE("the letters in a row, a line costing what it costs on a board") {
    run_in_a_row<SimDesk>(&Suite::timer_isr);
    run_in_a_row<SmallDesk>(&SmallSuite::timer_isr);
}

// ---- what the arithmetic says ------------------------------------------------------

TEST_CASE("the capture's offset is table 541's") {
    constexpr uint8_t table[8][4] = {{2, 7, 9, 13}, {3, 5, 6, 8}, {2, 3, 4, 5}, {2, 2, 3, 3},
                                     {2, 2, 2, 2},  {2, 2, 2, 2}, {2, 2, 2, 2}, {2, 2, 2, 2}};
    for (uint8_t p = 0; p < 8u; ++p) {
        for (uint8_t f = 0; f < 4u; ++f) {
            CHECK(lptim_capture_offset(static_cast<LptimPrescaler>(p), static_cast<LptimFilter>(f)) == table[p][f]);
        }
    }
}

TEST_CASE("the compare of a duty stays under the period") {
    CHECK(lptim_pwm_compare(99, 0) == 98);
    CHECK(lptim_pwm_compare(99, 1) == 98);
    CHECK(lptim_pwm_compare(99, 25) == 74);
    CHECK(lptim_pwm_compare(99, 98) == 1);
    CHECK(lptim_pwm_compare(99, 99) == 0);
    CHECK(lptim_pwm_compare(99, 65535) == 0);
}

TEST_CASE("the one-shot erratum's reach: an odd repetition, a bus slower than the kernel clock, a short period") {
    CHECK(lptim_one_shot_safe(1, 0, 2, 32'000'000, 1'000'000));       // even
    CHECK(lptim_one_shot_safe(1, 0, 1, 32'000'000, 32'000'000));      // as fast
    CHECK_FALSE(lptim_one_shot_safe(100, 15, 1, 32'000'000, 1'000'000));
    CHECK_FALSE(lptim_one_shot_safe(15, 100, 1, 32'000'000, 1'000'000));
    CHECK(lptim_one_shot_safe(16, 16, 1, 32'000'000, 1'000'000));     // KER / (2 x APB) = 16
}

TEST_CASE("the counter's rate") {
    CHECK(lptim_counter_hz(32'768, LptimPrescaler::div1) == 32'768);
    CHECK(lptim_counter_hz(32'768, LptimPrescaler::div32) == 1'024);
    CHECK(lptim_counter_hz(64'000'000, LptimPrescaler::div128) == 500'000);
}

// ---- what no board stages ------------------------------------------------------------

TEST_CASE("a kernel clock that stands still: no filter, no write that lands, every wait bounded") {
    SimDesk::power({.access = 1});
    L1::init();
    L1::kernel_clock(SimLptimClock::stopped);
    CHECK_FALSE(L1::kernel_clock_running());
    CHECK_FALSE(L1::configure({.clock_filter = LptimFilter::samples2}));
    CHECK_FALSE(L1::configure({.trigger_filter = LptimFilter::samples2}));
    CHECK_FALSE(LptimV2aPeriodicTick<L1>::setup(LptimPrescaler::div1, 9));
    L1::reset();
    CHECK_FALSE(LptimV2aPeriodicTick<L1>::setup(LptimPrescaler::div1, 9, false));
    CHECK((static_cast<uint32_t>(L1::regs().CR) & LptimV2aRegs::Cr::cntstrt) == 0u);
    L1::reset();
    CHECK_FALSE((LptimV2aPwm<L1, 0, 99>::setup()));
    L1::reset();

    // The crystal stops under a PWM: a duty waits its bound once, and stores
    // nothing.
    using Pwm = LptimV2aPwm<L1, 0, 99>;
    L1::kernel_clock(SimLptimClock::lse);
    REQUIRE(Pwm::setup());
    REQUIRE(Pwm::duty(40));
    SimLptimV2a::kernel_clock<1>(SimLptimClock::stopped);
    CHECK_FALSE(Pwm::duty(60));
    CHECK(Pwm::duty() == 40);
    CHECK(SimBus::breaches().empty());
}

TEST_CASE("Input1 as the clock with every oscillator stopped") {
    using In1 = StLptimPad<SimLptimV2a, SimDesk::in1>;
    const auto edges = [](uint32_t n) {
        for (uint32_t i = 0; i < n; ++i) {
            In1::claim_input(SimPull::up);
            SimBus::advance(5'000);
            In1::claim_input(SimPull::down);
            SimBus::advance(5'000);
        }
    };
    SimDesk::power({.access = 4});
    static uint32_t served;
    served = 0;
    SimBus::handler(L1::irq(), [] { served |= L1::isr(); });
    In1::claim_input(SimPull::down);
    SimBus::advance(5'000);
    L1::init();
    L1::kernel_clock(SimLptimClock::stopped);
    for (const LptimClockPolarity p : {LptimClockPolarity::rising, LptimClockPolarity::falling}) {
        // The answer comes before the first edge, and at once: no wait's bound.
        L1::reset();
        const uint64_t before = SimBus::accesses();
        REQUIRE(LptimV2aCounter<L1>::setup(LptimPrescaler::div1,
                                           {.clock = LptimClockSource::external_input1, .clock_polarity = p}));
        CHECK(SimBus::accesses() - before < 100u);
        CHECK_FALSE(L1::arr_ok());
        edges(20);
        CHECK(L1::arr_ok());
        CHECK(L1::count() == uint16_t{15});
    }
    // The autoreload and the interrupt's enable land with the edges too: ten counts a
    // period after the five lost.
    L1::reset();
    SimBus::enable(L1::irq());
    REQUIRE(lptim_bring_up<L1>({.clock = LptimClockSource::external_input1}, Flag::arrm, 9));
    REQUIRE(L1::start_continuous());
    edges(14);
    CHECK((served & Flag::arrm) == 0u);
    edges(1);
    CHECK((served & Flag::arrm) != 0u);
    CHECK(L1::count() == uint16_t{0});
    In1::release();
    // The filters are sampled by an internal clock.
    L1::reset();
    CHECK_FALSE(L1::configure({.clock = LptimClockSource::external_input1, .clock_filter = LptimFilter::samples2}));
    CHECK(SimBus::breaches().empty());
}

TEST_CASE("setup() of every task refuses a timer already enabled") {
    SimDesk::power({.access = 4});
    L1::init();
    L1::enable();
    CHECK_FALSE((LptimV2aPwm<L1, 1, 99>::setup()));
    CHECK_FALSE(LptimV2aPeriodicTick<L1>::setup(LptimPrescaler::div1, 9));
    CHECK_FALSE(LptimV2aCounter<L1>::setup());
    CHECK_FALSE((LptimV2aCapture<L1, 0>::setup(LptimPrescaler::div1)));
    CHECK_FALSE(LptimV2aEncoder<L1>::setup(99));
    CHECK_FALSE(SimLptimV2a::model<1>().running());
    CHECK(SimBus::breaches().empty());
}

TEST_CASE("setup() of every task refuses a channel already taken") {
    SimDesk::power({.access = 4});
    L1::init();
    REQUIRE(L1::channel(0, {}));
    REQUIRE(L1::channel(1, {}));
    CHECK_FALSE((LptimV2aPwm<L1, 0, 99>::setup()));
    CHECK_FALSE((LptimV2aPwm<L1, 1, 99>::setup()));
    CHECK_FALSE((LptimV2aCapture<L1, 1>::setup(LptimPrescaler::div1)));
    CHECK_FALSE(lptim_bring_up<L1>({}, 0u, 99, LptimChannelConfig{}));
    CHECK_FALSE(lptim_bring_up<L1>({}, 0u, 99, std::nullopt, LptimChannelConfig{}));
    CHECK_FALSE(L1::enabled());
}

TEST_CASE("the checked selection of the kernel clock gives the rate it knows") {
    SimDesk::power({.access = 4});
    L1::init();
    CHECK(L1::kernel_clock<SimLptimClock::pclk>(SimDesk::clock) == 64'000'000);
    CHECK(L1::kernel_clock_code() == static_cast<uint8_t>(SimLptimClock::pclk));
    CHECK(L1::kernel_clock<SimLptimClock::lsi>(SimDesk::clock) == 0);
    CHECK(L1::kernel_clock_code() == static_cast<uint8_t>(SimLptimClock::lsi));
}

TEST_CASE("the table is told of an output before it drives, and of nothing else") {
    SimDesk::power({.access = 4});
    L1::init();
    REQUIRE(L1::channel(0, {.capture = true}));
    REQUIRE(L1::channel(1, {.enable = false}));
    CHECK(SimLptimV2a::announced[0] == 0);
    CHECK(SimLptimV2a::announced[1] == 0);
    L1::reset();
    REQUIRE(L1::channel(1, {}));
    CHECK(SimLptimV2a::announced[0] == 0);
    CHECK(SimLptimV2a::announced[1] == 1);
}

TEST_CASE("a trigger inside the chip, by its own row alone") {
    SimDesk::power({.access = 4});
    L1::init();
    L1::kernel_clock(SimLptimClock::lse);
    for (const auto row : {SimLptimTrigger::alarm, SimLptimTrigger::only_first}) {
        L1::reset();
        REQUIRE(lptim_bring_up<L1>({.trigger = row, .trigger_edge = LptimTriggerEdge::rising}, 0u, 0xFFFF));
        REQUIRE(L1::start_continuous());
        SimBus::advance(20'000);
        SimLptimV2a::model<1>().trigger(3, true);
        SimBus::advance(20'000);
        CHECK_FALSE(SimLptimV2a::model<1>().running());
        SimLptimV2a::model<1>().trigger(static_cast<uint8_t>(row), true);
        SimBus::advance(20'000);
        CHECK(SimLptimV2a::model<1>().running());
        CHECK((L1::status() & Flag::exttrig) != 0u);
    }
}

TEST_CASE("the trigger's interrupt") {
    SimDesk::power({.access = 4});
    static uint32_t served;
    served = 0;
    SimBus::handler(L1::irq(), [] { served |= L1::isr(); });
    SimBus::enable(L1::irq());
    L1::init();
    L1::kernel_clock(SimLptimClock::lse);
    REQUIRE(lptim_bring_up<L1>({.trigger = SimLptimTrigger::alarm, .trigger_edge = LptimTriggerEdge::rising},
                               Flag::exttrig, 0xFFFF));
    REQUIRE(L1::start_continuous());
    SimBus::advance(20'000);
    CHECK(served == 0u);
    SimLptimV2a::model<1>().trigger(1, true);
    SimBus::advance(20'000);
    CHECK(served == Flag::exttrig);
    CHECK(SimBus::entries(L1::irq()) == 1u);
}

TEST_CASE("the counter carries its own flag alone") {
    using Counter = LptimV2aCounter<L1>;
    SimDesk::power({.access = 4});
    static uint32_t served;
    served = 0;
    SimBus::handler(L1::irq(), [] { served |= Counter::isr(); });
    SimBus::enable(L1::irq());
    L1::init();
    L1::kernel_clock(SimLptimClock::lse);
    REQUIRE(Counter::setup());
    REQUIRE(L1::interrupts(Flag::cmp1ok, true));
    REQUIRE(L1::wait_dier_ok());
    REQUIRE(L1::set_compare(0, 1'000));
    REQUIRE(SimBus::entries(L1::irq()) == 0u);
    SimBus::advance(20'000);
    CHECK(served == Flag::cmp1ok);
    CHECK(Counter::laps() == 0u);
    CHECK(Counter::count32().value_or(0xFFFF'FFFFu) < 0x10000u);
}

TEST_CASE("the interrupt's body costs two reads, and one write when there is something to clear") {
    SimDesk::power({.access = 4});
    L1::init();
    L1::kernel_clock(SimLptimClock::lse);
    REQUIRE(LptimV2aPeriodicTick<L1>::setup(LptimPrescaler::div1, 9));
    uint64_t before = SimBus::accesses();
    CHECK(L1::isr() == 0u);
    CHECK(SimBus::accesses() - before == 2u);
    SimBus::advance(60'000);
    before = SimBus::accesses();
    CHECK(L1::isr() == Flag::arrm);
    CHECK(SimBus::accesses() - before == 3u);
    CHECK(SimBus::breaches().empty());
}

TEST_CASE("count32() is right whatever falls between its reads") {
    // The counter on the crystal, its wrap brought near, and the read begun
    // at every distance from it, with the vector running and masked.
    using Counter = LptimV2aCounter<L1>;
    for (const bool masked : {false, true}) {
        for (uint32_t phase = 0; phase < 60u; ++phase) {
            SimDesk::power({.access = 97, .jitter = 60, .entry = 40, .seed = phase + 1u});
            SimBus::handler(L1::irq(), [] { (void)Counter::isr(); });
            SimBus::enable(L1::irq());
            L1::init();
            L1::kernel_clock(SimLptimClock::pclk);
            REQUIRE(Counter::setup(LptimPrescaler::div128));
            SimBus::advance(65'000u * 128u);
            while (SimLptimV2a::model<1>().count() < 0xFFFEu) {
                SimBus::advance(8);
            }
            SimBus::advance(phase * 8u);
            {
                [[maybe_unused]] std::optional<SimGuard> guard;
                if (masked) {
                    guard.emplace();
                }
                const uint32_t low = SimLptimV2a::model<1>().count();
                const auto n = Counter::count32();
                const uint32_t high = SimLptimV2a::model<1>().count();
                const uint32_t least = low >= 0xFF00u ? low : 0x1'0000u + low;
                const uint32_t most = high >= 0xFF00u ? high : 0x1'0000u + high;
                if (n) {
                    CHECK(*n >= least);
                    CHECK(*n <= most);
                }
            }
        }
    }
}

TEST_CASE("release() leaves the pads analog") {
    SimDesk::power({.access = 4});
    using Out = StLptimPad<SimLptimV2a, SimDesk::out>;
    using In = StLptimPad<SimLptimV2a, SimDesk::in1>;
    Out::claim();
    In::claim_input(SimPull::up);
    CHECK(SimPads::mode({'A', 4}) == SimPadMode::function);
    CHECK(SimPads::mode({'A', 0}) == SimPadMode::function);
    Out::release();
    In::release();
    CHECK(SimPads::mode({'A', 4}) == SimPadMode::analog);
    CHECK(SimPads::mode({'A', 0}) == SimPadMode::analog);
}

TEST_CASE("the model names what the manual forbids") {
    SimDesk::power({.access = 1});
    auto& r = L1::regs();
    const auto one = [](const char* part) {
        const auto all = SimBus::take_breaches();
        return all.size() == 1u && all.front().find(part) != std::string::npos;
    };
    (void)static_cast<uint32_t>(r.CR);
    CHECK(one("bus clock closed"));
    L1::init();
    r.ARR = 5;
    CHECK(one("enabled side"));
    r.CR = 4;
    CHECK(one("discards"));
    r.CR = 1;
    r.CFGR = 1u << 9;
    CHECK(one("ENABLE"));
    r.DIER = 1;
    r.DIER = 2;
    CHECK(one("DIER"));
    SimBus::advance(100);
    r.ARR = 9;
    r.ARR = 10;
    CHECK(one("ARR"));
    SimBus::advance(100);
    r.CR = 1u | 8u | 16u;
    CHECK(one("RSTARE"));
    r.CR = 1u | 8u;
    CHECK(one("pending"));
    SimBus::advance(100);
    r.CR = 0;
    CHECK(one("ENABLE cleared"));
    r.CFGR = 3u << 1;
    CHECK(one("CKPOL"));
    CHECK(static_cast<uint32_t>(L3::channels) == 0u);
    L3::init();
    L3::regs().CCMR1 = 2;
    CHECK(one("without channels"));
}
