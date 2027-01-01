// The suite of ST's low-power timer, version 1b (test/st/lptim_v1b_suite.hpp),
// on the block's model (brio/host/sim_lptim_v1b.hpp): the letters a board
// runs, on both chips of the model - the inputs' source in CFGR2 and two
// instances, or in OR and one - under cores from one that polls a register in
// a cycle to one that takes two hundred. A letter must pass on all of them,
// and the driver must break no rule of the manual on the way: the model lists
// each one broken (SimBus::breaches()).
//
// After the suite, what no board can stage: an oscillator that stops, a
// write that never lands, a comparator's edge, an event at every instant of
// a read.

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include <string>
#include <utility>

#include "host/sim_lptim_v1b.hpp"
#include "../st/lptim_v1b_suite.hpp"
#include "../st/sim_bench.hpp"

using namespace brio;

namespace {

constexpr SimPinSel af1(char port, uint8_t pin) { return {port, pin, SimPinFunction::af1}; }

/// What the two desks share.
struct DeskParts {
    using Clock = SimClock<64'000'000>;
    static constexpr Clock clock{};
    static constexpr uint8_t timer = 1;

    static constexpr SimPinSel in1 = af1('A', 0);
    static constexpr SimPinSel in2 = af1('A', 1);
    static constexpr SimPinSel etr = af1('A', 2);
    static constexpr SimPinSel out = af1('A', 3);
    static constexpr bool has_etr = true;
    static constexpr uint8_t etr_timer = 1;
    static constexpr SimPull pull_up = SimPull::up;
    static constexpr SimPull pull_down = SimPull::down;
    static constexpr SimLptimV1bTrigger alarm = SimLptimV1bTrigger::alarm;
    static constexpr SimLptimV1bTrigger not_on_other = SimLptimV1bTrigger::only_first;
    static constexpr SimLptimV1bInput inner1 = SimLptimV1bInput::inner;
    static constexpr SimLptimV1bInput inner2 = SimLptimV1bInput::far;
    static constexpr SimLptimV1bInput inner_not_on_other = SimLptimV1bInput::far;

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
};

struct TwoDesk : DeskParts {
    using Chip = SimLptimV1b;
    static constexpr uint8_t other = 2;
    using Instances = std::integer_sequence<uint8_t, 1, 2>;
    static constexpr uint32_t inner_word = 0x31;   // IN1SEL 1, IN2SEL 3 (26.7.9)
    static inline SimBench bench{};
};

struct OneDesk : DeskParts {
    using Chip = SimLptimV1bG4;
    static constexpr uint8_t other = 0;
    using Instances = std::integer_sequence<uint8_t, 1>;
    static constexpr uint32_t inner_word = 0x23;   // both comparators, IN2's third (RM0440 33.7.9)
    static inline SimBench bench{};
};

using L1 = LptimV1b<SimLptimV1b, 1>;
using L2 = LptimV1b<SimLptimV1b, 2>;
using G1 = LptimV1b<SimLptimV1bG4, 1>;
using Flag = LptimV1bFlag;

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

template <typename Desk>
void run_all() {
    using Suite = LptimV1bSuite<Desk>;
    Suite::letters();
    for (const SimPace& pace : cores) {
        for (const SimLetter& l : Desk::bench.letters()) {
            CAPTURE(l.key);
            CAPTURE(pace.access);
            CAPTURE(pace.seed);
            Desk::Chip::reset(pace);
            SimBus::handler(LptimV1b<typename Desk::Chip, 1>::irq(), &Suite::timer_isr);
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
void run_in_a_row() {
    Desk::Chip::reset(cores[1]);
    SimBus::handler(LptimV1b<typename Desk::Chip, 1>::irq(), &LptimV1bSuite<Desk>::timer_isr);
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

TEST_CASE("the suite passes on every core, the inputs' source in CFGR2 and two instances") { run_all<TwoDesk>(); }

TEST_CASE("and with the source in OR and one instance") { run_all<OneDesk>(); }

TEST_CASE("the letters in a row, a line costing what it costs on a board") {
    run_in_a_row<TwoDesk>();
    run_in_a_row<OneDesk>();
}

// ---- what no board stages ------------------------------------------------------------

TEST_CASE("a kernel clock that stands still: no filter, no write that lands, every wait bounded") {
    SimLptimV1b::reset({.access = 1});
    L1::init();
    L1::kernel_clock(SimLptimClock::stopped);
    CHECK_FALSE(L1::kernel_clock_running());
    CHECK_FALSE(L1::configure({.clock_filter = LptimFilter::samples2}));
    CHECK_FALSE(L1::configure({.trigger_filter = LptimFilter::samples2}));
    CHECK(L1::configure({}));
    CHECK_FALSE(LptimV1bPeriodicTick<L1>::setup(LptimPrescaler::div1, 9));
    CHECK((static_cast<uint32_t>(L1::regs().CR) & LptimV1bRegs::Cr::cntstrt) == 0u);
    L1::reset();
    CHECK_FALSE((LptimV1bPwm<L1, 99>::setup()));
    L1::reset();

    // The crystal stops under a PWM: a duty waits its bound once, and stores
    // nothing.
    using Pwm = LptimV1bPwm<L1, 99>;
    L1::kernel_clock(SimLptimClock::lse);
    REQUIRE(Pwm::setup());
    REQUIRE(Pwm::duty(40));
    SimLptimV1b::kernel_clock<1>(SimLptimClock::stopped);
    CHECK_FALSE(Pwm::duty(60));
    CHECK(Pwm::duty() == 40);
    CHECK(SimBus::breaches().empty());

    // It stops between the autoreload and the compare.
    L1::reset();
    L1::kernel_clock(SimLptimClock::lse);
    REQUIRE(lptim_v1b_bring_up<L1>({}, 9));
    SimLptimV1b::kernel_clock<1>(SimLptimClock::stopped);
    REQUIRE(L1::set_cmp(5));
    CHECK_FALSE(L1::wait_cmp_ok());
}

TEST_CASE("Input1 as the clock with every oscillator stopped") {
    using In1 = StLptimPad<SimLptimV1b, TwoDesk::in1>;
    const auto edges = [](uint32_t n) {
        for (uint32_t i = 0; i < n; ++i) {
            In1::claim_input(SimPull::up);
            SimBus::advance(5'000);
            In1::claim_input(SimPull::down);
            SimBus::advance(5'000);
        }
    };
    SimLptimV1b::reset({.access = 4});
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
        REQUIRE(LptimV1bPulseCounter<L1>::setup_external(p));
        CHECK(SimBus::accesses() - before < 100u);
        CHECK_FALSE(L1::arr_ok());
        edges(20);
        CHECK(L1::arr_ok());
        CHECK(L1::count() == uint16_t{15});
    }
    // The autoreload, the compare and the interrupt land with the edges too: ten counts a
    // period after the five lost.
    L1::reset();
    SimBus::enable(L1::irq());
    REQUIRE(lptim_v1b_bring_up<L1>({.clock = LptimClockSource::external_input1, .interrupts = Flag::arrm}, 9, 4));
    REQUIRE(L1::start_continuous());
    edges(14);
    CHECK((served & Flag::arrm) == 0u);
    CHECK((L1::cmp_ok() && (L1::status() & Flag::cmpm) != 0u));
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
    SimLptimV1b::reset({.access = 4});
    L1::init();
    L1::enable();
    CHECK_FALSE((LptimV1bPwm<L1, 99>::setup()));
    CHECK_FALSE(LptimV1bPeriodicTick<L1>::setup(LptimPrescaler::div1, 9));
    CHECK_FALSE(LptimV1bCounter<L1>::setup());
    CHECK_FALSE(LptimV1bPulseCounter<L1>::setup_external());
    CHECK_FALSE(LptimV1bPulseCounter<L1>::setup_sampled());
    CHECK_FALSE(LptimV1bTimeout<L1>::setup(SimLptimV1bTrigger::alarm, LptimTriggerEdge::rising, 40));
    CHECK_FALSE(LptimV1bEncoder<L1>::setup(99));
    CHECK_FALSE(SimLptimV1b::model<1>().running());
    CHECK(SimBus::breaches().empty());
}

TEST_CASE("a trigger inside the chip, by its own row alone") {
    const auto each = []<typename L, typename Chip>(SimLptimV1bTrigger row) {
        Chip::reset({.access = 4});
        L::init();
        L::kernel_clock(SimLptimClock::lse);
        REQUIRE(lptim_v1b_bring_up<L>({.trigger = row, .trigger_edge = LptimTriggerEdge::rising}, 0xFFFF));
        REQUIRE(L::start_continuous());
        SimBus::advance(20'000);
        auto& m = Chip::template model<1>();
        m.trigger(3, true);
        SimBus::advance(20'000);
        CHECK_FALSE(m.running());
        m.trigger(static_cast<uint8_t>(row), true);
        SimBus::advance(20'000);
        CHECK(m.running());
        CHECK((L::status() & Flag::exttrig) != 0u);
    };
    each.operator()<L1, SimLptimV1b>(SimLptimV1bTrigger::alarm);
    each.operator()<L1, SimLptimV1b>(SimLptimV1bTrigger::only_first);
    each.operator()<G1, SimLptimV1bG4>(SimLptimV1bTrigger::only_first);
    each.operator()<G1, SimLptimV1bG4>(SimLptimV1bTrigger::high);
    CHECK_FALSE(L1::config_valid({.trigger = SimLptimV1bTrigger::high, .trigger_edge = LptimTriggerEdge::both}));
}

TEST_CASE("an input inside the chip is counted, and the encoder takes two") {
    const auto each = []<typename L, typename Chip>(SimLptimV1bInput source) {
        Chip::reset({.access = 4});
        L::init();
        L::kernel_clock(SimLptimClock::pclk);
        auto& m = Chip::template model<1>();
        const auto level = [&m, source](bool on) {
            m.internal_input(static_cast<uint8_t>(source), on);
            SimBus::advance(100);
        };
        for (const bool clocked : {false, true}) {
            L::reset();
            using Pulses = LptimV1bPulseCounter<L>;
            REQUIRE((clocked ? Pulses::setup_external(LptimClockPolarity::rising, source)
                             : Pulses::setup_sampled(LptimClockPolarity::rising, source)));
            SimBus::advance(100);
            for (uint8_t i = 0; i < 12u; ++i) {
                level(true);
                level(false);
            }
            CHECK(L::count_raw() == (clocked ? 12u - Pulses::documented_lost_edges : 12u));
        }
        // One input moves, the other low: Input1 rising counts up, Input2
        // rising counts down (table 144).
        L::reset();
        REQUIRE(LptimV1bEncoder<L>::setup(99, LptimClockPolarity::both, source, SimLptimV1bInput::pad));
        SimBus::advance(100);
        level(true);
        CHECK(LptimV1bEncoder<L>::position() == uint16_t{1});
        level(false);
        CHECK(LptimV1bEncoder<L>::position() == uint16_t{0});
        L::reset();
        REQUIRE(LptimV1bEncoder<L>::setup(99, LptimClockPolarity::both, SimLptimV1bInput::pad, source));
        SimBus::advance(100);
        level(true);
        CHECK(LptimV1bEncoder<L>::position() == uint16_t{99});
    };
    for (const SimLptimV1bInput source : {SimLptimV1bInput::inner, SimLptimV1bInput::far}) {
        each.operator()<L1, SimLptimV1b>(source);
        each.operator()<G1, SimLptimV1bG4>(source);
    }
    CHECK(SimBus::breaches().empty());
}

TEST_CASE("a time-out fed from inside the chip") {
    using Watch = LptimV1bTimeout<L1>;
    SimLptimV1b::reset({.access = 4});
    L1::init();
    L1::kernel_clock(SimLptimClock::lse);
    REQUIRE(Watch::setup(SimLptimV1bTrigger::alarm, LptimTriggerEdge::rising, 40));
    SimBus::advance(200'000);
    CHECK_FALSE(Watch::expired());
    SimLptimV1b::model<1>().trigger(static_cast<uint8_t>(SimLptimV1bTrigger::alarm), true);
    SimBus::advance(200'000);
    CHECK(Watch::expired());
    CHECK(SimBus::breaches().empty());
}

TEST_CASE("an instance the chip has not got takes no configuration") {
    CHECK(lptim_v1b_config_valid<SimLptimV1b>(2, {}));
    CHECK_FALSE(lptim_v1b_config_valid<SimLptimV1b>(3, {}));
    CHECK_FALSE(lptim_v1b_config_valid<SimLptimV1bG4>(2, {}));
}

TEST_CASE("no flag that does not exist is cleared") {
    SimLptimV1b::reset({.access = 4});
    L1::init();
    L1::clear_flags_raw(0xFFFF'FFFFu);
    CHECK(L1::clear_flags(0xFFFF'FFFFu));
    CHECK(SimBus::breaches().empty());
}

TEST_CASE("the counter with a configuration of the program's own") {
    SimLptimV1b::reset({.access = 4});
    static uint32_t served;
    served = 0;
    using Counter = LptimV1bCounter<L1>;
    SimBus::handler(L1::irq(), [] { served |= Counter::isr(); });
    SimBus::enable(L1::irq());
    L1::init();
    L1::kernel_clock(SimLptimClock::lse);
    // The trigger starts it, its interrupt beside the counter's own.
    REQUIRE(Counter::setup(LptimPrescaler::div2, {.trigger = SimLptimV1bTrigger::alarm,
                                                  .trigger_edge = LptimTriggerEdge::rising,
                                                  .interrupts = Flag::exttrig}));
    CHECK(L1::interrupts() == (Flag::exttrig | Flag::arrm));
    SimBus::advance(40'000);
    CHECK(served == 0u);
    SimLptimV1b::model<1>().trigger(1, true);
    SimBus::advance(40'000);
    CHECK(served == Flag::exttrig);
    CHECK(SimBus::entries(L1::irq()) == 1u);
    CHECK(Counter::laps() == 0u);
    CHECK(Counter::count32().value_or(0) >= 5u);
    CHECK(Counter::count32().value_or(99) <= 12u);
    CHECK(SimBus::breaches().empty());
}

TEST_CASE("the interrupt's body costs two reads, and one write for each kind of flag to clear") {
    SimLptimV1b::reset({.access = 4});
    L1::init();
    L1::kernel_clock(SimLptimClock::lse);
    REQUIRE(LptimV1bPeriodicTick<L1>::setup(LptimPrescaler::div1, 9));
    HostPlatform::in_isr = true;
    // ARROK stands from the bring-up, its interrupt not enabled.
    uint64_t before = SimBus::accesses();
    CHECK(L1::isr() == 0u);
    CHECK(SimBus::accesses() - before == 3u);
    before = SimBus::accesses();
    CHECK(L1::isr() == 0u);
    CHECK(SimBus::accesses() - before == 2u);
    SimBus::advance(60'000);
    before = SimBus::accesses();
    CHECK(L1::isr() == Flag::arrm);
    CHECK(SimBus::accesses() - before <= 4u);
    CHECK(L1::clear_flags(Flag::all));
    HostPlatform::in_isr = false;
    CHECK(SimBus::breaches().empty());
}

TEST_CASE("count32() is right whatever falls between its reads") {
    // The counter's wrap brought near, and the read begun at every distance
    // from it, with the vector running and masked.
    using Counter = LptimV1bCounter<L1>;
    for (const bool masked : {false, true}) {
        for (uint32_t phase = 0; phase < 60u; ++phase) {
            SimLptimV1b::reset({.access = 97, .jitter = 60, .entry = 40, .seed = phase + 1u});
            SimBus::handler(L1::irq(), [] { (void)Counter::isr(); });
            SimBus::enable(L1::irq());
            L1::init();
            L1::kernel_clock(SimLptimClock::pclk);
            REQUIRE(Counter::setup(LptimPrescaler::div128));
            SimBus::advance(65'000u * 128u);
            while (SimLptimV1b::model<1>().count() < 0xFFFEu) {
                SimBus::advance(8);
            }
            SimBus::advance(phase * 8u);
            [[maybe_unused]] std::optional<SimGuard> guard;
            if (masked) {
                guard.emplace();
            }
            const uint32_t low = SimLptimV1b::model<1>().count();
            const auto n = Counter::count32();
            const uint32_t high = SimLptimV1b::model<1>().count();
            if (n) {
                CHECK(*n >= (low >= 0xFF00u ? low : 0x1'0000u + low));
                CHECK(*n <= (high >= 0xFF00u ? high : 0x1'0000u + high));
            }
        }
    }
}

TEST_CASE("release() leaves the pads analog") {
    SimLptimV1b::reset({.access = 4});
    using Out = StLptimPad<SimLptimV1b, DeskParts::out>;
    using In = StLptimPad<SimLptimV1b, DeskParts::in1>;
    Out::claim(SimPinSpeed::high, true);
    CHECK(SimPads::mode({'A', 3}) == SimPadMode::function);
    In::claim_input(SimPull::up);
    CHECK(SimPads::mode({'A', 0}) == SimPadMode::function);
    Out::release();
    In::release();
    CHECK(SimPads::mode({'A', 3}) == SimPadMode::analog);
    CHECK(SimPads::mode({'A', 0}) == SimPadMode::analog);
}

TEST_CASE("the model names what the manual forbids") {
    SimLptimV1b::reset({.access = 1});
    auto& r = L1::regs();
    const auto one = [](const char* part) {
        const auto all = SimBus::take_breaches();
        return all.size() == 1u && all.front().find(part) != std::string::npos;
    };
    (void)static_cast<uint32_t>(r.CR);
    CHECK(one("bus clock closed"));
    L1::init();
    r.CMP = 5;
    CHECK(one("enabled side"));
    r.CR = 2;
    CHECK(one("discards"));
    r.IER = Flag::arrm;
    r.CR = 1;
    r.IER = Flag::arrm | Flag::up;
    CHECK(one("ENABLE"));
    r.CFGR2 = 1;
    CHECK(one("ENABLE"));
    r.CMP = 9;
    r.CMP = 10;
    CHECK(one("the compare value"));
    SimBus::advance(100);
    r.ICR = Flag::cmpok;
    CHECK(one("outside the handler"));
    HostPlatform::in_isr = true;
    r.ARR = 3;
    r.CR = 1u | 4u;
    SimBus::advance(200);
    r.ICR = Flag::arrm;
    CHECK(one("before the others"));
    HostPlatform::in_isr = false;
    r.CR = 0;
    CHECK(one("ENABLE cleared"));
}
