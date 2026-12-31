// The suite of ST's analog comparator, versions 1 and 2
// (test/st/comp_v1_suite.hpp), on the block's model
// (brio/host/sim_comp_v1.hpp): the letters a board runs, on cores of several
// speeds. A letter must pass on all of them, and the driver must break no
// rule of the manual on the way: the model lists each one broken
// (SimBus::breaches()).
//
// After the suite, what no board can stage: the lock, which only a reset of
// the chip clears, the register accesses of each verb, a part with no DAC,
// and that the model does report each breach it claims to.

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include <string>
#include <vector>

#include "host/sim_comp_v1.hpp"
#include "../st/comp_v1_suite.hpp"
#include "../st/sim_bench.hpp"

using namespace brio;

namespace {

/// The pads the three comparators' legs use: the first carries the wire.
template <typename R, uint8_t n, SimPinSel sel, uint8_t code>
struct Leg {
    using Chip = SimComp<R, n>;
    using Pad = SimPin<sel>;
    static constexpr auto input = static_cast<typename Chip::Words::Positive>(code);
    static constexpr const char* name = n == 1u ? "COMP1" : n == 2u ? "COMP2" : "COMP3";
};

template <typename R, uint32_t core_hz>
struct Desk {
    using Regs = R;
    using Clock = SimClock<core_hz>;
    static constexpr bool one = CompHasWindow<R>;

    static uint32_t cycles() { return static_cast<uint32_t>(SimBus::now()); }
    static void idle() { SimBus::idle(); }
    using Console = SimConsole;
    static inline SimBench bench{};

    using First = Leg<R, 1, one ? SimPinSel{'A', 1} : SimPinSel{'C', 5}, one ? 2 : 0>;
    using Legs = CompLegs<First, Leg<R, 2, SimPinSel{'B', 4}, 0>, Leg<R, 3, SimPinSel{'C', 1}, 1>>;
    using Pull = SimPull;

    static void signal(uint32_t bit, bool up) {
        SimBus::idle();
        SimCompWorld::blanking = up ? SimCompWorld::blanking | 1u << bit : SimCompWorld::blanking & ~(1u << bit);
    }
    using Blanking = typename First::Chip::Blanking;
    static constexpr CompBlankSource<Blanking> blanks[] = {
        {"the first signal", static_cast<Blanking>(1), [] { signal(one ? 0 : 1, false); return true; },
         [](bool up) { signal(one ? 0 : 1, up); }, [] { signal(one ? 0 : 1, false); }},
        {"the last signal", static_cast<Blanking>(one ? 16 : 2), [] { signal(one ? 4 : 7, false); return true; },
         [](bool up) { signal(one ? 4 : 7, up); }, [] { signal(one ? 4 : 7, false); }},
        {"a signal it has not", static_cast<Blanking>(one ? 32 : 3), [] { return true; }, [](bool) {}, [] {}},
    };

    static constexpr bool counts_edges = true;
    template <typename L>
    static inline CompEdges from{};
    template <typename L>
    static void watch(bool) {
        SimBus::idle();
        from<L> = {L::Chip::block.rises, L::Chip::block.falls};
    }
    template <typename L>
    static CompEdges edges() {
        SimBus::idle();
        return {L::Chip::block.rises - from<L>.rising, L::Chip::block.falls - from<L>.falling};
    }

    static constexpr bool shows_output = true;
    static constexpr SimPinSel out_pad{'A', 0, SimPinFunction::af7};
    static void output(bool on) {
        if (on) {
            SimPin<out_pad>::function(out_pad.function);
        } else {
            SimPin<out_pad>::release();
        }
    }
    static bool output() { return SimPin<out_pad>::read(); }

    /// Whether the jumper is in its place.
    static inline bool wired = true;
    static int32_t millivolts(uint16_t code) { return static_cast<int32_t>(code) * SimCompWorld::supply / 4096; }
    static bool wire(uint16_t code) {
        SimBus::idle();
        if (wired) {
            SimCompWorld::volts(First::Pad::name, millivolts(code));
            SimPads::drive(First::Pad::name, code > 2048u);
        }
        return true;
    }
    static void wire_off() {
        SimCompWorld::let_go(First::Pad::name);
        SimPads::let_go(First::Pad::name);
    }

    template <uint8_t i>
    static constexpr CompDacSource<typename First::Chip::Words::Negative> dac{
        i == 0u ? "the DAC's first channel" : "the DAC's second channel",
        static_cast<typename First::Chip::Words::Negative>(4u + i),
        [](uint16_t code) {
            SimBus::idle();
            SimCompWorld::dac[i] = millivolts(code);
            return true;
        },
        [] { SimCompWorld::dac[i] = 0; }};
    static constexpr CompDacSource<typename First::Chip::Words::Negative> dacs[] = {dac<0>, dac<1>};

    static constexpr uint32_t vref_min_mv = 1182, vref_max_mv = 1232;
    static constexpr uint32_t supply_min_mv = 3300, supply_max_mv = 3300;
    /// The model's offset, and a millivolt of rounding.
    static constexpr uint32_t error_mv = 5;
    /// The model's hysteresis is ten millivolts a code to the millivolt.
    static constexpr CompBand bands[] = {{10, 10}, {20, 20}, {30, 30}, {40, 40}, {50, 50}, {60, 60}, {70, 70}};
};

struct Core {
    const char* name;
    SimPace pace;
};
constexpr Core cores[] = {
    {"a register every cycle", {.access = 1}},
    {"a Cortex-M's pace", {.access = 8, .jitter = 3, .latency = 6, .seed = 11}},
    {"slow", {.access = 60, .jitter = 20, .latency = 40, .seed = 5}},
};

std::string joined(const std::vector<std::string>& lines) {
    std::string all;
    for (size_t i = 0; i < lines.size() && i < 20u; ++i) {
        all += "  " + lines[i] + "\n";
    }
    return all;
}

/// The comparator as slow as its data sheet lets it be.
template <typename D>
void power(const Core& core) {
    using Chip = typename D::First::Chip;
    constexpr uint32_t us = D::Clock::hz / 1'000'000u;
    SimCompGroup<typename D::Regs>::reset(core.pace,
                                          {.start = Chip::start_us * us, .scaler = Chip::scaler_start_us * us});
    SimPads::route({'A', 0}, 7, Chip::block.out);
    D::wired = true;
}

template <typename D>
void suite(const std::string& skips) {
    using Suite = CompV1Suite<D>;
    if (D::bench.letters().empty()) {
        Suite::letters();
    }
    for (const SimLetter& l : D::bench.letters()) {
        for (const Core& core : cores) {
            const std::string name = std::string("[") + l.key + "] " + l.title + ", on a core: " + core.name;
            SUBCASE(name.c_str()) {
                power<D>(core);
                const SimScore s = D::bench.run(l);
                INFO(s.text);
                CHECK(s.fail == 0u);
                CHECK(s.pass + s.skipped > 0u);
                CHECK((s.skipped != 0u) == (skips.find(l.key) != std::string::npos));
                const auto broken = SimBus::take_breaches();
                INFO("breaches:\n" << joined(broken));
                CHECK(broken.empty());
            }
        }
    }
    // As a board is given them: all, all again, then backwards, with no
    // power cycle. Then once more with a console that takes a board's time.
    for (const bool timed : {false, true}) {
        const char* const name = timed ? "the same, a line costing what it costs on a board"
                                       : "the letters one after another, forth, again, and back";
        SUBCASE(name) {
            power<D>(cores[1]);
            if (timed) {
                SimConsole::take_time(D::Clock::hz);
            }
            const auto& all = D::bench.letters();
            std::vector<SimLetter> order(all.begin(), all.end());
            order.insert(order.end(), all.begin(), all.end());
            order.insert(order.end(), all.rbegin(), all.rend());
            for (const SimLetter& l : order) {
                const SimScore s = D::bench.run(l);
                INFO(l.key << "\n" << s.text);
                CHECK(s.fail == 0u);
            }
            SimConsole::take_no_time();
            const auto broken = SimBus::take_breaches();
            INFO("breaches:\n" << joined(broken));
            CHECK(broken.empty());
        }
    }
    SUBCASE("with no wire, and with a pad the board holds, the letters skip") {
        power<D>(cores[1]);
        for (const SimLetter& l : D::bench.letters()) {
            D::wired = false;
            if (l.key == 'w') {
                CHECK(D::bench.run(l).skipped == 1u);
            }
            SimPads::drive(D::First::Pad::name, true);
            const SimScore s = D::bench.run(l);
            INFO(l.key << "\n" << s.text);
            CHECK(s.fail == 0u);
            if (std::string("cdefgh").find(l.key) != std::string::npos) {
                CHECK(s.skipped == 1u);
            }
            SimPads::let_go(D::First::Pad::name);
        }
        CHECK(SimBus::take_breaches().empty());
    }
}

} // namespace

TEST_CASE("version 1") { suite<Desk<CompV1Regs, 16'000'000>>(""); }
TEST_CASE("version 1 at 64 MHz") { suite<Desk<CompV1Regs, 64'000'000>>(""); }
TEST_CASE("version 2 at 16 MHz") { suite<Desk<CompV2Regs, 16'000'000>>("g"); }
TEST_CASE("version 2 at 170 MHz") { suite<Desk<CompV2Regs, 170'000'000>>("g"); }

// =============================================================================
// What no board shows
// =============================================================================

namespace {

template <typename R>
struct Machine {
    using Chip = SimComp<R, 1>;
    using Comp = CompV1<Chip>;
    using Config = typename Comp::Config;
    static void power() {
        SimCompGroup<R>::reset({.access = 8});
        Comp::init();
    }
    static uint64_t accesses(void (*fn)()) {
        const uint64_t before = SimBus::accesses();
        fn();
        return SimBus::accesses() - before;
    }
    static uint32_t csr() { return static_cast<uint32_t>(Comp::regs().CSR); }
};
template <typename C>
concept HasSpeed = requires { C::power(); };
bool only(const char* what) {
    const auto b = SimBus::take_breaches();
    return !b.empty() && b.front().find(what) != std::string::npos;
}

} // namespace

TEST_CASE_TEMPLATE("locked, every verb that writes refuses, and the comparator goes on", R, CompV1Regs, CompV2Regs) {
    using M = Machine<R>;
    using Comp = typename M::Comp;
    M::power();
    typename M::Config c{};
    c.positive = static_cast<typename Comp::Positive>(1);
    c.inverted = true;
    CHECK(Comp::claim_inputs(c));
    CHECK(Comp::configure(c));
    CHECK(Comp::enable(true));
    CHECK_FALSE(Comp::locked());
    const uint32_t before = M::csr();
    Comp::lock();
    CHECK(Comp::locked());
    const uint32_t held = M::csr();
    CHECK((held & ~(1u << 30)) == ((before | 1u << 31) & ~(1u << 30)));
    CHECK_FALSE(Comp::configure({}));
    CHECK_FALSE(Comp::enable(false));
    CHECK_FALSE(Comp::enable(true));
    CHECK_FALSE(Comp::release());
    Comp::init();
    CHECK(M::csr() == held);
    CHECK(Comp::enabled());
    CHECK(SimBus::take_breaches().empty());
    // The model holds a locked register against a program that writes it.
    Comp::regs().CSR = 0;
    CHECK(only("LOCK"));
    CHECK(M::csr() == held);
}

TEST_CASE_TEMPLATE("what each verb costs in register accesses", R, CompV1Regs, CompV2Regs) {
    using M = Machine<R>;
    using Comp = typename M::Comp;
    M::power();
    CHECK(M::accesses([] { (void)Comp::configure({}); }) == 2u);
    CHECK(M::accesses([] { (void)Comp::enable(true); }) == 2u);
    CHECK(M::accesses([] { (void)Comp::value(); }) == 1u);
    CHECK(M::accesses([] { (void)Comp::release(); }) == 2u);
    CHECK(M::accesses([] {
              typename M::Config c{};
              c.positive = static_cast<typename Comp::Positive>(9);
              (void)Comp::configure(c);
          }) == 0u);
}

TEST_CASE("the version's names") {
    using One = CompV1<SimComp<CompV1Regs, 1>>;
    using Two = CompV1<SimComp<CompV1Regs, 2>>;
    using Three = CompV1<SimComp<CompV1Regs, 3>>;
    using New = CompV1<SimComp<CompV2Regs, 1>>;
    CHECK(One::window_partner == 2u);
    CHECK(Two::window_partner == 1u);
    CHECK(Three::window_partner == 2u);
    CHECK(New::window_partner == 0u);
    CHECK(Two::index == 2u);
    CHECK(Two::exti_line == 18u);
    CHECK(One::irq() == 0u);
    CHECK(HasSpeed<One>);
    CHECK_FALSE(HasSpeed<New>);
    CHECK_FALSE(One::positive_pin(CompV1Positive::open).valid);
    CHECK(One::negative_pin(CompV1Negative::input8).pin == 0u);
}

TEST_CASE("claim_inputs() makes both pads analog and touches no other") {
    using M = Machine<CompV1Regs>;
    using Plus = SimPin<SimPinSel{'A', 1}>;
    using Minus = SimPin<SimPinSel{'C', 4}>;
    using Other = SimPin<SimPinSel{'B', 1}>;
    M::power();
    Plus::output(true);
    Minus::output(true);
    Other::output(true);
    CHECK(M::Comp::claim_inputs({.positive = CompV1Positive::input2, .negative = CompV1Negative::input7}));
    CHECK(SimPads::mode(Plus::name) == SimPadMode::analog);
    CHECK(SimPads::mode(Minus::name) == SimPadMode::analog);
    CHECK(SimPads::mode(Other::name) == SimPadMode::output);
    CHECK_FALSE(M::Comp::claim_inputs({.positive = CompV1Positive::open, .blanking = 0x20}));
    CHECK(M::Comp::claim_inputs({.positive = CompV1Positive::open}));
    CHECK(SimBus::take_breaches().empty());
}

namespace {
/// A part whose window has no second comparator, one that has no such
/// comparator, and one whose manual was not read.
struct Lonely : SimComp<CompV1Regs, 1> {
    static constexpr uint8_t window_partner = 0;
};
struct Absent : SimComp<CompV1Regs, 1> {
    static constexpr bool present() { return false; }
};
struct Unread : SimComp<CompV1Regs, 1> {
    static constexpr bool known() { return false; }
};
} // namespace

TEST_CASE("what a part has not is refused in its settings") {
    CHECK(comp_v1_config_valid<Lonely>({}));
    CHECK_FALSE(comp_v1_config_valid<Lonely>({.window_input = true}));
    CHECK_FALSE(comp_v1_config_valid<Lonely>({.window_output = true}));
    CHECK_FALSE(comp_v1_config_valid<Absent>({}));
    CHECK_FALSE(comp_v1_config_valid<Unread>({}));
}

TEST_CASE("the model reports what it says it reports") {
    using One = Machine<CompV1Regs>;
    using Two = Machine<CompV2Regs>;
    SUBCASE("a closed gate") {
        SimCompGroup<CompV1Regs>::reset({.access = 8});
        CHECK(One::csr() == 0u);
        CHECK(only("clock gate closed"));
        One::Comp::regs().CSR = 1;
        CHECK(only("clock gate closed"));
    }
    SUBCASE("a pad that is not analog") {
        One::power();
        SimPin<SimPinSel{'A', 1}>::output(true);
        CHECK(One::Comp::configure({.positive = CompV1Positive::input2}));
        CHECK(One::Comp::enable(true));
        SimBus::advance(20'000);
        CHECK(SimBus::take_breaches().empty());
        (void)One::Comp::value();
        CHECK(only("analog"));
    }
    SUBCASE("the reference without its scaler") {
        Two::power();
        Two::Comp::regs().CSR = 1u | 1u << 4;
        SimBus::advance(100);
        CHECK(only("SCALEN"));
    }
    SUBCASE("a reserved bit") {
        Two::power();
        Two::Comp::regs().CSR = 1u << 7;
        CHECK(only("reserved"));
    }
    SUBCASE("the divider without its bridge gives the whole reference") {
        Two::power();
        SimPin<SimPinSel{'C', 5}>::analog();
        SimCompWorld::volts({'C', 5}, 800);
        Two::Comp::regs().CSR = 1u | 1u << 4 | 1u << 23;
        SimBus::advance(20'000);
        CHECK_FALSE(Two::Comp::value());
        Two::Comp::regs().CSR = 1u | 1u << 4 | 3u << 22;
        SimBus::advance(20'000);
        CHECK(Two::Comp::value());
        CHECK(SimBus::take_breaches().empty());
    }
    SUBCASE("an output read before it has started is the wrong one") {
        One::power();
        CHECK(One::Comp::claim_inputs({.positive = CompV1Positive::input2}));
        CHECK(One::Comp::configure({.positive = CompV1Positive::input2}));
        CHECK(One::Comp::enable(true));
        CHECK(One::Comp::value());
        SimBus::advance(20'000);
        CHECK_FALSE(One::Comp::value());
    }
}
