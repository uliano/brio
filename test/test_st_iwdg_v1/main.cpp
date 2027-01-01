// The suite of ST's independent watchdog, versions 1, 2 and 3
// (test/st/iwdg_v1_suite.hpp), on the block's model
// (brio/host/sim_iwdg_v1.hpp): the letters a board runs, the ones that reset
// it included, for each version, on cores from one that polls a register in
// a cycle to one that takes half a period of the watchdog's oscillator, and
// at the oscillator's two extremes. A letter must pass on all of them, and
// the driver must break no rule of the manual on the way: the model lists
// each one broken (SimBus::breaches()).
//
// After the suite, what no board can stage or see: the counter itself, an
// update that never crosses, the exact edge of the window, the order and the
// number of the register accesses.

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include <string>
#include <vector>

#include "host/sim_iwdg_v1.hpp"
#include "../st/iwdg_v1_suite.hpp"
#include "../st/sim_reboot.hpp"

using namespace brio;

namespace {

template <typename R, bool clocked = false>
struct Desk {
    using Regs = R;
    using Chip = SimIwdg<Regs, clocked>;
    using Clock = SimClock<Chip::core_hz>;
    static constexpr uint32_t lsi_low_hz = 29'400;
    static constexpr uint32_t lsi_high_hz = 34'000;

    static uint32_t cycles() { return static_cast<uint32_t>(SimBus::now()); }
    static void idle() { SimBus::idle(); }
    static void drain() {}
    static bool lsi_on() { return true; }
    static void enable(uint8_t line) { SimBus::enable(line); }
    /// What the probe was told not to do, and did, is no fault of a driver's.
    template <typename Fn>
    static void probe(Fn fn) {
        const auto before = SimBus::take_breaches();
        fn();
        (void)SimBus::take_breaches();
        for (const std::string& b : before) {
            SimBus::breach(b);
        }
    }

    using Console = SimConsole;
    static inline SimRebootBench bench{};
    static volatile RebootToken& token() { return SimReboot::token; }
    static StReset ended_by() { return SimReboot::ended_by(); }
};

/// As the CH32V203 is: an oscillator of a wide range that takes milliseconds
/// to start, and updates that cross once it runs, whoever started it.
struct SlowStartDesk : Desk<IwdgV1Regs> {
    static constexpr uint32_t lsi_low_hz = 25'000;
    static constexpr uint32_t lsi_high_hz = 60'000;
    static constexpr uint32_t lsi_start_us = 10'000;
    static bool oscillator_on() {
        Chip::block.oscillator_on();
        return true;
    }
    static inline SimRebootBench bench{};
};

struct Core {
    const char* name;
    SimPace pace;
    SimIwdgPace watchdog;
};
constexpr Core cores[] = {
    {"a register a cycle", {.access = 1}, {}},
    {"a Cortex-M's pace, the oscillator at its slowest", {.access = 8, .jitter = 3, .latency = 6, .seed = 11},
     {.lsi_hz = 29'430, .start_us = 130}},
    {"the same, the oscillator at its fastest", {.access = 8, .jitter = 3, .latency = 6, .seed = 1234567},
     {.lsi_hz = 33'950, .start_us = 40}},
    {"slow", {.access = 60, .jitter = 20, .latency = 40, .seed = 5}, {.lsi_hz = 32'000}},
};
constexpr Core slow_starts[] = {
    {"the oscillator at its slowest, starting at once", {.access = 8}, {.lsi_hz = 25'020, .start_us = 20}},
    {"at its slowest, starting as late as it may", {.access = 8, .jitter = 3, .latency = 6, .seed = 11},
     {.lsi_hz = 25'020, .start_us = 9'900}},
    {"at its fastest, starting as late as it may", {.access = 8, .jitter = 3, .latency = 6, .seed = 3},
     {.lsi_hz = 59'900, .start_us = 9'900}},
    {"typical", {.access = 8}, {.lsi_hz = 39'000, .start_us = 5'000}},
};
constexpr Core clocked_cores[] = {
    {"updates that cross on a stopped watchdog", {.access = 8, .jitter = 3, .latency = 6, .seed = 11}, {.clocked = true}},
    {"updates that wait for the start", {.access = 8}, {}},
    {"updates over in five cycles of the core, before the next read", {.access = 8, .jitter = 3, .latency = 6, .seed = 7},
     {.clocked = true, .at_core_rate = true}},
    {"the same, on a core that still sees the bit", {.access = 1}, {.clocked = true, .at_core_rate = true}},
};

std::string joined(const std::vector<std::string>& lines) {
    std::string all;
    for (const std::string& l : lines) {
        all += "  " + l + "\n";
    }
    return all;
}

template <typename D>
void power(const SimPace& pace, const SimIwdgPace& watchdog) {
    using Chip = typename D::Chip;
    Chip::reset(pace, watchdog);
    Chip::block.on_reset = [](const SimIwdgReset&) { SimReboot::bite(StReset::independent); };
    SimBus::handler(Chip::irq(), &IwdgV1Suite<D>::isr);
}

constexpr uint32_t resets_of(char key) { return key == 't' || key == 'w' ? 2u : key == 'f' || key == 'e' ? 3u : 0u; }

/// The letters named, one after the other on one machine, as their keys are
/// typed at a board: the power is not cycled in between, and what a letter
/// left in the registers is what the next one finds.
template <typename D>
SimScore in_a_row(const char* keys, SimBoot first = SimBoot::fresh) {
    using Suite = IwdgV1Suite<D>;
    if (D::bench.letters().empty()) {
        Suite::letters();
    }
    SimScore all{};
    for (const char* k = keys; *k != '\0'; ++k) {
        for (const SimLetter& l : D::bench.letters()) {
            if (l.key == *k) {
                const SimScore s = SimReboot::run_letter(D::bench, l, &Suite::resume, first);
                first = SimBoot::running;
                all.pass += s.pass;
                all.fail += s.fail;
                all.skipped += s.skipped;
                all.text += s.text;
                CHECK(SimReboot::resets == (s.skipped != 0u ? 0u : resets_of(l.key)));
            }
        }
    }
    return all;
}

template <typename D, size_t n>
void suite(const Core (&cores)[n]) {
    using Suite = IwdgV1Suite<D>;
    if (D::bench.letters().empty()) {
        Suite::letters();
    }
    for (const SimLetter& l : D::bench.letters()) {
        for (const Core& core : cores) {
            const std::string name = std::string("[") + l.key + "] " + l.title + ", on a core: " + core.name;
            SUBCASE(name.c_str()) {
                power<D>(core.pace, core.watchdog);
                const SimScore s = SimReboot::run_letter(D::bench, l, &Suite::resume);
                INFO(s.text);
                CHECK(s.fail == 0u);
                CHECK(s.pass > 0u);
                CHECK(s.skipped == 0u);
                CHECK(SimReboot::resets == resets_of(l.key));
                const auto broken = SimBus::take_breaches();
                INFO("breaches:\n" << joined(broken));
                CHECK(broken.empty());
            }
        }
    }
}

} // namespace

TEST_CASE("the suite on the model of version 1") { suite<Desk<IwdgV1Regs>>(cores); }
TEST_CASE("the suite on the model of version 2") { suite<Desk<IwdgV2Regs>>(cores); }
TEST_CASE("the suite on the model of version 3") { suite<Desk<IwdgV3Regs>>(cores); }

TEST_CASE("the suite on version 1 with an oscillator that starts late") { suite<SlowStartDesk>(slow_starts); }
TEST_CASE("the suite on version 1 with a clock that runs before the start") {
    suite<Desk<IwdgV1Regs, true>>(clocked_cores);
}

TEST_CASE("the letters in a row on version 1 as WCH builds it") {
    for (const Core& core : slow_starts) {
        CAPTURE(core.name);
        power<SlowStartDesk>(core.pace, core.watchdog);
        const SimScore s = in_a_row<SlowStartDesk>("tfabcdg");
        INFO(s.text);
        CHECK(s.fail == 0u);
        CHECK(s.skipped == 0u);
        CHECK(SimBus::take_breaches().empty());
    }
}

TEST_CASE_TEMPLATE("the letters in the order a board is given them: those that reset first, z last", R, IwdgV1Regs, IwdgV2Regs,
                   IwdgV3Regs) {
    for (const Core& core : cores) {
        CAPTURE(core.name);
        power<Desk<R>>(core.pace, core.watchdog);
        const SimScore s = in_a_row<Desk<R>>("tfweabcdg");
        INFO(s.text);
        CHECK(s.fail == 0u);
        CHECK(s.skipped == 0u);
        CHECK(SimBus::take_breaches().empty());
    }
}

TEST_CASE_TEMPLATE("a letter that weighs the oscillator over registers already written skips, and starts nothing", R, IwdgV1Regs,
                   IwdgV2Regs, IwdgV3Regs) {
    power<Desk<R>>(cores[1].pace, cores[1].watchdog);
    CHECK(in_a_row<Desk<R>>("c").fail == 0u);
    for (const char* key : {"t", "f", "w", "e"}) {
        const SimScore s = in_a_row<Desk<R>>(key, SimBoot::running);
        INFO(s.text);
        CHECK(s.pass == 0u);
        CHECK(s.fail == 0u);
        CHECK(s.skipped == (s.text.empty() ? 0u : 1u));   // a letter the version has not runs nothing
        CHECK_FALSE(SimIwdg<R>::block.started());
    }
    // After a reset of the board it runs.
    SimIwdg<R>::block.system_reset();
    const SimScore s = in_a_row<Desk<R>>("t");
    INFO(s.text);
    CHECK(s.fail == 0u);
    CHECK(s.skipped == 0u);
}

// =============================================================================
// What no board shows
// =============================================================================

namespace {

template <typename R>
struct Machine {
    using Chip = SimIwdg<R>;
    using Wdg = IwdgV1<Chip>;
    using Config = typename Wdg::Config;
    using Prescaler = typename Wdg::Prescaler;

    /// Without a hook: a reset is on record and the program goes on.
    static void power(const SimIwdgPace& watchdog = {}, const SimPace& pace = {.access = 8}) { Chip::reset(pace, watchdog); }
    static bool bitten() { return !Chip::block.resets().empty(); }
    static uint64_t periods(uint32_t n) { return static_cast<uint64_t>(n) * Chip::core_hz / 31'700u + 1u; }
    static uint64_t accesses(void (*fn)()) {
        const uint64_t before = SimBus::accesses();
        fn();
        return SimBus::accesses() - before;
    }
    static void clean() {
        const auto broken = SimBus::take_breaches();
        INFO("breaches:\n" << joined(broken));
        CHECK(broken.empty());
    }
};
using V1 = Machine<IwdgV1Regs>;
using V2 = Machine<IwdgV2Regs>;
using V3 = Machine<IwdgV3Regs>;

/// The oscillator that never comes up: no update ever crosses.
constexpr SimIwdgPace dead{.start_us = 60'000'000, .lsi_runs = false};

} // namespace

TEST_CASE_TEMPLATE("a refused setting starts nothing and touches no register", M, V1, V2, V3) {
    M::power();
    typename M::Config bad{};
    bad.reload = 0x1000;
    const uint64_t before = SimBus::accesses();
    CHECK_FALSE(M::Wdg::arm(bad));
    CHECK_FALSE(M::Wdg::configure(bad));
    CHECK(SimBus::accesses() == before);
    CHECK_FALSE(M::Chip::block.started());
}

TEST_CASE_TEMPLATE("a refresh is one store", M, V1, V2, V3) {
    M::power();
    CHECK(M::accesses([] { M::Wdg::refresh(); }) == 1u);
    M::clean();
}

TEST_CASE_TEMPLATE("an oscillator that never comes: every verb gives up, and the registers are locked after it", M, V1, V2,
                   V3) {
    M::power(dead, {.access = 1});
    CHECK_FALSE(M::Wdg::arm({}));
    CHECK(M::Chip::block.started());
    const uint32_t standing = M::Wdg::status();
    M::clean();
    M::Chip::regs().RLR = 0x111u;
    CHECK(SimBus::take_breaches().size() == 1u);
    CHECK(M::Wdg::status() == standing);
    // Version 2 waits for nothing, so it has nothing to say.
    CHECK(M::Wdg::force_reset() == std::is_same_v<M, V2>);
    CHECK_FALSE(M::bitten());
}

TEST_CASE_TEMPLATE("configure() leaves the registers locked when it succeeds too", M, V1, V2, V3) {
    M::power();
    M::Wdg::start();
    typename M::Config c{};
    c.prescaler = M::Prescaler::div16;
    CHECK(M::Wdg::template configure<typename M::Config{}>());
    CHECK(M::Wdg::configure(c));
    CHECK(M::Wdg::prescaler() == M::Prescaler::div16);
    M::clean();
    M::Chip::regs().RLR = 0x111u;
    CHECK(SimBus::take_breaches().size() == 1u);
    CHECK_FALSE(M::Wdg::busy());
}

TEST_CASE_TEMPLATE("configure() waits for an update on its way before it writes", M, V1, V2, V3) {
    M::power();
    M::Wdg::start();
    M::Wdg::unlock();
    M::Chip::regs().PR = 1u;
    M::Chip::regs().RLR = 0x7FFu;
    typename M::Config c{};
    c.prescaler = M::Prescaler::div32;
    c.reload = 0x123;
    CHECK(M::Wdg::configure(c));
    CHECK(M::Wdg::reload() == 0x123u);
    CHECK(M::Wdg::prescaler() == M::Prescaler::div32);
    M::clean();
}

TEST_CASE_TEMPLATE("every prescaler divides by what it says, and the codes past the last one read as it", M, V1, V2, V3) {
    constexpr uint8_t last = std::is_same_v<M, V3> ? 8 : 6;
    constexpr uint8_t codes = std::is_same_v<M, V3> ? 16 : 8;
    for (uint8_t code = 0; code < codes; ++code) {
        M::power();
        M::Wdg::start();
        M::Wdg::unlock();
        M::Chip::regs().PR = code;
        CHECK(M::Wdg::sync());
        CHECK(M::Wdg::prescaler_bits() == code);
        const auto p = static_cast<typename M::Prescaler>(code > last ? last : code);
        CHECK(M::Wdg::prescaler() == p);
        SimBus::advance(M::periods(8));
        CHECK(M::Chip::block.divider() == iwdg_divider(p));
        M::clean();
    }
}

TEST_CASE_TEMPLATE("busy() and sync() look at the updates they are asked about", M, V1, V2, V3) {
    using Sr = typename M::Wdg::Regs::Sr;
    M::power();
    M::Wdg::start();
    M::Wdg::unlock();
    M::Chip::regs().PR = 1u;
    CHECK(M::Wdg::busy());
    CHECK(M::Wdg::busy(Sr::pvu));
    CHECK_FALSE(M::Wdg::busy(Sr::rvu));
    CHECK(M::accesses([] { CHECK(M::Wdg::sync(Sr::rvu)); }) == 1u);
    CHECK(M::Wdg::busy(Sr::pvu));
    CHECK(M::Wdg::sync(Sr::pvu));
    CHECK_FALSE(M::Wdg::busy());
    M::clean();
}

TEST_CASE("version 1: the shortest reload does not reset the device before arm() has returned") {
    // RLR written before the block's first clock is what the start loads
    // (STM32F446RE), so arm() must have seen PR cross first.
    for (uint32_t start_us = 20; start_us <= 200u; start_us += 5u) {
        V1::power({.start_us = start_us});
        CHECK(V1::Wdg::arm({.prescaler = V1::Prescaler::div4, .reload = 0}));
        CHECK_FALSE(V1::bitten());
        SimBus::advance(V1::periods(3 + 4 + 4 + 1));
        CHECK(V1::bitten());
        V1::clean();
    }
}

TEST_CASE("version 3: configure() on a watchdog that runs drops an early flag of the old timing") {
    V3::power();
    CHECK(V3::Wdg::arm({.reload = 100, .early_wakeup = 90}));
    SimBus::advance(V3::periods(4 * 40));
    CHECK(V3::Wdg::flag());
    CHECK(V3::Wdg::configure({.prescaler = V3::Prescaler::div32, .reload = 100}));
    CHECK_FALSE(V3::Wdg::flag());
    CHECK(V3::Wdg::early_wakeup() == 0u);
    CHECK_FALSE(V3::bitten());
    V3::clean();
}

TEST_CASE("version 3: early_wakeup() is 0 when the interrupt is off, whatever EWIT holds, and off is off") {
    using Ewcr = IwdgV3Regs::Ewcr;
    V3::power();
    CHECK(V3::Wdg::arm({}));
    CHECK(V3::Chip::regs().EWCR == 0u);
    V3::Wdg::unlock();
    V3::Chip::regs().EWCR = Ewcr::ewit.of(50);
    CHECK(V3::Wdg::sync());
    CHECK(V3::Wdg::early_wakeup() == 0u);
    V3::clean();
}

TEST_CASE("version 3: a watchdog that runs, given a window, counts from the new reload at every prescaler") {
    // The window's reload is the last of configure(), and is lost while the
    // early interrupt's is on its way, which carries the old reload value.
    for (uint8_t code = 0; code <= 8u; ++code) {
        V3::power();
        CHECK(V3::Wdg::arm({.prescaler = static_cast<V3::Prescaler>(code)}));
        CHECK(V3::Wdg::configure({.prescaler = static_cast<V3::Prescaler>(code), .reload = 100, .window = 50}));
        SimBus::advance(V3::periods(2u + 2u * (4u << code)));
        CHECK(V3::Chip::block.counter() <= 100u);
        CHECK(V3::Chip::block.counter() >= 95u);
        V3::clean();
    }
}

TEST_CASE_TEMPLATE("a watchdog that runs, re-timed from any prescaler to any other, counts from the new reload", M, V1, V2, V3) {
    // The old divider goes on to the end of its step after PVU has fallen
    // (RM0481 49.4.4), so from a slow prescaler to a fast one the first
    // reload comes late by the new divider's measure. Eight phases of the old
    // step for each pair; an access takes a quarter of a period, so that
    // the slow updates of version 2 are not polled a hundred thousand times.
    constexpr uint8_t last = std::is_same_v<M, V3> ? 8 : 6;
    for (uint8_t from = 0; from <= last; ++from) {
        for (uint8_t to = 0; to <= last; ++to) {
            for (uint32_t phase = 0; phase < 8u; ++phase) {
                CAPTURE(from);
                CAPTURE(to);
                CAPTURE(phase);
                M::power({}, {.access = 500});
                uint32_t steps = 10;             // what the counter may have counted by the check
                typename M::Config c{};
                c.prescaler = static_cast<typename M::Prescaler>(from);
                REQUIRE(M::Wdg::arm(c));
                SimBus::advance(M::periods((4u << from) * phase / 8u));
                c.prescaler = static_cast<typename M::Prescaler>(to);
                c.reload = 1000;
                if constexpr (!std::is_same_v<M, V1>) {
                    c.window = 800;
                }
                CHECK(M::Wdg::configure(c));
                if constexpr (std::is_same_v<M, V1>) {
                    M::Wdg::refresh();   // without a window it is the program's
                    SimBus::advance(M::periods(3u + (4u << from)));
                    steps += (4u << from) / (4u << to);
                }
                SimBus::advance(M::periods(2u + 2u * (4u << to)));
                CHECK(M::Chip::block.counter() <= 1000u);
                CHECK(M::Chip::block.counter() >= 1000u - steps);
                if constexpr (std::is_same_v<M, V3>) {
                    // And a reset asked for right after such a call is prompt.
                    CHECK(M::Wdg::configure({.prescaler = static_cast<typename M::Prescaler>(from)}));
                    CHECK(M::Wdg::configure(c));
                    CHECK(M::Wdg::force_reset());
                    SimBus::advance(M::periods(2u + 2u * (4u << to)));
                    CHECK(M::bitten());
                }
                M::clean();
            }
        }
    }
}

TEST_CASE("version 3: the prescaler and the reload cross in 6 periods, the early interrupt and the window with a step") {
    // The stores made one at a time on the STM32H562RG, whose oscillator was
    // at 32'341 Hz: at /1024 EWU stood 7231 us and WVU, its store 80 ms and some
    // later, 14926, which is the same count of 1024 periods; at /4 EWU stood
    // 216 us.
    using Regs = IwdgV3Regs;
    using Sr = Regs::Sr;
    constexpr uint32_t lsi = 32'341;
    const auto stands = [](uint32_t mask) {
        const uint64_t t0 = SimBus::now();
        while (V3::Wdg::busy(mask)) {
        }
        return SimBus::now() - t0;
    };
    const auto least = [](uint32_t periods) { return static_cast<uint64_t>(periods) * V3::Chip::core_hz / lsi; };
    for (uint32_t at = 0; at < 1024u; at += 61u) {
        V3::power({.lsi_hz = lsi}, {.access = 2});
        REQUIRE(V3::Wdg::arm({}));
        SimBus::advance(least(at));
        auto& r = V3::Chip::regs();
        V3::Wdg::unlock();
        r.PR = 8u;
        CHECK(stands(Sr::pvu) <= least(6) + 8u);
        r.RLR = 0x0FFFu;
        CHECK(stands(Sr::rvu) <= least(6) + 8u);
        r.EWCR = Regs::Ewcr::ewic.mask;
        const uint64_t ewu = stands(Sr::ewu);
        CHECK(ewu > least(5));
        CHECK(ewu <= least(6 + 1024) + 8u);
        const uint64_t fell = SimBus::now();
        SimBus::advance(80'000u * (V3::Chip::core_hz / 1'000'000u));   // 2587 periods
        r.WINR = 0x0800u;
        (void)stands(Sr::wvu);
        const uint64_t between = SimBus::now() - fell;
        CHECK(between >= least(3u * 1024u) - 8u);
        CHECK(between <= least(3u * 1024u) + 8u);
        SimBus::advance(least(2u * 1024u));
        r.PR = 0u;
        (void)stands(Sr::pvu);
        SimBus::advance(least(1024u));                                 // the last slow step over
        r.EWCR = Regs::Ewcr::ewic.mask;
        const uint64_t quick = stands(Sr::ewu);
        CHECK(quick > least(5));
        CHECK(quick <= least(6 + 4) + 8u);
        V3::clean();
    }
}

TEST_CASE("version 3: sync() gives up after the longest crossing there is, and not before") {
    V3::power();
    V3::Wdg::unlock();
    V3::Chip::regs().EWCR = IwdgV3Regs::Ewcr::ewic.mask;   // stopped: it never crosses
    const uint64_t t0 = SimBus::now();
    CHECK_FALSE(V3::Wdg::sync());
    CHECK(V3::Wdg::sync_us == 35'035u);   // 1030 periods at 29.4 kHz: 35'034.01
    const uint64_t longest = (6ull + 1024u) * V3::Chip::core_hz / V3::Chip::lsi_min_hz;
    CHECK(SimBus::now() - t0 >= longest);
    // A look is 8 cycles here beside the 4 of the microsecond it is made after.
    CHECK(SimBus::now() - t0 <= 3u * longest + 100u);
    V3::clean();
}

TEST_CASE("version 3: from /1024 to /4 just before a slow step, the counter starts from the new reload") {
    // The early interrupt's update may end with the very step at which the
    // prescaler crosses, and one more slow step then follows: a wait worked
    // out from the new prescaler alone is short there, and there only.
    for (uint32_t before = 1; before <= 12u; ++before) {
        V3::power({}, {.access = 4});
        REQUIRE(V3::Wdg::arm({.prescaler = V3::Prescaler::div1024}));
        SimBus::advance(V3::periods(2u * 1024u));
        const uint32_t from = V3::Chip::block.counter();
        while (V3::Chip::block.counter() == from) {
            SimBus::advance(8);
        }
        SimBus::advance(V3::periods(1024u - before));
        CHECK(V3::Wdg::configure({.prescaler = V3::Prescaler::div4, .reload = 1000, .window = 800}));
        SimBus::advance(V3::periods(2u + 2u * 4u));
        CHECK(V3::Chip::block.counter() <= 1000u);
        CHECK(V3::Chip::block.counter() >= 990u);
        V3::clean();
    }
}

TEST_CASE("version 3: force_reset() waits for a window on its way before it writes its own") {
    V3::power();
    CHECK(V3::Wdg::arm({}));
    V3::Wdg::unlock();
    V3::Chip::regs().WINR = 0x800u;
    CHECK(V3::Wdg::force_reset());
    SimBus::advance(V3::periods(20));
    CHECK(V3::bitten());
    V3::clean();
}

TEST_CASE("version 3: the acknowledgement keeps the early interrupt as it was set, and is one load and one store") {
    V3::power();
    CHECK(V3::Wdg::arm({.reload = 100, .early_wakeup = 90}));
    CHECK(V3::accesses([] { V3::Wdg::acknowledge(); }) == 2u);
    CHECK(V3::accesses([] { CHECK_FALSE(V3::Wdg::isr()); }) == 1u);
    CHECK(V3::Wdg::early_wakeup() == 90u);
    SimBus::advance(V3::periods(4 * 20));
    CHECK(V3::accesses([] { CHECK(V3::Wdg::isr()); }) == 3u);
    V3::clean();
}

TEST_CASE("version 3: settle_refresh() waits 2 periods and a step at the oscillator's floor") {
    for (uint8_t code = 0; code <= 8u; ++code) {
        V3::power();
        const uint64_t from = SimBus::now();
        V3::Wdg::settle_refresh(static_cast<V3::Prescaler>(code));
        const uint64_t least = (2ull + (4u << code)) * V3::Chip::core_hz / V3::Chip::lsi_min_hz;
        CHECK(SimBus::now() - from >= least);
        CHECK(SimBus::now() - from <= least + 2u * (V3::Chip::core_hz / 1'000'000u));
    }
}

TEST_CASE("version 3: a forced reset does not depend on the prescaler it finds") {
    for (uint8_t code = 0; code <= 8u; ++code) {
        V3::power({.lsi_hz = 29'400});
        CHECK(V3::Wdg::arm({.prescaler = static_cast<V3::Prescaler>(code)}));
        CHECK(V3::Wdg::force_reset());
        CHECK_FALSE(V3::bitten());
        SimBus::advance(V3::periods((2u + 2u * (4u << code)) * 11u / 10u));
        CHECK(V3::bitten());
        CHECK(V3::Chip::block.resets().front().cause == SimIwdgCause::window);
        V3::clean();
    }
}

TEST_CASE_TEMPLATE("a refresh swept across the window's edge, a quarter of a step at a time", M, V2, V3) {
    // Legal once the counter, as the refresh finds it, is at the window or
    // below; the counter is the model's to read, and no board's.
    constexpr uint16_t reload = 60;
    constexpr uint16_t window = 30;
    uint32_t legal = 0;
    uint32_t early = 0;
    for (uint32_t quarter = 4u * 20u; quarter < 4u * 40u; ++quarter) {
        M::power();
        typename M::Config c{};
        c.reload = reload;
        c.window = window;
        REQUIRE(M::Wdg::arm(c));
        while (M::Chip::block.counter() > reload - 5u) {
            SimBus::advance(8);
        }
        SimBus::advance(M::periods(quarter) - M::periods(4u * 5u));
        const uint32_t found = M::Chip::block.counter();
        M::Wdg::refresh();
        SimBus::advance(M::periods(4u * 6u));   // it lands, and the reset would have come
        if (found <= window) {
            CHECK_FALSE(M::bitten());
            CHECK(M::Chip::block.counter() > reload - 6u);
            ++legal;
        } else if (found > window + 4u) {
            CHECK(M::bitten());
            ++early;
        }
        M::clean();
    }
    CHECK(legal > 20u);
    CHECK(early > 10u);
}
