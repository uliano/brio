// The suite of ST's real-time clock, versions 2 and 3, and of the TAMP block
// (test/st/rtc_v2_suite.hpp), on their models (brio/host/sim_rtc_v2.hpp,
// brio/host/sim_tamp_g0.hpp): the letters a board runs, on the four machines
// the families are, under cores from one that reads a register in a cycle to
// the slowest the block allows, whose bus clock is seven times RTCCLK
// (RM0444 30.3.9). A letter must pass on all of them, and the driver must
// break no rule of the manual on the way.

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include <string>
#include <vector>

#include "host/sim_tamp_g0.hpp"
#include "../st/rtc_v2_suite.hpp"
#include "../st/sim_bench.hpp"

using namespace brio;

namespace {

/// A desk over one of the four machines.
template <typename Machine>
struct SimDesk {
    using Chip = Machine;
    using Clock = SimClock<8'000'000>;
    static constexpr Clock clock{};
    static constexpr uint32_t rtcclk_hz = 32768;

    static bool open() {
        Machine::gate(true);
        return true;
    }
    static void gate(bool on) { Machine::gate(on); }

    static uint32_t cycles() { return static_cast<uint32_t>(SimBus::now()); }
    static void idle() { SimBus::advance(16); }

    using Console = SimConsole;
    static inline SimBench bench{};
};
template <typename Machine>
struct PadDesk : SimDesk<Machine> {
    static constexpr uint8_t tamper_index = 1;
    static constexpr SimPinSel tamper_pad{'C', 13};
    static constexpr SimPull pull_up = SimPull::up;
    static inline SimBench bench{};
};
struct F4Desk : PadDesk<SimRtcF4> {
    static inline SimBench bench{};
    static void out_route(bool) {}
    static bool out_level() {
        SimBus::idle();
        return SimRtcF4::rtc.output();
    }
};
struct G0Desk : PadDesk<SimRtcG0> {
    static inline SimBench bench{};
    static void out_route(bool) {}
    static bool out_level() {
        SimBus::idle();
        return SimRtcG0::rtc.output();
    }
};
struct G4Desk : PadDesk<SimRtcG4> {
    static inline SimBench bench{};
    static void out_route(bool on) { (void)RtcV2<SimRtcG4>::output2(on); }
    static bool out_level() {
        SimBus::idle();
        return SimRtcG4::rtc.output();
    }
};
struct H5Desk : SimDesk<SimRtcH5> {
    static inline SimBench bench{};
    static void out_route(bool on) { (void)RtcV2<SimRtcH5>::output2(on, on); }
    static bool out_level() {
        SimBus::idle();
        return SimRtcH5::rtc.output();
    }
    static bool erasing() {
        SimBus::idle();
        return SimRtcH5::tamp.erasing();
    }
};

struct Core {
    const char* name;
    SimPace pace;
};
// RTCCLK is 244 cycles of the 8 MHz bus: the slowest takes seven accesses in it.
constexpr Core cores[] = {
    {"a register in two cycles", {.access = 2}},
    {"a Cortex-M's pace", {.access = 8, .jitter = 3, .latency = 6, .seed = 11}},
    {"the same, another seed", {.access = 8, .jitter = 3, .latency = 6, .seed = 1234567}},
    {"slow", {.access = 20, .jitter = 10, .latency = 30, .seed = 5}},
};

std::string joined(const std::vector<std::string>& lines) {
    std::string all;
    for (const std::string& l : lines) {
        all += "  " + l + "\n";
    }
    return all;
}

/// The machine at its start, and the suite's bodies on its vectors.
template <typename Desk>
void start(const Core& core) {
    using Suite = RtcV2Suite<Desk>;
    using Chip = typename Desk::Chip;
    Chip::power(core.pace, Desk::Clock::hz);
    if constexpr (Chip::rtc_alarm_irq == Chip::rtc_stamp_irq) {
        SimBus::handler(Chip::rtc_alarm_irq, [] {
            Suite::isr();
            if constexpr (requires { requires Chip::tamp_irq == Chip::rtc_alarm_irq; }) {
                Suite::tamp_isr();
            }
        });
        if constexpr (requires { requires Chip::tamp_irq != Chip::rtc_alarm_irq; }) {
            SimBus::handler(Chip::tamp_irq, &Suite::tamp_isr);
        }
    } else {
        SimBus::handler(Chip::rtc_alarm_irq, &Suite::alarm_isr);
        SimBus::handler(Chip::rtc_wakeup_irq, &Suite::wakeup_isr);
        SimBus::handler(Chip::rtc_stamp_irq, &Suite::stamp_isr);
    }
}

template <typename Desk>
const std::vector<SimLetter>& letters() {
    if (Desk::bench.letters().empty()) {
        RtcV2Suite<Desk>::letters();
    }
    return Desk::bench.letters();
}

template <typename Desk>
void run_letter(const SimLetter& l) {
    const SimScore s = Desk::bench.run(l);
    INFO("[" << l.key << "] " << s.text);
    CHECK(s.fail == 0u);
    CHECK(s.pass + s.skipped > 0u);
    const auto broken = SimBus::take_breaches();
    INFO("breaches:\n" << joined(broken));
    CHECK(broken.empty());
}

template <typename Desk>
void run_all() {
    for (const SimLetter& l : letters<Desk>()) {
        for (const Core& core : cores) {
            const std::string name = std::string("[") + l.key + "] " + l.title + ", on a core: " + core.name;
            SUBCASE(name.c_str()) {
                start<Desk>(core);
                run_letter<Desk>(l);
            }
        }
    }
}

/// As a board runs them: one after the other with no reset between, twice,
/// then from the last to the first, on a console that takes a board's time.
template <typename Desk>
void run_as_a_board() {
    start<Desk>(cores[1]);
    SimConsole::take_time(Desk::Clock::hz);
    const std::vector<SimLetter>& all = letters<Desk>();
    for (uint8_t round = 0; round < 2u; ++round) {
        for (const SimLetter& l : all) {
            run_letter<Desk>(l);
        }
    }
    for (size_t i = all.size(); i != 0u; --i) {
        run_letter<Desk>(all[i - 1u]);
    }
    SimConsole::take_no_time();
}

/// The two letters whose times depend on where the block's dividers stand
/// when they begin, each from eight places of the slowest divider the wake
/// timer counts by here (RTCCLK / 16): what a board meets by chance.
template <typename Desk>
void run_from_every_phase() {
    for (const SimLetter& l : letters<Desk>()) {
        if (l.key != 'h' && l.key != 'n') {
            continue;
        }
        for (uint32_t phase = 0; phase < 8u; ++phase) {
            start<Desk>(cores[1]);
            // Two RTCCLK are 488 cycles of the desk's 8 MHz.
            SimBus::advance(phase * 505u);
            INFO("phase " << phase);
            run_letter<Desk>(l);
        }
    }
}

// ---- what no board can stage ------------------------------------------------

/// A source of one interrupt at the instant a test names.
struct OneShot {
    uint64_t at = SimBus::never;
    bool up = false;
    uint32_t read(uint32_t, uint8_t) { return 0; }
    void write(uint32_t, uint32_t, uint8_t) {}
    uint64_t next() const { return at; }
    void run() {
        at = SimBus::never;
        up = true;
    }
};

/// The machine at its start, the domain open, a calendar running.
template <typename Machine>
void staged() {
    using Rtc = RtcV2<Machine>;
    using Flag = typename Rtc::Flag;
    constexpr bool split = Rtc::split_flags;
    constexpr RtcDateTime noon{.hour = 12, .day = 17, .month = 6, .year = 26, .weekday = 3};
    constexpr uint32_t rtcclk = 245;   // cycles of the 8 MHz bus in one
    const auto pass = [](uint32_t n) { SimBus::advance(n * rtcclk); };
    Machine::power({.access = 8}, 8'000'000);
    Machine::gate(true);
    auto& model = Machine::rtc;
    if constexpr (!Machine::rtc_shadow_sound) {
        // Copies are there, and are not to be believed.
        pass(4);
        RtcReading r{};
        CHECK(Rtc::synchronized());
        CHECK_FALSE(Rtc::read(r));
    }
    REQUIRE(Rtc::init(RtcPrescalers{0, 63}, noon));

    SUBCASE("a system reset leaves the calendar and takes the copies") {
        const uint32_t prer = Rtc::prer();
        model.system_reset();
        CHECK_FALSE(Rtc::synchronized());
        Machine::gate(true);
        CHECK(Rtc::calendar_set());
        CHECK(Rtc::prer() == prer);
        CHECK(Rtc::wait_sync());
        RtcReading r{};
        CHECK(Rtc::read(r));
        CHECK(r.time.hour == 12);
        CHECK(r.time.day == 17);
    }
    SUBCASE("with RTCCLK stopped every wait ends, and says so") {
        Rtc::bypass_shadow(false);
        model.clock(false);
        CHECK_FALSE(Rtc::enter_init());
        if constexpr (Machine::rtc_shadow_sound) {
            CHECK_FALSE(Rtc::wait_sync());
            RtcReading r{};
            CHECK_FALSE(Rtc::read(r));
        }
    }
    SUBCASE("seconds of one tick: midnight between the loads of a reading") {
        // SSR stays 0, so the time and the date alone tell a torn reading.
        // Every phase of an edge against the loads is tried.
        Rtc::bypass_shadow(true);
        uint32_t wrong = 0;
        for (uint32_t phase = 0; phase < rtcclk; ++phase) {
            REQUIRE(Rtc::init(RtcPrescalers{0, 0}, {.hour = 23, .minute = 59, .second = 50, .day = 17, .month = 6, .year = 26, .weekday = 3}));
            pass(4);
            SimBus::advance(phase);
            int32_t last = -10;
            for (uint8_t i = 0; i < 40u; ++i) {
                RtcReading r{};
                const bool got = Rtc::read(r);
                const bool before = r.time.hour == 23u && r.time.minute == 59u && r.time.second >= 50u && r.time.day == 17u;
                const bool after = r.time.hour == 0u && r.time.minute == 0u && r.time.day == 18u;
                const int32_t at = before ? static_cast<int32_t>(r.time.second) - 60 : static_cast<int32_t>(r.time.second);
                wrong += got && (before || after) && at >= last && at <= last + 10 ? 0u : 1u;
                last = at;
            }
            CHECK(last >= 0);
        }
        CHECK(wrong == 0u);
    }
    SUBCASE("a handler that reads the calendar between the loads of the program's reading") {
        // Its load of DR gives back the hold that the program's load of SSR
        // took (30.3.9): a copy between the two readings' ends, and midnight
        // in it, would be a day too many. Every phase of that edge, and every
        // place of the interrupt among the loads. The sub-seconds are not
        // judged: two readings closer than one RTCCLK can differ there.
        if constexpr (Machine::rtc_shadow_sound) {
            static OneShot shot;
            static RtcReading inner;
            static uint32_t wrong;
            constexpr uint8_t line = 100;
            static constexpr auto whole = [](const RtcReading& r) {
                const bool before = r.time.hour == 23u && r.time.second == 59u && r.time.day == 17u;
                const bool after = r.time.hour == 0u && r.time.second == 0u && r.time.day == 18u;
                return before || after;
            };
            shot = {};
            wrong = 0;
            SimBus::attach(shot);
            SimBus::wire(line, [](const void* s) { return static_cast<const OneShot*>(s)->up; }, &shot);
            SimBus::handler(line, [] {
                shot.up = false;
                wrong += Rtc::read(inner) && whole(inner) ? 0u : 1u;
            });
            SimBus::enable(line);
            Rtc::bypass_shadow(false);
            for (uint32_t phase = 0; phase < rtcclk; ++phase) {
                for (uint32_t place = 0; place < 5u; ++place) {
                    REQUIRE(Rtc::init(RtcPrescalers{0, 63}, {.hour = 23, .minute = 59, .second = 59, .day = 17, .month = 6, .year = 26, .weekday = 3}));
                    while (Rtc::subsecond() != 0u) {
                    }
                    SimBus::advance(phase);
                    shot.at = SimBus::now() + 4u + place * 8u;
                    RtcReading r{};
                    wrong += Rtc::read(r) && whole(r) ? 0u : 1u;
                    SimBus::idle();
                }
            }
            CHECK(wrong == 0u);
            CHECK(SimBus::masked_most() <= 3u * 8u);   // the three loads and no more
            SimBus::disable(line);
        }
    }
    SUBCASE("the sub-seconds alone, at every phase of an edge") {
        Rtc::bypass_shadow(true);
        uint32_t wrong = 0;
        // Two edges, for a value torn from an even one can be right.
        for (uint32_t phase = 0; phase < 2u * rtcclk; ++phase) {
            REQUIRE(Rtc::init(RtcPrescalers{0, 63}, noon));
            pass(20);
            SimBus::advance(phase);
            const uint32_t alone = Rtc::subsecond();
            RtcReading r{};
            const bool got = Rtc::read(r);
            wrong += got && alone >= r.subsecond && alone - r.subsecond <= 1u ? 0u : 1u;
        }
        CHECK(wrong == 0u);
    }
    SUBCASE("the pad of the timestamp: the edge asked for, and no other") {
        constexpr SimPadName pad{'C', 13};
        for (const bool falling : {false, true}) {
            SimPads::drive(pad, falling);
            pass(8);
            (void)Rtc::timestamp_enable(true, falling);
            pass(8);
            Rtc::clear_flags(Flag::all);
            pass(4);
            CHECK_FALSE(Rtc::flag(Flag::timestamp));
            SimPads::drive(pad, !falling);
            pass(8);
            CHECK(Rtc::flag(Flag::timestamp));
            CHECK(Rtc::timestamp().time.hour == 12);
            CHECK_FALSE(Rtc::flag(Flag::timestamp_overflow));
            Rtc::clear_flags(Flag::timestamp);
            pass(4);
            SimPads::drive(pad, falling);
            pass(8);
            CHECK_FALSE(Rtc::flag(Flag::timestamp));
            (void)Rtc::timestamp_enable(false);
            pass(8);
            Rtc::clear_flags(Flag::all);
        }
        SimPads::let_go(pad);
    }
    SUBCASE("the switch to VBAT") {
        if constexpr (split) {
            model.vbat_switch();
            pass(6);
            CHECK_FALSE(Rtc::flag(Flag::all));
            Rtc::timestamp_internal(true);
            pass(4);
            model.vbat_switch();
            pass(6);
            CHECK(Rtc::flag(Flag::timestamp));
            CHECK(Rtc::flag(Flag::internal_timestamp));
            Rtc::clear_flags(Flag::timestamp);
            pass(1);
            CHECK_FALSE(Rtc::flag(Flag::all));
        }
    }
    SUBCASE("a flag that stands lives through the other verbs") {
        REQUIRE(Rtc::set_alarm(RtcAlarmId::a, {}, false));
        REQUIRE(Rtc::set_wakeup(RtcWakeupClock::div16, 1, false));
        pass(200);
        REQUIRE(Rtc::flag(Flag::alarm_a));
        REQUIRE(Rtc::flag(Flag::wakeup));
        CHECK(Rtc::wait_sync());
        CHECK(Rtc::flag(Flag::alarm_a));
        // Cleared between two of its comings, a second apart.
        Rtc::clear_flags(Flag::alarm_a);
        pass(1);
        CHECK_FALSE(Rtc::flag(Flag::alarm_a));
        CHECK(Rtc::flag(Flag::wakeup));
        // The initialization is not left by clearing a flag in it.
        REQUIRE(Rtc::enter_init());
        CHECK(Rtc::flag(Flag::wakeup));
        // Nor with the lock open, where the same store reaches INIT.
        Rtc::unlock();
        Rtc::clear_flags(Flag::wakeup);
        Rtc::lock();
        pass(4);
        CHECK(Rtc::in_init());
        CHECK(Rtc::exit_init());
    }
    SUBCASE("a flag that rises while a verb writes beside it is not lost") {
        // Every phase of its edge against the loads and stores of the verb.
        // The alarm comes once a minute, so a flag lost does not come back.
        uint32_t lost = 0;
        RtcDateTime before = noon;
        before.second = 30;
        for (uint32_t phase = 0; phase < 2u * rtcclk; phase += 2u) {
            REQUIRE(Rtc::init(RtcPrescalers{0, 63}, before));
            REQUIRE(Rtc::set_alarm(RtcAlarmId::a, {.second = 30, .mask_seconds = false, .subsecond_mask = 6, .subsecond = 20}, false));
            while (Rtc::subsecond() != 22u) {
            }
            SimBus::advance(phase);
            Rtc::clear_flags(Flag::wakeup | Flag::timestamp);
            (void)Rtc::wait_sync();
            pass(150);
            lost += Rtc::flag(Flag::alarm_a) ? 0u : 1u;
            Rtc::clear_alarm(RtcAlarmId::a);
        }
        CHECK(lost == 0u);
        // The wake-up timer counts on through the initialization, a flag
        // every 32 RTCCLK, and the two verbs take eight.
        lost = 0;
        for (uint32_t phase = 0; phase < 3u * rtcclk; phase += 2u) {
            REQUIRE(Rtc::set_wakeup(RtcWakeupClock::div2, 15, false));
            while (!Rtc::flag(Flag::wakeup)) {
            }
            Rtc::clear_flags(Flag::wakeup);
            pass(30);
            SimBus::advance(phase);
            REQUIRE(Rtc::enter_init());
            REQUIRE(Rtc::exit_init());
            lost += Rtc::flag(Flag::wakeup) ? 0u : 1u;
            Rtc::clear_wakeup();
        }
        CHECK(lost == 0u);
    }
    SUBCASE("one line for both alarms: neither is left behind") {
        if constexpr (Machine::rtc_line_latched) {
            // As the next case, for the alarms, a tick apart.
            uint32_t left = 0;
            uint32_t together = 0;
            for (uint32_t phase = 0; phase < 3u * rtcclk; phase += 2u) {
                REQUIRE(Rtc::init(RtcPrescalers{0, 63}, noon));
                REQUIRE(Rtc::set_alarm(RtcAlarmId::a, {.subsecond_mask = 6, .subsecond = 20}));
                REQUIRE(Rtc::set_alarm(RtcAlarmId::b, {.subsecond_mask = 6, .subsecond = 19}));
                while (Rtc::subsecond() != 21u) {
                }
                SimBus::advance(phase);
                const uint32_t served = Rtc::alarm_isr();
                together += served == (Flag::alarm_a | Flag::alarm_b) ? 1u : 0u;
                Machine::exti.sample();
                left += Rtc::masked_status() != 0u && !Machine::exti.line[Machine::rtc_alarm_line].pending ? 1u : 0u;
                Rtc::clear_alarm(RtcAlarmId::a);
                Rtc::clear_alarm(RtcAlarmId::b);
            }
            CHECK(left == 0u);
            CHECK(together != 0u);
        }
    }
    SUBCASE("one line for the timestamp and the tampers: neither is left behind") {
        if constexpr (split && Machine::rtc_line_latched) {
            // A tamper stands and a timestamp comes: the body is entered at
            // every phase around it. Whatever still stands after the body has
            // the line's pending bit up, or nothing would call it again.
            using Tamp = TampG0<Machine>;
            constexpr SimPadName ts{'C', 13};
            const SimPadName pad = Machine::tamp.input[1].pad;
            uint32_t left = 0;
            uint32_t together = 0;
            Rtc::timestamp_interrupt(true);
            Tamp::wake_line_open();
            for (uint32_t phase = 0; phase < 4u * rtcclk; ++phase) {
                SimPads::drive(ts, false);
                SimPads::drive(pad, false);
                pass(8);
                (void)Rtc::timestamp_enable(true, false);
                REQUIRE(Tamp::arm({.index = 2, .trigger = TamperTrigger::low_level_or_rising_edge, .interrupt = true}));
                pass(8);
                SimPads::drive(pad, true);
                pass(4);
                SimPads::drive(ts, true);
                SimBus::advance(phase);
                const auto served = Tamp::tamper_stamp_isr();
                together += served.tamper != 0u && served.stamp != 0u ? 1u : 0u;
                Machine::exti.sample();
                const bool stands = Rtc::masked_status() != 0u || Tamp::masked_status() != 0u;
                left += stands && !Machine::exti.line[Machine::tamp_line].pending ? 1u : 0u;
                CHECK(Tamp::disarm(2));
                (void)Rtc::timestamp_enable(false);
                pass(8);
                (void)Tamp::tamper_stamp_isr();
                Rtc::clear_flags(Flag::all);
                Tamp::clear_flags(Tamp::Flag::all);
                pass(4);
            }
            CHECK(left == 0u);
            CHECK(together != 0u);
            SimPads::let_go(ts);
            SimPads::let_go(pad);
        }
    }
    SUBCASE("a tamper input's edges") {
        const auto run = [&](auto arm, auto disarm, auto flag, auto clear, SimPadName pad) {
            for (const bool falling : {false, true}) {
                SimPads::drive(pad, falling);
                pass(8);
                CHECK(arm(falling ? TamperTrigger::high_level_or_falling_edge : TamperTrigger::low_level_or_rising_edge));
                pass(8);
                CHECK_FALSE(flag());
                SimPads::drive(pad, !falling);
                pass(8);
                CHECK(flag());
                SimPads::drive(pad, falling);
                CHECK(disarm());
                clear();
                pass(4);
                CHECK_FALSE(flag());
            }
            SimPads::let_go(pad);
        };
        if constexpr (!split) {
            for (uint8_t i = 1; i <= Rtc::tamper_inputs; ++i) {
                run([i](TamperTrigger t) { return Rtc::tamper_arm({.index = i, .trigger = t}); },
                    [i] { return Rtc::tamper_disarm(i); }, [i] { return Rtc::flag(Rtc::tamper_flag(i)); },
                    [] {}, model.tamper[i - 1u].pad);
            }
        } else if constexpr (Machine::tamp_inputs != 0u) {
            using Tamp = TampG0<Machine>;
            for (uint8_t i = 1; i <= Tamp::input_count; ++i) {
                run([i](TamperTrigger t) { return Tamp::arm({.index = i, .trigger = t}); }, [i] { return Tamp::disarm(i); },
                    [i] { return Tamp::flag(Tamp::Flag::input(i)); }, [] { Tamp::clear_flags(Tamp::Flag::all); },
                    Machine::tamp.input[i - 1u].pad);
            }
        }
    }
    const auto broken = SimBus::take_breaches();
    INFO("breaches:\n" << joined(broken));
    CHECK(broken.empty());
}

} // namespace

TEST_CASE("version 2, as the STM32F4 has it") { run_all<F4Desk>(); }
TEST_CASE("version 3 and TAMP, as the STM32G0 has them") { run_all<G0Desk>(); }
TEST_CASE("version 3 and TAMP, as the STM32G4 has them") { run_all<G4Desk>(); }
TEST_CASE("the STM32H5's version 3 and TAMP") { run_all<H5Desk>(); }
TEST_CASE("version 2, its letters as a board runs them") { run_as_a_board<F4Desk>(); }
TEST_CASE("the STM32G0's, its letters as a board runs them") { run_as_a_board<G0Desk>(); }
TEST_CASE("the STM32G4's, its letters as a board runs them") { run_as_a_board<G4Desk>(); }
TEST_CASE("the STM32H5's, its letters as a board runs them") { run_as_a_board<H5Desk>(); }
TEST_CASE("version 2, from every phase of its dividers") { run_from_every_phase<F4Desk>(); }
TEST_CASE("the STM32G0's, from every phase of its dividers") { run_from_every_phase<G0Desk>(); }
TEST_CASE("the STM32G4's, from every phase of its dividers") { run_from_every_phase<G4Desk>(); }
TEST_CASE("the STM32H5's, from every phase of its dividers") { run_from_every_phase<H5Desk>(); }
TEST_CASE("version 2: what no board can stage") { staged<SimRtcF4>(); }
TEST_CASE("version 3 of the STM32G0: what no board can stage") { staged<SimRtcG0>(); }
TEST_CASE("version 3 of the STM32G4: what no board can stage") { staged<SimRtcG4>(); }
TEST_CASE("the STM32H5's: what no board can stage") { staged<SimRtcH5>(); }
