/*
 * rtc_v2_suite.hpp
 *
 * The test suite of ST's real-time clock, versions 2 and 3
 * (brio/st/rtc_v2.hpp), and of the TAMP block that stands beside version 3
 * (brio/st/tamp_g0.hpp): one set of letters for every chip that carries
 * them and for their models on a PC. It judges the drivers against the
 * manuals' description of the blocks (RM0383 chapter 17, RM0444 chapters 30
 * and 31, RM0481 chapters 51 and 52) and nothing else.
 *
 * NO WIRE. Everything is judged from the registers, with the calendar moved
 * to just before the event and its second made short: PREDIV_A = 0 and
 * PREDIV_S = 63 make a second of 64 RTCCLK cycles, 2 ms at 32768 Hz. "Tick"
 * below is one count of the sub-seconds.
 *
 * THE DESK is the type the suite is a template over:
 *
 *     struct Desk {
 *         using Chip = ...;                  // the chip's table (RtcV2Chip, and TampG0Chip where it has a TAMP)
 *         using Clock = ...;                 // the program's clock, running, and
 *         static constexpr Clock clock{};    // one object of it
 *         static constexpr uint32_t rtcclk_hz = 32768;   // RTCCLK's rate
 *         static bool open();                // the domain open and RTCCLK running, whatever was before
 *         static void gate(bool on);         // the power control's write access to the domain (DBP)
 *         static uint32_t cycles();          // a counter at Clock::hz, 32 bits
 *         static void idle();                // one turn of a wait with no register in it
 *         using Console = ...;               // where print() goes
 *         static inline ... bench;           // a TestBench, or anything with its verdicts' verbs
 *
 *         // Optional. An input whose pad idles at a level nobody has to
 *         // drive: the suite puts the chip's pull-up on it and arms the
 *         // tamper on the level it reads. Without it those letters skip.
 *         static constexpr uint8_t tamper_index = 1;
 *         static constexpr Chip::PinSel tamper_pad{...};
 *         static constexpr auto pull_up = ...;      // the family's word
 *         // Optional. A pad that shows the RTC's output, and its level.
 *         static void out_route(bool on);
 *         static bool out_level();
 *         // Where a tamper erases more than the backup registers (the
 *         // STM32H5's SRAM2): whether that erase still runs.
 *         static bool erasing();
 *     };
 *     using Suite = brio::RtcV2Suite<Desk>;
 *
 * The program binds the vectors its chip has: Suite::isr() and
 * Suite::tamp_isr() where the clock has one, Suite::alarm_isr(),
 * Suite::wakeup_isr() and Suite::stamp_isr() where it has three.
 *
 * WHAT IT LEAVES. A letter keeps the prescalers, the calibration, BYPSHAD
 * and the calendar and puts them back, so the calendar comes back late by
 * the letter's length; the backup registers it writes are put back too. The
 * alarms, the wake-up timer, the timestamp, the outputs and the tampers are
 * left off. On the STM32H5 the letters k, l and m erase what a tamper
 * erases, SRAM2 with it.
 *
 * WHERE THE BOUNDS COME FROM. A time is judged in RTCCLK cycles. The desk's
 * counter and RTCCLK come from two crystals: 200 parts per million between
 * them is allowed, which is 2^-12 of the span and a little less, and a
 * reading costs its own length, measured each time. What the core costs is
 * never in a bound but as that measure. A line on a board's console can wait
 * 4 ms for room, two of the short seconds, so what is timed is read before
 * anything is printed.
 */

#pragma once

#include <stdint.h>

#include <array>

#include "st/rtc_v2.hpp"
#include "st/tamp_g0.hpp"
#include "util/print.hpp"
#include "util/register.hpp"

#include "suite_tools.hpp"

namespace brio {

template <typename Desk>
class RtcV2Suite : SuiteTools<Desk> {
    using Tools = SuiteTools<Desk>;
    using Tools::say;
    using Tools::word;

    using C = typename Desk::Chip;
    using Rtc = RtcV2<C>;
    using Regs = typename Rtc::Regs;
    using Cr = typename Regs::Cr;
    using Flag = typename Rtc::Flag;

    static constexpr bool has_tamp = TampG0Chip<C>;
    static constexpr bool v2 = !Rtc::split_flags;
    static constexpr bool h5 = Rtc::has_binary_mode;
    static constexpr bool has_pad = requires { Desk::tamper_pad; };
    static constexpr bool has_out = requires { Desk::out_level(); };

    template <typename T>
    struct TampOf {
        using type = void;
    };
    template <TampG0Chip T>
    struct TampOf<T> {
        using type = TampG0<T>;
    };
    using Tamp = typename TampOf<C>::type;

    /// Core cycles in one RTCCLK cycle, rounded up.
    static constexpr uint32_t rtcclk = Desk::Clock::hz / Desk::rtcclk_hz + 1u;

    static constexpr RtcPrescalers fast{0, 63};
    static constexpr uint32_t fast_second = 64;
    static constexpr RtcDateTime noon{.hour = 12, .minute = 0, .second = 0, .day = 17, .month = 6, .year = 26, .weekday = 3};
    static constexpr RtcDateTime last_second{
        .hour = 23, .minute = 59, .second = 58, .day = 31, .month = 12, .year = 99, .weekday = 4};
    static constexpr RtcDateTime century_end{
        .hour = 23, .minute = 59, .second = 59, .day = 31, .month = 12, .year = 99, .weekday = 4};
    static constexpr RtcDateTime next_century{.day = 1, .month = 1, .year = 0, .weekday = 5};

public:
    RtcV2Suite() = delete;

    static void letters() {
        auto& b = Desk::bench;
        b.letter('a', "the two locks: the keys, the domain's gate, and what each verb leaves shut", locks);
        b.letter('b', "the registers against their description, and what the verbs write", registers);
        b.letter('c', "the initialization: what it allows, what is refused outside it, twenty in a row", initialization);
        b.letter('d', "the calendar's boundaries: every month's end, the leap years, the century", boundaries);
        b.letter('e', "a reading never tears: through the copies and of the running counters", reading);
        b.letter('f', "the alarms: each field compared and masked, the sub-seconds", alarms);
        b.letter('g', "the alarms' interrupt: both at one instant, none lost", alarm_interrupts);
        b.letter('h', "the wake-up timer: its five clocks, timed in RTCCLK", wakeup);
        b.letter('i', "the shift, the summer hour", shift);
        b.letter('j', "the calibration: a pulse more, some pulses less, timed over a second", calibration);
        b.letter('k', "the tampers: the erase, what keeps the registers, the interrupt", tampers);
        b.letter('l', "the timestamp: the first event kept, the second counted", timestamp);
        b.letter('m', "the backup registers", backups);
        if constexpr (h5) {
            b.letter('n', "the binary counter and the mixed mode", binary);
        }
        if constexpr (has_out) {
            b.letter('o', "the outputs on their pad", outputs);
        }
    }

    // ---- the vectors --------------------------------------------------------

    static void isr() {
        if constexpr (Rtc::split_flags && Rtc::one_vector) {
            tally(Rtc::isr());
        }
    }
    static void alarm_isr() {
        if constexpr (!Rtc::one_vector) {
            tally(Rtc::alarm_isr());
        }
    }
    static void wakeup_isr() {
        if constexpr (!Rtc::one_vector) {
            tally(Rtc::wakeup_isr());
        }
    }
    static void stamp_isr() {
        if constexpr (v2) {
            tally(Rtc::tamper_stamp_isr());
        } else if constexpr (has_tamp) {
            if constexpr (Tamp::shared_latched_line) {
                const auto served = Tamp::tamper_stamp_isr();
                tamper_served = tamper_served | served.tamper;
                tally(served.stamp);
            }
        }
    }
    static void tamp_isr() {
        if constexpr (has_tamp) {
            if constexpr (!Tamp::shared_latched_line) {
                const uint32_t served = Tamp::isr();
                tamper_entries = tamper_entries + 1u;
                tamper_served = tamper_served | served;
            }
        }
    }

private:
    // =========================================================================
    // Tools
    // =========================================================================

    static inline volatile uint32_t count_a = 0;
    static inline volatile uint32_t count_b = 0;
    static inline volatile uint32_t count_wake = 0;
    static inline volatile uint32_t stamp_served = 0;
    static inline volatile uint32_t tamper_served = 0;
    static inline volatile uint32_t entries = 0;
    static inline volatile uint32_t tamper_entries = 0;   ///< of a TAMP body of its own

    static void tally(uint32_t served) {
        entries = entries + 1u;
        count_a = count_a + ((served & Flag::alarm_a) != 0u ? 1u : 0u);
        count_b = count_b + ((served & Flag::alarm_b) != 0u ? 1u : 0u);
        count_wake = count_wake + ((served & Flag::wakeup) != 0u ? 1u : 0u);
        stamp_served = stamp_served | (served & (Flag::timestamp | Flag::timestamp_overflow));
        if constexpr (v2) {
            tamper_served = tamper_served | (served & Flag::tamper);
        }
    }
    static void forget() {
        count_a = 0;
        count_b = 0;
        count_wake = 0;
        stamp_served = 0;
        tamper_served = 0;
        entries = 0;
        tamper_entries = 0;
    }

    static void vectors(bool on) {
        for (const typename C::Irq line : {Rtc::alarm_irq(), Rtc::wakeup_irq(), Rtc::tamper_stamp_irq()}) {
            on ? C::Interrupts::enable(line) : C::Interrupts::disable(line);
        }
        if constexpr (has_tamp) {
            on ? C::Interrupts::enable(Tamp::irq()) : C::Interrupts::disable(Tamp::irq());
        }
    }

    template <typename Cond>
    static bool within_rtcclk(uint32_t n, Cond cond) {
        return Tools::wait(cond, n * rtcclk);
    }
    static void pass(uint32_t n) { Tools::pause(n * rtcclk); }

    /// Wait for a shift to be done and say how long SHPF stood: the manual
    /// gives no time, and 12 ck_apre were measured on an STM32G0
    /// (docs/stm32g0/rtc.md). A second of the wall is the bound, and that it
    /// falls within it is what a letter judges.
    static bool shifted() {
        const uint32_t t0 = Desk::cycles();
        const bool fell = within_rtcclk(Desk::rtcclk_hz, [] { return !Rtc::shift_pending(); });
        const int64_t stood = in_rtcclk(Desk::cycles() - t0);
        if (stood > longest_shift) {
            longest_shift = stood;
        }
        return fell;
    }
    static inline int64_t longest_shift = 0;

    /// Whether the erase that a tamper or erase() began is over. The
    /// STM32H5's takes SRAM2 with the backup registers and blocks the access
    /// to them as it runs (RM0481 table 569): they read 0 and a store is
    /// lost. It lasts one AHB clock a word (6.3.4), 32768 for the largest
    /// SRAM2, 128 Kbytes; twice that is waited, after four RTCCLK cycles for
    /// the erase to have begun.
    static bool erase_over() {
        if constexpr (requires { Desk::erasing(); }) {
            pass(4);
            return Tools::wait([] { return !Desk::erasing(); }, 2u * 32768u);
        } else {
            return true;
        }
    }

    /// Off, all that can raise a flag, and every flag down.
    static void quiet() {
        vectors(false);
        Rtc::clear_alarm(RtcAlarmId::a);
        Rtc::clear_alarm(RtcAlarmId::b);
        Rtc::clear_wakeup();
        Rtc::timestamp_interrupt(false);
        (void)Rtc::timestamp_enable(false);
        Rtc::timestamp_on_tamper(false);
        (void)Rtc::calibration_output(false);
        if constexpr (v2) {
            Rtc::alarm_output(RtcOutput::off);
            Rtc::tamper_interrupt(false);
            (void)Rtc::tamper_disarm(1);
            (void)Rtc::tamper_disarm(2);
        } else {
            Rtc::timestamp_internal(false);
            Rtc::alarm_output(RtcOutput::off);
            (void)Rtc::output2(false);
        }
        if constexpr (has_tamp) {
            for (uint8_t y = 1; y <= 16u; ++y) {
                (void)Tamp::internal_tamper(y, false);
            }
            if constexpr (Tamp::input_count != 0u) {
                for (uint8_t i = 1; i <= Tamp::input_count; ++i) {
                    (void)Tamp::disarm(i);
                }
            }
            if constexpr (Tamp::has_potential_mode) {
                Tamp::block(false);
            }
            Tamp::clear_flags(Tamp::Flag::all);
        }
        Rtc::clear_flags(Flag::all);
        pass(4);
        forget();
    }

    /// The domain open and quiet for a letter, and as it was after it.
    class Kept {
    public:
        Kept() {
            ok = Desk::open();
            if (!ok) {
                Desk::bench.verdict("the domain is open and RTCCLK runs", false);
                return;
            }
            quiet();
            bypass_ = Rtc::bypass_shadow();
            setup_ = Rtc::setup();
            calibration_ = Rtc::calibration();
            (void)Rtc::wait_sync();
            set_ = Rtc::calendar_set() && at(now_);
        }
        ~Kept() {
            if (!ok) {
                return;
            }
            Desk::gate(true);
            quiet();
            (void)Rtc::init(setup_, set_ && rtc_datetime_valid(now_.time) ? now_.time : RtcDateTime{});
            (void)Rtc::calibrate(calibration_);
            Rtc::bypass_shadow(bypass_);
        }
        Kept(const Kept&) = delete;
        Kept& operator=(const Kept&) = delete;
        bool ok = false;

    private:
        bool bypass_ = false;
        bool set_ = false;
        RtcSetup setup_{};
        RtcCalibration calibration_{};
        RtcReading now_{};
    };

    /// A reading, asked again while the counters move under it.
    static bool at(RtcReading& r) {
        return Tools::wait([&] { return Rtc::read(r); }, 8u * rtcclk);
    }
    static uint32_t of_day(const RtcDateTime& t) { return (t.hour * 60u + t.minute) * 60u + t.second; }
    /// Where the calendar stands in its day, in ticks of a second of `n`.
    static int64_t ticks(const RtcReading& r, uint32_t n) {
        return static_cast<int64_t>(of_day(r.time)) * n + (n - 1u) - r.subsecond;
    }
    static int64_t position(uint32_t n) {
        RtcReading r{};
        return at(r) ? ticks(r, n) : -1;
    }
    /// The instant of a change of the sub-seconds, by the desk's counter, and
    /// where the calendar stands then.
    struct Instant {
        uint32_t cycles = 0;
        int64_t ticks = -1;
    };
    static Instant instant(uint32_t n) {
        const uint32_t before = Rtc::subsecond();
        uint32_t ss = before;
        (void)Tools::wait([&] {
            ss = Rtc::subsecond();
            return ss != before;
        }, 8u * rtcclk);
        Instant i{Desk::cycles(), -1};
        // The time comes from a copy of its own (30.3.9: two readings within
        // an RTCCLK cycle can disagree), the ticks since the change taken off.
        RtcReading r{};
        if (Rtc::wait_sync() && at(r)) {
            i.ticks = ticks(r, n) - (ss + n - r.subsecond) % n;
        }
        return i;
    }
    /// A span of the desk's counter in RTCCLK cycles, rounded to the nearest.
    static int64_t in_rtcclk(uint32_t cycles) {
        return static_cast<int64_t>((static_cast<uint64_t>(cycles) * Desk::rtcclk_hz + Desk::Clock::hz / 2u) /
                                    Desk::Clock::hz);
    }

    static bool same(const RtcDateTime& a, const RtcDateTime& b) {
        return rtc_time_register(a) == rtc_time_register(b) && rtc_date_register(a) == rtc_date_register(b);
    }
    static void show(const char* what, const RtcDateTime& t) {
        say(what, " ", t.year, "-", t.month, "-", t.day, " (", t.weekday, ") ", t.hour, ":", t.minute, ":", t.second);
    }

    /// Whether the keys' lock holds: a store to CALR with no key is lost.
    static bool shut() {
        const uint32_t was = Rtc::calr();
        if (!within_rtcclk(8u * 128u, [] { return !Rtc::recalibration_pending(); })) {
            return false;
        }
        Rtc::calr_unprotected(was ^ 0x10u);
        const bool held = Rtc::calr() == was;
        if (!held) {
            (void)Rtc::calibrate({});
        }
        return held;
    }

    // =========================================================================
    // a - the two locks
    // =========================================================================
    static void locks() {
        auto& b = Desk::bench;
        const Kept kept;
        if (!kept.ok) {
            return;
        }
        (void)Rtc::init(fast, noon);
        (void)Rtc::calibrate({});
        b.verdict("with no key a store to CALR is lost", shut());

        Rtc::unlock();
        (void)within_rtcclk(8, [] { return !Rtc::recalibration_pending(); });
        Rtc::calr_unprotected(0x20u);
        b.verdict("0xCA and 0x53 open it", Rtc::calr() == 0x20u);
        Rtc::lock();
        b.verdict("another value shuts it", shut());
        Rtc::regs().WPR = Rtc::key_unlock2;
        b.verdict("the second key alone does not open it", shut());
        Rtc::regs().WPR = Rtc::key_unlock1;
        Rtc::regs().WPR = 0x54u;
        b.verdict("nor the first and a wrong one", shut());

        // Each verb opens the lock around its own stores and shuts it again.
        const auto leaves_shut = [&](const char* verb, auto call) {
            call();
            b.verdict(verb, ": the lock is shut after it", shut());
        };
        leaves_shut("init()", [] { (void)Rtc::init(fast, noon); });
        leaves_shut("wait_sync()", [] { (void)Rtc::wait_sync(); });
        leaves_shut("bypass_shadow()", [] { Rtc::bypass_shadow(true); });
        leaves_shut("set_alarm()", [] { (void)Rtc::set_alarm(RtcAlarmId::a, {}, false); });
        leaves_shut("clear_alarm()", [] { Rtc::clear_alarm(RtcAlarmId::a); });
        leaves_shut("set_wakeup()", [] { (void)Rtc::set_wakeup(RtcWakeupClock::div16, 100, false); });
        leaves_shut("clear_wakeup()", [] { Rtc::clear_wakeup(); });
        leaves_shut("calibrate()", [] { (void)Rtc::calibrate({}); });
        leaves_shut("shift()", [] { (void)Rtc::shift(false, 1); });
        b.verdict("the shift ends", shifted());
        leaves_shut("shift_hour()", [] { Rtc::shift_hour(true); });
        leaves_shut("daylight_flag()", [] { Rtc::daylight_flag(false); });
        leaves_shut("timestamp_enable()", [] {
            (void)Rtc::timestamp_enable(true);
            (void)Rtc::timestamp_enable(false);
        });
        leaves_shut("timestamp_interrupt()", [] { Rtc::timestamp_interrupt(false); });
        leaves_shut("alarm_output()", [] { Rtc::alarm_output(RtcOutput::off); });
        leaves_shut("calibration_output()", [] { (void)Rtc::calibration_output(false); });

        // The domain's gate is over everything, keys or no keys.
        (void)Rtc::calibrate({});
        (void)Rtc::init(fast, noon);
        const uint32_t prer = Rtc::prer();
        const uint32_t kept_word = first_backup();
        Desk::gate(false);
        b.verdict("the gate shut: calibrate() says the store was lost", !Rtc::calibrate({.minus = 64}));
        b.verdict("the gate shut: set_alarm() too", !Rtc::set_alarm(RtcAlarmId::a, {.second = 9, .mask_seconds = false}, false));
        b.verdict("the gate shut: set_wakeup() too", !Rtc::set_wakeup(RtcWakeupClock::div16, 0x1234, false));
        b.verdict("the gate shut: init() too", !Rtc::init(RtcPrescalers{1, 31}, noon));
        first_backup(~kept_word);
        const bool held = Rtc::prer() == prer && first_backup() == kept_word && Rtc::calr() == 0u;
        Desk::gate(true);
        b.verdict("and nothing moved", held);
    }

    static uint32_t first_backup() {
        if constexpr (has_tamp) {
            return Tamp::backup(0);
        } else {
            return Rtc::backup(0);
        }
    }
    static void first_backup(uint32_t v) {
        if constexpr (has_tamp) {
            (void)Tamp::backup(0, v);
        } else {
            (void)Rtc::backup(0, v);
        }
    }

    // =========================================================================
    // b - the registers
    // =========================================================================

    /// The bits that take a one and give it back, against the description's.
    template <typename Word>
    static void writable(const char* name, Word& reg, const Register& r) {
        const uint32_t was = reg;
        const uint32_t rw = r.bits(Access::rw);
        Rtc::unlock();
        reg = rw | (r.reset & ~r.defined());
        const uint32_t ones = reg;
        reg = r.reset & ~r.defined();
        const uint32_t zeros = reg;
        reg = was;
        Rtc::lock();
        Desk::bench.verdict(name, ": the described bits, and no other, hold what is written",
                            (ones & r.defined()) == rw && (zeros & r.defined()) == 0u);
    }
    static bool cr_field(uint32_t mask, uint32_t value) { return (Rtc::cr() & mask) == value; }

    static void registers() {
        auto& b = Desk::bench;
        const Kept kept;
        if (!kept.ok) {
            return;
        }
        (void)Rtc::init(fast, noon);
        writable("ALRMAR", Rtc::regs().ALRMAR, Regs::Alrmar::reg);
        writable("ALRMASSR", Rtc::regs().ALRMASSR, Regs::Alrmassr::reg);
        writable("ALRMBR", Rtc::regs().ALRMBR, Regs::Alrmbr::reg);
        writable("ALRMBSSR", Rtc::regs().ALRMBSSR, Regs::Alrmbssr::reg);
        writable("WUTR", Rtc::regs().WUTR, Regs::Wutr::reg);

        Rtc::daylight_flag(true);
        b.verdict("the summer hour's note is CR.BKP", cr_field(Cr::bkp, Cr::bkp) && Rtc::daylight_flag());
        Rtc::daylight_flag(false);
        b.verdict("and comes off", cr_field(Cr::bkp, 0) && !Rtc::daylight_flag());

        // The timestamp's input: off while its edge changes, and left alone by a call that changes nothing.
        (void)Rtc::timestamp_enable(true, true);
        b.verdict("the timestamp on a falling edge", cr_field(Cr::tse | Cr::tsedge, Cr::tse | Cr::tsedge) && Rtc::timestamp_enabled());
        const bool moving = Rtc::timestamp_enable(true, false);
        b.verdict("moved to the rising one", cr_field(Cr::tse | Cr::tsedge, Cr::tse));
        // ES0621 2.12.3: an input switched off as it watched the falling edge.
        b.verdict("which owes a stray flag where the chip's sheet says so", moving == C::rtc_stamp_off_raises);
        pass(8);
        b.verdict("and nothing else", !Rtc::flag(Flag::timestamp_overflow));
        Rtc::clear_flags(Flag::all);
        pass(1);
        b.verdict("switched off from the rising edge it owes no stray flag",
                  !Rtc::timestamp_enable(false) && !Rtc::timestamp_enabled());
        (void)Rtc::timestamp_enable(true, true);
        b.verdict("a call that changes nothing owes none", !Rtc::timestamp_enable(true, true));
        const bool stray = Rtc::timestamp_enable(false);
        b.verdict("switched off from the falling one it answers as the move did",
                  stray == C::rtc_stamp_off_raises);
        pass(8);
        Rtc::clear_flags(Flag::all);

        Rtc::timestamp_interrupt(true);
        b.verdict("the timestamp's interrupt, and its line open",
                  cr_field(Cr::tsie, Cr::tsie) && Rtc::wake_line_is_open(Rtc::tamper_stamp_exti_line));
        Rtc::timestamp_interrupt(false);
        b.verdict("and off", cr_field(Cr::tsie, 0));
        Rtc::timestamp_on_tamper(true);
        const bool on = Rtc::timestamp_on_tamper();
        Rtc::timestamp_on_tamper(false);
        b.verdict("the timestamp on a tamper, on and off", on && !Rtc::timestamp_on_tamper());

        // The outputs.
        if constexpr (v2) {
            using T = typename Regs::Tafcr;
            Rtc::alarm_output(RtcOutput::wakeup, true, true);
            b.verdict("the alarm output: the wake-up flag, active low, push-pull",
                      cr_field(Cr::osel | Cr::pol, Cr::osel.of(3) | Cr::pol) && (Rtc::tafcr() & T::alarmouttype) != 0u &&
                          Rtc::alarm_output() == RtcOutput::wakeup);
            Rtc::alarm_output(RtcOutput::alarm_b);
            b.verdict("alarm B, active high, open drain",
                      cr_field(Cr::osel | Cr::pol, Cr::osel.of(2)) && (Rtc::tafcr() & T::alarmouttype) == 0u);
        } else {
            Rtc::alarm_output(RtcOutput::wakeup, true, true, true, true);
            const uint32_t all = Cr::osel | Cr::tampoe | Cr::pol | Cr::tampalrm_type | Cr::tampalrm_pu;
            b.verdict("the alarm output: the wake-up flag and the tampers, active low, open drain, pulled up",
                      cr_field(all, all) && Rtc::alarm_output() == RtcOutput::wakeup);
            Rtc::alarm_output(RtcOutput::alarm_b);
            b.verdict("alarm B alone, active high, push-pull", cr_field(all, Cr::osel.of(2)));
            Rtc::timestamp_internal(true);
            const bool internal = Rtc::timestamp_internal() && cr_field(Cr::itse, Cr::itse);
            Rtc::timestamp_internal(false);
            b.verdict("the supply's timestamp, on and off", internal && !Rtc::timestamp_internal());
            const bool second = Rtc::output2(true, h5);
            b.verdict("the second output pad", second && cr_field(Cr::out2en, Cr::out2en));
            if constexpr (h5) {
                b.verdict("on PB2", (Rtc::regs().OR & Regs::Or::out2_rmp) != 0u);
            }
            b.verdict("and back", Rtc::output2(false) && cr_field(Cr::out2en, 0));
            if constexpr (!h5) {
                b.verdict("PB2 is the STM32H5's word: refused", !Rtc::output2(true, true) && cr_field(Cr::out2en, 0));
            } else if constexpr (!C::rtc_out2_first_pad) {
                b.verdict("a pad the package has not is refused", !Rtc::output2(true, false) && cr_field(Cr::out2en, 0));
            }
        }
        Rtc::alarm_output(RtcOutput::off);
        // 512 Hz is RTCCLK / 64 out of the asynchronous prescaler, 1 Hz
        // ck_apre / 256 out of the synchronous one: 30.3.15's two conditions.
        b.verdict("no 512 Hz with PREDIV_A = 0", !Rtc::calibration_output(true, RtcCalibOutput::hz512) && !Rtc::calibration_output());
        b.verdict("no 1 Hz with PREDIV_S = 63", !Rtc::calibration_output(true, RtcCalibOutput::hz1) && !Rtc::calibration_output());
        (void)Rtc::init(RtcPrescalers{}, noon);
        b.verdict("512 Hz with 127 and 255", Rtc::calibration_output(true, false) && cr_field(Cr::coe | Cr::cosel, Cr::coe));
        b.verdict("1 Hz too", Rtc::calibration_output(true, true) && cr_field(Cr::coe | Cr::cosel, Cr::coe | Cr::cosel));
        b.verdict("and off", Rtc::calibration_output(false) && cr_field(Cr::coe | Cr::cosel, 0));

        b.verdict("the reference clock outside the initialization is refused, with 127 and 255 too",
                  !Rtc::reference_clock(true) && !Rtc::reference_clock());

        const bool frozen = Rtc::debug_freeze();
        Rtc::debug_freeze(!frozen);
        const bool moved = Rtc::debug_freeze() != frozen;
        Rtc::debug_freeze(frozen);
        b.verdict("the debugger's freeze, turned and put back", moved && Rtc::debug_freeze() == frozen);
    }

    // =========================================================================
    // c - the initialization
    // =========================================================================
    static void initialization() {
        auto& b = Desk::bench;
        const Kept kept;
        if (!kept.ok) {
            return;
        }
        const bool begun = Rtc::init(fast, noon);
        RtcReading r{};
        const bool got = at(r);
        b.verdict("init()", begun);
        b.verdict("the prescalers read back", Rtc::prescalers().async == fast.async && Rtc::prescalers().sync == fast.sync);
        b.verdict("a year that is not 0 says the calendar was set", Rtc::calendar_set());
        b.verdict("the calendar runs from what was given", got && of_day(r.time) - of_day(noon) <= 1u && r.time.day == noon.day &&
                                                               r.time.month == noon.month && r.time.year == noon.year &&
                                                               r.time.weekday == noon.weekday);

        const uint32_t prer = Rtc::prer();
        b.verdict("outside the mode the prescalers are refused", !Rtc::set_prescalers({1, 31}) && Rtc::prer() == prer);
        b.verdict("and the calendar", !Rtc::set_calendar(last_second));
        b.verdict("and the reference clock", !Rtc::reference_clock(true) && !Rtc::reference_clock());
        if constexpr (h5) {
            b.verdict("and the counter's mode", !Rtc::set_mode(RtcMode::mixed, 1) && Rtc::mode() == RtcMode::bcd);
        }
        if constexpr (v2) {
            b.verdict("and the coarse calibration", !Rtc::coarse_calibrate(true, {.steps = 3}) && Rtc::calibr() == 0u);
        }
        b.verdict("a date that does not exist is refused whole",
                  !Rtc::init(fast, {.day = 30, .month = 2, .year = 24}) && Rtc::prer() == prer && !Rtc::in_init());
        b.verdict("a prescaler past its field too", !Rtc::init(RtcPrescalers{128, 63}, noon) && Rtc::prer() == prer);
        if constexpr (!h5) {
            b.verdict("a mode the version has not too", !Rtc::init(RtcSetup{.mode = RtcMode::mixed, .prescalers = fast}, noon));
        } else {
            b.verdict("a step of the mixed mode past its field too",
                      !Rtc::init(RtcSetup{.mode = RtcMode::mixed, .prescalers = {1, 31}, .bcdu = 8}, noon) && Rtc::prer() == prer);
            Rtc::timestamp_on_tamper(true);
            b.verdict("while a tamper takes a timestamp the mode is not entered", !Rtc::enter_init() && !Rtc::in_init());
            Rtc::timestamp_on_tamper(false);
        }

        // INITF comes after "around 2 RTCCLK" (30.3.8): four, with the wait's
        // own turn and a cycle of phase. The calendar starts four after the
        // way out, and the copy comes with the next: eight likewise.
        uint32_t t0 = Desk::cycles();
        const bool in = Rtc::enter_init();
        const uint32_t entered = Desk::cycles() - t0;
        b.verdict("the initialization mode is entered", in && Rtc::in_init());
        b.at_most("RTCCLK cycles it took", in_rtcclk(entered), 4);
        RtcReading none{.subsecond = 77};
        if (!Rtc::bypass_shadow()) {
            b.verdict("no copy stands in it, and a reading says so", !Rtc::read(none) && none.subsecond == 77u);
        }
        const uint32_t tr = Rtc::regs().TR;
        const uint32_t ss = Rtc::regs().SSR;
        touch(Rtc::regs().DR);
        pass(3u * fast_second);
        b.verdict("the calendar stands still in it", Rtc::regs().TR == tr && Rtc::regs().SSR == ss);
        touch(Rtc::regs().DR);
        b.verdict("the reference clock wants 127 and 255", !Rtc::reference_clock(true) && !Rtc::reference_clock());
        b.verdict("which are taken", Rtc::set_prescalers({127, 255}) && Rtc::prescalers().async == 127u);
        if constexpr (v2) {
            b.verdict("the coarse calibration, in the mode",
                      Rtc::coarse_calibrate(true, {.negative = true, .steps = 5}) && Rtc::coarse_calibration_enabled() &&
                          Rtc::coarse_calibration().steps == 5u && Rtc::coarse_calibration().negative);
            b.verdict("the smooth one is refused beside it", !Rtc::calibrate({.minus = 8}) && Rtc::calr() == 0u);
            b.verdict("and the reference clock", !Rtc::reference_clock(true));
            b.verdict("the coarse one comes off", Rtc::coarse_calibrate(false) && !Rtc::coarse_calibration_enabled() &&
                                                      Rtc::calibr() == 0u);
            // 17.3.10 of RM0383: PREDIV_A of 6 at least.
            b.verdict("with PREDIV_A under 6 it is refused",
                      Rtc::set_prescalers({5, 255}) && !Rtc::coarse_calibrate(true, {.steps = 1}) && Rtc::calibr() == 0u);
            (void)Rtc::set_prescalers({127, 255});
        }
        b.verdict("the reference clock, on", Rtc::reference_clock(true) && Rtc::reference_clock());
        b.verdict("a date that does not exist is refused in it", !Rtc::set_calendar({.day = 31, .month = 4}));
        b.verdict("a shift is refused beside the reference", !Rtc::shift(false, 1));
        if constexpr (h5) {
            b.verdict("a counter of 32 bits too", !Rtc::set_mode(RtcMode::mixed, 1) && Rtc::mode() == RtcMode::bcd);
            b.verdict("and init() says so", !Rtc::init(RtcSetup{.mode = RtcMode::mixed}, noon) && Rtc::enter_init());
        }
        b.verdict("and off", Rtc::reference_clock(false) && !Rtc::reference_clock());
        b.verdict("the smallest second", Rtc::set_prescalers(fast));
        Rtc::unlock();
        Rtc::regs().CR = Rtc::regs().CR | Cr::fmt;
        Rtc::lock();
        b.verdict("a calendar, of 24 hours whatever the format was", Rtc::set_calendar(noon) && (Rtc::cr() & Cr::fmt) == 0u);
        t0 = Desk::cycles();
        const bool out = Rtc::exit_init();
        const uint32_t left = Desk::cycles() - t0;
        b.verdict("the mode is left with a copy taken", out && !Rtc::in_init() && (Rtc::bypass_shadow() || Rtc::synchronized()));
        b.at_most("RTCCLK cycles it took", in_rtcclk(left), 8);

        // Twice within two RTCCLK cycles corrupts the calendar (ES0548
        // 2.9.1): the driver's wait is what twenty in a row stand on.
        uint32_t good = 0;
        for (uint8_t i = 0; i < 20u; ++i) {
            RtcDateTime t = noon;
            t.minute = i;
            t.day = static_cast<uint8_t>(1u + i);
            const bool ok = Rtc::init(fast, t) && at(r);
            good += ok && r.time.minute == i && r.time.day == t.day && of_day(r.time) - of_day(t) <= 1u ? 1u : 0u;
        }
        b.equals("initializations in a row whose calendar is right", good, 20);
        Rtc::bypass_shadow(true);
        const bool ok = Rtc::init(fast, noon);
        b.verdict("one with BYPSHAD set leaves it set", ok && Rtc::bypass_shadow());

        b.verdict("a year 0 reads as a calendar never set", Rtc::init(fast, {.year = 0}) && !Rtc::calendar_set());
    }

    // =========================================================================
    // d - the boundaries
    // =========================================================================
    static void boundaries() {
        auto& b = Desk::bench;
        const Kept kept;
        if (!kept.ok) {
            return;
        }
        const auto crosses = [&](const char* name, RtcDateTime from, const RtcDateTime& to) {
            RtcReading r{};
            const bool set = Rtc::init(fast, from);
            // One second, and as much again for the way out of init().
            const bool moved = within_rtcclk(2u * fast_second, [&] { return at(r) && r.time.second != from.second; });
            const bool ok = set && moved && same(r.time, to);
            b.verdict(name, ok);
            if (!ok) {
                show("found", r.time);
            }
        };
        crosses("a second", {.second = 8, .year = 1}, {.second = 9, .year = 1});
        crosses("ten seconds", {.second = 9, .year = 1}, {.second = 10, .year = 1});
        crosses("a minute", {.minute = 9, .second = 59, .year = 1}, {.minute = 10, .year = 1});
        crosses("an hour", {.hour = 9, .minute = 59, .second = 59, .year = 1}, {.hour = 10, .year = 1});
        crosses("midnight, a Sunday", {.hour = 23, .minute = 59, .second = 59, .day = 9, .year = 1, .weekday = 7},
                {.day = 10, .year = 1, .weekday = 1});
        constexpr uint8_t days[]{31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
        for (uint8_t m = 1; m <= 12u; ++m) {
            const bool last = m == 12u;
            crosses("a month's end", {.hour = 23, .minute = 59, .second = 59, .day = days[m - 1u], .month = m, .year = 23, .weekday = 2},
                    {.day = 1, .month = static_cast<uint8_t>(last ? 1u : m + 1u), .year = static_cast<uint8_t>(last ? 24 : 23),
                     .weekday = 3});
        }
        crosses("28 February of a leap year", {.hour = 23, .minute = 59, .second = 59, .day = 28, .month = 2, .year = 24, .weekday = 3},
                {.day = 29, .month = 2, .year = 24, .weekday = 4});
        crosses("29 February", {.hour = 23, .minute = 59, .second = 59, .day = 29, .month = 2, .year = 24, .weekday = 4},
                {.day = 1, .month = 3, .year = 24, .weekday = 5});
        if constexpr (v2) {
            crosses("the century", century_end, next_century);
        } else {
            // "The calendar is then frozen and cannot overflow", in the words
            // on the overflow's tamper (31.6.1, RM0481 51.3.2). With that
            // tamper off, as here, the manuals do not say it in so many
            // words: what the chip does is printed. Letter k judges it armed.
            RtcReading r{};
            const bool set = Rtc::init(fast, century_end);
            const bool moved = within_rtcclk(2u * fast_second, [&] { return at(r) && r.time.second != century_end.second; });
            say("the century's last second, its tamper off: the calendar ", moved ? "goes on" : "stands");
            show("found", r.time);
            b.verdict("the century's end: the calendar stands at it, or begins the next", set && same(r.time, moved ? next_century : century_end));
        }
    }

    // =========================================================================
    // e - the reading
    // =========================================================================

    /// Readings one after the other, each held against the last and the
    /// desk's counter: how many disagree. A tear is worth a second, 64 ticks.
    static uint32_t torn(uint32_t readings, bool spaced) {
        uint32_t wrong = 0;
        RtcReading r{};
        if (!at(r)) {
            return readings;
        }
        int64_t last = ticks(r, fast_second);
        uint32_t begun = Desk::cycles();
        uint32_t ended = begun;
        for (uint32_t i = 0; i < readings; ++i) {
            if (spaced) {
                Tools::pause(rtcclk + word(i) % rtcclk);
            }
            const uint32_t from = Desk::cycles();
            if (!at(r)) {
                ++wrong;
                continue;
            }
            const uint32_t to = Desk::cycles();
            const int64_t here = ticks(r, fast_second);
            // Between the two instants read lie at least from - ended cycles
            // and at most to - begun; the copy is up to one RTCCLK old, the
            // tick is one, and one more is the rounding's.
            const int64_t least = in_rtcclk(from - ended) - 3;
            const int64_t most = in_rtcclk(to - begun) + 3;
            wrong += here - last < least || here - last > most ? 1u : 0u;
            last = here;
            begun = from;
            ended = to;
        }
        return wrong;
    }

    static void reading() {
        auto& b = Desk::bench;
        const Kept kept;
        if (!kept.ok) {
            return;
        }
        (void)Rtc::init(fast, noon);
        Rtc::bypass_shadow(false);
        if constexpr (C::rtc_shadow_sound) {
            b.verdict("the copies are in use", !Rtc::bypass_shadow() && Rtc::wait_sync() && Rtc::synchronized());
            b.equals("of 400 readings through the copies, torn", torn(400, true), 0);
            // Ten waits lie on ten copies, nine RTCCLK cycles apart at least;
            // one goes to the rounding.
            const uint32_t w0 = Desk::cycles();
            uint32_t waited = 0;
            for (uint8_t i = 0; i < 10u; ++i) {
                waited += Rtc::wait_sync() ? 1u : 0u;
            }
            b.verdict("each wait_sync() waits for a copy of its own", waited == 10u && in_rtcclk(Desk::cycles() - w0) >= 8);
            // SSR read alone holds the time and the date until DR is read.
            (void)Rtc::subsecond();
            pass(3u * fast_second);
            RtcReading r{};
            const uint32_t t0 = Desk::cycles();
            const int64_t p0 = position(fast_second);
            (void)Rtc::subsecond();
            pass(3u * fast_second);
            const bool got = at(r);
            const int64_t moved = ticks(r, fast_second) - p0;
            b.verdict("subsecond() gives back the hold it takes",
                      got && moved >= 3 * static_cast<int64_t>(fast_second) - 3 && moved <= in_rtcclk(Desk::cycles() - t0) + 3);
        } else {
            b.verdict("a chip whose copies are doubted keeps BYPSHAD set", Rtc::bypass_shadow());
        }
        Rtc::bypass_shadow(true);
        b.verdict("the running counters are in use", Rtc::bypass_shadow() && Rtc::wait_sync());
        b.equals("of 400 readings of them, torn", torn(400, false), 0);
        uint32_t wrong = 0;
        for (uint32_t i = 0; i < 400u; ++i) {
            wrong += Rtc::subsecond() > fast.sync ? 1u : 0u;
        }
        b.equals("sub-seconds past PREDIV_S among 400", wrong, 0);

        // The hour in milliseconds, for timing a sleep.
        RtcDateTime t = noon;
        t.minute = 2;
        t.second = 3;
        (void)Rtc::init(fast, t);
        const uint32_t ms = Rtc::time_of_hour_ms();
        b.within("the milliseconds of the hour at 2:03", ms, 123'000u, 125'000u, "ms");
        b.verdict("a span over the hour", Rtc::elapsed_ms(3'599'000u, 1'500u) == 2'500u && Rtc::elapsed_ms(10, 30) == 20u);
    }

    // =========================================================================
    // f - the alarms
    // =========================================================================

    /// Set the calendar to `from` and the alarm, and say whether its flag
    /// came within `seconds`; `seen` is the time read then.
    static bool rings(RtcAlarmId id, const RtcDateTime& from, const RtcAlarm& a, uint32_t seconds, RtcReading& seen) {
        Rtc::clear_alarm(id);
        if (!Rtc::init(fast, from) || !Rtc::set_alarm(id, a, false)) {
            return false;
        }
        const bool rang = within_rtcclk(seconds * fast_second, [&] { return Rtc::flag(Rtc::alarm_flag(id)); });
        return at(seen) && rang;
    }

    static void alarms() {
        auto& b = Desk::bench;
        const Kept kept;
        if (!kept.ok) {
            return;
        }
        const RtcDateTime from{.hour = 12, .minute = 34, .second = 56, .day = 17, .month = 6, .year = 26, .weekday = 3};
        // Every field compared, and every field right two seconds on.
        const RtcAlarm exact{.hour = 12, .minute = 34, .second = 58, .day = 17, .weekday_select = false,
                             .mask_date = false, .mask_hours = false, .mask_minutes = false, .mask_seconds = false};
        RtcReading seen{};
        for (const RtcAlarmId id : {RtcAlarmId::a, RtcAlarmId::b}) {
            const char* which = id == RtcAlarmId::a ? " (A)" : " (B)";
            b.verdict("an alarm with every field compared rings", which, rings(id, from, exact, 4, seen));
            b.verdict("at its second", which, seen.time.second == 58u && seen.time.minute == 34u);
            Rtc::clear_alarm(id);
            b.verdict("clear_alarm() takes the flag and the enable", which,
                      within_rtcclk(1, [&] { return !Rtc::flag(Rtc::alarm_flag(id)); }) && !Rtc::alarm_enabled(id));

            struct Field {
                const char* name;
                RtcAlarm wrong, masked;
            };
            RtcAlarm s = exact, m = exact, h = exact, d = exact;
            s.second = 30;
            m.minute = 35;
            h.hour = 13;
            d.day = 18;
            RtcAlarm sm = s, mm = m, hm = h, dm = d;
            sm.mask_seconds = mm.mask_minutes = hm.mask_hours = dm.mask_date = true;
            for (const Field& f : {Field{"the seconds", s, sm}, Field{"the minutes", m, mm}, Field{"the hours", h, hm},
                                   Field{"the date", d, dm}}) {
                b.verdict(f.name, " wrong: no alarm", !rings(id, from, f.wrong, 4, seen));
                b.verdict(f.name, " wrong and masked: it rings", rings(id, from, f.masked, 4, seen));
            }
            RtcAlarm w = exact;
            w.weekday_select = true;
            w.day = 3;
            b.verdict("a weekday", which, rings(id, from, w, 4, seen));
            w.day = 4;
            b.verdict("another weekday: no alarm", which, !rings(id, from, w, 4, seen));

            // All masked: every second.
            (void)Rtc::init(fast, noon);
            b.verdict("all masked", which, Rtc::set_alarm(id, {}, false) && Rtc::alarm_enabled(id));
            b.within("eight rings, in ticks", eight(id), 8 * 64 - 2, 8 * 64 + 2);

            // The low bits of the sub-seconds: every 2^k ticks.
            b.verdict("four bits of the sub-seconds", which,
                      Rtc::set_alarm(id, {.subsecond_mask = 4, .subsecond = 5}, false));
            b.within("eight rings, in ticks", eight(id), 8 * 16 - 2, 8 * 16 + 2);
            b.verdict("six bits, their phase", which, Rtc::set_alarm(id, {.subsecond_mask = 6, .subsecond = 40}, false));
            Rtc::clear_flags(Rtc::alarm_flag(id));
            pass(1);
            (void)ring(id, 2);
            const uint32_t phase = Rtc::subsecond();
            // Read when the flag was seen: at the match or a tick or two on.
            b.within("SSR as it rings", phase, 36u, 40u);
            Rtc::clear_alarm(id);
        }

        b.verdict("a mask past the version's field is refused",
                  !Rtc::set_alarm(RtcAlarmId::a, {.subsecond_mask = h5 ? 64 : 16}, false) && !Rtc::alarm_enabled(RtcAlarmId::a));
        b.verdict("an hour that is none too", !Rtc::set_alarm(RtcAlarmId::a, {.hour = 24, .mask_hours = false}, false));
        b.verdict("sub-seconds past 15 bits too", !Rtc::set_alarm(RtcAlarmId::a, {.subsecond = 0x8000}, false));
        b.verdict("the counter's reload in this mode too", !Rtc::set_alarm(RtcAlarmId::a, {.reload_counter = true}, false));
        (void)Rtc::init(RtcPrescalers{31, 1}, noon);
        b.verdict("the seconds compared with PREDIV_S under 2 too",
                  !Rtc::set_alarm(RtcAlarmId::a, {.second = 3, .mask_seconds = false}, false));
        b.verdict("masked they are allowed", Rtc::set_alarm(RtcAlarmId::a, {}, false));
        Rtc::clear_alarm(RtcAlarmId::a);
        if constexpr (h5) {
            // ALRAFCLR: the flag falls by itself one ck_apre later.
            (void)Rtc::init(fast, noon);
            b.verdict("an alarm that clears itself", Rtc::set_alarm(RtcAlarmId::a, {.auto_clear = true}, false) &&
                                                         (Rtc::cr() & Cr::alrafclr) != 0u);
            const bool rang = ring(RtcAlarmId::a, 2);
            pass(3);
            b.verdict("its flag falls with no software", rang && !Rtc::flag(Flag::alarm_a));
            Rtc::clear_alarm(RtcAlarmId::a);
            b.verdict("and off again", (Rtc::cr() & Cr::alrafclr) == 0u);
        } else {
            b.verdict("a flag that clears itself is the STM32H5's: refused",
                      !Rtc::set_alarm(RtcAlarmId::a, {.auto_clear = true}, false));
        }
    }
    static bool ring(RtcAlarmId id, uint32_t seconds) {
        return within_rtcclk(seconds * fast_second, [&] { return Rtc::flag(Rtc::alarm_flag(id)); });
    }
    /// From one ring to the eighth after it, in ticks.
    static int64_t eight(RtcAlarmId id) {
        const uint32_t f = Rtc::alarm_flag(id);
        Rtc::clear_flags(f);
        (void)within_rtcclk(1, [&] { return !Rtc::flag(f); });
        if (!ring(id, 3)) {
            return -1;
        }
        const int64_t first = position(fast_second);
        for (uint8_t i = 0; i < 8u; ++i) {
            Rtc::clear_flags(f);
            (void)within_rtcclk(1, [&] { return !Rtc::flag(f); });
            if (!ring(id, 3)) {
                return -1;
            }
        }
        return position(fast_second) - first;
    }

    // =========================================================================
    // g - the alarms' interrupt
    // =========================================================================
    static void alarm_interrupts() {
        auto& b = Desk::bench;
        const Kept kept;
        if (!kept.ok) {
            return;
        }
        (void)Rtc::init(fast, noon);
        vectors(true);
        // Alarm B two ticks after A, then both at one tick: on a line that
        // latches, the second flag rises while the first is being served.
        for (const uint8_t later : {uint8_t{0}, uint8_t{1}, uint8_t{2}}) {
            forget();
            const RtcAlarm first{.subsecond_mask = 5, .subsecond = 9};
            const RtcAlarm second{.subsecond_mask = 5, .subsecond = 9u - later};
            const bool set = Rtc::set_alarm(RtcAlarmId::a, first) && Rtc::set_alarm(RtcAlarmId::b, second);
            b.verdict("both alarms with their interrupt, the line open",
                      set && Rtc::wake_line_is_open(Rtc::alarm_exti_line));
            // Both on from here: they ring every 32 ticks alike.
            pass(34);
            const uint32_t a0 = count_a;
            const uint32_t b0 = count_b;
            const bool twenty = within_rtcclk(22u * 32u, [&] { return count_a - a0 >= 20u && count_b - b0 >= 20u; });
            const uint32_t apart = count_a - a0 > count_b - b0 ? count_a - a0 - (count_b - b0) : count_b - b0 - (count_a - a0);
            b.verdict("twenty rings of each are served", twenty);
            b.at_most("one served more than the other", apart, 1u);
            Rtc::clear_alarm(RtcAlarmId::a);
            Rtc::clear_alarm(RtcAlarmId::b);
        }
        pass(4);
        forget();
        b.verdict("an alarm without its interrupt", Rtc::set_alarm(RtcAlarmId::a, {}, false) && ring(RtcAlarmId::a, 2));
        pass(4);
        b.verdict("enters nothing", entries == 0u && Rtc::flag(Flag::alarm_a) && Rtc::masked_status() == 0u);
        Rtc::clear_alarm(RtcAlarmId::a);
        // Beside one that has it, its flag is the program's.
        (void)Rtc::init(fast, noon);
        pass(2);
        forget();
        const RtcAlarm both{.subsecond_mask = 6, .subsecond = 20};
        b.verdict("one with its interrupt beside one without",
                  Rtc::set_alarm(RtcAlarmId::b, both, false) && Rtc::set_alarm(RtcAlarmId::a, both) &&
                      within_rtcclk(2u * fast_second, [] { return count_a != 0u; }));
        pass(4);
        b.verdict("the handler leaves the other's flag", count_b == 0u && Rtc::flag(Flag::alarm_b));
        b.verdict("which falls as that alarm is set again",
                  Rtc::set_alarm(RtcAlarmId::b, {.hour = 1, .mask_hours = false}, false) &&
                      within_rtcclk(1, [] { return !Rtc::flag(Flag::alarm_b); }));
        Rtc::clear_alarm(RtcAlarmId::a);
        Rtc::clear_alarm(RtcAlarmId::b);
        vectors(false);
    }

    // =========================================================================
    // h - the wake-up timer
    // =========================================================================
    static bool woke(uint32_t rtcclks) {
        return within_rtcclk(rtcclks, [] { return Rtc::flag(Flag::wakeup); });
    }
    static void wakeup() {
        auto& b = Desk::bench;
        const Kept kept;
        if (!kept.ok) {
            return;
        }
        // The sub-seconds count RTCCLK, a second is 32768 of them.
        constexpr uint32_t second = 32768;
        (void)Rtc::init(RtcPrescalers{0, 32767}, noon);
        struct Rate {
            const char* name;
            RtcWakeupClock clock;
            uint32_t div, reload;
        };
        for (const Rate& r : {Rate{"RTCCLK / 16", RtcWakeupClock::div16, 16, 9}, Rate{"RTCCLK / 8", RtcWakeupClock::div8, 8, 16},
                              Rate{"RTCCLK / 4", RtcWakeupClock::div4, 4, 27}, Rate{"RTCCLK / 2", RtcWakeupClock::div2, 2, 40}}) {
            const int64_t period = static_cast<int64_t>(r.div) * (r.reload + 1u);
            const bool set = Rtc::set_wakeup(r.clock, r.reload, false);
            const int64_t t0 = position(second);
            const bool first = woke(static_cast<uint32_t>(2 * period + 40));
            const int64_t t1 = position(second);
            const bool runs = Rtc::wakeup_enabled();
            bool all = true;
            for (uint8_t i = 0; i < 8u; ++i) {
                Rtc::clear_flags(Flag::wakeup);
                (void)within_rtcclk(1, [] { return !Rtc::flag(Flag::wakeup); });
                all = woke(static_cast<uint32_t>(2 * period)) && all;
            }
            const int64_t t2 = position(second);
            b.verdict(r.name, ": the timer runs and its flag rises", set && runs && first);
            // 30.6.6 and RM0481 51.6.6 say from WUT to WUT + 2 ticks, and an
            // STM32H562 took up to WUT + 2.49 (docs/stm32h5/rtc.md, "Bench
            // findings"): WUT + 3 is the top, with the two RTCCLK cycles CR
            // takes and two for the two readings.
            b.within("the first, in RTCCLK", t1 - t0, static_cast<int64_t>(r.div * r.reload) - 2,
                     static_cast<int64_t>(r.div * (r.reload + 3u)) + 4);
            b.verdict("eight more", all);
            b.within("in RTCCLK", t2 - t1, 8 * period - 2, 8 * period + 2);
        }

        // Set again while it runs, and stopped.
        const bool stood = Rtc::flag(Flag::wakeup);
        b.verdict("set again, its old flag falls", stood && Rtc::set_wakeup(RtcWakeupClock::div16, 999, false) &&
                                                       within_rtcclk(1, [] { return !Rtc::flag(Flag::wakeup); }));
        b.verdict("set again as it runs", Rtc::set_wakeup(RtcWakeupClock::div16, 3, false) && woke(16u * 6u + 8u));
        Rtc::clear_wakeup();
        pass(16u * 6u);
        b.verdict("stopped, no flag comes", !Rtc::flag(Flag::wakeup) && !Rtc::wakeup_enabled() && Rtc::wakeup_write_allowed());

        vectors(true);
        forget();
        b.verdict("with its interrupt, the line open",
                  Rtc::set_wakeup(RtcWakeupClock::div16, 3) && Rtc::wake_line_is_open(Rtc::wakeup_exti_line));
        b.verdict("ten are served", within_rtcclk(16u * 4u * 12u, [] { return count_wake >= 10u; }));
        Rtc::clear_wakeup();
        vectors(false);
        b.equals("each in an entry of its own", static_cast<uint32_t>(entries), static_cast<uint32_t>(count_wake));

        // The calendar's step, and 2^16 of them more: a second of one RTCCLK
        // cycle makes that two seconds of the wall.
        (void)Rtc::init(RtcPrescalers{0, 15}, noon);
        const bool stepped = Rtc::set_wakeup(RtcWakeupClock::ck_spre, 4, false) && woke(16u * 7u + 8u);
        const int64_t s0 = position(16);
        Rtc::clear_flags(Flag::wakeup);
        (void)within_rtcclk(1, [] { return !Rtc::flag(Flag::wakeup); });
        const bool again = woke(16u * 7u);
        const int64_t s1 = position(16);
        b.verdict("on the calendar's second", stepped);
        b.verdict("it comes again", again);
        b.within("after five seconds of 16, in RTCCLK", s1 - s0, 5 * 16 - 2, 5 * 16 + 2);
        (void)Rtc::init(RtcPrescalers{0, 0}, noon);
        const bool high = Rtc::set_wakeup(RtcWakeupClock::ck_spre_high, 999, false);
        const uint32_t c0 = Desk::cycles();
        const bool came = woke(65536u + 1400u);
        const int64_t length = in_rtcclk(Desk::cycles() - c0);
        b.verdict("with 2^16 more", high && came);
        // 65536 + 999 to three ticks more, CR's two cycles, and 200 parts per
        // million of the span between the two crystals: 14.
        b.within("RTCCLK cycles, by the desk's counter", length, int64_t{66535 - 16}, int64_t{66535 + 20});
        Rtc::clear_wakeup();

        b.verdict("a reload of 0 on RTCCLK / 2 is refused", !Rtc::set_wakeup(RtcWakeupClock::div2, 0, false) && !Rtc::wakeup_enabled());
        b.verdict("one past 16 bits too", !Rtc::set_wakeup(RtcWakeupClock::div16, 0x10000, false));
        if constexpr (h5) {
            (void)Rtc::init(RtcPrescalers{0, 32767}, noon);
            // The flag falls when the counter reaches 20 of 40: 20 ticks of 16.
            const bool rose = Rtc::set_wakeup(RtcWakeupClock::div16, 40, false, 20) && woke(16u * 43u + 8u);
            const int64_t up = position(second);
            const bool fell = within_rtcclk(16u * 24u, [] { return !Rtc::flag(Flag::wakeup); });
            const int64_t down = position(second);
            b.verdict("a flag the timer clears itself", rose);
            b.verdict("falls with no software", fell);
            b.within("after, in RTCCLK", down - up, 16 * 20 - 18, 16 * 21 + 2);
        } else {
            b.verdict("a flag that clears itself is the STM32H5's: refused", !Rtc::set_wakeup(RtcWakeupClock::div16, 40, false, 20));
        }
    }

    // =========================================================================
    // i - the shift
    // =========================================================================
    static void shift() {
        auto& b = Desk::bench;
        const Kept kept;
        if (!kept.ok) {
            return;
        }
        constexpr uint32_t second = 1024;
        longest_shift = 0;
        (void)Rtc::init(RtcPrescalers{0, second - 1u}, noon);
        struct Move {
            const char* name;
            bool add;
            uint16_t subfs;
            int64_t by;
        };
        for (const Move& m : {Move{"300 ticks later", false, 300, -300}, Move{"a second less 300 earlier", true, 300, second - 300},
                              Move{"a whole second earlier", true, 0, second}}) {
            const Instant before = instant(second);
            const bool taken = Rtc::shift(m.add, m.subfs);
            const bool done = shifted();
            (void)Rtc::wait_sync();
            // Past the span in which the counter stands above PREDIV_S.
            pass(second);
            const Instant after = instant(second);
            const int64_t moved = after.ticks - before.ticks - in_rtcclk(after.cycles - before.cycles);
            b.verdict(m.name, ": taken and done", taken && done);
            // An instant is known to the tick, twice, and the rounding is one.
            b.within("moved, in ticks", moved, m.by - 3, m.by + 3);
        }
        say("SHPF stood ", longest_shift, " RTCCLK cycles at most, each a ck_apre here");
        b.verdict("more than 15 bits are refused", !Rtc::shift(false, 0x8000));

        // Under PREDIV_A = 127 a shift is pending for a ck_apre at least, 128
        // RTCCLK, and the next is asked for just after one.
        longest_shift = 0;
        (void)Rtc::init(RtcPrescalers{}, noon);
        const uint32_t phase = Rtc::subsecond();
        (void)Tools::wait([&] { return Rtc::subsecond() != phase; }, 200u * rtcclk);
        const bool one = Rtc::shift(false, 1);
        const bool two = Rtc::shift(false, 1);
        const bool pending = Rtc::shift_pending();
        const bool ended = shifted();
        b.verdict("a second shift over a pending one is refused", one && pending && !two);
        b.verdict("which ends", ended);
        say("SHPF stood ", longest_shift, " RTCCLK cycles, with a ck_apre of 128");

        // The counter's top bit: a shift from there could overflow it.
        (void)Rtc::init(RtcPrescalers{0, 0x7FFF}, noon);
        const bool far = Rtc::shift(false, 0x7FFF) && shifted();
        (void)Rtc::wait_sync();
        const uint32_t ss = Rtc::subsecond();
        b.verdict("the counter stands above PREDIV_S after a long one", far && (ss & 0x8000u) != 0u);
        b.verdict("where the second has not begun", rtc_subsecond_ms(ss, 0x7FFF) == 0u);
        b.verdict("and another shift is refused", !Rtc::shift(false, 1) && !Rtc::shift_pending());

        // The summer hour, at the next second.
        const auto hour_after = [&](uint8_t from, bool add) {
            RtcDateTime t = noon;
            t.hour = from;
            (void)Rtc::init(fast, t);
            Rtc::shift_hour(add);
            pass(3u * fast_second);
            RtcReading r{};
            return at(r) && r.time.day == t.day ? r.time.hour : uint8_t{99};
        };
        b.equals("an hour more at 12", hour_after(12, true), 13);
        b.equals("an hour less at 12", hour_after(12, false), 11);
        b.equals("an hour less at 0", hour_after(0, false), 0);
    }

    // =========================================================================
    // j - the calibration
    // =========================================================================

    /// How many RTCCLK cycles the calendar gains in one second of the desk's
    /// counter, against the counter. PREDIV_A is 3: a tick is four of them.
    static int64_t gained() {
        constexpr uint32_t second = 8192;
        const Instant a = instant(second);
        pass(Desk::rtcclk_hz);
        const Instant z = instant(second);
        return (z.ticks - a.ticks) * 4 - in_rtcclk(z.cycles - a.cycles);
    }
    static void calibration() {
        auto& b = Desk::bench;
        const Kept kept;
        if (!kept.ok) {
            return;
        }
        (void)Rtc::init(RtcPrescalers{3, 8191}, noon);
        const RtcCalibration none{};
        b.verdict("no calibration", Rtc::calibrate(none) && Rtc::calr() == 0u);
        const int64_t alone = gained();
        say("uncalibrated, the calendar gains ", alone, " RTCCLK cycles in a second on the desk's counter");
        // CALP puts one pulse in every 2^11 (30.3.13): 16 in 32768. Each of
        // the two measures ends on a tick's edge, known to one cycle twice.
        b.verdict("a pulse more every 2^11", Rtc::calibrate({.plus = true}) && Rtc::calibration().plus);
        b.within("gained in a second, RTCCLK", gained() - alone, 16 - 4, 16 + 4);
        // CALM = 508 leaves out 508 of 2^20, 15.9 in 32768; with CALP none is
        // left but a tenth of one.
        const RtcCalibration less{.minus = 508, .window = RtcCalibrationWindow::seconds8};
        b.verdict("508 pulses less, in windows of 8 s", Rtc::calibrate(less));
        const RtcCalibration back = Rtc::calibration();
        b.verdict("read back", !back.plus && back.minus == 508u && back.window == RtcCalibrationWindow::seconds8);
        b.within("gained in a second, RTCCLK", gained() - alone, -16 - 4, -16 + 4);
        const RtcCalibration mid{.plus = true, .minus = 510, .window = RtcCalibrationWindow::seconds16};
        b.verdict("both, in windows of 16 s, over a pending one", Rtc::calibrate(none) && Rtc::calibrate(mid));
        const RtcCalibration again = Rtc::calibration();
        b.verdict("read back", again.plus && again.minus == 510u && again.window == RtcCalibrationWindow::seconds16);

        b.verdict("a value the 8 s window would round is refused",
                  !Rtc::calibrate({.minus = 6, .window = RtcCalibrationWindow::seconds8}));
        b.verdict("one the 16 s window would too", !Rtc::calibrate({.minus = 5, .window = RtcCalibrationWindow::seconds16}));
        b.verdict("one past 9 bits too", !Rtc::calibrate({.minus = 512}));
        if constexpr (h5) {
            b.verdict("the low-power calibration", Rtc::calibrate({.low_power = true}) && Rtc::calibration().low_power);
        } else {
            b.verdict("the low-power one is the STM32H5's: refused", !Rtc::calibrate({.low_power = true}));
        }
        b.verdict("off", Rtc::calibrate(none));
        (void)Rtc::init(RtcPrescalers{2, 63}, noon);
        b.verdict("a pulse more with PREDIV_A under 3 is refused", !Rtc::calibrate({.plus = true}) && Rtc::calr() == 0u);
        b.verdict("some less are not", Rtc::calibrate({.minus = 3}));
        if constexpr (v2) {
            const bool in = Rtc::enter_init() && Rtc::set_prescalers({127, 255});
            b.verdict("the coarse calibration is refused beside it", in && !Rtc::coarse_calibrate(true, {.steps = 1}));
            (void)Rtc::exit_init();
        }
        b.verdict("off again", Rtc::calibrate(none) && Rtc::calr() == 0u);
    }

    // =========================================================================
    // k - the tampers
    // =========================================================================
    static constexpr uint8_t words = [] {
        if constexpr (has_tamp) {
            return Tamp::backup_count;
        } else {
            return Rtc::backup_count;
        }
    }();
    static uint32_t backup(uint8_t n) {
        if constexpr (has_tamp) {
            return Tamp::backup(n);
        } else {
            return Rtc::backup(n);
        }
    }
    static bool backup(uint8_t n, uint32_t v) {
        if constexpr (has_tamp) {
            return Tamp::backup(n, v);
        } else {
            return Rtc::backup(n, v);
        }
    }
    static void fill(uint32_t salt) {
        (void)erase_over();
        for (uint8_t n = 0; n < words; ++n) {
            (void)backup(n, word(n) ^ salt);
        }
    }
    static bool holds(uint32_t salt) {
        bool ok = true;
        for (uint8_t n = 0; n < words; ++n) {
            ok = ok && backup(n) == (word(n) ^ salt);
        }
        return ok;
    }
    static bool wiped() {
        uint32_t any = 0;
        for (uint8_t n = 0; n < words; ++n) {
            any |= backup(n);
        }
        return any == 0u;
    }
    /// The backup registers for a letter's length.
    class Words {
    public:
        Words() {
            for (uint8_t n = 0; n < words; ++n) {
                was_[n] = backup(n);
            }
        }
        ~Words() {
            (void)erase_over();
            for (uint8_t n = 0; n < words; ++n) {
                (void)backup(n, was_[n]);
            }
        }
        Words(const Words&) = delete;
        Words& operator=(const Words&) = delete;

    private:
        std::array<uint32_t, words> was_{};
    };

    /// The calendar two seconds before the century, whose end is internal
    /// tamper 5.
    static bool near_the_end() { return Rtc::init(fast, last_second); }

    static void tampers() {
        const Kept kept;
        if (!kept.ok) {
            return;
        }
        const Words was;
        if constexpr (has_tamp) {
            internal_tampers();
        }
        if constexpr (has_pad) {
            pad_tampers();
        } else {
            Desk::bench.skip("the tamper inputs: this desk names no pad for one");
        }
        quiet();
    }

    static void internal_tampers() requires has_tamp {
        auto& b = Desk::bench;
        constexpr uint32_t overflow = Tamp::Flag::internal_source(5);
        b.verdict("nothing is armed", !Tamp::any_armed() && !Tamp::any_internal_armed() && !Tamp::erase_source_armed());
        fill(1);
        b.verdict("the century's end, not armed", near_the_end() && !within_rtcclk(4u * fast_second, [] { return Tamp::flag(overflow); }));
        b.verdict("changes no backup register", holds(1));

        (void)near_the_end();
        b.verdict("armed", Tamp::internal_tamper(5, true) && Tamp::internal_armed(5) && Tamp::any_internal_armed() &&
                               Tamp::erase_source_armed() && Tamp::interrupts() == 0u);
        b.verdict("it raises its flag", within_rtcclk(4u * fast_second, [] { return Tamp::flag(overflow); }));
        // "The calendar is then frozen and cannot overflow" (31.6.1).
        pass(2u * fast_second);
        RtcReading stood{};
        const bool read = at(stood);
        b.verdict("two seconds on the calendar stands at the century's last", read && same(stood.time, century_end));
        b.verdict("while the flag stands the registers read 0", wiped());
        const bool over = erase_over();
        (void)backup(0, 0x1234u);
        Tamp::clear_flags(overflow);
        b.verdict("the flag is cleared", within_rtcclk(1, [] { return !Tamp::flag(overflow); }));
        b.verdict("the registers were erased, and took nothing under the flag", over && wiped());
        fill(2);
        b.verdict("they hold again", holds(2));
        b.verdict("disarmed", Tamp::internal_tamper(5, false) && !Tamp::internal_armed(5));

        vectors(true);
        Tamp::wake_line_open();
        forget();
        (void)near_the_end();
        b.verdict("with its interrupt", Tamp::internal_tamper(5, true, true) && (Tamp::interrupts() & overflow) != 0u);
        b.verdict("the handler has it", within_rtcclk(4u * fast_second, [] { return tamper_served != 0u; }) && tamper_served == overflow);
        b.verdict("and has cleared it", within_rtcclk(1, [] { return !Tamp::flag(overflow); }));
        pass(4);
        const uint32_t so_far = entries + tamper_entries;
        pass(16);
        b.verdict("and is entered no more", entries + tamper_entries == so_far);
        (void)Tamp::internal_tamper(5, false);
        b.verdict("disarming takes the interrupt off too", Tamp::interrupts() == 0u);
        vectors(false);

        if constexpr (Tamp::has_potential_mode) {
            fill(3);
            (void)near_the_end();
            b.verdict("in the potential mode", Tamp::internal_tamper(5, true, false, true) && (Tamp::config3() & (1u << 4)) != 0u);
            const bool came = within_rtcclk(4u * fast_second, [] { return Tamp::flag(overflow); });
            b.verdict("the registers are blocked", came && wiped());
            Tamp::clear_flags(overflow);
            (void)within_rtcclk(1, [] { return !Tamp::flag(overflow); });
            b.verdict("and come back with their words", holds(3));
            (void)Tamp::internal_tamper(5, true, false, false);
            b.verdict("the mode comes off", (Tamp::config3() & (1u << 4)) == 0u);
            (void)Tamp::internal_tamper(5, false);
        }
        uint8_t absent = 0;
        for (uint8_t y = 1; y <= 16u; ++y) {
            absent = Tamp::Flag::internal_source(y) == 0u ? y : absent;
        }
        b.verdict("a tamper the chip has not is refused", !Tamp::internal_tamper(absent, true) && !Tamp::any_internal_armed() &&
                                                              !Tamp::internal_tamper(0, true) && !Tamp::internal_tamper(17, true));
    }

    // ---- the inputs, on a pad that idles at some level -----------------------

    static bool idle_level() requires has_pad {
        using Pad = typename C::template Pad<Desk::tamper_pad>;
        Pad::input(Desk::pull_up);
        Tools::settle();
        return Pad::read();
    }
    static bool arm(const TamperInput& t) requires has_pad {
        if constexpr (has_tamp) {
            return Tamp::arm(t);
        } else {
            return Rtc::tamper_arm(t);
        }
    }
    static bool disarm() requires has_pad {
        if constexpr (has_tamp) {
            return Tamp::disarm(Desk::tamper_index);
        } else {
            return Rtc::tamper_disarm(Desk::tamper_index);
        }
    }
    static bool armed() requires has_pad {
        if constexpr (has_tamp) {
            return Tamp::armed(Desk::tamper_index) && Tamp::any_armed();
        } else {
            return Rtc::tamper_armed(Desk::tamper_index) && Rtc::any_tamper_armed();
        }
    }
    static bool filter(const TamperConfig& c) requires has_pad {
        if constexpr (has_tamp) {
            return Tamp::filter_config(c);
        } else {
            return Rtc::tamper_config(c);
        }
    }
    static uint32_t filter_word() {
        if constexpr (has_tamp) {
            return Tamp::filter();
        } else {
            // TAMPFREQ, TAMPFLT, TAMPPRCH and TAMPPUDIS sit eight bits up in TAFCR.
            return (Rtc::tafcr() >> 8) & 0xFFu;
        }
    }
    static bool tampered() requires has_pad {
        if constexpr (has_tamp) {
            return Tamp::flag(Tamp::Flag::input(Desk::tamper_index));
        } else {
            return Rtc::flag(Rtc::tamper_flag(Desk::tamper_index));
        }
    }
    static void untamper() requires has_pad {
        if constexpr (has_tamp) {
            Tamp::clear_flags(Tamp::Flag::external);
        } else {
            Rtc::clear_flags(Flag::tamper);
        }
        (void)within_rtcclk(1, [] { return !tampered(); });
    }
    /// The trigger that the idling level is, and the one that it is not.
    static TamperTrigger active(bool high, bool filtered) {
        // Without the filter 0 means a rise and high, with it low (31.6.2).
        return high == filtered ? TamperTrigger::high_level_or_falling_edge : TamperTrigger::low_level_or_rising_edge;
    }
    static TamperTrigger other(TamperTrigger t) {
        return t == TamperTrigger::high_level_or_falling_edge ? TamperTrigger::low_level_or_rising_edge
                                                              : TamperTrigger::high_level_or_falling_edge;
    }

    /// Two samples of the pad, one every 256 RTCCLK, each after a precharge.
    static constexpr TamperConfig two{.filter = TamperFilter::samples2, .sampling = TamperSampling::div256};

    static void pad_tampers() requires has_pad {
        auto& b = Desk::bench;
        const bool high = idle_level();
        say("the input's pad idles ", high ? "high" : "low");
        (void)Rtc::init(fast, noon);
        b.verdict("the filter's word", filter({.filter = TamperFilter::samples4, .sampling = TamperSampling::div512,
                                               .precharge = TamperPrecharge::cycles4, .pullup = false}) &&
                                           filter_word() == (6u | (2u << 3) | (2u << 5) | (1u << 7)));
        b.verdict("no filter", filter({}) && filter_word() == 0u);
        fill(4);
        b.verdict("an edge input", arm({.index = Desk::tamper_index, .trigger = other(active(high, false))}) && armed());
        b.verdict("armed twice is refused", !arm({.index = Desk::tamper_index}));
        b.verdict("and the filter under it", !filter({.filter = TamperFilter::samples2}) && filter_word() == 0u);
        b.verdict("disarmed", disarm() && !armed());
        pass(8);
        untamper();
        // Without the filter nothing holds the pad but the board, and over a
        // level that was there an event "may be detected" (31.3.4's caution).
        // What is judged is the tie between the flag and the erase.
        for (const bool on_its_level : {false, true}) {
            fill(5);
            const TamperTrigger t = on_its_level ? active(high, false) : other(active(high, false));
            const bool taken = arm({.index = Desk::tamper_index, .trigger = t});
            pass(32);
            const bool fired = tampered();
            say(on_its_level ? "armed over its level" : "armed over the other level", fired ? ": a tamper" : ": nothing");
            (void)disarm();
            pass(8);
            const bool late = !fired && tampered();
            untamper();
            b.verdict("the registers erased with a flag, whole without", taken && (fired || late ? wiped() : holds(5)));
        }

        // Two samples in a row, one every 256 RTCCLK.
        fill(6);
        b.verdict("two samples of 256 cycles", filter(two) && arm({.index = Desk::tamper_index, .trigger = other(active(high, true))}));
        pass(4u * 256u);
        b.verdict("the other level: nothing", !tampered() && holds(6));
        (void)disarm();
        const uint32_t t0 = Desk::cycles();
        const bool fired = arm({.index = Desk::tamper_index, .trigger = active(high, true)}) &&
                           within_rtcclk(4u * 256u, [] { return tampered(); });
        const int64_t took = in_rtcclk(Desk::cycles() - t0);
        b.verdict("the level it has", fired);
        // The two samples end between one and two periods on, and the flag
        // follows by three ck_apre (31.3.4), one cycle each here.
        b.within("RTCCLK cycles to it", took, 256 - 1, 2 * 256 + 8);
        (void)disarm();
        untamper();
        b.verdict("which erased the registers", wiped());

        vectors(true);
        forget();
        if constexpr (has_tamp) {
            fill(7);
            Tamp::wake_line_open();
            b.verdict("one that keeps the registers, with its interrupt",
                      arm({.index = Desk::tamper_index, .trigger = active(high, true), .erase_backups = false, .interrupt = true}));
            b.verdict("the handler has it", within_rtcclk(4u * 256u, [] { return tamper_served != 0u; }));
            (void)disarm();
            untamper();
            b.verdict("and they are kept", holds(7) && Tamp::interrupts() == 0u);
            b.verdict("a masked one", arm({.index = Desk::tamper_index, .trigger = active(high, true), .masked = true}));
            pass(4u * 256u);
            b.verdict("raises no flag and erases nothing", !tampered() && holds(7));
            (void)disarm();
            b.verdict("masked with an interrupt is refused",
                      !arm({.index = Desk::tamper_index, .masked = true, .interrupt = true}) && !armed());
            (void)filter({});
            b.verdict("masked without the filter too", !arm({.index = Desk::tamper_index, .masked = true}) && !armed());
            b.verdict("an input the chip has not too", !arm({.index = Tamp::input_count + 1u}) && !Tamp::disarm(0));
        } else {
            Rtc::tamper_interrupt(true);
            b.verdict("with the interrupt", Rtc::tamper_interrupt() && arm({.index = Desk::tamper_index, .trigger = active(high, true)}));
            b.verdict("the handler has it", within_rtcclk(4u * 256u, [] { return tamper_served != 0u; }));
            (void)disarm();
            Rtc::tamper_interrupt(false);
            untamper();
            b.verdict("one that keeps the registers is version 3's: refused",
                      !Rtc::tamper_interrupt() && !arm({.index = Desk::tamper_index, .erase_backups = false}) && !armed());
            b.verdict("a masked one too", !arm({.index = Desk::tamper_index, .masked = true}));
            b.verdict("an interrupt of its own too", !arm({.index = Desk::tamper_index, .interrupt = true}));
            b.verdict("an input the chip has not too", !arm({.index = Rtc::tamper_inputs + 1u}) && !Rtc::tamper_disarm(0));
            (void)filter({});
        }
        vectors(false);
        C::template Pad<Desk::tamper_pad>::release();
    }

    // =========================================================================
    // l - the timestamp
    // =========================================================================

    /// An event to stamp by a tamper: the century's end, or an input on the
    /// level its pad has. `ended` waits for what the timestamp raises.
    static constexpr uint32_t strike_span = has_tamp ? 4u * fast_second : 4u * 256u;
    static bool strike(uint32_t wanted) {
        if constexpr (has_tamp) {
            Rtc::timestamp_on_tamper(false);
            (void)near_the_end();
            Rtc::timestamp_on_tamper(true);
            Tamp::clear_flags(Tamp::Flag::all);
            if constexpr (Tamp::has_potential_mode) {
                (void)Tamp::internal_tamper(5, true, false, true);
            } else {
                (void)Tamp::internal_tamper(5, true);
            }
        } else if constexpr (has_pad) {
            (void)disarm();
            untamper();
            Rtc::timestamp_on_tamper(true);
            (void)filter(two);
            (void)arm({.index = Desk::tamper_index, .trigger = active(idle_level(), true)});
        }
        return within_rtcclk(strike_span, [&] { return Rtc::flag(wanted); });
    }
    static void timestamp() {
        auto& b = Desk::bench;
        const Kept kept;
        if (!kept.ok) {
            return;
        }
        if constexpr (!has_tamp && !has_pad) {
            b.skip("the timestamp: this desk has no event to stamp");
        } else {
            const Words was;
            (void)Rtc::init(fast, noon);
            RtcReading before{};
            (void)at(before);
            b.verdict("a tamper is stamped", strike(Flag::timestamp));
            RtcReading after{};
            (void)at(after);
            RtcReading stamp = Rtc::timestamp();
            if constexpr (has_tamp) {
                // The century ends: its last tick or its first.
                const bool first = stamp.time.hour == 0u && stamp.time.minute == 0u && stamp.time.second == 0u &&
                                   stamp.time.day == 1u && stamp.time.month == 1u && stamp.time.weekday == 5u;
                const bool last = stamp.time.hour == 23u && stamp.time.second == 59u && stamp.time.day == 31u;
                b.verdict("at the century's end", first || last);
            } else {
                b.verdict("between the readings around it", ticks(stamp, fast_second) >= ticks(before, fast_second) &&
                                                                 ticks(stamp, fast_second) <= ticks(after, fast_second) &&
                                                                 stamp.time.day == noon.day && stamp.time.month == noon.month);
            }
            show("stamped", stamp.time);
            b.verdict("one event is no overflow", !Rtc::flag(Flag::timestamp_overflow));
            pass(2u * fast_second);

            b.verdict("a second one overflows", strike(Flag::timestamp_overflow));
            const RtcReading held = Rtc::timestamp();
            b.verdict("and leaves the first", same(held.time, stamp.time) && held.subsecond == stamp.subsecond);
            constexpr uint32_t pair = Flag::timestamp | Flag::timestamp_overflow;
            const bool unasked = (Rtc::masked_status() & pair) == 0u;
            Rtc::timestamp_interrupt(true);
            b.verdict("one interrupt enable is for both flags", unasked && (Rtc::masked_status() & pair) == pair);
            Rtc::timestamp_interrupt(false);
            Rtc::clear_flags(Flag::timestamp | Flag::timestamp_overflow);
            b.verdict("both flags are cleared",
                      within_rtcclk(1, [] { return !Rtc::flag(Flag::timestamp | Flag::timestamp_overflow); }));

            vectors(true);
            forget();
            Rtc::timestamp_interrupt(true);
            (void)strike(0);
            b.verdict("with its interrupt the handler has it",
                      within_rtcclk(strike_span, [] { return (stamp_served & Flag::timestamp) != 0u; }));
            b.verdict("and has cleared it", within_rtcclk(1, [] { return !Rtc::flag(Flag::timestamp); }));
            vectors(false);
            Rtc::timestamp_interrupt(false);
            Rtc::timestamp_on_tamper(false);
            quiet();
            if constexpr (has_pad) {
                C::template Pad<Desk::tamper_pad>::release();
            }
        }
    }

    // =========================================================================
    // m - the backup registers
    // =========================================================================
    static void backups() {
        auto& b = Desk::bench;
        const Kept kept;
        if (!kept.ok) {
            return;
        }
        const Words was;
        say(words, " registers");
        fill(8);
        b.verdict("each holds a word of its own", holds(8));
        fill(~8u);
        b.verdict("and its complement, with no key", holds(~8u) && shut());
        b.verdict("one past the end is refused and reads 0", !backup(words, 1) && backup(words) == 0u && holds(~8u));
        if constexpr (has_tamp) {
            Tamp::template backup<words - 1u>(0xA5A5'5A5AUL);
            b.verdict("the last by a constant", Tamp::template backup<words - 1u>() == 0xA5A5'5A5AUL && backup(words - 1u) == 0xA5A5'5A5AUL);
            if constexpr (Tamp::has_potential_mode) {
                fill(9);
                Tamp::block(true);
                b.verdict("blocked, they read 0", Tamp::blocked() && wiped());
                (void)backup(1, 7);
                Tamp::block(false);
                b.verdict("and come back untouched", !Tamp::blocked() && holds(9));
                const bool sram = Tamp::backup_sram_protected();
                Tamp::backup_sram_protected(!sram);
                const bool turned = Tamp::backup_sram_protected() != sram;
                Tamp::backup_sram_protected(sram);
                b.verdict("the backup SRAM's place among them, turned and put back", turned && Tamp::backup_sram_protected() == sram);
                const uint32_t n = Tamp::counter();
                Tamp::counter_increment();
                Tamp::counter_increment();
                b.verdict("the counter goes up by one a call", Tamp::counter() - n == 2u);
                Tamp::erase();
                b.verdict("erase() ends", erase_over());
                b.verdict("and has emptied them", wiped());
                fill(10);
                b.verdict("and they hold again", holds(10));
            }
        } else {
            Rtc::template backup<words - 1u>(0xA5A5'5A5AUL);
            b.verdict("the last by a constant", Rtc::template backup<words - 1u>() == 0xA5A5'5A5AUL && backup(words - 1u) == 0xA5A5'5A5AUL);
        }
    }

    // =========================================================================
    // n - the binary counter
    // =========================================================================
    static void binary() requires h5 {
        auto& b = Desk::bench;
        const Kept kept;
        if (!kept.ok) {
            return;
        }
        const RtcSetup free{.mode = RtcMode::binary, .prescalers = fast};
        const bool begun = Rtc::init(free);
        const uint32_t c0 = Desk::cycles();
        const uint32_t s0 = Rtc::subsecond();
        pass(1000);
        const uint32_t s1 = Rtc::subsecond();
        const int64_t span = in_rtcclk(Desk::cycles() - c0);
        b.verdict("the binary mode", begun && Rtc::mode() == RtcMode::binary);
        b.at_least("it starts at the top", s0, 0xFFFF'FFFFu - 64u);
        b.within("it went down, in ticks", static_cast<int64_t>(s0 - s1), span - 3, span + 3);
        b.verdict("it has no calendar to set", Rtc::enter_init() && !Rtc::set_calendar(noon));
        (void)Rtc::exit_init();

        // An alarm on the whole counter, then one that starts it again.
        const uint32_t goal = Rtc::subsecond() - 200u;
        const bool set = Rtc::set_alarm(RtcAlarmId::a, {.subsecond_mask = 32, .subsecond = goal}, false);
        const bool rang = within_rtcclk(260, [] { return Rtc::flag(Flag::alarm_a); });
        const uint32_t passed = goal - Rtc::subsecond();
        b.verdict("an alarm on 32 bits", set && Rtc::alarm_binary_register(RtcAlarmId::a) == goal);
        b.verdict("rings", rang);
        b.at_most("ticks past its value", passed, 3u);
        b.verdict("a calendar's field is refused", !Rtc::set_alarm(RtcAlarmId::a, {.second = 3, .mask_seconds = false}, false));
        b.verdict("one that starts the counter again",
                  Rtc::set_alarm(RtcAlarmId::a, {.subsecond_mask = 32, .subsecond = 0xFFFF'FFFFu - 100u, .reload_counter = true}, false));
        // Under the goal already: init() starts it above.
        (void)Rtc::init(free);
        pass(1050);
        const uint32_t depth = 0xFFFF'FFFFu - Rtc::subsecond();
        b.at_most("a thousand ticks on it is never past the goal", depth, 101u);
        Rtc::clear_alarm(RtcAlarmId::a);
        b.verdict("and clear_alarm() takes the reload off", (Rtc::alarm_subsecond_register(RtcAlarmId::a) >> 31) == 0u);
        b.verdict("no second to add here", !Rtc::shift(true, 0));
        Rtc::ssr_underflow_interrupt(true);
        const bool on = (Rtc::cr() & Cr::ssruie) != 0u;
        Rtc::ssr_underflow_interrupt(false);
        b.verdict("the underflow's interrupt, on and off", on && (Rtc::cr() & Cr::ssruie) == 0u);

        // Mixed: a second every 2^(8 + 1) ticks.
        const RtcSetup both{.mode = RtcMode::mixed, .prescalers = fast, .bcdu = 1};
        b.verdict("the mixed mode", Rtc::init(both, noon) && Rtc::mode() == RtcMode::mixed && Rtc::bcdu() == 1u &&
                                        rtc_ticks_per_second(Rtc::setup()) == 512u);
        // A new second is seen by a reading, each through a copy of its own
        // (30.3.9), and its sub-seconds are late by less than a round: from
        // the start of the last that still had the old second to the end of
        // the first that has the new.
        struct Turn {
            RtcReading at{};
            int64_t late = 0;
        };
        const auto next_second = [] {
            Turn t{};
            uint32_t from = Desk::cycles();
            (void)at(t.at);
            const uint8_t was = t.at.time.second;
            (void)within_rtcclk(600, [&] {
                const uint32_t begins = Desk::cycles();
                if (Rtc::wait_sync() && at(t.at) && t.at.time.second != was) {
                    t.late = in_rtcclk(Desk::cycles() - from);
                    return true;
                }
                from = begins;
                return false;
            });
            return t;
        };
        const Turn one = next_second();
        (void)next_second();
        const Turn three = next_second();
        b.verdict("its calendar steps", of_day(three.at.time) - of_day(one.at.time) == 2u);
        // 1024 from turn to turn; late at the first it is less, at the third
        // more, and two for the tick's own length and the copies' age.
        b.within("two seconds, in ticks", static_cast<int64_t>(one.at.subsecond - three.at.subsecond),
                 1024 - one.late - 2, 1024 + three.late + 2);
        b.verdict("a shift past its second is refused", !Rtc::shift(false, 512));
        // The bit over the second's nine turns every 512 ticks; it is looked
        // at with 64 ticks to go before the next turn.
        const auto turned = [&](uint32_t to) {
            return within_rtcclk(1100, [&] {
                (void)Rtc::wait_sync();
                const uint32_t ss = Rtc::subsecond();
                return ((ss >> 9) & 1u) == to && (ss & 0x1FFu) > 64u;
            });
        };
        b.verdict("one with the bit over it set too", turned(1) && !Rtc::shift(false, 1));
        // The sub-seconds as they change, and when: known to the tick.
        struct Count {
            uint32_t cycles = 0;
            uint32_t ss = 0;
        };
        const auto count = [] {
            const uint32_t was = Rtc::subsecond();
            Count c{};
            (void)Tools::wait([&] {
                c.ss = Rtc::subsecond();
                return c.ss != was;
            }, 8u * rtcclk);
            c.cycles = Desk::cycles();
            return c;
        };
        const bool clear = turned(0);
        const Count before = count();
        longest_shift = 0;
        const bool taken = Rtc::shift(false, 50);
        const bool done = shifted();
        (void)Rtc::wait_sync();
        const Count after = count();
        const int64_t moved = static_cast<int32_t>(after.ss - before.ss) + in_rtcclk(after.cycles - before.cycles);
        b.verdict("and taken with it clear", clear && taken);
        b.verdict("it is done", done);
        // As letter i: a tick at each end, and the rounding.
        b.within("ticks it moved the counter", moved, 50 - 3, 50 + 3);
        say("SHPF stood ", longest_shift, " RTCCLK cycles");
        b.verdict("a mode past the field too", Rtc::enter_init() && !Rtc::set_mode(RtcMode::mixed, 8));
        (void)Rtc::exit_init();
        (void)Rtc::init(fast, noon);
        b.verdict("and back to the calendar", Rtc::mode() == RtcMode::bcd);
    }

    // =========================================================================
    // o - the outputs
    // =========================================================================
    /// Alarm A's flag on the output, driven both ways. CR's bits are "taken
    /// into account after around 2 RTCCLK clock cycles" (30.3.8's note):
    /// four are given.
    static void alarm_on_the_pad(bool active_low) {
        if constexpr (v2) {
            Rtc::alarm_output(RtcOutput::alarm_a, active_low, true);
        } else {
            Rtc::alarm_output(RtcOutput::alarm_a, false, active_low);
        }
        pass(4);
    }
    static void outputs() requires has_out {
        auto& b = Desk::bench;
        const Kept kept;
        if (!kept.ok) {
            return;
        }
        (void)Rtc::init(fast, noon);
        Desk::out_route(true);
        alarm_on_the_pad(false);
        const bool low = !Desk::out_level();
        const bool rang = Rtc::set_alarm(RtcAlarmId::a, {}, false) && ring(RtcAlarmId::a, 3);
        Tools::settle();
        b.verdict("the pad follows alarm A's flag", low && rang && Desk::out_level());
        alarm_on_the_pad(true);
        b.verdict("inverted", !Desk::out_level());
        Rtc::clear_alarm(RtcAlarmId::a);
        Tools::settle();
        b.verdict("and the flag down", Desk::out_level());
        Rtc::alarm_output(RtcOutput::off);

        (void)Rtc::init(RtcPrescalers{}, noon);
        b.verdict("512 Hz on it", Rtc::calibration_output(true, RtcCalibOutput::hz512));
        uint32_t rises = 0;
        bool last = Desk::out_level();
        (void)Tools::wait([&] {
            const bool level = Desk::out_level();
            rises += level && !last ? 1u : 0u;
            last = level;
            return false;
        }, 2048u * rtcclk);
        b.within("rises in 2048 RTCCLK", rises, 31u, 33u);
        (void)Rtc::calibration_output(false);
        Desk::out_route(false);
    }
};

} // namespace brio
