/*
 * crs_v1_suite.hpp
 *
 * The test suite of ST's clock recovery system, version 1
 * (brio/st/crs_v1.hpp): one set of letters for every chip that carries it, and
 * for its model on a PC. It judges the driver against the block's description,
 * the manual's (RM0481 chapter 12, cited here; RM0440 ch. 8 and RM0444 ch. 6
 * say the same) and the registers' (brio/st/regs/crs_v1.hpp). It needs no wire
 * and no USB host: the reference is the board's crystal.
 *
 * THE DESK is what every suite asks (test/st/suite_tools.hpp) and:
 *
 *   Chip               the chip's table of the block (CrsV1Chip)
 *   bench              a TestBench, or anything with its verdicts' verbs
 *   source, source_hz  a reference that runs with no host, and its rate
 *   source_divider     the log2 of the divider that brings it near 1 kHz
 *   start_source()     starts it and waits for it: whether it runs
 *   oscillator(bool)   starts the HSI48 and waits for it, or stops it: whether
 *                      it did
 *   oscillator_ppm     how far the HSI48 may be from 48 MHz at the middle trim
 *   step_min_ppm       the least a step of TRIM moves it by, over many
 *   hclk_ppm           how far cycles() may be from its nominal rate
 *
 * A letter whose reference does not start skips itself and says so.
 *
 * THE UNIT is a tick of the HSI48, some 21 ns, and the bounds are in it. What
 * is not a data sheet's or the manual's is one figure, the swing of a SYNC's
 * error with nothing moving: crs_usb_noise_ticks, 30 either way.
 */

#pragma once

#include <stdint.h>

#include "st/crs_v1.hpp"

#include "suite_tools.hpp"

namespace brio {

template <typename Desk>
class CrsV1Suite : SuiteTools<Desk> {
    using Tools = SuiteTools<Desk>;
    using Tools::pause;
    using Tools::say;
    using Tools::us;
    using Tools::wait;

    using C = typename Desk::Chip;
    using Unit = CrsV1<C>;
    using Config = typename Unit::Config;
    using Cr = typename Unit::Cr;
    using Cfgr = typename Unit::Cfgr;
    using Isr = typename Unit::Isr;

public:
    CrsV1Suite() = delete;

    static void letters() {
        auto& b = Desk::bench;
        b.letter('a', "the registers against their description, start()'s and its refusals, the trim by hand", registers);
        b.letter('b', "the error measured: a step of the trim, the edge, the divider", measured);
        b.letter('c', "the limits: each error's flag, and the steps it asks for", limits);
        b.letter('d', "the loop: back from ten steps either way, and at rest", loop);
        b.letter('e', "the end of the trim's range", range_end);
        b.letter('f', "a SYNC by software, a SYNC expected and one missed", software);
    }

private:
    static constexpr uint32_t sync_hz = Desk::source_hz >> Desk::source_divider;
    static constexpr uint32_t ratio = (crs_target_hz + sync_hz / 2u) / sync_hz;   // ticks a period
    static constexpr int32_t noise = static_cast<int32_t>(crs_usb_noise_ticks);
    /// Half the largest step, and the swing, as against the USB's frames.
    static constexpr uint8_t limit =
        static_cast<uint8_t>(crs_felim_for(ratio, C::trim_step_max_ppm) + crs_usb_noise_ticks);
    static constexpr int32_t felim = limit;
    /// Three periods of the reference, half as much again for a slow core.
    static constexpr uint32_t patience = Desk::Clock::hz / sync_hz * 9u / 2u;

    static constexpr int32_t ticks(uint32_t ppm) {   // rounded up
        return static_cast<int32_t>((uint64_t{ratio} * ppm + 999'999u) / 1'000'000u);
    }
    static constexpr int32_t oscillator_off = ticks(Desk::oscillator_ppm);
    static constexpr int32_t step_least =   // whole ticks a step of the trim moves the error by, rounded down
        static_cast<int32_t>(uint64_t{ratio} * Desk::step_min_ppm / 1'000'000u);
    /// How far apart two trims at which the loop stops may be. It stops
    /// wherever a SYNC's error is under the limit, FELIM - 1 ticks at the most
    /// on either side, and that SYNC may be off by the swing: the oscillator is
    /// then FELIM - 1 + 30 ticks away at the most, and two such places twice as
    /// much apart. Against the LSE and with the least step that is 204 ticks of
    /// 43 on an STM32G0 or STM32G4, four steps, and 236 of 68 on an STM32H5,
    /// three.
    static constexpr int32_t rest_steps = 2 * (felim - 1 + noise) / step_least;
    static_assert(ratio == uint32_t{crs_reload_for(sync_hz)} + 1u && ratio > 128u * limit + 1u);

    static Config config(int32_t reload, bool autotrim, uint8_t tolerance = limit) {
        return {.sync = Desk::source,
                .divider_log2 = Desk::source_divider,
                .reload = static_cast<uint16_t>(reload),
                .felim = tolerance,
                .autotrim = autotrim};
    }

    /// The oscillator and the reference, or the letter skipped.
    static bool ready(const char* what) {
        auto& b = Desk::bench;
        if (!Desk::oscillator(true)) {
            b.verdict("the HSI48 starts", false);
            return false;
        }
        if (!Desk::start_source()) {
            b.skip(what);
            return false;
        }
        return true;
    }

    /// The next SYNC's flags, or a miss's; none when neither came.
    static CrsStatus next() {
        Unit::clear();
        CrsStatus s;
        (void)wait(
            [&s] {
                s = Unit::status();
                return s.sync_ok || s.sync_warn || s.error;
            },
            patience);
        return s;
    }
    static int32_t off(const CrsStatus& s) {
        return s.below ? -static_cast<int32_t>(s.fecap) : static_cast<int32_t>(s.fecap);
    }
    /// The first SYNC after the counter's start, or after the trim was
    /// written, ends a period that is not whole.
    static bool started(const Config& c) {
        const bool ok = Unit::start(c);
        (void)next();
        return ok;
    }

    struct Mean {
        int32_t ticks = 0;
        int32_t swing = 0;
        bool good = true;
    };
    /// `n` SYNCs with the trim held.
    static Mean mean(uint8_t n) {
        Mean m;
        int32_t lo = 0;
        int32_t hi = 0;
        for (uint8_t i = 0; i < n; ++i) {
            const CrsStatus s = next();
            const int32_t e = off(s);
            m.good = m.good && !s.error && (s.sync_ok || s.sync_warn);
            m.ticks += e;
            lo = i == 0u || e < lo ? e : lo;
            hi = i == 0u || e > hi ? e : hi;
        }
        m.ticks /= n;
        m.swing = hi - lo;
        return m;
    }
    static Mean mean_at(uint8_t trim) {
        const bool set = Unit::set_trim(trim);
        (void)next();
        Mean m = mean(16);
        m.good = m.good && set && Unit::trim() == trim;
        return m;
    }
    static constexpr bool within(int32_t v, int32_t lo, int32_t hi) { return v >= lo && v <= hi; }

    // ---- a - the registers -------------------------------------------------------

    static void registers() {
        auto& b = Desk::bench;
        C::bus_clock(false);
        b.verdict("the clock gate closes", !C::bus_clock());
        b.verdict("the HSI48 stops", Desk::oscillator(false));
        b.verdict("start() refuses while it is stopped, and leaves the gate shut",
                  !Unit::start({}) && !C::bus_clock() && !Unit::running());
        b.verdict("the HSI48 starts", Desk::oscillator(true));

        const bool refused = !Unit::start({.felim = 0}) && !Unit::start({.reload = 128 * 90, .felim = 90}) &&
                             !Unit::start({.divider_log2 = 8}) && !Unit::start({.sync = static_cast<CrsSync>(3)});
        b.verdict("start() refuses a limit of 0, a RELOAD of 128 limits, a divider of 2^8, source 3; the gate shut",
                  refused && !C::bus_clock());

        C::bus_clock(true);
        b.verdict("the clock gate opens", C::bus_clock());
        C::reset();
        auto& r = Unit::regs();
        b.verdict("the reset line leaves CR, CFGR and ISR at the description's reset values",
                  r.CR == Cr::reg.reset && r.CFGR == Cfgr::reg.reset && r.ISR == Isr::reg.reset && !Unit::running());

        const bool least = Unit::start({.sync = CrsSync::pad, .reload = 128 * 90 + 1, .felim = 90, .autotrim = false});
        const uint32_t least_cfgr = r.CFGR;
        const uint32_t least_cr = r.CR;
        b.verdict("start() takes a RELOAD one above, CEN alone set",
                  least && least_cfgr == (Cfgr::reload.of(128 * 90 + 1) | Cfgr::felim.of(90)) &&
                      least_cr == (Cr::reg.reset | Cr::cen) && Unit::running() && !Unit::autotrim());
        const bool every = Unit::start(
            {.sync = CrsSync::lse, .divider_log2 = 7, .falling_edge = true, .reload = 0xA5C3, .felim = 0x5A});
        const uint32_t every_cfgr = r.CFGR;
        b.verdict("a start() over a running counter: every field of CFGR where the description puts it",
                  every && every_cfgr == (Cfgr::syncpol | Cfgr::syncsrc.of(1) | Cfgr::syncdiv.of(7) |
                                          Cfgr::felim.of(0x5A) | Cfgr::reload.of(0xA5C3)) &&
                      (r.CR & (Cr::cen | Cr::autotrimen)) == (Cr::cen | Cr::autotrimen) && Unit::autotrim());

        // No SYNC reaches the block here, so TRIM is where the letter puts it.
        (void)Unit::start({.sync = CrsSync::pad, .autotrim = false});
        bool held = Unit::trim() == Unit::trim_middle;
        for (const uint8_t t : {uint8_t{0}, uint8_t{1}, Unit::trim_max, uint8_t{0x15}}) {
            held = held && Unit::set_trim(t) && Unit::trim() == t && r.CR == (Cr::cen | Cr::trim.of(t));
        }
        b.verdict("set_trim(): both ends and between, no other bit moved", held);
        b.verdict("a value past the top is refused, the trim left",
                  !Unit::set_trim(static_cast<uint8_t>(Unit::trim_max + 1u)) && Unit::trim() == 0x15);
        Unit::autotrim(true);
        const bool automatic = Unit::autotrim() && Unit::trim() == 0x15 && !Unit::set_trim(3) && Unit::trim() == 0x15;
        Unit::autotrim(false);
        b.verdict("under autotrim(true) refused too; autotrim() moves its own bit",
                  automatic && !Unit::autotrim() && r.CR == (Cr::cen | Cr::trim.of(0x15)));
        Unit::autotrim(true);
        Unit::stop();
        const bool shut = !C::bus_clock() && !Unit::running();
        C::bus_clock(true);
        b.verdict("stop() closes the gate, CEN and AUTOTRIMEN clear, TRIM kept",
                  shut && r.CR == Cr::trim.of(0x15) && !Unit::running());
        C::reset();
        C::bus_clock(false);
    }

    // ---- b - the error ---------------------------------------------------------------

    static void measured() {
        auto& b = Desk::bench;
        if (!ready("the error: the desk's reference does not start")) {
            return;
        }
        const bool ok = started(config(ratio - 1, false));
        const Mean middle = mean_at(Unit::trim_middle);
        const Mean high = mean_at(Unit::trim_middle + 8u);
        const Mean low = mean_at(Unit::trim_middle - 8u);
        say("HSI48 at the middle trim ", middle.ticks, " ticks of ", ratio, " off, a SYNC's swing ", middle.swing);
        b.verdict("sixteen SYNCs at each of three trims, none missed", ok && middle.good && high.good && low.good);
        b.verdict("at the middle trim the HSI48 is within the data sheet's bounds",
                  within(middle.ticks, -oscillator_off - noise, oscillator_off + noise));
        // Sixteen steps between the two means, each within the swing.
        const int32_t sixteen = high.ticks - low.ticks;
        say("a step ", sixteen * 1'000'000 / 16 / static_cast<int32_t>(ratio), " ppm");
        b.verdict("a higher trim is a faster oscillator, a step within the data sheet's bounds",
                  within(sixteen, 16 * ticks(Desk::step_min_ppm) - 16 - 2 * noise,
                         16 * ticks(C::trim_step_max_ppm) + 2 * noise));
        b.verdict("the middle lies between them", low.ticks < middle.ticks && middle.ticks < high.ticks);

        Config c = config(ratio - 1, false);
        c.falling_edge = true;
        const bool fell = started(c);
        const Mean falling = mean(16);
        b.verdict("the falling edge measures the same period",
                  fell && falling.good && within(falling.ticks - middle.ticks, -2 * noise, 2 * noise));

        // Twice the SYNCs, half the period; half a tick is lost when it is odd.
        c = config(static_cast<int32_t>(crs_reload_for(sync_hz * 2u)), false);
        c.divider_log2 = Desk::source_divider - 1u;
        const bool halved = started(c);
        const Mean half = mean(16);
        b.verdict("half the divider with half the RELOAD measures half the error",
                  halved && half.good && within(2 * half.ticks - middle.ticks, -3 * noise - 2, 3 * noise + 2));
        Unit::stop();
    }

    // ---- c - the limits ----------------------------------------------------------------

    /// One SYNC whose error is set by RELOAD to `aim` ticks: its flags, and
    /// the steps the hardware made of it.
    static bool at(int32_t centre, int32_t aim, int32_t steps, CrsStatus want) {
        const bool ok = started(config(static_cast<int32_t>(ratio) - 1 + centre - aim, false));
        (void)next();
        Unit::autotrim(true);
        const uint8_t from = Unit::trim();
        const CrsStatus s = next();
        const int32_t ppm = Unit::error_ppm(ratio);
        const int32_t e = off(s);
        const int32_t moved = static_cast<int32_t>(Unit::trim()) - from;
        Unit::stop();
        const bool flags = s.sync_ok == want.sync_ok && s.sync_warn == want.sync_warn && s.error == want.error &&
                           s.sync_err == want.sync_err && s.sync_miss == want.sync_miss && !s.trim_overflow;
        const bool direction = aim == 0 || s.below == (aim < 0);
        const bool expected = aim == 0 || s.expected == (aim > 0);
        const bool parts = ppm == static_cast<int32_t>(int64_t{e} * 1'000'000 / static_cast<int32_t>(ratio));
        const bool good = ok && from == Unit::trim_middle && flags && direction && expected && parts &&
                          moved == steps && within(e - aim, -2 * noise, 2 * noise);
        if (!good) {
            say("aimed at ", aim, ": error ", e, ", ", ppm, " ppm, trim moved ", moved);
        }
        return good;
    }

    static void limits() {
        auto& b = Desk::bench;
        if (!ready("the limits: the desk's reference does not start")) {
            return;
        }
        // Where the oscillator is: the aims below are from there. Each lies
        // at least one limit from the nearest edge, which is half the largest
        // step and the swing, and the centre and a SYNC may each be off by the
        // swing: two swings, 60 ticks, under a limit of 74 at the least.
        static_assert(felim > 2 * noise);
        const bool ok = started(config(ratio - 1, false));
        const Mean m = mean(16);
        const int32_t centre = m.ticks;
        b.verdict("the oscillator's own error is found", ok && m.good);
        constexpr CrsStatus fine{.sync_ok = true};
        constexpr CrsStatus warned{.sync_warn = true};
        b.verdict("no error: SYNCOK, the trim left", at(centre, 0, 0, fine));
        b.verdict("two limits slow: SYNCOK, FEDIR down, no ESYNC before it, one step up", at(centre, -2 * felim, 1, fine));
        b.verdict("two limits fast: SYNCOK, FEDIR up, ESYNC before it, one step down", at(centre, 2 * felim, -1, fine));
        b.verdict("four limits slow: SYNCWARN, two steps up", at(centre, -4 * felim, 2, warned));
        b.verdict("four limits fast: SYNCWARN, two steps down", at(centre, 4 * felim, -2, warned));

        // 128 limits of 20 are 2560 ticks, some five per cent: two hundred ticks
        // before and past them.
        constexpr int32_t range = 128 * 20;
        const auto far = [centre](int32_t aim) {
            const bool ran = started(config(static_cast<int32_t>(ratio) - 1 + centre - aim, false, 20));
            (void)next();
            Unit::autotrim(true);
            const CrsStatus s = next();
            return ran && Unit::trim() == (s.error ? Unit::trim_middle : Unit::trim()) ? s : CrsStatus{};
        };
        CrsStatus s = far(-range + 200);
        b.verdict("under 128 limits slow: SYNCWARN and no error",
                  s.sync_warn && !s.error && within(off(s) + range - 200, -2 * noise, 2 * noise));
        s = far(-range - 200);
        b.verdict("over: SYNCERR, no OK and no WARN, the trim left",
                  s.error && s.sync_err && !s.sync_miss && !s.trim_overflow && !s.sync_ok && !s.sync_warn &&
                      s.below && within(off(s) + range + 200, -2 * noise, 2 * noise));
        s = far(range - 200);
        b.verdict("under 128 limits fast: SYNCWARN and no error",
                  s.sync_warn && !s.error && !s.below && within(off(s) - range + 200, -2 * noise, 2 * noise));
        s = far(range + 200);
        b.verdict("over: SYNCMISS before the SYNC comes, ESYNC with it, the trim left",
                  s.error && s.sync_miss && !s.sync_err && !s.trim_overflow && !s.sync_ok && !s.sync_warn &&
                      s.expected);
        Unit::clear();
        const CrsStatus none = Unit::status();
        b.verdict("clear() takes every flag", !none.error && !none.sync_miss && !none.expected && !none.sync_warn);
        Unit::stop();
    }

    // ---- d - the loop --------------------------------------------------------------------

    static void loop() {
        auto& b = Desk::bench;
        if (!ready("the loop: the desk's reference does not start")) {
            return;
        }
        // From the middle trim to the reference: at least a step a SYNC while
        // the error is a limit or more.
        const bool ok = started(config(ratio - 1, true));
        const uint32_t most = static_cast<uint32_t>(oscillator_off / ticks(Desk::step_min_ppm)) + 4u;
        uint32_t n = 0;
        CrsStatus s = next();
        while (n < most && (!s.sync_ok || s.fecap >= limit)) {
            s = next();
            ++n;
        }
        const uint8_t home = Unit::trim();
        say("in ", n, " SYNCs from the start to trim ", home, ", error ", off(s), " ticks");
        b.verdict("the loop brings the error under its limit", ok && s.sync_ok && s.fecap < limit && n < most);
        b.verdict("from ten steps fast: down, one or two steps a SYNC, and home", comes_home(home, 10));
        b.verdict("from ten steps slow: up, one or two steps a SYNC, and home", comes_home(home, -10));

        // At rest a SYNC may pass the limit by the swing alone, and the loop then
        // moves to another trim where it can rest.
        bool rest = true;
        uint32_t moves = 0;
        uint8_t last = Unit::trim();
        for (uint32_t i = 0; i < 200u; ++i) {
            s = next();
            rest = rest && s.sync_ok && !s.error;
            const uint8_t t = Unit::trim();
            rest = rest && within(static_cast<int32_t>(t) - home, -rest_steps, rest_steps);
            moves += t != last ? 1u : 0u;
            last = t;
        }
        say(moves, " steps in 200 SYNCs at rest");
        b.verdict("two hundred SYNCs at rest: every one OK, the trim among those where the loop can rest", rest);
        Unit::stop();
    }

    static bool comes_home(uint8_t home, int32_t away) {
        int32_t from = home + away;
        from = from < 0 ? 0 : from > Unit::trim_max ? Unit::trim_max : from;
        Unit::autotrim(false);
        const bool set = Unit::set_trim(static_cast<uint8_t>(from));
        (void)next();
        Unit::autotrim(true);
        bool good = set;
        int32_t at = from;
        // Ten steps at one a SYNC at the least, and the two that a limit is
        // of the smallest steps.
        for (uint32_t i = 0; i < 12u; ++i) {
            const CrsStatus s = next();
            const int32_t t = Unit::trim();
            const int32_t moved = away > 0 ? at - t : t - at;
            good = good && !s.error && within(moved, s.fecap >= limit ? 1 : 0, 2);
            if (s.fecap < limit) {
                good = good && moved == 0;
                at = t;
                break;
            }
            at = t;
        }
        if (!good || !within(at - home, -rest_steps, rest_steps)) {
            say("from ", from, " to ", at, ", home ", home);
        }
        return good && within(at - home, -rest_steps, rest_steps);
    }

    // ---- e - the end of the range ------------------------------------------------------------

    /// RELOAD 16 per cent from where the oscillator is at the middle trim:
    /// under 128 limits, and more than the whole trim can move from there and
    /// the three limits of a SYNCWARN.
    static void range_end() {
        auto& b = Desk::bench;
        if (!ready("the end of the range: the desk's reference does not start")) {
            return;
        }
        constexpr int32_t away = static_cast<int32_t>(ratio * 16u / 100u);
        constexpr int32_t reach = (Unit::trim_middle + 1) * ticks(C::trim_step_max_ppm);
        static_assert(away + 2 * noise < 128 * felim && away - reach - 2 * noise > 3 * felim);
        const bool found = started(config(ratio - 1, false));
        const Mean m = mean(16);
        b.verdict("the oscillator's own error is found", found && m.good);
        for (const bool up : {true, false}) {
            const uint8_t end = up ? Unit::trim_max : uint8_t{0};
            const bool ok = started(config(static_cast<int32_t>(ratio) - 1 + m.ticks + (up ? away : -away), true));
            CrsStatus s;
            uint32_t n = 0;
            for (; n < 70u && !s.error; ++n) {
                s = next();
            }
            b.verdict(up ? "a RELOAD out of reach above: the trim ends at the top, TRIMOVF with ERRF, still SYNCWARN"
                         : "and below: at 0",
                      ok && s.error && s.trim_overflow && s.sync_warn && !s.sync_err && !s.sync_miss &&
                          Unit::trim() == end);
            b.verdict("and stays there", next().trim_overflow && Unit::trim() == end);
        }
        Unit::stop();
    }

    // ---- f - software's SYNC ---------------------------------------------------------------------

    static void software() {
        auto& b = Desk::bench;
        if (!Desk::oscillator(true)) {
            b.verdict("the HSI48 starts", false);
            return;
        }
        auto& r = Unit::regs();
        // The defaults, whose reference is a USB host that is not there.
        const bool ok = Unit::start({});
        Unit::software_sync();   // the counter reloaded: a period begins
        const uint32_t t0 = Desk::cycles();
        pause(us(20));
        b.verdict("SWSYNC clears itself, CEN and AUTOTRIMEN still set",
                  ok && (r.CR & (Cr::swsync | Cr::cen | Cr::autotrimen)) == (Cr::cen | Cr::autotrimen));
        const uint8_t trim = Unit::trim();
        Unit::clear();
        const bool zero = wait([] { return Unit::status().expected; }, us(3000));
        const uint32_t t1 = Desk::cycles();
        const bool miss = wait([] { return Unit::status().sync_miss; }, us(3000));
        const uint32_t t2 = Desk::cycles();
        const CrsStatus s = Unit::status();
        b.verdict("with no SYNC the counter reaches zero, ESYNC, then 128 limits past it, SYNCMISS",
                  zero && miss && s.error && !s.sync_ok && !s.sync_warn && !s.sync_err && Unit::trim() == trim);
        // 48000 ticks, then 128 limits; the oscillator's tolerance, a poll
        // either side and the trim's two steps.
        const uint32_t limits = 128u * Config{}.felim;
        b.verdict("at the times the two numbers say", near(t1 - t0, 48'000) && near(t2 - t0, 48'000 + limits));
        Unit::clear();
        pause(us(5000));
        b.verdict("then the counter stands: five milliseconds, no flag", (r.ISR & Isr::reg.defined() & 0x70Fu) == 0u);

        // Two SYNCs by software, a known time apart by the desk's counter.
        const bool again = Unit::start({.sync = CrsSync::pad, .autotrim = false});
        for (const uint32_t period : {900u, 1100u}) {
            Unit::software_sync();
            pause(us(10));
            Unit::clear();
            const uint32_t a = Desk::cycles();
            Unit::software_sync();
            const uint32_t from = Desk::cycles();
            pause(us(10));
            Unit::clear();
            while (Desk::cycles() - a < us(period)) {
                Desk::idle();
            }
            const uint32_t to = Desk::cycles();
            Unit::software_sync();
            const uint32_t z = Desk::cycles();
            pause(us(10));
            const CrsStatus m = Unit::status();
            const int32_t lo = counted(to - from) - 48'000;
            const int32_t hi = counted(z - a) - 48'000;
            const int32_t slack = static_cast<int32_t>(48u * period * (Desk::oscillator_ppm + Desk::hclk_ppm) / 1'000'000u) + 48;
            b.verdict(period < 1000u ? "two software SYNCs 900 us apart: slow, by that much, SYNCWARN"
                                     : "1100 us apart: fast, by that much, SYNCWARN",
                      again && m.sync_warn && !m.error && m.below == (period < 1000u) &&
                          within(off(m), lo - slack, hi + slack));
        }
        Unit::stop();
    }

    /// Ticks of 48 MHz in `cycles` of the desk's counter.
    static int32_t counted(uint32_t cycles) {
        return static_cast<int32_t>(uint64_t{cycles} * 48'000'000u / Desk::Clock::hz);
    }
    static bool near(uint32_t cycles, uint32_t n) {
        const int32_t slack = static_cast<int32_t>(
            uint64_t{n} * (Desk::oscillator_ppm + Desk::hclk_ppm + 2u * C::trim_step_max_ppm) / 1'000'000u);
        return within(counted(cycles) - static_cast<int32_t>(n), -slack - 48, slack + 48 * 25);
    }
};

} // namespace brio
