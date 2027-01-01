/*
 * lptim_v1b_suite.hpp
 *
 * The suite of ST's low-power timer, version 1b (brio/st/lptim_v1b.hpp): the
 * letters shared with version 2a (test/st/lptim_suite_parts.hpp, which says
 * what the desk states) and the ones for what this version says in its own
 * way - the interrupt enables written while disabled, a flag cleared in the
 * handler alone, the inputs' source, the one compare value. It needs no
 * wire: every pad is walked by its own pull or read back.
 *
 * WHAT THE DESK SAYS beside that header's list:
 *
 *   alarm, not_on_other   a trigger row of code 1, and one `other` has not got
 *   inner1, inner2        a source inside the chip for each input of `timer`,
 *                         whose level stands still at zero: a comparator that
 *                         nothing enables
 *   inner_word            the register that selects them, as the manual
 *                         draws it: CFGR2 or OR
 *   inner_not_on_other    a source of Input1 that `other` has not got
 *
 *     using Suite = brio::LptimV1bSuite<Desk>;
 *     extern "C" void LPTIM1_IRQHandler() { Suite::timer_isr(); }
 *     ...
 *     Suite::letters();
 *     Desk::serve();
 */

#pragma once

#include <stdint.h>

#include "lptim_suite_parts.hpp"
#include "st/lptim_v1b.hpp"

namespace brio {

/// How the shared letters say it to this version.
template <typename Desk>
struct LptimV1bVerbs {
    using C = typename Desk::Chip;
    template <uint8_t n>
    using Timer = LptimV1b<C, n>;
    using Config = LptimV1bConfig<C>;
    using Flag = LptimV1bFlag;
    static constexpr uint32_t match = Flag::cmpm;
    static constexpr uint32_t compare_ok = Flag::cmpok;
    static constexpr typename C::Trigger alarm = Desk::alarm;
    static constexpr typename C::Trigger not_on_other = Desk::not_on_other;

    template <class L>
    static bool set_compare(uint16_t v) {
        return L::set_cmp(v);
    }
    template <class L>
    static uint16_t compare() {
        return L::cmp();
    }
    template <class L>
    static bool wait_compare() {
        return L::wait_cmp_ok();
    }
    /// Configured, enabled, period and compare in place, not started. The
    /// flags are cleared where the program may: with an interrupt enabled they
    /// are the handler's.
    template <class L>
    static bool bring_up(Config c, uint32_t irqs, uint16_t arr, uint16_t compare, bool = false) {
        c.interrupts = irqs;
        const bool ok = lptim_v1b_bring_up<L>(c, arr, compare);
        if (irqs == 0u) {
            (void)L::clear_flags(Flag::all);
        }
        return ok;
    }
    template <class T>
    static bool timeout_up(uint16_t counts) {
        return bring_up<T>({.trigger_edge = LptimTriggerEdge::rising, .timeout = true}, 0u, 0xFFFF, counts) &&
               T::start_continuous();
    }
    template <class L>
    static bool count_input(bool clock, LptimClockPolarity p, LptimFilter f) {
        using Pulses = LptimV1bPulseCounter<L>;
        return clock ? Pulses::setup_external(p, C::Input1::pad, f) : Pulses::setup_sampled(p, C::Input1::pad, f);
    }
    template <class E>
    static bool encoder_up(uint16_t period) {
        return E::setup(period, LptimClockPolarity::both, C::Input1::pad, C::Input2::pad, true);
    }

    template <class L, uint16_t top>
    using Pwm = LptimV1bPwm<L, top>;
    /// A duty of zero is no pulse.
    static constexpr uint16_t least_duty = 0;
    template <class L>
    using Counter = LptimV1bCounter<L>;
    template <class L>
    using Encoder = LptimV1bEncoder<L>;
    template <class L>
    using Tick = LptimV1bPeriodicTick<L>;
};

template <typename Desk>
class LptimV1bSuite : LptimParts<Desk, LptimV1bVerbs<Desk>> {
    using V = LptimV1bVerbs<Desk>;
    using Parts = LptimParts<Desk, V>;
    using C = typename Desk::Chip;
    using Flag = LptimV1bFlag;
    using Kernel = typename C::Clock;
    using typename Parts::L1;
    using typename Parts::L2;
    using typename Parts::Out;
    using typename Parts::In1;
    using typename Parts::Regs;
    using Parts::entries_, Parts::served_, Parts::watch, Parts::alone;
    using Parts::now, Parts::lse, Parts::periods, Parts::slack, Parts::pull, Parts::edge, Parts::us;
    using Parts::say, Parts::wait, Parts::pause, Parts::settle;
    template <class P>
    using As = typename Parts::template As<P>;
    static bool up(uint32_t flag) { return Parts::template up<L1>(flag); }
    static bool seen(uint32_t flag, uint32_t limit, uint32_t& at) { return Parts::template seen<L1>(flag, limit, at); }
    static bool on_lse() { return Parts::template on_lse<L1>(); }

public:
    /// The body of `timer`'s vector.
    static void timer_isr() { (void)Parts::body(); }

    static void letters() {
        auto& b = Desk::bench;
        b.letter('a', "the registers, the refusals, the clocks and the reset", &Parts::registers);
        b.letter('b', "the inputs' source, the interrupt enables, who clears a flag", &selections);
        b.letter('c', "the handshakes, the start and the two counter resets", &handshakes);
        b.letter('e', "the rate: every prescaler, every instance", &Parts::rates);
        b.letter('f', "the autoreload and the compare rewritten under way", &Parts::rewritten);
        b.letter('g', "the output: PWM, one pulse, set-once, a compare equal to the period", &output);
        b.letter('h', "one-shot and continuous", &Parts::shots);
        b.letter('i', "the external trigger and the time-out", &triggers<Desk>);
        b.letter('j', "Input1 as the clock and sampled", &edges);
        b.letter('k', "the encoder", &Parts::encoder);
        b.letter('o', "the interrupts", &interrupts);
        b.letter('p', "the count carried to 32 bits", &Parts::long_count);
    }

private:
    static uint32_t inputs() {
        if constexpr (requires { typename Regs::Or; }) {
            return L1::regs().OR;
        } else {
            return L1::regs().CFGR2;
        }
    }

    static void selections() {
        auto& bench = Desk::bench;
        L1::init();
        L1::kernel_clock(Kernel::pclk);
        const bool taken = L1::configure({.input1 = Desk::inner1, .input2 = Desk::inner2});
        const uint32_t word = inputs();
        say("the inputs' register ", hex(word));
        bench.verdict("each input's source inside the chip, by the manual's codes", taken && word == Desk::inner_word);
        bench.verdict("and the pads again", L1::configure({}) && inputs() == 0u);
        if constexpr (!alone) {
            bench.verdict("refused on the other instance: a source of Input1 it has not got, a second input, the "
                          "encoder and its two interrupts",
                          !L2::config_valid({.input1 = Desk::inner_not_on_other}) &&
                              !L2::config_valid({.input2 = Desk::inner2}) && !L2::config_valid({.encoder = true}) &&
                              !L2::config_valid({.interrupts = Flag::up}) &&
                              !L2::config_valid({.interrupts = Flag::down}) &&
                              L2::config_valid({.interrupts = Flag::all & ~Flag::encoder_only}));
        }

        // 26.7.3's bits, written out.
        L1::reset();
        bench.verdict("the enables of a configuration in IER",
                      L1::configure({.interrupts = Flag::arrm | Flag::cmpok}) && L1::interrupts() == 0x0Au);
        bench.verdict("one added, one taken away, one that does not exist refused",
                      L1::interrupts(Flag::cmpm | Flag::down, true) && L1::interrupts() == 0x4Bu &&
                          L1::interrupts(Flag::cmpok, false) && L1::interrupts() == 0x43u &&
                          !L1::interrupts(0x80u, true) && L1::interrupts() == 0x43u);
        bench.verdict("a configuration with an enable that does not exist refused, nothing written",
                      !L1::configure({.prescaler = LptimPrescaler::div2, .interrupts = 0x80u}) &&
                          static_cast<uint32_t>(L1::regs().CFGR) == 0u && L1::interrupts() == 0x43u);
        L1::enable();
        bench.verdict("refused while enabled", !L1::interrupts(Flag::cmpok, true) && L1::interrupts() == 0x43u);

        // ES0548 2.8.2, ES0418 2.9.2: with an interrupt enabled, only the handler
        // clears a flag.
        const bool landed = L1::set_arr(99) && L1::wait_arr_ok();
        bench.verdict("with an interrupt enabled a flag is not cleared from here",
                      landed && !L1::clear_flags(Flag::arrok) && up(Flag::arrok));
        L1::reset();
        const bool again = L1::configure({}) && (L1::enable(), L1::set_arr(99)) && L1::wait_arr_ok();
        bench.verdict("with none it is", again && L1::clear_flags(Flag::arrok) && !up(Flag::arrok));
        L1::release();
    }

    static void handshakes() {
        Parts::handshakes();
        auto& bench = Desk::bench;
        if (!on_lse()) {
            return;
        }
        // How long a compare takes to land under a divided clock. The chapter
        // says only that the write is synchronized; the family's sleep site
        // counts on no more than four counts of the counter.
        const bool ok = V::template bring_up<L1>({.prescaler = LptimPrescaler::div16}, 0u, 0xFFFF, 0xFFFE) &&
                        L1::start_continuous();
        pause(lse(16u * 5u));
        const uint32_t t0 = now();
        const bool landed = L1::set_cmp(100) && L1::wait_cmp_ok();
        const uint32_t took = now() - t0;
        say("a compare under the crystal over 16 landed after ", periods(took), " periods");
        bench.verdict("the write lands", ok && landed && L1::cmp_ok() && L1::cmp() == 100u);
        bench.at_most("within four counts of the divided clock", took, lse(64) + slack(), "cycles");
        (void)on_lse();
        const bool came_up = lptim_v1b_bring_up<L1>({}, 39, 9);
        bench.verdict("the bring-up returns when both its writes have landed", came_up && L1::arr_ok() && L1::cmp_ok());
        L1::release();
    }

    static void output() {
        Parts::output();
        auto& bench = Desk::bench;
        if (!on_lse()) {
            return;
        }
        // 26.4.10 wants the compare below the autoreload. Equal to it, the match
        // still comes once a period and the output stays low, which is how the
        // PWM's duty of zero is made.
        Out::claim();
        bool ok = V::template bring_up<L1>({}, 0u, 9, 9) && L1::start_continuous();
        uint32_t t0 = 0, t1 = 0, t2 = 0;
        ok = seen(Flag::cmpm, lse(40), t0) && ok;
        ok = seen(Flag::cmpm, lse(40), t1) && ok;
        bench.equals("a compare equal to the autoreload: a match every", ok ? periods(t1 - t0) : 0u, 10u, "counts");
        bench.verdict("and no pulse", !Out::pin::read() && !edge(true, lse(40), t2));
        Out::release();
        L1::release();
    }

    /// The shared letter, then the time-out as the task that takes the
    /// interrupt, where the trigger's pad is `timer`'s.
    template <typename D>
    static void triggers() {
        Parts::template triggers<D>();
        if constexpr (D::has_etr && D::etr_timer == D::timer) {
            auto& bench = D::bench;
            using Etr = StLptimPad<C, D::etr>;
            using Timeout = LptimV1bTimeout<L1>;
            const As<Etr> etr{};
            constexpr auto pad = C::Trigger::etr_pad;
            pull(etr, false);
            settle();
            if (!on_lse()) {
                return;
            }
            bench.verdict("refused: a time-out that software would feed, and one that leaves the autoreload no room",
                          !Timeout::setup(pad, LptimTriggerEdge::software, 40) &&
                              !Timeout::setup(pad, LptimTriggerEdge::rising, 0xFFFF) && !L1::enabled());
            watch();
            bool ok = Timeout::setup(pad, LptimTriggerEdge::rising, 40) && L1::cmp() == 40u;
            pause(lse(12));
            entries_ = 0;
            served_ = 0;
            for (uint8_t i = 0; i < 3u; ++i) {
                pull(etr, true);
                pause(lse(15));
                pull(etr, false);
                pause(lse(15));
            }
            const bool quiet = entries_ == 0u && !Timeout::expired();
            // The third trigger was 30 periods ago, the match comes 41 to 45
            // after it.
            pause(lse(20));
            bench.verdict("the time-out's interrupt: none while the triggers come, one when they stop",
                          ok && quiet && entries_ == 1u && served_ == Timeout::flag);
            C::Interrupts::disable(L1::irq());
            pull(etr, true);
            pause(lse(50));
            bench.verdict("expired() says so until the handler has served it", Timeout::expired());
            Timeout::stop();
            bench.verdict("stopped", !L1::enabled() && !Timeout::expired());

            // PRESC = 1, TRGFLT = 3, TRIGEN = 2, TIMOUT (26.7.4).
            (void)on_lse();
            ok = Timeout::setup(pad, LptimTriggerEdge::falling, 40, LptimPrescaler::div2, LptimFilter::samples8);
            bench.verdict("its divider, its filter and its edge are the ones asked for",
                          ok && static_cast<uint32_t>(L1::regs().CFGR) ==
                                    (1u << 9 | 3u << 6 | 2u << 17 | 1u << 19));

            // Printed and not judged: 26.4.8 says that in set-once mode a
            // trigger after the first is discarded.
            pull(etr, false);
            settle();
            (void)on_lse();
            ok = V::template bring_up<L1>(
                     {.trigger_edge = LptimTriggerEdge::rising, .waveform = LptimWaveform::set_once}, 0u, 19, 9) &&
                 L1::start_single();
            pause(lse(8));
            uint32_t t = 0;
            pull(etr, true);
            ok = seen(Flag::arrm, lse(60), t) && ok;
            pull(etr, false);
            pause(lse(8));
            pull(etr, true);
            const bool more = seen(Flag::arrm, lse(60), t);
            bench.verdict("set-once: the first trigger runs one period", ok);
            say("a second trigger ", more ? "ran another" : "was discarded");
            Etr::release();
            L1::release();
        }
    }

    static void edges() {
        Parts::edges();
        // Input1 from inside the chip: the pad may move, the counter does not.
        const As<In1> in1{};
        pull(in1, false);
        settle();
        const uint32_t hold = us(20);
        uint16_t counts[2]{};
        bool ok = true;
        for (uint8_t i = 0; i < 2u; ++i) {
            L1::init();
            L1::kernel_clock(Kernel::pclk);
            ok = LptimV1bPulseCounter<L1>::setup_sampled(LptimClockPolarity::rising,
                                                         i == 0u ? Desk::inner1 : C::Input1::pad) &&
                 ok;
            pause(hold);
            Parts::pulses(7, hold);
            counts[i] = L1::count_raw();
        }
        Desk::bench.verdict("with its source inside the chip Input1 no longer follows the pad",
                            ok && counts[0] == 0u && counts[1] == 7u);
        // CKSEL, CKPOL = 1, CKFLT = 2 (26.7.4).
        L1::reset();
        ok = LptimV1bPulseCounter<L1>::setup_external(LptimClockPolarity::falling, C::Input1::pad,
                                                      LptimFilter::samples4);
        Desk::bench.verdict("Input1 as the clock, its edge and its filter the ones asked for",
                            ok && static_cast<uint32_t>(L1::regs().CFGR) == (1u << 0 | 1u << 1 | 2u << 3));
        In1::release();
        L1::release();
    }

    static void interrupts() {
        Parts::interrupts();
        auto& bench = Desk::bench;
        if (!on_lse()) {
            return;
        }
        // The compare's flag rises in every period and its interrupt is not
        // enabled: the handler that serves the autoreload clears it, first.
        watch();
        const bool ok = V::template bring_up<L1>({}, Flag::arrm, 39, 9) && L1::start_continuous();
        entries_ = 0;
        served_ = 0;
        const bool twice = wait([] { return entries_ == 2u; }, lse(120));
        const bool swept = !up(Flag::cmpm) && !up(Flag::arrm);
        pause(lse(20));
        bench.verdict("the handler clears the flag whose interrupt is not enabled, and returns the other alone",
                      ok && twice && swept && up(Flag::cmpm) && served_ == Flag::arrm);
        bench.verdict("what would wake the chip: an enabled flag, not another", L1::pending_wake() == 0u);
        C::Interrupts::disable(L1::irq());
        pause(lse(45));   // a whole period of 40: where in one the lines above have left it is not known
        bench.verdict("and the enabled one, once it stands", L1::pending_wake() == Flag::arrm);

        // The tick's period rewritten under way, from 40 periods of the crystal
        // to 10, before the count has passed the new one: the store lands in the
        // time the start takes. The lap in progress may still end at the old
        // value; 50 periods on only the new one is left, and a window of 105
        // holds 10 or 11 of its matches.
        (void)on_lse();
        watch();
        using Tick = typename V::template Tick<L1>;
        const bool moved = Tick::setup(LptimPrescaler::div1, 39) && Tick::set_period(9);
        pause(lse(50));
        entries_ = 0;
        pause(lse(105));
        bench.within("the tick's period from 40 to 10, over 105: ticks", moved ? entries_ : 0u, 10u, 11u);

        // Two rewrites, as LptimV1bPeriodicTick::set_period() says to space them.
        (void)on_lse();
        watch();
        bool spaced = Tick::setup(LptimPrescaler::div1, 39) && Tick::set_period(29);
        entries_ = 0;
        spaced = wait([] { return entries_ == 2u; }, lse(120)) && Tick::set_period(19) && spaced;
        pause(lse(80));
        entries_ = 0;
        pause(lse(205));
        bench.within("rewritten twice, to 30 and to 20, over 205: ticks", spaced ? entries_ : 0u, 10u, 11u);

        // The same with no interrupt, by ARROK.
        (void)on_lse();
        const auto rewrite = [](uint16_t period) {
            return L1::clear_flags(Flag::arrok) && Tick::set_period(period) && L1::wait_arr_ok();
        };
        const bool polled = Tick::setup(LptimPrescaler::div1, 39, false) && rewrite(29) && rewrite(19);
        pause(lse(80));
        uint32_t t0 = 0, t1 = 0;
        const bool came = seen(Flag::arrm, lse(40), t0) && seen(Flag::arrm, lse(40), t0) && seen(Flag::arrm, lse(40), t1);
        bench.equals("and without the interrupt, by ARROK: a tick every", polled && came ? periods(t1 - t0) : 0u, 20u,
                     "counts");
        C::Interrupts::disable(L1::irq());
        L1::release();
    }
};

} // namespace brio
