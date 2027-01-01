/*
 * timer_v1_suite.hpp
 *
 * The suite of ST's general timer, versions 1, 2 and 3, one for the model
 * and for every chip. What it judges is the hardware as the manual
 * describes it, through the driver (brio/st/timer_v1.hpp).
 *
 * TIMERS JUDGE TIMERS. A verdict on a time is a count of timer ticks another
 * timer of the same chip captured: the meter below runs free and takes its
 * count at each update, compare or edge of the timer under test, by an
 * internal trigger or by a wire. No verdict is a time the core measured, so
 * none depends on the core's speed; the desk's cycle counter only bounds the
 * waits. The periods, some 8000 ticks, are long against the few accesses
 * that read one capture before the next comes.
 *
 * THE BOUNDS. Both timers count one clock, so an interval between two
 * events of one kind has no error but the grid's: a tick either way
 * (`grid`). An interval between two edges of different kinds, or over two
 * paths, adds the difference of the two paths: a rise and a fall through a
 * pad's driver, 5 ns apart at most on these parts' fast pads, and a clock of
 * resynchronization, three ticks in all at 250 MHz (`skew`).
 *
 * THE DESK gives the timers their roles, by number:
 *
 *   source     four channels; makes the waves, and is the timer under test
 *              for the time base
 *   meter      four channels; measures
 *   counter    four channels and an ETR input; counts and decodes. It may
 *              be the meter
 *   pair       one complementary channel and a break input
 *   advanced   a repetition counter and a break unit
 *   basic      a periodic tick, on a line of its own: a basic timer where the
 *              chip has one
 *   watcher    a slave the counter's trigger output reaches; it may be the
 *              meter where that is not the counter
 *   twin_a, twin_b   two timers on one interrupt line, 0 for none
 *   ruler      a timer the desk itself runs on, 0 for none: left alone
 *
 * link(slave, master), the trigger by which one reaches the other: the meter
 * from the source and from `advanced`, `advanced` from the source, the source
 * from the meter, the watcher from the counter. timer_hz(n), a timer's clock.
 * `Burst`, a DMA engine that writes half-words, or words where the meter
 * counts 32 bits, or the family's empty slot,
 * and `burst_request`, the meter's update on it. inner_reader, a timer whose
 * TI1 can read, by TISEL's `inner_code`, channel `inner_source` of the source
 * inside the chip, which has its pad at `inner_pad`; 0 for none.
 * may_write_reserved: whether letter a also writes ones where the description
 * has no bit, which a board may and the model reports. The pads are named for
 * the timer and the channel; break_drive is the pad of the gate wire a plain
 * output may drive. Three things a desk says only where it has them:
 * `TimerPad<sel>`, the type a pad is claimed through, where a pad has no
 * function number (the program has then chosen the columns of pads);
 * `cr1_beyond`, bits of CR1 the description has not got and a reset sets;
 * and `meter_3`, the pad of the meter's third input, which letter r holds
 * low by a pull-down, for the XOR takes that input in: a pad nothing on the
 * board holds.
 * And three wires:
 *
 *   wave     source channel `wave`                      -> meter TI1, counter TI1
 *   wave2    source channel `wave ^ 1`, pair channel 1  -> meter TI2, counter TI2
 *   gate     source channel `gate`, pair channel 1N     -> counter ETR, source TI1, pair BKIN
 *
 * Where the counter has TI1 and ETR on one pad, `wave` and `gate` are one
 * channel and the first wire and the third one net: no letter for a version
 * without the encoder's index drives both.
 *
 * A LEVEL IS FORCED WITH THE COUNTER RUNNING. ST's manuals let a forced mode
 * reach the pad at any time; on WCH's build a channel's output moves only
 * while its timer counts (docs/st/timer_v1.md, "On a CH32"). So a letter that
 * reads a level at a pad starts the counter first, which is right for both,
 * and takes a compare event it needs from a match and not from EGR.
 */

#pragma once

#include <stdint.h>

#include <array>
#include <span>
#include <type_traits>
#include <utility>

#include "st/timer_v1.hpp"
#include "suite_tools.hpp"

namespace brio {

template <typename Desk>
class TimerV1Suite : SuiteTools<Desk> {
    using Tools = SuiteTools<Desk>;
    using Tools::pause;
    using Tools::say;
    using Tools::settle;
    using Tools::us;
    using Tools::wait;

    using Chip = typename Desk::Chip;
    using Regs = typename Chip::Regs;
    using Word = typename Chip::Word;
    using PinSel = typename Chip::PinSel;
    template <uint8_t n>
    using T = TimerV1<Chip, n>;

    using S = T<Desk::source>;
    using M = T<Desk::meter>;
    using E = T<Desk::counter>;
    using P = T<Desk::pair>;
    using R = T<Desk::advanced>;
    using B = T<Desk::basic>;

    template <PinSel sel, typename D = Desk>
    struct PadChoice {
        using Type = TimerV1Pad<Chip, sel>;
    };
    template <PinSel sel, typename D>
        requires requires { typename D::template TimerPad<sel>; }
    struct PadChoice<sel, D> {
        using Type = typename D::template TimerPad<sel>;
    };
    template <PinSel sel>
    using PadOf = typename PadChoice<sel>::Type;

    static constexpr uint32_t cr1_beyond = [] {
        if constexpr (requires { Desk::cr1_beyond; }) return uint32_t{Desk::cr1_beyond}; else return uint32_t{0};
    }();

    static constexpr uint8_t wave = Desk::wave;
    static constexpr uint8_t wave2 = Desk::wave ^ 1u;
    static constexpr uint8_t gate = Desk::gate;

    static constexpr bool version_wide = requires { typename Regs::Ccmr3; };
    static constexpr bool version2 = requires { typename Regs::Ecr; };

    static constexpr uint32_t grid = 1;
    static constexpr uint32_t skew = 3;
    static constexpr uint32_t period = 8000;

    static_assert(M::capture_channels == 4u && S::channels >= 4u && P::complementary_channels >= 1u && R::has_break);

public:
    TimerV1Suite() = delete;

    static void letters() {
        auto& b = Desk::bench;
        b.letter('a', "registers: every timer against its row of the chip's table", &registers);
        b.letter('b', "the time base: up, down, centre-aligned, the prescaler", &time_base);
        b.letter('c', "the shadows: reload, prescaler, compare, UDIS, URS", &shadows);
        b.letter('d', "PWM on a wire, its period and width", &pwm);
        b.letter('e', "captures: edges, prescaler, filter, overcapture, intervals", &captures);
        b.letter('f', "one pulse: its delay and its width", &one_pulse);
        b.letter('g', "the repetition counter", &repetition);
        b.letter('h', "the slave controller: counting, gated, reset, trigger", &slaves);
        b.letter('i', "the external trigger as a clock, and OCREF_CLR", &external_trigger);
        b.letter('j', "the encoder, both ways, in every mode", &encoder);
        b.letter('k', "the encoder's index", &index);
        b.letter('l', "the complementary pair and its dead times", &dead_time);
        b.letter('m', "the break, the idle levels, LOCK", &breaks);
        b.letter('n', "the output modes", &output_modes);
        b.letter('o', "interrupts: each line, a shared line, the tick", &interrupts);
        b.letter('p', "a DMA burst at the update", &dma_burst);
        b.letter('q', "dithering", &dithering);
        b.letter('r', "the input multiplexer and the XOR", &inputs);
        b.letter('s', "the commutation event", &commutation);
        b.letter('t', "release, and what a timer refuses", &release);
        b.letter('u', "each verb's own bits, and its neighbours' left alone", &verbs);
    }

    /// Every vector of a timer above calls this with its own line.
    static void isr(typename Chip::Irq line) {
        uint32_t hit = serve<Desk::source>(line);
        hit |= serve<Desk::advanced>(line);
        hit |= serve<Desk::basic>(line);
        hit |= serve<Desk::twin_a>(line);
        hit |= serve<Desk::twin_b>(line);
        // A flag nobody takes would bring the core back here for ever: the
        // line is shut, and the letter that waits for it fails.
        empty_ = hit != 0u ? 0u : empty_ + 1u;
        if (empty_ > 8u) {
            Chip::Interrupts::disable(line);
        }
    }
    /// And the vector of the burst's DMA channel this.
    static void dma_isr() {
        if constexpr (Desk::Burst::present) {
            burst_flags_ = burst_flags_ | Desk::Burst::service();
        }
    }

private:
    // ---- tools ----------------------------------------------------------------------

    static constexpr auto& bench() { return Desk::bench; }

    /// `ticks` of timer n's clock, in the meter's.
    template <uint8_t n, uint8_t by = Desk::meter>
    static constexpr uint32_t ticks(uint32_t count) {
        return static_cast<uint32_t>(uint64_t{count} * Desk::timer_hz(by) / Desk::timer_hz(n));
    }
    static bool near(const char* name, uint32_t value, uint32_t expected, uint32_t slack) {
        return bench().within(name, value, expected > slack ? expected - slack : 0u, expected + slack, "ticks");
    }

    template <PinSel sel>
    static void drive() {
        PadOf<sel>::claim(Desk::speed);
    }
    template <PinSel sel>
    static void listen() {
        PadOf<sel>::claim_input();
    }
    template <PinSel sel>
    static bool level() {
        settle();
        return Chip::template Pad<sel>::read();
    }

    template <class Timer>
    static void off() {
        Chip::Interrupts::disable(Timer::irq());
        Chip::Interrupts::disable(Timer::cc_irq());
        Chip::Interrupts::disable(Timer::trigger_irq());
        Chip::Interrupts::disable(Timer::break_irq());
        Timer::init();
        Timer::release();
    }
    /// The machine as a letter finds it: the timers clean and their clocks
    /// off, the pads free.
    static void rest() {
        off<S>();
        off<M>();
        off<E>();
        off<P>();
        off<R>();
        off<B>();
        PadOf<Desk::source_wave>::release();
        PadOf<Desk::source_wave2>::release();
        PadOf<Desk::source_gate>::release();
        PadOf<Desk::source_1>::release();
        PadOf<Desk::meter_1>::release();
        PadOf<Desk::meter_2>::release();
        PadOf<Desk::counter_1>::release();
        PadOf<Desk::counter_2>::release();
        PadOf<Desk::counter_etr>::release();
        PadOf<Desk::pair_out>::release();
        PadOf<Desk::pair_out_n>::release();
        PadOf<Desk::pair_break>::release();
    }
    /// What ends a letter, whichever way it leaves.
    struct AtRest {
        AtRest() = default;
        AtRest(const AtRest&) = delete;
        AtRest& operator=(const AtRest&) = delete;
        ~AtRest() { rest(); }
    };

    static constexpr uint32_t long_wait = us(5000);

    /// Between a store that moves the breaks' enables or polarities, or MOE,
    /// and the reading of BDTR. 43.3.18 asks for a clock of the bus in the
    /// first case, and in the second for an instruction in between, the
    /// output's switch and the bit software reads being two signals. A break
    /// clears MOE by the same path.
    static void bdtr_settles() { pause(us(1)); }

    /// Two captures of channel `ch` in a row, none missed: the ticks
    /// between them.
    template <class Timer>
    static bool gap(uint8_t ch, uint32_t& out) {
        for (uint8_t attempt = 0; attempt < 8u; ++attempt) {
            Timer::clear_flags(Timer::compare_flag(ch) | Timer::overcapture_flag(ch));
            if (!wait([ch] { return Timer::flag(Timer::compare_flag(ch)); }, long_wait)) {
                return false;
            }
            const uint32_t first = Timer::compare(ch);
            if (!wait([ch] { return Timer::flag(Timer::compare_flag(ch)); }, long_wait)) {
                return false;
            }
            const uint32_t second = Timer::compare(ch);
            if (!Timer::flag(Timer::overcapture_flag(ch))) {
                out = (second - first) & Timer::max_period;
                return true;
            }
        }
        return false;
    }
    static uint32_t gap_or_zero() {
        uint32_t g = 0;
        return gap<M>(0, g) ? g : 0u;
    }

    /// The meter free-running, its channel 1 capturing at each rise of
    /// timer n's trigger output (43.6.7's TRC).
    static bool watch_trigger(uint8_t n) {
        M::init();
        const bool ok = M::configure({.period = M::max_period}) &&
                        M::capture_channel(0, {.select = TimChannelSelect::trc}) &&
                        M::slave({.trigger = Desk::link(Desk::meter, n)});
        M::enable(true);
        return ok;
    }

    /// Timer `Timer` free-running, input `in` captured at both edges: the
    /// rise by its own channel, the fall by the other of the two.
    template <class Timer>
    static bool watch_wire(uint8_t in, uint8_t filter = 0) {
        Timer::init();
        const bool ok =
            Timer::configure({.period = Timer::max_period}) &&
            Timer::capture_channel(in, {.select = TimChannelSelect::direct, .filter = filter}) &&
            Timer::capture_channel(in ^ 1u, {.select = TimChannelSelect::indirect,
                                             .polarity = TimCapturePolarity::falling, .filter = filter});
        Timer::enable(true);
        return ok;
    }
    /// The high time of a wave of `whole` ticks, from one rise and one fall
    /// of it, of the same turn or not.
    template <class Timer>
    static uint32_t high_time(uint8_t in, uint32_t whole) {
        const uint32_t both = Timer::compare_flag(in) | Timer::compare_flag(in ^ 1u);
        Timer::clear_flags(both);
        if (!wait([both] { return (Timer::flags() & both) == both; }, long_wait) || whole == 0u) {
            return 0;
        }
        const uint32_t apart = Timer::compare(in ^ 1u) - Timer::compare(in);
        const int64_t signed_apart = Timer::counter_bits == 32u ? int64_t{static_cast<int32_t>(apart)}
                                                                : int64_t{static_cast<int16_t>(apart)};
        const int64_t turn = int64_t{whole};
        return static_cast<uint32_t>(((signed_apart % turn) + turn) % turn);
    }
    template <class Timer>
    static void judge_wave(const char* what, uint8_t in, uint32_t whole, uint32_t high, uint32_t slack = skew) {
        uint32_t got = 0;
        (void)gap<Timer>(in, got);
        near(what, got, whole, grid);
        near("  and its high time", high_time<Timer>(in, whole), high, slack);
    }

    // ---- a: registers ------------------------------------------------------------------

    /// The bits of a register this letter writes: what software may set in
    /// one store of a stopped timer without starting, locking or arming
    /// anything, and no code the manual reserves.
    static constexpr uint32_t writable(const Register& r) {
        uint32_t m = r.bits(Access::rw);
        const uint32_t at = r.offset;
        if (at == Regs::Cr1::reg.offset) {
            m &= ~(Regs::Cr1::cen | Regs::Cr1::dir | (2u << Regs::Cr1::ckd.pos));
        } else if (at == Regs::Smcr::reg.offset) {
            if constexpr (version_wide) m &= ~uint32_t{Regs::Smcr::sms_3};
        } else if (at == Regs::Bdtr::reg.offset) {
            m &= ~(Regs::Bdtr::lock | Regs::Bdtr::bke | Regs::Bdtr::moe);
            if constexpr (version_wide) {
                m &= ~(Regs::Bdtr::bk2e | Regs::Bdtr::bkdsrm | Regs::Bdtr::bk2dsrm);
            }
        } else if (at == Regs::Dcr::reg.offset) {
            if constexpr (version2) m &= ~(8u << Regs::Dcr::dbss.pos);
        }
        if constexpr (version_wide) {
            if (at == Regs::Tisel::reg.offset) m &= 0x0101'0101u;
            if (at == Regs::Af1::reg.offset) m &= ~(14u << Regs::Af1::etrsel.pos);
            if (at == Regs::Af2::reg.offset) m &= 0x0000'FFFFu;
        }
        if constexpr (version2) {
            if (at == Regs::Ecr::reg.offset) m &= ~((1u << Regs::Ecr::idir.pos) | (1u << Regs::Ecr::iblk.pos));
        }
        return m;
    }

    static void complain(uint8_t n, const char* how, const Register& r, uint32_t got, uint32_t expected) {
        say("TIM", static_cast<uint32_t>(n), " ", r.name, how, hex(got), ", expected ", hex(expected));
    }
    template <uint8_t n>
    static void registers_of() {
        using Timer = T<n>;
        say("TIM", static_cast<uint32_t>(n), ": ", static_cast<uint32_t>(Timer::counter_bits), " bits, ",
            static_cast<uint32_t>(Timer::channels), " channels");
        Timer::init();
        Word* const block = reinterpret_cast<Word*>(&Timer::regs());
        uint32_t wrong_reset = 0;
        uint32_t wrong_kept = 0;
        uint32_t extra = 0;
        for (const Register& r : Regs::registers) {
            const uint32_t at = r.offset;
            if (r.view != nullptr || at == Regs::Dmar::reg.offset || at == Regs::Egr::reg.offset || at == Regs::Sr::reg.offset) {
                continue;
            }
            for (uint8_t copy = 0; copy < r.repeat.count; ++copy) {
                const uint32_t offset = at + uint32_t{copy} * r.repeat.stride;
                uint32_t has = timer_v1_bits<Regs>(Timer::features, offset);
                const bool value = at == Regs::Arr::reg.offset || at == Regs::Ccr::reg.offset;
                if (value) {
                    has &= Timer::max_period;   // the dithering's four bits are the dithering letter's
                }
                if (has == 0u) {
                    continue;
                }
                Word& word = block[offset / 4u];
                Timer::reset();
                const uint32_t first = word;
                const uint32_t expected = (r.reset & has) | (at == Regs::Cr1::reg.offset ? cr1_beyond : 0u);
                if ((first & (value ? Timer::max_period : ~uint32_t{0})) != expected) {
                    if (wrong_reset++ == 0u) complain(n, " after a reset reads ", r, first, expected);
                }
                const uint32_t may = writable(r) & has;
                if (may == 0u) {
                    continue;
                }
                word = may;
                if (at == Regs::Bdtr::reg.offset) bdtr_settles();
                const uint32_t kept = word;
                if (kept != may) {
                    if (wrong_kept++ == 0u) complain(n, " keeps ", r, kept, may);
                }
                if constexpr (Desk::may_write_reserved) {
                    Timer::reset();
                    word = writable(r) & (value ? Timer::max_period : ~uint32_t{0});
                    if (at == Regs::Bdtr::reg.offset) bdtr_settles();
                    const uint32_t more = word & ~may & writable(r) & (value ? Timer::max_period : ~uint32_t{0});
                    if (more != 0u) {
                        ++extra;
                        say("TIM", static_cast<uint32_t>(n), " ", r.name, " has bits its row denies: ", hex(more));
                    }
                }
            }
        }
        Timer::reset();
        Timer::release();
        bench().equals("a timer's registers that differ after a reset", wrong_reset, 0u);
        bench().equals("  that do not keep what its row says they keep", wrong_kept, 0u);
        if (extra != 0u) {
            say("(reported, not judged)");
        }
    }
    static void registers() {
        const AtRest at_rest;
        [&]<size_t... i>(std::index_sequence<i...>) {
            (
                [&] {
                    constexpr uint8_t n = static_cast<uint8_t>(i + 1u);
                    if constexpr (n != Desk::ruler && Chip::features(n).present()) {
                        registers_of<n>();
                    }
                }(),
                ...);
        }(std::make_index_sequence<20>{});
    }

    // ---- b: the time base -----------------------------------------------------------------

    /// The ticks between two updates of the source set up as `c`.
    static uint32_t updates_apart(const TimConfig& c) {
        S::init();
        if (!S::configure(c) || !S::master(TimMasterMode::update) || !watch_trigger(Desk::source)) {
            return 0;
        }
        S::enable(true);
        return gap_or_zero();
    }
    static void time_base() {
        const AtRest at_rest;
        constexpr uint32_t p = ticks<Desk::source>(period);
        near("up, updates apart", updates_apart({.period = period - 1u}), p, grid);
        near("down", updates_apart({.period = period - 1u, .direction = TimDirection::down}), p, grid);
        near("with a prescaler of 4", updates_apart({.prescaler = 3, .period = period / 4u - 1u}), p, grid);
        near("with a prescaler of 5", updates_apart({.prescaler = 4, .period = period / 5u - 1u}), p, grid);
        // Up to ARR and down to 0, an update at each end (43.3.4).
        for (const TimAlignment a : {TimAlignment::center_down, TimAlignment::center_up, TimAlignment::center_both}) {
            near("centre-aligned, from end to end", updates_apart({.period = period, .alignment = a}), p, grid);
        }

        S::init();
        bench().verdict("a counter that runs down starts at its period",
                        S::configure({.period = 1234, .direction = TimDirection::down}) && S::count() == 1234u);
        bench().verdict("  a centre-aligned one from 0, whatever way it was asked",
                        S::configure({.period = 1234, .direction = TimDirection::down,
                                      .alignment = TimAlignment::center_both}) && S::count() == 0u);
        bench().verdict("one that runs up at 0", S::configure({.period = 1234}) && S::count() == 0u);
        S::set_count(1000);
        bench().equals("a stopped counter keeps the count written", S::count(), 1000u);
        bench().verdict("and is not enabled", !S::enabled());
        bench().verdict("the prescaler and the period read back",
                        S::configure({.prescaler = 77, .period = 4321}) && S::prescaler() == 77u && S::period() == 4321u);

        // Centre-aligned, the compare flag comes on the way CMS names:
        // counting up from 0 the compare is met once before the top.
        const auto flag_on_the_way_up = [](TimAlignment a) {
            (void)S::configure({.period = period, .alignment = a, .one_pulse = true});
            (void)S::output_channel(0, {.compare = period / 2u, .preload = false});
            S::clear_flags(S::all_flags);
            S::enable(true);   // one pulse: it stops at the first update, the top
            (void)wait([] { return !S::enabled(); }, long_wait);
            return S::flag(S::compare_flag(0));
        };
        bench().verdict("no compare flag going up with CMS 1", !flag_on_the_way_up(TimAlignment::center_down));
        bench().verdict("one with CMS 2", flag_on_the_way_up(TimAlignment::center_up));
        bench().verdict("one with CMS 3", flag_on_the_way_up(TimAlignment::center_both));
        const auto flag_on_the_way_down = [&](TimAlignment a) {
            (void)flag_on_the_way_up(a);
            S::clear_flags(S::all_flags);
            S::enable(true);
            (void)wait([] { return !S::enabled(); }, long_wait);
            return S::flag(S::compare_flag(0));
        };
        bench().verdict("one going down with CMS 1", flag_on_the_way_down(TimAlignment::center_down));
        bench().verdict("none with CMS 2", !flag_on_the_way_down(TimAlignment::center_up));
    }

    // ---- c: the shadows ---------------------------------------------------------------------

    /// The period changed just after an update: the interval under way, and
    /// the next.
    static void change_period(bool preload, uint32_t& under_way, uint32_t& after) {
        S::init();
        (void)S::configure({.period = period - 1u, .auto_reload_preload = preload});
        (void)S::master(TimMasterMode::update);
        (void)watch_trigger(Desk::source);
        S::enable(true);
        std::array<uint32_t, 4> at{};
        for (uint8_t i = 0; i < at.size(); ++i) {
            (void)wait([] { return M::flag(M::compare_flag(0)); }, long_wait);
            at[i] = M::compare(0);
            if (i == 1u) {
                (void)S::set_period(period + period / 2u - 1u);
            }
        }
        under_way = (at[2] - at[1]) & M::max_period;
        after = (at[3] - at[2]) & M::max_period;
    }
    static void shadows() {
        const AtRest at_rest;
        constexpr uint32_t p = ticks<Desk::source>(period);
        constexpr uint32_t longer = ticks<Desk::source>(period + period / 2u);
        uint32_t under_way = 0;
        uint32_t after = 0;
        change_period(true, under_way, after);
        near("a preloaded period leaves the one under way", under_way, p, grid);
        near("  and takes the next", after, longer, grid);
        change_period(false, under_way, after);
        near("one that is not takes the one under way", under_way, longer, grid);

        S::init();
        (void)S::configure({.period = 100});
        bench().verdict("configure() leaves no update flag", !S::flag(S::update_flag));
        S::update();
        bench().verdict("an update by software raises it", S::flag(S::update_flag));
        S::clear_flags(S::trigger_flag);
        bench().verdict("clearing another flag leaves it", S::flag(S::update_flag));
        S::clear_flags(S::update_flag);
        bench().verdict("clearing it takes it", !S::flag(S::update_flag));
        (void)S::configure({.period = 100, .update_on_overflow_only = true});
        S::update();
        bench().verdict("URS: none by software", !S::flag(S::update_flag));
        S::enable(true);
        bench().verdict("  one by an overflow", wait([] { return S::flag(S::update_flag); }, long_wait));
        (void)S::configure({.period = 100, .update_disable = true});
        S::enable(true);
        pause(us(50));
        S::update();
        bench().verdict("UDIS: none at all", !S::flag(S::update_flag));
        // The prescaler asked for in the same call is in force all the same:
        // beside a counter with none, started after it, a hundredth.
        M::init();
        (void)M::configure({.period = M::max_period});
        (void)S::configure({.prescaler = 99, .period = 0xFFFF, .update_disable = true});
        S::enable(true);
        M::enable(true);
        (void)wait([] { return M::count() > 20'000u; }, long_wait);
        const uint32_t slow = S::count();
        M::enable(false);
        bench().verdict("  and the prescaler it came with counts", slow != 0u && slow < 20'000u / 4u);
        S::enable(false);

        // The compare's shadow: PWM mode 1 is active while the count is below
        // the compare value, and a period of 960'000 clocks is not over
        // before the levels are read.
        drive<Desk::source_wave>();
        listen<Desk::meter_1>();
        S::init();
        (void)S::configure({.prescaler = 15, .period = 59'999});
        (void)S::output_channel(wave, {.mode = TimOutputMode::pwm1, .compare = 0});
        S::update();
        S::enable(true);
        (void)S::set_compare(wave, 50'000);
        bench().verdict("a preloaded compare waits", !level<Desk::meter_1>());
        S::update();
        bench().verdict("  for the update", level<Desk::meter_1>());
        (void)S::output_channel(wave, {.mode = TimOutputMode::pwm1, .compare = 0, .preload = false});
        (void)S::set_compare(wave, 50'000);
        const bool high = level<Desk::meter_1>();
        (void)S::set_compare(wave, 0);
        bench().verdict("one that is not acts at once", high && !level<Desk::meter_1>());

        if constexpr (version_wide && M::counter_bits == 16u) {
            M::init();
            (void)M::configure({.period = 100, .uif_remap = true});
            const bool before = M::count_update_flag();
            M::update();
            M::set_count(42);
            bench().verdict("the count carries the update flag", !before && M::count_update_flag() && M::count() == 42u);
            M::clear_flags(M::update_flag);
            bench().verdict("  until it is cleared", !M::count_update_flag());
        }
    }

    // ---- d: PWM ---------------------------------------------------------------------------------

    static void pwm() {
        const AtRest at_rest;
        using Out = TimPwm<S, wave, period - 1u>;
        using Meter = TimPeriodMeter<M>;
        constexpr uint32_t p = ticks<Desk::source>(period);
        S::init();
        drive<Desk::source_wave>();
        listen<Desk::meter_1>();
        bench().verdict("the output and the meter set up", Out::setup() && watch_wire<M>(0));
        for (const uint16_t duty : {uint16_t{period / 2u}, uint16_t{period / 8u}, uint16_t{period - period / 8u}}) {
            Out::duty(duty);
            uint32_t skipped = 0;
            (void)gap<M>(0, skipped);
            judge_wave<M>("a PWM's period", 0, p, ticks<Desk::source>(duty));
        }
        Out::duty(0);
        pause(us(300));
        bench().verdict("a duty of 0 is low", !level<Desk::meter_1>());
        Out::duty(0xFFFF);
        bench().equals("a duty past the period is the period", Out::duty(), Out::max);

        bench().verdict("active low", Out::setup(0, TimOutputMode::pwm1, true) && watch_wire<M>(0));
        Out::duty(period / 4u);
        uint32_t skipped = 0;
        (void)gap<M>(0, skipped);
        judge_wave<M>("  its period", 0, p, p - ticks<Desk::source>(period / 4u));

        // The PWM input mode: the counter reset by the edge it captures at.
        // The reset passes the slave controller, up to three clocks behind
        // the capture, and the count reads that much short.
        (void)Out::setup();
        Out::duty(period / 4u);
        M::init();
        bench().verdict("the period meter set up", Meter::setup());
        for (uint8_t turn = 0; turn < 3u; ++turn) {   // the first capture is no period
            M::clear_flags(Meter::period_flag | Meter::width_flag);
            (void)wait([] { return M::flag(Meter::width_flag) && M::flag(Meter::period_flag); }, long_wait);
        }
        bench().within("the period it reads", Meter::period_ticks(), p - 3u - grid, p + grid, "ticks");
        bench().within("the width", Meter::width_ticks(), p / 4u - 3u - skew, p / 4u + skew, "ticks");
    }

    // ---- e: captures ------------------------------------------------------------------------------

    static void captures() {
        const AtRest at_rest;
        constexpr uint32_t p = ticks<Desk::source>(period);
        using Out = TimPwm<S, wave, period - 1u>;
        S::init();
        drive<Desk::source_wave>();
        listen<Desk::meter_1>();
        (void)Out::setup();
        Out::duty(period / 4u);

        const auto read = [](TimCapturePolarity polarity, TimCapturePrescaler divider) {
            using Meter = TimIntervalMeter<M, 0>;
            M::init();
            (void)Meter::setup(0, 0, polarity, divider);
            uint32_t got = 0;
            for (uint8_t i = 0; i < 4u; ++i) {
                (void)wait([] { return M::flag(Meter::capture_flag); }, long_wait);
                got = Meter::interval().value_or(0);
            }
            return got;
        };
        near("rises apart", read(TimCapturePolarity::rising, TimCapturePrescaler::every), p, grid);
        near("falls apart", read(TimCapturePolarity::falling, TimCapturePrescaler::every), p, grid);
        near("two rises", read(TimCapturePolarity::rising, TimCapturePrescaler::every2), 2u * p, grid);
        near("four", read(TimCapturePolarity::rising, TimCapturePrescaler::every4), 4u * p, grid);
        if constexpr (M::features.one_edge_captures) {
            M::init();
            bench().verdict("both edges are refused, the channel left as it was",
                            !M::capture_channel(0, {.polarity = TimCapturePolarity::both}) && M::regs().CCMR1 == 0u &&
                                M::regs().CCER == 0u);
        } else {
            const uint32_t either = read(TimCapturePolarity::both, TimCapturePrescaler::every);
            bench().verdict("both edges: the high time or the low one",
                            (either + skew >= p / 4u && either <= p / 4u + skew) ||
                                (either + skew >= p - p / 4u && either <= p - p / 4u + skew));
        }

        // Overcapture: two edges with no reading between them.
        (void)watch_wire<M>(0);
        M::clear_flags(M::all_flags);
        (void)wait([] { return M::flag(M::compare_flag(0)); }, long_wait);
        bench().verdict("one capture is not two", !M::flag(M::overcapture_flag(0)));
        bench().verdict("a second one unread is told",
                        wait([] { return M::flag(M::overcapture_flag(0)); }, long_wait));
        (void)M::compare(0);
        bench().verdict("reading a capture clears its flag alone",
                        !M::flag(M::compare_flag(0)) && M::flag(M::overcapture_flag(0)));
        M::clear_flags(M::overcapture_flag(0));
        bench().verdict("  the other is cleared by hand", !M::flag(M::overcapture_flag(0)));

        // The filter: 8 samples a 32nd of the clock apart are 256 clocks
        // (43.6.8's IC1F); 128 clocks high never pass, 512 always do.
        const auto passes = [](uint8_t filter, uint16_t high) {
            Out::duty(high);
            pause(us(300));
            (void)watch_wire<M>(0, filter);
            M::clear_flags(M::all_flags);
            pause(us(600));
            return M::flag(M::compare_flag(0));
        };
        constexpr uint16_t brief = static_cast<uint16_t>(128ull * Desk::timer_hz(Desk::source) / Desk::timer_hz(Desk::meter));
        bench().verdict("a brief pulse passes without a filter", passes(0, brief));
        bench().verdict("  and not the longest", !passes(15, brief));
        bench().verdict("a long one passes it", passes(15, brief * 4u));
        judge_wave<M>("  delayed alike at both edges, its period", 0, p, ticks<Desk::source>(brief * 4u), 32u + skew);

        M::init();
        (void)M::configure({.period = 1000});
        (void)M::capture_channel(2, {});
        M::set_count(321);
        (void)M::capture_compare_event(2);
        bench().equals("a capture by software takes the count", M::compare(2), 321u);
    }

    // ---- f: one pulse --------------------------------------------------------------------------------

    static void one_pulse() {
        const AtRest at_rest;
        using Shot = TimOnePulse<S, wave>;
        drive<Desk::source_wave>();
        listen<Desk::meter_1>();
        S::init();
        // PWM mode 2 is active from the compare value on (43.6.8): with 0 there
        // the output would be active at rest, before the pulse and after it.
        bench().verdict("a pulse with no delay is refused", !Shot::setup(0, 0, 100));
        bench().verdict("set up, a width of 0 refused", !Shot::setup(0, 100, 0) && Shot::setup(0, 2000, 3000));
        // The meter starts the pulse: its enable is the trigger output, and
        // so its count is the time since the trigger.
        (void)watch_wire<M>(0);
        M::enable(false);
        M::set_count(0);
        M::clear_flags(M::all_flags);
        (void)M::master(TimMasterMode::enable);
        bench().verdict("armed on the meter's start", Shot::arm(Desk::link(Desk::source, Desk::meter)));
        pause(us(50));
        bench().verdict("  it waits", !Shot::busy());
        M::enable(true);
        const bool came = wait([] { return M::flag(M::compare_flag(1)); }, long_wait);
        const uint32_t rise = M::compare(0);
        const uint32_t fall = M::compare(1);
        bench().verdict("the pulse came", came);
        // The trigger's path and the input's, two to six clocks each.
        bench().within("its delay", rise, ticks<Desk::source>(2000), ticks<Desk::source>(2000) + 12u + skew, "ticks");
        near("its width", (fall - rise) & M::max_period, ticks<Desk::source>(3000), skew);
        bench().verdict("and the counter stopped", !Shot::busy());

        (void)S::slave({});
        M::enable(true);
        // Sixteen clocks a count, so that one count too many is no skew.
        (void)Shot::setup(15, 100, 200);
        // The setup switches the channel off for a moment, and a wire with a
        // pull-up rises and falls then: an edge of no pulse, dropped here.
        pause(us(2));
        M::clear_flags(M::all_flags);
        Shot::fire();
        bench().verdict("fired by hand", wait([] { return M::flag(M::compare_flag(1)); }, long_wait));
        near("  its width, 200 counts", (M::compare(1) - M::compare(0)) & M::max_period,
             ticks<Desk::source>(200u * 16u), skew);
        pause(us(300));
        bench().verdict("  once", !M::flag(M::compare_flag(0)) && !Shot::busy());

        if constexpr (version_wide) {
            // The retriggerable pulse (43.3.23): active from the trigger to
            // the next update, the compare value 0.
            M::enable(false);
            S::init();
            (void)S::configure({.period = 2999, .one_pulse = true});
            (void)S::output_channel(wave, {.mode = TimOutputMode::retriggerable_opm2, .compare = 0, .preload = false});
            (void)S::main_output(true);
            (void)S::slave({.mode = TimSlaveMode::combined_reset_trigger,
                            .trigger = Desk::link(Desk::source, Desk::meter)});
            M::clear_flags(M::all_flags);
            M::set_count(0);
            S::set_count(1000);   // the trigger sets it back to 0, or the pulse is short
            M::enable(true);
            bench().verdict("retriggerable", wait([] { return M::flag(M::compare_flag(1)); }, long_wait));
            near("  its width", (M::compare(1) - M::compare(0)) & M::max_period, ticks<Desk::source>(3000), skew);
        }
    }

    // ---- g: repetition ----------------------------------------------------------------------------------

    static void repetition() {
        const AtRest at_rest;
        constexpr uint32_t p = ticks<Desk::advanced>(period / 4u);
        R::init();
        bench().verdict("four periods an update",
                        R::configure({.period = period / 4u - 1u, .repetition = 3}) &&
                            R::master(TimMasterMode::update) && watch_trigger(Desk::advanced));
        R::enable(true);
        near("updates apart", gap_or_zero(), 4u * p, grid);
        bench().verdict("six", R::set_repetition(5) && R::repetition() == 5u);
        uint32_t skipped = 0;
        (void)gap<M>(0, skipped);
        near("updates apart", gap_or_zero(), 6u * p, grid);
        bench().verdict("a count past the register is refused",
                        R::repetition_bits == 16u || !R::set_repetition(static_cast<uint16_t>(1u << R::repetition_bits)));

        // Centre-aligned, both ends of the count are repetitions. An odd
        // number written before the start puts the update at the bottom
        // (43.3.5); a pulse stops the counter where its update is.
        const auto both_ends = [](uint16_t repetition) {
            (void)R::configure({.period = period / 4u, .alignment = TimAlignment::center_both, .repetition = repetition});
            R::enable(true);
            uint32_t first = 0;
            (void)gap<M>(0, first);
            return gap_or_zero();
        };
        near("centre-aligned, every second end", both_ends(1), 2u * p, grid);
        near("  every third", both_ends(2), 3u * p, grid);
        (void)R::configure({.period = period / 4u, .alignment = TimAlignment::center_both, .one_pulse = true,
                            .repetition = 1});
        R::enable(true);
        const bool stopped = wait([] { return !R::enabled(); }, long_wait);
        bench().verdict("  and the second is the bottom", stopped && R::count() <= grid);
    }

    // ---- h: the slave controller --------------------------------------------------------------------------

    static void slaves() {
        const AtRest at_rest;
        constexpr TimTrigger from_source = Desk::link(Desk::meter, Desk::source);
        // External clock mode 1: a count for each of the source's updates.
        // The source stops by itself at its last, so the count is exact.
        using Counter = TimEventCounter<M>;
        S::init();
        M::init();
        (void)S::configure({.period = 499, .one_pulse = true});
        (void)S::master(TimMasterMode::update);
        bench().verdict("counting another's updates", Counter::setup(from_source));
        for (uint8_t i = 0; i < 10u; ++i) {
            S::enable(true);
            (void)wait([] { return !S::enabled(); }, long_wait);
        }
        pause(us(2));
        bench().equals("ten updates counted", Counter::count(), 10u);
        Counter::restart();
        bench().equals("and from 0 again", Counter::count(), 0u);

        // Gated: the meter's own clock while the source's trigger is high.
        using Gate = TimGatedCounter<M>;
        S::init();
        M::init();
        (void)S::configure({.period = 5999, .one_pulse = true});
        (void)S::output_channel(0, {.mode = TimOutputMode::pwm1, .compare = 2500, .preload = false});
        (void)S::master(TimMasterMode::enable);
        bench().verdict("gated by another's enable", Gate::setup(from_source));
        S::enable(true);
        (void)wait([] { return !S::enabled(); }, long_wait);
        pause(us(2));
        near("the count of its whole run", Gate::count(), ticks<Desk::source>(6000), skew);
        bench().verdict("  both edges told", M::flag(M::trigger_flag));
        // The reference of a PWM is high before the counter starts: the gate
        // opens with the compare mode, so the count begins with a restart.
        S::set_count(4000);
        (void)S::master(TimMasterMode::oc1ref);
        pause(us(2));
        Gate::restart();
        S::set_count(0);
        S::enable(true);
        (void)wait([] { return S::count() > 3000u || !S::enabled(); }, long_wait);
        const uint32_t high = Gate::count();
        pause(us(2));
        bench().verdict("shut, it stands", Gate::count() == high);
        bench().at_least("the reference's high time and its wait at 0", high, ticks<Desk::source>(2500) - skew, "ticks");

        // Reset mode: the source's update sets the meter back to 0, so it
        // never gets past the source's period.
        S::init();
        M::init();
        (void)S::configure({.period = 2999});
        (void)S::master(TimMasterMode::update);
        (void)M::configure({.period = M::max_period, .update_on_overflow_only = true});
        bench().verdict("reset by another's update", M::slave({.mode = TimSlaveMode::reset, .trigger = from_source}));
        M::enable(true);
        S::enable(true);
        (void)wait([] { return M::flag(M::trigger_flag); }, long_wait);
        uint32_t most = 0;
        for (uint8_t i = 0; i < 100u; ++i) {
            const uint32_t c = M::count();
            most = c > most ? c : most;
        }
        bench().at_most("the most it counts", most, ticks<Desk::source>(3000) + grid, "ticks");
        bench().verdict("  with no update flag under URS", !M::flag(M::update_flag));
        S::enable(false);
        pause(us(2));
        const uint32_t past = M::count();
        pause(us(100));
        bench().at_least("and it runs on when the source stops", M::count(), past + 1u);

        // Trigger mode: started, not stopped.
        M::init();
        (void)M::configure({.period = M::max_period});
        (void)S::master(TimMasterMode::enable);
        bench().verdict("started by another's start", M::slave({.mode = TimSlaveMode::trigger, .trigger = from_source}) &&
                                                          !M::enabled());
        S::enable(true);
        bench().verdict("  it runs", wait([] { return M::enabled(); }, long_wait));
        S::enable(false);
        pause(us(2));
        bench().verdict("  and goes on", M::enabled());
        bench().verdict("the mode and the trigger read back",
                        M::slave_mode() == TimSlaveMode::trigger && M::slave_trigger() == from_source);
        M::init();
        M::clear_flags(M::all_flags);
        bench().verdict("a trigger by software", M::trigger_event() && M::flag(M::trigger_flag));

        if constexpr (version2) {
            // Gated and reset: it counts while the trigger is high, and
            // "stops and is reset as soon as the trigger becomes low"
            // (43.6.3), so nothing is left to read once the gate is shut.
            S::init();
            M::init();
            (void)S::configure({.period = 50'000, .one_pulse = true});
            (void)S::master(TimMasterMode::enable);
            (void)M::configure({.period = M::max_period});
            bench().verdict("gated with a reset",
                            M::slave({.mode = TimSlaveMode::combined_gated_reset, .trigger = from_source}));
            M::enable(true);
            for (uint8_t i = 0; i < 2u; ++i) {
                S::enable(true);
                pause(us(20));
                const uint32_t open = M::count();
                const bool during = S::enabled();
                (void)wait([] { return !S::enabled(); }, long_wait);
                pause(us(2));
                bench().verdict("  open, it counts", during && open != 0u);
                bench().equals("  shut, it is back at 0", M::count(), 0u);
            }
        }
    }

    // ---- i: ETR ---------------------------------------------------------------------------------------------

    /// The source's channel on a wire, a level the program sets. The source
    /// has its period; it runs from here on.
    template <uint8_t ch, PinSel sel>
    static void hold_wire() {
        drive<sel>();
        (void)S::output_channel(ch, {.mode = TimOutputMode::force_inactive});
        (void)S::main_output(true);
        S::enable(true);
    }
    static void wire(uint8_t ch, bool high) {
        (void)S::output_mode(ch, high ? TimOutputMode::force_active : TimOutputMode::force_inactive);
        pause(us(2));   // the wire, and the input's few clocks
    }
    static void pulses(uint8_t ch, uint32_t count) {
        for (uint32_t i = 0; i < count; ++i) {
            wire(ch, true);
            wire(ch, false);
        }
    }

    static void external_trigger() {
        const AtRest at_rest;
        S::init();
        E::init();
        (void)S::configure({.period = 1000});
        listen<Desk::counter_etr>();
        hold_wire<gate, Desk::source_gate>();
        const auto count = [](const TimEtrConfig& etr, uint32_t n) {
            E::init();
            (void)E::configure({.period = E::max_period});
            (void)E::external_trigger(etr);
            E::enable(true);
            pause(us(2));
            pulses(gate, n);
            return E::count();
        };
        bench().equals("clock mode 2, pulses counted", count({.clock_mode2 = true}, 10), 10u);
        bench().verdict("  as the driver says", E::external_clock_mode2());
        bench().equals("divided by 2", count({.prescaler = 1, .clock_mode2 = true}, 10), 5u);
        bench().equals("divided by 4", count({.prescaler = 2, .clock_mode2 = true}, 12), 3u);
        bench().equals("divided by 8", count({.prescaler = 3, .clock_mode2 = true}, 16), 2u);
        bench().equals("filtered", count({.filter = 3, .clock_mode2 = true}, 7), 7u);

        E::init();
        (void)E::configure({.period = E::max_period});
        (void)E::external_trigger({.inverted = true, .clock_mode2 = true});
        E::enable(true);
        pause(us(2));
        E::set_count(0);
        wire(gate, true);
        const uint32_t at_rise = E::count();
        wire(gate, false);
        bench().verdict("inverted, it counts the fall", at_rise == 0u && E::count() == 1u);

        E::init();
        (void)E::configure({.period = E::max_period});
        bench().verdict("clock mode 1 on it",
                        E::slave({.mode = TimSlaveMode::external_clock1, .trigger = TimTrigger::etr}));
        E::enable(true);
        pulses(gate, 6);
        bench().equals("  pulses counted", E::count(), 6u);

        if constexpr (E::features.ocref_clear) {
            // A reference that is always active gates another timer's count
            // until ETR clears it; the next update gives it back. The
            // counter's own would come after 800'000 clocks.
            using Watcher = T<Desk::watcher>;
            E::init();
            Watcher::init();
            (void)E::configure({.prescaler = 15, .period = 49'999});
            (void)E::output_channel(2, {.mode = TimOutputMode::pwm1, .compare = 60'000, .clear_on_ocref_clr = true});
            E::update();
            E::enable(true);
            (void)E::ocref_clear_from_etr(true);
            (void)E::master(TimMasterMode::oc3ref);
            bench().verdict("a watcher on the reference",
                            TimGatedCounter<Watcher>::setup(Desk::link(Desk::watcher, Desk::counter)));
            const auto runs = [] {
                const uint32_t was = Watcher::count();
                pause(us(5));
                return Watcher::count() != was;
            };
            const bool before = runs();
            wire(gate, true);
            const bool cleared = !runs();
            wire(gate, false);
            const bool stays = !runs();
            E::update();
            bench().verdict("OCREF_CLR clears an output to the next update", before && cleared && stays && runs());
            Watcher::init();
            Watcher::release();
        }
    }

    // ---- j: the encoder -----------------------------------------------------------------------------------------

    static void tracks(bool a, bool b) {
        wire(wave, a);
        wire(wave2, b);
    }
    /// `turns` whole cycles of the two tracks, A leading or B.
    static void turn(bool a_leads, uint8_t turns) {
        const uint8_t first = a_leads ? wave : wave2;
        const uint8_t second = first ^ 1u;
        for (uint8_t i = 0; i < turns; ++i) {
            wire(first, true);
            wire(second, true);
            wire(first, false);
            wire(second, false);
        }
    }
    static int32_t moved() {
        const uint32_t c = E::count();
        const int64_t d = int64_t{c} - 1000;
        return static_cast<int32_t>(d);
    }
    static bool encoder_up(const TimEncoderConfig& c) {
        E::init();
        const bool ok = TimEncoder<E>::setup(c);
        pause(us(2));
        TimEncoder<E>::set_count(1000);
        return ok;
    }
    static void encoder() {
        const AtRest at_rest;
        S::init();
        (void)S::configure({.period = 1000});
        listen<Desk::counter_1>();
        listen<Desk::counter_2>();
        hold_wire<wave, Desk::source_wave>();
        hold_wire<wave2, Desk::source_wave2>();
        tracks(false, false);

        struct Quadrature {
            const char* name;
            TimSlaveMode mode;
            int32_t each;
        };
        static constexpr Quadrature modes[] = {{"on both edges of A: five turns", TimSlaveMode::encoder1, 2},
                                               {"on both edges of B: five turns", TimSlaveMode::encoder2, 2},
                                               {"on all four edges: five turns", TimSlaveMode::encoder3, 4},
                                               {"once a turn, on A: five turns", TimSlaveMode::quadrature_x1_ti1, 1},
                                               {"once a turn, on B: five turns", TimSlaveMode::quadrature_x1_ti2, 1}};
        for (const Quadrature& q : modes) {
            if (!version2 && static_cast<uint8_t>(q.mode) > 3u) {
                continue;
            }
            bool ok = encoder_up({.mode = q.mode});
            turn(true, 5);
            const int32_t forward = moved();
            ok = ok && !TimEncoder<E>::reversing();
            turn(false, 5);
            bench().equals(q.name, forward, 5 * q.each, "counts");
            bench().verdict("  and back, each way told", ok && moved() == 0 && TimEncoder<E>::reversing());
        }
        // The direction is worked out at each edge of either track, those
        // that are not counted too (43.3.25).
        (void)encoder_up({.mode = TimSlaveMode::encoder1});
        turn(true, 1);
        const bool onward = !TimEncoder<E>::reversing();
        wire(wave2, true);
        bench().verdict("an edge not counted turns the direction",
                        onward && TimEncoder<E>::reversing() && moved() == 2);
        wire(wave2, false);
        (void)encoder_up({.invert_a = true});
        turn(true, 5);
        bench().equals("one track inverted counts the other way", moved(), -20, "counts");
        (void)encoder_up({.invert_b = true});
        turn(true, 5);
        bench().equals("  and so does the other", moved(), -20, "counts");
        (void)encoder_up({.filter = 3});
        turn(true, 5);
        bench().equals("filtered", moved(), 20, "counts");

        E::init();
        (void)TimEncoder<E>::setup({}, 99);
        pause(us(2));
        E::set_count(0);
        turn(false, 1);
        bench().equals("below 0 it goes on from the period", E::count(), 96u);
        turn(true, 1);
        bench().equals("  and back", E::count(), 0u);

        if constexpr (version2) {
            // B a clock, A the direction.
            const auto clocked = [](TimSlaveMode m, bool a) {
                tracks(a, false);
                (void)encoder_up({.mode = m});
                for (uint8_t i = 0; i < 6u; ++i) {
                    wire(wave2, true);
                    wire(wave2, false);
                }
                return moved();
            };
            bench().equals("clock and direction, both edges, up", clocked(TimSlaveMode::clock_direction_x2, true), 12);
            bench().equals("  down", clocked(TimSlaveMode::clock_direction_x2, false), -12);
            bench().equals("one edge, up", clocked(TimSlaveMode::clock_direction_x1, true), 6);
            bench().equals("  down", clocked(TimSlaveMode::clock_direction_x1, false), -6);
            // A clock for each direction, the other line high.
            const auto directional = [](TimSlaveMode m, uint8_t moving) {
                tracks(true, true);
                (void)encoder_up({.mode = m});
                for (uint8_t i = 0; i < 6u; ++i) {
                    wire(moving, false);
                    wire(moving, true);
                }
                return moved();
            };
            bench().equals("a clock each, both edges, up", directional(TimSlaveMode::directional_clock_x2, wave2), 12);
            bench().equals("  down", directional(TimSlaveMode::directional_clock_x2, wave), -12);
            bench().equals("one edge, up", directional(TimSlaveMode::directional_clock_x1, wave2), 6);
            bench().equals("  down", directional(TimSlaveMode::directional_clock_x1, wave), -6);
            tracks(false, false);
            (void)encoder_up({});
            turn(true, 1);
            E::clear_flags(E::all_flags);
            turn(true, 1);
            const bool same = !E::flag(E::direction_flag);
            turn(false, 1);
            bench().verdict("a change of direction is flagged, and only that",
                            same && E::flag(E::direction_flag) && !E::flag(E::transition_error_flag));
        }

        // At speed: each track toggles once a period of the source, half a
        // period from the other, so the encoder counts two a period.
        (void)encoder_up({});
        (void)S::configure({.period = 399});
        (void)S::output_channel(wave, {.mode = TimOutputMode::toggle, .compare = 10});
        (void)S::output_channel(wave2, {.mode = TimOutputMode::toggle, .compare = 210});
        S::update();
        R::init();
        (void)TimEventCounter<R>::setup(Desk::link(Desk::advanced, Desk::source));
        (void)S::master(TimMasterMode::update);
        pause(us(2));
        E::set_count(0);
        R::set_count(0);
        S::enable(true);
        pause(us(200));
        S::enable(false);
        pause(us(2));
        const uint32_t turns = R::count();
        bench().at_least("made by the source's channels, its periods", turns, 10u);
        bench().within("  and the edges, two a period", E::count(), 2u * turns, 2u * turns + 2u, "counts");
        bench().verdict("  one way all along", !TimEncoder<E>::reversing());
    }

    // ---- k: the index ---------------------------------------------------------------------------------------------

    static void index() {
        if constexpr (!version2) {
            bench().skip("this version has no index");
        } else {
            const AtRest at_rest;
            S::init();
            (void)S::configure({.period = 1000});
            listen<Desk::counter_1>();
            listen<Desk::counter_2>();
            listen<Desk::counter_etr>();
            hold_wire<wave, Desk::source_wave>();
            hold_wire<wave2, Desk::source_wave2>();
            hold_wire<gate, Desk::source_gate>();
            const auto up = [](const TimIndexConfig& c) {
                E::init();
                const bool ok = TimEncoder<E>::setup({}, 999) && TimEncoder<E>::index(c);
                pause(us(2));
                E::set_count(500);
                E::clear_flags(E::all_flags);
                return ok;
            };
            // The index line high over one turn: the counter is set back
            // where the two tracks are both low.
            const auto turn_with_index = [](bool forward) {
                turn(forward, 1);
                wire(gate, true);
                turn(forward, 1);
                wire(gate, false);
            };
            // One turn whose last step has the index: the line rises in the
            // state before the one IPOS names, both tracks low, and falls
            // after the step into it.
            const auto turn_into_index = [] {
                wire(wave, true);
                wire(wave2, true);
                wire(wave, false);
                wire(gate, true);
                wire(wave2, false);
                const uint32_t count = E::count();
                wire(gate, false);
                return count;
            };
            bench().verdict("set up", up({}));
            turn(true, 1);
            bench().verdict("no index, no reset", E::count() == 504u && !E::flag(E::index_flag));
            // An index that comes and goes while the encoder stands still:
            // "counter set to 0 when encoder state is 11", "set to TIMx_ARR
            // when exiting" it (43.3.25, of IPOS 11; here it is 00).
            wire(gate, true);
            bench().verdict("an index at rest in its state, counted up to, resets at once",
                            E::count() == 0u && E::flag(E::index_flag));
            wire(gate, false);
            (void)up({});
            wire(wave, true);
            wire(gate, true);
            wire(gate, false);
            bench().verdict("  in another state it is nothing", E::count() == 501u && !E::flag(E::index_flag));
            wire(wave, false);
            (void)up({});
            turn(false, 1);
            wire(gate, true);
            wire(gate, false);
            const bool kept = E::count() == 496u && !E::flag(E::index_flag);
            wire(wave2, true);
            bench().verdict("  in its state, counted down to, it waits for the step out",
                            kept && E::count() == 999u && E::flag(E::index_flag));
            wire(wave2, false);

            (void)up({});
            const uint32_t reset_to = turn_into_index();
            bench().verdict("an index resets the counter", reset_to == 0u && E::flag(E::index_flag));
            turn(true, 1);
            bench().equals("  which goes on from there", E::count(), 4u);

            (void)up({.direction = TimIndexDirection::up});
            turn_with_index(false);
            bench().verdict("for one direction, not the other", !E::flag(E::index_flag) && E::count() == 492u);
            turn_with_index(true);
            bench().verdict("  but its own", E::flag(E::index_flag) && E::count() < 8u);

            // Counting down, the state is where the counter is set as it
            // LEAVES it, and to the period: the same mechanical position.
            (void)up({.direction = TimIndexDirection::down});
            wire(wave2, true);
            wire(wave, true);
            wire(wave2, false);
            wire(gate, true);
            wire(wave, false);
            const bool entered = E::count() == 496u && !E::flag(E::index_flag);
            wire(wave2, true);
            bench().verdict("counting down, set to the period as the state is left",
                            entered && E::count() == 999u && E::flag(E::index_flag));
            wire(gate, false);
            wire(wave2, false);

            (void)up({.position = 3});
            wire(gate, true);
            const bool early = E::flag(E::index_flag);
            wire(wave, true);
            wire(wave2, true);
            bench().verdict("at the state asked", !early && E::flag(E::index_flag) && E::count() == 0u);
            wire(wave, false);
            wire(wave2, false);
            wire(gate, false);

            (void)up({.first_only = true});
            const bool first = turn_into_index() == 0u;
            bench().verdict("the first alone", first && turn_into_index() == 4u);
            bench().verdict("  and the first again, asked again",
                            TimEncoder<E>::index({.first_only = true}) && turn_into_index() == 0u &&
                                turn_into_index() == 4u);
        }
    }

    // ---- l: dead time ------------------------------------------------------------------------------------------------

    static void dead_time() {
        const AtRest at_rest;
        constexpr uint16_t duty = period / 2u - 500u;
        using Pair = TimPairPwm<P, 0, period - 1u>;
        drive<Desk::pair_out>();
        drive<Desk::pair_out_n>();
        listen<Desk::meter_2>();
        listen<Desk::source_1>();

        // Each output's high time by a timer of its own: the reference's less
        // the dead time of the edge that raises it (43.3.17).
        const auto judge = [](uint32_t rising, uint32_t falling) {
            Pair::duty(duty);
            (void)watch_wire<M>(1);
            (void)watch_wire<S>(0);
            uint32_t skipped = 0;
            (void)gap<M>(1, skipped);
            (void)gap<M>(1, skipped);
            judge_wave<M>("OC1, its period", 1, ticks<Desk::pair>(period), ticks<Desk::pair>(duty - rising));
            judge_wave<S>("OC1N, its period", 0, ticks<Desk::pair, Desk::source>(period),
                          ticks<Desk::pair, Desk::source>(period - duty - falling));
        };
        for (const uint8_t code : {0x00, 0x14, 0x7F, 0x85, 0xC3, 0xE4}) {
            P::init();
            const bool ok = Pair::setup(0, code);
            say("dead time code ", static_cast<uint32_t>(code), ", ", static_cast<uint32_t>(tim_dead_time_ticks(code)),
                " ticks");
            bench().verdict("set up", ok && Pair::dead_time_ticks() == tim_dead_time_ticks(code));
            judge(tim_dead_time_ticks(code), tim_dead_time_ticks(code));
        }
        P::init();
        say("in quarters of the clock");
        bench().verdict("set up", Pair::setup(0, 100, TimClockDivision::div4));
        judge(400, 400);
        if constexpr (P::has_dtr2) {
            P::init();
            say("one for each edge: 60 ticks and 300");
            bench().verdict("set up", Pair::setup(0, tim_dead_time_code(60), tim_dead_time_code(300)));
            judge(tim_dead_time_ticks(tim_dead_time_code(60)), tim_dead_time_ticks(tim_dead_time_code(300)));
        }
        P::init();
        bench().verdict("a dead time past its eight bits is refused, nothing written",
                        !Pair::setup(0, 0x100) && !Pair::setup(0, 300, TimClockDivision::div4) &&
                            !Pair::setup(0, 0, 0x100) && P::period() == P::max_period && P::dead_time_code() == 0u);
        bench().verdict("  the last of them is taken", Pair::setup(0, 0xFF) && Pair::dead_time_ticks() == 1008u);
        P::init();
        (void)Pair::setup(0, 100);
        (void)P::output_channel(0, {.mode = TimOutputMode::pwm1, .compare = duty, .complementary_active_low = true,
                                    .complementary_enable = true});
        (void)watch_wire<S>(0);
        uint32_t skipped = 0;
        (void)gap<S>(0, skipped);
        judge_wave<S>("OC1N active low, its period", 0, ticks<Desk::pair, Desk::source>(period),
                      ticks<Desk::pair, Desk::source>(period - (period - duty - 100u)));
        bench().verdict("either output switched alone",
                        P::complementary_enable(0, false) && !P::complementary_enabled(0) && P::channel_enabled(0));
    }

    // ---- m: break ------------------------------------------------------------------------------------------------------

    using BreakLine = typename Chip::template Pad<Desk::break_drive>;

    static void breaks() {
        const AtRest at_rest;
        BreakLine::output(false);
        listen<Desk::pair_break>();
        drive<Desk::pair_out>();
        listen<Desk::meter_2>();
        const auto up = [](TimBreakDeadTime c, bool idle_high) {
            P::init();
            (void)P::configure({.period = 999});
            (void)P::output_channel(0, {.mode = TimOutputMode::force_active, .preload = false, .idle_high = idle_high});
            c.break_enable = true;
            c.off_state_idle = true;
            const bool ok = P::break_dead_time(c);
            P::enable(true);
            pause(us(2));
            return ok;
        };
        bench().verdict("set up", up({.break_active_high = true}, false));
        bench().verdict("the output is on", P::main_output() && level<Desk::meter_2>() && !P::flag(P::break_flag));
        BreakLine::set();
        bench().verdict("a break takes it off", !level<Desk::meter_2>() && !P::main_output() && P::flag(P::break_flag));
        P::clear_flags(P::break_flag);
        bench().verdict("  its flag stands while the input does", P::flag(P::break_flag));
        BreakLine::clear();
        pause(us(2));
        P::clear_flags(P::break_flag);
        bench().verdict("  and is cleared after", !P::flag(P::break_flag));
        pause(us(100));
        bench().verdict("the output stays off", !P::main_output() && !level<Desk::meter_2>());
        bench().verdict("  until it is asked for", P::main_output(true) && level<Desk::meter_2>());

        (void)up({.break_active_high = true}, true);
        (void)P::output_mode(0, TimOutputMode::force_inactive);
        const bool low = !level<Desk::meter_2>();
        const bool broken = P::break_event();
        bdtr_settles();
        bench().verdict("a break by software", broken && P::flag(P::break_flag) && !P::main_output());
        bench().verdict("  leaves the idle level asked for", low && level<Desk::meter_2>());

        (void)up({.automatic_output_enable = true, .break_active_high = true}, false);
        BreakLine::set();
        pause(us(100));
        const bool held = !P::main_output();
        BreakLine::clear();
        bench().verdict("AOE: back by itself, once the input is", held && wait([] { return P::main_output(); }, long_wait));

        BreakLine::set();
        (void)up({}, false);
        const bool on = P::main_output();
        BreakLine::clear();
        pause(us(2));
        bench().verdict("active low", on && !P::main_output());
        BreakLine::clear();

        // What OSSI and OSSR do to an output that is off (43.6.11's table),
        // on a wire a pull holds high: released it stays there, held it goes
        // to its low level. Channel 1 is off by the main output, or by
        // itself beside a complement that is on.
        PadOf<Desk::meter_2>::claim_input(Chip::PinPull::up);
        const auto stays_high = [](bool main, bool run, bool idle) {
            P::init();
            (void)P::configure({.period = 999});
            (void)P::output_channel(0, {.mode = TimOutputMode::force_active, .preload = false, .enable = !main,
                                        .complementary_enable = main});
            (void)P::break_dead_time({.main_output_enable = main, .off_state_run = run, .off_state_idle = idle});
            P::enable(true);
            return level<Desk::meter_2>();
        };
        bench().verdict("the main output off, OSSI clear: released", stays_high(false, true, false));
        bench().verdict("  OSSI set: held", !stays_high(false, false, true));
        bench().verdict("one of the pair off, OSSR clear: released", stays_high(true, false, true));
        bench().verdict("  OSSR set: held", !stays_high(true, true, false));

        for (uint8_t level = 0; level <= 3u; ++level) {
            locks(level);
        }
        if constexpr (R::has_break2) {
            R::init();
            (void)R::break_dead_time({.off_state_run = true, .off_state_idle = true});
            bdtr_settles();
            const bool before = R::main_output() && R::break_event(true);
            bdtr_settles();
            bench().verdict("the second break by software",
                            before && !R::main_output() && R::flag(R::break2_flag) && !R::flag(R::break_flag));
            R::interrupts(R::break_interrupt, true);
            bench().equals("  served under the break's enable", R::isr(), R::break2_flag);
            R::interrupts(R::break_interrupt, false);
        }
    }

    /// LOCK (43.6.20): one set of values with the level, then another of
    /// everything a level freezes. What is frozen reads as the first, what
    /// is not as the second.
    static void locks(uint8_t lock) {
        using Bdtr = typename Regs::Bdtr;
        using Cr2 = typename Regs::Cr2;
        using Ccer = typename Regs::Ccer;
        using Ccmr = typename Regs::Ccmr1;
        R::init();
        auto& r = R::regs();
        (void)R::configure({.period = 999});
        const auto write = [](uint8_t level, bool second) {
            (void)R::output_channel(0, {.mode = second ? TimOutputMode::pwm2 : TimOutputMode::pwm1,
                                        .preload = !second, .active_low = second, .idle_high = second});
            TimBreakDeadTime c{.dead_time = static_cast<uint8_t>(second ? 20u : 9u), .main_output_enable = second,
                               .automatic_output_enable = second, .break_active_high = second,
                               .off_state_run = second, .off_state_idle = second, .lock = level};
            if constexpr (R::has_dtr2) {
                c.asymmetric = true;
                c.dead_time_falling = second ? 30 : 12;
            }
            return R::break_dead_time(c);
        };
        const bool taken = write(lock, false);
        bdtr_settles();
        say("LOCK level ", static_cast<uint32_t>(lock));
        bench().verdict("  set", taken && R::lock_level() == lock && R::dead_time_code() == 9u);
        const uint32_t held = r.BDTR;
        (void)R::main_output(true);
        bdtr_settles();
        const uint32_t on = r.BDTR;
        (void)R::main_output(false);
        bdtr_settles();
        bench().verdict("  the main output on and off beside it", on == (held | Bdtr::moe) && r.BDTR == held);
        (void)write(0, true);
        bdtr_settles();
        // Each group whole: a level's bits all kept, or all moved.
        const uint32_t level1 = Bdtr::dtg | Bdtr::aoe | Bdtr::bkp;
        const uint32_t level2 = Bdtr::ossi | Bdtr::ossr;
        const uint32_t mode = Ccmr::oc1m | Ccmr::oc1pe;
        const bool first = lock >= 1u;
        bench().verdict(first ? "  the dead times, the break and the idle level stay" :
                                "  the dead times, the break and the idle level move",
                        (r.BDTR & level1) == (first ? Bdtr::dtg.of(9) : (Bdtr::dtg.of(20) | Bdtr::aoe | Bdtr::bkp)) &&
                            (r.CR2 & Cr2::ois1) == (first ? 0u : uint32_t{Cr2::ois1}) &&
                            (!R::has_dtr2 || R::dead_time_falling_code() == (first ? 12u : 30u)));
        const bool second = lock >= 2u;
        bench().verdict(second ? "  the off states and the polarity stay" : "  the off states and the polarity move",
                        (r.BDTR & level2) == (second ? 0u : level2) &&
                            (r.CCER & Ccer::cc1p) == (second ? 0u : uint32_t{Ccer::cc1p}));
        const bool third = lock >= 3u;
        bench().verdict(third ? "  the output's mode stays" : "  the output's mode moves",
                        (r.CCMR1 & mode) == (third ? (Ccmr::oc1m.of(6) | Ccmr::oc1pe) : Ccmr::oc1m.of(7)));
        bench().verdict("  LOCK stays, the main output is never locked", R::lock_level() == lock && R::main_output());
    }

    // ---- n: output modes -------------------------------------------------------------------------------------------------

    static void output_modes() {
        const AtRest at_rest;
        constexpr uint32_t p = ticks<Desk::source>(period);
        drive<Desk::source_wave>();
        listen<Desk::meter_1>();
        S::init();
        (void)S::configure({.period = period - 1u});
        S::enable(true);
        const auto with = [](TimOutputMode m, uint32_t compare) {
            const bool ok = S::output_channel(wave, {.mode = m, .compare = compare});
            S::update();
            return ok && S::output_mode(wave) == m;
        };
        bench().verdict("forced active", with(TimOutputMode::force_active, 0) && level<Desk::meter_1>());
        bench().verdict("frozen keeps the level", S::output_mode(wave, TimOutputMode::frozen) && level<Desk::meter_1>());
        bench().verdict("forced inactive", with(TimOutputMode::force_inactive, 0) && !level<Desk::meter_1>());
        S::enable(false);
        (void)with(TimOutputMode::active_on_match, 100);
        const bool waits = !level<Desk::meter_1>();
        S::clear_flags(S::all_flags);
        S::enable(true);
        (void)wait([] { return S::flag(S::compare_flag(wave)); }, long_wait);
        bench().verdict("active at the match", waits && level<Desk::meter_1>());
        (void)S::output_mode(wave, TimOutputMode::inactive_on_match);
        S::clear_flags(S::all_flags);
        (void)wait([] { return S::flag(S::compare_flag(wave)); }, long_wait);
        bench().verdict("inactive at the match", !level<Desk::meter_1>());

        const auto judge = [&with](const char* what, TimOutputMode m, uint32_t compare, uint32_t whole, uint32_t high) {
            (void)with(m, compare);
            (void)watch_wire<M>(0);
            uint32_t skipped = 0;
            (void)gap<M>(0, skipped);
            judge_wave<M>(what, 0, whole, ticks<Desk::source>(high));
        };
        judge("toggled at the match, its period", TimOutputMode::toggle, 100, 2u * p, period);
        judge("PWM mode 2, its period", TimOutputMode::pwm2, 3000, p, period - 3000u);
        if constexpr (version_wide) {
            (void)S::output_channel(wave2, {.mode = TimOutputMode::pwm2, .compare = 5000});
            judge("combined 1, its period", TimOutputMode::combined_pwm1, 1000, p, 1000u + period - 5000u);
            (void)S::output_channel(wave2, {.mode = TimOutputMode::pwm1, .compare = 5000});
            judge("combined 2, its period", TimOutputMode::combined_pwm2, 1500, p, 5000u - 1500u);
        }

        S::enable(false);
        (void)S::configure({.period = period / 2u, .alignment = TimAlignment::center_both});
        S::enable(true);
        judge("centre-aligned PWM, its period", TimOutputMode::pwm1, 1000, p, 2000);
        if constexpr (version_wide) {
            (void)S::output_channel(wave2, {.mode = TimOutputMode::asymmetric_pwm1, .compare = 2500});
            judge("asymmetric, its period", TimOutputMode::asymmetric_pwm1, 1000, p, 3500);
            // Which value is whose: on a counter that stands, about to count
            // up, the channel's own 1000 rules and not its partner's 2500.
            S::enable(false);
            S::update();
            S::set_count(500);
            const bool below = level<Desk::meter_1>();
            S::set_count(1750);
            bench().verdict("  its own value counting up", below && !level<Desk::meter_1>());
            S::enable(true);
        }
        if constexpr (version2 && S::has_encoder && wave >= 2u) {
            judge("the direction, its period", TimOutputMode::direction_output, 0, p, period / 2u);
            S::enable(false);
            (void)S::configure({.period = period - 1u});
            (void)S::pulse_generator(3, 50);
            S::enable(true);
            judge("a pulse of 50 times 8 clocks at the match, its period", TimOutputMode::pulse_on_compare, 100, p, 400);
        } else if constexpr (version2 && S::has_encoder) {
            bench().skip("the direction and the pulse at the match: channels 3 and 4 alone have them, and the wave leaves another");
        }
        bench().verdict("a channel switched off", S::channel_enable(wave, false) && !S::channel_enabled(wave));
    }

    // ---- o: interrupts ------------------------------------------------------------------------------------------------------

    template <uint8_t n>
    static uint32_t serve(typename Chip::Irq line) {
        if constexpr (n != 0u) {
            constexpr uint8_t slot = n;
            using Timer = T<n>;
            const uint32_t mine = Timer::vector_flags(line);
            if (mine != 0u && armed_[slot]) {
                const uint32_t hit = Timer::isr(mine);
                if (hit != 0u) {
                    hits_[slot] = hits_[slot] | hit;
                    entries_[slot] = entries_[slot] + 1u;
                }
                return hit;
            }
        }
        return 0;
    }
    template <uint8_t n>
    static void arm() {
        hits_[n] = 0;
        entries_[n] = 0;
        empty_ = 0;
        armed_[n] = true;
    }

    static void interrupts() {
        const AtRest at_rest;
        // The tick: four periods of it, timed by the source. Nothing is printed
        // before the last of them, or the first entry would be a tick that had
        // waited for the line, at no particular time of its period.
        B::init();
        S::init();
        (void)S::configure({.period = S::max_period});
        arm<Desk::basic>();
        const bool set = TimPeriodicTick<B>::setup(3, period - 1u);
        Chip::Interrupts::enable(B::irq());
        (void)wait([] { return entries_[Desk::basic] >= 1u; }, long_wait);
        S::set_count(0);
        S::enable(true);
        S::clear_flags(S::update_flag);
        const bool came = wait([] { return entries_[Desk::basic] >= 5u; }, 20u * long_wait);
        const uint32_t lasted = S::count();
        TimPeriodicTick<B>::stop();
        bench().verdict("the tick set up", set);
        bench().verdict("ticks came", came);
        if constexpr (S::counter_bits == 32u) {
            // Four periods, the first look and the last each up to one late.
            bench().within("four periods of it", lasted, ticks<Desk::basic, Desk::source>(3u * 4u * period),
                           ticks<Desk::basic, Desk::source>(5u * 4u * period), "ticks");
        }
        bench().equals("each an update", hits_[Desk::basic], B::update_flag);
        armed_[Desk::basic] = false;

        // isr() takes what is enabled and in its mask, and leaves the rest:
        // an update, and a match of two channels, one of them enabled.
        R::init();
        (void)R::configure({.period = R::max_period});
        (void)R::output_channel(0, {.compare = 500, .preload = false});
        (void)R::output_channel(1, {.compare = 700, .preload = false});
        R::interrupts(R::update_interrupt | R::compare_interrupt(0), true);
        R::update();
        R::enable(true);
        (void)wait([] { return R::flag(R::compare_flag(1)); }, long_wait);
        R::enable(false);
        bench().equals("the update's own flags", R::isr(R::update_flag), R::update_flag);
        bench().verdict("  the compare's stands", R::flag(R::compare_flag(0)) && !R::flag(R::update_flag));
        bench().equals("the rest of the enabled", R::isr(), R::compare_flag(0));
        bench().verdict("  one that is not stays for a poller", R::flag(R::compare_flag(1)));
        R::interrupts(R::compare_interrupt(0), false);
        bench().equals("the enables as they stand", R::interrupts(), R::update_interrupt);

        R::clear_flags(R::all_flags);
        arm<Desk::advanced>();
        R::interrupts(R::update_interrupt | R::compare_interrupt(1), true);
        Chip::Interrupts::enable(R::irq());
        Chip::Interrupts::enable(R::cc_irq());
        R::update();
        bench().verdict("an update on its line",
                        wait([] { return hits_[Desk::advanced] == R::update_flag; }, us(100)));
        R::set_count(600);
        R::enable(true);
        const bool compared = wait([] {
            return hits_[Desk::advanced] == (R::update_flag | R::compare_flag(1));
        }, us(100));
        // Stopped before a print: the counter goes round in 65536 ticks, and a
        // line of text lasts many of them, an update and a compare in each.
        R::enable(false);
        bench().verdict("a compare on its own", compared);
        bench().equals("two entries for the two", static_cast<uint32_t>(entries_[Desk::advanced]), 2u);
        R::interrupts(~uint32_t{0} & R::interrupts(), false);

        // The other two lines: each event one entry, with its own flag and
        // no other, and the line down after it.
        R::clear_flags(R::all_flags);
        (void)R::preload_control(true);
        R::interrupts(R::break_interrupt | R::trigger_interrupt | R::commutation_interrupt, true);
        Chip::Interrupts::enable(R::break_irq());
        Chip::Interrupts::enable(R::trigger_irq());
        const auto once = [](const char* what, bool (*raise)(), uint32_t flag) {
            arm<Desk::advanced>();
            const bool raised = raise();
            (void)wait([] { return entries_[Desk::advanced] != 0u; }, us(100));
            pause(us(5));
            bench().verdict(what, raised && hits_[Desk::advanced] == flag && entries_[Desk::advanced] == 1u &&
                                      !R::flag(flag));
        };
        once("a break on its line", [] { return R::break_event(); }, R::break_flag);
        if constexpr (R::has_break2) {
            once("  the second break too", [] { return R::break_event(true); }, R::break2_flag);
        }
        once("a trigger on its line", [] { return R::trigger_event(); }, R::trigger_flag);
        once("  a commutation too", [] { return R::commutation_event(); }, R::commutation_flag);
        R::interrupts(~uint32_t{0} & R::interrupts(), false);
        armed_[Desk::advanced] = false;

        if constexpr (Desk::twin_a != 0u && Desk::twin_b != 0u) {
            using A = T<Desk::twin_a>;
            using Z = T<Desk::twin_b>;
            static_assert(A::irq() == Z::irq());
            A::init();
            Z::init();
            arm<Desk::twin_a>();
            arm<Desk::twin_b>();
            (void)A::configure({.period = 999});
            (void)Z::configure({.period = 999});
            A::interrupts(A::update_interrupt, true);
            Z::interrupts(Z::update_interrupt, true);
            Chip::Interrupts::enable(A::irq());
            A::update();
            const bool one = wait([] { return entries_[Desk::twin_a] == 1u; }, us(100)) && entries_[Desk::twin_b] == 0u;
            Z::update();
            bench().verdict("two timers on one line, each its own",
                            one && wait([] { return entries_[Desk::twin_b] == 1u; }, us(100)) &&
                                entries_[Desk::twin_a] == 1u);
            armed_[Desk::twin_a] = false;
            armed_[Desk::twin_b] = false;
            off<A>();
            off<Z>();
        } else {
            bench().skip("no two timers on one line here");
        }
    }

    // ---- p: the burst ------------------------------------------------------------------------------------------------------------

    static void dma_burst() {
        using Burst = typename Desk::Burst;
        if constexpr (!Burst::present) {
            bench().skip("this desk has no DMA engine for a timer");
        } else {
            const AtRest at_rest;
            // Two compare values an update. The low four bits are 0: a
            // half-word is repeated on the 32 bits of the bus, and bits 19:16
            // of a CCR are the dithering's.
            // A meter of 32 bits takes them as words.
            using Item = std::conditional_t<M::counter_bits == 32u, uint32_t, uint16_t>;
            static constexpr std::array<Item, 6> rows{0x1230, 0x0450, 0x0670, 0x0890, 0x0AB0, 0x0CD0};
            M::init();
            (void)M::configure({.period = 0xFFFF});
            (void)M::output_channel(0, {.mode = TimOutputMode::pwm1, .preload = false});
            (void)M::output_channel(1, {.mode = TimOutputMode::pwm1, .preload = false});
            bool set = false;
            if constexpr (M::features.burst_source) {
                set = M::dma_burst(TimBurstBase::ccr1, 2, TimBurstSource::update);
            } else {
                set = M::dma_burst(TimBurstBase::ccr1, 2);
            }
            bench().verdict("set up", set && M::burst_base() == TimBurstBase::ccr1 && M::burst_length() == 2u);
            burst_flags_ = 0;
            Chip::template arm_engine<Burst>(M::dmar_address(), Desk::burst_request, Chip::dma_level_waits,
                                             Chip::dma_irq_end);
            const bool started = Burst::start(std::span<const Item>(rows));
            M::interrupts(M::update_dma, true);
            for (uint8_t i = 0; i < 3u; ++i) {
                M::update();
                pause(us(5));
                bench().verdict("an update, two registers",
                                started && M::compare(0) == rows[2u * i] && M::compare(1) == rows[2u * i + 1u]);
            }
            bench().verdict("and the block ended",
                            wait([] { return (burst_flags_ & Burst::flag_complete) != 0u; }, us(100)) &&
                                (burst_flags_ & Burst::flag_error) == 0u);
            M::interrupts(M::update_dma, false);
            Burst::stop();
            M::dma_burst_off();
            bench().equals("off, a burst is one register", static_cast<uint32_t>(M::burst_length()), 1u);
        }
    }

    // ---- q: dithering --------------------------------------------------------------------------------------------------------------

    static void dithering() {
        if constexpr (!version2) {
            bench().skip("this version does not dither");
        } else {
            const AtRest at_rest;
            // 1000 counts and 5/16 of one: sixteen periods are 16005 ticks.
            constexpr uint32_t whole = 1000;
            constexpr uint32_t part = 5;
            S::init();
            (void)S::master(TimMasterMode::compare_pulse);
            bench().verdict("set up", S::configure({.period = (whole - 1u) * 16u + part, .dithering = true}) &&
                                          S::dithering() && S::period() == (whole - 1u) * 16u + part);
            (void)S::output_channel(0, {.compare = 100u * 16u});
            M::init();
            (void)M::configure({.period = M::max_period});
            (void)M::capture_channel(0, {.select = TimChannelSelect::trc, .prescaler = TimCapturePrescaler::every8});
            (void)M::slave({.trigger = Desk::link(Desk::meter, Desk::source)});
            M::enable(true);
            S::enable(true);
            uint32_t first = 0;
            uint32_t second = 0;
            const bool got = gap<M>(0, first) && next_gap(second);
            // Eight periods hold two or three of the five longer ones, two
            // such runs in a row all five.
            bench().verdict("measured", got);
            near("sixteen periods", first + second, ticks<Desk::source>(16u * whole + part), grid);
            bench().verdict("  spread over both halves", first != 8u * whole && second != 8u * whole &&
                                                             (first > second ? first - second : second - first) <= 1u + grid);
            // CNT is in whole counts, so a down counter starts at the period's.
            // 5000 of them in sixteenths are more than sixteen bits hold.
            M::init();
            bench().verdict("counting down from the whole counts",
                            M::configure({.period = 5000u * 16u, .direction = TimDirection::down,
                                          .dithering = true}) && M::count() == 5000u);
            // Left for a plain period: "the CCIF flags must be cleared" when
            // DITHEN is reset (43.3.13). The model knows the rest of the order.
            S::enable(false);
            (void)S::configure({.period = 999u * 16u + part, .auto_reload_preload = true, .dithering = true});
            S::enable(true);
            const bool matched = wait([] { return S::flag(S::compare_flag(0)); }, long_wait);
            bench().verdict("left for a plain period, no compare flag stays",
                            matched && S::configure({.period = 999}) && !S::dithering() && S::period() == 999u &&
                                !S::flag(S::compare_flag(0)));
            (void)S::configure({.period = 999u * 16u, .dithering = true});
            bench().verdict("a value past the end is refused", !S::set_period(S::max_dithered + 1u) &&
                                                                   S::set_period(0x8'0000u) && S::period() == 0x8'0000u);
        }
    }
    /// The interval after the one gap() gave, with none missed.
    static bool next_gap(uint32_t& out) {
        const uint32_t first = M::compare(0);
        if (!wait([] { return M::flag(M::compare_flag(0)); }, long_wait)) {
            return false;
        }
        out = (M::compare(0) - first) & M::max_period;
        return !M::flag(M::overcapture_flag(0));
    }

    // ---- r: the inputs' routes --------------------------------------------------------------------------------------------------------

    static void inputs() {
        const AtRest at_rest;
        S::init();
        (void)S::configure({.period = period - 1u});
        if constexpr (Desk::inner_reader != 0u) {
            // A channel of the source read inside the chip.
            using Reader = T<Desk::inner_reader>;
            Reader::init();
            drive<Desk::inner_pad>();
            (void)S::output_channel(Desk::inner_source, {.mode = TimOutputMode::pwm1, .compare = period / 4u});
            S::enable(true);
            bench().verdict("another timer's channel chosen", Reader::input_select(0, Desk::inner_code) &&
                                                                  Reader::input_select(0) == Desk::inner_code);
            (void)watch_inside<Reader>();
            judge_wave<Reader>("  its period", 0, ticks<Desk::source, Desk::inner_reader>(period),
                               ticks<Desk::source, Desk::inner_reader>(period / 4u));
            PadOf<Desk::inner_pad>::release();
            Reader::init();
            Reader::release();
        } else {
            bench().skip("no timer reads another's channel inside this chip");
        }

        // TI1 the XOR of the first three inputs (43.3.29): with the third
        // low, it is high where the two waves differ. Its level is nobody's
        // on a pad left alone, so the desk's pad is held low meanwhile.
        if constexpr (requires { Desk::meter_3; }) {
            PadOf<Desk::meter_3>::claim_input(Chip::PinPull::down);
        }
        S::init();
        (void)S::configure({.period = period - 1u});
        drive<Desk::source_wave>();
        drive<Desk::source_wave2>();
        listen<Desk::meter_1>();
        listen<Desk::meter_2>();
        (void)S::output_channel(wave, {.mode = TimOutputMode::pwm1, .compare = 5000});
        (void)S::output_channel(wave2, {.mode = TimOutputMode::pwm1, .compare = 2000});
        S::update();
        S::enable(true);
        (void)watch_wire<M>(0);
        bench().verdict("the inputs' XOR", M::input_xor(true) && M::input_xor());
        uint32_t skipped = 0;
        (void)gap<M>(0, skipped);
        judge_wave<M>("  its period", 0, ticks<Desk::source>(period), ticks<Desk::source>(3000));
        bench().verdict("  and off", M::input_xor(false) && !M::input_xor());
        if constexpr (requires { Desk::meter_3; }) {
            PadOf<Desk::meter_3>::release();
        }
    }
    /// watch_wire() on a timer whose multiplexer is already set.
    template <class Reader>
    static bool watch_inside() {
        const bool ok = Reader::configure({.period = Reader::max_period}) && Reader::capture_channel(0, {}) &&
                        Reader::capture_channel(1, {.select = TimChannelSelect::indirect,
                                                    .polarity = TimCapturePolarity::falling});
        Reader::enable(true);
        return ok;
    }

    // ---- s: commutation -------------------------------------------------------------------------------------------------------------------

    static void commutation() {
        const AtRest at_rest;
        P::init();
        drive<Desk::pair_out>();
        listen<Desk::meter_2>();
        (void)P::configure({.period = 999});
        (void)P::output_channel(0, {.mode = TimOutputMode::force_inactive, .preload = false});
        (void)P::main_output(true);
        P::enable(true);
        const bool low = !level<Desk::meter_2>();
        bench().verdict("the controls preloaded", low && P::preload_control(true));
        (void)P::output_mode(0, TimOutputMode::force_active);
        bench().verdict("a new mode waits", !level<Desk::meter_2>() && !P::flag(P::commutation_flag));
        const bool told = P::commutation_event() && P::flag(P::commutation_flag);   // at once, no wait between
        bench().verdict("  for the commutation event", told && level<Desk::meter_2>());
        (void)P::preload_control(false);
        (void)P::output_mode(0, TimOutputMode::force_inactive);
        bench().verdict("not preloaded, it acts at once", !level<Desk::meter_2>());
    }

    // ---- t: release and refusals --------------------------------------------------------------------------------------------------------------

    static void release() {
        const AtRest at_rest;
        P::init();
        const bool set = TimPwm<P, 0, 999>::setup();
        bdtr_settles();
        bench().verdict("a PWM on a timer with a break has its main output on", set && P::main_output());
        P::interrupts(P::update_dma | P::break_interrupt, true);
        P::release();
        const bool shut = !P::bus_clock();
        P::bus_clock(true);
        bdtr_settles();
        bench().verdict("released: the clock off", shut);
        bench().verdict("  stopped, its outputs off, nothing armed",
                        !P::enabled() && !P::channel_enabled(0) && !P::main_output() && P::interrupts() == 0u);
        bench().equals("  its settings not touched", P::period(), 999u);
        P::init();
        bench().equals("init() starts from the reset state", P::period(), P::max_period);

        M::init();
        const uint32_t cr1 = M::regs().CR1;
        bench().verdict("a period of 0 is refused", !M::configure({.period = 0}) && !M::set_period(0));
        bench().verdict("a channel it has not got",
                        !M::set_compare(M::channels, 1) && !M::output_channel(M::channels, {}) &&
                            !M::capture_channel(M::capture_channels, {}) && !M::channel_enable(M::channels, true));
        bench().verdict("a compare past its width",
                        M::counter_bits == 32u || (!M::set_compare(0, 0x1'0000u) && !M::output_channel(0, {.compare = 0x1'0000u})));
        bench().verdict("a complement without one", M::complementary_channels != 0u ||
                                                         (!M::output_channel(0, {.complementary_enable = true}) &&
                                                          !M::break_dead_time({}) && !M::main_output(true)));
        bench().verdict("gated by TI1's edges",
                        !M::slave({.mode = TimSlaveMode::gated, .trigger = TimTrigger::ti1_edge}));
        bench().verdict("a filter past its field", !M::capture_channel(0, {.filter = 16}));
        // The copy is read at bit 31, which is a 32-bit counter's own (44.5.13).
        using Long = std::conditional_t<S::counter_bits == 32u, S, M>;
        if constexpr (Long::counter_bits == 32u) {
            Long::init();
            bench().verdict("a copy of the update flag over the top bit of the count",
                            !Long::configure({.uif_remap = true}));
        }
        bench().verdict("a period past its width",
                        M::counter_bits == 32u || (!M::configure({.period = 0x1'0000u}) && !M::set_period(0x1'0000u)));
        bench().verdict("the pulse on compare but on channels 3 and 4",
                        !M::output_mode(0, TimOutputMode::pulse_on_compare) &&
                            !M::output_channel(1, {.mode = TimOutputMode::direction_output}));
        bench().verdict("a trigger with nothing behind it", refuses_missing_trigger());
        if constexpr (!P::has_encoder) {
            bench().verdict("an encoder it has not got",
                            !P::slave({.mode = TimSlaveMode::encoder1}) && !P::master(TimMasterMode::encoder_clock));
        }
        if constexpr (P::channels < 4u) {
            bench().verdict("the trigger output of a channel it has not got", !P::master(TimMasterMode::oc4ref));
        }
        if constexpr (!version2) {
            bench().verdict("a copy of the update flag", version_wide || !M::configure({.uif_remap = true}));
            bench().verdict("what a later version brought",
                            !M::configure({.dithering = true}) && !M::pulse_generator(0, 1) && !M::index({}) &&
                                !M::slave({.mode = TimSlaveMode::quadrature_x1_ti1}));
        }
        bench().verdict("and nothing was written", M::regs().CR1 == cr1 && M::regs().CCER == 0u && M::regs().SMCR == 0u &&
                                                       M::regs().CCMR1 == 0u);
        bench().verdict("a break 2 without its off states",
                        !R::break_dead_time({.break2_enable = true}));
        if constexpr (B::channels == 0u) {
            B::init();
            bench().verdict("a basic timer: no slave, no centre",
                            !B::slave({}) &&
                                !B::configure({.alignment = TimAlignment::center_both}) &&
                                !B::master(TimMasterMode::oc1ref) && B::master(TimMasterMode::update));
        } else {
            bench().skip("no basic timer here");
        }
    }

    /// Every internal trigger the chip's table denies the meter.
    static bool refuses_missing_trigger() {
        bool ok = true;
        for (uint8_t k = 0; k < (version_wide ? 16u : 4u); ++k) {
            if (!Chip::internal_trigger(Desk::meter, k)) {
                ok = ok && !M::slave({.mode = TimSlaveMode::external_clock1, .trigger = tim_itr(k)});
            }
        }
        return ok;
    }

    // ---- u: the bits of each verb -------------------------------------------------------------------------------------------------------------

    /// What the letters above cannot see from outside, each verb against the
    /// fields of the description: what it writes, and what it leaves alone.
    static void verbs() {
        const AtRest at_rest;
        using Cr1 = typename Regs::Cr1;
        using Cr2 = typename Regs::Cr2;
        using Smcr = typename Regs::Smcr;
        using Bdtr = typename Regs::Bdtr;
        using Ccmr = typename Regs::Ccmr1;
        using Ccer = typename Regs::Ccer;

        // SMCR's two halves.
        E::init();
        auto& e = E::regs();
        const uint32_t etr = Smcr::etp | Smcr::etps.of(2) | Smcr::etf.of(9);
        bench().verdict("ETR: its polarity, prescaler and filter",
                        E::external_trigger({.inverted = true, .prescaler = 2, .filter = 9}) && e.SMCR == etr);
        const uint32_t reset_on_b = Smcr::sms.of(4) | Smcr::ts.of(6) | Smcr::msm;
        bench().verdict("the slave controller beside it",
                        E::slave({.mode = TimSlaveMode::reset, .trigger = TimTrigger::ti2, .master_slave = true}) &&
                            e.SMCR == (etr | reset_on_b) && E::slave_mode() == TimSlaveMode::reset &&
                            E::slave_trigger() == TimTrigger::ti2);
        bench().verdict("ETR again, the slave controller kept",
                        E::external_trigger({.clock_mode2 = true}) && e.SMCR == (reset_on_b | Smcr::ece) &&
                            E::external_clock_mode2());
        if constexpr (version_wide) {
            uint8_t high = 4;
            while (high < 15u && !Chip::internal_trigger(Desk::counter, high)) {
                ++high;
            }
            E::init();
            if (Chip::internal_trigger(Desk::counter, high)) {
                bench().verdict("a trigger of five bits",
                                E::slave({.mode = TimSlaveMode::gated, .trigger = tim_itr(high)}) &&
                                    e.SMCR == (Smcr::sms.of(5) | Smcr::ts.of(high + 4u) | Smcr::ts_3.of((high + 4u) >> 3u)) &&
                                    E::slave_trigger() == tim_itr(high));
            } else {
                bench().skip("no trigger past the fourth here");
            }
            E::init();
            bench().verdict("OCREF_CLR from ETR and back", E::ocref_clear_from_etr(true) && e.SMCR == Smcr::occs &&
                                                               E::ocref_clear_from_etr(false) && e.SMCR == 0u);
        }
        if constexpr (version2) {
            E::init();
            bench().verdict("a mode preloaded, on the index",
                            E::slave({.mode = TimSlaveMode::encoder3, .mode_preload = true, .preload_on_index = true}) &&
                                e.SMCR == (Smcr::sms.of(3) | Smcr::smspe | Smcr::smsps));
            // Its counter running, a mode still preloaded would wait.
            E::enable(true);
            E::update();
            bench().verdict("  and a trigger changed after it",
                            E::slave({.mode = TimSlaveMode::reset, .trigger = TimTrigger::ti2}) &&
                                e.SMCR == (Smcr::sms.of(4) | Smcr::ts.of(6)));
            bench().verdict("the encoder's clock on the trigger output",
                            E::master(TimMasterMode::encoder_clock) && e.CR2 == Cr2::mms_3 &&
                                E::master() == TimMasterMode::encoder_clock);
            using Ecr = typename Regs::Ecr;
            const uint32_t pulse = Ecr::pw.of(77) | Ecr::pwprsc.of(5);
            const uint32_t on = Ecr::ie | Ecr::idir.of(2) | Ecr::fidx | Ecr::ipos.of(3);
            bench().verdict("the pulse on compare, its width and unit",
                            E::pulse_generator(5, 77) && e.ECR == pulse && !E::pulse_generator(8, 1));
            bench().verdict("  and the index beside it",
                            E::index({.direction = TimIndexDirection::down, .first_only = true, .position = 3}) &&
                                e.ECR == (pulse | on));
            const bool blanked = E::index({.enable = false, .blank = TimIndexBlank::ti4});
            bench().verdict("  blanked by an input, where the chip can",
                            blanked == E::features.index_blanking &&
                                e.ECR == (blanked ? pulse | Ecr::iblk.of(2) : pulse | on));
            if constexpr (P::has_slave_mode && !P::has_encoder) {
                // TIM15 has SMSPE and no SMSPS (47.7.3).
                P::init();
                bench().verdict("a mode preloaded without an encoder, for the update alone",
                                P::slave({.mode = TimSlaveMode::gated, .trigger = TimTrigger::ti1, .mode_preload = true}) &&
                                    P::regs().SMCR == (Smcr::sms.of(5) | Smcr::ts.of(5) | Smcr::smspe) &&
                                    !P::slave({.mode_preload = true, .preload_on_index = true}));
            }
        }

        // CR2, shared by four verbs.
        E::init();
        bench().verdict("the XOR stays under a new trigger output",
                        E::input_xor(true) && E::master(TimMasterMode::oc4ref) && e.CR2 == (Cr2::ti1s | Cr2::mms.of(7)));
        P::init();
        auto& p = P::regs();
        bench().verdict("both commutation controls", P::preload_control(true, true) && p.CR2 == (Cr2::ccpc | Cr2::ccus));
        bench().verdict("  under a channel's idle levels",
                        P::output_channel(0, {.mode = TimOutputMode::pwm1, .active_low = true, .complementary_active_low = true,
                                              .complementary_enable = true, .idle_high = true,
                                              .complementary_idle_high = true}) &&
                            p.CR2 == (Cr2::ccpc | Cr2::ccus | Cr2::ois1 | Cr2::ois1n) &&
                            p.CCER == (Ccer::cc1e | Ccer::cc1p | Ccer::cc1ne | Ccer::cc1np));

        // A channel's half of its register.
        M::init();
        auto& m = M::regs();
        bench().verdict("two channels in one register",
                        M::output_channel(0, {.mode = TimOutputMode::pwm1, .compare = 77, .fast = true,
                                              .clear_on_ocref_clr = M::features.ocref_clear}) &&
                            M::output_channel(1, {.mode = TimOutputMode::pwm2, .preload = false}) &&
                            M::compare(0) == 77u &&
                            m.CCMR1 == (Ccmr::oc1m.of(6) | Ccmr::oc1pe | Ccmr::oc1fe |
                                        (M::features.ocref_clear ? uint32_t{Ccmr::oc1ce} : 0u) | (Ccmr::oc1m.of(7) << 8u)));
        const uint32_t was = m.CCMR1;
        bench().verdict("  a new mode for one", M::output_mode(0, TimOutputMode::toggle) &&
                                                    m.CCMR1 == ((was & ~Ccmr::oc1m) | Ccmr::oc1m.of(3)) &&
                                                    M::output_mode(0) == TimOutputMode::toggle &&
                                                    M::output_mode(1) == TimOutputMode::pwm2);
        using In = typename Regs::Ccmr1Input;
        bench().verdict("an output made an input", M::capture_channel(0, {.select = TimChannelSelect::indirect}) &&
                                                       (m.CCMR1 & 0xFFu) == In::cc1s.of(2));
        bench().verdict("  and back", M::output_channel(0, {.mode = TimOutputMode::pwm1, .preload = false}) &&
                                          (m.CCMR1 & 0xFFu) == Ccmr::oc1m.of(6));
        // A counter that runs is set up again, its way of counting too.
        (void)M::configure({.period = 999});
        M::enable(true);
        bench().verdict("a running timer set up again",
                        M::configure({.period = 500, .alignment = TimAlignment::center_both}) &&
                            m.CR1 == (Cr1::cms.of(3) | cr1_beyond) && M::period() == 500u && M::count() == 0u);

        // The break unit.
        R::init();
        auto& r = R::regs();
        uint32_t bdtr = Bdtr::dtg.of(17) | Bdtr::ossi | Bdtr::ossr | Bdtr::bkp;
        TimBreakDeadTime c{.dead_time = 17, .main_output_enable = false, .break_active_high = true,
                           .off_state_run = true, .off_state_idle = true};
        if constexpr (version_wide) {
            c.break_filter = 5;
            bdtr |= Bdtr::bkf.of(5);
        }
        if constexpr (R::has_break2) {
            c.break2_enable = true;
            c.break2_active_high = true;
            c.break2_filter = 6;
            bdtr |= Bdtr::bk2e | Bdtr::bk2p | Bdtr::bk2f.of(6);
        }
        const bool taken = R::break_dead_time(c);
        bdtr_settles();
        bench().verdict("the breaks' settings", taken && r.BDTR == bdtr && R::off_state_run() && R::off_state_idle());
        if constexpr (version_wide) {
            using Af1 = typename Regs::Af1;
            using Af2 = typename Regs::Af2;
            R::init();
            const uint32_t first = r.AF1;
            bench().verdict("a break's input: its pad off, its polarity", first == Af1::bkine &&
                                R::break_inputs({.pad = false, .pad_inverted = true}) && r.AF1 == Af1::bkinp);
            if constexpr (R::has_external_trigger) {
                bench().verdict("  ETR's source beside it", R::external_trigger_select(3) &&
                                                                r.AF1 == (Af1::bkinp | Af1::etrsel.of(3)) &&
                                                                R::break_inputs({}) &&
                                                                r.AF1 == (Af1::bkine | Af1::etrsel.of(3)));
            }
            if constexpr (R::has_break2) {
                bench().verdict("  the second break's", R::break_inputs({.pad_inverted = true}, true) &&
                                                            r.AF2 == (Af2::bk2ine | Af2::bk2inp));
            }
            bench().verdict("  a comparator the chip has not got",
                            !R::break_inputs({.comparators = static_cast<uint8_t>(1u << R::break_comparator_inputs)}));
            M::init();
            bench().verdict("a channel's input chosen", M::input_select(1, 1) && m.TISEL == (1u << 8u) &&
                                                            M::input_select(1) == 1u && M::input_select(0) == 0u);
        } else {
            bench().verdict("no inputs of a break to choose", !R::break_inputs({}));
        }
        if constexpr (R::channels > 4u) {
            R::init();
            bench().verdict("channel 5 and its group", R::group_with_channel5(5) && R::set_compare(4, 0x1234) &&
                                R::compare(4) == 0x1234u && r.CCR5 == (0x1234u | (5u << Regs::Ccr5::gc5c1.pos)));
        }
        // DIER has nothing for channels 5 and 6 (43.6.4): the next bits are
        // the commutation's.
        bench().verdict("no interrupt and no request past channel 4",
                        R::compare_interrupt(3) != 0u && R::compare_interrupt(4) == 0u && R::compare_dma(3) != 0u &&
                            R::compare_dma(4) == 0u && R::overcapture_flag(3) != 0u && R::overcapture_flag(4) == 0u);
        const auto burst = [](uint8_t length) {
            if constexpr (R::features.burst_source) {
                return R::dma_burst(TimBurstBase::cr1, length, TimBurstSource::update);
            } else {
                return R::dma_burst(TimBurstBase::cr1, length);
            }
        };
        bench().verdict("a burst past the registers", !burst(0) && !burst(R::max_burst + 1u) && r.DCR == 0u && burst(R::max_burst));
        R::dma_burst_off();

        // Two sums.
        bool exact = true;
        for (uint16_t code = 0; code < 256u; ++code) {
            exact = exact && tim_dead_time_code(tim_dead_time_ticks(static_cast<uint8_t>(code))) == code;
        }
        bench().verdict("every dead time finds its code", exact);
        using Gaps = TimIntervalMeter<M, 0>;
        M::init();
        (void)Gaps::setup();
        const bool none = !Gaps::interval();
        const bool then = Gaps::interval().has_value();
        Gaps::restart();
        bench().verdict("no interval before a second capture", none && then && !Gaps::interval());
    }

    static constexpr uint8_t slots = 21;
    static inline std::array<volatile uint32_t, slots> hits_{};
    static inline std::array<volatile uint32_t, slots> entries_{};
    static inline std::array<volatile bool, slots> armed_{};
    static inline volatile uint8_t burst_flags_ = 0;
    static inline volatile uint32_t empty_ = 0;
};

} // namespace brio
