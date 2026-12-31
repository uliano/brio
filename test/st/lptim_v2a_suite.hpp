/*
 * lptim_v2a_suite.hpp
 *
 * The suite of ST's low-power timer, version 2a (brio/st/lptim_v2a.hpp): the
 * letters shared with version 1b (test/st/lptim_suite_parts.hpp, which says
 * what the desk states) and the ones for what this version alone has - the
 * channels, the interrupt enables that cross into the kernel clock's domain,
 * the captures and the repetition counter. It needs no wire: the internal
 * captures reach the two slow oscillators, and every pad is walked by its own
 * pull or read back.
 *
 * WHAT THE DESK SAYS beside that header's list:
 *
 *   out_channel    the channel of `timer`, counted from 0, whose pad `out` is
 *   capture_lse, capture_lsi    channel 2's internal capture sources on `timer`
 *   plain          an instance without channels, or 0
 *
 *     using Suite = brio::LptimV2aSuite<Desk>;
 *     extern "C" void LPTIM1_IRQHandler() { Suite::timer_isr(); }
 *     ...
 *     Suite::letters();
 *     Desk::serve();
 */

#pragma once

#include <stdint.h>

#include <optional>
#include <utility>

#include "lptim_suite_parts.hpp"
#include "st/lptim_v2a.hpp"

namespace brio {

/// How the shared letters say it to this version.
template <typename Desk>
struct LptimV2aVerbs {
    using C = typename Desk::Chip;
    template <uint8_t n>
    using Timer = LptimV2a<C, n>;
    using Config = LptimV2aConfig<C>;
    using Flag = LptimV2aFlag;
    static constexpr uint8_t ch = Desk::out_channel;
    static constexpr uint32_t match = ch == 0u ? Flag::cc1 : Flag::cc2;
    static constexpr uint32_t compare_ok = ch == 0u ? Flag::cmp1ok : Flag::cmp2ok;
    static constexpr typename C::Trigger alarm = Desk::alarm;
    static constexpr typename C::Trigger not_on_other = Desk::not_on_other;

    /// The channel of an instance that has it; the one compare value of the
    /// others.
    template <class L>
    static constexpr uint8_t channel_of = L::channels == 0u ? uint8_t{0} : ch;

    template <class L>
    static bool set_compare(uint16_t v) {
        return L::set_compare(channel_of<L>, v);
    }
    template <class L>
    static uint16_t compare() {
        return L::compare(channel_of<L>);
    }
    template <class L>
    static bool wait_compare() {
        return L::wait_cmp_ok(channel_of<L>);
    }
    /// Configured, enabled, its interrupts, period and compare in place; not
    /// started.
    template <class L>
    static bool bring_up(const Config& c, uint32_t irqs, uint16_t arr, uint16_t compare, bool drives = false) {
        std::optional<LptimChannelConfig> c1, c2;
        if (drives) {
            (ch == 0u ? c1 : c2) = LptimChannelConfig{};
        }
        const bool ok = lptim_bring_up<L>(c, irqs, arr, c1, c2) && set_compare<L>(compare) && wait_compare<L>();
        L::clear_flags(L::Flag::all);
        return ok;
    }
    template <class T>
    static bool timeout_up(uint16_t counts) {
        return bring_up<T>({.trigger_edge = LptimTriggerEdge::rising, .timeout = true}, 0u, 0xFFFF, counts) &&
               T::start_continuous();
    }
    template <class L>
    static bool count_input(bool clock, LptimClockPolarity p, LptimFilter f) {
        return LptimV2aCounter<L>::setup(
            LptimPrescaler::div1,
            {.clock = clock ? LptimClockSource::external_input1 : LptimClockSource::internal,
             .count_external = !clock, .clock_polarity = p, .clock_filter = f});
    }
    template <class E>
    static bool encoder_up(uint16_t period) {
        return E::setup(period, LptimClockPolarity::both, LptimFilter::none, true);
    }

    template <class L, uint16_t top>
    using Pwm = LptimV2aPwm<L, ch, top>;
    /// What LptimV2aPwm serves a duty of zero as.
    static constexpr uint16_t least_duty = 1;
    template <class L>
    using Counter = LptimV2aCounter<L>;
    template <class L>
    using Encoder = LptimV2aEncoder<L>;
    template <class L>
    using Tick = LptimV2aPeriodicTick<L>;
};

template <typename Desk>
class LptimV2aSuite : LptimParts<Desk, LptimV2aVerbs<Desk>> {
    using V = LptimV2aVerbs<Desk>;
    using Parts = LptimParts<Desk, V>;
    using C = typename Desk::Chip;
    using Flag = LptimV2aFlag;
    using Kernel = typename C::Clock;
    using typename Parts::L1;
    using typename Parts::L2;
    using typename Parts::Out;
    using Parts::entries_, Parts::served_, Parts::watch;
    using Parts::hz, Parts::now, Parts::lse, Parts::periods, Parts::slack, Parts::on_lse, Parts::pull, Parts::match;
    using Parts::say, Parts::wait, Parts::pause, Parts::settle;
    template <class P>
    using As = typename Parts::template As<P>;
    template <class L>
    static bool up(uint32_t flag) {
        return Parts::template up<L>(flag);
    }
    template <class L>
    static bool seen(uint32_t flag, uint32_t limit, uint32_t& at) {
        return Parts::template seen<L>(flag, limit, at);
    }

public:
    /// The body of `timer`'s vector.
    static void timer_isr() { (void)Parts::body(); }

    static void letters() {
        auto& b = Desk::bench;
        b.letter('a', "the registers, the refusals, the clocks and the reset", &Parts::registers);
        b.letter('b', "the channels, and what an instance has not got", &channels);
        b.letter('c', "the handshakes, the start and the two counter resets", &Parts::handshakes);
        b.letter('d', "the interrupt enables and their handshake", &enables);
        b.letter('e', "the rate: every prescaler, every instance", &Parts::rates);
        b.letter('f', "the autoreload and the compare rewritten under way", &Parts::rewritten);
        b.letter('g', "the output: PWM, one pulse, set-once", &Parts::output);
        b.letter('h', "one-shot and continuous", &Parts::shots);
        b.letter('i', "the external trigger and the time-out", &Parts::template triggers<Desk>);
        b.letter('j', "Input1 as the clock and sampled", &Parts::edges);
        b.letter('k', "the encoder", &encoder);
        b.letter('l', "the captures of a clock inside the chip", &internal_captures);
        b.letter('m', "the capture on a pad", &pad_capture);
        b.letter('n', "the repetition counter", &repetition);
        b.letter('o', "the interrupts", &interrupts);
        b.letter('p', "the count carried to 32 bits", &Parts::long_count);
    }

private:
    static uint32_t ccmr1() { return L1::regs().CCMR1; }

    static void channels() {
        auto& bench = Desk::bench;
        L1::init();
        L1::kernel_clock(Kernel::pclk);
        // 48.7.17's fields, their places written out.
        bench.verdict("CCMR1: channel 1 an output, active high",
                      L1::channel(0, {}) && ccmr1() == (1u << 1));
        bench.verdict("a channel already enabled is refused", !L1::channel(0, {.enable = false}) && ccmr1() == (1u << 1));
        bench.verdict("channel 2 a capture: both edges, one in four, two samples",
                      L1::channel(1, {.capture = true, .edge = LptimClockPolarity::both, .divider = 2,
                                      .filter = LptimFilter::samples2}) &&
                          ccmr1() == ((1u << 1) | (1u << 16) | (1u << 17) | (3u << 18) | (2u << 24) | (1u << 28)));
        L1::reset();
        bench.verdict("channel 1 a capture of the falling edge, one in eight, eight samples, not yet enabled",
                      L1::channel(0, {.capture = true, .enable = false, .edge = LptimClockPolarity::falling,
                                      .divider = 3, .filter = LptimFilter::samples8}) &&
                          ccmr1() == ((1u << 0) | (1u << 2) | (3u << 8) | (3u << 12)));
        bench.verdict("and then an output active low, nothing left of the capture",
                      L1::channel(0, {.active_low = true}) && ccmr1() == ((1u << 1) | (1u << 2)));
        L1::reset();
        bench.verdict("refused: a third channel, a divider above eight, an edge that does not exist",
                      !L1::channel(2, {}) && !L1::channel(0, {.capture = true, .divider = 4}) &&
                          !L1::channel(0, {.capture = true, .edge = static_cast<LptimClockPolarity>(3)}) &&
                          ccmr1() == 0u);
        bench.verdict("refused: WAVPOL where the channels have a polarity of their own",
                      !L1::configure({.output_inverted = true}));
        const bool taken = L1::configure({.capture2 = Desk::capture_lse});
        bench.verdict("CFGR2: the internal capture's code, and refused on the instance without it",
                      taken && L1::regs().CFGR2 == (uint32_t{C::capture2_code(Desk::capture_lse)} << 20) &&
                          !L2::config_valid({.capture2 = Desk::capture_lse}));

        // Each compare value its own register, and each write its own flag.
        L1::reset();
        (void)L1::configure({});
        L1::enable();
        const bool first = L1::set_arr(0xFFFF) && L1::wait_arr_ok() && L1::set_compare(0, 0x1111) && L1::wait_cmp_ok(0);
        const bool alone = L1::cmp_ok(0) && !L1::cmp_ok(1);
        const bool second = L1::set_compare(1, 0x2222) && L1::wait_cmp_ok(1);
        bench.verdict("two compare values, two registers, two flags",
                      first && alone && second && L1::cmp_ok(1) && L1::compare(0) == 0x1111u &&
                          L1::compare(1) == 0x2222u && !L1::set_compare(2, 1));
        L1::clear_flags(Flag::all);
        bench.verdict("the repetition value stored, and its flag",
                      !L1::rep_ok() && L1::set_repetition(0x5A) && L1::wait_rep_ok() && L1::rep_ok() &&
                          static_cast<uint32_t>(L1::regs().RCR) == 0x5Au);
        L1::reset();
        bench.verdict("the repetition value refused while disabled", !L1::set_repetition(1));
        L1::release();

        if constexpr (Desk::plain != 0u) {
            using P = LptimV2a<C, Desk::plain>;
            P::init();
            P::kernel_clock(Kernel::pclk);
            const bool none = P::channels == 0u && !P::channel(0, {}) && !P::configure({.encoder = true}) &&
                              !P::configure({.capture2 = Desk::capture_lse});
            const bool inverts = P::configure({.output_inverted = true}) && P::regs().CFGR == (1u << 21);
            P::enable();
            bench.verdict("an instance without channels: one compare value, WAVPOL, neither encoder nor capture",
                          none && inverts && P::set_arr(100) && P::wait_arr_ok() && P::set_compare(0, 50) &&
                              P::wait_cmp_ok(0) && !P::set_compare(1, 50) && !P::interrupts(Flag::cc2, true) &&
                              !P::interrupts(Flag::up, true));
            P::release();
        } else {
            bench.skip("every instance of this chip has channels");
        }
    }

    static void enables() {
        auto& bench = Desk::bench;
        if (!on_lse_first()) {
            return;
        }
        (void)L1::configure({});
        const bool before = L1::interrupts(Flag::arrm, true);
        L1::enable();
        const uint32_t late = slack();
        const uint32_t t0 = now();
        const bool stored = L1::interrupts(Flag::arrm | Flag::ue, true);
        const bool soon = L1::dier_ok();
        const bool landed = L1::wait_dier_ok();
        const uint32_t took = now() - t0;
        bench.verdict("the enables refused while disabled, and stored while enabled",
                      !before && stored && L1::interrupts() == (Flag::arrm | Flag::ue));
        // The chapter gives no figure for this path. The time printed is that of
        // the first store after ENABLE, so the enable's two counter clocks
        // (48.4.13) are in it; the driver's bound is what it must stay under.
        bench.verdict("DIEROK rises when the write has landed", !soon && landed && L1::dier_ok() && took >= lse(2));
        say("DIEROK after ", periods(took), " periods of the crystal (", took, " cycles, a look ", late / 2u, ")");
        const bool off = L1::interrupts(Flag::arrm, false);
        const bool cleared = !L1::dier_ok();
        bench.verdict("one enable taken away, the other kept, the flag cleared before the store",
                      off && cleared && L1::wait_dier_ok() && L1::interrupts() == Flag::ue);
        bench.verdict("refused: an enable that does not exist", !L1::interrupts(Flag::dierok, true) &&
                                                                    L1::interrupts() == Flag::ue);
        const bool added = L1::interrupts(Flag::arrm, true) && L1::wait_dier_ok();
        bench.verdict("one enable added, the other kept", added && L1::interrupts() == (Flag::arrm | Flag::ue));
        // A bring-up that returned before its enables had landed would leave a
        // DIEROK to rise by itself, and a write on the way under the program's next.
        (void)on_lse_first();
        const bool came_up = lptim_bring_up<L1>({}, Flag::arrm, 39);
        pause(lse(12));
        bench.verdict("the bring-up returns when its enables have landed", came_up && !L1::dier_ok());
        L1::release();
    }
    static bool on_lse_first() { return Parts::template on_lse<L1>(); }

    // =============================================================================
    // the encoder's filter
    // =============================================================================

    static void encoder() {
        Parts::encoder();
        auto& bench = Desk::bench;
        using In1 = typename Parts::In1;
        using In2 = typename Parts::In2;
        pull(As<In1>{}, false);
        pull(As<In2>{}, false);
        settle();
        if (!on_lse_first()) {
            return;
        }
        // Eight equal samples of the crystal. A pulse of two periods on Input1
        // alone, had it been seen, is one count up and one down, and DOWN.
        using Encoder = LptimV2aEncoder<L1>;
        const bool ok = Encoder::setup(99, LptimClockPolarity::both, LptimFilter::samples8);
        pause(lse(12));
        for (uint8_t i = 0; i < 3u; ++i) {
            pull(As<In1>{}, true);
            pause(lse(2));
            pull(As<In1>{}, false);
            pause(lse(12));
        }
        const bool deaf = !Encoder::went_down() && Encoder::position() == uint16_t{0};
        uint8_t at = 0;
        for (uint8_t i = 0; i < 4u; ++i) {
            Parts::quadrature(at, true);
            pause(lse(12));
        }
        bench.verdict("the encoder's filter: short pulses unseen, four slow steps counted",
                      ok && deaf && Encoder::position() == uint16_t{4});
        In1::release();
        In2::release();
        L1::release();
    }

    // =============================================================================
    // the captures
    // =============================================================================

    /// The sum of `n` intervals of channel 2's captures, and whether one was
    /// lost.
    template <class Cap>
    static uint32_t sum(uint32_t n, bool& ok) {
        L1::clear_flags(Cap::overcapture_flag);
        uint32_t total = 0;
        for (uint32_t got = 0; got <= n; ++got) {
            if (!wait([] { return (L1::status() & Cap::flag) != 0u; }, Parts::us(2'000))) {
                ok = false;
                return 0;
            }
            const std::optional<uint16_t> d = Cap::interval();
            ok = ok && d.has_value() == (got != 0u);
            total += d.value_or(0);
        }
        ok = ok && (L1::status() & Cap::overcapture_flag) == 0u;
        return total;
    }

    static void internal_captures() {
        auto& bench = Desk::bench;
        using Cap = LptimV2aCapture<L1, 1>;
        struct Leg {
            typename C::Capture2Source source;
            uint8_t divider;
            uint32_t slowest;   // hertz
            uint32_t fastest;
        };
        // The crystal against a core clock that may come from an RC (within
        // 2 %), and the LSI by its data sheets' 29.5 to 34 kHz.
        static constexpr Leg legs[]{{Desk::capture_lse, 0, 32'113, 33'423},
                                    {Desk::capture_lse, 2, 32'113, 33'423},
                                    {Desk::capture_lsi, 0, 29'500, 34'000},
                                    {Desk::capture_lsi, 1, 29'500, 34'000}};
        const bool lse_up = Desk::lse_up();
        const bool lsi_up = Desk::lsi_up();
        for (const Leg& leg : legs) {
            if (!(leg.source == Desk::capture_lse ? lse_up : lsi_up)) {
                bench.verdict("the oscillator to capture runs", false);
                continue;
            }
            L1::init();
            L1::kernel_clock(Kernel::pclk);
            // A sixteenth of the bus clock: 122 counts a period at 64 MHz, and
            // 1000 at 250 MHz; four periods stay inside 16 bits.
            bool ok = Cap::setup(LptimPrescaler::div16, leg.source, leg.divider);
            const uint32_t counts = sum<Cap>(32, ok);
            Cap::restart();
            bool again = true;
            (void)sum<Cap>(2, again);
            const uint64_t clocks = uint64_t{32} * hz << leg.divider;
            // A count more or less at the two ends.
            const uint32_t least = static_cast<uint32_t>(clocks / 16u / leg.fastest) - 1u;
            const uint32_t most = static_cast<uint32_t>(clocks / 16u / leg.slowest) + 2u;
            say(leg.source == Desk::capture_lse ? "the crystal" : "the internal oscillator", ", one edge in ",
                1u << leg.divider);
            bench.verdict("no capture missed or taken twice", ok);
            bench.verdict("the first one after a setup or a restart has no interval", ok && again);
            bench.within("32 intervals", counts, least, most, "counts");
        }
        L1::release();
    }

    static constexpr uint8_t ch = Desk::out_channel;

    /// The capture's pad moved to `level`, held `hold` cycles; what the counter
    /// said just before and just after the move.
    static void flip(bool level, uint16_t& before, uint16_t& after, uint32_t hold) {
        before = L1::count().value_or(0);
        pull(As<Out>{}, level);
        settle();
        after = L1::count().value_or(0);
        pause(hold);
    }

    static void pad_capture() {
        auto& bench = Desk::bench;
        using Cap = LptimV2aCapture<L1, ch>;
        if (!Desk::lse_up()) {
            bench.verdict("the 32.768 kHz crystal runs", false);
            return;
        }
        uint16_t b = 0, a = 0;

        // The edges, each alone.
        struct Leg {
            LptimClockPolarity edge;
            bool rising;
            bool falling;
        };
        static constexpr Leg legs[]{{LptimClockPolarity::rising, true, false},
                                    {LptimClockPolarity::falling, false, true},
                                    {LptimClockPolarity::both, true, true}};
        bool edges = true;
        for (const Leg& leg : legs) {
            pull(As<Out>{}, false);
            settle();
            (void)Parts::template on_lse<L1>();
            edges = Cap::setup(LptimPrescaler::div1, C::Capture2Source::pad, 0, leg.edge) && edges;
            pause(lse(10));
            (void)L1::clear_flags(Cap::flag);
            for (const bool level : {true, false}) {
                flip(level, b, a, lse(6));
                edges = edges && up<L1>(Cap::flag) == (level ? leg.rising : leg.falling);
                (void)L1::compare(ch);
                edges = edges && !up<L1>(Cap::flag);
            }
        }
        bench.verdict("a capture on its own edges alone, its flag cleared by reading it", edges);

        // Table 541: what is captured is the count at the edge plus an offset
        // that grows with the filter.
        static constexpr uint8_t offsets[]{2, 7, 9, 13};
        for (uint8_t f = 0; f < 4u; ++f) {
            pull(As<Out>{}, false);
            settle();
            (void)Parts::template on_lse<L1>();
            bool ok = Cap::setup(LptimPrescaler::div1, C::Capture2Source::pad, 0, LptimClockPolarity::rising,
                                 static_cast<LptimFilter>(f));
            pause(lse(24));
            flip(true, b, a, lse(24));
            ok = ok && up<L1>(Cap::flag);
            const uint16_t taken = L1::compare(ch);
            say("filter ", f, ": captured ", taken, ", the edge between ", b, " and ", a);
            // A count for the place of the edge in a period.
            bench.verdict("the captured count is the edge's plus the chapter's offset",
                          ok && taken >= b + offsets[f] && taken <= a + offsets[f] + 1u);
        }

        // One capture in two edges, the overcapture, the filter.
        pull(As<Out>{}, false);
        settle();
        (void)Parts::template on_lse<L1>();
        bool ok = Cap::setup(LptimPrescaler::div1, C::Capture2Source::pad, 1);
        pause(lse(10));
        flip(true, b, a, lse(6));
        const bool none = !up<L1>(Cap::flag);
        flip(false, b, a, lse(6));
        flip(true, b, a, lse(6));
        const bool one = up<L1>(Cap::flag) && !up<L1>(Cap::overcapture_flag);
        flip(false, b, a, lse(6));
        flip(true, b, a, lse(6));
        flip(false, b, a, lse(6));
        flip(true, b, a, lse(6));
        bench.verdict("one capture in two edges, and the overcapture flag when the last was not read",
                      ok && none && one && up<L1>(Cap::overcapture_flag));

        pull(As<Out>{}, false);
        settle();
        (void)Parts::template on_lse<L1>();
        ok = Cap::setup(LptimPrescaler::div1, C::Capture2Source::pad, 0, LptimClockPolarity::rising,
                        LptimFilter::samples8);
        pause(lse(24));
        for (uint8_t i = 0; i < 3u; ++i) {
            flip(true, b, a, 0);
            flip(false, b, a, lse(12));
        }
        const bool deaf = !up<L1>(Cap::flag);
        flip(true, b, a, lse(24));
        bench.verdict("the capture's filter: short pulses unseen, a long one captured", ok && deaf && up<L1>(Cap::flag));
        Out::release();
        L1::release();
    }

    // =============================================================================
    // the repetition counter
    // =============================================================================

    /// The periods and the updates in `counts` periods of the crystal.
    static void ends_in(uint32_t counts, uint32_t& laps, uint32_t& updates) {
        laps = updates = 0;
        const uint32_t t0 = now();
        while (now() - t0 < lse(counts)) {
            const uint32_t s = L1::status() & (Flag::arrm | Flag::ue);
            if (s != 0u) {
                L1::clear_flags(s);
                laps += (s & Flag::arrm) != 0u;
                updates += (s & Flag::ue) != 0u;
            }
            Desk::idle();
        }
    }

    static void repetition() {
        auto& bench = Desk::bench;
        if (!on_lse_first()) {
            return;
        }
        uint32_t laps = 0, updates = 0;
        bool ok = V::template bring_up<L1>({}, 0u, 9, 4) && L1::set_repetition(2) && L1::wait_rep_ok() &&
                  L1::start_single();
        ends_in(80, laps, updates);
        bench.equals("one shot of three repetitions: periods", ok ? laps : 0u, 3u);
        bench.equals("and updates", updates, 1u);
        bench.verdict("the counter stopped at zero", L1::count() == uint16_t{0});

        // Continuous: the first update ends the third period, 30 counts after
        // the start, so 94 counts see three of them and nine periods.
        (void)L1::start_continuous();
        ends_in(100, laps, updates);
        bench.equals("continuous: periods", laps, 9u);
        bench.equals("and updates", updates, 3u);

        // With the preload, a new period waits for the update and not for the end
        // of a period.
        (void)on_lse_first();
        ok = V::template bring_up<L1>({.preload = true}, 0u, 9, 4) && L1::set_repetition(2) && L1::wait_rep_ok() &&
             L1::start_continuous();
        uint32_t t0 = 0, t1 = 0, t2 = 0;
        ok = seen<L1>(Flag::ue, lse(60), t0) && ok;
        ok = L1::set_arr(19) && ok;
        ok = seen<L1>(Flag::ue, lse(100), t1) && ok;
        ok = seen<L1>(Flag::ue, lse(100), t2) && ok;
        bench.equals("the three periods under way", ok ? periods(t1 - t0) : 0u, 30u, "counts");
        bench.equals("the three after the update", periods(t2 - t1), 60u, "counts");
        L1::release();
    }

    // =============================================================================
    // the interrupts of this version alone
    // =============================================================================

    static void interrupts() {
        Parts::interrupts();
        auto& bench = Desk::bench;
        if (!on_lse_first()) {
            return;
        }
        // The update, and the repetition's write; polled flags first, so the
        // vector comes after the bring-up.
        bool ok = V::template bring_up<L1>({}, Flag::ue | Flag::repok, 9, 4);
        watch();
        pause(lse(6));
        entries_ = 0;
        served_ = 0;
        ok = L1::set_repetition(1) && ok;
        pause(lse(8));
        const bool rep = entries_ == 1u && served_ == Flag::repok;
        entries_ = 0;
        served_ = 0;
        ok = L1::start_continuous() && ok;
        // Updates every 20 counts, the first some 24 periods after the store.
        pause(lse(94));
        const uint32_t n = entries_;
        bench.verdict("REPOK: one entry for the write", ok && rep);
        bench.verdict("the update: one entry every second period", n == 4u && served_ == Flag::ue);
        C::Interrupts::disable(L1::irq());

        // The compare's flag rises in every period, its interrupt not enabled.
        (void)on_lse_first();
        ok = V::template bring_up<L1>({}, Flag::arrm, 39, 9);
        watch();
        entries_ = 0;
        ok = L1::start_continuous() && ok;
        const bool twice = wait([] { return entries_ == 2u; }, lse(120));
        bench.verdict("the handler leaves a flag whose interrupt is not enabled", ok && twice && up<L1>(match));
        C::Interrupts::disable(L1::irq());

        // The capture and the overcapture: the pad moved twice before the flag
        // is served cannot be, so the overcapture is provoked with the
        // capture's own enable clear.
        using Cap = LptimV2aCapture<L1, ch>;
        pull(As<Out>{}, false);
        settle();
        (void)on_lse_first();
        ok = Cap::setup(LptimPrescaler::div1);
        ok = L1::interrupts(Cap::overcapture_flag, true) && L1::wait_dier_ok() && ok;
        watch();
        for (uint8_t i = 0; i < 2u; ++i) {
            pull(As<Out>{}, true);
            pause(lse(6));
            pull(As<Out>{}, false);
            pause(lse(6));
        }
        const bool over = entries_ == 1u && served_ == Cap::overcapture_flag;
        (void)L1::compare(ch);
        ok = L1::interrupts(Cap::flag, true) && L1::wait_dier_ok() && ok;
        entries_ = 0;
        served_ = 0;
        pull(As<Out>{}, true);
        pause(lse(6));
        bench.verdict("the overcapture and the capture: one entry each",
                      ok && over && entries_ == 1u && served_ == Cap::flag);
        C::Interrupts::disable(L1::irq());
        Out::release();
        L1::release();
    }
};

} // namespace brio
