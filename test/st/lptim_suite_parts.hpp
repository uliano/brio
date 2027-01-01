/*
 * lptim_suite_parts.hpp
 *
 * The letters that ST's low-power timers, versions 1b and 2a, are judged by
 * alike: everything the two chapters say in the same words (RM0444 ch. 26,
 * RM0440 ch. 33, RM0481 ch. 48). Each version's suite
 * (test/st/lptim_v1b_suite.hpp, test/st/lptim_v2a_suite.hpp) registers them
 * and adds its own. They run on the block's model and on a chip, through the
 * program's own names for the driver, and need no wire: an input is walked
 * by its pad's own pull, an output is read back on its own pad.
 *
 * TIME. The kernel clock of nearly every letter is the 32.768 kHz crystal,
 * and the letters measure in its periods, with the desk's cycle counter:
 * a period is hundreds of register accesses long on a chip, so an event's
 * place in it is known and a duration rounds to the right whole number
 * of periods. Where a bound is not a whole number the text beside it derives
 * it; `slack()` is one turn of the loop that looks, measured on the spot.
 *
 * WHAT THE DESK SAYS, beside test/st/desk.hpp's part:
 *
 *   Chip               the table of the block's version
 *   timer              the instance most letters use: it has the encoder and
 *                      the pads below
 *   other              a second instance, or 0 where the chip has one
 *   Instances          every instance the chip has, a
 *                      std::integer_sequence<uint8_t, ...>
 *   in1, in2, out      pads of `timer`, free of any other driver
 *   has_etr, etr_timer, etr    a pad for the external trigger, and whose it is
 *   pull_up, pull_down the pulls' names
 *   lse_up(), lsi_up() start the oscillator and wait for it: whether it runs
 *
 * `V` is the version's own spelling of what differs (LptimV2aVerbs in
 * lptim_v2a_suite.hpp).
 */

#pragma once

#include <stdint.h>

#include <optional>
#include <utility>

#include "st/lptim_common.hpp"
#include "suite_tools.hpp"

namespace brio {

template <typename Desk, typename V>
class LptimParts : protected SuiteTools<Desk> {
protected:
    using Tools = SuiteTools<Desk>;
    using Tools::say, Tools::wait, Tools::pause, Tools::settle, Tools::us;
    using C = typename Desk::Chip;
    using Regs = typename C::Regs;
    using Kernel = typename C::Clock;
    using L1 = typename V::template Timer<Desk::timer>;
    static constexpr bool alone = Desk::other == 0u;
    /// The second instance, or the first again.
    using L2 = typename V::template Timer<alone ? Desk::timer : Desk::other>;
    using Config = typename L1::Config;
    using Flag = typename V::Flag;
    using In1 = StLptimPad<C, Desk::in1>;
    using In2 = StLptimPad<C, Desk::in2>;
    using Out = StLptimPad<C, Desk::out>;

    static constexpr uint32_t hz = Desk::Clock::hz;
    static constexpr uint32_t match = V::match;
    static constexpr uint32_t compare_ok = V::compare_ok;

    // ---- time ------------------------------------------------------------------------

    static uint32_t now() { return Desk::cycles(); }
    /// Cycles of `n` periods of the crystal, and the whole number of periods
    /// nearest to a time.
    static constexpr uint32_t lse(uint32_t n) { return static_cast<uint32_t>(uint64_t{n} * hz / 32'768u); }
    static constexpr uint32_t periods(uint32_t cycles) {
        return static_cast<uint32_t>((uint64_t{cycles} * 32'768u + hz / 2u) / hz);
    }
    /// The longest a look at a flag comes late: twice the slowest of sixteen
    /// turns of the waiting loop.
    static uint32_t slack() {
        uint32_t most = 0;
        for (uint8_t i = 0; i < 16u; ++i) {
            const uint32_t t0 = now();
            (void)L1::status();
            Desk::idle();
            const uint32_t turn = now() - t0;
            most = turn > most ? turn : most;
        }
        return 2u * most;
    }
    /// Wait for a flag of L, clear it, and say when it was seen.
    template <class L>
    static bool seen(uint32_t flag, uint32_t limit, uint32_t& at) {
        const bool came = wait([flag] { return (L::status() & flag) != 0u; }, limit);
        at = now();
        (void)L::clear_flags(flag);
        return came;
    }
    template <class L>
    static bool up(uint32_t flag) {
        return (L::status() & flag) != 0u;
    }
    /// The output's edge to `level`, and when.
    static bool edge(bool level, uint32_t limit, uint32_t& at) {
        const bool came = wait([level] { return Out::pin::read() == level; }, limit);
        at = now();
        return came;
    }

    /// The timer reset, on the crystal. False, said, when the crystal does not
    /// run.
    template <class L>
    static bool on_lse() {
        if (!Desk::lse_up()) {
            Desk::bench.verdict("the 32.768 kHz crystal runs", false);
            return false;
        }
        L::init();
        L::kernel_clock(Kernel::lse);
        return true;
    }

    static void pull(auto pad, bool high) { decltype(pad)::type::claim_input(high ? Desk::pull_up : Desk::pull_down); }
    template <class P>
    struct As {
        using type = P;
    };

    // =============================================================================
    // the registers, the refusals and what stands around the block
    // =============================================================================

    /// Every register of the description at its reset value.
    template <class L>
    static bool at_reset() {
        auto* const word = reinterpret_cast<typename C::Word*>(&L::regs());
        bool all = true;
        for (uint8_t i = 0; i < Regs::block.register_count; ++i) {
            const Register& r = Regs::block.registers[i];
            const uint32_t held = word[r.offset / 4u];
            if (held != r.reset) {
                say(r.name, " reads ", hex(held));
                all = false;
            }
        }
        return all;
    }

    static bool refused(const Config& c) { return !L1::configure(c) && static_cast<uint32_t>(L1::regs().CFGR) == 0u; }
    static bool holds(const Config& c, uint32_t cfgr) {
        const bool taken = L1::configure(c);
        const uint32_t held = L1::regs().CFGR;
        if (!taken || held != cfgr) {
            say("CFGR ", hex(held), " where the chapter gives ", hex(cfgr));
        }
        L1::reset();
        return taken && held == cfgr;
    }

    static void registers() {
        auto& bench = Desk::bench;
        L1::init();
        L1::kernel_clock(Kernel::pclk);
        bench.verdict("every register at its reset value after init()", at_reset<L1>());

        // The fields, their places written out from 26.7.4 / 48.7.10.
        using T = typename C::Trigger;
        bench.verdict("CFGR: the clock's edge and filters, the trigger, the prescaler",
                      holds({.prescaler = LptimPrescaler::div8,
                             .clock_polarity = LptimClockPolarity::falling,
                             .clock_filter = LptimFilter::samples4,
                             .trigger_filter = LptimFilter::samples8,
                             .trigger = V::alarm,
                             .trigger_edge = LptimTriggerEdge::both},
                            (1u << 1) | (2u << 3) | (3u << 6) | (3u << 9) | (1u << 13) | (3u << 17)));
        bench.verdict("CFGR: the time-out, the waveform, the preload",
                      holds({.timeout = true, .waveform = LptimWaveform::set_once, .preload = true},
                            (1u << 19) | (1u << 20) | (1u << 22)));
        bench.verdict("CFGR: Input1 as the clock", holds({.clock = LptimClockSource::external_input1}, 1u << 0));
        bench.verdict("CFGR: Input1 sampled", holds({.count_external = true}, 1u << 23));
        bench.verdict("CFGR: the encoder on both edges",
                      holds({.clock_polarity = LptimClockPolarity::both, .encoder = true}, (2u << 1) | (1u << 24)));

        bench.verdict("refused: CKPOL = 11, which is not allowed",
                      refused({.clock_polarity = static_cast<LptimClockPolarity>(3)}));
        bench.verdict("refused: both edges of an external clock",
                      refused({.clock = LptimClockSource::external_input1, .clock_polarity = LptimClockPolarity::both}));
        bench.verdict("refused: Input1 sampled by a divided clock",
                      refused({.count_external = true, .prescaler = LptimPrescaler::div2}));
        bench.verdict("refused: the encoder on a divided clock, or on an external one",
                      refused({.prescaler = LptimPrescaler::div2, .encoder = true}) &&
                          refused({.clock = LptimClockSource::external_input1, .encoder = true}));
        if constexpr (!alone) {
            bench.verdict("a trigger the instance has not got: refused when one is asked for, no matter when none is",
                          !L2::config_valid({.trigger = V::not_on_other, .trigger_edge = LptimTriggerEdge::rising}) &&
                              L2::config_valid({.trigger = V::not_on_other}) &&
                              L1::config_valid({.trigger = T::etr_pad, .trigger_edge = LptimTriggerEdge::rising}));
        } else {
            bench.verdict("the pad's trigger taken",
                          L1::config_valid({.trigger = T::etr_pad, .trigger_edge = LptimTriggerEdge::rising}));
        }

        bench.verdict("refused while disabled: the autoreload, the compare, both starts, both counter resets",
                      !L1::set_arr(5) && !V::template set_compare<L1>(5) && !L1::start_continuous() &&
                          !L1::start_single() && !L1::reset_count() && !L1::reset_on_read(true) && !L1::enabled() &&
                          at_reset<L1>());
        L1::enable();
        bench.verdict("ENABLE set, and a configuration refused from then on",
                      L1::enabled() && refused({.prescaler = LptimPrescaler::div2}));
        const bool wrote = L1::set_arr(0x1234) && L1::wait_arr_ok() && V::template set_compare<L1>(0x0123) &&
                           V::template wait_compare<L1>();
        bench.verdict("the autoreload and the compare read back, each with its flag",
                      wrote && L1::arr() == 0x1234u && V::template compare<L1>() == 0x0123u && L1::arr_ok() &&
                          up<L1>(Flag::arrok) && up<L1>(compare_ok));
        (void)L1::clear_flags(Flag::arrok);
        bench.verdict("a flag cleared alone", !up<L1>(Flag::arrok) && up<L1>(compare_ok) && !L1::arr_ok());
        L1::disable();
        bench.verdict("disable() leaves the block as after a reset, its clock open", at_reset<L1>() && L1::bus_clock());

        bool clocks = true;
        for (const Kernel k : {Kernel::lsi, Kernel::lse, Kernel::pclk}) {
            L1::kernel_clock(k);
            clocks = clocks && L1::kernel_clock() == k;
        }
        if constexpr (requires { Kernel::hsi16; }) {
            L1::kernel_clock(Kernel::hsi16);
            clocks = clocks && L1::kernel_clock() == Kernel::hsi16;
            L1::kernel_clock(Kernel::pclk);
        }
        bench.verdict("the kernel clock's selection reads back", clocks && L1::kernel_clock_running());

        const bool woke = L1::wake_line();
        const bool off = L1::wake_line(false) && !L1::wake_line();
        const bool on = L1::wake_line(true) && L1::wake_line();
        (void)L1::wake_line(woke);
        bench.verdict("the wake line masked and unmasked", off && on);
        (void)L1::configure({.prescaler = LptimPrescaler::div2});
        L1::enable();
        L1::release();
        const bool closed = !L1::bus_clock();
        L1::bus_clock(true);
        bench.verdict("release() resets the block and closes the bus clock", closed && at_reset<L1>());
        L1::bus_clock(false);
    }

    // =============================================================================
    // the handshakes and the two resets of the counter, on the crystal
    // =============================================================================

    static void handshakes() {
        auto& bench = Desk::bench;
        if (!on_lse<L1>()) {
            return;
        }
        (void)L1::configure({});
        L1::enable();
        const uint32_t late = slack();

        // The first store waits for the enable too, two counter clocks (26.4.13,
        // 48.4.13): it is not timed.
        const bool ready = L1::set_arr(0xFFFE) && L1::wait_arr_ok();
        (void)L1::clear_flags(Flag::arrok);
        // Three kernel clocks (48.4.16, 26.4.14's figure for the same
        // synchronizer) and the store's place in a period: two to four.
        uint32_t t0 = now();
        (void)L1::set_arr(0xFFFF);
        const bool soon = L1::arr_ok();
        const bool arr = L1::wait_arr_ok();
        bench.within("ARROK after the store of ARR", now() - t0, lse(2), lse(4) + late, "cycles");
        t0 = now();
        (void)V::template set_compare<L1>(100);
        const bool cmp = V::template wait_compare<L1>();
        bench.within("the compare's flag after its store", now() - t0, lse(2), lse(4) + late, "cycles");
        bench.verdict("each flag stood only once its write had landed", ready && !soon && arr && cmp);

        // 26.4.7, 48.4.7: three kernel clocks from CNTSTRT to the counter's start,
        // and its first count one period later.
        t0 = now();
        (void)L1::start_continuous();
        const bool moved = wait([] { return L1::count_raw() != 0u; }, lse(20));
        bench.within("the first count after CNTSTRT", now() - t0, lse(3), lse(5) + late, "cycles");

        // COUNTRST: pending for three kernel clocks, then the counter at zero.
        (void)wait([] { return L1::count().value_or(0) >= 12u; }, lse(30));
        const bool taken = L1::reset_count();
        const bool pending = L1::count_reset_pending();
        const bool twice = L1::reset_count();
        const bool mixed = L1::reset_on_read(true);
        t0 = now();
        const bool landed = wait([] { return !L1::count_reset_pending(); }, lse(20));
        const uint32_t took = now() - t0;
        const uint16_t after = L1::count().value_or(0xFFFF);
        bench.verdict("COUNTRST taken once, and neither it nor RSTARE taken while it is pending",
                      moved && taken && pending && !twice && !mixed && !L1::reset_on_read());
        bench.at_most("COUNTRST pending", took, lse(4) + late, "cycles");
        // One count at most between the reset and the look, two for a double
        // read that waits for the next.
        bench.verdict("the counter back at zero", landed && after <= 2u);

        // RSTARE: the read gives the count and zeroes it.
        const bool armed = L1::reset_on_read(true);
        pause(lse(8));
        const uint16_t first = L1::count_raw();
        const uint16_t second = L1::count_raw();
        bench.verdict("RSTARE: a read of the counter resets it", armed && L1::reset_on_read() && first >= 7u && second <= 1u);
        // Neither start bit takes RSTARE away; the period is far too long to end.
        const bool stays = L1::start_single() && L1::reset_on_read() && L1::start_continuous() && L1::reset_on_read();
        const bool kept = !L1::reset_count() && stays;
        const bool cleared = L1::reset_on_read(false) && !L1::reset_on_read();
        const uint32_t mark = L1::count().value_or(0);
        pause(lse(8));
        bench.verdict("RSTARE kept by both starts, COUNTRST refused under it, and once it is taken away the counter runs on",
                      kept && cleared && L1::count().value_or(0) >= mark + 7u);
        L1::release();
    }

    // =============================================================================
    // the rate, for every prescaler and every instance
    // =============================================================================

    static constexpr LptimPrescaler prescalers[]{LptimPrescaler::div1,  LptimPrescaler::div2,  LptimPrescaler::div4,
                                                 LptimPrescaler::div8,  LptimPrescaler::div16, LptimPrescaler::div32,
                                                 LptimPrescaler::div64, LptimPrescaler::div128};

    /// Counts of a counter on the bus clock over a window of the core's
    /// counter, each end known between two looks at it: the counts times the
    /// divider lie between the shortest and the longest the window can have
    /// been, a count more or less.
    static bool bus_rate(LptimPrescaler p) {
        const uint32_t div = 1u << static_cast<uint8_t>(p);
        L1::init();
        L1::kernel_clock(Kernel::pclk);
        if (!V::template bring_up<L1>({.prescaler = p}, 0u, 0xFFFF, 0xFFFE) || !L1::start_continuous()) {
            return false;
        }
        pause(16u * div);
        const uint32_t a0 = now();
        const uint16_t n0 = L1::count_raw();
        const uint32_t a1 = now();
        pause(div <= 8u ? 20'000u : 256u * div);
        const uint32_t b0 = now();
        const uint16_t n1 = L1::count_raw();
        const uint32_t b1 = now();
        const uint32_t counted = uint32_t{static_cast<uint16_t>(n1 - n0)} * div;
        const bool ok = counted + div >= b0 - a1 && counted <= b1 - a0 + div;
        say("/", div, ": ", counted, " kernel clocks counted in ", b0 - a1, " to ", b1 - a0, " cycles");
        return ok;
    }

    /// 64 counts of the kernel clock `k`, from a change of the counter to the
    /// 64th after it.
    template <class L>
    static bool slow_rate(Kernel k, LptimPrescaler p, uint32_t& cycles) {
        L::init();
        L::kernel_clock(k);
        if (!V::template bring_up<L>({.prescaler = p}, 0u, 0xFFFF, 0xFFFE) || !L::start_continuous()) {
            return false;
        }
        const uint32_t count = lse(1u << static_cast<uint8_t>(p));
        const uint16_t c0 = L::count().value_or(0);
        (void)wait([c0] { return L::count().value_or(c0) != c0; }, 16u * count);
        const uint32_t t0 = now();
        const uint16_t c1 = L::count().value_or(0);
        const bool all = wait([c1] { return static_cast<uint16_t>(L::count().value_or(c1) - c1) >= 64u; }, 128u * count);
        cycles = now() - t0;
        L::release();
        return all;
    }

    /// The 16 MHz oscillator over 128, a count of 8 us, as bus_rate() does it:
    /// each end known between two looks at the core's counter, a count more or
    /// less, and two per cent for an oscillator that is not the core's.
    static bool hsi16_rate() {
        constexpr uint32_t count = static_cast<uint32_t>(uint64_t{128} * hz / 16'000'000u);
        L1::init();
        L1::kernel_clock(Kernel::hsi16);
        if (!V::template bring_up<L1>({.prescaler = LptimPrescaler::div128}, 0u, 0xFFFF, 0xFFFE) ||
            !L1::start_continuous()) {
            return false;
        }
        pause(16u * count);
        const uint32_t a0 = now();
        const std::optional<uint16_t> n0 = L1::count();
        const uint32_t a1 = now();
        pause(256u * count);
        const uint32_t b0 = now();
        const std::optional<uint16_t> n1 = L1::count();
        const uint32_t b1 = now();
        if (!n0 || !n1) {
            return false;
        }
        const uint32_t counted = uint32_t{static_cast<uint16_t>(*n1 - *n0)} * count;
        const uint32_t room = counted / 50u + count;
        say("the 16 MHz oscillator over 128: ", counted / count, " counts, ", counted, " cycles, in ", b0 - a1, " to ",
            b1 - a0);
        return counted + room >= b0 - a1 && counted <= b1 - a0 + room;
    }

    /// Two per cent for two oscillators, one of which may be an RC (the
    /// HSI16 of an STM32G0 is within 1.9 % over its range), and the two looks.
    static bool near(uint32_t cycles, uint32_t want) {
        const uint32_t room = want / 50u + slack();
        return cycles + room >= want && cycles <= want + room;
    }

    template <uint8_t n>
    static void instance_rate() {
        using L = typename V::template Timer<n>;
        L::init();
        L::kernel_clock(Kernel::lse);
        const bool fresh = at_reset<L>();
        uint32_t cycles = 0;
        const bool ran = slow_rate<L>(Kernel::lse, LptimPrescaler::div1, cycles);
        L1::init();
        say("LPTIM", n, ": 64 periods of the crystal in ", cycles, " cycles");
        Desk::bench.verdict("an instance of the chip: its registers, its reset, its clock on the crystal",
                            fresh && ran && near(cycles, lse(64)));
        L1::release();
    }

    static void rates() {
        auto& bench = Desk::bench;
        bool all = true;
        for (const LptimPrescaler p : prescalers) {
            all = bus_rate(p) && all;
        }
        bench.verdict("the counter counts the bus clock over each of the eight dividers", all);
        L1::release();

        if (!Desk::lse_up()) {
            bench.verdict("the 32.768 kHz crystal runs", false);
            return;
        }
        [&]<uint8_t... n>(std::integer_sequence<uint8_t, n...>) { (instance_rate<n>(), ...); }(
            typename Desk::Instances{});
        uint32_t cycles = 0;
        bool ran = slow_rate<L1>(Kernel::lse, LptimPrescaler::div4, cycles);
        L1::init();
        bench.verdict("the crystal over four", ran && near(cycles, lse(256)));
        if (Desk::lsi_up()) {
            ran = slow_rate<L2>(Kernel::lsi, LptimPrescaler::div1, cycles);
            L1::init();
            // The data sheets give the LSI 29.5 to 34 kHz over their ranges.
            const uint32_t late = slack();
            bench.verdict("the internal 32 kHz oscillator as the clock, inside 29.5 to 34 kHz",
                          ran && cycles + late >= static_cast<uint32_t>(uint64_t{64} * hz / 34'000u) &&
                              cycles <= static_cast<uint32_t>(uint64_t{64} * hz / 29'500u) + late);
        } else {
            bench.skip("the internal 32 kHz oscillator did not start");
        }
        if constexpr (requires { Kernel::hsi16; }) {
            if (Desk::hsi16_up()) {
                bench.verdict("the internal 16 MHz oscillator over 128", hsi16_rate());
            } else {
                bench.verdict("the internal 16 MHz oscillator runs", false);
            }
        }
        L1::release();
    }

    // =============================================================================
    // ARR and the compare rewritten under way
    // =============================================================================

    /// The two periods after a new ARR is stored at the start of one.
    static void rewritten_period(bool preload, uint32_t first, uint32_t then) {
        (void)on_lse<L1>();
        const bool ok = V::template bring_up<L1>({.preload = preload}, 0u, 39, 30) && L1::start_continuous();
        uint32_t t0 = 0, t1 = 0, t2 = 0;
        bool came = seen<L1>(Flag::arrm, lse(100), t0);
        (void)L1::clear_flags(Flag::arrok);
        const bool wrote = L1::set_arr(19) && L1::wait_arr_ok();
        came = seen<L1>(Flag::arrm, lse(100), t1) && came;
        came = seen<L1>(Flag::arrm, lse(100), t2) && came;
        Desk::bench.verdict(preload ? "with the preload:" : "without the preload:", " the writes landed",
                            ok && wrote && came && L1::arr() == 19u);
        Desk::bench.equals("the period under way, 40 counts long before", periods(t1 - t0), first, "counts");
        Desk::bench.equals("and the next", periods(t2 - t1), then, "counts");
    }
    /// The two matches after a new compare is stored at the start of a period.
    static void rewritten_compare(bool preload, uint32_t first) {
        (void)on_lse<L1>();
        const bool ok = V::template bring_up<L1>({.preload = preload}, 0u, 39, 30) && L1::start_continuous();
        uint32_t t0 = 0, t1 = 0, t2 = 0, t3 = 0;
        bool came = seen<L1>(Flag::arrm, lse(100), t0);
        (void)L1::clear_flags(match | compare_ok);
        const bool wrote = V::template set_compare<L1>(14) && V::template wait_compare<L1>();
        came = seen<L1>(match, lse(100), t1) && came;
        came = seen<L1>(Flag::arrm, lse(100), t2) && came;
        (void)L1::clear_flags(match);
        came = seen<L1>(match, lse(100), t3) && came;
        // Both flags rise one count after their event (26.4.10, 48.4.19), the
        // autoreload's where the counter is back at zero: a compare of c is
        // seen c + 1 counts after it.
        Desk::bench.equals(preload ? "with the preload, the match under way" : "without it, the match under way",
                           ok && wrote && came ? periods(t1 - t0) : 0u, first, "counts");
        Desk::bench.equals("and the one of the next period", periods(t3 - t2), 15u, "counts");
    }
    static void rewritten() {
        if (!Desk::lse_up()) {
            Desk::bench.verdict("the 32.768 kHz crystal runs", false);
            return;
        }
        rewritten_period(false, 20, 20);
        rewritten_period(true, 40, 20);
        rewritten_compare(false, 15);
        rewritten_compare(true, 31);
        L1::release();
    }

    // =============================================================================
    // the output
    // =============================================================================

    /// A whole period of the output, from a rise: how long it is high, and how
    /// long it all is.
    static bool wave(uint32_t& high, uint32_t& whole) {
        uint32_t t0 = 0, t1 = 0, t2 = 0;
        const bool came = edge(false, lse(200), t0) && edge(true, lse(200), t0) && edge(false, lse(200), t1) &&
                          edge(true, lse(200), t2);
        high = periods(t1 - t0);
        whole = periods(t2 - t0);
        return came;
    }

    static void output() {
        auto& bench = Desk::bench;
        if (!on_lse<L1>()) {
            return;
        }
        using Pwm = typename V::template Pwm<L1, 49>;
        Out::claim();
        uint32_t high = 0, whole = 0;

        bool ok = Pwm::setup();
        // The output is high while the counter is above the compare (26.4.10,
        // 48.4.19), so a duty of v counts out of ARR + 1 is compare = ARR - v.
        // A duty of zero is each version's own: the compare may not reach ARR.
        bench.verdict("the PWM set up, at the least duty", ok && Pwm::duty() == V::least_duty && Pwm::max == 49u);
        if (V::least_duty == 0u) {
            uint32_t t = 0;
            pause(lse(60));
            bench.verdict("which is no pulse at all", !Out::pin::read() && !edge(true, lse(120), t));
        } else {
            ok = wave(high, whole);
            bench.equals("which is high for", ok ? high : 0u, V::least_duty, "counts");
            bench.equals("in a period of", whole, 50u, "counts");
        }
        for (const uint16_t v : {uint16_t{12}, uint16_t{37}, uint16_t{49}}) {
            ok = Pwm::duty(v) && V::template wait_compare<L1>();
            pause(lse(60));
            ok = wave(high, whole) && ok;
            say("a duty of ", v, " of 49");
            bench.equals("high for", ok ? high : 0u, v, "counts");
            bench.equals("in a period of", whole, 50u, "counts");
            bench.equals("and the duty reads back", Pwm::duty(), v, "counts");
        }
        bench.verdict("a duty above the period is the longest one", Pwm::duty(200) && Pwm::duty() == 49u);

        // A duty written at the start of a period waits for its end: of 45 counts,
        // it would raise the output at the 5th, where the one of 12 does at the
        // 38th.
        ok = Pwm::duty(12) && V::template wait_compare<L1>();
        pause(lse(60));
        (void)L1::clear_flags(Flag::arrm);
        uint32_t t = 0;
        ok = seen<L1>(Flag::arrm, lse(60), t) && Pwm::duty(45) && ok;
        bench.verdict("a duty written under way waits for the next period",
                      ok && !Out::pin::read() && !edge(true, lse(25), t) && edge(true, lse(25), t));

        (void)on_lse<L1>();
        ok = Pwm::setup(LptimPrescaler::div1, true) && Pwm::duty(12) && V::template wait_compare<L1>();
        pause(lse(60));
        ok = wave(high, whole) && ok;
        bench.equals("the polarity inverted: high for", ok ? high : 0u, 38u, "counts");
        bench.equals("in the same period", whole, 50u, "counts");

        (void)on_lse<L1>();
        ok = Pwm::setup(LptimPrescaler::div2) && Pwm::duty(12) && V::template wait_compare<L1>();
        pause(lse(120));
        ok = wave(high, whole) && ok;
        bench.verdict("over a divider of two, each twice as long", ok && high == 24u && whole == 100u);

        // One pulse, and set-once: a compare of 9 in a period of 30 counts.
        for (const LptimWaveform w : {LptimWaveform::pwm_or_pulse, LptimWaveform::set_once}) {
            const bool once = w == LptimWaveform::set_once;
            (void)on_lse<L1>();
            ok = V::template bring_up<L1>({.waveform = w}, 0u, 29, 9, true);
            const bool low = !Out::pin::read();
            uint32_t t0 = 0, t1 = 0, t2 = 0;
            ok = L1::start_single() && ok;
            ok = edge(true, lse(60), t0) && ok;
            const bool fell = edge(false, lse(60), t1);
            const bool more = !once && edge(true, lse(90), t2);
            if (once) {
                bench.verdict("set-once: low before the start, and the level kept after the pulse",
                              ok && low && !fell && Out::pin::read());
            } else {
                bench.equals("one pulse: high for", ok && low && fell ? periods(t1 - t0) : 0u, 20u, "counts");
                bench.verdict("and no other", !more);
            }
            bench.verdict("the counter stopped at zero", L1::count() == uint16_t{0});
        }
        Out::release();
        L1::release();
    }

    // =============================================================================
    // one-shot and continuous, and from one to the other
    // =============================================================================

    /// Autoreload matches seen in `counts` periods of the crystal.
    static uint32_t laps_in(uint32_t counts) {
        uint32_t laps = 0;
        const uint32_t t0 = now();
        while (now() - t0 < lse(counts)) {
            if (up<L1>(Flag::arrm)) {
                (void)L1::clear_flags(Flag::arrm);
                ++laps;
            }
            Desk::idle();
        }
        return laps;
    }

    static void shots() {
        auto& bench = Desk::bench;
        if (!on_lse<L1>()) {
            return;
        }
        // Periods of 20 counts; a window of 90 holds four starts of one and a
        // half, whatever its phase, once the counter has begun.
        const bool ok = V::template bring_up<L1>({}, 0u, 19, 9) && L1::start_single();
        bench.equals("SNGSTRT: periods run", ok ? laps_in(90) : 0u, 1u);
        bench.verdict("the counter stopped at zero", L1::count() == uint16_t{0});
        (void)L1::start_single();
        bench.equals("SNGSTRT again: periods run", laps_in(90), 1u);
        (void)L1::start_continuous();
        bench.within("CNTSTRT after a one-shot has stopped: periods in 90 counts", laps_in(90), 4u, 5u);
        // The counter has run on while the line above was printed: the match
        // that stands is an old one, and the next may be about to come. So
        // the command goes in right after a fresh match, with 19 counts of
        // the period ahead and some three to cross in: that period ends, and
        // no other.
        uint32_t at = 0;
        (void)L1::clear_flags(Flag::arrm);
        const bool fresh = seen<L1>(Flag::arrm, lse(60), at);
        (void)L1::start_single();
        bench.equals("SNGSTRT under way: the periods that end", fresh ? laps_in(90) : 0u, 1u);
        bench.verdict("and the counter stops", L1::count() == uint16_t{0});
        (void)L1::start_single();
        pause(lse(10));
        (void)L1::start_continuous();
        bench.within("CNTSTRT during a one-shot: periods in 90 counts", laps_in(90), 4u, 5u);
        L1::release();
    }

    // =============================================================================
    // the external trigger, and the time-out it feeds
    // =============================================================================

    template <typename D>
    static void triggers() {
        auto& bench = D::bench;
        if constexpr (!D::has_etr) {
            bench.skip("no pad of this board reaches an external trigger");
        } else {
            using T = typename V::template Timer<D::etr_timer>;
            using Etr = StLptimPad<C, D::etr>;
            if (!on_lse<T>()) {
                return;
            }
            const As<Etr> etr{};
            struct Leg {
                LptimTriggerEdge edge;
                bool rising;
                bool falling;
            };
            constexpr Leg legs[]{{LptimTriggerEdge::rising, true, false},
                                 {LptimTriggerEdge::falling, false, true},
                                 {LptimTriggerEdge::both, true, true}};
            bool armed = true, only = true, started = true, ignored = true;
            for (const Leg& leg : legs) {
                for (const bool rise : {true, false}) {
                    pull(etr, !rise);
                    settle();
                    (void)on_lse<T>();
                    armed = V::template bring_up<T>({.trigger_edge = leg.edge}, 0u, 0xFFFF, 0xFFFE) &&
                            T::start_continuous() && armed;
                    pause(lse(12));
                    armed = armed && T::count() == uint16_t{0} && !up<T>(Flag::exttrig);
                    pull(etr, rise);
                    pause(lse(12));
                    const bool ran = T::count().value_or(0) >= 6u && up<T>(Flag::exttrig);
                    only = only && ran == (rise ? leg.rising : leg.falling);
                    started = started && (ran || T::count() == uint16_t{0});
                    if (ran) {
                        // Two more edges while it runs: one of them the trigger's.
                        (void)T::clear_flags(Flag::exttrig);
                        const uint16_t before = T::count().value_or(0);
                        pull(etr, !rise);
                        pause(lse(6));
                        pull(etr, rise);
                        pause(lse(6));
                        ignored = ignored && !up<T>(Flag::exttrig) && T::count().value_or(0) >= before + 11u;
                    }
                }
            }
            bench.verdict("a trigger selected: CNTSTRT arms the counter and does not start it", armed);
            bench.verdict("each choice of edges starts it on its own edges alone, EXTTRIG with it", only && started);
            bench.verdict("a trigger while the counter runs is ignored, EXTTRIG not set", ignored);

            // One-shot: each trigger one period. Then the filter: eight equal
            // samples, against pulses of two and of twelve periods.
            pull(etr, false);
            settle();
            (void)on_lse<T>();
            bool ok = V::template bring_up<T>({.trigger_edge = LptimTriggerEdge::rising}, 0u, 19, 9) && T::start_single();
            uint32_t t = 0;
            for (uint8_t i = 0; i < 2u; ++i) {
                pause(lse(8));
                pull(etr, true);
                ok = seen<T>(Flag::arrm, lse(60), t) && ok;
                pull(etr, false);
                pause(lse(40));
                ok = ok && !up<T>(Flag::arrm) && T::count() == uint16_t{0};
            }
            bench.verdict("SNGSTRT with a trigger: each edge runs one period", ok);

            (void)on_lse<T>();
            ok = V::template bring_up<T>({.trigger_filter = LptimFilter::samples8,
                                          .trigger_edge = LptimTriggerEdge::rising},
                                         0u, 0xFFFF, 0xFFFE) &&
                 T::start_continuous();
            for (uint8_t i = 0; i < 3u; ++i) {
                pause(lse(12));
                pull(etr, true);
                pause(lse(2));
                pull(etr, false);
            }
            pause(lse(12));
            const bool deaf = T::count() == uint16_t{0} && !up<T>(Flag::exttrig);
            pull(etr, true);
            pause(lse(24));
            bench.verdict("the trigger's filter: pulses of two samples out of eight pass unseen, a long one starts",
                          ok && deaf && T::count().value_or(0) >= 4u);
            pull(etr, false);
            settle();
            timeout<T>(etr);
            Etr::release();
            T::release();
        }
    }

    /// The compare is the time allowed; every trigger starts the count again.
    template <class T, typename P>
    static void timeout(P etr) {
        auto& bench = Desk::bench;
        (void)on_lse<T>();
        const bool ok = V::template timeout_up<T>(40);
        pause(lse(60));
        const bool waits = !up<T>(match) && T::count() == uint16_t{0};
        bool fed = true;
        uint32_t t0 = 0, t1 = 0;
        for (uint8_t i = 0; i < 5u; ++i) {
            pull(etr, true);
            t0 = now();
            pause(lse(10));
            pull(etr, false);
            pause(lse(10));
            fed = fed && !up<T>(match) && up<T>(Flag::exttrig);
            (void)T::clear_flags(Flag::exttrig);
        }
        const bool expired = seen<T>(match, lse(80), t1);
        bench.verdict("the time-out: nothing before the first trigger, nothing while triggers come in time",
                      ok && waits && fed);
        // Forty counts, the flag one after; two counter clocks of latency for
        // the trigger (26.4.7, 48.4.7), its place in a period, and one for the
        // sampling.
        bench.within("the match after the last trigger", expired ? periods(t1 - t0) : 0u, 41u, 45u, "counts");
    }

    // =============================================================================
    // Input1: the clock, or sampled
    // =============================================================================

    /// `n` pulses up and down on Input1, `hold` cycles a level.
    static void pulses(uint32_t n, uint32_t hold) {
        const As<In1> in1{};
        for (uint32_t i = 0; i < n; ++i) {
            pull(in1, true);
            pause(hold);
            pull(in1, false);
            pause(hold);
        }
    }

    static void edges() {
        auto& bench = Desk::bench;
        const As<In1> in1{};
        pull(in1, false);
        settle();
        const uint32_t hold = us(20);   // the pull's time (SuiteTools::settle())

        // 26.4.12, 48.4.12: "the first five active edges [...] are lost". The
        // input clocks the kernel logic too, so the setup may wait for nothing:
        // its answer is judged apart from the count.
        for (const LptimClockPolarity p : {LptimClockPolarity::rising, LptimClockPolarity::falling}) {
            L1::init();
            L1::kernel_clock(Kernel::pclk);
            const bool ok = V::template count_input<L1>(true, p, LptimFilter::none);
            const bool early = L1::arr_ok();
            bench.verdict("Input1 the clock: set up before its first edge", ok);
            pause(hold);
            pulses(20, hold);
            say("ARROK before the first edge: ", early ? "up" : "down", ", after the last: ", L1::arr_ok() ? "up" : "down");
            bench.equals(p == LptimClockPolarity::rising ? "Input1 the clock, 20 rising edges: counted"
                                                         : "Input1 the clock, 20 falling edges: counted",
                         L1::count_raw(), 15u);
        }
        for (const LptimClockPolarity p :
             {LptimClockPolarity::rising, LptimClockPolarity::falling, LptimClockPolarity::both}) {
            L1::init();
            L1::kernel_clock(Kernel::pclk);
            const bool ok = V::template count_input<L1>(false, p, LptimFilter::none);
            pause(hold);
            pulses(20, hold);
            bench.equals("Input1 sampled, 20 pulses: edges counted", ok ? L1::count_raw() : 0u,
                         p == LptimClockPolarity::both ? 40u : 20u);
        }

        if (!on_lse<L1>()) {
            return;
        }
        // Eight equal samples of the crystal: a pulse of two periods is none, one
        // of twelve is one.
        const bool ok = V::template count_input<L1>(false, LptimClockPolarity::rising, LptimFilter::samples8);
        pause(lse(12));
        for (uint8_t i = 0; i < 5u; ++i) {
            pull(in1, true);
            pause(lse(2));
            pull(in1, false);
            pause(lse(12));
        }
        const uint16_t none = L1::count_raw();
        pulses(5, lse(12));
        bench.verdict("the filter on Input1: five short pulses unseen, five long ones counted",
                      ok && none == 0u && L1::count() == uint16_t{5});
        In1::release();
        L1::release();
    }

    // =============================================================================
    // the encoder
    // =============================================================================

    /// One step of the quadrature: Input1 leads by a quarter when going forward.
    static void quadrature(uint8_t& at, bool forward) {
        at = static_cast<uint8_t>((at + (forward ? 1u : 3u)) & 3u);
        pull(As<In1>{}, at == 1u || at == 2u);
        pull(As<In2>{}, at >= 2u);
        settle();
    }

    static void encoder() {
        auto& bench = Desk::bench;
        struct Mode {
            LptimClockPolarity edges;
            uint16_t counts;   // for 32 steps, by table 144 (RM0444), table 540 (RM0481)
        };
        constexpr Mode modes[]{{LptimClockPolarity::rising, 16},
                               {LptimClockPolarity::falling, 16},
                               {LptimClockPolarity::both, 32}};
        bool forth = true, back = true, down = true, again = true, wraps = true, stopped = true;
        for (const Mode& m : modes) {
            uint8_t at = 0;
            pull(As<In1>{}, false);
            pull(As<In2>{}, false);
            settle();
            L1::init();
            L1::kernel_clock(Kernel::pclk);
            using Encoder = typename V::template Encoder<L1>;
            const bool ok = Encoder::setup(99, m.edges) && L1::interrupts() == 0u;
            settle();
            // Input1 rising with Input2 low counts up, by the table.
            for (uint8_t i = 0; i < 32u; ++i) {
                quadrature(at, true);
            }
            const uint16_t there = Encoder::position().value_or(0xFFFF);
            forth = forth && ok && there == m.counts;
            (void)L1::clear_flags(Flag::up | Flag::down);
            for (uint8_t i = 0; i < 32u; ++i) {
                quadrature(at, false);
            }
            back = back && Encoder::position() == uint16_t{0};
            down = down && Encoder::went_down() && !Encoder::went_up();
            for (uint8_t i = 0; i < 32u; ++i) {
                quadrature(at, false);
            }
            wraps = wraps && Encoder::position() == static_cast<uint16_t>(100u - m.counts);
            (void)L1::clear_flags(Flag::up | Flag::down);
            for (uint8_t i = 0; i < 32u; ++i) {
                quadrature(at, true);
            }
            again = again && Encoder::position() == uint16_t{0} && Encoder::went_up() && !Encoder::went_down();
            say(static_cast<uint32_t>(m.counts), " counts for 32 steps: forward gave ", there);
            Encoder::stop();
            stopped = stopped && !L1::enabled();
        }
        bench.verdict("each sub-mode counts what the table gives, forward", forth);
        bench.verdict("and back to where it was", back);
        bench.verdict("below zero the count goes on from ARR", wraps);
        bench.verdict("DOWN at the change of direction, and UP at the next", down && again);
        bench.verdict("stopped", stopped);
        In1::release();
        In2::release();
        L1::release();
    }

    // =============================================================================
    // the interrupts
    // =============================================================================

    static inline volatile uint32_t entries_ = 0;
    static inline volatile uint32_t served_ = 0;
    static inline volatile bool counting_ = false;

    /// The body the program binds to `timer`'s vector.
    static uint32_t body() {
        entries_ = entries_ + 1u;
        const uint32_t s = counting_ ? V::template Counter<L1>::isr() : L1::isr();
        served_ = served_ | s;
        return s;
    }
    static void watch() {
        entries_ = 0;
        served_ = 0;
        Desk::clear_pending(L1::irq());
        C::Interrupts::enable(L1::irq());
    }

    /// Five periods of 20 counts with one interrupt enabled: five entries for
    /// it and none for the flags whose enable is clear.
    static bool each_period(uint32_t flag) {
        (void)on_lse<L1>();
        watch();
        const bool ok = V::template bring_up<L1>({}, flag, 19, 9);
        entries_ = 0;
        served_ = 0;
        // Five periods end 105 counts after the start at the latest, the sixth
        // no sooner than 123, and the fifth match comes in between likewise.
        const bool started = L1::start_continuous();
        pause(lse(flag == match ? 100 : 111));
        const uint32_t n = entries_;
        const uint32_t s = served_;
        C::Interrupts::disable(L1::irq());
        say("entries ", n, ", served ", hex(s));
        return ok && started && n == (flag == 0u ? 0u : 5u) && s == flag;
    }

    static void interrupts() {
        auto& bench = Desk::bench;
        if (!Desk::lse_up()) {
            bench.verdict("the 32.768 kHz crystal runs", false);
            return;
        }
        counting_ = false;
        bench.verdict("ARRM: one entry a period", each_period(Flag::arrm));
        bench.verdict("the match: one entry a period", each_period(match));
        const bool silent = each_period(0u);
        bench.verdict("no enable, no interrupt, and the flags stand", silent && up<L1>(Flag::arrm) && up<L1>(match));

        // The bring-up polls these two flags, so the vector comes after it and
        // serves what the bring-up left pending.
        (void)on_lse<L1>();
        bool ok = V::template bring_up<L1>({}, Flag::arrok | compare_ok, 19, 9);
        C::Interrupts::enable(L1::irq());
        pause(lse(6));
        entries_ = 0;
        served_ = 0;
        ok = L1::set_arr(29) && ok;
        pause(lse(8));
        const bool one = entries_ == 1u && served_ == Flag::arrok;
        ok = V::template set_compare<L1>(8) && ok;
        pause(lse(8));
        bench.verdict("ARROK and the compare's: one entry for each write that lands",
                      ok && one && entries_ == 2u && served_ == (Flag::arrok | compare_ok));
        C::Interrupts::disable(L1::irq());

        // The encoder's two, on the bus clock.
        uint8_t at = 0;
        pull(As<In1>{}, false);
        pull(As<In2>{}, false);
        settle();
        L1::init();
        L1::kernel_clock(Kernel::pclk);
        watch();
        using Encoder = typename V::template Encoder<L1>;
        ok = V::template encoder_up<Encoder>(99);
        settle();
        for (uint8_t i = 0; i < 4u; ++i) {
            quadrature(at, true);
        }
        entries_ = 0;
        served_ = 0;
        for (uint8_t i = 0; i < 4u; ++i) {
            quadrature(at, false);
        }
        const bool fell = entries_ == 1u && served_ == Flag::down;
        for (uint8_t i = 0; i < 4u; ++i) {
            quadrature(at, true);
        }
        bench.verdict("DOWN and UP: one entry for each change of direction",
                      ok && fell && entries_ == 2u && served_ == (Flag::down | Flag::up));
        C::Interrupts::disable(L1::irq());
        In1::release();
        In2::release();

        // The periodic tick, which is ARRM's.
        (void)on_lse<L1>();
        watch();
        using Tick = typename V::template Tick<L1>;
        ok = Tick::setup(LptimPrescaler::div2, 9);
        entries_ = 0;
        pause(lse(110));   // periods of 20; the latency of the start in counts of two
        const uint32_t ticks = entries_;
        Tick::stop();
        const bool off = !L1::enabled();
        entries_ = 0;
        pause(lse(40));
        bench.within("the periodic tick, every 20 periods over 110: ticks", ok ? ticks : 0u, 4u, 5u);
        bench.verdict("and none once stopped", off && entries_ == 0u);
        ok = Tick::setup(LptimPrescaler::div1, 9, false);
        pause(lse(30));
        bench.verdict("without its interrupt the flag alone", ok && entries_ == 0u && up<L1>(Tick::flag));
        C::Interrupts::disable(L1::irq());
        L1::release();
    }

    // =============================================================================
    // the count carried to 32 bits
    // =============================================================================

    static void long_count() {
        auto& bench = Desk::bench;
        using Counter = typename V::template Counter<L1>;
        L1::init();
        L1::kernel_clock(Kernel::pclk);
        counting_ = true;
        watch();
        const bool ok = Counter::setup(LptimPrescaler::div32);
        settle();
        if (!Counter::count32() || !Counter::count32() || !Counter::count32() || !Counter::count32()) {
            bench.skip("two reads of the counter in a row do not fall in one count of 32 cycles on this core");
        } else {
            // One period is 2^21 cycles: three of them and a half, looked at
            // every 2^18, each look known between two readings of the core's
            // counter.
            const uint32_t a0 = now();
            const std::optional<uint32_t> first = Counter::count32();
            const uint32_t a1 = now();
            bool follows = first.has_value();
            for (uint8_t i = 1; i <= 28u; ++i) {
                (void)wait([a0, i] { return now() - a0 >= uint32_t{i} << 18; }, 1u << 20);
                const uint32_t b0 = now();
                const std::optional<uint32_t> n = Counter::count32();
                const uint32_t b1 = now();
                const uint32_t counted = (n.value_or(0) - first.value_or(0)) * 32u;
                follows = follows && n && counted + 32u >= b0 - a1 && counted <= b1 - a0 + 32u;
            }
            const uint32_t carried = Counter::laps();   // half a period is left, and a line may take it
            bench.verdict("the 32-bit count follows the core's through three periods", ok && follows);
            bench.equals("periods carried", carried, 3u);

            // A period that ends while the vector cannot run.
            const uint32_t laps = Counter::laps();
            std::optional<uint32_t> before, after;
            bool ended = false;
            uint32_t held = 0;
            {
                (void)wait([] { return L1::count_raw() > 0xFF00u; }, 1u << 22);
                [[maybe_unused]] typename C::Guard guard;
                before = Counter::count32();
                ended = wait([] { return up<L1>(Flag::arrm); }, 1u << 20);
                after = Counter::count32();
                held = Counter::laps();
            }
            settle();
            const std::optional<uint32_t> then = Counter::count32();
            bench.verdict("the count is right where the interrupt waits behind a mask",
                          before && after && ended && held == laps && *after > *before && *after - *before < 0x1000u &&
                              (*after >> 16) == laps + 1u);
            bench.verdict("and the interrupt, once taken, adds nothing twice",
                          then && *then >= *after && *then - *after < 0x1000u && Counter::laps() == laps + 1u);
        }
        C::Interrupts::disable(L1::irq());
        counting_ = false;
        L1::release();
    }
};

} // namespace brio
