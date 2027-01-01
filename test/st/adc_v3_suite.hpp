/*
 * adc_v3_suite.hpp
 *
 * The test suite of ST's ADC, version 3 (brio/st/adc_v3.hpp): one set of
 * letters for every chip that carries the block, and for its model on a PC.
 * It judges the driver against the block's description, the manual's
 * (RM0481 chapter 28, RM0440 chapter 21) and the registers'
 * (brio/st/regs/adc_v3.hpp), and it judges nothing else: not the core that
 * runs it, not its compiler, not the family's other drivers.
 *
 * WHAT IS CONVERTED. The internal reference and the temperature sensor, which
 * every chip has, and two pads, where the desk has a source of known
 * voltages on them. The internal ones are measured once, on their own, and
 * the letters then look for the same counts by other roads: another rank,
 * another group, a ring. The pads are judged against the source.
 *
 * THE DESK is the type the suite is a template over, everything that is not
 * the block:
 *
 *     struct Desk {
 *         using Chip = ...;                  // the chip's table of the block (AdcV3Chip)
 *         using Clock = ...;                 // the program's clock, running, and
 *         static constexpr Clock clock{};    // one object of it
 *         static constexpr uint8_t first = 1;     // a converter that sees the reference and the sensor
 *         static constexpr uint8_t second = 2;    // its slave in a dual pair, or 0
 *         static constexpr AdcV3ClockConfig<Chip> usual{...};      // the clock of every letter
 *         static constexpr AdcV3ClockConfig<Chip> others[]{...};   // roads letter c times beside it, one at
 *                                                          // least with HCLK above ten times the ADC clock
 *         static constexpr std::array<uint16_t, n> others_error{...};   // for each, how far its oscillator may be
 *                                                          // from the one cycles() counts, in thousandths
 *         static constexpr std::array<AdcV3ClockConfig<Chip>, n> refused{...};   // legal, but their
 *                                                          // kernel source stands; none is an answer
 *         static constexpr AdcInternal<Chip> internals[]{...};     // what letter d converts, and its limits
 *
 *         static constexpr bool source = true;                     // known voltages on two pads,
 *         static constexpr Chip::PinSel pad_a{...}, pad_b{...};    // both reached by both converters
 *         static bool source_on();
 *         static void source_set(uint8_t which, uint16_t code);    // 4096ths of VREF+, settled at return
 *         static void source_off();
 *         static constexpr uint32_t source_error = 46;             // counts, the converter's error in it
 *         static constexpr uint32_t differential_error = 40;
 *         static constexpr uint32_t repeat = 5;                    // two readings of one voltage
 *
 *         static constexpr bool paced = true;                      // a timer for the hardware triggers,
 *         static constexpr Chip::Trigger trigger = ...;            // the signal pace() makes, as each
 *         static constexpr Chip::InjectedTrigger injected_trigger = ...;   // group names it
 *         static void pace(uint32_t period, uint32_t high);        // cycles; high time, a rising edge first
 *         static void pace_off();
 *
 *         using Ring = ...;                  // a circular receive engine of half-words, or Chip::NoEngine
 *         static void hold_ring(bool);       // its channel starved, or let go
 *         using Block = ...;                 // a one-shot receive engine of half-words, or Chip::NoEngine
 *
 *         static uint32_t cycles();          // a counter at Clock::hz, 32 bits, that
 *                                            // interrupts masked for long do not stop
 *         static void idle();                // one turn of a wait with no register in it
 *         using Console = ...;               // where print() goes
 *         static inline ... bench;           // a TestBench, or anything with its verdicts' verbs
 *     };
 *     using Suite = brio::AdcV3Suite<Desk>;
 *
 * A desk with no source says `source = false` and may leave out the pads,
 * the three functions and the two errors: the letters that need a known
 * voltage skip themselves, the others go on with the internal inputs. A
 * desk with no timer says `paced = false`: it still names two triggers its
 * chip has, and may leave out pace(). One with no DMA names NoEngine and
 * may leave out hold_ring().
 *
 * The program binds Suite::isr() to the first converter's vector (and to
 * the second's: it answers for the first alone), Suite::ring_isr() and
 * Suite::block_isr() to the engines', calls Suite::letters() once and drives
 * the bench's menu.
 *
 * HOW A VERDICT STAYS INDEPENDENT OF THE CORE. A sequence that must be read
 * datum by datum runs with the automatic delay (28.4.27), so the converter
 * waits for the core and not the other way round. A time is the difference
 * of two runs that differ in the conversions alone, judged in ADC clock
 * cycles within two turns of the loop that sees the end. A hardware pace is
 * chosen from that loop's cost. What the core costs is printed.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <array>
#include <iterator>
#include <type_traits>

#include "st/adc_v3.hpp"
#include "util/analog.hpp"
#include "util/dma_owner.hpp"
#include "util/print.hpp"
#include "util/register.hpp"
#include "util/ring.hpp"

#include "suite_tools.hpp"

namespace brio {

/// An internal input of a chip for letter d: how many times the pin's
/// voltage is divided, and where the result must fall. A `high` of 0 is
/// printed and not judged.
template <typename C>
struct AdcInternal {
    const char* name;
    typename C::Input input;
    uint8_t divided;
    uint16_t low_mv;
    uint16_t high_mv;
};

template <typename Desk>
class AdcV3Suite : SuiteTools<Desk> {
    using Tools = SuiteTools<Desk>;
    using Tools::pause;
    using Tools::say;
    using Tools::us;
    using Tools::wait;

    using C = typename Desk::Chip;
    using Regs = AdcV3Regs;
    using Cr = Regs::Cr;
    using Config = AdcV3Config<C>;
    using Clocks = AdcV3ClockConfig<C>;
    using Input = typename C::Input;

    static constexpr bool pair = Desk::second != 0u;
    static constexpr bool source = Desk::source;
    using A = AdcV3<C, Desk::first>;
    /// The slave; the first converter again where there is none, so that the
    /// letters compile, and never touched.
    using B = AdcV3<C, pair ? Desk::second : Desk::first>;
    using Common = AdcCommonV3<C, Desk::first>;

    using Ring = typename Desk::Ring;
    using Block = typename Desk::Block;

public:
    AdcV3Suite() = delete;

    static void letters() {
        auto& b = Desk::bench;
        b.letter('a', "the registers against their description, and what a reset leaves", registers);
        b.letter('b', "power: the steps, the calibration, what is refused before each", power);
        b.letter('c', "the clock's roads and every sampling time, timed", times);
        b.letter('d', "the supply, the sensor and the other internal inputs; the pads", voltages);
        b.letter('e', "resolutions, alignment, offsets", formats);
        b.letter('f', "the regular sequence: sixteen ranks, continuous, discontinuous", sequences);
        b.letter('g', "results left unread: overrun, and a new result that is new", unread);
        b.letter('h', "the injected group: over the regular one, after it, one by one", injected);
        b.letter('i', "the three watchdogs", watchdogs);
        b.letter('j', "the oversampler", oversampler);
        b.letter('k', "a hardware pace: the edges, bulb and trigger-controlled sampling", paced);
        b.letter('l', "the interrupt, flag by flag", interrupts);
        b.letter('m', "the differential input, and the pad it takes from the others", differential);
        b.letter('n', "the dual modes", dual);
        b.letter('o', "a stream into a ring, its overrun and its restart", stream);
        b.letter('p', "a one-shot block of the DMA", one_shot);
    }

    /// The first converter's vector.
    static void isr() {
        const uint32_t hit = A::isr();
        if (hit == 0u) {
            return;
        }
        entries_ = entries_ + 1u;
        hits_ = hits_ | hit;
        if ((hit & AdcFlag::converted) != 0u) {
            unread_ = A::ready();
            datum_ = A::result();
        }
    }
    static void ring_isr() {
        if constexpr (Ring::present) {
            Ring::count_marks(Ring::service());
        }
    }
    static void block_isr() {
        if constexpr (Block::present) {
            block_flags_ = static_cast<uint8_t>(block_flags_ | Block::service());
        }
    }

private:
    // =============================================================================
    // The instruments
    // =============================================================================

    static constexpr AdcSampleTime longest = AdcSampleTime::c640_5;
    /// The longest start-up of an internal source: the temperature sensor's on
    /// an STM32G4 is 120 us at most (DS12288 table 81), on an STM32H5 25.2
    /// (DS14258 table 100).
    static constexpr uint32_t awake_us = 130;
    /// More than any single thing here takes, in core cycles: the longest is a
    /// sum of 256 conversions of 653 cycles.
    static constexpr uint32_t budget =
        static_cast<uint32_t>(uint64_t{300} * 653u * Desk::Clock::hz / adc_clock_hz<typename Desk::Clock>(Desk::usual));

    static constexpr uint32_t away(uint32_t a, uint32_t b) { return a > b ? a - b : b - a; }
    static constexpr uint32_t away_signed(int32_t a, int32_t b) { return static_cast<uint32_t>(a > b ? a - b : b - a); }

    // ---- known levels ---------------------------------------------------------------

    /// What the letters convert: channels of the first converter, the counts
    /// each gives at twelve bits and how far a reading may be from them.
    struct Level {
        uint8_t channel = 0;
        uint32_t code = 0;
        uint32_t error = 0;
    };
    static inline std::array<Level, 4> level_{};
    static inline uint8_t levels_ = 0;

    static constexpr uint16_t code_a = 2300;
    static constexpr uint16_t code_b = 3300;

    template <typename Sel>
    static constexpr uint8_t channel_of(uint8_t n, Sel pad) {
        return C::pad_channel(n, pad.port, pad.pin);
    }
    static constexpr auto pads() {
        if constexpr (source) {
            return std::array{Desk::pad_a, Desk::pad_b};
        } else {
            return std::array<typename C::PinSel, 2>{};
        }
    }

    static bool near(uint32_t got, const Level& l, uint32_t more = 0) { return away(got, l.code) <= l.error + more; }

    /// The mean of `n` conversions of one channel.
    static uint32_t mean(uint8_t channel, uint8_t n) {
        (void)A::select_channel(channel);
        uint32_t sum = 0;
        for (uint8_t i = 0; i < n; ++i) {
            sum += A::read();
        }
        return (sum + n / 2u) / n;
    }

    /// The machine as every letter finds it: the block reset, the first
    /// converter up with a configuration, the internal sources awake, the
    /// source at its two codes, the levels measured with the plainest
    /// configuration there is.
    static bool prepare(const Config& c = Config{.sample = longest}) {
        hits_ = 0;
        entries_ = 0;
        quiet();
        A::bus_clock(true);
        A::reset();
        bool ok = A::init(Desk::clock, Config{.sample = longest, .differential = c.differential}, Desk::usual);
        ok = Common::internal(Input::vrefint, true) && ok;
        ok = Common::internal(Input::temperature, true) && ok;
        if constexpr (source) {
            ok = Desk::source_on() && ok;
            Desk::source_set(0, code_a);
            Desk::source_set(1, code_b);
        }
        pause(us(awake_us));
        levels_ = 0;
        for (const Input in : {Input::vrefint, Input::temperature}) {
            const uint8_t ch = C::input_channel(Desk::first, in);
            level_[levels_++] = {ch, mean(ch, 16), Desk::repeat};
        }
        if constexpr (source) {
            level_[levels_++] = {channel_of(Desk::first, Desk::pad_a), code_a, Desk::source_error};
            level_[levels_++] = {channel_of(Desk::first, Desk::pad_b), code_b, Desk::source_error};
        }
        if (!ok) {
            say("the converter did not come up: CR ", hex(A::regs().CR), " ISR ", hex(A::flags()), " ADC clock ",
                Common::adc_hz(), " Hz");
        }
        return ok && A::configure(c);
    }
    static bool ready(const char* what, bool ok) {
        if (!ok) {
            Desk::bench.verdict(what, false);
        }
        return ok;
    }
    static void quiet() {
        if constexpr (Desk::paced) {
            Desk::pace_off();
        }
    }
    static void done() {
        quiet();
        (void)A::release();
        if constexpr (pair) {
            (void)B::release();
        }
        if constexpr (source) {
            Desk::source_off();
        }
    }

    /// The source off, for the clocks a DAC forbids while it runs: the two
    /// internal levels alone from here on, measured again, for the reference
    /// they are counts of may move with the load. The converter is idle, at
    /// twelve bits and the longest sampling.
    static void source_away() {
        if constexpr (source) {
            Desk::source_off();
        }
        levels_ = 2;
        for (uint8_t i = 0; i < levels_; ++i) {
            level_[i].code = mean(level_[i].channel, 16);
        }
    }

    /// Rank `i` of the letters' long sequence: a walk over the levels in which
    /// no short period hides a lost rank.
    static constexpr uint8_t walk(uint32_t i, uint8_t levels) {
        return static_cast<uint8_t>((i + i / levels + i / 7u) % levels);
    }
    static uint8_t rank_channel(uint32_t i) { return level_[walk(i, levels_)].channel; }
    static const Level& rank_level(uint32_t i) { return level_[walk(i, levels_)]; }
    static bool set_walk(uint8_t ranks) {
        std::array<uint8_t, 16> order{};
        for (uint8_t i = 0; i < ranks; ++i) {
            order[i] = rank_channel(i);
        }
        return A::sequence(order.data(), ranks);
    }

    static bool wait_flag(uint32_t mask) {
        return wait([mask] { return A::flag(mask); }, budget);
    }
    /// A sequence of `ranks` of the longest conversions, started by software
    /// just before and read by nobody, is over. No flag says so where more
    /// than one result waits: the time of one conversion more than it has,
    /// which holds the start's latency (three ADC cycles of the 653) and the
    /// two clocks' difference (up to a fifth, at the five ranks asked for here).
    static bool over_unread(uint8_t ranks) {
        pause(in_core((ranks + 1u) * adc_conversion_half_cycles(longest, false, AdcRes::bits12)));
        return A::ready();
    }
    /// The group at rest: where its last datum has just reached ADC_DR,
    /// ADSTART falls within a few bus cycles.
    static bool at_rest() {
        return wait([] { return !A::converting(); }, budget);
    }
    static bool taken(uint16_t& into) {
        if (!wait_flag(AdcFlag::converted)) {
            return false;
        }
        into = A::result();
        return true;
    }

    // ---- time -----------------------------------------------------------------------

    /// What one turn of the loop that waits for a flag costs this core, at its
    /// longest: the resolution of every time below.
    static uint32_t turn() {
        uint32_t worst = 0;
        A::clear_flags(AdcFlag::sequence_done);
        for (uint8_t i = 0; i < 32u; ++i) {
            const uint32_t t0 = Desk::cycles();
            (void)A::flag(AdcFlag::sequence_done);
            (void)(Desk::cycles() - t0 > budget);
            Desk::idle();
            const uint32_t t = Desk::cycles() - t0;
            worst = t > worst ? t : worst;
        }
        return worst + 2u;
    }
    /// Core cycles of a whole sequence of `ranks` conversions, start to end.
    static uint32_t span(uint8_t ranks) {
        std::array<uint8_t, 16> order{};
        order.fill(level_[0].channel);
        (void)A::sequence(order.data(), ranks);
        A::clear_flags(AdcFlag::sequence_done | AdcFlag::overrun);
        typename C::Guard guard;
        const uint32_t t0 = Desk::cycles();
        A::start();
        if (!wait_flag(AdcFlag::sequence_done)) {
            return 0;
        }
        return Desk::cycles() - t0;
    }
    /// Half cycles of the ADC clock in core cycles, rounded.
    static uint32_t in_core(uint32_t half_cycles) {
        const uint64_t hz = uint64_t{2} * Common::adc_hz();
        return static_cast<uint32_t>((uint64_t{half_cycles} * Desk::Clock::hz + hz / 2u) / hz);
    }
    /// Twelve conversions as sixteen less four, so that the start, its latency
    /// and the end's detection are in both runs and drop out: what is left is
    /// each run's place on the ADC clock's grid (a cycle) and in the polling
    /// loop (a turn), so the difference is right within a cycle and two turns -
    /// and, on a clock of another oscillator than the counter's, within
    /// `error` thousandths of itself.
    static bool twelve(const char* name, uint32_t half_cycles, uint32_t turn, uint32_t error = 0) {
        const uint32_t due = in_core(12u * half_cycles);
        const uint32_t slack = in_core(2) + 2u * turn + (due * error + 999u) / 1000u;
        (void)span(4);   // once for the caches
        const uint32_t few = span(4);
        const uint32_t got = span(16) - few;
        const bool ok = away(got, due) <= slack;
        if (!ok) {
            say(name, ": twelve conversions in ", got, " core cycles for ", due, " +-", slack);
        }
        return ok;
    }

    // =============================================================================
    // a - the registers
    // =============================================================================
    // After the RCC's reset every register holds what the description says;
    // then each field that software writes is set to ones and to its lowest
    // bit alone, with the converter enabled and idle (28.4.10), and read
    // back. Left out: ADC_CR, whose bits are commands (letter b); CALFACT and
    // DIFSEL, each with a state of its own (letters b and m); JQDIS, whose
    // change clears JSQR; SWTRIG; and what one of the two families does not
    // have, the gain compensation and the option register.

    static constexpr bool walked(const Register& r) {
        return r.offset != Regs::Cr::reg.offset && r.offset != Regs::Isr::reg.offset && r.offset != Regs::Dr::reg.offset &&
               r.offset != Regs::Jdr::reg.offset && r.offset != Regs::Calfact::reg.offset &&
               r.offset != Regs::Difsel::reg.offset && r.offset != Regs::Gcomp::reg.offset && r.offset != Regs::Or::reg.offset;
    }
    /// The bits of a field this chip has: the last channel of the description
    /// is one family's.
    static uint32_t present_bits(const Register& r, const Field& f) {
        uint32_t m = f.mask;
        if (r.offset == Regs::Cfgr::reg.offset) {
            m &= ~static_cast<uint32_t>(Regs::Cfgr::jqdis);
        } else if (r.offset == Regs::Cfgr2::reg.offset) {
            m &= ~static_cast<uint32_t>(Regs::Cfgr2::swtrig | Regs::Cfgr2::gcomp);
            if (f.pos == Regs::Cfgr2::ovss.pos) {
                m = Regs::Cfgr2::ovss.of(8u);   // 9 and above are reserved
            }
        } else if (r.offset == Regs::Smpr2::reg.offset) {
            m &= (1u << (3u * (A::channels - 10u))) - 1u;
        } else if (r.offset == Regs::Awd2cr::reg.offset || r.offset == Regs::Awd3cr::reg.offset) {
            m &= (1u << A::channels) - 1u;
        }
        return m;
    }

    template <typename N>
    static bool walk_registers() {
        auto* base = &N::regs().ISR;
        bool ok = true;
        for (const Register& r : Regs::registers) {
            if (!walked(r)) {
                continue;
            }
            for (uint8_t copy = 0; copy < r.repeat.count; ++copy) {
                auto& word = base[(r.offset + copy * r.repeat.stride) / 4u];
                const uint32_t rest = word;
                for (uint8_t i = 0; i < r.field_count; ++i) {
                    const uint32_t m = present_bits(r, r.fields[i]);
                    for (const uint32_t bits : {m, m & (~m + 1u), uint32_t{0}}) {
                        if (m == 0u) {
                            continue;
                        }
                        word = (rest & ~r.fields[i].mask) | bits;
                        const uint32_t got = word;
                        if (got != ((rest & ~r.fields[i].mask) | bits)) {
                            say(r.name, ".", r.fields[i].name, " written ", hex(bits), " reads ", hex(got));
                            ok = false;
                        }
                    }
                }
                word = rest;
            }
        }
        return ok;
    }
    template <typename N>
    static bool at_reset() {
        auto* base = &N::regs().ISR;
        bool ok = true;
        for (const Register& r : Regs::registers) {
            if (r.offset == Regs::Gcomp::reg.offset || r.offset == Regs::Or::reg.offset) {
                continue;
            }
            for (uint8_t copy = 0; copy < r.repeat.count; ++copy) {
                const uint32_t got = base[(r.offset + copy * r.repeat.stride) / 4u];
                if (got != r.reset) {
                    say(r.name, " after a reset ", hex(got), " for ", hex(r.reset));
                    ok = false;
                }
            }
        }
        return ok;
    }
    static void registers() {
        auto& b = Desk::bench;
        A::bus_clock(true);
        A::reset();
        b.verdict("every register of the first converter at its reset value", at_reset<A>());
        b.verdict("the common block at its reset value", uint32_t{Common::regs().CCR} == 0u && Common::status() == 0u);
        if (!ready("the converter up", A::init(Desk::clock, Config{}, Desk::usual))) {
            return;
        }
        b.verdict("every field of the first converter holds what is written", walk_registers<A>());
        if constexpr (pair) {
            b.verdict("every register of the second converter at its reset value", at_reset<B>());
            b.verdict("the second converter joins on the clock that runs", B::init(Desk::clock, Config{}, Desk::usual));
            b.verdict("every field of the second converter holds what is written", walk_registers<B>());
            (void)B::disable();
        }
        (void)A::disable();
        A::regs().DIFSEL = 0u;
        uint32_t can = 0;
        for (uint8_t ch = 1; ch < A::channels; ++ch) {
            can |= C::channel_differential(Desk::first, ch) ? 1u << ch : 0u;
        }
        A::regs().DIFSEL = can;
        b.verdict("DIFSEL holds every channel that may be differential", uint32_t{A::regs().DIFSEL} == can);
        A::regs().DIFSEL = 0u;
        // The configuration's words, field by field: one configuration that
        // sets each, read back through the description.
        const bool up = A::enable();
        Config c{};
        c.resolution = AdcRes::bits8;
        c.overrun_overwrite = true;
        c.auto_delay = true;
        c.trigger = Desk::trigger;
        c.edge = AdcEdge::falling;
        c.discontinuous = 5;
        c.dma = AdcDma::circular;
        c.sample = AdcSampleTime::c92_5;
        c.sample_plus = true;
        c.oversample = true;
        c.ratio = AdcOversampling::x32;
        c.shift = 5;
        c.triggered_oversampling = true;
        c.resumed_oversampling = true;
        const bool took = A::configure(c);
        using F = Regs::Cfgr;
        using G = Regs::Cfgr2;
        const uint32_t w = A::regs().CFGR;
        const uint32_t v = A::regs().CFGR2;
        b.verdict("configure(): the resolution, the trigger and its edge, the group's shape",
                  up && took &&
                      w == (F::dmaen | F::dmacfg | F::res.of(2u) | F::extsel.of(C::trigger_code(Desk::first, Desk::trigger)) |
                            F::exten.of(2u) | F::ovrmod | F::autdly | F::discen | F::discnum.of(4u) | F::jqdis));
        b.verdict("configure(): the oversampler", v == (G::rovse | G::ovsr.of(4u) | G::ovss.of(5u) | G::trovs | G::rovsm));
        bool sampling = (uint32_t{A::regs().SMPR1} & Regs::Smpr1::smpplus) != 0u;
        for (uint8_t ch = 0; ch < A::channels; ++ch) {
            sampling = sampling && A::sample_time(ch) == AdcSampleTime::c92_5;
        }
        bool alone = A::sample_time(3, AdcSampleTime::c6_5) && A::sample_time(12, AdcSampleTime::c247_5) &&
                     !A::sample_time(A::channels, AdcSampleTime::c6_5);
        for (uint8_t ch = 0; ch < A::channels; ++ch) {
            alone = alone && A::sample_time(ch) == (ch == 3u    ? AdcSampleTime::c6_5
                                                    : ch == 12u ? AdcSampleTime::c247_5
                                                                : AdcSampleTime::c92_5);
        }
        b.verdict("every channel at the configuration's sampling time, then two of them at their own", sampling && alone);
        c = Config{};
        c.continuous = true;
        c.left_aligned = true;
        c.injected_auto = true;
        c.sampling = AdcSampling::normal;
        bool rest = A::configure(c) && uint32_t{A::regs().CFGR} == (F::cont | F::align | F::jauto | F::jqdis) &&
                    uint32_t{A::regs().CFGR2} == 0u && uint32_t{A::regs().SMPR1} == 0x1B6D'B6DBu;
        c = Config{};
        c.injected_discontinuous = true;
        c.sampling = AdcSampling::bulb;
        c.dma = AdcDma::one_shot;
        rest = rest && A::configure(c) && uint32_t{A::regs().CFGR} == (F::dmaen | F::jdiscen | F::jqdis) &&
               uint32_t{A::regs().CFGR2} == G::bulb;
        b.verdict("configure(): what the first one could not hold with the rest", rest);
        b.verdict("a configuration the chapter forbids is refused, and writes nothing",
                  !A::configure(Config{.continuous = true, .discontinuous = 2}) &&
                      uint32_t{A::regs().CFGR} == (F::dmaen | F::jdiscen | F::jqdis));
        done();
    }

    // What the chapter forbids is arithmetic, settled by the compiler.
    static constexpr bool legal(const Config& c) { return adc_config_valid(c); }
    static_assert(legal({}));
    static_assert(!legal({.continuous = true, .discontinuous = 1}) && !legal({.discontinuous = 9}));
    static_assert(!legal({.discontinuous = 1, .injected_auto = true}) &&
                  !legal({.injected_auto = true, .injected_discontinuous = true}));
    static_assert(!legal({.continuous = true, .sampling = AdcSampling::bulb}) &&
                  !legal({.sampling = AdcSampling::bulb, .injected_auto = true}) && legal({.sampling = AdcSampling::bulb}));
    static_assert(!legal({.trigger = Desk::trigger, .edge = AdcEdge::falling, .sampling = AdcSampling::trigger_controlled}) &&
                  legal({.trigger = Desk::trigger, .edge = AdcEdge::rising, .sampling = AdcSampling::trigger_controlled}));
    static_assert(!legal({.left_aligned = true, .oversample = true}) && legal({.oversample = true}));
    static_assert(!legal({.trigger = Desk::trigger, .edge = AdcEdge::rising, .oversample = true, .triggered_oversampling = true}) &&
                  legal({.trigger = Desk::trigger, .edge = AdcEdge::rising, .oversample = true, .triggered_oversampling = true,
                         .resumed_oversampling = true}) &&
                  !legal({.oversample = true, .triggered_oversampling = true, .resumed_oversampling = true}));
    static_assert(!legal({.oversample = true, .oversample_injected = true}) &&
                  legal({.oversample = true, .oversample_injected = true, .resumed_oversampling = true}) &&
                  !legal({.trigger = Desk::trigger, .edge = AdcEdge::rising, .oversample = true, .oversample_injected = true,
                          .triggered_oversampling = true, .resumed_oversampling = true}));
    static_assert(legal({.oversample = true, .ratio = AdcOversampling::x16}) &&
                  !legal({.oversample = true, .ratio = AdcOversampling::x32}) &&
                  legal({.oversample = true, .ratio = AdcOversampling::x32, .shift = 1}) &&
                  legal({.oversample = true, .ratio = AdcOversampling::x256, .shift = 4}) &&
                  !legal({.oversample = true, .ratio = AdcOversampling::x256, .shift = 9}));
    static_assert(!legal({.differential = 1}));
    static_assert(adc_result_steps(Config{.resolution = AdcRes::bits10}) == 1024u &&
                  adc_result_steps(Config{.oversample = true, .ratio = AdcOversampling::x16}) == 65'536u &&
                  adc_result_steps(Config{.resolution = AdcRes::bits8, .oversample_injected = true,
                                          .ratio = AdcOversampling::x64, .shift = 5}) == 512u);

    // =============================================================================
    // b - power
    // =============================================================================

    static uint32_t adc_cycles(uint32_t core) {
        return static_cast<uint32_t>(uint64_t{core} * Common::adc_hz() / Desk::Clock::hz);
    }
    static void power() {
        auto& b = Desk::bench;
        A::bus_clock(true);
        A::reset();
        b.verdict("a reset leaves the converter in Deep-power-down, its regulator off",
                  A::deep_power_down() && !A::regulator() && !A::enabled());
        b.verdict("no calibration and no enable before the regulator: refused, nothing commanded",
                  !A::calibrate() && !A::enable() && uint32_t{A::regs().CR} == Cr::deeppwd);
        A::bus_clock(false);
        b.verdict("the common clock set, its gate opened first",
                  Common::clock(Desk::clock, Desk::usual) && Common::runs(Desk::usual) && A::bus_clock() &&
                      AdcCommonV3Regs::Ccr::ckmode.in(Common::regs().CCR) == static_cast<uint32_t>(Desk::usual.mode));
        const uint32_t t0 = Desk::cycles();
        const bool on = A::regulator_on(Desk::clock);
        const uint32_t waited = Desk::cycles() - t0;
        b.verdict("regulator_on(): out of Deep-power-down, the regulator on",
                  on && A::regulator() && !A::deep_power_down());
        b.at_least("and its start-up waited for, in full", waited, us(C::regulator_us), "core cycles");
        const uint32_t t1 = Desk::cycles();
        const bool single = A::calibrate(false);
        const uint32_t t2 = Desk::cycles();
        const uint32_t s = A::calibration_single();
        const bool both = A::calibrate(true);
        const uint32_t d = A::calibration_differential();
        b.verdict("both calibrations end, each with its own factor", single && both && (s | d) != 0u &&
                                                                         A::calibration_single() == s &&
                                                                         A::calibration() == (s | d << 16));
        say("factors ", s, " and ", d, "; the first took ", adc_cycles(t2 - t1), " ADC cycles");
        b.verdict("the mode of calibration is left single-ended", uint32_t{A::regs().CR} == Cr::advregen);
        b.verdict("a factor is refused while the converter is disabled", !A::set_calibration(1, 1) && A::calibration() == (s | d << 16));
        b.verdict("enable(): ready", A::enable() && A::enabled() && A::flag(AdcFlag::ready) && A::enable());
        b.verdict("a factor written to the enabled converter reads back; one past seven bits is refused",
                  A::set_calibration(static_cast<uint8_t>(s ^ 5u), static_cast<uint8_t>(d ^ 9u)) &&
                      A::calibration_single() == (s ^ 5u) && A::calibration_differential() == (d ^ 9u) &&
                      !A::set_calibration(128, 0) && !A::set_calibration(0, 128) &&
                      A::set_calibration(static_cast<uint8_t>(s), static_cast<uint8_t>(d)));
        b.verdict("enabled, it refuses the power verbs, a calibration and another clock",
                  !A::power_down() && !A::regulator_on(Desk::clock) && !A::calibrate() &&
                      !Common::clock(Desk::clock, Desk::usual) && A::enabled());
        uint16_t none = 0;
        b.verdict("disable(): ADEN down, and again true; read() then refused",
                  A::disable() && !A::enabled() && A::disable() && !A::read(none, 16) && !A::converting());
        b.verdict("regulator_on() on a running regulator answers at once", A::regulator_on(Desk::clock));
        b.verdict("power_down(): Deep-power-down, the regulator off", A::power_down() && uint32_t{A::regs().CR} == Cr::deeppwd);

        // init() whole, twice; release(), which leaves nothing behind.
        const Config c{.edge = AdcEdge::rising, .sample = longest};
        const bool once = A::init(Desk::clock, c, Desk::usual);
        const uint8_t order[2] = {level_ch(0), level_ch(1)};
        const bool dressed = A::sequence(order, 2) && A::injected_sequence(order, 2);
        A::interrupts(AdcFlag::overrun, true);
        A::start();
        const bool runs = A::converting();
        b.verdict("init() of a converter waiting for a trigger: it is stopped and comes up again",
                  once && dressed && runs && A::init(Desk::clock, c, Desk::usual) && !A::converting() && A::enabled());
        A::start();
        const bool let_go = A::release();
        b.verdict("release(): stopped, disabled, Deep-power-down, no interrupt, no sequence, no trigger",
                  let_go && uint32_t{A::regs().CR} == Cr::deeppwd && A::interrupts() == 0u &&
                      uint32_t{A::regs().CFGR} == Regs::Cfgr::jqdis && uint32_t{A::regs().SQR1} == 0u &&
                      uint32_t{A::regs().JSQR} == 0u && uint32_t{A::regs().DIFSEL} == 0u);
        Config wrong{};
        wrong.discontinuous = 9;
        b.verdict("init() refuses a configuration that is not one, the converter untouched",
                  !A::init(Desk::clock, wrong, Desk::usual) && uint32_t{A::regs().CR} == Cr::deeppwd);
        done();
    }
    static uint8_t level_ch(uint8_t i) {
        return C::input_channel(Desk::first, i == 0u ? Input::vrefint : Input::temperature);
    }

    // =============================================================================
    // c - the clock and the times
    // =============================================================================

    static_assert(Desk::others_error.size() == std::size(Desk::others), "an error for each of the other roads");
    static bool timed_road(const Clocks& road, const char* name, uint32_t error) {
        (void)A::release();
        if (!A::init(Desk::clock, Config{.overrun_overwrite = true, .sample = AdcSampleTime::c92_5}, road)) {
            return false;
        }
        return Common::runs(road) && twelve(name, adc_conversion_half_cycles(AdcSampleTime::c92_5, false, AdcRes::bits12), turn(),
                                             error);
    }
    /// A configuration a step away: another divider, or another of HCLK's.
    static constexpr Clocks neighbour(Clocks c) {
        if (c.mode == AdcClockMode::kernel) {
            c.prescaler = c.prescaler == AdcPresc::div1 ? AdcPresc::div2 : AdcPresc::div1;
        } else {
            c.mode = c.mode == AdcClockMode::hclk_div2 ? AdcClockMode::hclk_div4 : AdcClockMode::hclk_div2;
        }
        return c;
    }
    static void times() {
        auto& b = Desk::bench;
        if (!ready("the converter up", prepare())) {
            return;
        }
        constexpr std::array<const char*, 8> name{"2.5", "6.5", "12.5", "24.5", "47.5", "92.5", "247.5", "640.5"};
        const uint32_t loop = turn();
        say("ADC clock ", Common::adc_hz(), " Hz; one look at a flag ", loop, " core cycles");
        bool all = true;
        for (uint8_t s = 0; s < 8u; ++s) {
            const AdcSampleTime t = static_cast<AdcSampleTime>(s);
            all = A::configure(Config{.overrun_overwrite = true, .sample = t}) &&
                  A::conversion_half_cycles(level_[0].channel) == adc_conversion_half_cycles(t, false, AdcRes::bits12) &&
                  twelve(name[s], adc_conversion_half_cycles(t, false, AdcRes::bits12), loop) && all;
        }
        b.verdict("the eight sampling times: each conversion the sampling and 12.5 ADC cycles", all);
        const bool plus = A::configure(Config{.overrun_overwrite = true, .sample = AdcSampleTime::c2_5, .sample_plus = true});
        b.verdict("SMPPLUS: 2.5 cycles become 3.5",
                  plus && A::conversion_half_cycles(level_[0].channel) == 32u && twelve("3.5", 32u, loop));
        all = true;
        for (const AdcRes r : {AdcRes::bits10, AdcRes::bits8, AdcRes::bits6}) {
            const uint32_t half = adc_conversion_half_cycles(AdcSampleTime::c12_5, false, r);
            all = A::configure(Config{.resolution = r, .overrun_overwrite = true, .sample = AdcSampleTime::c12_5}) &&
                  twelve("a lower resolution", half, loop) && all;
        }
        b.verdict("ten, eight and six bits: two ADC cycles less a step", all);

        // The source goes first: a DAC may share its clock's selector with the
        // converters, and forbid some of these roads while it runs.
        if constexpr (source) {
            Desk::source_off();
        }
        all = true;
        bool told = true;
        for (size_t i = 0; i < std::size(Desk::others); ++i) {
            const Clocks& road = Desk::others[i];
            const bool ok = timed_road(road, "another road", Desk::others_error[i]);
            told = told && Common::runs(road) && !Common::runs(neighbour(road));
            for (const Clocks& other : Desk::refused) {
                Clocks c = road;
                c.source = other.source;
                told = told && (road.mode != AdcClockMode::kernel || !Common::runs(c));
            }
            say("mode ", static_cast<uint8_t>(road.mode), ", divider ", adc_presc_divisor(road.prescaler), ": ",
                Common::adc_hz(), " Hz, ", ok ? "right" : "WRONG");
            all = all && ok;
        }
        b.verdict("the clock's other roads: twelve conversions in as many cycles of each", all);
        b.verdict("runs() tells the road that runs from its neighbours", told);
        (void)A::release();
        for (const Clocks& road : Desk::refused) {
            const uint32_t before = Common::regs().CCR;
            b.verdict("a kernel source that does not run is refused, the clock as it was",
                      !Common::clock(Desk::clock, road) && uint32_t{Common::regs().CCR} == before &&
                          !A::init(Desk::clock, Config{}, road));
        }
        if constexpr (pair) {
            const bool up = A::init(Desk::clock, Config{}, Desk::usual);
            b.verdict("with one converter up the other is refused on another clock, and joins on the same",
                      up && !B::init(Desk::clock, Config{}, Desk::others[0]) && !B::enabled() &&
                          B::init(Desk::clock, Config{}, Desk::usual) && B::enabled());
            b.verdict("with the second alone up the clock stays as it is",
                      A::disable() && !Common::clock(Desk::clock, Desk::others[0]) && Common::runs(Desk::usual));
        }
        done();
    }

    // =============================================================================
    // d - voltages
    // =============================================================================

    /// One internal input on whichever converter of the block has it.
    template <typename N>
    static uint16_t internal_on(Input in) {
        if (!N::enabled() && !N::init(Desk::clock, Config{.sample = longest}, Desk::usual)) {
            return 0;
        }
        N::select(in);
        return N::read_settled(4);
    }
    static void voltages() {
        auto& b = Desk::bench;
        if (!ready("the converter up", prepare())) {
            return;
        }
        uint16_t supply = 0;
        for (const AdcInternal<C>& in : Desk::internals) {
            const bool on_a = C::input_channel(Desk::first, in.input) != 0xFFu;
            (void)Common::internal(in.input, true);
            const bool awake = Common::internal(in.input);
            pause(us(awake_us));
            const uint16_t data = on_a ? internal_on<A>(in.input) : internal_on<B>(in.input);
            int32_t value = 0;
            if (in.input == Input::vrefint) {
                supply = A::vdda_mv(data);
                value = supply;
            } else if (in.input == Input::temperature) {
                value = A::temperature_centi_c(data, supply) / 10;
            } else {
                value = in.divided * adc_mv(data, 4096, supply);
            }
            (void)Common::internal(in.input, false);
            const bool asleep = C::input_wake(in.input).how == AdcWake::none || !Common::internal(in.input);
            const bool ok = awake && asleep && (in.high_mv == 0u || (value >= in.low_mv && value <= in.high_mv));
            say(in.name, ": ", data, " counts, ", value, in.input == Input::temperature ? " tenths of a degree" : " mV");
            b.verdict(in.name, ok);
        }
        b.verdict("an input the converter does not see is refused, the sequence as it was", unseen_refused());

        if constexpr (!source) {
            b.skip("the pads: this desk has no source of known voltages");
        } else {
            uint32_t worst = 0;
            const uint8_t cha = channel_of(Desk::first, Desk::pad_a);
            const uint8_t chb = channel_of(Desk::first, Desk::pad_b);
            // From 0.2 V to 0.2 V below the reference at 3.3 V, which is as far
            // as an amplifier's output goes.
            for (uint16_t code = 300; code <= 3800u; code = static_cast<uint16_t>(code + 500u)) {
                Desk::source_set(0, code);
                Desk::source_set(1, static_cast<uint16_t>(4100u - code));
                const uint32_t ea = away(mean(cha, 2), code);
                const uint32_t eb = away(mean(chb, 2), 4100u - code);
                worst = ea > worst ? ea : worst;
                worst = eb > worst ? eb : worst;
            }
            b.at_most("eight voltages on both pads, the worst reading", worst, Desk::source_error, "counts off");
            using InA = AdcV3In<C, typename C::template Pad<Desk::pad_a>>;
            Desk::source_set(0, 1200);
            A::claim(InA{});
            A::select(InA{});
            const uint16_t v = A::read_settled(2);
            b.verdict("a pad by its type: the converter's own channel for it",
                      A::selected() == cha && A::select_sync(InA{}) && away(v, 1200) <= Desk::source_error);
        }
        done();
    }
    static bool unseen_refused() {
        const uint8_t before = A::selected();
        for (const AdcInternal<C>& in : Desk::internals) {
            if (C::input_channel(Desk::first, in.input) == 0xFFu && A::select_sync(in.input)) {
                return false;
            }
        }
        return !A::select_channel(A::channels) && A::selected() == before;
    }

    // =============================================================================
    // e - formats
    // =============================================================================

    static void formats() {
        auto& b = Desk::bench;
        if (!ready("the converter up", prepare())) {
            return;
        }
        const Level l = level_[0];
        bool right = true;
        bool left = true;
        for (const AdcRes r : {AdcRes::bits12, AdcRes::bits10, AdcRes::bits8, AdcRes::bits6}) {
            const uint32_t drop = 2u * static_cast<uint32_t>(r);
            const uint32_t due = l.code >> drop;
            // A step either way for the truncation, and the reading's own error.
            const uint32_t error = (l.error >> drop) + 1u;
            right = A::configure(Config{.resolution = r, .sample = longest}) && A::select_channel(l.channel) && right;
            const uint32_t v = A::read();
            right = right && away(v, due) <= error && A::sample_steps() == 4096u >> drop && A::result_steps() == 4096u >> drop;
            left = A::configure(Config{.resolution = r, .left_aligned = true, .sample = longest}) && left;
            const uint32_t up = r == AdcRes::bits6 ? 2u : 4u + drop;   // figure 269: six bits in a byte
            const uint32_t w = A::read();
            left = left && (w & ((1u << up) - 1u)) == 0u && away(w >> up, due) <= error;
            // The supply reads the same from either: a step of the datum is
            // `drop` bits of the 12-bit scale vdda_mv() works in.
            const uint32_t mv = A::vdda_mv(static_cast<uint16_t>(w));
            left = left && away(mv, supply_from(l.code)) <= supply_from(l.code) * ((error + 1u) << drop) / l.code + 2u;
            say(12u - drop, " bits: right ", v, ", left ", hex(w), ", supply ", mv, " mV");
        }
        b.verdict("right-aligned: the datum loses two bits a step, and result_steps() follows", right);
        b.verdict("left-aligned: the same datum at the top of the half-word, zeros below, and vdda_mv() knows it", left);

        (void)A::configure(Config{.sample = longest});
        const uint16_t base = static_cast<uint16_t>(l.code);
        const auto read_with = [&](uint8_t k, uint16_t value, bool positive, bool saturate) {
            const bool set = A::offset(k, l.channel, value, positive, saturate);
            const int32_t v = static_cast<int16_t>(A::read());
            return set ? v : INT32_MIN;
        };
        const int32_t below = read_with(0, static_cast<uint16_t>(base + 500u), false, false);
        b.within("an offset above the datum: a signed result", below, -500 - static_cast<int32_t>(l.error),
                 -500 + static_cast<int32_t>(l.error), "counts");
        b.verdict("a second offset on the same channel is refused", !A::offset(1, l.channel, 100));
        const int32_t clamped = read_with(0, static_cast<uint16_t>(base + 500u), false, true);
        const int32_t added = read_with(0, 700, true, false);
        const int32_t top = read_with(0, 4000, true, true);
        b.verdict("saturated it stops at zero; added it adds; both, it stops at full scale",
                  clamped == 0 && away_signed(added, base + 700) <= l.error && top == 4095);
        const bool gone = A::offset_off(0);
        const int32_t other = read_with(3, 256, false, false);
        (void)A::select_channel(level_[1].channel);
        const uint32_t untouched = A::read();
        b.verdict("off, it is gone; the fourth works as the first; another channel is untouched",
                  gone && away_signed(other, base - 256) <= l.error && near(untouched, level_[1]));
        b.verdict("refused: an offset that does not exist, a value of 13 bits, a channel that is none",
                  !A::offset(4, 1, 1) && !A::offset(0, 1, 4096) && !A::offset(0, A::channels, 1) && !A::offset_off(4));
        (void)A::offset_off(3);
        const bool eight = A::configure(Config{.resolution = AdcRes::bits8, .sample = longest});
        b.verdict("at eight bits an offset whose low four are not zero is refused",
                  eight && !A::offset(0, l.channel, 0x108) && A::offset(0, l.channel, 0x100) && A::offset_off(0));
        // Left-aligned and signed: figure 270, one place lower than unsigned.
        const bool lefted = A::configure(Config{.left_aligned = true, .sample = longest}) &&
                            A::offset(0, l.channel, static_cast<uint16_t>(base + 300u)) && A::select_channel(l.channel);
        const int32_t signed_left = static_cast<int16_t>(A::read());
        b.verdict("signed and left-aligned: the sign on top, three zeros below",
                  lefted && (signed_left & 7) == 0 && away_signed(signed_left / 8, -300) <= l.error);
        (void)A::offset_off(0);
        done();
    }
    static uint32_t supply_from(uint32_t code) {
        return (uint32_t{C::Factory::characterization_mv} * C::Factory::vrefint_cal() + code / 2u) / code;
    }

    // =============================================================================
    // f - the regular sequence
    // =============================================================================

    /// `n` results in order from rank `from` of a walk of `ranks`, each read
    /// when it is there; what EOS and ADSTART said after the last.
    static bool read_walk(uint32_t from, uint32_t n, uint8_t ranks) {
        for (uint32_t i = from; i < from + n; ++i) {
            uint16_t v = 0;
            const Level& due = rank_level(i % ranks);
            if (!taken(v) || !near(v, due)) {
                say("result ", i, ": ", v, " for ", due.code, " of channel ", due.channel);
                return false;
            }
        }
        return true;
    }
    static void sequences() {
        auto& b = Desk::bench;
        if (!ready("the converter up", prepare(Config{.auto_delay = true, .sample = longest}))) {
            return;
        }
        bool named = set_walk(16) && A::sequence_length() == 16u;
        for (uint8_t i = 0; i < 16u; ++i) {
            named = named && A::sequence_channel(i) == rank_channel(i);
        }
        b.verdict("sixteen ranks written, and read back rank by rank", named && A::selected() == rank_channel(0));
        A::clear_flags(AdcFlag::sequence_done);
        A::start();
        const bool first15 = read_walk(0, 15, 16);
        const bool early = A::sequence_done();
        const bool last = read_walk(15, 1, 16);
        b.verdict("one start converts the sixteen in order, EOS after the last and the group at rest",
                  first15 && !early && last && A::sequence_done() && !A::converting());
        const uint8_t bad[2] = {1, A::channels};
        std::array<uint8_t, 17> many{};
        many.fill(rank_channel(0));
        b.verdict("refused, the sequence as it was: no rank, seventeen, a channel that is none, no list",
                  !A::sequence(bad, 0) && !A::sequence(many.data(), 17) && !A::sequence(bad, 2) && !A::sequence(nullptr, 1) &&
                      A::sequence_length() == 16u && A::sequence_channel(1) == rank_channel(1));

        const bool cont = A::configure(Config{.continuous = true, .auto_delay = true, .sample = longest}) && set_walk(5);
        A::clear_flags(AdcFlag::sequence_done);
        A::start();
        const bool laps = read_walk(0, 17, 5);
        b.verdict("continuous: the sequence again and again, the group still running", cont && laps && A::converting());
        b.verdict("running, it refuses another configuration, a sampling time, an offset, a watchdog",
                  !A::configure(Config{}) && !A::sample_time(1, longest) && !A::offset(0, 1, 1) && !A::offset_off(0) &&
                      !A::watchdog1(0, 1) && !A::watchdog1_off() && !A::watchdog2(1, 0, 1) && !A::set_calibration(1, 1));
        // Another sequence while it runs: stopped, rewritten, started again.
        const uint8_t two[2] = {level_[1].channel, level_[0].channel};
        const bool swapped = A::sequence(two, 2) && A::converting();
        uint16_t v0 = 0;
        uint16_t v1 = 0;
        const bool got = taken(v0) && taken(v1);
        b.verdict("a new sequence on a running group starts from its first rank, nothing of the old one left",
                  swapped && got && near(v0, level_[1]) && near(v1, level_[0]));
        b.verdict("stop(): the group at rest, and again true", A::stop() && !A::converting() && A::stop());

        // Three at a time out of seven: 3, 3, 1, and from the first again.
        const bool disc = A::configure(Config{.discontinuous = 3, .auto_delay = true, .sample = longest}) && set_walk(7);
        bool parts = disc;
        uint32_t from = 0;
        for (const uint8_t n : {uint8_t{3}, uint8_t{3}, uint8_t{1}, uint8_t{3}}) {
            A::clear_flags(AdcFlag::sequence_done);
            A::start();
            parts = parts && read_walk(from, n, 7);
            parts = parts && wait([] { return !A::converting(); }, budget) && A::sequence_done() == (n == 1u);
            from = (from + n) % 7u;
        }
        b.verdict("discontinuous, three a start out of seven: 3, 3, 1 with EOS, then from the first", parts);
        done();
    }

    // =============================================================================
    // g - results left unread
    // =============================================================================

    static void unread() {
        auto& b = Desk::bench;
        if (!ready("the converter up", prepare())) {
            return;
        }
        // One result left: "ADSTART bit should not be set if the EOC flag is
        // still high" (28.4.15).
        (void)A::select_channel(level_[0].channel);
        A::start();
        const bool one = wait_flag(AdcFlag::converted);
        (void)A::select_channel(level_[1].channel);
        uint16_t v = 0;
        const bool read = A::read(v);
        b.verdict("a result nobody read, then another channel asked for: the new one is the new one",
                  one && read && near(v, level_[1]));
        // The end of the sequence before stays told until somebody clears it.
        // The next one raises the same flag, but a conversion later.
        A::start();
        const bool told_still = A::sequence_done();
        const bool next = wait_flag(AdcFlag::converted);
        A::clear_flags(AdcFlag::sequence_done);
        A::start();
        const bool not_told = !A::sequence_done();
        b.verdict("start() leaves the end of the sequence before to whoever clears it",
                  told_still && next && not_told && wait_flag(AdcFlag::sequence_done));

        // More than wait: an overrun leaves the first of them and no other,
        // whether one may wait or three (measured on an STM32H562RG), and
        // loses what comes after it. A datum lost tells at once what it would
        // have told, so the group is at rest.
        constexpr uint8_t kept = A::data_stages;
        constexpr uint8_t ranks = kept + 2u;
        const bool set = set_walk(ranks);
        A::clear_flags(AdcFlag::overrun | AdcFlag::sequence_done);
        A::start();
        const bool ended = over_unread(ranks) && !A::converting() && A::sequence_done();
        const bool over = A::overrun();
        const uint16_t kept_one = A::result();
        const bool emptied = !wait([] { return A::ready(); }, 64);
        const uint16_t same = A::result();
        b.verdict("a sequence two longer than what waits: an overrun, the first datum left and no other",
                  set && ended && over && near(kept_one, rank_level(0)) && emptied && same == kept_one);
        // While OVR stands every later result is lost, so start() clears it: a
        // start that did not would hand out the first rank's datum again.
        const bool other = A::select_channel(level_[1].channel) && A::overrun();
        const bool fresh_one = A::read(v);
        b.verdict("the overrun left standing, then one channel asked for: start() clears it, and the result is its own",
                  other && fresh_one && !A::overrun() && near(v, level_[1]));

        // What a datum tells comes with it: EOS and the fall of ADSTART with
        // the last, so both wait for the reads of those before.
        const bool again = set_walk(kept);
        A::clear_flags(AdcFlag::sequence_done);
        A::start();
        bool fits = again && over_unread(kept) && !A::overrun();
        for (uint8_t i = 0; i < kept; ++i) {
            const bool up = wait_flag(AdcFlag::converted);
            const bool final = i + 1u == kept;
            const bool runs = final ? !at_rest() : A::converting();
            const bool last = A::sequence_done();
            const uint16_t d = A::result();
            if (!up || last != final || runs == final || !near(d, rank_level(i))) {
                say("datum ", i, ": ", d, " for ", rank_level(i).code, ", EOC ", up, ", EOS ", last, ", ADSTART ", runs);
                fits = false;
            }
        }
        b.verdict("a sequence of exactly what waits is no overrun: each in order, EOS up and ADSTART down with the last alone",
                  fits && !A::ready());

        // EOC falls at a read and takes some cycles to come back, so how many
        // results this loop takes is the core's affair; none is lost by it.
        A::start();
        bool resumed = over_unread(kept);
        uint8_t taken_so = 0;
        while (taken_so < kept && A::ready()) {
            resumed = near(A::result(), rank_level(taken_so)) && resumed;
            ++taken_so;
        }
        say("results read for as long as EOC was up: ", taken_so, " of ", kept);
        for (uint8_t i = taken_so; i < kept; ++i) {
            resumed = taken(v) && near(v, rank_level(i)) && resumed;
        }
        b.verdict("read for as long as EOC is up, then with EOC waited for: every result once, in order",
                  resumed && !A::ready());

        A::start();
        const bool unread_all = over_unread(kept);
        A::clear_flags(AdcFlag::sequence_done);
        A::discard();
        b.verdict("all of it left unread and thrown away: the group at rest, and EOS up where more than one waits",
                  unread_all && !A::ready() && !A::converting() && A::sequence_done() == (kept > 1u));

        // One level first and another behind it: a datum left over from the
        // sequence before shifts the order, or stands where the first is due.
        std::array<uint8_t, kept> order{};
        order.fill(level_[1].channel);
        order[0] = level_[0].channel;
        bool anew = A::sequence(order.data(), kept);
        for (const bool one_read : {false, true}) {
            A::start();
            anew = over_unread(kept) && anew;
            if (one_read) {
                (void)A::result();   // and start() right behind it, EOC not back
            }
            A::start();
            for (uint8_t i = 0; i < kept; ++i) {
                const Level& due = level_[i == 0u ? 0u : 1u];
                if (!taken(v) || !near(v, due)) {
                    say(one_read ? "one read, " : "none read, ", "datum ", i, ": ", v, " for ", due.code);
                    anew = false;
                }
            }
            anew = anew && at_rest() && !A::ready() && !A::overrun();
        }
        b.verdict("start() over results left unread, all or all but one: the new sequence's own, whole and in order", anew);

        // Every datum left is the second level's, the one asked for the first's.
        order.fill(level_[1].channel);
        bool moved = A::sequence(order.data(), kept);
        A::start();
        moved = over_unread(kept) && moved;
        moved = A::select_channel(level_[0].channel) && moved;
        moved = moved && !A::converting();
        A::discard();   // so that a result there now is of a conversion just made
        moved = moved && !over_unread(1) && A::read(v);
        b.verdict("all of it left unread, then one channel asked for: nothing started by that, and its result its own",
                  moved && near(v, level_[0]));
        bool halted = A::sequence(order.data(), kept);
        A::start();
        halted = over_unread(kept) && halted;
        halted = A::stop() && !A::converting() && halted;
        halted = A::select_channel(level_[0].channel) && A::read(v) && halted;
        b.verdict("all of it left unread, then stop(): the group at rest, and the next result its own",
                  halted && near(v, level_[0]));

        const bool newest = A::configure(Config{.overrun_overwrite = true, .sample = longest}) && set_walk(ranks);
        A::clear_flags(AdcFlag::overrun | AdcFlag::sequence_done);
        A::start();
        const bool through = wait_flag(AdcFlag::sequence_done);
        const uint16_t d = A::result();
        b.verdict("overwriting: the last of a sequence in the data register, the overrun told",
                  newest && through && A::overrun() && near(d, rank_level(ranks - 1u)));

        // read() with the sequence before it still under way, in conversions or
        // in the results nobody read.
        const bool three = A::configure(Config{.sample = longest}) && set_walk(3);
        uint16_t r0 = 0;
        uint16_t r1 = 0;
        const bool twice = A::read(r0) && A::read(r1);
        const bool rest = A::stop();
        b.verdict("read() twice over a sequence of three: its first rank both times",
                  three && twice && near(r0, rank_level(0)) && near(r1, rank_level(0)) && rest);
        const bool lap = A::configure(Config{.continuous = true, .auto_delay = true, .sample = longest}) && set_walk(3);
        const bool later = A::read(r0) && A::read(r1);
        const bool running = A::converting() && A::stop();
        b.verdict("read() twice in continuous mode: the first rank, then a later one, the sequence not started over",
                  lap && later && near(r0, rank_level(0)) && !near(r1, rank_level(0)) && running);

        // A running group left to itself, then turned to another channel.
        const bool runs = A::configure(Config{.continuous = true, .sample = longest}) && A::select_channel(level_[0].channel);
        A::clear_flags(AdcFlag::overrun);
        A::start();
        const bool overran = wait([] { return A::overrun(); }, budget);
        const bool turned = A::select_channel(level_[1].channel);
        uint16_t f = 0;
        const bool fresh = taken(f);
        const bool stopped = A::stop();
        b.verdict("a running group nobody reads, turned to another channel: the first result is that channel's",
                  runs && overran && turned && fresh && near(f, level_[1]) && stopped);
        const bool single = A::configure(Config{.sample = longest}) && A::select_channel(level_[0].channel);
        const uint16_t last = A::read();
        b.verdict("stopped with results waiting, then one read: a new one", single && near(last, level_[0]));
        b.verdict("read() is refused under a hardware trigger",
                  A::configure(Config{.trigger = Desk::trigger, .edge = AdcEdge::rising, .sample = longest}) && !A::read(v) &&
                      A::read() == 0u && !A::converting());
        done();
    }

    // =============================================================================
    // h - the injected group
    // =============================================================================

    /// The injected data against the walk, from its step `from`.
    static bool injected_right(uint8_t ranks, uint8_t from = 0) {
        for (uint8_t i = 0; i < ranks; ++i) {
            const int16_t v = A::injected_result(i);
            const Level& l = rank_level(from + i);
            if (v < 0 || !near(static_cast<uint32_t>(v), l)) {
                say("injected ", i, ": ", v, " for ", l.code);
                return false;
            }
        }
        return true;
    }
    static bool inject(uint8_t ranks, AdcEdge edge = AdcEdge::none, uint8_t from = 0) {
        std::array<uint8_t, 4> order{};
        for (uint8_t i = 0; i < ranks; ++i) {
            order[i] = rank_channel(from + i);
        }
        return A::injected_sequence(order.data(), ranks, Desk::injected_trigger, edge);
    }
    static void injected() {
        auto& b = Desk::bench;
        if (!ready("the converter up", prepare(Config{.continuous = true, .auto_delay = false, .overrun_overwrite = true,
                                                      .sample = longest}))) {
            return;
        }
        constexpr uint32_t both = AdcFlag::injected_done | AdcFlag::injected_converted;
        const bool set = inject(4) && A::select_channel(level_[1].channel);
        A::start();
        A::clear_flags(both);
        A::start_injected();
        const bool ended = wait([] { return A::injected_done(); }, budget);
        const bool rests = !A::converting_injected();
        b.verdict("four ranks over a continuous regular group: four registers, in order, and the group at rest",
                  set && ended && rests && injected_right(4));
        // The conversion in flight was given up for it and made again: the
        // regular group goes on, and gives its own channel.
        A::discard();
        uint16_t v = 0;
        const bool goes_on = taken(v) && taken(v);
        b.verdict("the regular group goes on after it with its own channel", goes_on && A::converting() && near(v, level_[1]));
        (void)A::stop();

        A::clear_flags(both);
        const uint8_t bad[1] = {A::channels};
        const uint8_t one[5] = {level_[0].channel, level_[1].channel, level_[0].channel, level_[1].channel, level_[0].channel};
        b.verdict("refused: no rank, five, a channel that is none, no list",
                  !A::injected_sequence(one, 0) && !A::injected_sequence(one, 5) && !A::injected_sequence(bad, 1) &&
                      !A::injected_sequence(nullptr, 1));

        // JAUTO: the injected ranks after the regular ones, one start.
        const bool jauto = A::configure(Config{.overrun_overwrite = true, .sample = longest, .injected_auto = true}) && inject(2) &&
                           A::select_channel(level_[1].channel);
        A::clear_flags(both);
        A::start();
        const bool followed = wait([] { return A::injected_done(); }, budget);
        const uint16_t regular = A::result();
        b.verdict("automatic injection: the regular rank, then the injected two, from one start",
                  jauto && followed && near(regular, level_[1]) && injected_right(2));

        // One rank a trigger.
        const bool single = A::configure(Config{.sample = longest, .injected_discontinuous = true}) && inject(3);
        bool steps = single;
        for (uint8_t i = 0; i < 3u; ++i) {
            A::clear_flags(both);
            A::start_injected();
            steps = steps && wait([] { return A::flag(AdcFlag::injected_converted); }, budget) &&
                    wait([] { return !A::converting_injected(); }, budget) && A::injected_done() == (i == 2u);
        }
        b.verdict("discontinuous: a rank a start, the end told with the third", steps && injected_right(3));

        // stop() of a sequence under way: above ten HCLK an ADC cycle its end
        // is waited for (ES0565 2.7.5), below that it is cut short. The other
        // roads want the source off, as in letter c.
        (void)A::configure(Config{.sample = longest});
        source_away();
        bool stops = stopped_under_way(Desk::usual);
        for (const Clocks& road : Desk::others) {
            stops = stopped_under_way(road) && stops;
        }
        b.verdict("stop() of a sequence under way: cut short, or its end waited for where HCLK is above ten times the "
                  "ADC clock", stops);
        b.verdict("there, a sequence stopped with the end of an earlier one still told: its own end is waited for",
                  stopped_after_another());
        b.verdict("there, a group whose edge does not come: stopped in the time a sequence sets", stopped_with_no_edge());
        (void)A::release();
        (void)A::init(Desk::clock, Config{.sample = longest}, Desk::usual);

        if constexpr (Desk::paced) {
            injected_by_edge();
        } else {
            b.skip("the injected group by a hardware edge: this desk has no timer");
        }
        done();
    }
    static bool stopped_under_way(const Clocks& road) {
        (void)A::release();
        if (!A::init(Desk::clock, Config{.sample = longest}, road) || !inject(4)) {
            return false;
        }
        const bool waited = C::template hclk_hz<typename Desk::Clock> > 10u * Common::adc_hz();
        A::clear_flags(AdcFlag::injected_done | AdcFlag::injected_converted);
        A::start_injected();
        const bool stopped = A::stop() && !A::converting_injected();
        return stopped && A::injected_done() == waited && (!waited || injected_right(4));
    }
    /// The desk's first road with HCLK above ten times the ADC clock.
    static constexpr size_t slow_road() {
        size_t i = 0;
        while (i < std::size(Desk::others) &&
               C::template hclk_hz<typename Desk::Clock> <= 10u * adc_clock_hz<typename Desk::Clock>(Desk::others[i])) {
            ++i;
        }
        return i;
    }
    static_assert(slow_road() < std::size(Desk::others),
                  "one of the desk's other roads has HCLK above ten times the ADC clock");
    static bool stopped_after_another() {
        (void)A::release();
        if (!A::init(Desk::clock, Config{.sample = longest}, Desk::others[slow_road()]) || !inject(4)) {
            return false;
        }
        A::clear_flags(AdcFlag::injected_done);
        A::start_injected();
        const bool first = wait([] { return A::injected_done() && !A::converting_injected(); }, 64u * budget) && injected_right(4);
        const bool other = inject(4, AdcEdge::none, 1);   // JEOS left up
        A::start_injected();
        return first && other && A::stop() && !A::converting_injected() && A::injected_done() && injected_right(4, 1);
    }
    /// stop() allows a look for every two HCLK cycles of a sequence, and what
    /// a look costs is the core's and the compiler's (on an STM32H562RG 21
    /// cycles), so the cost is measured here with the driver's own looks:
    /// stop(spins) of the same group, bounded at a quarter of them. Four times
    /// that is the whole wait, each quarter with a start and a stop of its own,
    /// within what the looks differ among themselves. A look costs between
    /// nothing and twice the mean, so its deviation is a mean at most, and the
    /// mean of q looks and that of 4q differ by five sigma at most, 5 x
    /// sqrt(1/q + 1/4q) = 5.6 / sqrt(q) of it: under an eighth from 2007 looks
    /// on, and with HCLK above ten ADC cycles four of the longest conversions
    /// make a quarter of 3275 or more. At the other end the wait is no shorter
    /// than the sequence it might be cutting.
    static bool stopped_with_no_edge() {
        (void)A::release();
        if (!A::init(Desk::clock, Config{.sample = longest}, Desk::others[slow_road()]) || !inject(4, AdcEdge::rising)) {
            return false;
        }
        bool good = true;
        const auto timed = [&](uint32_t spins) {
            A::clear_flags(AdcFlag::injected_done);
            A::start_injected();
            good = good && A::converting_injected();
            typename C::Guard guard;
            const uint32_t t0 = Desk::cycles();
            good = A::stop(spins) && good;
            const uint32_t t = Desk::cycles() - t0;
            good = good && !A::converting_injected();
            return t;
        };
        constexpr uint32_t half_cycles = 4u * adc_conversion_half_cycles(longest, false, AdcRes::bits12) + 16u;
        const uint32_t sequence = in_core(half_cycles);
        const uint32_t ratio = (C::template hclk_hz<typename Desk::Clock> + Common::adc_hz() - 1u) / Common::adc_hz();
        const uint32_t looks = half_cycles * ratio / 4u;
        (void)timed(looks / 4u);   // once for the caches
        const uint32_t quarter = timed(looks / 4u);
        const uint32_t t = timed(0x100000u);
        const uint32_t most = 4u * quarter + quarter / 2u;
        say("a sequence is ", sequence, " core cycles; stopped in ", t, ", ", looks, " looks; ", most, " at most");
        return good && t >= sequence && t <= most;
    }
    static void injected_by_edge() {
        auto& b = Desk::bench;
        constexpr uint32_t both = AdcFlag::injected_done | AdcFlag::injected_converted;
        const uint32_t period = slow_period(4);
        const bool armed = A::configure(Config{.sample = longest}) && inject(2, AdcEdge::rising);
        A::clear_flags(both);
        A::start_injected();
        pause(period);
        const bool waits = !A::injected_done() && A::converting_injected();
        b.verdict("armed for a trigger, it refuses another sequence and another configuration",
                  !inject(1) && !A::configure(Config{}));
        Desk::pace(period, period / 2u);
        const bool came = wait([] { return A::injected_done(); }, budget);
        const bool still = A::converting_injected();
        A::clear_flags(both);
        const bool more = wait([] { return A::injected_done(); }, budget);
        Desk::pace_off();
        b.verdict("by a trigger: nothing before the edge, a sequence at each, the group still armed",
                  armed && waits && came && still && more && injected_right(2));
        A::clear_flags(both);
        pause(2u * period);
        b.verdict("stop(): disarmed", A::stop() && !A::converting_injected());
    }
    /// A pace that leaves `conversions` of the longest and the core's own work
    /// room in a period: forty looks at a flag.
    static uint32_t slow_period(uint32_t conversions) {
        return conversions * in_core(adc_conversion_half_cycles(longest, false, AdcRes::bits12) + 8u) + 40u * turn();
    }

    // =============================================================================
    // i - the watchdogs
    // =============================================================================

    /// Whether `flag` comes up within `n` conversions, and at which.
    static uint8_t tripped_at(uint32_t flag, uint8_t n) {
        A::clear_flags(flag);
        for (uint8_t i = 1; i <= n; ++i) {
            (void)A::read();
            if (A::flag(flag)) {
                return i;
            }
        }
        return 0;
    }
    static void watchdogs() {
        auto& b = Desk::bench;
        if (!ready("the converter up", prepare())) {
            return;
        }
        const Level l = level_[0];
        const uint16_t at = static_cast<uint16_t>(l.code);
        const uint16_t margin = static_cast<uint16_t>(4u * l.error + 20u);
        const uint16_t low = static_cast<uint16_t>(at - margin);
        const uint16_t high = static_cast<uint16_t>(at + margin);
        (void)A::select_channel(l.channel);
        using F = AdcFlag;
        const bool set = A::watchdog1(low, high);
        const bool quiet = tripped_at(F::watchdog1, 3) == 0u;
        const bool under = A::watchdog1(high, 4095) && tripped_at(F::watchdog1, 1) == 1u;
        const bool above = A::watchdog1(0, low) && tripped_at(F::watchdog1, 1) == 1u;
        b.verdict("the first, on every channel: quiet inside its window, told below it and above it", set && quiet && under && above);
        const bool others = A::watchdog1(0, low, true, false, true, level_[1].channel) && tripped_at(F::watchdog1, 2) == 0u;
        const bool mine = A::watchdog1(0, low, true, false, true, l.channel) && tripped_at(F::watchdog1, 1) == 1u;
        b.verdict("on one channel: another's conversion does not count, its own does", others && mine);
        // The filter counts detections in a row, and the ones above left it
        // counting: a conversion inside the window puts it back.
        const bool filtered = A::watchdog1(low, high, true, false, true, l.channel, 4) && tripped_at(F::watchdog1, 1) == 0u &&
                              A::watchdog_thresholds(1, 0, low);
        const uint8_t fourth = tripped_at(F::watchdog1, 6);
        b.verdict("its filter: told at the fourth conversion in a row, the thresholds moved live keeping it",
                  filtered && fourth == 4u);
        // A new configuration does not (measured on an STM32H562RG).
        const bool anew = A::watchdog1(0, low, true, false, true, l.channel, 4) && tripped_at(F::watchdog1, 6) == 1u &&
                          A::watchdog1(low, high, true, false, true, l.channel, 4) && tripped_at(F::watchdog1, 1) == 0u &&
                          A::watchdog1(0, low, true, false, true, l.channel, 4) && tripped_at(F::watchdog1, 6) == 4u;
        b.verdict("its count outlives a new configuration, and a conversion inside the window ends it", anew);
        const uint32_t cfgr = A::regs().CFGR;
        const bool kept = A::configure(Config{.sample = longest}) && uint32_t{A::regs().CFGR} == cfgr;
        const bool off = A::watchdog1_off() && tripped_at(F::watchdog1, 5) == 0u;
        b.verdict("configure() keeps it, watchdog1_off() ends it", kept && off);

        const uint8_t low8 = static_cast<uint8_t>(low >> 4);
        const uint8_t high8 = static_cast<uint8_t>((high >> 4) + 1u);
        const uint32_t bit = 1u << l.channel;
        const auto pair_of = [&](uint32_t flag, uint8_t which, auto&& arm) {
            const bool inside = arm(bit, low8, high8) && tripped_at(flag, 3) == 0u;
            const bool below = arm(bit, high8, 0xFF) && tripped_at(flag, 1) == 1u;
            const bool over = arm(bit, 0, static_cast<uint8_t>(low8 - 1u)) && tripped_at(flag, 1) == 1u;
            const bool live = A::watchdog_thresholds(which, low8, high8) && tripped_at(flag, 3) == 0u &&
                              A::watchdog_thresholds(which, high8, 0xFF) && tripped_at(flag, 1) == 1u;
            const bool elsewhere = arm(1u << level_[1].channel, 0, 1) && tripped_at(flag, 2) == 0u;
            const bool ended = arm(0, 0, 1) && tripped_at(flag, 2) == 0u;
            return inside && below && over && live && elsewhere && ended;
        };
        b.verdict("the second: a mask of channels and eight bits, its thresholds moved live",
                  pair_of(F::watchdog2, 2, [](uint32_t m, uint8_t lo, uint8_t hi) { return A::watchdog2(m, lo, hi); }));
        b.verdict("the third, the same",
                  pair_of(F::watchdog3, 3, [](uint32_t m, uint8_t lo, uint8_t hi) { return A::watchdog3(m, lo, hi); }));
        b.verdict("refused: a threshold too wide, a filter of nine, a channel that is none, a fourth watchdog",
                  !A::watchdog1(0, 4096) && !A::watchdog1(4096, 0) && !A::watchdog1(0, 1, true, false, false, 0, 9) &&
                      !A::watchdog1(0, 1, true, false, false, 0, 0) && !A::watchdog1(0, 1, true, false, true, A::channels) &&
                      !A::watchdog2(1u << A::channels, 0, 1) && !A::watchdog3(1u << A::channels, 0, 1) &&
                      !A::watchdog_thresholds(1, 0, 4096) && !A::watchdog_thresholds(2, 0, 256) &&
                      !A::watchdog_thresholds(3, 256, 0) && !A::watchdog_thresholds(4, 0, 1) &&
                      !A::watchdog_thresholds(0, 0, 1));

        // The injected group's own guard.
        const uint8_t one[1] = {l.channel};
        const auto injected_trips = [&] {
            A::clear_flags(F::watchdog1 | F::injected_done);
            A::start_injected();
            (void)wait([] { return A::injected_done(); }, budget);
            return A::flag(F::watchdog1);
        };
        const bool j = A::injected_sequence(one, 1);
        const bool regular_only = A::watchdog1(0, low, true, false) && !injected_trips();
        const bool injected_only = A::watchdog1(0, low, false, true) && injected_trips() && tripped_at(F::watchdog1, 2) == 0u;
        b.verdict("on the regular group alone it lets the injected one pass, and the other way round",
                  j && regular_only && injected_only);

        // Which side of an offset it stands on is the chip's (28.4.26).
        const uint16_t shift = static_cast<uint16_t>(4u * margin);
        const bool moved = A::offset(0, l.channel, shift, false, true) &&
                           A::watchdog1(static_cast<uint16_t>(low - shift), static_cast<uint16_t>(high - shift));
        const bool trips_after = tripped_at(F::watchdog1, 2) != 0u;
        b.verdict("a datum with an offset: compared on the side the chip's table says",
                  moved && trips_after == !A::watchdog_after_offset);
        (void)A::offset_off(0);

        const bool six = A::configure(Config{.resolution = AdcRes::bits6, .sample = longest});
        b.verdict("at six bits, thresholds with low bits set are refused, by the first and by the second",
                  six && !A::watchdog1(0x01, 0xFC0) && !A::watchdog1(0, 0xFFF) && A::watchdog1(0, 0xFC0) &&
                      !A::watchdog2(bit, 1, 0xFC) && !A::watchdog3(bit, 0, 0xFE) && A::watchdog2(0, 0, 0xFC));
        done();
    }

    // =============================================================================
    // j - the oversampler
    // =============================================================================

    static void oversampler() {
        auto& b = Desk::bench;
        if (!ready("the converter up", prepare())) {
            return;
        }
        const Level l = level_[0];
        (void)A::select_channel(l.channel);
        const auto summed = [&](AdcOversampling r, uint8_t shift, uint32_t& v) {
            const bool ok = A::configure(Config{.sample = longest, .oversample = true, .ratio = r, .shift = shift});
            v = A::read();
            const uint32_t n = adc_oversampling_ratio(r);
            say("x", n, " >> ", shift, ": ", v, " for ", (l.code * n) >> shift, ", steps ", A::result_steps());
            // Every conversion of the sum may be off by the reading's error; the
            // rounding is half a count.
            return ok && away(v, (l.code * n) >> shift) <= ((l.error * n) >> shift) + 1u &&
                   A::result_steps() == (4096u * n) >> shift;
        };
        uint32_t v = 0;
        bool all = true;
        for (const auto& [r, shift] : {std::pair{AdcOversampling::x2, uint8_t{0}}, std::pair{AdcOversampling::x4, uint8_t{2}},
                                       std::pair{AdcOversampling::x8, uint8_t{0}}, std::pair{AdcOversampling::x16, uint8_t{0}},
                                       std::pair{AdcOversampling::x16, uint8_t{8}}, std::pair{AdcOversampling::x32, uint8_t{1}},
                                       std::pair{AdcOversampling::x64, uint8_t{6}}, std::pair{AdcOversampling::x128, uint8_t{3}},
                                       std::pair{AdcOversampling::x256, uint8_t{8}}}) {
            all = summed(r, shift, v) && all;
        }
        b.verdict("sums of 2 to 256 conversions, shifted by 0 to 8, and result_steps() with them", all);
        const uint32_t mv = A::vdda_mv(static_cast<uint16_t>(v));
        b.verdict("vdda_mv() of an oversampled datum is that of a plain one",
                  away(mv, supply_from(l.code)) <= supply_from(l.code) * (l.error + 1u) / l.code + 1u);
        b.verdict("an offset is refused while it is on", !A::offset(0, l.channel, 16));

        // One result is N conversions long.
        const bool set = A::configure(Config{.overrun_overwrite = true, .sample = AdcSampleTime::c12_5, .oversample = true,
                                             .ratio = AdcOversampling::x4, .shift = 2});
        b.verdict("x4: a result every four conversions", set && twelve("x4", 4u * 50u, turn()));

        // One trigger a conversion: four edges for a result. Software cannot
        // give them, and that is refused.
        Config stepped{.trigger = Desk::trigger, .edge = AdcEdge::none, .sample = longest, .oversample = true,
                       .ratio = AdcOversampling::x4, .shift = 2, .triggered_oversampling = true, .resumed_oversampling = true};
        b.verdict("triggered by software: refused", !A::configure(stepped));
        (void)A::select_channel(l.channel);
        if constexpr (Desk::paced) {
            stepped.edge = AdcEdge::rising;
            const uint32_t period = slow_period(1);
            const bool each = A::configure(stepped);
            A::start();
            Desk::pace(period, period / 2u);
            // Three results after the first, twelve edges: the slack is letter k's.
            const uint32_t t = beats(3, l, 1);
            Desk::pace_off();
            say("triggered: three results in ", t, " core cycles, an edge every ", period);
            b.verdict("triggered: a conversion an edge, a result every fourth",
                      each && away(t, 12u * period) <= in_core(4) + 3u * turn() && A::stop());
        } else {
            b.skip("the triggered oversampler: this desk has no timer");
        }

        const uint8_t one[1] = {l.channel};
        const bool inj = A::configure(Config{.sample = longest, .oversample_injected = true, .ratio = AdcOversampling::x8}) &&
                         A::injected_sequence(one, 1);
        A::clear_flags(AdcFlag::injected_done);
        A::start_injected();
        const bool ended = wait([] { return A::injected_done(); }, budget);
        const uint32_t sum = static_cast<uint16_t>(A::injected_result(0));
        const uint32_t plain = A::read();
        b.verdict("the injected group alone: its sum of eight, the regular one plain",
                  inj && ended && away(sum, 8u * l.code) <= 8u * l.error && near(plain, l));

        // The watchdog looks at bits 15:4 of the datum (28.4.29).
        const bool guarded = A::configure(Config{.sample = longest, .oversample = true, .ratio = AdcOversampling::x16}) &&
                             A::watchdog1(static_cast<uint16_t>(l.code - 100u), static_cast<uint16_t>(l.code + 101u)) &&
                             tripped_at(AdcFlag::watchdog1, 2) == 0u &&
                             A::watchdog1(static_cast<uint16_t>(l.code + 101u), 4095) && tripped_at(AdcFlag::watchdog1, 1) == 1u;
        b.verdict("the watchdog on a sum of sixteen: its upper twelve bits", guarded);
        done();
    }

    // =============================================================================
    // k - a hardware pace
    // =============================================================================

    /// Core cycles from the first of `n` + 1 results to the last, each read as
    /// it comes; every value right. 0 when one does not come.
    static uint32_t beats(uint8_t n, const Level& l, uint32_t more = 0) {
        uint16_t v = 0;
        if (!taken(v)) {
            return 0;
        }
        const uint32_t t0 = Desk::cycles();
        for (uint8_t i = 0; i < n; ++i) {
            if (!taken(v) || !near(v, l, more)) {
                say("beat ", i, ": ", v, " for ", l.code);
                return 0;
            }
        }
        return Desk::cycles() - t0;
    }
    static void paced() {
        if constexpr (Desk::paced) {
            by_edges();
        } else {
            Desk::bench.skip("a hardware pace: this desk has no timer");
        }
    }
    static void by_edges() {
        auto& b = Desk::bench;
        if (!ready("the converter up", prepare())) {
            return;
        }
        const Level l = level_[0];
        const uint32_t period = slow_period(1);
        const uint32_t loop = 3u * turn();
        const uint32_t conversion = in_core(adc_conversion_half_cycles(longest, false, AdcRes::bits12));
        constexpr uint8_t n = 12;
        const auto run = [&](const Config& c, uint32_t every, uint32_t high) {
            bool ok = A::configure(c) && A::select_channel(l.channel);
            A::clear_flags(AdcFlag::overrun);
            A::start();
            ok = ok && A::converting();
            pause(2u * conversion);
            ok = ok && !A::ready();   // no edge yet
            Desk::pace(every, high);
            const uint32_t t = beats(n, l);
            Desk::pace_off();
            return ok && A::stop() ? t : 0u;
        };
        const Config up{.trigger = Desk::trigger, .edge = AdcEdge::rising, .sample = longest};
        Config down = up;
        down.edge = AdcEdge::falling;
        Config both = up;
        both.edge = AdcEdge::both;
        // An ADC cycle and the looks at either end: what separates two results
        // from the edges that made them.
        const uint32_t slack = in_core(4) + loop;
        const uint32_t rising = run(up, period, period / 2u);
        const uint32_t falling = run(down, period, period / 2u);
        const uint32_t each = run(both, 2u * period, period);
        say("a period of ", period, ": twelve in ", rising, " rising, ", falling, " falling; both edges of twice it, ", each);
        b.verdict("a conversion at every rising edge, and none before the first", away(rising, n * period) <= slack);
        b.verdict("at every falling edge", away(falling, n * period) <= slack);
        b.verdict("at both", away(each, n * period) <= slack);

        // Edges faster than a conversion: those that find it busy are ignored
        // (28.4.18), so a conversion starts at the first edge after the end of
        // the last. The period is long enough that the start's latency, four
        // ADC cycles at most, cannot move the end across an edge.
        const uint32_t fast = conversion * 2u / 5u;   // two and a half in one: every third edge
        if (loop > fast) {
            b.skip("edges during a conversion: this core cannot tell one from the next");
        } else {
            const uint32_t third = run(up, fast, fast / 2u);
            b.verdict("edges that come during a conversion are ignored", away(third, n * 3u * fast) <= slack);
        }

        // The two other samplings (28.4.12), with 2.5 cycles programmed: far too
        // short for the reference. What makes the value right is the time the
        // mode gives instead: since the last conversion, or the trigger's high.
        Config bulb = up;
        bulb.sample = AdcSampleTime::c2_5;
        bulb.sampling = AdcSampling::bulb;
        const uint32_t held = run_bulb(bulb, period, l);
        b.verdict("bulb: sampling since the last conversion", away(held, n * period) <= slack);
        Config by_trigger = up;
        by_trigger.sample = AdcSampleTime::c2_5;
        by_trigger.sampling = AdcSampling::trigger_controlled;
        const uint32_t high = run(by_trigger, 2u * period, period);
        b.verdict("trigger-controlled: sampling for as long as the trigger is high", away(high, n * 2u * period) <= slack);
        done();
    }
    /// Bulb's first conversion samples for the programmed time alone: it is
    /// taken and not judged.
    static uint32_t run_bulb(const Config& c, uint32_t period, const Level& l) {
        const bool ok = A::configure(c) && A::select_channel(l.channel);
        A::start();
        Desk::pace(period, period / 2u);
        uint16_t first = 0;
        const bool began = taken(first);
        const uint32_t t = beats(12, l);
        Desk::pace_off();
        say("bulb: the first, with 2.5 cycles of sampling, read ", first);
        return ok && began && A::stop() ? t : 0u;
    }

    // =============================================================================
    // l - the interrupt
    // =============================================================================

    static bool told(uint32_t mask) {
        return wait([mask] { return (hits_ & mask) == mask; }, budget);
    }
    static void interrupts() {
        auto& b = Desk::bench;
        if (!ready("the converter up", prepare())) {
            return;
        }
        using F = AdcFlag;
        using Line = typename C::Interrupts;
        const Level l = level_[0];
        const uint8_t one[1] = {l.channel};
        const bool set = A::disable() && A::select_channel(l.channel) && A::injected_sequence(one, 1);
        A::clear_flags(F::all);
        Line::clear_pending(A::irq());
        Line::enable(A::irq());
        const auto alone = [&](const char* name, uint32_t flag, auto&& cause) {
            hits_ = 0;
            entries_ = 0;
            A::discard();
            A::clear_flags(F::all);
            A::interrupts(flag, true);
            cause();
            const bool came = told(flag);
            pause(8u * turn());
            const bool good = came && hits_ == flag && entries_ == 1u && !A::flag(flag);
            if (!good) {
                say(name, ": flags ", hex(uint32_t{hits_}), ", ", uint32_t{entries_}, " entries");
            }
            (void)A::stop();
            A::interrupts(flag, false);
            return good && A::interrupts() == 0u;
        };
        const auto convert = [] {
            A::start();
            (void)wait([] { return !A::converting(); }, budget);
        };
        const auto inject_one = [] { A::start_injected(); };
        // By hand: enable() waits for the flag that the handler takes.
        const bool ready_told = set && alone("ready", F::ready, [] { A::regs().CR = Cr::advregen | Cr::aden; });
        b.verdict("ready, by its interrupt: one entry, the flag handed back and cleared", ready_told && A::enable());
        b.verdict("the end of a sampling", alone("sampled", F::sampled, convert));
        const bool eoc = alone("converted", F::converted, convert);
        b.verdict("a result, EOC left up by isr() until the handler reads it", eoc && unread_ && near(datum_, l));
        b.verdict("the end of a sequence", alone("sequence", F::sequence_done, convert));
        const bool long_one = set_walk(A::data_stages + 1u);
        b.verdict("an overrun", long_one && alone("overrun", F::overrun, convert));
        (void)A::select_channel(l.channel);
        b.verdict("an injected result", alone("injected", F::injected_converted, inject_one));
        b.verdict("the end of an injected sequence", alone("injected end", F::injected_done, inject_one));
        const bool w1 = A::watchdog1(4000, 4095) && alone("watchdog 1", F::watchdog1, convert) && A::watchdog1_off();
        const uint32_t bit = 1u << l.channel;
        const bool w2 = A::watchdog2(bit, 0xF0, 0xFF) && alone("watchdog 2", F::watchdog2, convert) && A::watchdog2(0, 0, 0xFF);
        const bool w3 = A::watchdog3(bit, 0xF0, 0xFF) && alone("watchdog 3", F::watchdog3, convert) && A::watchdog3(0, 0, 0xFF);
        b.verdict("each of the three watchdogs", w1 && w2 && w3);
        hits_ = 0;
        A::interrupts(F::sequence_done | F::converted, true);
        convert();
        (void)told(F::sequence_done);
        b.verdict("two at once: both in what isr() hands back", hits_ == (F::sequence_done | F::converted));
        A::interrupts(F::converted, false);
        b.verdict("one taken away, the other stays", A::interrupts() == F::sequence_done);
        A::interrupts(F::all, false);
        Line::disable(A::irq());
        done();
    }

    // =============================================================================
    // m - the differential input
    // =============================================================================

    static void differential() {
        auto& b = Desk::bench;
        if constexpr (!source) {
            b.skip("the differential input: this desk has no source of known voltages");
        } else {
            constexpr uint8_t ch = channel_of(Desk::first, Desk::pad_a);
            constexpr uint8_t other = channel_of(Desk::first, Desk::pad_b);
            if constexpr (C::pad_negative_of(Desk::first, Desk::pad_b.port, Desk::pad_b.pin) != ch) {
                b.skip("the differential input: this converter does not pair the desk's two pads");
            } else {
                const Config dif{.sample = longest, .differential = 1u << ch};
                if (!ready("the converter up", prepare(dif))) {
                    return;
                }
                using Pair = AdcV3Diff<C, typename C::template Pad<Desk::pad_a>, typename C::template Pad<Desk::pad_b>>;
                A::claim(Pair{});
                A::select(Pair{});
                uint32_t worst = 0;
                for (int32_t d = -1000; d <= 1000; d += 500) {
                    Desk::source_set(0, static_cast<uint16_t>(2048 + d));
                    Desk::source_set(1, static_cast<uint16_t>(2048 - d));
                    // 28.4.7: half scale and half the difference.
                    const uint32_t e = away(A::read_settled(2), static_cast<uint32_t>(2048 + d));
                    worst = e > worst ? e : worst;
                }
                b.at_most("five differences about half the reference, the worst reading", worst, Desk::differential_error,
                          "counts off");
                const uint8_t on_b[1] = {other};
                const uint8_t mixed[2] = {ch, other};
                b.verdict("the channel on the negative pad is refused by both groups, the sequence as it was",
                          !A::select_channel(other) && !A::sequence(mixed, 2) && !A::injected_sequence(on_b, 1) &&
                              A::selected() == ch && A::sequence_length() == 1u);
                b.verdict("which channels are differential is not changed on an enabled converter",
                          !A::configure(Config{.sample = longest}) && A::configure(dif));
                if constexpr (pair) {
                    const bool up = B::init(Desk::clock, Config{.sample = longest}, Desk::usual);
                    const uint8_t there = channel_of(Desk::second, Desk::pad_b);
                    b.verdict("the neighbour is refused that pad too, enabled or not",
                              up && !B::select_channel(there) && A::disable() && !B::select_channel(there));
                    b.verdict("after release() the pad is anybody's", A::release() && B::select_channel(there));
                    b.verdict("and with the neighbour on it, the differential channel is refused, by init() and by configure()",
                              !A::init(Desk::clock, dif, Desk::usual) && uint32_t{A::regs().DIFSEL} == 0u && !A::configure(dif) &&
                                  uint32_t{A::regs().DIFSEL} == 0u);
                    constexpr uint8_t there_a[1] = {channel_of(Desk::second, Desk::pad_a)};
                    const uint8_t there_b[1] = {there};
                    const bool injected_too = B::sequence(there_a, 1) && B::injected_sequence(there_b, 1) && !A::configure(dif) &&
                                              B::injected_sequence(there_a, 1) && A::configure(dif);
                    b.verdict("its injected group counts as well, and the way is free once it lets go", injected_too);
                    if constexpr (C::pad_negative_of(Desk::second, Desk::pad_b.port, Desk::pad_b.pin) == there_a[0]) {
                        const bool freed = A::release() && B::release();
                        const bool its = B::init(Desk::clock, Config{.sample = longest, .differential = 1u << there_a[0]}, Desk::usual);
                        b.verdict("the other way round: differential on the neighbour, the pad is refused here",
                                  freed && its && A::init(Desk::clock, Config{.sample = longest}, Desk::usual) &&
                                      !A::select_channel(other) && B::release() && A::select_channel(other));
                    }
                }
                (void)A::release();
                const bool own = A::init(Desk::clock, Config{.sample = longest}, Desk::usual) && A::select_channel(other) &&
                                 A::disable() && !A::configure(dif) && A::enable() && A::select_channel(ch) && A::disable() &&
                                 A::configure(dif);
                b.verdict("a converter's own sequence is judged the same way", own);
                // Some have a negative input on another converter alone, or on none.
                bool alone = !A::configure(Config{.differential = 1u << level_ch(0)});
                for (uint8_t i = 0; i < A::channels; ++i) {
                    alone = alone && (C::channel_differential(Desk::first, i) || !A::configure(Config{.differential = 1u << i}));
                }
                b.verdict("a channel that cannot be differential on this converter is refused", alone && A::regs().DIFSEL == dif.differential);
                done();
            }
        }
    }

    // =============================================================================
    // n - the dual modes
    // =============================================================================

    static bool both_ready() {
        return wait([] { return A::ready() && B::ready(); }, budget);
    }
    /// The pair in one mode, both converters enabled, one channel each: the
    /// reference on the master, a pad on the slave.
    static bool paired(AdcDual mode, const Config& c, uint8_t delay = 0) {
        const uint8_t there[1] = {channel_of(Desk::second, pads()[1])};
        const uint8_t here[1] = {channel_of(Desk::first, pads()[0])};
        const bool off = A::disable() && B::disable() && Common::dual(AdcDual::independent) &&
                         Common::dual(mode, AdcDualDma::off, false, delay) && Common::dual_mode() == mode;
        return off && A::enable() && B::enable() && A::configure(c) && B::configure(c) && A::sequence(here, 1) &&
               B::sequence(there, 1);
    }
    static bool data_right(uint32_t cdr) {
        const uint32_t m = cdr & 0xFFFFu;
        const uint32_t s = cdr >> 16;
        const bool ok = near(m, level_[2]) && near(s, level_[3]);
        if (!ok) {
            say("the pair read ", m, " and ", s, " for ", level_[2].code, " and ", level_[3].code);
        }
        return ok;
    }
    static void dual() {
        auto& b = Desk::bench;
        if constexpr (!pair) {
            A::bus_clock(true);
            b.verdict("a converter in no pair is refused every mode",
                      !Common::dual(AdcDual::regular_simultaneous) && !Common::dual(AdcDual::independent));
        } else {
            const Config plain{.sample = longest};
            if (!ready("the converters up", prepare() && B::init(Desk::clock, plain, Desk::usual))) {
                return;
            }
            b.verdict("a mode is refused while a converter is enabled",
                      !Common::dual(AdcDual::regular_simultaneous) && Common::dual_mode() == AdcDual::independent);
            const bool off = A::disable() && B::disable();
            b.verdict("refused: a reserved mode, a delay of sixteen, a reserved request",
                      off && !Common::dual(static_cast<AdcDual>(4)) && !Common::dual(static_cast<AdcDual>(10)) &&
                          !Common::dual(AdcDual::interleaved, AdcDualDma::off, false, 16) &&
                          !Common::dual(AdcDual::interleaved, static_cast<AdcDualDma>(1)) &&
                          Common::dual_mode() == AdcDual::independent);
            const Config over{.overrun_overwrite = true, .sample = longest};
            const bool one_keeps = A::configure(over) && B::configure(plain) &&
                                   !Common::dual(AdcDual::regular_simultaneous, AdcDualDma::half_words);
            const bool both_over = B::configure(over) && Common::dual(AdcDual::regular_simultaneous, AdcDualDma::half_words, true);
            using Ccr = AdcCommonV3Regs::Ccr;
            const uint32_t ccr = uint32_t{Common::regs().CCR} & (Ccr::dual | Ccr::delay | Ccr::mdma | Ccr::dmacfg);
            b.verdict("one DMA request for a simultaneous pair only when both overwrite on overrun",
                      one_keeps && both_over && ccr == (Ccr::dual.of(6u) | Ccr::mdma.of(2u) | Ccr::dmacfg));
            const bool spaced = Common::dual(AdcDual::interleaved, AdcDualDma::off, false, 9);
            b.verdict("the delay written, and the clock's bits kept",
                      spaced && (uint32_t{Common::regs().CCR} & (Ccr::dual | Ccr::delay | Ccr::mdma | Ccr::dmacfg)) ==
                                    (Ccr::dual.of(7u) | Ccr::delay.of(9u)) &&
                          Common::runs(Desk::usual) &&
                          Ccr::ckmode.in(Common::regs().CCR) == static_cast<uint32_t>(Desk::usual.mode));
            if constexpr (!source) {
                b.skip("the pair's data: this desk has no source of known voltages");
            } else {
                pair_data();
            }
            (void)A::disable();
            (void)B::disable();
            b.verdict("back to two converters", Common::dual(AdcDual::independent));
        }
        done();
    }
    static void pair_data() {
        auto& b = Desk::bench;
        const Config plain{.sample = longest};
        // The two voltages change places between one start and the next: a
        // datum left from the start before, on either side, is not this one's.
        const bool sim = paired(AdcDual::regular_simultaneous, plain);
        bool ok = sim;
        for (uint8_t i = 0; i < 3u; ++i) {
            const bool crossed = i == 1u;
            level_[2].code = crossed ? code_b : code_a;
            level_[3].code = crossed ? code_a : code_b;
            Desk::source_set(0, static_cast<uint16_t>(level_[2].code));
            Desk::source_set(1, static_cast<uint16_t>(level_[3].code));
            A::start();
            ok = ok && both_ready();
            const uint32_t flags = Common::status();
            ok = ok && (flags & AdcFlag::converted) != 0u && (flags >> 16 & AdcFlag::converted) != 0u &&
                 data_right(Common::data()) && !A::converting() && !B::converting();
        }
        b.verdict("regular simultaneous: the master's start converts both, the data together, the flags side by side", ok);

        interleaved(plain);

        const uint8_t here[1] = {channel_of(Desk::first, pads()[0])};
        const uint8_t there[1] = {channel_of(Desk::second, pads()[1])};
        const bool jsim = paired(AdcDual::injected_simultaneous, plain) && A::injected_sequence(here, 1) &&
                          B::injected_sequence(there, 1);
        A::clear_flags(AdcFlag::injected_done);
        B::clear_flags(AdcFlag::injected_done);
        A::start_injected();
        const bool jboth = wait([] { return A::injected_done() && B::injected_done(); }, budget);
        b.verdict("injected simultaneous: the master's start, both groups", jsim && jboth && data_right(injected_data()));

        if constexpr (Desk::paced) {
            alternate(here, there);
        } else {
            b.skip("the alternate trigger: this desk has no timer");
        }
    }
    /// Interleaved: the slave samples when the master has. The two results come
    /// up together, at the end of the slave's conversion (measured on an
    /// STM32H562RG), so what tells the two apart is the end of each sampling.
    ///
    /// The slave's is the master's and the delay of 8 (table 293), counted
    /// from half a cycle after (28.4.30), and its own 640.5 cycles: 649 later.
    /// A flag is seen at the first look after it, so each instant is late by
    /// less than the turn that caught it, and the distance is short by less
    /// than the master's turn or long by less than the slave's: both are
    /// measured. An ADC cycle beside them is where the flag meets the bus.
    static void interleaved(const Config& plain) {
        const bool inter = paired(AdcDual::interleaved, plain, 7);
        constexpr uint32_t flags[4] = {AdcFlag::sampled, AdcFlag::sampled << 16, AdcFlag::converted, AdcFlag::converted << 16};
        struct Seen {
            uint32_t at = 0;
            uint32_t turn = 0;
        };
        std::array<Seen, 4> seen{};
        uint32_t known = 0;
        constexpr uint32_t all = flags[0] | flags[1] | flags[2] | flags[3];
        A::clear_flags(AdcFlag::sampled);
        B::clear_flags(AdcFlag::sampled);
        const bool none = (Common::status() & all) == 0u;
        {
            typename C::Guard guard;
            const uint32_t t0 = Desk::cycles();
            A::start();
            uint32_t last = 0;
            while (known != all && last <= budget) {
                const uint32_t up = Common::status() & all & ~known;
                const uint32_t now = Desk::cycles() - t0;
                for (uint8_t i = 0; i < 4u; ++i) {
                    if ((up & flags[i]) != 0u) {
                        seen[i] = {now, now - last};
                    }
                }
                known |= up;
                last = now;
                Desk::idle();
            }
        }
        const auto& [m_sampled, s_sampled, m_converted, s_converted] = seen;
        const uint32_t due = in_core(2u * (640u + 8u) + 2u);
        const uint32_t apart = s_sampled.at - m_sampled.at;
        const uint32_t cycle = in_core(2);
        say("interleaved: sampled at ", m_sampled.at, " and ", s_sampled.at, ", ", apart, " apart for ", due, " in turns of ",
            m_sampled.turn, " and ", s_sampled.turn, "; converted at ", m_converted.at, " and ", s_converted.at);
        const bool whole = inter && none && known == all;
        auto& b = Desk::bench;
        b.verdict("interleaved: the slave's sampling begins when the master's is over",
                  whole && apart + m_sampled.turn + cycle >= due && apart <= due + s_sampled.turn + cycle);
        b.verdict("interleaved: both results told together, and right",
                  whole && away(m_converted.at, s_converted.at) <= s_converted.turn + cycle && data_right(Common::data()));
    }
    static uint32_t injected_data() {
        return static_cast<uint32_t>(static_cast<uint16_t>(A::injected_result(0))) |
               static_cast<uint32_t>(static_cast<uint16_t>(B::injected_result(0))) << 16;
    }
    static void alternate(const uint8_t (&here)[1], const uint8_t (&there)[1]) {
        auto& b = Desk::bench;
        const Config plain{.sample = longest};
        // Alternate trigger: an edge the master's group, the next the slave's.
        const uint32_t period = slow_period(1);
        const bool alt = paired(AdcDual::alternate_trigger, plain) &&
                         A::injected_sequence(here, 1, Desk::injected_trigger, AdcEdge::rising) && B::injected_sequence(there, 1);
        A::clear_flags(AdcFlag::injected_done);
        B::clear_flags(AdcFlag::injected_done);
        A::start_injected();
        Desk::pace(period, period / 2u);
        const bool m = wait([] { return A::injected_done(); }, budget);
        const bool not_yet = !B::injected_done();
        const bool s = wait([] { return B::injected_done(); }, budget);
        Desk::pace_off();
        b.verdict("alternate trigger: one edge the master's group, the next the slave's",
                  alt && m && not_yet && s && data_right(injected_data()) && A::stop());
    }

    // =============================================================================
    // o - the stream
    // =============================================================================

    static constexpr uint32_t ring_size = 64;
    alignas(4) static inline uint16_t ring_[ring_size]{};

    /// `n` samples from the ring, each the walk's next. first_ is where the
    /// first of them stood.
    template <typename View>
    static bool follow(uint32_t n, uint8_t ranks, uint32_t& at) {
        const uint32_t end = at + n;
        const uint32_t t0 = Desk::cycles();
        while (at < end) {
            const auto run = View::read_span();
            if (at == 0u && !run.empty()) {
                first_ = run.data();
            }
            for (const uint16_t v : run) {
                if (at < end && !near(v, rank_level(at % ranks))) {
                    say("sample ", at, ": ", v, " for ", rank_level(at % ranks).code);
                    return false;
                }
                ++at;
            }
            if (!run.empty() && !View::consume(static_cast<uint32_t>(run.size()))) {
                say("the ring went round the reader at sample ", at);
                return false;
            }
            if (Desk::cycles() - t0 > 4u * budget) {
                say("only ", at, " samples came");
                return false;
            }
            Desk::idle();
        }
        return true;
    }
    static void stream() {
        auto& b = Desk::bench;
        if constexpr (!Ring::present || !Desk::paced) {
            b.skip("the stream: this desk names no circular DMA engine, or no timer");
        } else {
            using View = HardwareRing<ring_, Ring>;
            constexpr uint8_t ranks = 5;
            Config c{.trigger = Desk::trigger, .edge = AdcEdge::rising, .sample = longest};
            if (!ready("the converter up", prepare(c))) {
                return;
            }
            const uint32_t period = slow_period(ranks);
            const bool set = set_walk(ranks) && A::template claim_stream<Ring>(ring_);
            b.verdict("claim_stream(): the ring bound, the requests on and circular",
                      set && A::config().dma == AdcDma::circular &&
                          (uint32_t{A::regs().CFGR} & 3u) == (Regs::Cfgr::dmaen | Regs::Cfgr::dmacfg));
            View::clear();
            View::clear_overruns();
            const bool started = Ring::start();
            A::start();
            b.verdict("running, it refuses to be claimed again", !A::template claim_stream<Ring>(ring_));
            Desk::pace(period, period / 2u);
            uint32_t at = 0;
            const bool whole = follow<View>(5u * ring_size + ring_size / 2u, ranks, at);
            b.verdict("five laps and a half of the ring: every sample the sequence's next, no overrun",
                      started && whole && View::overruns() == 0u && !A::overrun());

            // The channel starved until the converter loses a datum; then the
            // recovery, and the samples from the first after it.
            Desk::hold_ring(true);
            const bool lost = wait([] { return A::overrun(); }, budget);
            Desk::pace_off();
            Desk::hold_ring(false);
            pause(period);
            const bool back = A::template restart_stream<Ring>();
            View::clear();
            View::clear_overruns();
            const bool clean = !A::overrun() && A::converting() && !A::sequence_done();
            pause(period);
            const uint32_t stale = View::count();
            Desk::pace(period, period / 2u);
            at = 0;
            const bool again = follow<View>(2u * ring_size, ranks, at);
            b.verdict("starved, it overruns; restart_stream() clears it and runs the group again", lost && back && clean);
            b.equals("samples in the ring before the first trigger after it", stale, 0u, "");
            b.verdict("from the first sample after it, the sequence from its first rank", again && !A::overrun());
            b.verdict("that sample at the ring's first element", first_ == &ring_[0]);

            // Once more with the edges still coming, as in a program that does
            // not own its timer's stop.
            Desk::hold_ring(true);
            const bool lost_again = wait([] { return A::overrun(); }, budget);
            Desk::hold_ring(false);
            const bool back_again = A::template restart_stream<Ring>();
            View::clear();
            View::clear_overruns();
            at = 0;
            const bool goes_on = follow<View>(2u * ring_size, ranks, at);
            b.verdict("starved and restarted with the timer running: two laps from the sequence's first rank",
                      lost_again && back_again && goes_on && first_ == &ring_[0] && !A::overrun() && View::overruns() == 0u);
            Desk::pace_off();
            (void)A::stop();
            Ring::stop();
            done();
        }
    }

    // =============================================================================
    // p - a one-shot block
    // =============================================================================

    static constexpr uint32_t block_size = 40;
    static constexpr uint16_t canary = 0xA5A5;
    alignas(4) static inline uint16_t block_[block_size + 4u]{};

    static void one_shot() {
        auto& b = Desk::bench;
        if constexpr (!Block::present || !Desk::paced) {
            b.skip("the one-shot block: this desk names no receive engine, or no timer");
        } else {
            constexpr uint8_t ranks = 5;
            if (!ready("the converter up", prepare(Config{.trigger = Desk::trigger, .edge = AdcEdge::rising,
                                                          .dma = AdcDma::one_shot, .sample = longest}))) {
                return;
            }
            for (uint16_t& v : block_) {
                v = canary;
            }
            const uint32_t period = slow_period(ranks);
            block_flags_ = 0;
            Block::arm(A::data_address(), A::dma_request);
            const bool set = set_walk(ranks) && Block::start(std::span<uint16_t>(block_, block_size));
            A::start();
            Desk::pace(period, period / 2u);
            const bool filled = wait([] { return (block_flags_ & Block::flag_complete) != 0u; }, budget);
            // The converter raises no request after the channel's last beat and
            // converts no more (28.4.26), however many edges come.
            pause(6u * period);
            Desk::pace_off();
            bool order = true;
            for (uint32_t i = 0; i < block_size; ++i) {
                if (!near(block_[i], rank_level(i % ranks))) {
                    say("sample ", i, ": ", block_[i], " for ", rank_level(i % ranks).code);
                    order = false;
                    break;
                }
            }
            bool beyond = true;
            for (uint32_t i = block_size; i < block_size + 4u; ++i) {
                beyond = beyond && block_[i] == canary;
            }
            b.verdict("a block of forty: filled, every sample the sequence's next", set && filled && order);
            b.verdict("thirty more edges' worth of conversions: no overrun, nothing past the block", !A::overrun() && beyond);
            (void)A::stop();
            Block::stop();
            done();
        }
    }

    // ---- what the vectors leave -----------------------------------------------------

    static inline volatile uint32_t hits_ = 0;
    static inline volatile uint32_t entries_ = 0;
    static inline volatile uint16_t datum_ = 0;
    static inline volatile bool unread_ = false;
    static inline const volatile uint16_t* first_ = nullptr;
    static inline volatile uint8_t block_flags_ = 0;
};

} // namespace brio
