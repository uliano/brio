/*
 * adc_v2_suite.hpp
 *
 * The test suite of ST's ADC, version 2 (brio/st/adc_v2.hpp): one set of
 * letters for every chip that carries the block, and for its model on a PC.
 * It judges the driver against the block's description, the manual's (RM0444
 * chapter 15, section numbers below) and the registers'
 * (brio/st/regs/adc_v2.hpp), and it judges nothing else: not the core that
 * runs it, not its compiler, not the family's other drivers.
 *
 * WHAT IS CONVERTED. The internal reference and the temperature sensor, which
 * every chip has, and two pads, where the desk has a source of known
 * voltages on them. The internal ones are measured once, on their own, and
 * the letters then look for the same counts by other roads: another place in
 * a sequence, a sum, a ring. The pads are judged against the source.
 *
 * THE DESK is the type the suite is a template over, everything that is not
 * the block:
 *
 *     struct Desk {
 *         using Chip = ...;                  // the chip's table of the block (AdcV2Chip)
 *         using Clock = ...;                 // the program's clock, running, and
 *         static constexpr Clock clock{};    // one object of it
 *         using Road = AdcV2Road<Chip>;      // a clock of the converter
 *         static constexpr Road usual{...};  // every letter's: 160.5 of its cycles are 5 us or more
 *         static constexpr Road slow{...};   // letter d's: 12 us or more
 *         static constexpr Road others[]{...};     // roads letter c times beside it
 *         static constexpr uint16_t others_error;  // how far an oscillator behind one of them may be
 *                                            // from the one cycles() counts, in thousandths
 *         static constexpr Road refused[]{...};    // too fast, too slow, or with a source that stands
 *         static constexpr AdcV2Internal<Chip> internals[]{...};   // what letter d converts, and its limits
 *
 *         static constexpr bool source = true;                     // known voltages on two pads,
 *         static constexpr Chip::PinSel pad_a{...}, pad_b{...};    // and the channels
 *         static constexpr uint8_t channel_a = 1, channel_b = 2;   // the pads are, 0 to 14 (the list's)
 *         static bool source_on();
 *         static void source_set(uint8_t which, uint16_t code);    // 4096ths of VREF+, settled at return
 *         static void source_off();
 *         static constexpr uint32_t source_error = 46;             // counts, the converter's error in it
 *         static constexpr uint32_t repeat = 5;                    // two readings of one voltage
 *
 *         static constexpr bool paced = true;                      // a timer for the hardware triggers,
 *         static constexpr Chip::Trigger trigger = ...;            // the signal pace() makes
 *         static void pace(uint32_t period, uint32_t high);        // cycles; high time, a rising edge first
 *         static void pace_off();
 *
 *         using Ring = ...;                  // a circular receive engine of half-words, or Chip::NoEngine
 *         using Block = ...;                 // a one-shot receive engine of half-words, or Chip::NoEngine
 *
 *         static uint32_t cycles();          // a counter at Clock::hz, 32 bits, that
 *                                            // interrupts masked for long do not stop
 *         static void idle();                // one turn of a wait with no register in it
 *         using Console = ...;               // where print() goes
 *         static inline ... bench;           // a TestBench, or anything with its verdicts' verbs
 *     };
 *     using Suite = brio::AdcV2Suite<Desk>;
 *
 * A desk with no source says `source = false` and may leave out the pads,
 * the three functions and the source's error: the verdicts that need a known
 * voltage skip themselves, the others go on with the internal inputs. A desk
 * with no timer says `paced = false`: it still names a trigger its chip has,
 * and may leave out pace(). One with no DMA names NoEngine.
 *
 * The program binds Suite::isr() to the converter's vector, Suite::ring_isr()
 * and Suite::block_isr() to the engines', calls Suite::letters() once and
 * drives the bench's menu.
 *
 * HOW A VERDICT STAYS INDEPENDENT OF THE CORE. A sequence that must be read
 * datum by datum runs in wait mode (15.6.1), so the converter waits for the
 * core and not the other way round. A time is the difference of two runs that
 * differ in the conversions alone, judged in ADC clock cycles within two turns
 * of the loop that sees the end. A hardware pace is chosen from that loop's
 * cost. What the core costs is printed.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <array>
#include <span>
#include <utility>

#include "st/adc_v2.hpp"
#include "util/analog.hpp"
#include "util/print.hpp"
#include "util/register.hpp"
#include "util/ring.hpp"

#include "suite_tools.hpp"

namespace brio {

/// A clock of the converter: the three fields of a configuration that choose
/// it, and the rate of a source the chip's table does not know.
template <typename C>
struct AdcV2Road {
    AdcClockMode mode = AdcClockMode::pclk_div4;
    typename C::AsyncSource source = C::async_default;
    AdcPresc prescaler = AdcPresc::div1;
    uint32_t stated_hz = 16'000'000;
};

/// An internal input of a chip for letter d: how many times the pin's
/// voltage is divided, and where the result must fall. A `high` of 0 is
/// printed and not judged.
template <typename C>
struct AdcV2Internal {
    const char* name;
    typename C::Input input;
    uint8_t divided;
    uint16_t low;
    uint16_t high;
};

template <typename Desk>
class AdcV2Suite : SuiteTools<Desk> {
    using Tools = SuiteTools<Desk>;
    using Tools::pause;
    using Tools::say;
    using Tools::us;
    using Tools::wait;

    using C = typename Desk::Chip;
    using Regs = AdcV2Regs;
    using Cr = Regs::Cr;
    using Config = AdcV2Config<C>;
    using Road = AdcV2Road<C>;
    using Input = typename C::Input;
    using A = AdcV2<C>;

    static constexpr bool source = Desk::source;
    using Ring = typename Desk::Ring;
    using Block = typename Desk::Block;

public:
    AdcV2Suite() = delete;

    static void letters() {
        auto& b = Desk::bench;
        b.letter('a', "the registers against their description, and what a reset leaves", registers);
        b.letter('b', "power: the steps, the calibration, what is refused before each", power);
        b.letter('c', "the clock's roads and every sampling time, timed; a clock that changes", times);
        b.letter('d', "the supply, the sensor and the battery; the pads", voltages);
        b.letter('e', "resolutions and alignment", formats);
        b.letter('f', "the two sequencers: single, continuous, discontinuous", sequences);
        b.letter('g', "results left unread: overrun, and a new result that is new", unread);
        b.letter('h', "the three watchdogs", watchdogs);
        b.letter('i', "the oversampler", oversampler);
        b.letter('j', "a hardware pace: the edges, one by one and too many", paced);
        b.letter('k', "the interrupt, flag by flag", interrupts);
        b.letter('l', "a stream into a ring, its overrun and its recovery", stream);
        b.letter('m', "a one-shot block of the DMA", one_shot);
        b.letter('n', "wait mode and auto-off", low_power);
    }

    /// The converter's vector.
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

    static constexpr AdcSampleTime longest = AdcSampleTime::cycles160_5;
    /// The longest start-up of an internal source: the temperature sensor's,
    /// 120 us at most (DS13560 table 69).
    static constexpr uint32_t awake_us = 130;

    /// A configuration on a road.
    static constexpr Config on(const Road& r, Config c) {
        c.clock_mode = r.mode;
        c.async_source = r.source;
        c.prescaler = r.prescaler;
        return c;
    }
    static constexpr Config usual(Config c) { return on(Desk::usual, c); }
    /// Every trigger rearms the converter (15.4.6), here and in set(): between two
    /// conversions a letter prints, or waits for a source, for longer than the
    /// data sheet's tIDLE, 100 us (DS13560 table 62).
    static constexpr Config plain = on(Desk::usual, Config{.sample1 = longest, .low_frequency_trigger = true});

    static uint32_t adc_hz() { return A::adc_hz(Desk::Clock::hz); }
    /// More than any single thing here takes, in core cycles: the longest is a
    /// sum of 256 conversions of 173 cycles.
    static uint32_t budget() { return static_cast<uint32_t>(uint64_t{300} * 173u * Desk::Clock::hz / adc_hz()); }

    static constexpr uint32_t away(uint32_t a, uint32_t b) { return a > b ? a - b : b - a; }

    /// Another configuration on the converter, which comes back enabled.
    static bool set(Config c) {
        c.low_frequency_trigger = true;
        return A::disable() && A::configure(c) && A::enable();
    }

    // ---- known levels ---------------------------------------------------------------

    /// What the letters convert: a channel, the counts it gives at twelve
    /// bits and how far a reading may be from them.
    struct Level {
        uint8_t channel = 0;
        uint32_t code = 0;
        uint32_t error = 0;
    };
    static inline std::array<Level, 4> level_{};
    static inline uint8_t levels_ = 0;

    static constexpr uint16_t code_a = 2300;
    static constexpr uint16_t code_b = 3300;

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

    /// The machine as every letter finds it: the block reset, the converter up,
    /// the internal sources awake, the source at its two codes, the levels
    /// measured with the plainest configuration there is; then the letter's own
    /// configuration.
    static bool prepare(const Config& c = plain) {
        hits_ = 0;
        entries_ = 0;
        quiet();
        bool ok = A::init(Desk::clock, plain, Desk::usual.stated_hz);
        ok = A::vrefint(true) && ok;
        ok = A::temperature(true) && ok;
        if constexpr (source) {
            ok = Desk::source_on() && ok;
            Desk::source_set(0, code_a);
            Desk::source_set(1, code_b);
        }
        pause(us(awake_us));
        levels_ = 0;
        for (const Input in : {Input::vrefint, Input::temperature}) {
            const uint8_t ch = A::input_code(in);
            level_[levels_++] = {ch, mean(ch, 16), Desk::repeat};
        }
        if constexpr (source) {
            level_[levels_++] = {Desk::channel_a, code_a, Desk::source_error};
            level_[levels_++] = {Desk::channel_b, code_b, Desk::source_error};
        }
        if (!ok) {
            say("the converter did not come up: CR ", hex(A::regs().CR), " ISR ", hex(A::flags()), " ADC clock ", adc_hz(),
                " Hz");
        }
        return ok && set(c);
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
        if constexpr (source) {
            Desk::source_off();
        }
    }

    /// Place `i` of the letters' long sequence: a walk over the levels in which
    /// no short period hides a lost conversion.
    static constexpr uint8_t walk(uint32_t i, uint8_t levels) {
        return static_cast<uint8_t>((i + i / levels + i / 7u) % levels);
    }
    static const Level& walk_level(uint32_t i) { return level_[walk(i, levels_)]; }
    /// The walk's first `count` places as the list, on a converter configured
    /// for it.
    static bool set_walk(uint8_t count) {
        std::array<uint8_t, 8> order{};
        for (uint8_t i = 0; i < count; ++i) {
            order[i] = walk_level(i).channel;
        }
        return A::sequence_ordered(order.data(), count);
    }
    static_assert(walk(0, 2) != walk(1, 2) && walk(1, 2) == walk(2, 2) && walk(3, 2) == walk(0, 2) &&
                      walk(4, 2) == walk(0, 2),
                  "over two levels the walk begins 0 1 1 0 0: five long, no rotation of itself");

    static bool wait_flag(uint32_t mask) {
        return wait([mask] { return A::flag(mask); }, budget());
    }
    static bool at_rest() {
        return wait([] { return !A::converting(); }, budget());
    }
    static bool taken(uint16_t& into) {
        if (!wait_flag(AdcFlag::converted)) {
            return false;
        }
        into = A::result();
        return true;
    }
    /// `n` results in order from place `from` of a walk of `length`, each read
    /// when it is there.
    static bool read_walk(uint32_t from, uint32_t n, uint8_t length) {
        for (uint32_t i = from; i < from + n; ++i) {
            uint16_t v = 0;
            const Level& due = walk_level(i % length);
            if (!taken(v) || !near(v, due)) {
                say("result ", i, ": ", v, " for ", due.code, " of channel ", due.channel);
                return false;
            }
        }
        return true;
    }

    // ---- time -----------------------------------------------------------------------

    /// What one turn of the loop that waits for a flag costs this core, at its
    /// longest: the resolution of every time below.
    static uint32_t turn() {
        uint32_t worst = 0;
        const uint32_t limit = budget();
        for (uint8_t i = 0; i < 32u; ++i) {
            const uint32_t t0 = Desk::cycles();
            (void)A::flag(AdcFlag::sequence_done);
            (void)(Desk::cycles() - t0 > limit);
            Desk::idle();
            const uint32_t t = Desk::cycles() - t0;
            worst = t > worst ? t : worst;
        }
        return worst + 2u;
    }
    /// Half cycles of the ADC clock in core cycles, rounded.
    static uint32_t in_core(uint32_t half_cycles) {
        const uint64_t hz = uint64_t{2} * adc_hz();
        return static_cast<uint32_t>((uint64_t{half_cycles} * Desk::Clock::hz + hz / 2u) / hz);
    }
    /// Core cycles from a start to the end of its sequence.
    static uint32_t span() {
        A::clear_flags(AdcFlag::sequence_done | AdcFlag::overrun);
        typename C::Guard guard;
        const uint32_t t0 = Desk::cycles();
        A::start();
        return wait_flag(AdcFlag::sequence_done) ? Desk::cycles() - t0 : 0u;
    }
    /// One conversion's time under `c`, from the oversampler's sums: 256
    /// conversions less 128, so that the start, its latency and the end's
    /// detection are in both runs and drop out. What is left is each run's
    /// place on the ADC clock's grid (a cycle) and in the polling loop (a
    /// turn), so the 128 conversions are right within a cycle and two turns -
    /// and, on a clock of another oscillator than the counter's, within
    /// `error` thousandths of themselves. `more` is what a conversion may take
    /// beyond its due, in half ADC cycles.
    static bool timed(const char* name, Config c, uint32_t half_cycles, uint32_t turn, uint32_t error = 0,
                      uint32_t more = 0) {
        c.oversampling = true;
        c.oversampling_shift = 8;
        c.oversampling_ratio = AdcOversampling::x128;
        bool ok = set(c) && A::select_channel(level_[0].channel);
        (void)span();   // once for the caches
        const uint32_t few = span();
        c.oversampling_ratio = AdcOversampling::x256;
        ok = set(c) && ok;
        const uint32_t got = span() - few;
        const uint32_t due = in_core(128u * half_cycles);
        const uint32_t slack = in_core(2) + 2u * turn + (due * error + 999u) / 1000u;
        ok = ok && got + slack >= due && got <= due + slack + in_core(128u * more);
        if (!ok || more != 0u) {
            say(name, ": 128 conversions in ", got, " core cycles for ", due, " +-", slack);
        }
        return ok;
    }

    // =============================================================================
    // a - the registers
    // =============================================================================
    // After the RCC's reset every register holds what the description says;
    // then each field that software writes is set to ones and to its lowest
    // bit alone, on a converter powered and disabled (15.12: the state in which
    // all of them may be written), and read back. Left out: ADC_ISR and ADC_CR,
    // flags and commands (letters b and k); ADC_DR; CALFACT, written with the
    // converter enabled (letter b). CHSELR and the two bits of CFGR1 that say
    // how it is read are written with their handshake, CCRDY.

    static constexpr bool walked(const Register& r) {
        return r.offset != Regs::Isr::reg.offset && r.offset != Regs::Cr::reg.offset && r.offset != Regs::Dr::reg.offset &&
               r.offset != Regs::Calfact::reg.offset;
    }
    /// CHSELR's second description, the list's.
    static constexpr bool the_list(const Register& r) {
        return r.offset == Regs::Chselr::reg.offset && r.field_count == Regs::ChselrList::slots;
    }
    static constexpr uint32_t reading = Regs::Cfgr1::chselrmod | Regs::Cfgr1::scandir;
    /// The largest legal code of a field.
    static constexpr uint32_t ones(const Register& r, const Field& f) {
        if (r.offset == Regs::Cfgr2::reg.offset && f.pos == Regs::Cfgr2::ovss.pos) {
            return Regs::Cfgr2::ovss.of(8u);   // 9 and above are reserved
        }
        if (r.offset == Regs::Ccr::reg.offset && f.pos == Regs::Ccr::presc.pos) {
            return Regs::Ccr::presc.of(11u);   // 12 and above are reserved
        }
        return f.mask;
    }
    static bool put(const Register& r, uint32_t value) {
        auto& word = (&A::regs().ISR)[r.offset / 4u];
        const bool channels = r.offset == Regs::Chselr::reg.offset ||
                              (r.offset == Regs::Cfgr1::reg.offset && ((word ^ value) & reading) != 0u);
        if (channels) {
            A::clear_flags(AdcFlag::channels_ready);
        }
        word = value;
        return !channels || wait_flag(AdcFlag::channels_ready);
    }
    static bool walk_registers(bool list) {
        bool ok = true;
        for (const Register& r : Regs::registers) {
            if (!walked(r) || the_list(r) != list) {
                continue;
            }
            const auto& word = (&A::regs().ISR)[r.offset / 4u];
            const uint32_t rest = word;
            for (uint8_t i = 0; i < r.field_count; ++i) {
                const uint32_t mask = r.fields[i].mask;
                for (const uint32_t bits : {ones(r, r.fields[i]), mask & (~mask + 1u), uint32_t{0}}) {
                    const uint32_t due = (rest & ~mask) | bits;
                    const bool taken = put(r, due);
                    const uint32_t got = word;
                    if (!taken || got != due) {
                        say(r.name, ".", r.fields[i].name, " written ", hex(bits), " reads ", hex(got));
                        ok = false;
                    }
                }
            }
            ok = put(r, rest) && ok;
        }
        return ok;
    }
    static bool at_reset() {
        bool ok = true;
        for (const Register& r : Regs::registers) {
            const uint32_t got = (&A::regs().ISR)[r.offset / 4u];
            if (got != r.reset) {
                say(r.name, " after a reset ", hex(got), " for ", hex(r.reset));
                ok = false;
            }
        }
        return ok;
    }
    static void registers() {
        auto& b = Desk::bench;
        A::bus_clock(true);
        A::reset();
        b.verdict("every register at its reset value", at_reset());
        if (!ready("the converter up", A::init(Desk::clock, plain, Desk::usual.stated_hz) && A::disable())) {
            return;
        }
        b.verdict("every field holds what is written", walk_registers(false));
        b.verdict("and CHSELR's eight places, once it is the list",
                  A::configure(usual({.ordered_sequence = true})) && walk_registers(true));

        // The configuration's words, field by field: two configurations that
        // between them set each, read back through the description.
        using F = Regs::Cfgr1;
        using G = Regs::Cfgr2;
        using S = Regs::Smpr;
        Config c = usual({.resolution = AdcRes::bits8,
                          .sample1 = AdcSampleTime::cycles7_5,
                          .sample2 = AdcSampleTime::cycles79_5,
                          .sample2_channels = 0x5'0003u,
                          .scan = AdcScanDir::backward,
                          .discontinuous = true,
                          .wait = true,
                          .overrun_overwrite = true,
                          .dma = true,
                          .dma_circular = true,
                          .trigger = Desk::trigger,
                          .trigger_edge = AdcEdge::falling,
                          .low_frequency_trigger = true,
                          .oversampling = true,
                          .oversampling_ratio = AdcOversampling::x32,
                          .oversampling_shift = 5,
                          .triggered_oversampling = true});
        const uint32_t mode = G::ckmode.of(static_cast<uint32_t>(Desk::usual.mode));
        const bool took = A::configure(c);
        b.verdict("configure(): the resolution, the trigger and its edge, the modes, the requests",
                  took && uint32_t{A::regs().CFGR1} == (F::dmaen | F::dmacfg | F::scandir | F::res.of(2u) |
                                                         F::extsel.of(C::trigger_code(Desk::trigger)) | F::exten.of(2u) |
                                                         F::ovrmod | F::wait | F::discen));
        b.verdict("configure(): the oversampler, the clock and the two sampling times",
                  uint32_t{A::regs().CFGR2} == (G::ovse | G::ovsr.of(4u) | G::ovss.of(5u) | G::tovs | G::lftrig | mode) &&
                      uint32_t{A::regs().SMPR} == (S::smp1.of(2u) | S::smp2.of(6u) | S::smpsel.of(0x5'0003u)));
        c = usual({.left_aligned = true, .ordered_sequence = true, .continuous = true, .auto_off = true});
        c.prescaler = AdcPresc::div12;
        const bool rest = A::configure(c) &&
                          uint32_t{A::regs().CFGR1} == (F::align | F::cont | F::autoff | F::chselrmod) &&
                          uint32_t{A::regs().CFGR2} == mode && uint32_t{A::regs().SMPR} == S::smp2.of(7u) &&
                          Regs::Ccr::presc.in(A::regs().CCR) == 6u;
        b.verdict("configure(): what the first one could not hold with the rest", rest);
        const uint32_t before = A::regs().CFGR1;
        b.verdict("a configuration the chapter forbids is refused, and writes nothing",
                  !A::configure(usual({.continuous = true, .discontinuous = true})) && uint32_t{A::regs().CFGR1} == before &&
                      A::config().auto_off);
        done();
    }

    // What the chapter forbids is arithmetic, settled by the compiler.
    static constexpr bool legal(const Config& c) { return adc_config_valid(c); }
    static_assert(legal({}) && legal({.continuous = true}) && legal({.discontinuous = true}));
    static_assert(!legal({.continuous = true, .discontinuous = true}) &&
                  !legal({.continuous = true, .oversampling = true, .triggered_oversampling = true}) &&
                  legal({.oversampling = true, .triggered_oversampling = true}) && !legal({.triggered_oversampling = true}));
    static_assert(!legal({.clock_mode = static_cast<AdcClockMode>(4)}) && !legal({.prescaler = static_cast<AdcPresc>(12)}) &&
                  !legal({.resolution = static_cast<AdcRes>(4)}) && !legal({.sample1 = static_cast<AdcSampleTime>(8)}) &&
                  !legal({.sample2 = static_cast<AdcSampleTime>(8)}) && !legal({.trigger_edge = static_cast<AdcEdge>(4)}) &&
                  !legal({.oversampling_ratio = static_cast<AdcOversampling>(8)}));
    static_assert(legal({.sample2_channels = (1u << C::channels) - 1u}) && !legal({.sample2_channels = 1u << C::channels}));
    static_assert(!legal({.dma_circular = true}) && legal({.dma = true, .dma_circular = true}));
    static_assert(!legal({.left_aligned = true, .oversampling = true}) && legal({.left_aligned = true}));
    // 256 x 4095 >> 4 is 65520, and one place less would not fit.
    static_assert(legal({.oversampling = true, .oversampling_ratio = AdcOversampling::x16}) &&
                  !legal({.oversampling = true, .oversampling_ratio = AdcOversampling::x32}) &&
                  legal({.oversampling = true, .oversampling_ratio = AdcOversampling::x32, .oversampling_shift = 1}) &&
                  legal({.oversampling = true, .oversampling_ratio = AdcOversampling::x256, .oversampling_shift = 4}) &&
                  !legal({.oversampling = true, .oversampling_ratio = AdcOversampling::x256, .oversampling_shift = 3}) &&
                  !legal({.oversampling = true, .oversampling_ratio = AdcOversampling::x256, .oversampling_shift = 9}) &&
                  legal({.resolution = AdcRes::bits8, .oversampling = true, .oversampling_ratio = AdcOversampling::x256}));
    static_assert(adc_result_steps(Config{.resolution = AdcRes::bits10}) == 1024u &&
                  adc_result_steps(Config{.oversampling = true, .oversampling_ratio = AdcOversampling::x16}) == 65'536u &&
                  adc_result_steps(Config{.resolution = AdcRes::bits8, .oversampling = true,
                                          .oversampling_ratio = AdcOversampling::x64, .oversampling_shift = 5}) == 512u);
    // 15.8: the shifted sum is rounded to the nearest, 65520 / 256 = 255.94.
    static_assert(adc_result_max(Config{.oversampling = true, .oversampling_ratio = AdcOversampling::x16,
                                        .oversampling_shift = 8}) == 256u &&
                  adc_result_max(Config{.oversampling = true, .oversampling_ratio = AdcOversampling::x16}) == 65'520u);

    // =============================================================================
    // b - power
    // =============================================================================

    static void power() {
        auto& b = Desk::bench;
        quiet();
        A::bus_clock(true);
        A::reset();
        b.verdict("no calibration and no enable before the regulator: refused, nothing commanded",
                  !A::regulator() && !A::calibrate() && !A::enable() && uint32_t{A::regs().CR} == 0u);
        b.verdict("the clock and the configuration on a converter not yet powered", A::configure(plain) && A::clock_mode() == Desk::usual.mode);
        const uint32_t t0 = Desk::cycles();
        const bool on_now = A::regulator_on(Desk::clock);
        const uint32_t waited = Desk::cycles() - t0;
        b.verdict("regulator_on(): the regulator on, nothing else", on_now && uint32_t{A::regs().CR} == Cr::advregen);
        b.at_least("and its start-up waited for, in full", waited, us(C::regulator_us), "core cycles");
        b.verdict("regulator_on() on a running regulator answers at once", A::regulator_on(Desk::clock));

        const bool off_first = A::configure(usual({.auto_off = true})) && !A::calibrate();
        const bool dma_first = A::configure(usual({.dma = true})) && !A::calibrate();
        b.verdict("a calibration is refused in auto-off, and with the DMA requests on",
                  off_first && dma_first && uint32_t{A::regs().CR} == Cr::advregen && A::configure(plain));
        A::clear_flags(AdcFlag::calibrated);
        const uint32_t t1 = Desk::cycles();
        const bool swept = A::calibrate();
        const uint32_t t2 = Desk::cycles();
        const uint8_t factor = A::calibration();
        b.verdict("a calibration ends, told by its flag, its factor in both registers",
                  swept && A::flag(AdcFlag::calibrated) && factor != 0u && (A::result() & 0x7Fu) == factor);
        say("factor ", factor, " less one, in ", static_cast<uint32_t>(uint64_t{t2 - t1} * adc_hz() / Desk::Clock::hz),
            " ADC cycles");
        b.verdict("a factor is refused while the converter is disabled", !A::set_calibration(1) && A::calibration() == factor);
        b.verdict("enable(): ready, and again true", A::enable() && A::enabled() && A::flag(AdcFlag::ready) && A::enable());
        const uint8_t other = factor ^ 5u;
        b.verdict("a factor written to the enabled converter reads back; one past seven bits is refused",
                  A::set_calibration(other) && A::calibration() == other && !A::set_calibration(128) &&
                      A::calibration() == other);
        b.verdict("enabled, it refuses the power verbs, a calibration, a configuration and the watchdogs",
                  !A::regulator_off() && !A::calibrate() && !A::configure(plain) && !A::watchdog1(0, 1, false) &&
                      !A::watchdog1_off() && !A::watchdog2(1, 0, 1) && !A::watchdog3(1, 0, 1) &&
                      uint32_t{A::regs().CR} == (Cr::advregen | Cr::aden) && A::regulator());
        uint16_t none = 0;
        b.verdict("disable(): ADEN down, and again true; read() then refused",
                  A::disable() && !A::enabled() && !A::flag(AdcFlag::ready) && A::disable() && !A::read(none, 16) &&
                      !A::converting());
        b.verdict("regulator_off(): the regulator off, the factor kept",
                  A::regulator_off() && uint32_t{A::regs().CR} == 0u && A::calibration() == other);

        // init() whole, twice; release(), which leaves nothing behind.
        const Config armed = usual({.sample1 = longest, .trigger = Desk::trigger, .trigger_edge = AdcEdge::rising});
        const bool once = A::init(Desk::clock, armed, Desk::usual.stated_hz) && A::select_channel(A::input_code(Input::vrefint));
        // The factor's own scatter from one sweep to the next is the chip's, so
        // that init() adds the one is not judged here.
        say("factor after init() ", A::calibration());
        A::start();
        const bool runs = A::converting();
        b.verdict("armed for a trigger, it refuses a channel's switch and a factor",
                  runs && !A::vrefint(true) && !A::temperature(true) && !A::vbat(true) && !A::vrefint() &&
                      !A::set_calibration(factor));
        b.verdict("init() of a converter waiting for a trigger: it is stopped and comes up again, no channel selected",
                  once && A::init(Desk::clock, armed, Desk::usual.stated_hz) && !A::converting() && A::enabled() &&
                      A::selection() == 0u && A::selected() == 0u);
        const bool dressed = A::select_channel(A::input_code(Input::vrefint)) && A::vrefint(true) && A::temperature(true) &&
                             A::vbat(true) && A::vrefint() && A::temperature() && A::vbat();
        A::interrupts(AdcFlag::overrun, true);
        A::start();
        const bool let_go = A::release();
        const bool shut = !A::bus_clock();
        A::bus_clock(true);
        b.verdict("release(): stopped, disabled, no interrupt, the sources and the regulator off, the gate closed",
                  dressed && let_go && shut && uint32_t{A::regs().CR} == 0u && A::interrupts() == 0u && !A::vrefint() &&
                      !A::temperature() && !A::vbat());
        done();
    }

    // =============================================================================
    // c - the clock and the times
    // =============================================================================

    static void times() {
        auto& b = Desk::bench;
        if (!ready("the converter up", prepare())) {
            return;
        }
        constexpr std::array<const char*, 8> name{"1.5", "3.5", "7.5", "12.5", "19.5", "39.5", "79.5", "160.5"};
        const uint32_t loop = turn();
        say("ADC clock ", adc_hz(), " Hz; one look at a flag ", loop, " core cycles");
        bool all = true;
        for (uint8_t s = 0; s < 8u; ++s) {
            const AdcSampleTime t = static_cast<AdcSampleTime>(s);
            const Config c = usual({.sample1 = t, .sample2 = AdcSampleTime::cycles19_5});
            // ES0548 2.6.4: at the two shortest a conversion may take one ADC
            // cycle more, "in single conversion mode or first conversion of a
            // sequence"; whether each of a sum counts as one is not said.
            all = timed(name[s], c, adc_conversion_half_cycles(c, level_[0].channel), loop, 0, s < 2u ? 2u : 0u) && all;
        }
        b.verdict("the eight sampling times: each conversion the sampling and 12.5 ADC cycles", all);
        const Config second = usual({.sample1 = AdcSampleTime::cycles7_5,
                                     .sample2 = AdcSampleTime::cycles39_5,
                                     .sample2_channels = 1u << level_[0].channel});
        b.verdict("a channel given the second sampling time takes it, and conversion_half_cycles() says so",
                  timed("the second time", second, 79u + 25u, loop) &&
                      A::conversion_half_cycles(level_[0].channel) == 79u + 25u &&
                      A::conversion_half_cycles(level_[1].channel) == 15u + 25u);
        all = true;
        for (const AdcRes r : {AdcRes::bits10, AdcRes::bits8, AdcRes::bits6}) {
            const Config c = usual({.resolution = r, .sample1 = AdcSampleTime::cycles12_5});
            all = timed("a lower resolution", c, 25u + adc_sar_half_cycles(r), loop) && all;
        }
        b.verdict("ten, eight and six bits: two ADC cycles less a step", all);

        all = true;
        for (const Road& road : Desk::others) {
            const Config c = on(road, {.sample1 = AdcSampleTime::cycles12_5});
            bool ok = A::init(Desk::clock, c, road.stated_hz) && A::clock_mode() == road.mode &&
                      (road.mode != AdcClockMode::async || A::async_source() == road.source);
            ok = ok && timed("another road", c, 50u, turn(), Desk::others_error);
            say("mode ", static_cast<uint8_t>(road.mode), ", divider ", adc_presc_divisor(road.prescaler), ": ", adc_hz(),
                " Hz, ", ok ? "right" : "WRONG");
            all = all && ok;
        }
        b.verdict("the clock's other roads: 128 conversions in as many cycles of each", all);

        const bool up = A::init(Desk::clock, plain, Desk::usual.stated_hz);
        bool refused = up;
        const uint32_t factor = A::calibration();
        for (const Road& road : Desk::refused) {
            const Config c = on(road, {});
            refused = refused && !A::init(Desk::clock, c, road.stated_hz) && A::enabled() && A::calibration() == factor;
            (void)A::disable();
            refused = refused && !A::configure(c) && A::clock_mode() == Desk::usual.mode && A::enable();
        }
        b.verdict("a rate outside the limits, or a source that stands: refused by init() and by configure(), nothing written",
                  refused);
        changes();
        done();
    }
    /// A clock that changes, told and not made: the converter runs slower than
    /// it might between the two commits, never faster.
    static void changes() {
        auto& b = Desk::bench;
        using M = AdcClockMode;
        static_assert(A::effective_clock_mode(M::pclk_div1, C::max_hz) == M::pclk_div1 &&
                      A::effective_clock_mode(M::pclk_div1, C::max_hz + 1u) == M::pclk_div2 &&
                      A::effective_clock_mode(M::pclk_div1, 2u * C::max_hz + 2u) == M::pclk_div4 &&
                      A::effective_clock_mode(M::pclk_div2, 2u * C::max_hz) == M::pclk_div2 &&
                      A::effective_clock_mode(M::pclk_div2, 2u * C::max_hz + 2u) == M::pclk_div4 &&
                      A::effective_clock_mode(M::pclk_div4, C::min_hz) == M::pclk_div4 &&
                      A::effective_clock_mode(M::async, 4u * C::max_hz) == M::async);
        const uint32_t fast = 2u * C::max_hz + 2u;
        const uint8_t ch = A::input_code(Input::vrefint);
        const Config half{.clock_mode = M::pclk_div2, .sample1 = longest, .oversampling = true,
                          .oversampling_ratio = AdcOversampling::x4, .oversampling_shift = 2};
        bool ok = set(half) && A::select_channel(ch);
        const auto summing = [] { return uint32_t{A::regs().CFGR2} & ~uint32_t{Regs::Cfgr2::ckmode}; };
        const uint32_t sums = summing();
        ok = ok && A::prepare(fast) == ClockReady::ready && A::serves(fast);
        A::commit(fast);
        const bool slower = A::clock_mode() == M::pclk_div4 && A::enabled() && A::adc_hz(fast) == fast / 4u &&
                            summing() == sums;
        A::commit(Desk::Clock::hz);
        const bool back = A::clock_mode() == M::pclk_div2 && A::enabled() && A::config().clock_mode == M::pclk_div2 &&
                          sums != 0u && summing() == sums;
        b.verdict("commit(): the division follows a rate that would pass the ceiling, and comes back with it; the rest of CFGR2 stays",
                  ok && slower && back);
        ok = A::disable();
        A::commit(fast);
        const bool stays_off = A::clock_mode() == M::pclk_div4 && !A::enabled();
        const bool judged = !A::configure(half);   // half of this rate is past the ceiling
        A::commit(Desk::Clock::hz);
        b.verdict("configure() judges by the rate the last commit() told", judged && A::configure(half));
        b.verdict("on a disabled converter too, which stays disabled", ok && stays_off && A::clock_mode() == M::pclk_div2 && !A::enabled());
        Config own{.clock_mode = M::async, .prescaler = AdcPresc::div4, .sample1 = longest};
        for (uint8_t s = 0; s < 4u; ++s) {
            const auto from = static_cast<typename C::AsyncSource>(s);
            if (C::async_known(from) && C::async_is_core(from)) {
                own.async_source = from;
            }
        }
        const bool fixed = set(own);
        const bool cannot = A::prepare(4u * C::max_hz + 4u) == ClockReady::cannot &&
                            A::prepare(4u * C::max_hz) == ClockReady::ready;
        A::commit(fast);
        const bool untouched = A::clock_mode() == M::async && A::enabled();
        A::commit(Desk::Clock::hz);
        b.verdict("on the core's clock through the fixed divider: a rate past the ceiling cannot be served",
                  fixed && cannot && untouched);
        // And under the floor, which no division of PCLK brings back: a rate
        // that init() and configure() refuse.
        const auto floor_of = [](const Config& c, uint32_t division) {
            return set(c) && A::prepare(division * C::min_hz) == ClockReady::ready &&
                   A::prepare(division * C::min_hz - division) == ClockReady::cannot;
        };
        bool floors = floor_of(own, 4) && floor_of(half, 2);
        Config quarter = half;
        quarter.clock_mode = M::pclk_div4;
        floors = floor_of(quarter, 4) && floors;
        b.verdict("a rate that leaves the converter under its floor cannot be served, on either road", floors);
        // The prescaler from code 3 to code 2, a bit to clear; then PCLK's road,
        // with another source's name in the configuration.
        const auto presc = [] { return static_cast<AdcPresc>(Regs::Ccr::presc.in(A::regs().CCR)); };
        Config sixth = own;
        sixth.prescaler = AdcPresc::div6;
        bool roads = A::disable() && A::configure(sixth) && presc() == AdcPresc::div6;
        roads = A::configure(own) && presc() == AdcPresc::div4 && A::async_source() == own.async_source && roads;
        Config bus = half;
        for (uint8_t s = 0; s < 4u; ++s) {
            const auto from = static_cast<typename C::AsyncSource>(s);
            if (C::async_known(from) && from != own.async_source) {
                bus.async_source = from;
            }
        }
        roads = A::configure(bus) && A::async_source() == own.async_source && roads;
        b.verdict("configure(): a prescaler in the other's place; on PCLK's road the source stays as it was", roads);
        const bool armed = set(usual({.trigger = Desk::trigger, .trigger_edge = AdcEdge::rising})) && A::select_channel(ch);
        A::start();
        const bool busy = A::prepare(Desk::Clock::hz) == ClockReady::busy;
        b.verdict("busy while it is armed, ready once stopped",
                  armed && busy && A::stop() && A::prepare(Desk::Clock::hz) == ClockReady::ready);
    }

    // =============================================================================
    // d - voltages
    // =============================================================================

    static uint32_t supply_from(uint32_t code) {
        return (uint32_t{C::Factory::characterization_mv} * C::Factory::vrefint_cal() + code / 2u) / code;
    }
    static void voltages() {
        auto& b = Desk::bench;
        if (!ready("the converter up", prepare(on(Desk::slow, {.sample1 = longest})))) {
            return;
        }
        const bool slept = A::vrefint(false) && A::temperature(false);
        uint16_t supply = 0;
        for (const AdcV2Internal<C>& in : Desk::internals) {
            const auto wake = [&](bool on_now) {
                return in.input == Input::vrefint       ? A::vrefint(on_now) && A::vrefint() == on_now
                       : in.input == Input::temperature ? A::temperature(on_now) && A::temperature() == on_now
                                                        : A::vbat(on_now) && A::vbat() == on_now;
            };
            const bool awake = wake(true);
            pause(us(awake_us));
            const bool chosen = A::select_sync(in.input) && A::selected() == A::input_code(in.input);
            const uint16_t data = A::read_settled(4);
            int32_t value = 0;
            if (in.input == Input::vrefint) {
                supply = A::vdda_mv(data);
                value = supply;
            } else if (in.input == Input::temperature) {
                value = A::temperature_centi_c(data, supply);
                value = value == INT32_MIN ? value : value / 10;
            } else {
                value = in.divided * adc_mv(data, 4096, supply);
            }
            const bool asleep = wake(false);
            // A part whose data sheet gives no second point has no degrees.
            const bool blank = in.input == Input::temperature && C::Factory::ts_cal2() == 0u;
            const bool within = blank ? value == INT32_MIN : (in.high == 0u || (value >= in.low && value <= in.high));
            say(in.name, ": ", data, " counts, ", value, in.input == Input::temperature ? " tenths of a degree" : " mV");
            b.verdict(in.name, slept && awake && chosen && asleep && within);
        }
        const uint8_t before = A::selected();
        b.verdict("a channel the converter does not number is refused, the selection as it was",
                  !A::select_channel(A::channels) && A::selected() == before && A::selection() == 1u << before);

        if constexpr (!source) {
            b.skip("the pads: this desk has no source of known voltages");
        } else {
            uint32_t worst = 0;
            // From 0.2 V to 0.2 V below the reference at 3.3 V, which is as far
            // as an amplifier's output goes.
            for (uint16_t code = 300; code <= 3800u; code = static_cast<uint16_t>(code + 500u)) {
                Desk::source_set(0, code);
                Desk::source_set(1, static_cast<uint16_t>(4100u - code));
                const uint32_t ea = away(mean(Desk::channel_a, 2), code);
                const uint32_t eb = away(mean(Desk::channel_b, 2), 4100u - code);
                worst = ea > worst ? ea : worst;
                worst = eb > worst ? eb : worst;
            }
            b.at_most("eight voltages on both pads, the worst reading", worst, Desk::source_error, "counts off");
            using InA = AdcV2In<C, typename C::template Pad<Desk::pad_a>, Desk::channel_a>;
            Desk::source_set(0, 1200);
            A::claim(InA{});
            A::select(InA{});
            const uint16_t v = A::read_settled(2);
            b.verdict("a pad by its type",
                      A::selected() == Desk::channel_a && A::select_sync(InA{}) && away(v, 1200) <= Desk::source_error);
        }
        done();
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
            // The supply reads the same from either: a step of the datum is
            // `drop` bits of the 12-bit scale vdda_mv() works in.
            const auto supplied = [&](uint32_t datum) {
                const uint32_t mv = A::vdda_mv(static_cast<uint16_t>(datum));
                return away(mv, supply_from(l.code)) <= supply_from(l.code) * ((error + 1u) << drop) / l.code + 2u;
            };
            right = set(usual({.resolution = r, .sample1 = longest})) && A::select_channel(l.channel) && right;
            const uint32_t v = A::read();
            right = right && away(v, due) <= error && A::sample_steps() == 4096u >> drop &&
                    A::result_steps() == 4096u >> drop && supplied(v);
            left = set(usual({.resolution = r, .left_aligned = true, .sample1 = longest})) && left;
            const uint32_t up = r == AdcRes::bits6 ? 2u : 4u + drop;   // figure 44: six bits in a byte
            const uint32_t w = A::read();
            left = left && (w & ((1u << up) - 1u)) == 0u && away(w >> up, due) <= error && supplied(w);
            say(12u - drop, " bits: right ", v, ", left ", hex(w), ", supply ", A::vdda_mv(static_cast<uint16_t>(w)), " mV");
        }
        b.verdict("right-aligned: the datum loses two bits a step; result_steps() and vdda_mv() follow", right);
        b.verdict("left-aligned: the same datum at the top, zeros below, and vdda_mv() knows it", left);
        done();
    }

    // =============================================================================
    // f - the sequencers
    // =============================================================================

    static void sequences() {
        auto& b = Desk::bench;
        if (!ready("the converter up", prepare(usual({.sample1 = longest, .wait = true})))) {
            return;
        }
        // A bit a channel: the levels in numeric order, whichever way the letters
        // hold them.
        uint32_t mask = 0;
        for (uint8_t i = 0; i < levels_; ++i) {
            mask |= 1u << level_[i].channel;
        }
        const auto scanned = [&](bool backward) {
            bool ok = true;
            uint8_t seen = 0;
            A::clear_flags(AdcFlag::sequence_done);
            A::start();
            for (uint8_t i = 0; i < A::channels; ++i) {
                const uint8_t ch = backward ? static_cast<uint8_t>(A::channels - 1u - i) : i;
                for (uint8_t k = 0; k < levels_; ++k) {
                    if (level_[k].channel != ch) {
                        continue;
                    }
                    uint16_t v = 0;
                    ok = ok && !A::sequence_done() && taken(v) && near(v, level_[k]);
                    ok = ok && (seen != 0u || A::selected() == ch);
                    ++seen;
                }
            }
            return ok && at_rest() && A::sequence_done();
        };
        const bool forward = A::sequence(mask) && A::selection() == mask && scanned(false);
        b.verdict("a bit a channel: from the lowest up, EOS after the last and the converter at rest", forward);
        const bool turned = set(usual({.sample1 = longest, .scan = AdcScanDir::backward, .wait = true})) && A::sequence(mask);
        b.verdict("and from the highest down", turned && scanned(true));
        const uint8_t one[1] = {level_[0].channel};
        b.verdict("refused, the selection as it was: no channel, one past the last, the list",
                  !A::sequence(0) && !A::sequence(1u << A::channels) && !A::sequence_ordered(one, 1) && A::selection() == mask);

        const bool listed = set(usual({.sample1 = longest, .ordered_sequence = true, .wait = true})) && set_walk(8);
        A::clear_flags(AdcFlag::sequence_done);
        A::start();
        const bool first7 = read_walk(0, 7, 8);
        const bool early = A::sequence_done();
        const bool eighth = read_walk(7, 1, 8);
        b.verdict("the list: eight in the order written, EOS after the last and the converter at rest",
                  listed && first7 && !early && eighth && A::sequence_done() && at_rest() &&
                      A::selected() == walk_level(0).channel);
        const uint32_t word = A::selection();
        const uint8_t bad[2] = {1, 15};
        const std::array<uint8_t, 9> many{};
        b.verdict("refused, the list as it was: none, nine, channel 15, no list, a bit a channel",
                  !A::sequence_ordered(bad, 0) && !A::sequence_ordered(many.data(), 9) && !A::sequence_ordered(bad, 2) &&
                      !A::sequence_ordered(nullptr, 1) && !A::sequence(mask) && !A::select_channel(15) &&
                      A::selection() == word);
        const bool alone = A::select_channel(level_[1].channel) && A::selected() == level_[1].channel;
        A::clear_flags(AdcFlag::sequence_done);
        const bool lone = near(A::read(), level_[1]) && A::sequence_done();
        b.verdict("one channel selected on the list's face: a list of one", alone && lone);

        const bool cont = set(usual({.sample1 = longest, .ordered_sequence = true, .continuous = true, .wait = true})) && set_walk(5);
        A::clear_flags(AdcFlag::sequence_done);
        A::start();
        const bool laps = read_walk(0, 17, 5);
        b.verdict("continuous: the sequence again and again, the converter still running",
                  cont && laps && A::converting() && A::sequence_done());
        // Another sequence while it runs: stopped, rewritten, started again.
        const uint8_t two[2] = {level_[1].channel, level_[0].channel};
        const bool swapped = A::sequence_ordered(two, 2) && A::converting();
        uint16_t v0 = 0;
        uint16_t v1 = 0;
        const bool got = taken(v0) && taken(v1);
        b.verdict("a new sequence on a running converter starts from its first channel, nothing of the old one left",
                  swapped && got && near(v0, level_[1]) && near(v1, level_[0]));
        b.verdict("stop(): at rest, and again true", A::stop() && !A::converting() && A::stop());

        const Config one_by_one = usual({.sample1 = longest, .ordered_sequence = true, .discontinuous = true, .wait = true});
        const bool disc = set(one_by_one) && set_walk(5);
        bool parts = disc;
        for (uint8_t i = 0; i < 7u; ++i) {
            A::clear_flags(AdcFlag::sequence_done);
            A::start();
            parts = parts && read_walk(i, 1, 5) && at_rest() && A::sequence_done() == (i == 4u);
        }
        b.verdict("discontinuous: one a start, EOS with the fifth of five, then from the first", parts);
        const bool afresh = set(one_by_one) && set_walk(5);
        const uint16_t third = A::read_settled(3);
        const uint16_t fifth = A::read_settled(2);
        b.verdict("read_settled(): as many conversions as asked, the last one's result",
                  afresh && near(third, walk_level(2)) && near(fifth, walk_level(4)));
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
        (void)A::select_channel(level_[0].channel);
        A::start();
        const bool one = wait_flag(AdcFlag::sequence_done);
        (void)A::select_channel(level_[1].channel);
        uint16_t v = 0;
        const bool read = A::read(v);
        b.verdict("a result nobody read, then another channel asked for: the new one is the new one",
                  one && read && near(v, level_[1]) && !A::overrun());
        // The end of the sequence before stays told until somebody clears it.
        A::start();
        b.verdict("start() leaves the end of the sequence before to whoever clears it", A::sequence_done() && at_rest());

        // Two more than wait: the oldest is kept, the others lost.
        const Config list = usual({.sample1 = longest, .ordered_sequence = true});
        const bool walked = set(list) && set_walk(3);
        A::clear_flags(AdcFlag::sequence_done);
        A::start();
        const bool ended = wait_flag(AdcFlag::sequence_done);
        const bool over = A::overrun();
        const uint16_t oldest = A::result();
        b.verdict("three conversions nobody reads: an overrun, and the first kept",
                  walked && ended && over && near(oldest, walk_level(0)) && !A::ready());
        const bool again = A::select_channel(level_[1].channel);
        A::start();
        const bool cleared = !A::overrun();
        const bool came = taken(v);
        b.verdict("the next start() clears the overrun, which would lose every later result",
                  again && cleared && came && near(v, level_[1]));

        Config newest = list;
        newest.overrun_overwrite = true;
        const bool overwriting = set(newest) && set_walk(3);
        A::clear_flags(AdcFlag::sequence_done);
        A::start();
        const bool through = wait_flag(AdcFlag::sequence_done);
        const uint16_t last = A::result();
        b.verdict("overwriting: the last of the sequence in the data register, the overrun told",
                  overwriting && through && A::overrun() && near(last, walk_level(2)));

        // read() with the sequence before it still under way.
        const bool three = set(list) && set_walk(3);
        uint16_t r0 = 0;
        uint16_t r1 = 0;
        const bool twice = A::read(r0) && A::read(r1);
        b.verdict("read() twice over a sequence of three: its first rank both times",
                  three && twice && near(r0, walk_level(0)) && near(r1, walk_level(0)));
        const bool lap = set(usual({.sample1 = longest, .ordered_sequence = true, .continuous = true, .wait = true})) && set_walk(3);
        const bool later = A::read(r0) && A::read(r1);
        const bool running = A::converting() && A::stop();
        b.verdict("read() twice in continuous mode: the first rank, then a later one, the sequence not started over",
                  lap && later && near(r0, walk_level(0)) && !near(r1, walk_level(0)) && running);

        // A running sequence left to itself, then turned to another channel.
        const bool runs = set(usual({.sample1 = longest, .continuous = true})) && A::select_channel(level_[0].channel);
        A::start();
        const bool overran = wait([] { return A::overrun(); }, budget());
        const bool turned = A::select_channel(level_[1].channel);
        uint16_t f = 0;
        const bool fresh = taken(f);
        b.verdict("a running converter nobody reads, turned to another channel: the first result is that channel's",
                  runs && overran && turned && fresh && near(f, level_[1]) && A::stop());

        // With the requests on the reader is the DMA: start() takes nothing from
        // it. No channel serves them here, so the datum stays and the next one
        // is an overrun.
        const bool requests = set(usual({.sample1 = longest, .dma = true})) && A::select_channel(level_[0].channel);
        A::discard();
        A::start();
        const bool first = at_rest() && A::ready() && !A::overrun();
        const bool other = A::select_channel(level_[1].channel);
        A::start();
        const bool second = at_rest();
        const bool kept = A::overrun();
        const uint16_t w = A::result();
        b.verdict("with the DMA requests on, start() leaves an unread datum to its reader",
                  requests && first && other && second && kept && near(w, level_[0]));
        A::discard();
        b.verdict("discard(): no result waits, no overrun stands", !A::ready() && !A::overrun());

        const bool paced = set(usual({.sample1 = longest, .trigger = Desk::trigger, .trigger_edge = AdcEdge::rising}));
        const bool no_edge = !A::read(v) && A::read() == 0u && !A::converting();
        const bool sums = set(usual({.sample1 = longest, .oversampling = true, .triggered_oversampling = true}));
        A::clear_flags(AdcFlag::all);
        const bool refused = !A::read(v) && !A::converting() && !A::flag(AdcFlag::sampled);
        b.verdict("read() is refused under a hardware trigger, and with a trigger for each of a sum: nothing converted",
                  paced && no_edge && sums && refused);
        done();
    }

    // =============================================================================
    // h - the watchdogs
    // =============================================================================

    /// Whether `flag` comes up within `n` conversions.
    static bool trips(uint32_t flag, uint8_t n) {
        A::clear_flags(flag);
        for (uint8_t i = 0; i < n; ++i) {
            (void)A::read();
        }
        return A::flag(flag);
    }
    static void watchdogs() {
        auto& b = Desk::bench;
        if (!ready("the converter up", prepare())) {
            return;
        }
        const Level l = level_[0];
        const uint16_t margin = static_cast<uint16_t>(4u * l.error + 20u);
        const uint16_t low = static_cast<uint16_t>(l.code - margin);
        const uint16_t high = static_cast<uint16_t>(l.code + margin);
        (void)A::select_channel(l.channel);
        using F = AdcFlag;
        /// A watchdog's verb on the disabled converter, which comes back.
        const auto armed = [](auto&& arm) {
            const bool off = A::disable();
            const bool ok = arm();
            return off && ok && A::enable();
        };
        const auto one = [&](uint16_t lo, uint16_t hi, bool single = false, uint8_t ch = 0) {
            return armed([&] { return A::watchdog1(lo, hi, single, ch); });
        };
        const bool quiet = one(low, high) && !trips(F::watchdog1, 3);
        const bool under = one(high, 4095) && trips(F::watchdog1, 1);
        const bool above = one(0, low) && trips(F::watchdog1, 1);
        b.verdict("the first, on every channel: quiet inside its window, told below it and above it", quiet && under && above);
        const bool others = one(0, low, true, level_[1].channel) && !trips(F::watchdog1, 2);
        const bool mine = one(0, low, true, l.channel) && trips(F::watchdog1, 1);
        b.verdict("on one channel: another's conversion does not count, its own does", others && mine);
        const bool every = one(0, low) && (uint32_t{A::regs().CFGR1} & (Regs::Cfgr1::awd1sgl | Regs::Cfgr1::awd1ch)) == 0u;
        const bool lone = one(0, low, true, l.channel);
        const uint32_t cfgr = A::regs().CFGR1;
        const bool kept = set(plain) && uint32_t{A::regs().CFGR1} == cfgr && trips(F::watchdog1, 1);
        const bool live = A::watchdog_thresholds(1, low, high) && !trips(F::watchdog1, 2) &&
                          A::watchdog_thresholds(1, high, 4095) && trips(F::watchdog1, 1);
        const bool off = armed([] { return A::watchdog1_off(); }) && !trips(F::watchdog1, 2);
        b.verdict("configure() keeps it, its thresholds move live, watchdog1_off() ends it",
                  every && lone && kept && live && off);

        const uint32_t bit = 1u << l.channel;
        const auto masked = [&](uint32_t flag, uint8_t which, auto&& verb) {
            const auto arm = [&](uint32_t m, uint16_t lo, uint16_t hi) { return armed([&] { return verb(m, lo, hi); }); };
            const uint32_t chosen = which == 2u ? A::watchdog2_channels() : A::watchdog3_channels();
            const bool inside = chosen == 0u && arm(bit, low, high) && !trips(flag, 3);
            const bool below = arm(bit, high, 4095) && trips(flag, 1);
            const bool over = arm(bit, 0, low) && trips(flag, 1);
            const bool moved = A::watchdog_thresholds(which, low, high) && !trips(flag, 2) &&
                               A::watchdog_thresholds(which, high, 4095) && trips(flag, 1);
            const bool elsewhere = arm(1u << level_[1].channel, 0, low) && !trips(flag, 2) &&
                                   (which == 2u ? A::watchdog2_channels() : A::watchdog3_channels()) == 1u << level_[1].channel;
            const bool ended = arm(0, 0, 1) && !trips(flag, 2);
            return inside && below && over && moved && elsewhere && ended && !A::flag(F::watchdog1);
        };
        A::clear_flags(F::all);
        b.verdict("the second: a mask of channels, its thresholds moved live",
                  masked(F::watchdog2, 2, [](uint32_t m, uint16_t lo, uint16_t hi) { return A::watchdog2(m, lo, hi); }));
        b.verdict("the third, the same",
                  masked(F::watchdog3, 3, [](uint32_t m, uint16_t lo, uint16_t hi) { return A::watchdog3(m, lo, hi); }));
        (void)A::disable();
        b.verdict("refused: a threshold too wide, a channel that is none, a fourth watchdog",
                  !A::watchdog1(0, 4096, false) && !A::watchdog1(4096, 0, false) && !A::watchdog1(0, 1, true, A::channels) &&
                      !A::watchdog2(1u << A::channels, 0, 1) && !A::watchdog3(1u << A::channels, 0, 1) &&
                      !A::watchdog_thresholds(1, 0, 4096) && !A::watchdog_thresholds(4, 0, 1) &&
                      !A::watchdog_thresholds(0, 0, 1));
        const bool six = A::configure(usual({.resolution = AdcRes::bits6, .sample1 = longest}));
        b.verdict("at six bits thresholds with low bits set are refused, by each and live (table 77)",
                  six && !A::watchdog1(0x01, 0xFC0, false) && !A::watchdog1(0, 0xFFF, false) && A::watchdog1(0, 0xFC0, false) &&
                      !A::watchdog2(bit, 0x20, 0xFC0) && !A::watchdog3(bit, 0, 0xFE0) && A::watchdog2(0, 0, 0xFC0) &&
                      !A::watchdog_thresholds(1, 0, 0xFC1) && A::watchdog_thresholds(1, 0x40, 0xFC0));
        const bool summed = A::configure(usual({.resolution = AdcRes::bits6, .sample1 = longest, .oversampling = true}));
        b.verdict("oversampled, all twelve bits count whatever the resolution (15.8.2)",
                  summed && A::watchdog1(0x01, 0xFFF, false) && A::watchdog_thresholds(1, 0, 0xFC1));
        done();
    }

    // =============================================================================
    // i - the oversampler
    // =============================================================================

    static void oversampler() {
        auto& b = Desk::bench;
        if (!ready("the converter up", prepare())) {
            return;
        }
        const Level l = level_[0];
        (void)A::select_channel(l.channel);
        uint32_t v = 0;
        bool all = true;
        for (const auto& [r, shift] :
             {std::pair{AdcOversampling::x2, uint8_t{0}}, std::pair{AdcOversampling::x4, uint8_t{2}},
              std::pair{AdcOversampling::x8, uint8_t{0}}, std::pair{AdcOversampling::x16, uint8_t{0}},
              std::pair{AdcOversampling::x16, uint8_t{8}}, std::pair{AdcOversampling::x32, uint8_t{1}},
              std::pair{AdcOversampling::x64, uint8_t{6}}, std::pair{AdcOversampling::x128, uint8_t{3}},
              std::pair{AdcOversampling::x256, uint8_t{8}}}) {
            const bool ok = set(usual({.sample1 = longest, .oversampling = true, .oversampling_ratio = r, .oversampling_shift = shift}));
            v = A::read();
            const uint32_t n = adc_oversampling_ratio(r);
            say("x", n, " >> ", shift, ": ", v, " for ", (l.code * n) >> shift, ", steps ", A::result_steps());
            // Every conversion of the sum may be off by the reading's error; the
            // rounding is half a count.
            all = ok && away(v, (l.code * n) >> shift) <= ((l.error * n) >> shift) + 1u &&
                  A::result_steps() == (4096u * n) >> shift && all;
        }
        b.verdict("sums of 2 to 256 conversions, shifted by 0 to 8, and result_steps() with them", all);
        const uint32_t mv = A::vdda_mv(static_cast<uint16_t>(v));
        const bool sixteen = set(usual({.sample1 = longest, .oversampling = true, .oversampling_ratio = AdcOversampling::x16}));
        const uint32_t wide = A::vdda_mv(A::read());
        const auto same = [&](uint32_t m) { return away(m, supply_from(l.code)) <= supply_from(l.code) * (l.error + 1u) / l.code + 1u; };
        b.verdict("vdda_mv() of an oversampled datum is that of a plain one", sixteen && same(mv) && same(wide));

        // One result is N conversions long: eight places of the list less two,
        // at four conversions each.
        const Config list = usual({.sample1 = AdcSampleTime::cycles39_5, .ordered_sequence = true, .overrun_overwrite = true,
                                   .oversampling = true, .oversampling_ratio = AdcOversampling::x4, .oversampling_shift = 2});
        bool four = set(list) && set_walk(2);
        (void)span();
        const uint32_t two = span();
        four = four && set_walk(8);
        const uint32_t got = span() - two;
        const uint32_t due = in_core(24u * (79u + 25u));
        const uint32_t slack = in_core(2) + 2u * turn();
        say("six places of four conversions: ", got, " core cycles for ", due, " +-", slack);
        b.verdict("x4 in a sequence: every place four conversions", four && away(got, due) <= slack);

        // The watchdog looks at bits 15:4 of the datum (15.8.2).
        const auto guarded = [&](uint16_t lo, uint16_t hi) {
            return A::disable() && A::watchdog1(lo, hi, false) && A::enable();
        };
        const bool summed = set(usual({.sample1 = longest, .oversampling = true, .oversampling_ratio = AdcOversampling::x16})) &&
                            A::select_channel(l.channel);
        const bool watched = summed &&
                             guarded(static_cast<uint16_t>(l.code - 100u), static_cast<uint16_t>(l.code + 101u)) &&
                             !trips(AdcFlag::watchdog1, 2) && guarded(static_cast<uint16_t>(l.code + 101u), 4095) &&
                             trips(AdcFlag::watchdog1, 1);
        b.verdict("the watchdog on a sum of sixteen: its upper twelve bits", watched);
        done();
    }

    // =============================================================================
    // j - a hardware pace
    // =============================================================================

    /// Core cycles from the first of `n` + 1 results to the last, each read as
    /// it comes; every value the one of its place in `due`. 0 when one does not
    /// come.
    template <typename Due>
    static uint32_t beats(uint8_t n, Due due) {
        uint32_t t0 = 0;
        for (uint8_t i = 0; i <= n; ++i) {
            uint16_t v = 0;
            if (!taken(v) || !near(v, due(i))) {
                say("beat ", i, ": ", v, " for ", due(i).code);
                return 0;
            }
            t0 = i == 0u ? Desk::cycles() : t0;
        }
        return Desk::cycles() - t0;
    }
    /// A pace at which `conversions` of the longest sampling end between two
    /// edges, with room for this core's loop.
    static uint32_t slow_period(uint32_t conversions) {
        return conversions * in_core(adc_conversion_half_cycles(plain, 0) + 16u) + 40u * turn();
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
        const auto same = [&](uint32_t) -> const Level& { return l; };
        const uint32_t period = slow_period(1);
        const uint32_t loop = 3u * turn();
        const uint32_t conversion = in_core(adc_conversion_half_cycles(plain, l.channel));
        constexpr uint8_t n = 12;
        /// Armed, silent until the first edge, then `n` results timed.
        const auto run = [&](bool armed, uint32_t every, uint32_t high, uint8_t count, auto&& due) {
            A::start();
            bool ok = armed && A::converting();
            pause(2u * conversion);
            ok = ok && !A::ready();   // no edge yet
            Desk::pace(every, high);
            const uint32_t t = beats(count, due);
            Desk::pace_off();
            ok = ok && A::converting() && !A::overrun();   // 15.3.12: a hardware trigger leaves ADSTART up
            return ok && A::stop() ? t : 0u;
        };
        const Config up = usual({.sample1 = longest, .trigger = Desk::trigger, .trigger_edge = AdcEdge::rising});
        Config down = up;
        down.trigger_edge = AdcEdge::falling;
        Config both = up;
        both.trigger_edge = AdcEdge::both;
        const auto on_one = [&](const Config& c) { return set(c) && A::select_channel(l.channel); };
        // Two ADC cycles and the looks at either end: what separates two results
        // from the edges that made them.
        const uint32_t slack = in_core(4) + loop;
        const uint32_t rising = run(on_one(up), period, period / 2u, n, same);
        const uint32_t falling = run(on_one(down), period, period / 2u, n, same);
        const uint32_t each = run(on_one(both), 2u * period, period, n, same);
        say("a period of ", period, ": twelve in ", rising, " rising, ", falling, " falling; both edges of twice it, ", each);
        b.verdict("a conversion at every rising edge, and none before the first", away(rising, n * period) <= slack);
        b.verdict("at every falling edge", away(falling, n * period) <= slack);
        b.verdict("at both", away(each, n * period) <= slack);

        // Edges faster than a conversion: those that find it busy are ignored
        // (15.4), so a conversion starts at the first edge after the end of the
        // last. The period is long enough that the start's latency, four ADC
        // cycles at most, cannot move the end across an edge.
        const uint32_t fast = conversion * 2u / 5u;   // two and a half in one: every third edge
        if (loop > fast) {
            b.skip("edges during a conversion: this core cannot tell one from the next");
        } else {
            const uint32_t third = run(on_one(up), fast, fast / 2u, n, same);
            b.verdict("edges that come during a conversion are ignored", away(third, n * 3u * fast) <= slack);
        }

        Config steps = up;
        steps.ordered_sequence = true;
        steps.discontinuous = true;
        const uint32_t stepped = run(set(steps) && set_walk(5), period, period / 2u, n,
                                     [](uint32_t i) -> const Level& { return walk_level(i % 5u); });
        b.verdict("discontinuous: an edge a conversion, in the list's order", away(stepped, n * period) <= slack);

        Config sum = up;
        sum.oversampling = true;
        sum.oversampling_ratio = AdcOversampling::x4;
        sum.oversampling_shift = 2;
        const uint32_t long_period = 4u * period;
        const uint32_t whole = run(on_one(sum), long_period, period, 4, same);
        sum.triggered_oversampling = true;
        const uint32_t by_four = run(on_one(sum), period, period / 2u, 4, same);
        b.verdict("a sum of four: an edge each, or - triggered oversampling - four edges",
                  away(whole, 4u * long_period) <= slack && away(by_four, 16u * period) <= slack);
        done();
    }

    // =============================================================================
    // k - the interrupt
    // =============================================================================

    static bool told(uint32_t mask) {
        return wait([mask] { return (hits_ & mask) == mask; }, budget());
    }
    static void interrupts() {
        auto& b = Desk::bench;
        if (!ready("the converter up", prepare(usual({.sample1 = longest, .ordered_sequence = true})))) {
            return;
        }
        using F = AdcFlag;
        using Line = typename C::Interrupts;
        const Level l = level_[0];
        const bool chosen = A::select_channel(l.channel) && A::disable();
        A::clear_flags(F::all);
        Line::clear_pending(A::irq());
        Line::enable(A::irq());
        const auto alone = [&](const char* name, uint32_t flag, auto&& cause) {
            hits_ = 0;
            entries_ = 0;
            A::discard();
            A::clear_flags(F::all);
            A::interrupts(flag, true);
            const bool armed = A::interrupts() == flag;
            cause();
            const bool came = told(flag);
            pause(8u * turn());
            const bool good = armed && came && hits_ == flag && entries_ == 1u && !A::flag(flag);
            if (!good) {
                say(name, ": flags ", hex(uint32_t{hits_}), ", ", uint32_t{entries_}, " entries");
            }
            (void)A::stop();
            A::interrupts(flag, false);
            return good && A::interrupts() == 0u;
        };
        const auto convert = [] {
            A::start();
            (void)at_rest();
        };
        b.verdict("the end of a calibration", chosen && alone("calibrated", F::calibrated, [] { (void)A::calibrate(); }));
        // By hand, these two: the verbs wait for the flag that the handler takes.
        // The enable's store is given again while ADEN reads clear, as enable()
        // does.
        const bool ready_told = alone("ready", F::ready, [] {
            (void)wait(
                [] {
                    if (!A::enabled()) {
                        A::regs().CR = Cr::advregen | Cr::aden;
                    }
                    return A::enabled();
                },
                budget());
        });
        b.verdict("ready, by its interrupt: one entry, the flag handed back and cleared", ready_told && A::enable());
        // The calibration above left the factor less one (15.3.3, step 4), and the
        // levels were measured with the whole one.
        (void)A::set_calibration(A::calibration() + 1u);
        b.verdict("the channels taken", alone("channels", F::channels_ready, [&] { A::regs().CHSELR = 0xFFFF'FFF0u | l.channel; }));
        b.verdict("the end of a sampling", alone("sampled", F::sampled, convert));
        const bool eoc = alone("converted", F::converted, convert);
        b.verdict("a result, EOC left up by isr() until the handler reads it", eoc && unread_ && near(datum_, l));
        b.verdict("the end of a sequence", alone("sequence", F::sequence_done, convert));
        const bool longer = set_walk(2);
        b.verdict("an overrun", longer && alone("overrun", F::overrun, convert));
        const auto guard = [&](auto&& arm) { return A::disable() && arm() && A::enable(); };
        const uint32_t bit = 1u << l.channel;
        bool dogs = A::select_channel(l.channel) && guard([] { return A::watchdog1(4000, 4095, false); }) &&
                    alone("watchdog 1", F::watchdog1, convert) && guard([] { return A::watchdog1_off(); });
        dogs = dogs && guard([&] { return A::watchdog2(bit, 4000, 4095); }) && alone("watchdog 2", F::watchdog2, convert) &&
               guard([] { return A::watchdog2(0, 0, 4095); });
        dogs = dogs && guard([&] { return A::watchdog3(bit, 4000, 4095); }) && alone("watchdog 3", F::watchdog3, convert) &&
               guard([] { return A::watchdog3(0, 0, 4095); });
        b.verdict("each of the three watchdogs", dogs);
        hits_ = 0;
        A::clear_flags(F::all);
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
    // l - the stream
    // =============================================================================

    static constexpr uint32_t ring_size = 64;
    alignas(4) static inline uint16_t ring_[ring_size]{};

    /// `n` samples from the ring, each the walk's next. first_ is where the
    /// first of them stood.
    template <typename View>
    static bool follow(uint32_t n, uint8_t length, uint32_t period, uint32_t& at) {
        const uint32_t end = at + n;
        const uint32_t limit = (n / length + 4u) * period;
        const uint32_t t0 = Desk::cycles();
        while (at < end) {
            const auto run = View::read_span();
            if (at == 0u && !run.empty()) {
                first_ = run.data();
            }
            for (const uint16_t v : run) {
                if (at < end && !near(v, walk_level(at % length))) {
                    say("sample ", at, ": ", v, " for ", walk_level(at % length).code);
                    return false;
                }
                ++at;
            }
            if (!run.empty() && !View::consume(static_cast<uint32_t>(run.size()))) {
                say("the ring went round the reader at sample ", at);
                return false;
            }
            if (Desk::cycles() - t0 > limit) {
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
            constexpr uint8_t length = 5;
            if (!ready("the converter up", prepare(usual({.sample1 = longest, .ordered_sequence = true, .dma = true,
                                                          .dma_circular = true, .trigger = Desk::trigger,
                                                          .trigger_edge = AdcEdge::rising})))) {
                return;
            }
            const uint32_t period = slow_period(length);
            // The recovery's order, which is the first start's too: the converter
            // stopped, the channel stopped, what neither will take thrown away,
            // the ring from its first element, the sequence from its first channel.
            const auto run = [](bool told = false) {
                const bool stopped = A::stop();
                Ring::stop();
                A::discard();
                if (told) {
                    A::interrupts(AdcFlag::overrun, true);
                }
                const bool on_again = Ring::start();
                View::clear();
                View::clear_overruns();
                A::start();
                return stopped && on_again && !A::overrun() && A::converting();
            };
            Ring::arm(A::data_address(), A::dma_request, ring_);
            const bool started = set_walk(length) && run();
            Desk::pace(period, period / 2u);
            uint32_t at = 0;
            const bool whole = follow<View>(5u * ring_size + ring_size / 2u, length, period, at);
            b.verdict("five laps and a half of the ring: every sample the sequence's next, no overrun",
                      started && whole && View::overruns() == 0u && !A::overrun());

            // The channel stopped until the converter loses a datum.
            Ring::stop();
            const bool lost = wait([] { return A::overrun(); }, budget());
            Desk::pace_off();
            const bool back = run();
            pause(period);
            const uint32_t stale = View::count();
            Desk::pace(period, period / 2u);
            at = 0;
            const bool again = follow<View>(2u * ring_size, length, period, at);
            b.verdict("starved, it overruns; stopped, emptied and started, both run again", lost && back);
            b.equals("samples in the ring before the first trigger after it", stale, 0u, "");
            b.verdict("from the first sample after it, the sequence from its first channel, at the ring's first element",
                      again && !A::overrun() && first_ == &ring_[0]);

            // Once more with the edges still coming, as in a program that does
            // not own its timer's stop.
            Ring::stop();
            const bool lost_again = wait([] { return A::overrun(); }, budget());
            const bool back_again = run();
            at = 0;
            const bool goes_on = follow<View>(2u * ring_size, length, period, at);
            b.verdict("the same with the timer running: two laps from the sequence's first channel",
                      lost_again && back_again && goes_on && first_ == &ring_[0] && !A::overrun() && View::overruns() == 0u);

            // The same told by the interrupt, the timer running: OVR left up, so
            // that no request passes before the recovery, the converter at rest,
            // one entry however long the program takes to come.
            using Line = typename C::Interrupts;
            hits_ = 0;
            entries_ = 0;
            Line::clear_pending(A::irq());
            Line::enable(A::irq());
            bool told = run(true);
            Ring::stop();
            told = wait([] { return hits_ != 0u; }, budget()) && told;
            pause(period);
            told = told && hits_ == AdcFlag::overrun && entries_ == 1u && A::overrun() && !A::converting() &&
                   A::interrupts() == 0u;
            const bool back_told = run(true);
            at = 0;
            const bool goes_on_told = follow<View>(2u * ring_size, length, period, at);
            b.verdict("an overrun by interrupt: one entry, the flag still up, the converter stopped", told);
            b.verdict("and the recovery from there: two laps from the sequence's first channel, the interrupt armed",
                      back_told && goes_on_told && first_ == &ring_[0] && !A::overrun() && entries_ == 1u &&
                          A::interrupts() == AdcFlag::overrun);
            Desk::pace_off();
            (void)A::stop();
            A::interrupts(AdcFlag::all, false);
            Line::disable(A::irq());
            Ring::stop();
            done();
        }
    }

    // =============================================================================
    // m - a one-shot block
    // =============================================================================

    static constexpr uint32_t block_size = 40;
    static constexpr uint16_t canary = 0xA5A5;
    alignas(4) static inline uint16_t block_[block_size + 4u]{};

    static void one_shot() {
        auto& b = Desk::bench;
        if constexpr (!Block::present || !Desk::paced) {
            b.skip("the one-shot block: this desk names no receive engine, or no timer");
        } else {
            constexpr uint8_t length = 5;
            if (!ready("the converter up", prepare(usual({.sample1 = longest, .ordered_sequence = true, .dma = true,
                                                          .trigger = Desk::trigger, .trigger_edge = AdcEdge::rising})))) {
                return;
            }
            const uint32_t period = slow_period(length);
            Block::arm(A::data_address(), A::dma_request);
            A::discard();
            bool filled = set_walk(length);
            bool order = true;
            bool beyond = true;
            bool ended = true;
            // Twice: the second block's first sample is the sequence's first
            // again, "the scan sequence is stopped and reset" (15.5.5).
            for (uint8_t lap = 0; lap < 2u; ++lap) {
                for (uint16_t& v : block_) {
                    v = canary;
                }
                block_flags_ = 0;
                // Two samples short of a whole number of sequences.
                filled = Block::start(std::span<uint16_t>(block_, block_size - 2u)) && filled;
                A::start();
                Desk::pace(period, period / 2u);
                filled = wait([] { return (block_flags_ & Block::flag_complete) != 0u; }, budget()) && filled;
                // The converter raises no request after the channel's last beat and
                // converts no more, however many edges come: ADSTART "is cleared at
                // end of the DMA transfer" (15.3.12).
                pause(6u * period);
                Desk::pace_off();
                ended = ended && !A::converting() && !A::overrun() && !A::ready();
                for (uint32_t i = 0; order && i < block_size - 2u; ++i) {
                    if (!near(block_[i], walk_level(i % length))) {
                        say("sample ", i, ": ", block_[i], " for ", walk_level(i % length).code);
                        order = false;
                    }
                }
                for (uint32_t i = block_size - 2u; i < block_size + 4u; ++i) {
                    beyond = beyond && block_[i] == canary;
                }
            }
            b.verdict("two blocks: filled, every sample the sequence's next, each from its first channel", filled && order);
            b.verdict("six edges more after each: the converter at rest, no overrun, nothing past the block", ended && beyond);
            (void)A::stop();
            Block::stop();
            done();
        }
    }

    // =============================================================================
    // n - wait mode and auto-off
    // =============================================================================

    static void low_power() {
        auto& b = Desk::bench;
        if (!ready("the converter up", prepare(usual({.sample1 = longest, .ordered_sequence = true, .continuous = true, .wait = true})))) {
            return;
        }
        const uint32_t conversion = in_core(adc_conversion_half_cycles(plain, 0) + 16u);
        const bool listed = set_walk(5);
        A::start();
        bool held = listed;
        for (uint8_t i = 0; i < 6u; ++i) {   // each result left for the time of three
            held = held && wait_flag(AdcFlag::converted);
            pause(3u * conversion);
            held = held && !A::overrun() && read_walk(i, 1, 5);
        }
        b.verdict("wait mode: read late, no result is lost and none is an overrun", held);
        // "Or if the EOC bit has been cleared" (15.6.1).
        const bool there = wait_flag(AdcFlag::converted);
        A::clear_flags(AdcFlag::converted);
        b.verdict("a result thrown away by its flag lets the next conversion go", there && read_walk(7, 1, 5) && A::stop());

        // Auto-off: powered down between conversions, ADRDY never up (15.3.4's note).
        const Config plain_time = usual({.sample1 = AdcSampleTime::cycles39_5});
        Config off = plain_time;
        off.auto_off = true;
        (void)set(plain_time);
        (void)A::select_channel(level_[0].channel);
        (void)span();
        const uint32_t kept_on = span();
        const bool disabled = A::disable();
        A::clear_flags(AdcFlag::ready);
        const bool enabled = disabled && A::configure(off) && A::enable() && A::enabled();
        const uint32_t waking = span();
        say("a conversion started from auto-off: ", waking, " core cycles, ", kept_on, " with the converter kept on");
        off.sample1 = longest;
        pause(conversion);
        const bool longer = set(off) && A::select_channel(level_[0].channel);
        bool right = longer;
        for (uint8_t i = 0; i < 4u; ++i) {
            right = right && near(A::read(), level_[0]);
            pause(conversion);
        }
        b.verdict("auto-off: enabled with ADRDY down, and every conversion right", enabled && waking != 0u && right && !A::flag(AdcFlag::ready));
        off.ordered_sequence = true;
        off.wait = true;
        const bool together = set(off) && set_walk(5);
        A::start();
        b.verdict("with wait mode: a sequence of five read one by one", together && read_walk(0, 5, 5) && at_rest());
        pause(conversion);
        done();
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
