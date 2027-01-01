/*
 * rng_v3_suite.hpp
 *
 * The test suite of ST's random number generator, version 3
 * (brio/st/rng_v3.hpp): one set of letters for every chip that carries it,
 * and for its model on a PC. It judges the driver against the generator's
 * description, the manual's (RM0481 chapter 36) and the registers'
 * (brio/st/regs/rng_v3.hpp), and it needs no wire.
 *
 * THE DESK is what every suite asks (test/st/suite_tools.hpp) and:
 *
 *   Chip              the chip's table of the generator (RngV3Chip)
 *   Clock             the clock type init() takes
 *   bench             a TestBench, or anything with its verdicts' verbs
 *   rng_hz            the default source's rate, in the unit in which cycles()
 *                     counts HCLK
 *   rng_tolerance     how far that source may be from it, in thousandths
 *   slow_clock(bool)  absent, or: the RNG clock below the monitor's bar, and
 *                     back on the default source
 *
 * A letter whose desk lacks what it asks for skips itself and says so. The
 * desk binds the generator's interrupt line to the suite's isr().
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <array>
#include <optional>
#include <span>

#include "st/rng_v3.hpp"
#include "util/print.hpp"

#include "rng_statistics.hpp"
#include "suite_tools.hpp"

namespace brio {

template <typename Desk>
class RngV3Suite : SuiteTools<Desk> {
    using Tools = SuiteTools<Desk>;
    using Tools::pause;
    using Tools::say;
    using Tools::us;
    using Tools::wait;

    using C = typename Desk::Chip;
    using Regs = RngV3Regs;
    using Cr = Regs::Cr;
    using Unit = RngV3<C>;

    static constexpr bool has_slow_clock = requires { Desk::slow_clock(true); };

public:
    RngV3Suite() = delete;

    static void letters() {
        auto& b = Desk::bench;
        b.letter('a', "the registers against their description, the gate, each verb's own bit", registers);
        b.letter('b', "each configuration: its registers, its first words, its rate", configurations);
        b.letter('c', "words: 625 of them, different, and random by FIPS 140-2's four tests", words);
        b.letter('d', "runs of any length, and what a stopped generator still holds", runs);
        b.letter('e', "the interrupt: four words an entry", interrupt);
        b.letter('f', "the clock error, and the way back", clock_error);
        b.letter('g', "the seed error, every noise oscillator off, and the way back", seed_error);
        b.letter('h', "CONFIGLOCK: the configuration frozen until the reset", lock);
    }

    /// The generator's vector.
    static void isr() {
        const RngEvent e = Unit::isr();
        entries_ = entries_ + 1u;
        seen_ready_ = seen_ready_ || e.data_ready;
        seen_seed_ = seen_seed_ || e.seed_error;
        seen_clock_ = seen_clock_ || e.clock_error;
        if (e.seed_error || e.clock_error) {
            Unit::interrupt(false);   // the loop's to answer
            return;
        }
        if (e.data_ready) {
            const uint32_t at = taken_ + 4u <= got_.size() ? taken_ : 0u;
            taken_ = taken_ + static_cast<uint32_t>(Unit::fill(std::span<uint32_t>(got_).subspan(at, 4)));
        }
        if (taken_ >= wanted_) {
            Unit::interrupt(false);
        }
    }

private:
    /// Table 359's longest initialization: with N = 2 and CLKDIV = 0, 1867 RNG
    /// clocks and 203 of HCLK, an RNG clock lasting at most 32 of HCLK: 59947
    /// cycles. The rest is for a slow core.
    static constexpr uint32_t patience = us(20'000);

    static inline std::array<uint32_t, RngStatistics::words> got_{};
    static inline volatile uint32_t taken_ = 0;
    static inline volatile uint32_t entries_ = 0;
    static inline volatile uint32_t wanted_ = 0;
    static inline volatile bool seen_ready_ = false;
    static inline volatile bool seen_seed_ = false;
    static inline volatile bool seen_clock_ = false;

    static bool up() {
        const bool ok = Unit::init(typename Desk::Clock{});
        Desk::bench.verdict("init() answers true, the generator enabled, words standing, no error",
                            ok && Unit::enabled() && Unit::status() == Regs::Sr::drdy.mask);
        return ok;
    }
    /// `n` words that are there, are not zero and do not repeat.
    static bool some_words(size_t n) {
        const auto out = std::span<uint32_t>(got_).first(n);
        for (uint32_t& w : out) {
            w = 0;
        }
        return Unit::fill_blocking(out) == n && Unit::last_error() == RngError::none && different(out);
    }
    static bool different(std::span<const uint32_t> w) {
        for (size_t i = 0; i < w.size(); ++i) {
            if (w[i] == 0u || (i != 0u && w[i] == w[i - 1u])) {
                return false;
            }
        }
        return true;
    }
    static bool holds(RngConfig c, uint32_t more) {
        const RngRegisters v = rng_registers(c, C::nist());
        auto& r = Unit::regs();
        return r.CR == (v.cr | more) && r.NSCR == v.nscr && r.HTCR == v.htcr && Unit::configuration() == c;
    }

    // ---- a - the registers -----------------------------------------------------------

    static void registers() {
        auto& b = Desk::bench;
        // The RNG clock started, or CONDRST never falls and configure() below
        // has nothing but false to answer: this may be the first letter after
        // a boot. And the gate found open, or its closing would show nothing.
        if (!up()) {
            return;
        }
        Unit::bus_clock(false);
        b.verdict("the clock gate closes", !Unit::bus_clock());
        Unit::bus_clock(true);
        b.verdict("and opens", Unit::bus_clock());
        Unit::reset_block();
        auto& r = Unit::regs();
        b.verdict("the reset line leaves CR, SR, NSCR and HTCR at the description's reset values",
                  r.CR == Cr::reg.reset && r.SR == Regs::Sr::reg.reset && r.NSCR == Regs::Nscr::reg.reset &&
                      r.HTCR == Regs::Htcr::reg.reset);

        Unit::interrupt(true);
        bool bits = r.CR == (Cr::reg.reset | Cr::ie) && !Unit::enabled();
        Unit::enable(true);
        bits = bits && r.CR == (Cr::reg.reset | Cr::ie | Cr::rngen) && Unit::enabled();
        Unit::enable(false);
        bits = bits && r.CR == (Cr::reg.reset | Cr::ie) && !Unit::enabled();
        Unit::enable(true);
        Unit::interrupt(false);
        bits = bits && r.CR == (Cr::reg.reset | Cr::rngen);
        Unit::enable(false);
        bits = bits && r.CR == Cr::reg.reset && !Unit::enabled();
        b.verdict("enable() and interrupt() move their own bit and no other", bits);

        const bool plain = Unit::configure(RngConfig::ais31) && holds(RngConfig::ais31, Cr::rngen);
        const bool all = Unit::configure(RngConfig::ais31, true, false, 3) &&
                         holds(RngConfig::ais31, Cr::rngen | Cr::ie | Cr::ced | Cr::clkdiv.of(3));
        const bool back = Unit::configure(RngConfig::ais31) && holds(RngConfig::ais31, Cr::rngen);
        b.verdict("configure(): the interrupt, the clock check and the divider where asked, and only there",
                  plain && all && back);

        (void)up();
        b.verdict("init() loads configuration A and runs on the default source",
                  holds(RngConfig::nist, Cr::rngen) && Unit::kernel_clock() == C::default_source);
        Unit::interrupt(true);
        Unit::release();
        const bool shut = !Unit::bus_clock();
        Unit::bus_clock(true);
        b.verdict("release() leaves it reset, its gate shut", shut && r.CR == Cr::reg.reset && r.SR == 0u);
        Unit::bus_clock(false);
    }

    // ---- b - the configurations --------------------------------------------------------

    static void configurations() {
        auto& b = Desk::bench;
        if (!up()) {
            return;
        }
        static constexpr struct { RngConfig config; const char* name; } each[] = {
            {RngConfig::nist, "configuration A"},
            {RngConfig::fast, "configuration B"},
            {RngConfig::ais31, "configuration C"},
            {RngConfig::reset, "the reset configuration"},
        };
        for (const auto& [config, name] : each) {
            const bool loaded = Unit::configure(config);
            const bool started = !Unit::ready();   // the buffers were emptied: nothing for some 26 us
            b.verdict(name, loaded && started && holds(config, Cr::rngen) && Unit::wait_ready() && some_words(16));

            // 66 sets from one that has just come: 65 periods of the generator
            // to the last, one of them taken off for the poll that saw the first.
            (void)Unit::fill(std::span<uint32_t>(got_).first(8));
            (void)Unit::wait_ready();
            const uint32_t t0 = Desk::cycles();
            const size_t n = Unit::fill_blocking(std::span<uint32_t>(got_).first(264));
            const uint32_t four = (Desk::cycles() - t0) / 64u;
            const uint32_t figure = rng_cycles_per_four(config, Desk::Clock::hz, Desk::rng_hz);
            // The source may run fast by its tolerance; one cycle for the
            // division's rest.
            const bool ok = n == 264u && four + 1u >= figure - figure * Desk::rng_tolerance / 1000u;
            b.verdict("four words no sooner than 36.5's period, the source's tolerance taken off", ok);
            say(four, " cycles of HCLK for four words, where 36.5 says ", figure);
        }
        b.verdict("init() loads the configuration it is asked for",
                  Unit::init(typename Desk::Clock{}, RngConfig::fast) && holds(RngConfig::fast, Cr::rngen));
    }

    // ---- c - the words -------------------------------------------------------------------

    static void words() {
        auto& b = Desk::bench;
        if (!up()) {
            return;
        }
        const uint32_t t0 = Desk::cycles();
        b.verdict("625 words, none zero, none equal to the one before", some_words(got_.size()));
        const uint32_t took = Desk::cycles() - t0;
        const RngStatistics s{got_};
        b.verdict("monobit: 9725 < ones < 10275", s.monobit_ok());
        b.verdict("poker: 2.16 < X < 46.17", s.poker_ok());
        b.verdict("the runs of each length, 1 to 6 and more, inside their intervals", s.runs);
        b.verdict("no run of 26 or more", s.long_run_ok());
        say("ones ", s.ones, " of 20000, longest run ", s.longest, "; ", took / got_.size(),
            " cycles of the desk's counter a word");
    }

    // ---- d - runs ------------------------------------------------------------------------

    static void runs() {
        auto& b = Desk::bench;
        if (!up()) {
            return;
        }
        // Lengths that leave a set in the middle, so that the next begins there.
        bool ok = true;
        for (const uint8_t n : {uint8_t{1}, uint8_t{2}, uint8_t{3}, uint8_t{5}, uint8_t{7}, uint8_t{4}, uint8_t{13}}) {
            ok = ok && some_words(n);
        }
        b.verdict("runs of 1, 2, 3, 5, 7, 4 and 13 words, each whole", ok);
        b.verdict("a run of none is whole at once", Unit::fill({}) == 0u && Unit::last_error() == RngError::none);
        // 35 words so far: the first of these ends a set, the second begins one.
        const auto one = Unit::read();
        const auto two = Unit::wait_ready() ? Unit::read() : std::nullopt;
        b.verdict("read() gives a word, and the next is another", one && two && *one != *two);

        (void)some_words(3);      // the set's end
        pause(patience / 100u);   // both sets made
        Unit::enable(false);
        for (uint32_t& w : got_) {
            w = 0;
        }
        // The output buffer, the set behind it (36.3.8) and one that the
        // post-processing, which goes on, may make of raw bits already sampled
        // (36.3.3), 203 cycles of HCLK later: read until nothing comes for a while.
        size_t held = 0;
        do {
            held += Unit::fill(std::span<uint32_t>(got_).subspan(held, 16u - held));
        } while (held < 16u && wait([] { return Unit::ready(); }, patience / 100u));
        b.verdict("disabled, fill() gives the sets it held, three at most, and says not_ready",
                  held >= 4u && held <= 12u && held % 4u == 0u && Unit::last_error() == RngError::not_ready &&
                      different(std::span<const uint32_t>(got_).first(held)) && got_[held] == 0u);
        say(held, " words came after the stop");
        pause(patience / 100u);
        b.verdict("and makes no more: read() has nothing",
                  !Unit::ready() && !Unit::read().has_value() && Unit::last_error() == RngError::not_ready);
        b.verdict("the bounded waits give up at their count",
                  !Unit::wait_ready(16) && Unit::fill_blocking(std::span<uint32_t>(got_).first(4), 16) == 0u);
        Unit::enable(true);
        b.verdict("enabled again, the words come", some_words(16));
    }

    // ---- e - the interrupt -----------------------------------------------------------------

    static void arm(uint32_t want) {
        entries_ = 0;
        taken_ = 0;
        wanted_ = want;
        seen_ready_ = false;
        seen_seed_ = false;
        seen_clock_ = false;
        // A letter that ended with IE set may have left the line pending: an entry
        // before IE would answer it and leave this run without its own.
        C::Interrupts::clear_pending(Unit::irq());
        C::Interrupts::enable(Unit::irq());
        Unit::interrupt(true);
    }
    static void disarm() {
        Unit::interrupt(false);
        C::Interrupts::disable(Unit::irq());
    }

    static void interrupt() {
        auto& b = Desk::bench;
        if (!up()) {
            return;
        }
        constexpr uint32_t want = 256;
        arm(want);
        const bool came = wait([] { return taken_ >= want; }, patience);
        b.verdict("256 words taken by the handler", came);
        // A set may come between the handler's last read and its store that
        // masks the source: one entry more.
        b.verdict("four an entry, and isr() says that they are ready",
                  entries_ >= want / 4u && entries_ <= want / 4u + 1u && seen_ready_);
        b.verdict("no error reported, and the words different", !seen_seed_ && !seen_clock_ &&
                                                                     different(std::span<const uint32_t>(got_).first(want)));
        const uint32_t before = entries_;
        pause(patience / 100u);
        b.verdict("with IE clear words standing raise nothing", Unit::ready() && entries_ == before);
        disarm();
        say(before, " entries");
    }

    // ---- f - the clock error -----------------------------------------------------------------

    /// The clock is looked at while a set is made, so the words standing are
    /// taken first.
    static bool slowed() {
        Desk::slow_clock(true);
        return wait([] {
            (void)Unit::read();
            return Unit::clock_error();
        }, patience);
    }

    /// The words after a clock error that is over and cleared. CEIS may rise
    /// once more by itself while the first are read, CECS at 0, and fill() then
    /// refuses until it is cleared again (docs/st/rng_v3.md): one clear more is
    /// the silicon's, a second is a fault.
    static bool words_after_clear() {
        bool came = some_words(16);
        const bool again = !came && Unit::last_error() == RngError::clock_error && !Unit::clock_error() &&
                           Unit::clock_error_flag();
        if (again) {
            Unit::clear_clock_error();
            came = some_words(16);
        }
        rose_again_ = rose_again_ || again;
        return came;
    }
    static inline bool rose_again_ = false;

    static void clock_error() {
        auto& b = Desk::bench;
        rose_again_ = false;
        if constexpr (!has_slow_clock) {
            b.skip("the clock error", "this desk cannot slow the RNG clock");
        } else {
            if (!up()) {
                return;
            }
            b.verdict("an RNG clock under the bar raises CECS, and CEIS with it", slowed() && Unit::clock_error_flag());
            (void)Unit::fill(std::span<uint32_t>(got_).first(4));   // what was left of a set
            b.verdict("fill() refuses and says clock_error",
                      Unit::fill(std::span<uint32_t>(got_).first(4)) == 0u && Unit::last_error() == RngError::clock_error);
            b.verdict("fill_blocking() does not wait for it",
                      Unit::fill_blocking(std::span<uint32_t>(got_).first(4)) == 0u &&
                          Unit::last_error() == RngError::clock_error);
            arm(4);
            const bool taken = wait([] { return seen_clock_; }, patience);
            disarm();
            b.verdict("the interrupt: isr() reports the clock error and clears CEIS",
                      taken && !seen_seed_ && !Unit::clock_error_flag());
            b.verdict("fill() refuses on CECS alone",
                      Unit::fill(std::span<uint32_t>(got_).first(4)) == 0u && Unit::last_error() == RngError::clock_error);
            Desk::slow_clock(false);
            b.verdict("the clock right again, CECS falls by itself and the words come, CEIS cleared once more at most",
                      wait([] { return !Unit::clock_error(); }, patience) && words_after_clear());

            (void)slowed();
            Desk::slow_clock(false);
            const bool latched = wait([] { return !Unit::clock_error(); }, patience) && Unit::clock_error_flag();
            (void)Unit::fill(std::span<uint32_t>(got_).first(4));
            const bool refused = Unit::fill(std::span<uint32_t>(got_).first(4)) == 0u;
            Unit::clear_seed_error();
            const bool left = Unit::clock_error_flag();
            Unit::clear_clock_error();
            // Whether the clear took is the words' to say: CEIS may be up again
            // before a read of it.
            b.verdict("CEIS stays, and fill() refuses, until clear_clock_error(), called twice at most; "
                      "clear_seed_error() leaves it",
                      latched && refused && left && words_after_clear());
            say(rose_again_ ? "CEIS rose once more after a clear" : "CEIS stayed down once cleared");

            (void)slowed();
            Desk::slow_clock(false);
            b.verdict("recover() answers it too", Unit::recover() && !Unit::clock_error_flag() && some_words(16));

            const bool blind = Unit::configure(RngConfig::nist, false, false);
            Desk::slow_clock(true);
            pause(patience / 100u);
            b.verdict("configured without the clock check, a slow clock raises nothing",
                      blind && !Unit::clock_error() && !Unit::clock_error_flag());
            Desk::slow_clock(false);
        }
    }

    // ---- g - the seed error ------------------------------------------------------------------

    /// Configuration A with every noise oscillator disabled, by the sequence of
    /// 36.7.1 and through the registers: no verb offers it. The repetition test
    /// must fail.
    static void silence() {
        auto& r = Unit::regs();
        const RngRegisters v = C::nist();
        Unit::enable(false);
        r.CR = v.cr | Cr::condrst;
        r.NSCR = 0u;
        r.HTCR = v.htcr;
        r.CR = v.cr;
        (void)wait([&r] { return (r.CR & Cr::condrst) == 0u; }, patience);
        r.CR = v.cr | Cr::rngen;
    }

    static void seed_error() {
        auto& b = Desk::bench;
        if (!up()) {
            return;
        }
        silence();
        b.verdict("no noise: SECS and SEIS",
                  wait([] { return Unit::seed_error() && Unit::seed_error_flag(); }, patience));
        Unit::clear_clock_error();
        b.verdict("clear_clock_error() leaves SEIS", Unit::seed_error_flag());
        b.verdict("fill() refuses and says seed_error",
                  Unit::fill(std::span<uint32_t>(got_).first(4)) == 0u && Unit::last_error() == RngError::seed_error);
        b.verdict("read() too, and fill_blocking() does not wait",
                  !Unit::read().has_value() && Unit::fill_blocking(std::span<uint32_t>(got_).first(4)) == 0u &&
                      Unit::last_error() == RngError::seed_error);
        // The startup tests go on failing and set SEIS again, one run of them
        // later: it is seen clear in between, the first time or the next. Whether
        // SECS falls with it the manual does not say (36.7.1, ARDIS).
        b.verdict("clear_seed_error() clears SEIS", wait([] {
                      Unit::clear_seed_error();
                      return !Unit::seed_error_flag();
                  }, patience));
        const bool stands = Unit::seed_error();
        b.verdict("and no word comes for it", Unit::fill(std::span<uint32_t>(got_).first(4)) == 0u);
        say("SEIS cleared, SECS ", stands ? "stands" : "has fallen");
        b.verdict("recover() answers false while there is no noise", !Unit::recover(2'000));
        (void)wait([] { return Unit::seed_error_flag(); }, patience);
        arm(4);
        const bool taken = wait([] { return seen_seed_; }, patience);
        disarm();
        b.verdict("the interrupt: isr() reports the seed error", taken && !seen_clock_);
        b.verdict("the configuration loaded again and recover(), the words come",
                  Unit::configure(RngConfig::nist) && Unit::recover() && !Unit::seed_error_flag() && some_words(16));
        silence();
        (void)wait([] { return Unit::seed_error_flag(); }, patience);
        b.verdict("init() alone brings it back too", Unit::init(typename Desk::Clock{}) && some_words(16));
        b.verdict("recover() on a generator that is well, in the middle of a set, does no harm",
                  some_words(2) && Unit::recover() && holds(RngConfig::nist, Cr::rngen) && some_words(16));
    }

    // ---- h - the lock ------------------------------------------------------------------------

    static void lock() {
        auto& b = Desk::bench;
        if (!up()) {
            return;
        }
        b.verdict("not locked until lock()", !Unit::locked());
        Unit::lock();
        const bool set = Unit::locked();
        b.verdict("locked, configure() is refused and every register kept",
                  set && !Unit::configure(RngConfig::fast) && holds(RngConfig::nist, Cr::rngen | Cr::configlock));
        b.verdict("the words go on, recover() too", some_words(16) && Unit::recover() && some_words(16) && Unit::locked());
        b.verdict("init() alone opens it: its reset clears the lock",
                  Unit::init(typename Desk::Clock{}) && !Unit::locked() && some_words(4));
        Unit::lock();
        Unit::release();
        b.verdict("release() and init() open it", Unit::init(typename Desk::Clock{}) && !Unit::locked() && some_words(4));
    }
};

} // namespace brio
