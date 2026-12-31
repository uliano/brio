/*
 * rng_v1_suite.hpp
 *
 * The test suite of ST's random number generator, version 1
 * (brio/st/rng_v1.hpp): one set of letters for every chip that carries it,
 * and for its model on a PC. It judges the driver against the generator's
 * description, the manual's (RM0440 chapter 26, RM0090 chapter 24) and the
 * registers' (brio/st/regs/rng_v1.hpp), and it needs no wire.
 *
 * THE DESK is what every suite asks (test/st/suite_tools.hpp) and:
 *
 *   Chip                the chip's table of the generator (RngV1Chip)
 *   Clock               the clock type init() takes
 *   bench               a TestBench, or anything with its verdicts' verbs
 *   slow_clock(bool)    absent, or: the RNG clock below the monitor's bar, and
 *                       back at its rate
 *   bad_noise(bool)     absent, or: the noise source failing its test, and good
 *                       again. No chip offers it to software.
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

#include "st/rng_v1.hpp"
#include "util/print.hpp"

#include "rng_statistics.hpp"
#include "suite_tools.hpp"

namespace brio {

template <typename Desk>
class RngV1Suite : SuiteTools<Desk> {
    using Tools = SuiteTools<Desk>;
    using Tools::pause;
    using Tools::say;
    using Tools::us;
    using Tools::wait;

    using C = typename Desk::Chip;
    using Regs = RngV1Regs;
    using Unit = RngV1<C>;

    static constexpr bool has_slow_clock = requires { Desk::slow_clock(true); };
    static constexpr bool has_bad_noise = requires { Desk::bad_noise(true); };
    /// How many words a disabled generator may still give: the output buffer,
    /// the set behind it (26.3.8) and one that the post-processing, which goes
    /// on, makes of raw bits already sampled (26.3.3); or the one in RNG_DR.
    static constexpr uint8_t held_most = C::conditions ? 12 : 1;
    /// A pause in which any such set comes: 213 cycles of HCLK (26.3.3).
    static constexpr uint32_t a_while = us(200);
    /// The table's word that the words do not pass for random bits: the two of
    /// FIPS 140-2's tests that say so are printed and judge nothing.
    static constexpr bool random_words = [] {
        if constexpr (requires { C::random_words; }) {
            return C::random_words;
        } else {
            return true;
        }
    }();

public:
    RngV1Suite() = delete;

    static void letters() {
        auto& b = Desk::bench;
        b.letter('a', "the registers against their description, the gate, each verb's own bit", registers);
        b.letter('b', random_words ? "words: 625 of them, different, and random by FIPS 140-2's four tests"
                                   : "words: 625 of them, different, balanced and with no long run", words);
        b.letter('c', "disabled and released: what it holds, and nothing more", stopped);
        b.letter('d', "the interrupt", interrupt);
        b.letter('e', "recover() on a generator that is well", recovery);
        b.letter('f', "the clock error, and the way back", clock_error);
        b.letter('g', "the seed error, and the way back", seed_error);
    }

    /// The generator's vector.
    static void isr() {
        const auto e = Unit::isr();
        entries_ = entries_ + 1u;
        seen_ready_ = seen_ready_ || e.ready;
        seen_seed_ = seen_seed_ || e.seed_error;
        seen_clock_ = seen_clock_ || e.clock_error;
        if (e.seed_error || e.clock_error) {
            Unit::interrupt(false);   // the loop's to answer
            return;
        }
        if (e.ready) {
            if (const auto v = Unit::read()) {
                if (taken_ < got_.size()) {
                    got_[taken_] = *v;
                }
                taken_ = taken_ + 1u;
            } else if (Unit::last_error() == RngError::repeated) {
                repeats_ = repeats_ + 1u;
            }
        }
        if (taken_ >= wanted_) {
            Unit::interrupt(false);
        }
    }

private:
    /// Far more than a word takes at any rate a table allows: 192 RNG clocks
    /// and 213 of HCLK for the first of a set (26.5), an RNG clock lasting at
    /// most 32 of HCLK, is 6357 cycles of HCLK. The rest is for a slow core.
    static constexpr uint32_t patience = us(20'000);

    static inline std::array<uint32_t, RngStatistics::words> got_{};
    static inline volatile uint32_t taken_ = 0;
    static inline volatile uint32_t entries_ = 0;
    static inline volatile uint32_t repeats_ = 0;   // words read() refused to hand to the handler
    static inline volatile uint32_t wanted_ = 0;
    static inline volatile bool seen_ready_ = false;
    static inline volatile bool seen_seed_ = false;
    static inline volatile bool seen_clock_ = false;

    static bool up() {
        const bool ok = Unit::init(typename Desk::Clock{});
        Desk::bench.verdict("init() answers true, the generator enabled and no error standing or latched",
                            ok && Unit::enabled() && (Unit::regs().SR & ~Regs::Sr::drdy.mask) == 0u);
        return ok;
    }
    static bool some_words(uint8_t n) {
        uint32_t last = 0;
        for (uint8_t i = 0; i < n; ++i) {
            const auto v = Unit::read_blocking();
            if (!v || *v == last) {
                return false;
            }
            last = *v;
        }
        return true;
    }
    /// Read until the generator has given nothing for a while: how many words
    /// it had, the count stopping one past the most it may have.
    static uint8_t drain() {
        uint8_t n = 0;
        while (n <= held_most && wait([] { return Unit::ready(); }, a_while)) {
            (void)Unit::value();
            ++n;
        }
        return n;
    }

    // ---- a - the registers -----------------------------------------------------------

    static void registers() {
        auto& b = Desk::bench;
        Unit::clock(false);
        b.verdict("the clock gate closes", !Unit::clock());
        Unit::clock(true);
        b.verdict("and opens", Unit::clock());
        auto& r = Unit::regs();
        if constexpr (Unit::has_reset_line) {
            Unit::reset_block();
            b.verdict("the reset line leaves both registers at the description's reset value",
                      r.CR == Regs::Cr::reg.reset && r.SR == Regs::Sr::reg.reset);
        } else {
            // What a power-up or a letter before this one left goes by hand; a
            // word that stood may stand on.
            Unit::release();
            Unit::clock(true);
            b.verdict("with no reset line, release() leaves CR at its reset value and no error in SR",
                      r.CR == Regs::Cr::reg.reset && (r.SR & ~Regs::Sr::drdy.mask) == Regs::Sr::reg.reset);
        }

        Unit::interrupt(true);
        bool bits = r.CR == Regs::Cr::ie.mask && Unit::interrupt() && !Unit::enabled();
        Unit::enable(true);
        bits = bits && r.CR == (Regs::Cr::ie | Regs::Cr::rngen) && Unit::enabled();
        Unit::interrupt(false);
        bits = bits && r.CR == Regs::Cr::rngen.mask && !Unit::interrupt();
        Unit::enable(false);
        bits = bits && r.CR == 0u && !Unit::enabled();
        b.verdict("enable() and interrupt() move their own bit and no other", bits);

        if constexpr (Unit::has_reset_line) {
            Unit::enable(true);
            Unit::reset_block();
            b.verdict("reset_block() disables it", !Unit::enabled());
        }
    }

    // ---- b - the words ---------------------------------------------------------------

    static void words() {
        auto& b = Desk::bench;
        if (!up()) {
            return;
        }
        size_t n = 0;
        bool repeats = false;
        const uint32_t t0 = Desk::cycles();
        for (; n < got_.size(); ++n) {
            const auto v = Unit::read_blocking();
            if (!v) {
                break;
            }
            got_[n] = *v;
            repeats = repeats || (n != 0u && got_[n] == got_[n - 1u]);
        }
        const uint32_t took = Desk::cycles() - t0;
        b.verdict("625 words come", n == got_.size());
        b.verdict("none equal to the one before, none zero", !repeats && no_zero());
        const RngStatistics s{got_};
        b.verdict("monobit: 9725 < ones < 10275", s.monobit_ok());
        if constexpr (random_words) {
            b.verdict("poker: 2.16 < X < 46.17", s.poker_ok());
            b.verdict("the runs of each length, 1 to 6 and more, inside their intervals", s.runs);
        } else {
            say("not judged, the table says why: poker, X = ", s.poker / 5000, " where 2.16 to 46.17 passes; the runs ",
                s.runs ? "inside" : "outside", " their intervals");
        }
        b.verdict("no run of 26 or more", s.long_run_ok());
        say("ones ", s.ones, " of 20000, longest run ", s.longest, "; ", took / got_.size(),
            " cycles of the desk's counter a word");
    }
    static bool no_zero() {
        for (const uint32_t v : got_) {
            if (v == 0u) {
                return false;
            }
        }
        return true;
    }

    // ---- c - stopped -------------------------------------------------------------------

    static void stopped() {
        auto& b = Desk::bench;
        if (!up()) {
            return;
        }
        pause(patience / 100u);   // both sets made
        Unit::enable(false);
        const uint8_t held = drain();
        b.verdict("disabled, it still hands out the words it had, a word or three sets at most, and falls silent",
                  held >= 1u && held <= held_most);
        pause(a_while);
        const bool silent = !Unit::ready();
        b.verdict("and makes no new one: read() answers not_ready",
                  silent && !Unit::read().has_value() && Unit::last_error() == RngError::not_ready);
        b.verdict("read_blocking() gives up at its count",
                  !Unit::read_blocking(16).has_value() && Unit::last_error() == RngError::not_ready);
        b.verdict("discard_first() too", !Unit::discard_first(16));
        Unit::enable(true);
        b.verdict("enabled again, the words come", Unit::discard_first() && some_words(8));
        say(held, held == 1u ? " word came after the stop" : " words came after the stop");

        Unit::interrupt(true);
        Unit::release();
        const bool shut = !Unit::clock();
        Unit::clock(true);
        b.verdict("release() leaves it disabled, masked and its gate shut", shut && Unit::regs().CR == 0u);
        Unit::clock(false);
    }

    // ---- d - the interrupt ---------------------------------------------------------------

    static void arm(uint32_t want) {
        entries_ = 0;
        repeats_ = 0;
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
        constexpr uint32_t want = 64;
        arm(want);
        const bool came = wait([] { return taken_ >= want; }, patience);
        b.verdict("64 words taken by the handler", came);
        // The next word may come between the handler's last read and its store
        // that masks the source: one entry more. One that repeats the word
        // before it is an entry too, and read() keeps it back.
        b.verdict("a word an entry, and isr() says that one is ready",
                  entries_ >= want && entries_ <= want + repeats_ + 1u && seen_ready_);
        b.verdict("and reports no error", !seen_seed_ && !seen_clock_);
        bool different = true;
        for (uint32_t i = 1; i < want; ++i) {
            different = different && got_[i] != got_[i - 1u];
        }
        b.verdict("each different from the one before", different);
        const uint32_t before = entries_;
        pause(patience / 100u);
        b.verdict("with IE clear a word standing raises nothing", Unit::ready() && entries_ == before);
        disarm();
        say(entries_, " entries, ", repeats_, " of them for a word that repeated the one before");
    }

    // ---- e - the recovery ------------------------------------------------------------------

    static void recovery() {
        auto& b = Desk::bench;
        if (!up()) {
            return;
        }
        b.verdict("the chapter's sequence does no harm: recover() answers true", Unit::recover());
        b.verdict("and the words go on", some_words(16));
        b.verdict("enabled, and no error latched", Unit::enabled() && !Unit::seed_error_flag() && !Unit::clock_error_flag());
    }

    // ---- f - the clock error -----------------------------------------------------------------

    static void clock_error() {
        auto& b = Desk::bench;
        if constexpr (!has_slow_clock) {
            b.skip("the clock error", "this desk cannot slow the RNG clock");
        } else {
            if (!up()) {
                return;
            }
            Desk::slow_clock(true);
            // The monitor looks while the generator works: the words standing are
            // taken for as long as it has not spoken.
            const bool rose = wait([] {
                (void)Unit::read();
                return Unit::clock_error();
            }, patience);
            b.verdict("an RNG clock under the bar raises CECS, and CEIS with it", rose && Unit::clock_error_flag());
            b.verdict("read() refuses and says clock_error",
                      !Unit::read().has_value() && Unit::last_error() == RngError::clock_error);
            b.verdict("read_blocking() does not wait for it, discard_first() neither",
                      !Unit::read_blocking().has_value() && !Unit::discard_first());
            arm(1);
            const bool taken = wait([] { return seen_clock_; }, patience);
            disarm();
            b.verdict("the interrupt: isr() reports the clock error and clears CEIS",
                      taken && !seen_seed_ && !Unit::clock_error_flag());
            Desk::slow_clock(false);
            const bool fell = wait([] { return !Unit::clock_error(); }, patience);
            b.verdict("the clock right again, CECS falls by itself and the words come", fell && some_words(16));

            Desk::slow_clock(true);
            (void)wait([] {
                (void)Unit::read();
                return Unit::clock_error();
            }, patience);
            Desk::slow_clock(false);
            const bool latched = wait([] { return !Unit::clock_error(); }, patience) && Unit::clock_error_flag();
            b.verdict("a clock error that has passed holds no word back, CEIS latched or not", some_words(8));
            Unit::clear_seed_error();
            const bool left = Unit::clock_error_flag();
            Unit::clear_clock_error();
            b.verdict("CEIS stays until clear_clock_error(), and clear_seed_error() leaves it",
                      latched && left && !Unit::clock_error_flag());
        }
    }

    // ---- g - the seed error ------------------------------------------------------------------

    /// recover() until it answers true: SECS is the state of the last sequence.
    static bool recovered() {
        return wait([] { return Unit::recover(); }, patience);
    }

    static void seed_error() {
        auto& b = Desk::bench;
        if constexpr (!has_bad_noise) {
            b.skip("the seed error", "no software can make this generator's noise fail");
        } else {
            if (!up()) {
                return;
            }
            pause(patience / 100u);   // words standing, which the error condemns
            Desk::bad_noise(true);
            b.verdict("a faulty sequence raises SECS and SEIS",
                      wait([] { return Unit::seed_error() && Unit::seed_error_flag(); }, patience));
            b.verdict("read() refuses and says seed_error",
                      !Unit::read().has_value() && Unit::last_error() == RngError::seed_error);
            b.verdict("recover() answers false while the noise is bad", !Unit::recover());
            Desk::bad_noise(false);
            b.verdict("the noise good again, read() still refuses: the words standing are not to be used",
                      !Unit::read().has_value() && Unit::last_error() == RngError::seed_error);
            Unit::clear_clock_error();
            b.verdict("clear_clock_error() leaves SEIS", Unit::seed_error_flag());
            b.verdict("recover() brings it back, once a good sequence has come", recovered() && some_words(16));

            Desk::bad_noise(true);
            arm(1);
            const bool taken = wait([] { return seen_seed_; }, patience);
            disarm();
            b.verdict("the interrupt: isr() reports the seed error", taken && !seen_clock_);
            Desk::bad_noise(false);
            b.verdict("and recover() answers it", recovered() && some_words(16));

            Desk::bad_noise(true);
            (void)wait([] { return Unit::seed_error_flag(); }, patience);
            Desk::bad_noise(false);
            b.verdict("init() clears what an earlier use left latched",
                      Unit::init(typename Desk::Clock{}) && !Unit::seed_error_flag());
        }
    }
};

} // namespace brio
