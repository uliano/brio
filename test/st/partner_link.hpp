/*
 * partner_link.hpp
 *
 * A letter's way to the harness's partner (docs/boards/harness.md): a line
 * out on the console the desk already has, and the partner's answer back on
 * the same console. Between the two stands either the PC, whose `brio run`
 * passes the lines on, or a serial line from the harness itself.
 *
 *     using Link = PartnerLink<Desk>;
 *     if (!Link::there(bench)) {
 *         return;                                     // skipped, or failed: judged already
 *     }
 *     if (!Link::ask("i2c-target address=", address, " take=3")) {
 *         say(Link::answer());                        // "@no ...", or nothing in time
 *     }
 *     ...                                             // the transfer to judge
 *     (void)Link::ask("report role=i2c-ear");
 *     const bool right = Link::text("story") == "S,b4+,P";
 *     (void)Link::ask("release");
 *
 * The lines are test/partner/command.hpp's. ask() writes the '@' and the
 * ends of the line, and what it is given as print() would.
 *
 * A LETTER SKIPS WITHOUT A PARTNER, AND ONLY THEN. there() asks once for a
 * sign of life and waits a second at most. Silence is a board that has no
 * partner: the letter skips. An `@no` is a harness that should have worked and
 * does not, as when the PC cannot open the partner's port: a failed verdict,
 * the answer printed, or a run without a partner would pass for a good one. A
 * console that cannot be read from, a PC's SimConsole, is silent.
 *
 * THE CONSOLE IS ALSO THE BENCH'S MENU, whose keys are letters. So an answer
 * must not come after ask() has gone: its characters would start letters.
 * The wait here, a second, is longer than the PC's own for the partner, and
 * the PC says `@no` in the partner's place when that is over.
 *
 * Main context, from a letter; it waits by looking at the desk's counter.
 */

#pragma once

#include <stdint.h>

#include <optional>
#include <string_view>

#include "util/print.hpp"

#include "../partner/command.hpp"

namespace brio {

/// It asks of the desk what SuiteTools does, and for a partner a console with
/// read_byte(b), which never waits.
template <typename Desk>
struct PartnerLink {
    PartnerLink() = delete;
    using Console = typename Desk::Console;

    /// Whether the partner is there; when it is not, `bench` has the skip or
    /// the failed verdict and the letter has only to return.
    template <typename Bench>
    static bool there(Bench& bench) {
        if (ask("ping")) {
            return true;
        }
        if (answer().empty()) {
            bench.skip("no partner answers: this letter is the harness's");
        } else {
            // Not in the first column, where it would be a line for the partner.
            print(Console{}, "    ", answer(), crlf);
            bench.verdict("the harness's partner answers its ping", false);
        }
        return false;
    }

    /// Whether the answer was `@ok`. Nothing else is done with the console
    /// meanwhile, and a key pressed before is lost.
    template <typename... A>
    static bool ask(const A&... pieces) {
        keeper_ = {};
        command_ = {};
        if constexpr (requires(uint8_t& b) { Console::read_byte(b); }) {
            uint8_t b = 0;
            while (Console::read_byte(b)) {}
            print(Console{}, crlf, "@", pieces..., crlf);
            const uint32_t begun = Desk::cycles();
            while (Desk::cycles() - begun < patience) {
                if (!Console::read_byte(b)) {
                    Desk::idle();
                    continue;
                }
                if (keeper_.feed(b) != partner::LineKeeper::Took::line) {
                    continue;
                }
                if (!partner::parse(keeper_.line(), command_) && (command_.verb == "ok" || command_.verb == "no")) {
                    return command_.verb == "ok";
                }
                command_ = {};                         // an echo, or no answer at all
            }
        }
        keeper_ = {};
        return false;
    }

    // ---- the last answer, until the next ask() -----------------------------------

    /// The line whole; empty when none came in time.
    static std::string_view answer() { return keeper_.line(); }
    /// A field's text, empty when the answer has none of this name.
    static std::string_view text(std::string_view name) { return command_.find(name).value_or(std::string_view{}); }
    static std::optional<uint64_t> number(std::string_view name) { return partner::number_of(text(name)); }

private:
    static_assert(Desk::Clock::hz <= 4'000'000'000u, "the counter comes round within the wait");
    static constexpr uint32_t patience = Desk::Clock::hz;

    static inline partner::LineKeeper keeper_{};
    static inline partner::Command command_{};
};

} // namespace brio
