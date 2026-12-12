/*
 * testbench.hpp
 *
 * TestBench: the one implementation of the bench suite grammar. A bench
 * suite, a `test_<target>_<subject>` app, is a menu of letters over a
 * serial console: each letter is one test, run by sending its key, and
 * the all-key ('z' by default) runs every letter registered for it in a
 * row. TestBench keeps the letter table, prints the menu, runs a letter
 * with its tally cleared, prints each verdict and the closing totals.
 * The smallest use, as the suites spell it:
 *
 *     brio::TestBench<Serial> bench;          // 'z' = the all-key; sized
 *                                             // by the build's selection
 *     ...
 *     bench.letter('a', "the block and its registers", ta_block);
 *     bench.letter('v', "verify the survivors", tv_verify, false);  // not in z
 *     ...
 *     bench.menu();
 *     bench.prompt();
 *     for (;;) {
 *         uint8_t c;
 *         if (!Serial::read_byte(c)) continue;
 *         if (c == '\r' || c == '\n') continue;
 *         print(serial, static_cast<char>(c), crlf);
 *         (void)bench.handle(static_cast<char>(c));   // tallies printed
 *         bench.prompt();
 *     }
 *
 * and inside a test, `bench.verdict("what must be true", expression)`,
 * or `bench.skip("why this check cannot run here")` where the board or
 * the desk does not give what the check needs.
 *
 * Who calls what. A bench is one object driven from one context, the
 * suite's main loop: letter() at startup, then handle(), which runs the
 * test function in the caller's context, to its end, before it returns.
 * Nothing here is guarded, so a verdict from an interrupt handler races
 * the tally. Every line is written with util/print.hpp, which waits
 * until the sink has taken every byte (print.hpp, "Delivery policy"); a
 * test that measures time should take its readings before it prints.
 * The sink is any ByteSink and nothing here knows a target, which is
 * what lets the host suite drive it with a capture sink.
 *
 * Through a writer. The sink may instead be a LineWriter
 * (util/line_writer.hpp), the one writer of the console's transport: a
 * sink like a transport, which formats each print into the caller's line
 * and writes the line whole when it ends, so every print here stays as
 * written. The bench's context must be one the writer lets wait (main
 * context, or the object its `wait_from` option names); then each line
 * leaves as the suite prints it, waiting for the ring as print() waits.
 * The prompt ends with flush_line, so that it leaves before its line
 * ends, and the two tallies carry the writer's count of refused lines:
 * when it lost lines during the letter or the run, the tally reads
 *
 *     -> N pass, M fail, L lost
 *
 * and bin/brio's judge, under --strict, fails a run that lost a line.
 *
 * The ritual around the letters - a letter table, a verdict printer, a
 * pair of counters, the per-letter tally and the closing total - is not
 * decoration: `bin/brio` reads it. Its judge matches
 *
 *     N pass, M fail
 *
 * and waits for the "ALL:" marker followed by the "> " prompt. A
 * machine-read grammar copied into every suite is one chance to drift
 * per copy, so the grammar lives here and nowhere else:
 *
 *     -- [<key>] <title>               (one letter starts)
 *       PASS  <name>                   (verdict, two spaces of indent)
 *       FAIL  <name>
 *       SKIP  <reason>                 (a check that did not run)
 *       FIGURES  <what>                (a letter that judges nothing)
 *       -> N pass, M fail              (that letter's tally, blank line)
 *     ALL: N pass, M fail              (the all-key's total)
 *     >                                (the prompt bin/brio waits for)
 *
 * A skip is neither a pass nor a fail: a check the letter could not run
 * (a jumper on this board not fitted, a part without the feature, a
 * premise the desk does not give) says so with skip() instead of
 * claiming a pass it did not earn - never a missing peer, which fails
 * ("The peer proved first", below). Skips are counted apart, and a tally whose letter or run skipped
 * any carries the count last:
 *
 *       -> N pass, M fail, K skipped
 *     ALL: N pass, M fail, K skipped
 *
 * while a tally with none reads exactly as above. The judge reads N and
 * M as before, fails nothing for K, and reports it.
 *
 * A letter that judges nothing. A letter whose tally counts no pass, no
 * fail and no skip passes whatever the board did - a print where a
 * verdict belongs - so the judge fails it, unless the letter said first
 * that it prints figures and judges nothing (a diagnostic, a table read
 * by a person, a bracket a host times), with figures_only(what):
 *
 *       FIGURES  <what>
 *
 * The rule lives in the judge (cli/bench/console.py), not here: it costs
 * no image a byte, and a suite pays for the line only in the letters that
 * print it. `brio check` refuses the line's form in a string of any source
 * but this header, as it refuses the banner's.
 *
 * A suite prints its own measurements between verdicts with plain
 * print(): the bench is about the scaffolding, not about what a test has
 * to say. Its lines are text to the judge, whatever they look like - a
 * benchmark's own "-- 100 kHz" heading among them: only the bracketed key
 * after "-- " opens a letter, a form no suite prints of its own (`brio
 * check` refuses the two characters "-- [" in a string of any source but
 * this header), and only a tally line closes one.
 *
 * Typed verdicts. A verdict that judges a number against a bound says
 * the number and the bound on its own line, on PASS and on FAIL alike,
 * so that a red run says what it measured and a green one by how much:
 *
 *       PASS  <name> = <value> <unit>, bound [<lo>, <hi>]     within()
 *       FAIL  <name> = <value> <unit>, bound >= <lo>          at_least()
 *       PASS  <name> = <value> <unit>, bound <= <hi>          at_most()
 *       PASS  <name> = <value> <unit>, bound == <expected>    equals()
 *
 * The value and each bound print in decimal as given, each in its own
 * type, a minus sign where that type is signed and the number negative,
 * and the comparison is exact across widths and signedness (C++20's
 * std::cmp_less and kin): an 8-bit value against a bound of 256, an
 * unsigned value against a negative bound, a signed value against an
 * unsigned one - each judged as the two integers compare, never after a
 * conversion of one to the other's type. The unit is a short word with
 * no comma ("us", "cycles", "ppm", "bytes"), and an empty unit leaves the
 * value alone before the comma. The judge reads the line from its end -
 * the bound, then the value after the name's last " = " - so a name may
 * hold any text but a line break. The typed verbs take integers only: a
 * float would pull the soft-float formatter into the images of the
 * 8-bit cores and of the cores without an FPU, so a quantity with a
 * fraction is judged in a smaller unit (ppm, not per cent; ns, not us),
 * and a float, a bool or a character argument is refused at compile
 * time. The bool verdict() stays for what is truly boolean: a flag, a
 * refusal, a sequence that happened or did not.
 *
 * What a letter owes. A letter may declare, with owes(n), how many
 * verdicts it gives from that point on when it runs whole. When the
 * letter ends with fewer - an early return, a forgotten branch - the
 * shortfall counts as that many failures, on one line in the typed
 * grammar:
 *
 *       FAIL  verdicts the letter gave = 3, bound >= 5
 *
 * A skip() stands for the one verdict it did not run, and nothing more.
 * A letter that cannot run the rest of its checks says so with
 * skip_rest(reason), which counts every verdict still owed as skipped,
 * on its SKIP line:
 *
 *       SKIP  the self-link's jumper is not fitted (3 verdicts)
 *
 * so a skip excuses exactly the verdicts it names, and a later shortfall
 * still fails. The one rule: what a letter gave is counted from its owes()
 * on, in a sixteen-bit count of its own - every verdict and every verdict
 * a skip names - which nothing but the letter's end and a later owes()
 * touches: reset_tally() clears the tally and not this count,
 * resume_letter() restores the tally and not this count (so a resumed
 * half that declares, before or after the resume, is compared with what
 * it alone gave), and the tally's own skip figure saturating at 255 never
 * shortens it. A letter that declares nothing is not checked.
 *
 * The breadcrumb. While a letter runs, its key and the count of verdicts
 * it has given so far sit in a four-byte record a reset keeps
 * (`letter_crumb`, placed in the NOLOAD .noinit as each platform's panic
 * record is, so the startup code neither loads nor zeroes it); the
 * letter's end clears it. A board that hung inside a letter, faulted or
 * panicked keeps the record, and after the reset that brings it back - a
 * debugger's, a watchdog's, a reflash of the same image through a
 * programmer that keeps the target's RAM (docs/probes/README.md says
 * which do) - the first letter run prints, before its own title,
 *
 *     !! HUNG  letter <key> after <N> verdicts
 *
 * - the record of the boot before this one, naming the letter and how
 * far it got (the verdict lines already on the wire said how far, but
 * not that nothing followed); N saturates at 255. A record whose magic
 * half does not check (a cold power-on, RAM a programmer overwrote) is
 * no record; such RAM matches one of the two sixteen-bit magics once in
 * 32768 boots.
 *
 * A letter that ends the boot on purpose says so first, in one of two
 * words. One whose end is final - a stop the desk resets, a halt for a
 * probe, a reset after which the desk sends the next letter - calls
 * deliberate_end(how), which prints
 *
 *     !! DELIBERATE  letter <key>: <how>
 *
 * One whose next boot resumes it - a leg: a software reset, a watchdog's,
 * a power-down whose wake is a boot - calls deliberate_leg(how), which
 * prints
 *
 *     !! DELIBERATE  letter <key>, resumed at the next boot: <how>
 *
 * Both mark the record deliberate: the next boot reports nothing, and
 * the judge knows the missing tally was meant - for good after an end,
 * and after a leg until the boot that follows, whose resumed half must
 * close the letter: a leg the next boot did not resume fails the run
 * (cli/bench/console.py). A letter that goes on after the boot calls
 * resume_letter(key, pass, fail, skipped) before its resumed half, which
 * re-arms the record for that letter with the restored count whatever
 * the reset left of the RAM - so a resumed half that hangs is reported
 * too. end_letter() closes the letter as handle() does.
 *
 * A leg resumes only after the reset it asked for. A suite's own banked
 * leg survives what the letter record survives - a reset that keeps the
 * RAM, and a reflash through a programmer that keeps it - so a token
 * alone would let a reflashed image resume a leg by itself. Each leg
 * therefore declares its reset with deliberate_leg() as the last act
 * before triggering it, and a flash ends every declared leg: each
 * OpenOCD session that programs an image and the gdb session of a Black
 * Magic Probe clear a deliberate record after programming and before
 * the reset that starts the image, and keep a running one
 * (cmake/end_legs.tcl). A leg whose reset keeps the RAM then resumes
 * when resumes(key) says the last boot ended with that letter's
 * declaration, and its resumed half's verdicts on the reset cause can
 * fail. A leg whose reset loses the RAM (a Standby, a power-down) banks
 * in storage that reset keeps and resumes on that token and on the wake
 * its part's manual documents, cited at the gate; a verdict the gate
 * makes unable to fail is not given, and the judge's rule on a leg no
 * boot resumed - the run fails - is that check. A token neither admits
 * is dropped: after a hang the record was left running, and the first
 * letter run reports it; after a reset that came by another way the
 * letter never gets its resumed half, and the judge fails the run on
 * the leg's declaration. Two flash paths cannot end a leg - avrdude,
 * which reads nothing before the reset that closes its session, and the
 * ST-LINK's drive, which reads nothing at all (docs/probes/README.md):
 * on the AVR a leg resumes only on the reset cause it asked for, which
 * the UPDI reset never raises, and a leg of a board flashed through the
 * drive survives that flash, a declared gap.
 *
 * The record costs a saturating increment per verdict, three stores when
 * a letter starts and one when it ends. The bench offers no watchdog
 * per letter: no util/ verb starts and kicks a watchdog on every family
 * yet (the watchdogs are each target's own, under different contracts),
 * so a hang that nothing resets is reported only when something does.
 *
 * Seven suites of the AVR stratum print their letters in a grammar of
 * their own and keep no TestBench (test_avr_platform, test_avr_nvm,
 * test_avr_nvheap, test_avr_tcd, test_avr_rtc, test_avr_clock,
 * test_avr_pin): their letters open with no bracketed key, so the judge
 * sees no letter boundary in them - a letter that resets, stops or hangs
 * there is judged by the tallies alone, never as an open letter - and they
 * leave no letter record. A declared gap: moving them onto TestBench
 * rewrites their letters and the reset legs of three of them (platform,
 * nvm and nvheap carry a tally across their resets in a token of their
 * own), a lineage of its own rather than a change to this header; those
 * three resume a leg only on the reset cause it asked for, which the
 * programmer's UPDI reset never is.
 *
 * Counters. The pass, fail and skip counts are reset at the start of
 * each letter, so a test never inherits the previous one's tally; the
 * all-key accumulates the letters' totals separately. A test that spans
 * a reset (the reset suites bank their tally in storage the reset keeps
 * and resume) hands it back with resume_letter() and drives end_letter()
 * by hand - which is why both are public.
 *
 * A second set. A suite whose letters fall into two classes that must
 * never run under one key - the single-board letters, runnable with the
 * far board dark, and the two-board letters, which need a peer (a second
 * board wired to this one) and fail loudly without one - names a second
 * all-key as a template argument (TwoKeyTestBench<Serial, 'y'>) and
 * registers that class with second_letter(). The first all-key never
 * runs them, the second runs them alone in registration order and closes
 * with an ALL: line of its own, each is also run by name. An image whose
 * bench names no second key compiles none of it: the set's mask is an
 * empty member and every branch that reads it is `if constexpr`. The
 * mask is one bit per registered letter, as wide as the table needs: 32
 * bits up to 32 letters, 64 up to 64 (the keys a group can gate -
 * 'a'..'z', '0'..'9' and 'A'..'Z' - are 62). The set costs code - its
 * run, its menu line, the proof below - so a split part's image that
 * carries none of its letters, or a single letter alone, names no second
 * key: the suite spells its key `second_key_for(<the set's keys>,
 * '<key>')`. On a bench with no second key, second_letter() holds a letter
 * the image carries by name alone - never under the first all-key - and
 * peer_proof() does nothing: such a letter, run by its name, opens with
 * its own check of the peer through peer(), which fails it in words
 * when no peer answers (below).
 *
 * The peer proved first. Whatever answers on a link wire is not yet the
 * peer: a far board running its console echoes what it is sent, a
 * loopback returns it, a floating or pulled-up line reads a constant, an
 * unpowered board reads nothing - and a letter that judges an echo or a
 * constant can pass with no peer at all. So the suite names, with
 * peer_proof(answers, wire), one function that asks the far end for
 * something only the peer produces - a command frame the peer answers
 * with its acknowledgement, its identity, a pattern only it sends - and
 * a phrase naming the wire, and every letter of the second set runs the
 * proof after its title and before its body. The proof is a
 * precondition, not a check of its own: an answer prints one line no
 * tally counts, and silence is the letter's one failing verdict:
 *
 *       the peer answered on <wire>
 *       FAIL  no peer answered on <wire>
 *
 * so a two-board letter whose body judges nothing is still caught by the
 * judge's rule on a letter that judges nothing, and no tally moves by
 * the proof. After a failure the letter's body does not run, whatever it
 * owes(); and within one run of the second all-key, once the far end has
 * been silent, every later letter of the run fails at once on the same
 * line, "(silent earlier in this run)" after the wire, without asking
 * again - a dark board costs the run one proof, not one per letter. A
 * by-name run of a letter asks again. A second-set letter run while no
 * proof is named fails the same way, naming no wire. The proof function
 * prints no verdict of its own and leaves the wire as a letter expects
 * to find it. peer(answers, wire) runs the same proof inside a letter,
 * with the same two lines: it is what every two-board letter's own check
 * of its peer goes through, wherever the letter runs - by name, under the
 * second key, in a split part's image of one letter - so that a letter
 * that needs a peer and has none fails, in those words, and never skips.
 *
 * A closing letter. A letter of this board alone that judges what the
 * other letters left behind (objects idle, timers stopped, pads given
 * back) is registered last with closing_letter(): it runs at the end of
 * the first all-key and of the second, and needs no proof. Run on a fresh
 * boot it can catch only what the boot itself left; after the second
 * all-key it judges what the two-board letters left.
 *
 * The keys an image answers. The menu, the answer to '?', lists every
 * key the image holds and which all-key runs it; bin/brio judges that
 * answer by the menu's all-key line, so `brio run <board> ?` is how a
 * desk learns an image's keys. A key the image does not hold is answered
 * by handle() itself, on one line, "unknown letter (? for the menu)" -
 * the suite adds nothing (`brio check` refuses a source that prints that
 * line, or "? for help", of its own) - and the judge reports it as that
 * at once. An all-key whose set holds no letter in
 * this image prints, before its ALL: line,
 *
 *     !! EMPTY  key <key> runs no letter in this image
 *
 * which the judge reports in those words, neither as a pass nor as no
 * run seen.
 */

#pragma once

#include <stdint.h>
#include <concepts>
#include <optional>
#include <type_traits>
#include <utility>

#include "util/print.hpp"
#include "util/stream.hpp"

namespace brio {

/**
 * The letters an image carries. A suite whose whole image does not fit
 * a part of its family declares its groups of letters in its build
 * header (`// build: groups = abg,cdf,e`), and on such a part the build
 * emits one image per group, defining BRIO_TEST_LETTERS as that group's
 * keys; every other image carries every letter (docs/design/overview.md,
 * "Target strata: drivers by role, not a HAL", the rule "A suite's image
 * fits the family's smallest chip"). A group names letters
 * and digits alike - a second set's digit keys belong to the group that
 * names them, as letters do - and upper-case keys too, once its line
 * names any (upper_mask_of()). letter() registers
 * nothing for a key outside the selection, so a letter the image does
 * not carry is never referenced and the linker drops it with its
 * verdict prose - the source is the same in every image, and the menu
 * says which letters this one holds.
 */
#ifdef BRIO_TEST_LETTERS
inline constexpr const char* test_letters = BRIO_TEST_LETTERS;
#else
inline constexpr const char* test_letters = nullptr;
#endif

/// A selection string as one bit per letter 'a'..'z', every bit set for
/// no selection (nullptr): an integer constant, so that letter()'s check
/// on a literal key folds to a constant at every call site - a loop over
/// the string would not have to, and a check that survives keeps the
/// test's address alive in main.
constexpr uint32_t letter_mask_of(const char* selection) {
    if (selection == nullptr) {
        return 0x03FFFFFFUL;
    }
    uint32_t mask = 0;
    for (const char* p = selection; *p != '\0'; ++p) {
        if (*p >= 'a' && *p <= 'z') {
            mask |= 1UL << (*p - 'a');
        }
    }
    return mask;
}

/// The same for the digit keys '0'..'9' - the keys a second set takes
/// (TwoKeyTestBench) - so that a group image carries a digit letter only
/// where its selection names it, as it carries a lower-case one.
constexpr uint16_t digit_mask_of(const char* selection) {
    if (selection == nullptr) {
        return 0x03FFu;
    }
    uint16_t mask = 0;
    for (const char* p = selection; *p != '\0'; ++p) {
        if (*p >= '0' && *p <= '9') {
            mask = static_cast<uint16_t>(mask | (1u << (*p - '0')));
        }
    }
    return mask;
}

/// The same for the upper-case keys 'A'..'Z', with one difference: a
/// selection that names no upper-case key carries every one of them. A
/// groups line that partitions only the lower-case letters and the
/// digits leaves each upper-case key in every image of the line; a line
/// that names any upper-case key partitions them as it partitions the
/// rest, and an upper-case key no group of it names is in no image. A
/// group sees only its own keys, so the line's choice reaches it as a
/// marker: the split build appends '.' to every group of a line that
/// names any upper-case key (each project's CMakeLists.txt), and a
/// selection carrying '.' names its upper-case keys explicitly, none
/// included.
constexpr uint32_t upper_mask_of(const char* selection) {
    if (selection == nullptr) {
        return 0x03FFFFFFUL;
    }
    uint32_t mask = 0;
    bool marked = false;
    for (const char* p = selection; *p != '\0'; ++p) {
        if (*p >= 'A' && *p <= 'Z') {
            mask |= 1UL << (*p - 'A');
        }
        marked = marked || *p == '.';
    }
    return mask == 0 && !marked ? 0x03FFFFFFUL : mask;
}

/// Whether a selection carries `key`: a lower-case letter or a digit when
/// the selection names it, an upper-case letter by upper_mask_of()'s rule
/// (every key of the three kinds when there is no selection); any other
/// key - a sign - always.
constexpr bool selection_carries(const char* selection, char key) {
    if (key >= '0' && key <= '9') {
        return ((digit_mask_of(selection) >> (key - '0')) & 1u) != 0u;
    }
    if (key >= 'A' && key <= 'Z') {
        return ((upper_mask_of(selection) >> (key - 'A')) & 1UL) != 0u;
    }
    if (key < 'a' || key > 'z') {
        return true;
    }
    return ((letter_mask_of(selection) >> (key - 'a')) & 1UL) != 0u;
}

constexpr uint32_t test_letter_mask() { return letter_mask_of(test_letters); }
inline constexpr uint32_t test_letters_carried = test_letter_mask();
inline constexpr uint16_t test_digits_carried = digit_mask_of(test_letters);
inline constexpr uint32_t test_uppers_carried = upper_mask_of(test_letters);

/// Whether this image carries `key`: every key when the build named no
/// selection; a lower-case letter or a digit when the selection names
/// it, an upper-case letter by upper_mask_of()'s rule; any other key
/// always. Read off the three masks, and always inlined: letter()'s
/// check must fold to a constant at the call site, and a call the
/// optimizer leaves standing (-Os weighs this body against its callers)
/// keeps every letter's address alive in every group image.
[[gnu::always_inline]] constexpr bool test_letter_carried(char key) {
    if (key >= '0' && key <= '9') {
        return ((test_digits_carried >> (key - '0')) & 1u) != 0u;
    }
    if (key >= 'A' && key <= 'Z') {
        return ((test_uppers_carried >> (key - 'A')) & 1UL) != 0u;
    }
    if (key < 'a' || key > 'z') {
        return true;
    }
    return ((test_letters_carried >> (key - 'a')) & 1UL) != 0u;
}

/// Whether this image carries any of `keys` - every image does when the
/// build names no group. A suite whose groups leave a second set's letters
/// out of some images names its peer proof (TestBench::peer_proof()) under
/// this test of the set's keys, so that an image carrying none of them
/// never takes the proof's address and the linker drops the link code the
/// proof alone would keep.
constexpr bool test_letters_carry_any(const char* keys) {
    for (const char* k = keys; *k != '\0'; ++k) {
        if (test_letter_carried(*k)) {
            return true;
        }
    }
    return false;
}

/// The second key a suite's bench names in an image whose build selected
/// `selection` (nullptr: every letter): `key` where the image carries any
/// of `keys`, the second set's letters, and some other
/// letter besides; NUL - no second set, its machinery not compiled - where
/// it carries none of them, or carries one letter alone, the group of one a
/// split part's smallest image holds, run by its name (the header's "A
/// second set").
constexpr char second_key_in(const char* selection, const char* keys, char key) {
    // The keys the selection names, its upper-case marker ('.', which the
    // build appends to a line naming upper-case keys) not among them.
    uint8_t named = 0;
    bool any = selection == nullptr;
    if (selection != nullptr) {
        for (const char* p = selection; *p != '\0'; ++p) {
            named = static_cast<uint8_t>(named + (*p != '.' ? 1u : 0u));
        }
        for (const char* k = keys; *k != '\0'; ++k) {
            any = any || selection_carries(selection, *k);
        }
    }
    return any && named != 1u ? key : '\0';
}

/// The same for this image's selection (test_letters).
constexpr char second_key_for(const char* keys, char key) { return second_key_in(test_letters, keys, key); }

/// The registry's default size: a whole suite's 24, or the selection's
/// count of keys (upper_mask_of()'s marker is none) - the table is .data,
/// and a 2 KB part counts every byte of it.
constexpr uint8_t test_letters_default_max() {
    if (test_letters == nullptr) {
        return 24;
    }
    uint8_t n = 0;
    for (const char* p = test_letters; *p != '\0'; ++p) {
        if (*p != '.') ++n;
    }
    return n;
}

/// A sink that counts the lines it refused (util/line_writer.hpp's
/// LineWriter): the bench's tallies carry the count.
template <typename S>
concept LosesLines = requires {
    { S::lost() } -> std::same_as<uint16_t>;
};

/// The running letter's record, kept across a reset (the file header,
/// "The breadcrumb"): four bytes, so that a 2 KB part pays four. `magic`
/// says what the record is - letter_crumb_running, letter_crumb_deliberate
/// or anything else for no record (zero after a letter ends); `key` names
/// the letter; `verdicts` counts its passes and fails, saturating at 255.
struct LetterCrumb {
    uint16_t magic;
    char key;
    uint8_t verdicts;
};

/// The magic of a record whose letter is running: a hang if the next boot
/// finds it.
inline constexpr uint16_t letter_crumb_running = 0xB7C1;
/// The magic of a record whose letter ended the boot on purpose
/// (deliberate_end(), deliberate_leg()): the next boot reports nothing.
inline constexpr uint16_t letter_crumb_deliberate = 0xB7DE;

/// The one record of an image, in a subsection of .noinit that every
/// linker script brio builds with places in its NOLOAD .noinit: neither
/// loaded nor zeroed by the startup code, so it holds what the last boot
/// left. A subsection of its own, because a suite's own .noinit word is
/// sometimes an inline variable and sometimes not, and WCH's gcc refuses
/// the two kinds in one section of one image ("section type conflict");
/// the assembler notes the name's type ("setting incorrect section type")
/// as it notes the panic record's group (kernel/panic.hpp), and the
/// record is placed right. Main context, written by the bench alone.
[[gnu::section(".noinit.brio_crumb")]] inline volatile LetterCrumb letter_crumb;

/// What a typed verdict accepts, as a value or as a bound: an integer
/// that prints as a number and that std::cmp_less compares exactly. A
/// bool is a verdict(), and the character types print as characters.
template <typename V>
concept BoundValue =
    std::integral<V> && !std::same_as<std::remove_cv_t<V>, bool> &&
    !std::same_as<std::remove_cv_t<V>, char> && !std::same_as<std::remove_cv_t<V>, wchar_t> &&
    !std::same_as<std::remove_cv_t<V>, char8_t> && !std::same_as<std::remove_cv_t<V>, char16_t> &&
    !std::same_as<std::remove_cv_t<V>, char32_t>;

namespace detail {
/// The second set's mask in a bench that has no second set.
struct NoSecondSet {};

/// The second set's peer proof in a bench that has no second set: an
/// empty type of its own, so that it shares no address with the mask's.
struct NoPeerProof {};

/// The peer proof the second set's letters run first: the function that
/// asks the far end, and the phrase naming the wire.
struct PeerProof {
    bool (*answers)() = nullptr;
    const char* wire = "";
    /// A run of the second set is going on, and its far end has not
    /// answered in it.
    bool in_run = false;
    bool silent = false;
};

/// The width a typed verdict prints in: 32 bits, or 64 for a 64-bit
/// value, with the value's signedness - so that a suite pays for one
/// line printer per width it uses, not one per integer type.
template <typename V>
using BoundWord = std::conditional_t<
    (sizeof(V) > 4u), std::conditional_t<std::is_signed_v<V>, int64_t, uint64_t>,
    std::conditional_t<std::is_signed_v<V>, int32_t, uint32_t>>;

/// The shape of a typed verdict's bound.
enum class BoundShape : uint8_t { within, at_least, at_most, equals };

/// The writer's count of refused lines as a letter and a run started, in
/// a bench that prints through a LineWriter (the header's "Through a
/// writer").
struct WriterMarks {
    uint16_t letter_lost = 0;
    uint16_t run_lost = 0;
};
/// The same in a bench that prints to a transport: nothing.
struct NoWriterMarks {};
} // namespace detail

/// The letter menu, the verdict lines and the two tallies bin/brio reads.
/// `Sink` is a transport or a LineWriter (util/line_writer.hpp), a ByteSink
/// either way. `max_letters` bounds the static table; registration
/// beyond it fails. `second_all_key`, when not NUL, names the second set's
/// all-key (the header's "A second set"). Main context, one caller (the
/// file header).
template <ByteSink Sink, uint8_t max_letters = test_letters_default_max(),
          char second_all_key = '\0'>
class TestBench {
    static constexpr bool has_second_set = second_all_key != '\0';
    /// Lines go to a LineWriter: the prompt ends its line, and the totals
    /// carry the lines the writer refused.
    static constexpr bool through_writer = LosesLines<Sink>;
    static_assert(!has_second_set || max_letters <= 64,
                  "the second set is a mask over at most 64 registered letters");

public:
    /// The second set's mask: a bit per registered letter, the narrower
    /// word wherever the table fits it (a bench of 32 letters or fewer
    /// pays no 64-bit shift on a 32-bit core, nor on an AVR).
    using SecondMask = std::conditional_t<(max_letters <= 32), uint32_t, uint64_t>;

    /// A test is a plain function: it prints what it measured and calls
    /// verdict() for each thing that had to be true.
    using TestFn = void (*)();

    /// What a run scored. Returned by handle() for one letter and for
    /// the whole all-key set. The skips are not in it: the tally lines
    /// carry them, and skipped() answers for the letter that just ran
    /// (a third member would widen every image's return path, a cost
    /// measured on the smallest parts, for a figure no caller reads).
    struct Totals {
        uint16_t pass;
        uint16_t fail;
    };

    /// `all_key` is the letter that runs every registered test and
    /// closes with the ALL: line; it is also accepted in upper case.
    constexpr explicit TestBench(char all_key = 'z') : all_key_(all_key) {}

    /**
     * Register one letter. `title` is what menu() prints beside the key
     * and what handle() prints when the test starts. `in_all` false
     * keeps the letter out of the all-key set - the shape a test needs
     * when it costs endurance, a fuse round trip or a reflash, and must
     * be asked for by name.
     *
     * False when the table is full, when the key is already taken, or
     * when it collides with the all-key. Registration happens once at
     * startup, so a false return is a programming error, not a runtime
     * condition to recover from. An app need not read it: from then on
     * every letter that closes through end_letter() fails - each letter
     * run, by name or under an all-key, and each half resumed after a
     * reset, ends with one failing verdict that says so, and an all-key
     * run with one more - and the menu says so on its first line (the
     * same words in parentheses; every byte of it counts on a 16 KB part), so a
     * letter that was lost cannot pass unnoticed, not even in a run of
     * the letters that did register. A letter ended by deliberate_end()
     * prints no tally and is not covered. A key
     * this image does not carry (test_letter_carried) is accepted and
     * not registered: the decision is at the call site, always inlined,
     * so the test's address is never taken in that image.
     */
    [[gnu::always_inline]] bool letter(char key, const char* title, TestFn fn, bool in_all = true) {
        if (!test_letter_carried(key)) {
            return true;
        }
        return register_letter(key, title, fn, in_all);
    }

    /// Register one letter of the second set: out of the first all-key,
    /// run by the second and by name. The same refusals as letter(), and
    /// the second all-key is refused as a key too.
    [[gnu::always_inline]] bool second_letter(char key, const char* title, TestFn fn) {
        if (!test_letter_carried(key)) {
            return true;
        }
        if constexpr (!has_second_set) {
            // A bench with no second key holds the letter by name alone,
            // never under the first all-key (the header's "A second set").
            return register_letter(key, title, fn, false);
        } else {
            const uint8_t at = count_;
            if (!register_letter(key, title, fn, false)) {
                return false;
            }
            second_ = static_cast<SecondMask>(second_ | (SecondMask{1} << at));
            return true;
        }
    }

    /// The peer proof every letter of the second set runs before its body
    /// (the header's "The peer proved first"): `answers` asks the far end
    /// for what only the peer produces and returns whether it came back,
    /// printing no verdict; `wire` names the wire for the verdict line.
    /// Both must outlive the bench. Called once at startup, before any
    /// letter runs; main context.
    void peer_proof(bool (*answers)(), const char* wire) {
        if constexpr (has_second_set) {
            proof_.answers = answers;
            proof_.wire = wire;
        } else {
            (void)answers;
            (void)wire;
        }
    }

    /// Run a peer proof now, inside the running letter, and return whether
    /// the peer answered - the letter returns at a false. The proof is a
    /// precondition, not a check of its own: an answer prints one line no
    /// tally counts, "  the peer answered on <wire>", and silence is one
    /// failing verdict, "no peer answered on <wire>" (the header's "The
    /// peer proved first"). Every two-board letter's own check of its peer
    /// goes through it, wherever the letter runs, with `say_answer` false
    /// where it asks again inside a timed pass (the answer then prints
    /// nothing; silence is the same failing verdict). From the running
    /// test, in main context.
    bool peer(bool (*answers)(), const char* wire, bool say_answer = true) {
        const bool ok = answers != nullptr && answers();
        if (!ok) {
            verdict("no peer answered on ", wire, false);
        } else if (say_answer) {
            print(Sink{}, "  the peer answered on ", wire, crlf);
        }
        return ok;
    }

    /// Register a letter of this board alone that judges what the letters
    /// before it left behind - objects idle, timers stopped, pads given
    /// back: in the first set and, where the bench has one, at the end of
    /// the second, so that it runs after the two-board letters too. Never
    /// proved (it needs no peer). Registered last, so it runs last under
    /// both all-keys; the same refusals as letter().
    [[gnu::always_inline]] bool closing_letter(char key, const char* title, TestFn fn) {
        if (!test_letter_carried(key)) {
            return true;
        }
        const uint8_t at = count_;
        if (!register_letter(key, title, fn, true)) {
            return false;
        }
        if constexpr (has_second_set) {
            second_ = static_cast<SecondMask>(second_ | (SecondMask{1} << at));
        } else {
            (void)at;
        }
        return true;
    }

    /// The letter list, one per line, with the all-key last. A suite
    /// prints its own headline before calling this. Every suite answers
    /// '?' with it: bin/brio's judge takes the all-key line as that
    /// answer, and `brio check` refuses a suite that holds a TestBench
    /// and never calls menu().
    void menu() const {
        if (refused_) {
            print(Sink{}, "  (", refused_text, ")", crlf);
        }
        for (uint8_t i = 0; i < count_; ++i) {
            if (letters_[i].in_all && in_second_set(i)) {
                print(Sink{}, "  ", letters_[i].key, "  ", letters_[i].title, "   (in ", all_key_,
                      ", and last in ", second_all_key, ")", crlf);
            } else if (letters_[i].in_all) {
                print(Sink{}, "  ", letters_[i].key, "  ", letters_[i].title, crlf);
            } else if (in_second_set(i)) {
                print(Sink{}, "  ", letters_[i].key, "  ", letters_[i].title,
                      "   (in ", second_all_key, ", not in ", all_key_, ")", crlf);
            } else {
                print(Sink{}, "  ", letters_[i].key, "  ", letters_[i].title,
                      "   (by name only, not in ", all_key_, ")", crlf);
            }
        }
        print(Sink{}, "  ", all_key_, "  every letter above", crlf);
        if constexpr (has_second_set) {
            print(Sink{}, "  ", second_all_key, "  every letter marked in ", second_all_key, crlf);
        }
        if (test_letters != nullptr) {
            print(Sink{}, "  (this image carries the letters ", test_letters,
                  " of the suite; the other letters are in its other images)", crlf);
        }
    }

    /// One verdict line, and one tick on the tally (saturating at
    /// UINT16_MAX). From the running test, in main context.
    void verdict(const char* name, bool ok) {
        count_verdict(ok);
        print(Sink{}, "  ", ok ? "PASS" : "FAIL", "  ", name, crlf);
    }

    /// The same, for a name built from two pieces (a fixed phrase and a
    /// runtime label) without a buffer to format it into.
    void verdict(const char* name, const char* suffix, bool ok) {
        count_verdict(ok);
        print(Sink{}, "  ", ok ? "PASS" : "FAIL", "  ", name, suffix, crlf);
    }

    /**
     * A typed verdict (the file header, "Typed verdicts"): PASS when `lo`
     * <= `value` <= `hi`, the line carrying the value, the unit and the
     * bound either way. Each bound keeps its own type: the comparison is
     * exact whatever the widths and the signedness of the three, and each
     * prints as given. Integers only: a float, a bool or a character is
     * refused at compile time. Returns whether it passed, for a letter
     * that stops on a failure. From the running test, in main context.
     */
    template <typename V, typename L, typename H>
    bool within(const char* name, V value, L lo, H hi, const char* unit = "") {
        static_assert(BoundValue<V> && BoundValue<L> && BoundValue<H>,
                      "brio TestBench: a typed verdict takes an integer value and integer bounds "
                      "(no float, bool or character): judge a fraction in a smaller unit");
        const bool ok = !std::cmp_less(value, lo) && !std::cmp_greater(value, hi);
        bound_line(name, ok, word(value), unit, detail::BoundShape::within, word(lo), word(hi));
        return ok;
    }

    /// PASS when `value` >= `lo`; the same line and the same rules as
    /// within().
    template <typename V, typename L>
    bool at_least(const char* name, V value, L lo, const char* unit = "") {
        static_assert(BoundValue<V> && BoundValue<L>,
                      "brio TestBench: a typed verdict takes an integer value and integer bounds "
                      "(no float, bool or character): judge a fraction in a smaller unit");
        const bool ok = std::cmp_greater_equal(value, lo);
        bound_line(name, ok, word(value), unit, detail::BoundShape::at_least, word(lo), word(lo));
        return ok;
    }

    /// PASS when `value` <= `hi`; the same line and the same rules as
    /// within().
    template <typename V, typename H>
    bool at_most(const char* name, V value, H hi, const char* unit = "") {
        static_assert(BoundValue<V> && BoundValue<H>,
                      "brio TestBench: a typed verdict takes an integer value and integer bounds "
                      "(no float, bool or character): judge a fraction in a smaller unit");
        const bool ok = std::cmp_less_equal(value, hi);
        bound_line(name, ok, word(value), unit, detail::BoundShape::at_most, word(hi), word(hi));
        return ok;
    }

    /// PASS when `value` == `expected`; the same line and the same rules
    /// as within().
    template <typename V, typename E>
    bool equals(const char* name, V value, E expected, const char* unit = "") {
        static_assert(BoundValue<V> && BoundValue<E>,
                      "brio TestBench: a typed verdict takes an integer value and integer bounds "
                      "(no float, bool or character): judge a fraction in a smaller unit");
        const bool ok = std::cmp_equal(value, expected);
        bound_line(name, ok, word(value), unit, detail::BoundShape::equals, word(expected),
                   word(expected));
        return ok;
    }

    /// The verdicts the running letter gives from here on when it runs
    /// whole (the file header, "What a letter owes"): settled when the
    /// letter ends, a shortfall counted as failures. What the letter gave
    /// is counted from this call, apart from the tally. Called once, early
    /// in the letter or in its resumed half; a later call starts the count
    /// again. From the running test, in main context.
    void owes(uint16_t verdicts) {
        owed_ = verdicts;
        counted_ = 0;
        settle_ = &settle_owed;
    }

    /// A check that did not run, and why: one SKIP line, and one tick on
    /// the letter's skip count (saturating at 255), apart from passes
    /// and fails (the file header's grammar). For a check whose premise
    /// this board or desk does not give - never for one that ran and
    /// failed. From the running test, in main context.
    void skip(const char* reason) {
        count_skip();
        print(Sink{}, "  SKIP  ", reason, crlf);
    }

    /// The same, for a reason built from two pieces (a fixed phrase and
    /// a runtime label).
    void skip(const char* reason, const char* suffix) {
        count_skip();
        print(Sink{}, "  SKIP  ", reason, suffix, crlf);
    }

    /// The rest of the letter's checks cannot run: one SKIP line, which
    /// counts every verdict the letter still owes (owes()) as skipped - one
    /// when it declared none or has given them all. For a letter that
    /// returns early because its premise is missing; a skip() excuses its
    /// one verdict alone (the file header, "What a letter owes"). From the
    /// running test, in main context.
    void skip_rest(const char* reason) {
        const uint16_t rest =
            owed_ > counted_ ? static_cast<uint16_t>(owed_ - counted_) : uint16_t{1};
        counted_ = saturating_sum(counted_, rest);
        const uint16_t skips = saturating_sum(skipped_, rest);
        skipped_ = skips > UINT8_MAX ? uint8_t{UINT8_MAX} : static_cast<uint8_t>(skips);
        print(Sink{}, "  SKIP  ", reason, " (", rest, " verdicts)", crlf);
    }

    /// The running letter prints figures and judges nothing, and says so
    /// (the file header, "A letter that judges nothing"): one line,
    ///
    ///       FIGURES  <what>
    ///
    /// which counts nothing and excuses the empty tally the judge would
    /// otherwise fail. For a letter that has no verdict to give by design,
    /// never for one whose checks did not run (that is skip_rest()). From
    /// the running test, in main context.
    void figures_only(const char* what) { print(Sink{}, "  FIGURES  ", what, crlf); }

    /// The running letter ends this boot on purpose, for good - a stop the
    /// desk resets, a halt for a probe, a reset after which the desk sends
    /// the next letter - and says so first (the file header, "The
    /// breadcrumb"): one line,
    ///
    ///     !! DELIBERATE  letter <key>: <how>
    ///
    /// and the record marked deliberate, so that the next boot reports no
    /// hang and the judge knows the missing tally was meant. A letter whose
    /// next boot resumes it declares with deliberate_leg() instead. Call it
    /// as close before the reset or the stop as the letter allows: what
    /// runs between the two is not covered by a hang report. A letter that
    /// comes back without the reset (the reset never came) carries on and
    /// ends as any other. From the running test, in main context, or from
    /// a helper it calls.
    void deliberate_end(const char* how) { declare(": ", how); }

    /// A leg of the running letter ends this boot on purpose and the next
    /// boot resumes the letter (resume_letter(), where resumes() or the
    /// reset cause the leg asked for allows it): one line,
    ///
    ///     !! DELIBERATE  letter <key>, resumed at the next boot: <how>
    ///
    /// and the record marked deliberate, as deliberate_end() marks it. The
    /// judge accepts the missing tally only until the boot after: a letter
    /// whose leg the next boot did not resume fails the run. Call it as
    /// the last act before the leg's reset is triggered, and drain the
    /// console after it so the line leaves: what runs between the two is
    /// not covered by a hang report. From the running test, in main
    /// context, or from a helper it calls.
    void deliberate_leg(const char* how) { declare(", resumed at the next boot: ", how); }

    /// Close a letter: what it owed settled, its tally and a blank line.
    /// handle() calls this; a test that spans a reset calls it itself when
    /// it resumes. The tally carries the letter's skips when there were
    /// any and, through a writer, the lines the writer lost during the
    /// letter. The breadcrumb is cleared: the letter ended. When
    /// registration refused a letter, one failing verdict says so first,
    /// so a resumed half that ends here fails as run() does (letter()).
    void end_letter() {
        if (refused_) {
            // A registration was refused: no run of this image may pass,
            // by name included, a resumed half too (letter()).
            verdict(refused_text, false);
        }
        booted_ = true;
        if (settle_ != nullptr) {
            settle_(*this);
        }
        letter_crumb.magic = 0;
        tally("  -> ", passed_, failed_, skipped_, letter_lost());
        print(Sink{}, crlf, crlf);
    }

    /**
     * Run what `c` names. A registered letter prints its title, runs
     * with the counters cleared and closes with its tally. The all-key
     * runs every letter marked in_all, in registration order, and closes
     * with the ALL: line bin/brio's default marker waits for. Each test
     * runs inside this call, in the caller's context; the call returns
     * when the last one has.
     *
     * Returns the run's totals, or nothing for an unregistered key.
     *
     * The second all-key, where the bench has one, runs every letter of
     * the second set the same way and closes with its own ALL: line.
     *
     * '?' prints the menu (menu()); any other key the bench does not
     * hold prints the one answer the judge reads, "unknown letter (? for
     * the menu)" (the file header, "The keys an image answers") - a suite
     * prints no answer of its own, and `brio check` refuses one that
     * does. Both return nothing. The first letter a boot runs is
     * preceded by the "!! HUNG" line when the last boot left a letter
     * that never ended (the file header, "The breadcrumb").
     */
    std::optional<Totals> handle(char c) {
        // One loop for both all-keys: an image pays for the second set's
        // run in a comparison, not in a second copy of the loop.
        bool second = false;
        if constexpr (has_second_set) {
            second = is_key(second_all_key, c);
        }
        if (second || is_all_key(c)) {
            mark_run();
            arm_proof(second);
            Totals t{0, 0};
            uint16_t skips = 0;
            bool any = false;
            for (uint8_t i = 0; i < count_; ++i) {
                if (second ? !in_second_set(i) : !letters_[i].in_all) {
                    continue;
                }
                any = true;
                run(letters_[i]);
                add_letter(t, skips);
            }
            if (!any) {
                // An all-key with no letter in this image (a split part's
                // image whose letters all run by name, or none of the
                // set's): said in words, for the judge to report.
                print(Sink{}, "!! EMPTY  key ", c, " runs no letter in this image", crlf);
            }
            report_refused(t);
            all_line(t, skips);
            arm_proof(false);
            return t;
        }
        const Entry* e = find(c);
        if (e == nullptr) {
            if (c == '?') {
                menu();
            } else {
                print(Sink{}, "unknown letter (? for the menu)", crlf);
            }
            return std::nullopt;
        }
        arm_proof(false);
        run(*e);
        return Totals{passed_, failed_};
    }

    /// The "> " bin/brio waits for after the ALL: marker. Through a
    /// writer it is a line ended by flush_line: written at once, closed by
    /// nothing.
    void prompt() const {
        if constexpr (through_writer) {
            print(Sink{}, "> ", flush_line);
        } else {
            print(Sink{}, "> ");
        }
    }

    /// The tally of the letter that just ran (or is running).
    uint16_t passed() const { return passed_; }
    uint16_t failed() const { return failed_; }
    uint8_t skipped() const { return skipped_; }

    /// Clear the tally by hand, the letter going on: its counters back to
    /// zero, nothing else touched (the breadcrumb, what the letter owes and
    /// what it has given toward that stay as they are).
    void reset_tally() {
        passed_ = failed_ = 0;
        skipped_ = 0;
    }

    /**
     * Letter `key` goes on after a reset it caused on purpose (the file
     * header, "The breadcrumb"): restore the tally it banked before the
     * reset in storage the reset keeps, so that its closing line counts
     * the verdicts from before the reset as well as after, and re-arm the
     * breadcrumb for it with the restored count - whether or not the RAM
     * kept the record, so a resumed half that hangs is reported at the
     * boot after. The other half of end_letter()'s reason to be public.
     * Called once per boot, before the resumed half's first verdict and
     * before any letter runs, and only when resumes(key) or the reset
     * cause the leg asked for allowed it (the file header, "A leg resumes
     * only after the reset it asked for"). What the letter owes() is counted apart
     * from the tally, so the restore never counts toward it. From main
     * context.
     */
    void resume_letter(char key, uint16_t pass, uint16_t fail, uint8_t skipped = 0) {
        passed_ = pass;
        failed_ = fail;
        skipped_ = skipped;
        booted_ = true;
        arm(key, saturating_sum(pass, fail));
    }

    /**
     * Whether the last boot ended with letter `key`'s deliberate leg or
     * end - the one boot in which a leg of that letter may resume (the
     * file header, "A leg resumes only after the reset it asked for").
     * False after a hang (the record was left running), after a cold
     * power-on and after a reset that lost the RAM (no record), and for
     * another letter's end. Reads the record and changes nothing: call it
     * at boot, before any letter runs or resumes. From main context.
     */
    static bool resumes(char key) {
        return letter_crumb.magic == letter_crumb_deliberate && letter_crumb.key == key;
    }

    /// How many letters are registered, and whether one is.
    uint8_t letter_count() const { return count_; }
    bool has_letter(char key) const { return find(key) != nullptr; }

private:
    struct Entry {
        char key = 0;
        const char* title = nullptr;
        TestFn fn = nullptr;
        bool in_all = true;
    };

    /// The all-key answers to either case: 'z' and 'Z' both run the set.
    bool is_all_key(char c) const {
        return c == all_key_ ||
               (all_key_ >= 'a' && all_key_ <= 'z' &&
                c == static_cast<char>(all_key_ - ('a' - 'A')));
    }

    /// The second all-key by the same rule: a lower-case key answers to
    /// its upper case too, an upper-case key to itself alone.
    static constexpr bool is_key(char key, char c) {
        return c == key || (key >= 'a' && key <= 'z' && c == static_cast<char>(key - ('a' - 'A')));
    }

    /// Whether registered letter `i` belongs to the second set - never,
    /// in a bench without one.
    bool in_second_set(uint8_t i) const {
        if constexpr (has_second_set) {
            return ((second_ >> i) & 1u) != 0u;
        } else {
            (void)i;
            return false;
        }
    }

    const Entry* find(char key) const {
        for (uint8_t i = 0; i < count_; ++i) {
            if (letters_[i].key == key) {
                return &letters_[i];
            }
        }
        return nullptr;
    }

    bool register_letter(char key, const char* title, TestFn fn, bool in_all) {
        const bool taken = find(key) != nullptr || is_all_key(key);
        bool refused = count_ == max_letters || fn == nullptr || taken;
        if constexpr (has_second_set) {
            refused = refused || is_key(second_all_key, key) || is_all_key(second_all_key);
        }
        if (refused) {
            refused_ = true;
            return false;
        }
        letters_[count_] = Entry{key, title, fn, in_all};
        ++count_;
        return true;
    }

    /// What a run says when registration refused a letter (letter()).
    static constexpr const char* refused_text = "a letter was refused at registration: see letter()";

    /// An all-key run fails a verdict more when registration refused a
    /// letter, beside the one each letter it ran failed (end_letter()): so even
    /// an all-key with no letter in this image fails. It reuses verdict(),
    /// which every image already carries, so the smallest images pay few
    /// bytes.
    void report_refused(Totals& t) {
        if (refused_) {
            failed_ = 0;
            verdict(refused_text, false);
            t.fail = static_cast<uint16_t>(t.fail + failed_);
        }
    }

    void count_verdict(bool ok) {
        uint16_t& n = ok ? passed_ : failed_;
        if (n != UINT16_MAX) {
            ++n;
        }
        if (counted_ != UINT16_MAX) {
            ++counted_;
        }
        const uint8_t v = letter_crumb.verdicts;
        if (v != UINT8_MAX) {
            letter_crumb.verdicts = static_cast<uint8_t>(v + 1u);
        }
    }

    /// A value or a bound in the width it prints in: 32 bits, or 64 for a
    /// 64-bit type, with the type's signedness - so that a suite pays for
    /// one number printer per width it uses, not one per integer type. The
    /// conversion widens and never changes the number.
    template <typename V>
    static constexpr detail::BoundWord<V> word(V v) {
        return static_cast<detail::BoundWord<V>>(v);
    }

    static constexpr uint16_t saturating_sum(uint16_t a, uint16_t b) {
        const uint32_t sum = uint32_t{a} + b;
        return sum > UINT16_MAX ? uint16_t{UINT16_MAX} : static_cast<uint16_t>(sum);
    }

    /// One typed verdict's line (the file header's grammar), counted.
    // clock-lint: C is the type of a verdict's second bound, not a clock
    template <typename W, typename B, typename C>
    void bound_line(const char* name, bool ok, W value, const char* unit, detail::BoundShape shape,
                    B first, C second) {
        count_verdict(ok);
        print(Sink{}, "  ", ok ? "PASS" : "FAIL", "  ", name);
        value_and_bound(value, unit, shape, first, second);
        print(Sink{}, crlf);
    }

    /// " = <value> <unit>, bound <bound>": the tail every typed line ends
    /// with, the owed-verdicts line's too.
    // clock-lint: C is the type of a verdict's second bound, not a clock
    template <typename W, typename B, typename C>
    static void value_and_bound(W value, const char* unit, detail::BoundShape shape, B first,
                                C second) {
        print(Sink{}, " = ", value);
        if (*unit != '\0') {
            print(Sink{}, ' ', unit);
        }
        switch (shape) {
        case detail::BoundShape::within:
            print(Sink{}, ", bound [", first, ", ", second, "]");
            break;
        case detail::BoundShape::at_least:
            print(Sink{}, ", bound >= ", first);
            break;
        case detail::BoundShape::at_most:
            print(Sink{}, ", bound <= ", first);
            break;
        case detail::BoundShape::equals:
            print(Sink{}, ", bound == ", first);
            break;
        }
    }

    /// The letter's owed verdicts against those it gave (the file header,
    /// "What a letter owes"): a shortfall added to the fails, whatever
    /// the letter skipped - a skip counts as the verdicts it names, and
    /// no more. Reached through settle_, which owes() sets: an image whose
    /// letters owe nothing never takes its address, and the linker drops
    /// it.
    static void settle_owed(TestBench& b) { b.settle(); }
    void settle() {
        const uint16_t owed = owed_;
        owed_ = 0;
        const uint16_t done = counted_;
        if (done >= owed) {
            return;
        }
        print(Sink{}, "  FAIL  verdicts the letter gave");
        value_and_bound(done, "", detail::BoundShape::at_least, owed, owed);
        print(Sink{}, crlf);
        failed_ = saturating_sum(failed_, static_cast<uint16_t>(owed - done));
    }

    /// The deliberate line - "!! DELIBERATE  letter <key><joint><how>" -
    /// and the record marked deliberate (deliberate_end(), deliberate_leg()).
    static void declare(const char* joint, const char* how) {
        print(Sink{}, "!! DELIBERATE  letter ", static_cast<char>(letter_crumb.key), joint, how,
              crlf);
        letter_crumb.magic = letter_crumb_deliberate;
    }

    /// Arm the record for letter `key`, its count at `verdicts`.
    static void arm(char key, uint16_t verdicts) {
        letter_crumb.key = key;
        letter_crumb.verdicts =
            verdicts > UINT8_MAX ? uint8_t{UINT8_MAX} : static_cast<uint8_t>(verdicts);
        letter_crumb.magic = letter_crumb_running;
    }

    /// The first letter this boot runs: the last boot's record reported
    /// when it names a letter that was running - not one that ended the
    /// boot on purpose - then the record armed for the letter about to
    /// run.
    void arm_crumb(char key) {
        if (!booted_) {
            booted_ = true;
            if (letter_crumb.magic == letter_crumb_running) {
                // The count printed through the tally's own 16-bit printer.
                print(Sink{}, "!! HUNG  letter ", static_cast<char>(letter_crumb.key), " after ",
                      static_cast<uint16_t>(letter_crumb.verdicts), " verdicts", crlf);
            }
        }
        arm(key, 0);
    }

    void count_skip() {
        if (skipped_ != UINT8_MAX) {
            ++skipped_;
        }
        if (counted_ != UINT16_MAX) {
            ++counted_;
        }
    }

    /// A letter's tally added to the run's, its skips to the run's count.
    void add_letter(Totals& t, uint16_t& skips) const {
        t.pass = static_cast<uint16_t>(t.pass + passed_);
        t.fail = static_cast<uint16_t>(t.fail + failed_);
        skips = static_cast<uint16_t>(skips + skipped_);
    }

    void run(const Entry& e) {
        passed_ = failed_ = 0;
        skipped_ = 0;
        arm_crumb(e.key);
        if constexpr (through_writer) {
            marks_.letter_lost = Sink::lost();
        }
        print(Sink{}, "-- [", e.key, "] ", e.title, crlf);
        if (peer_proved(e)) {
            e.fn();
        }
        end_letter();
    }

    /// A letter of the second set proves its peer first (the header's
    /// "The peer proved first"); every other letter runs as it is.
    bool peer_proved(const Entry& e) {
        if constexpr (has_second_set) {
            if (e.in_all || !in_second_set(static_cast<uint8_t>(&e - letters_))) {
                return true;
            }
            if (proof_.silent) {
                // The far end did not answer earlier in this run of the
                // set: this letter fails on it at once, without asking.
                count_verdict(false);
                print(Sink{}, "  FAIL  no peer answered on ", proof_.wire,
                      " (silent earlier in this run)", crlf);
                return false;
            }
            const bool ok = peer(proof_.answers, proof_.wire);
            proof_.silent = proof_.in_run && !ok;
            return ok;
        } else {
            (void)e;
            return true;
        }
    }

    /// A run starts or ends: the proof's memory of a silent far end is
    /// cleared, and kept for the run only when it is the second set's
    /// (the header's "The peer proved first").
    void arm_proof([[maybe_unused]] bool second_run) {
        if constexpr (has_second_set) {
            proof_.silent = false;
            proof_.in_run = second_run;
        }
    }

    /// The ALL: line, with the run's skips and, through a writer, the
    /// run's lost lines.
    void all_line(const Totals& t, uint16_t skips) {
        tally("ALL: ", t.pass, t.fail, skips, run_lost());
        print(Sink{}, crlf);
    }

    /// The writer's count of refused lines as the letter and the run
    /// started; 0 over a transport, where tally() never reads it.
    uint16_t letter_lost() const {
        if constexpr (through_writer) {
            return marks_.letter_lost;
        } else {
            return 0;
        }
    }
    uint16_t run_lost() const {
        if constexpr (through_writer) {
            return marks_.run_lost;
        } else {
            return 0;
        }
    }

    /// An all-key run starts: the writer's count noted.
    void mark_run() {
        if constexpr (through_writer) {
            marks_.run_lost = Sink::lost();
        }
    }

    /// "<head>N pass, M fail"; through a writer that lost lines since
    /// `lost0` was noted, ", L lost"; then ", K skipped" when K is not
    /// zero: the line left open for its end. The skips come last, so a
    /// reader of "N pass, M fail, L lost" finds the same text it would
    /// without them.
    void tally(const char* head, uint16_t pass, uint16_t fail, uint16_t skipped,
               [[maybe_unused]] uint16_t lost0) {
        print(Sink{}, head, pass, " pass, ", fail, " fail");
        if constexpr (through_writer) {
            const uint16_t lost = static_cast<uint16_t>(Sink::lost() - lost0);
            if (lost != 0u) {
                print(Sink{}, ", ", lost, " lost");
            }
        }
        if (skipped != 0u) {
            print(Sink{}, ", ", skipped, " skipped");
        }
    }

    Entry letters_[max_letters]{};
    uint8_t count_ = 0;
    bool refused_ = false;
    uint16_t passed_ = 0;
    uint16_t failed_ = 0;
    char all_key_ = 'z';
    uint8_t skipped_ = 0;
    /// Whether this boot has run, resumed or ended a letter: the last
    /// boot's breadcrumb is read once, at the first.
    bool booted_ = false;
    /// The verdicts the running letter declared it owes (owes()), and the
    /// settlement end_letter() runs once a letter has declared any.
    uint16_t owed_ = 0;
    /// What the running letter has given since its owes(): each verdict
    /// and each verdict a skip names, saturating at UINT16_MAX; read only
    /// by the settlement.
    uint16_t counted_ = 0;
    void (*settle_)(TestBench&) = nullptr;
    /// The second set as one bit per registered letter.
    [[no_unique_address]] std::conditional_t<has_second_set, SecondMask, detail::NoSecondSet> second_{};
    /// The proof the second set's letters run first (peer_proof()).
    [[no_unique_address]] std::conditional_t<has_second_set, detail::PeerProof, detail::NoPeerProof> proof_{};
    /// The writer's count of refused lines at the letter's and the run's
    /// start.
    [[no_unique_address]] std::conditional_t<through_writer, detail::WriterMarks, detail::NoWriterMarks> marks_{};
};

/// A bench with a second set: `second_all_key` runs the letters
/// second_letter() registers (the header's "A second set").
template <ByteSink Sink, char second_all_key, uint8_t max_letters = test_letters_default_max()>
using TwoKeyTestBench = TestBench<Sink, max_letters, second_all_key>;

} // namespace brio
