// Host tests for the bench suites' instruments: util/testbench.hpp's
// typed verdicts, the verdicts a letter owes and the breadcrumb a letter
// leaves across a reset - a hang, a deliberate end, a resume, a flash
// between a leg's declaration and its reset - the line of a letter that
// judges nothing, and util/test_wait.hpp's TimedWindow. The lines are read with the judge's
// own expressions (cli/bench/common.py's TYPED_RE, HANG_RE, DELIBERATE_RE
// and LETTER_RE, copied below), so a change of grammar on either side
// fails here. A reset is played by a second bench object over the same
// breadcrumb, a reset that loses the RAM by clearing the record between
// the two, and a hang or a reset by a letter that throws out of the
// bench, so that its end never runs. Run with: ctest --preset host (or ctest
// --preset host -R test_bench_instruments)

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <cstdint>
#include <regex>
#include <string>

#include "kernel/platform.hpp"
#include "util/print.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

namespace {

// ---- the fakes ----------------------------------------------------------------

struct Capture {
    static inline std::string text;
    static bool write_byte(uint8_t b) {
        text.push_back(static_cast<char>(b));
        return true;
    }
    static void clear() { text.clear(); }
};
static_assert(brio::ByteSink<Capture>);

using Bench = brio::TestBench<Capture>;

// cli/bench/common.py's TYPED_RE, HANG_RE, DELIBERATE_RE and LETTER_RE,
// verbatim but for the escaping: what the bench prints must be read by
// these.
const std::regex typed_re(
    R"(^\s+(PASS|FAIL)\s+(.*) = (-?\d+)(?: ([^,]+))?, bound (?:\[(-?\d+), (-?\d+)\]|(>=|<=|==) (-?\d+))\s*$)");
const std::regex hang_re(R"(^!! HUNG\s+letter (\S) after (\d+) verdicts)");
const std::regex deliberate_re(R"(^!! DELIBERATE\s+letter (\S)(, resumed at the next boot)?: (.*)$)");
const std::regex summary_re(R"((\d+)\s+pass,\s*(\d+)\s+fail)");
const std::regex letter_re(R"(^-- \[(\S)\] (.*?)\s*$)");

/// The first line of `text` (without its CR LF) that holds `what`.
std::string line_with(const std::string& text, const std::string& what) {
    const size_t at = text.find(what);
    if (at == std::string::npos) {
        return {};
    }
    const size_t start = text.rfind('\n', at);
    const size_t begin = start == std::string::npos ? 0 : start + 1;
    size_t end = text.find('\n', at);
    if (end == std::string::npos) {
        end = text.size();
    }
    std::string line = text.substr(begin, end - begin);
    if (!line.empty() && line.back() == '\r') {
        line.pop_back();
    }
    return line;
}

bool contains(const std::string& text, const std::string& what) {
    return text.find(what) != std::string::npos;
}

/// The breadcrumb as a cold power-on leaves it: no record.
void no_crumb() {
    brio::letter_crumb.magic = 0;
    brio::letter_crumb.key = 0;
    brio::letter_crumb.verdicts = 0;
}

/// The key a record names, and what the record says.
char crumb_key() { return brio::letter_crumb.key; }
bool crumb_armed() { return brio::letter_crumb.magic == brio::letter_crumb_running; }
bool crumb_deliberate() { return brio::letter_crumb.magic == brio::letter_crumb_deliberate; }

Bench* active = nullptr;

/// What the letters below do, set by each test case.
int16_t signed_value = 0;
uint16_t owed = 0;
uint16_t given = 0;
bool skip_first = false;
bool skip_the_rest = false;

void t_typed() {
    active->within("span", uint32_t{150}, 100, 200, "us");
    active->within("span too long", uint32_t{250}, 100, 200, "us");
    active->at_least("count", uint16_t{7}, 5);
    active->at_most("drift", signed_value, 3, "ppm");
    active->equals("entries", uint8_t{4}, 4, "irq");
}

void t_owing() {
    active->owes(owed);
    if (skip_the_rest) {
        active->skip_rest("no peer wired");
        return;
    }
    if (skip_first) {
        active->skip("no peer wired");
    }
    for (uint16_t i = 0; i < given; ++i) {
        active->verdict("a check", true);
    }
}

struct Hang {};

void t_hangs() {
    active->verdict("one", true);
    active->verdict("two", false);
    active->verdict("three", true);
    throw Hang{};   // the letter's end never runs, as on a board that hung
}

void t_plain() { active->verdict("plain", true); }

struct Reset {};

/// A letter that resets the board on purpose after two verdicts, and says
/// so first.
void t_resets() {
    active->verdict("before the reset", true);
    active->verdict("the flags cleared", true);
    active->deliberate_end("a software reset; send r again after the boot");
    throw Reset{};   // the reset: the letter's end never runs
}

/// A leg: a letter that resets the board on purpose and whose next boot
/// resumes it, which it says first.
void t_leg() {
    active->verdict("before the reset", true);
    active->deliberate_leg("the leg's reset");
    throw Reset{};
}

/// A letter that prints figures and judges nothing, and says so.
void t_figures() {
    active->figures_only("for a person to read");
    brio::print(Capture{}, "  a figure: 12 us\r\n");
}

/// What every flash does to the record between `program` and its reset
/// (cmake/end_legs.tcl, brio_end_legs): the two bytes of the magic read,
/// and zero written over them when they are the deliberate magic,
/// little-endian - nothing else.
void flash_ends_legs() {
    volatile uint8_t* const bytes =
        reinterpret_cast<volatile uint8_t*>(const_cast<brio::LetterCrumb*>(&brio::letter_crumb));
    if (bytes[0] == 0xDEu && bytes[1] == 0xB7u) {
        bytes[0] = 0;
        bytes[1] = 0;
    }
}

/// The same letter on a board where the reset never came: it carries on.
void t_reset_never_came() {
    active->verdict("before the reset", true);
    active->deliberate_end("a software reset");
    active->verdict("the reset came", false);
}

} // namespace

// ---- typed verdicts ---------------------------------------------------------------

TEST_CASE("a typed verdict prints its value, unit and bound on PASS and on FAIL") {
    no_crumb();
    Capture::clear();
    Bench b;
    active = &b;
    signed_value = -2;
    b.letter('a', "typed", t_typed);
    const auto totals = b.handle('a');
    REQUIRE(totals.has_value());
    CHECK(totals->pass == 4);
    CHECK(totals->fail == 1);
    const std::string& t = Capture::text;
    CHECK(contains(t, "  PASS  span = 150 us, bound [100, 200]\r\n"));
    CHECK(contains(t, "  FAIL  span too long = 250 us, bound [100, 200]\r\n"));
    CHECK(contains(t, "  PASS  count = 7, bound >= 5\r\n"));
    CHECK(contains(t, "  PASS  drift = -2 ppm, bound <= 3\r\n"));
    CHECK(contains(t, "  PASS  entries = 4 irq, bound == 4\r\n"));
}

TEST_CASE("the judge's expression reads every typed line: verdict, name, value, unit, bound") {
    no_crumb();
    Capture::clear();
    Bench b;
    active = &b;
    signed_value = 9;
    b.letter('a', "typed", t_typed);
    (void)b.handle('a');   // the totals are the previous case's subject
    std::smatch m;
    std::string l = line_with(Capture::text, "span too long");
    REQUIRE(std::regex_match(l, m, typed_re));
    CHECK(m[1] == "FAIL");
    CHECK(m[2] == "span too long");
    CHECK(m[3] == "250");
    CHECK(m[4] == "us");
    CHECK(m[5] == "100");
    CHECK(m[6] == "200");
    l = line_with(Capture::text, "count");
    REQUIRE(std::regex_match(l, m, typed_re));
    CHECK(m[4].matched == false);   // no unit
    CHECK(m[7] == ">=");
    CHECK(m[8] == "5");
    l = line_with(Capture::text, "drift");
    REQUIRE(std::regex_match(l, m, typed_re));
    CHECK(m[1] == "FAIL");          // 9 ppm over a bound of 3
    CHECK(m[7] == "<=");
}

TEST_CASE("a name holding ' = ' is still read up to its last one") {
    no_crumb();
    Capture::clear();
    Bench b;
    b.equals("x = y, the ratio", int32_t{-40}, -40, "permille");
    const std::string l = line_with(Capture::text, "the ratio");
    std::smatch m;
    REQUIRE(std::regex_match(l, m, typed_re));
    CHECK(m[2] == "x = y, the ratio");
    CHECK(m[3] == "-40");
    CHECK(m[4] == "permille");
}

TEST_CASE("typed verdicts return whether they passed and count in the tally") {
    no_crumb();
    Capture::clear();
    Bench b;
    CHECK(b.within("in", 5, 1, 9));
    CHECK_FALSE(b.within("below", 0, 1, 9));
    CHECK_FALSE(b.within("above", 10, 1, 9));
    CHECK(b.within("at the edges", 1, 1, 1));
    CHECK(b.at_least("edge", 3u, 3u));
    CHECK_FALSE(b.at_least("under", 2u, 3u));
    CHECK(b.at_most("edge", int8_t{-1}, -1));
    CHECK_FALSE(b.equals("off by one", 41L, 42L));
    CHECK(b.passed() == 4);
    CHECK(b.failed() == 4);
}

TEST_CASE("the widest values print whole: 64-bit and the 32-bit extremes") {
    no_crumb();
    Capture::clear();
    Bench b;
    b.at_least("cycles", uint64_t{10'000'000'000ULL}, uint64_t{1});
    b.within("low", int32_t{INT32_MIN}, INT32_MIN, 0);
    b.at_most("high", uint32_t{UINT32_MAX}, UINT32_MAX);
    CHECK(contains(Capture::text, "cycles = 10000000000, bound >= 1\r\n"));
    CHECK(contains(Capture::text, "low = -2147483648, bound [-2147483648, 0]\r\n"));
    CHECK(contains(Capture::text, "high = 4294967295, bound <= 4294967295\r\n"));
}

TEST_CASE("a bound is compared exactly across widths and signedness, and printed as given") {
    no_crumb();
    Capture::clear();
    Bench b;
    // An 8-bit value against 256: never at least 256, whatever its value.
    CHECK_FALSE(b.at_least("byte", uint8_t{255}, 256));
    CHECK(b.at_most("byte", uint8_t{255}, 256));
    CHECK_FALSE(b.within("byte", uint8_t{0}, 256, 300));
    // An unsigned 32-bit value against a negative bound.
    CHECK_FALSE(b.at_most("count", uint32_t{7}, -10));
    CHECK(b.at_least("count", uint32_t{0}, -10));
    CHECK(b.within("count", uint32_t{UINT32_MAX}, -1, UINT32_MAX));
    // A signed 16-bit value against an unsigned bound.
    CHECK(b.at_most("drift", int16_t{-5}, 3u));
    CHECK_FALSE(b.at_least("drift", int16_t{-5}, 0u));
    CHECK_FALSE(b.equals("drift", int16_t{-1}, UINT32_MAX));
    CHECK(b.equals("wide", uint64_t{1} << 40, int64_t{1} << 40));
    const std::string& t = Capture::text;
    CHECK(contains(t, "  FAIL  byte = 255, bound >= 256\r\n"));
    CHECK(contains(t, "  PASS  byte = 255, bound <= 256\r\n"));
    CHECK(contains(t, "  FAIL  byte = 0, bound [256, 300]\r\n"));
    CHECK(contains(t, "  FAIL  count = 7, bound <= -10\r\n"));
    CHECK(contains(t, "  PASS  count = 0, bound >= -10\r\n"));
    CHECK(contains(t, "  PASS  count = 4294967295, bound [-1, 4294967295]\r\n"));
    CHECK(contains(t, "  PASS  drift = -5, bound <= 3\r\n"));
    CHECK(contains(t, "  FAIL  drift = -5, bound >= 0\r\n"));
    CHECK(contains(t, "  FAIL  drift = -1, bound == 4294967295\r\n"));
    CHECK(contains(t, "  PASS  wide = 1099511627776, bound == 1099511627776\r\n"));
    std::smatch m;
    const std::string l = line_with(t, "bound <= -10");
    REQUIRE(std::regex_match(l, m, typed_re));
    CHECK(m[8] == "-10");
}

TEST_CASE("the per-letter tally still matches the judge's summary expression") {
    no_crumb();
    Capture::clear();
    Bench b;
    active = &b;
    signed_value = 0;
    b.letter('a', "typed", t_typed);
    (void)b.handle('a');   // the tally line is what is read
    std::smatch m;
    const std::string l = line_with(Capture::text, "->");
    REQUIRE(std::regex_search(l, m, summary_re));
    CHECK(m[1] == "4");
    CHECK(m[2] == "1");
}

// ---- what a letter owes ------------------------------------------------------------

TEST_CASE("a letter that gives what it owes is not touched") {
    no_crumb();
    Capture::clear();
    Bench b;
    active = &b;
    owed = 3;
    given = 3;
    skip_first = false;
    b.letter('o', "owing", t_owing);
    const auto totals = b.handle('o');
    REQUIRE(totals.has_value());
    CHECK(totals->pass == 3);
    CHECK(totals->fail == 0);
    CHECK_FALSE(contains(Capture::text, "owed"));
    CHECK_FALSE(contains(Capture::text, "gave"));
}

TEST_CASE("a letter that gives more than it owes is not touched either") {
    no_crumb();
    Capture::clear();
    Bench b;
    active = &b;
    owed = 2;
    given = 5;
    skip_first = false;
    b.letter('o', "owing", t_owing);
    const auto totals = b.handle('o');
    REQUIRE(totals.has_value());
    CHECK(totals->fail == 0);
}

TEST_CASE("a shortfall counts as that many failures, on one typed line") {
    no_crumb();
    Capture::clear();
    Bench b;
    active = &b;
    owed = 5;
    given = 2;
    skip_first = false;
    b.letter('o', "owing", t_owing);
    const auto totals = b.handle('o');
    REQUIRE(totals.has_value());
    CHECK(totals->pass == 2);
    CHECK(totals->fail == 3);
    const std::string l = line_with(Capture::text, "gave");
    CHECK(l == "  FAIL  verdicts the letter gave = 2, bound >= 5");
    std::smatch m;
    CHECK(std::regex_match(l, m, typed_re));
    CHECK(contains(Capture::text, "  -> 2 pass, 3 fail\r\n"));
}

TEST_CASE("a skip excuses its one verdict and no later shortfall") {
    no_crumb();
    Capture::clear();
    Bench b;
    active = &b;
    owed = 4;
    given = 1;
    skip_first = true;   // a skip, then one verdict: two of four
    skip_the_rest = false;
    b.letter('o', "owing", t_owing);
    const auto totals = b.handle('o');
    skip_first = false;
    REQUIRE(totals.has_value());
    CHECK(totals->pass == 1);
    CHECK(totals->fail == 2);
    CHECK(b.skipped() == 1);
    CHECK(contains(Capture::text, "  SKIP  no peer wired\r\n"));
    CHECK(contains(Capture::text, "  FAIL  verdicts the letter gave = 2, bound >= 4\r\n"));
    CHECK(contains(Capture::text, "  -> 1 pass, 2 fail, 1 skipped\r\n"));
}

TEST_CASE("skip_rest excuses every verdict still owed, on its own line") {
    no_crumb();
    Capture::clear();
    Bench b;
    active = &b;
    owed = 4;
    skip_the_rest = true;
    b.letter('o', "owing", t_owing);
    const auto totals = b.handle('o');
    skip_the_rest = false;
    REQUIRE(totals.has_value());
    CHECK(totals->fail == 0);
    CHECK(b.skipped() == 4);
    CHECK(contains(Capture::text, "  SKIP  no peer wired (4 verdicts)\r\n"));
    CHECK_FALSE(contains(Capture::text, "gave"));
    CHECK(contains(Capture::text, "  -> 0 pass, 0 fail, 4 skipped\r\n"));
    // With nothing declared it stands for one verdict.
    Capture::clear();
    Bench plain;
    plain.skip_rest("no peer wired");
    CHECK(plain.skipped() == 1);
    CHECK(Capture::text == "  SKIP  no peer wired (1 verdicts)\r\n");
}

TEST_CASE("a resumed letter's count compares the resumed half with what it declared") {
    no_crumb();
    Capture::clear();
    Bench b;
    active = &b;
    b.resume_letter('q', 5, 0);   // five verdicts banked before the reset
    b.owes(3);                    // the resumed half owes three
    b.verdict("after the reset", true);
    b.end_letter();               // one of three: the banked five excuse nothing
    CHECK(contains(Capture::text, "  FAIL  verdicts the letter gave = 1, bound >= 3\r\n"));
    CHECK(contains(Capture::text, "  -> 6 pass, 2 fail\r\n"));
    // Declared before the restore, the same count.
    Capture::clear();
    Bench c;
    c.owes(3);
    c.resume_letter('q', 5, 0);
    c.verdict("after the reset", true);
    c.end_letter();
    CHECK(contains(Capture::text, "  FAIL  verdicts the letter gave = 1, bound >= 3\r\n"));
    CHECK(contains(Capture::text, "  -> 6 pass, 2 fail\r\n"));
    // And the half that gives what it owes is not touched.
    Capture::clear();
    Bench d;
    d.resume_letter('q', 5, 1);
    d.owes(2);
    d.verdict("one", true);
    d.verdict("two", true);
    d.end_letter();
    CHECK(Capture::text == "  PASS  one\r\n  PASS  two\r\n  -> 7 pass, 1 fail\r\n\r\n");
}

TEST_CASE("reset_tally clears the tally, not what the letter owes nor what it gave toward it") {
    no_crumb();
    Capture::clear();
    Bench b;
    b.owes(4);
    b.verdict("one", true);
    b.verdict("two", false);
    b.reset_tally();              // the letter goes on with a fresh tally
    CHECK(b.passed() == 0);
    CHECK(b.failed() == 0);
    b.verdict("three", true);
    b.verdict("four", true);
    b.end_letter();               // four given of four: nothing owed
    CHECK_FALSE(contains(Capture::text, "gave"));
    CHECK(contains(Capture::text, "  -> 2 pass, 0 fail\r\n"));
    // A shortfall after the clear is counted from the declaration, not from the clear.
    Capture::clear();
    Bench c;
    c.owes(4);
    c.verdict("one", true);
    c.reset_tally();
    c.verdict("two", true);
    c.end_letter();
    CHECK(contains(Capture::text, "  FAIL  verdicts the letter gave = 2, bound >= 4\r\n"));
    CHECK(contains(Capture::text, "  -> 1 pass, 2 fail\r\n"));
}

TEST_CASE("skip_rest over more than 255 owed verdicts excuses them all, though the tally's skip figure saturates") {
    no_crumb();
    Capture::clear();
    Bench b;
    b.owes(300);
    b.verdict("one", true);
    b.skip_rest("no peer wired");
    b.end_letter();
    CHECK(contains(Capture::text, "  SKIP  no peer wired (299 verdicts)\r\n"));
    CHECK_FALSE(contains(Capture::text, "gave"));
    CHECK(b.failed() == 0);
    CHECK(b.skipped() == 255);   // the tally's figure, a uint8_t
    CHECK(contains(Capture::text, "  -> 1 pass, 0 fail, 255 skipped\r\n"));
    // And three hundred single skips do too.
    Capture::clear();
    Bench c;
    c.owes(300);
    for (int i = 0; i < 300; ++i) {
        c.skip("one at a time");
    }
    c.end_letter();
    CHECK_FALSE(contains(Capture::text, "gave"));
    CHECK(c.failed() == 0);
}

TEST_CASE("the all-key's totals carry a letter's shortfall, and the next letter owes nothing") {
    no_crumb();
    Capture::clear();
    Bench b;
    active = &b;
    owed = 3;
    given = 1;
    skip_first = false;
    b.letter('o', "owing", t_owing);
    b.letter('p', "plain", t_plain);
    const auto totals = b.handle('z');
    REQUIRE(totals.has_value());
    CHECK(totals->pass == 2);
    CHECK(totals->fail == 2);
    CHECK(contains(Capture::text, "ALL: 2 pass, 2 fail\r\n"));
    // Letter p declared nothing: its own tally has no owed line.
    CHECK(contains(Capture::text, "-- [p] plain\r\n  PASS  plain\r\n  -> 1 pass, 0 fail\r\n"));
}

// ---- the letter's banner ---------------------------------------------------------

TEST_CASE("a letter's banner carries its key in brackets, which the judge's expression reads") {
    no_crumb();
    Capture::clear();
    Bench b;
    active = &b;
    b.letter('p', "plain: -- a title with dashes [x] inside", t_plain);
    (void)b.handle('p');
    const std::string l = line_with(Capture::text, "-- [");
    CHECK(l == "-- [p] plain: -- a title with dashes [x] inside");
    std::smatch m;
    REQUIRE(std::regex_match(l, m, letter_re));
    CHECK(m[1] == "p");
    CHECK(m[2] == "plain: -- a title with dashes [x] inside");
    // A benchmark's own heading opens nothing.
    CHECK_FALSE(std::regex_match(std::string("-- 100 kHz: MBAUD=115"), letter_re));
    CHECK_FALSE(std::regex_match(std::string("-- the I2C host"), letter_re));
}

TEST_CASE("the menu marks the letters outside the all-key and ends on the line the judge reads for '?'") {
    no_crumb();
    Capture::clear();
    Bench b;
    b.letter('a', "in the all-key", t_plain);
    b.letter('w', "by name only", t_plain, false);
    b.menu();
    CHECK(line_with(Capture::text, "  a  ") == "  a  in the all-key");
    CHECK(line_with(Capture::text, "  w  ") == "  w  by name only   (by name only, not in z)");
    // cli/bench/common.py's MENU_ALL_RE: the answer to '?'.
    const std::regex menu_all_re(R"(^\s+\S\s+every letter above\s*$)");
    CHECK(std::regex_match(line_with(Capture::text, "every letter"), menu_all_re));
}

// ---- the breadcrumb ------------------------------------------------------------------

TEST_CASE("a letter that ends clears its breadcrumb, and the next boot reports nothing") {
    no_crumb();
    Capture::clear();
    {
        Bench b;
        active = &b;
        b.letter('p', "plain", t_plain);
        (void)b.handle('p');   // a whole run
    }
    CHECK(brio::letter_crumb.magic == 0);
    Capture::clear();
    Bench after;
    active = &after;
    after.letter('p', "plain", t_plain);
    (void)after.handle('p');   // the first run of the next boot
    CHECK_FALSE(contains(Capture::text, "HUNG"));
}

TEST_CASE("a letter that never ends leaves its key and count; the next boot's first run reports it once") {
    no_crumb();
    Capture::clear();
    {
        Bench b;
        active = &b;
        b.letter('h', "hangs", t_hangs);
        CHECK_THROWS_AS(b.handle('h'), Hang);
    }
    CHECK(crumb_armed());
    CHECK(crumb_key() == 'h');
    CHECK(brio::letter_crumb.verdicts == 3);

    Capture::clear();
    Bench after;   // the reset
    active = &after;
    after.letter('p', "plain", t_plain);
    after.menu();
    CHECK_FALSE(contains(Capture::text, "HUNG"));   // the menu does not report it
    (void)after.handle('p');                        // the first run does
    const std::string l = line_with(Capture::text, "HUNG");
    CHECK(l == "!! HUNG  letter h after 3 verdicts");
    std::smatch m;
    REQUIRE(std::regex_search(l, m, hang_re));
    CHECK(m[1] == "h");
    CHECK(m[2] == "3");
    // Before the first letter's title, and only at the boot's first run.
    CHECK(Capture::text.find("HUNG") < Capture::text.find("-- [p] plain"));
    Capture::clear();
    (void)after.handle('p');   // a second run
    CHECK_FALSE(contains(Capture::text, "HUNG"));
}

TEST_CASE("an unregistered key reports no hang, only its answer; the report waits for a letter that runs") {
    no_crumb();
    {
        Bench b;
        active = &b;
        b.letter('h', "hangs", t_hangs);
        CHECK_THROWS_AS(b.handle('h'), Hang);
    }
    Capture::clear();
    Bench after;
    active = &after;
    after.letter('p', "plain", t_plain);
    CHECK_FALSE(after.handle('q').has_value());
    CHECK(Capture::text == "unknown letter (? for the menu)\r\n");
    (void)after.handle('z');   // the all-key's first letter carries it
    CHECK(contains(Capture::text, "!! HUNG  letter h after 3 verdicts"));
}

TEST_CASE("the count a record keeps saturates at 255") {
    no_crumb();
    Capture::clear();
    {
        Bench b;
        b.resume_letter('h', 300, 0);
        CHECK(brio::letter_crumb.verdicts == 255);
        b.verdict("one more", true);
        CHECK(brio::letter_crumb.verdicts == 255);
    }
    Bench after;
    active = &after;
    after.letter('p', "plain", t_plain);
    (void)after.handle('p');
    CHECK(contains(Capture::text, "!! HUNG  letter h after 255 verdicts\r\n"));
}

TEST_CASE("a deliberate end says so, and the next boot reports no hang") {
    no_crumb();
    Capture::clear();
    {
        Bench b;
        active = &b;
        b.letter('r', "resets", t_resets);
        CHECK_THROWS_AS(b.handle('r'), Reset);
    }
    CHECK(crumb_deliberate());
    CHECK(crumb_key() == 'r');
    const std::string l = line_with(Capture::text, "DELIBERATE");
    CHECK(l == "!! DELIBERATE  letter r: a software reset; send r again after the boot");
    std::smatch m;
    REQUIRE(std::regex_match(l, m, deliberate_re));
    CHECK(m[1] == "r");
    CHECK_FALSE(m[2].matched);   // an end, not a leg: the judge expects no tally
    CHECK(m[3] == "a software reset; send r again after the boot");
    CHECK_FALSE(contains(Capture::text, "  -> "));   // no tally: the judge's cue
    Capture::clear();
    Bench after;   // the boot, with no resume path: the next letter is another
    active = &after;
    after.letter('p', "plain", t_plain);
    (void)after.handle('p');
    CHECK_FALSE(contains(Capture::text, "HUNG"));
    CHECK(brio::letter_crumb.magic == 0);
}

TEST_CASE("a deliberate leg says the next boot resumes it; the record is deliberate, and resumes() admits it") {
    no_crumb();
    Capture::clear();
    {
        Bench b;
        active = &b;
        b.letter('i', "resets", t_leg);
        CHECK_THROWS_AS(b.handle('i'), Reset);
    }
    CHECK(crumb_deliberate());
    CHECK(crumb_key() == 'i');
    CHECK(Bench::resumes('i'));
    const std::string l = line_with(Capture::text, "DELIBERATE");
    CHECK(l == "!! DELIBERATE  letter i, resumed at the next boot: the leg's reset");
    std::smatch m;
    REQUIRE(std::regex_match(l, m, deliberate_re));
    CHECK(m[1] == "i");
    CHECK(m[2].matched);         // the judge then wants the resumed half's tally
    CHECK(m[3] == "the leg's reset");
    // The boot that resumes it closes the letter with a tally, after the
    // deliberate line and in the same capture: what the judge reads.
    Capture::clear();
    Bench after;
    active = &after;
    after.resume_letter('i', 1, 0);
    after.verdict("after the reset", true);
    after.end_letter();
    CHECK(Capture::text == "  PASS  after the reset\r\n  -> 2 pass, 0 fail\r\n\r\n");
    CHECK_FALSE(Bench::resumes('i'));
}

TEST_CASE("a flash between a leg's declaration and its reset ends the leg") {
    REQUIRE(brio::letter_crumb_deliberate == 0xB7DEu);   // the bytes end_legs.tcl reads
    no_crumb();
    Capture::clear();
    {
        Bench b;
        active = &b;
        b.letter('i', "resets", t_leg);
        CHECK_THROWS_AS(b.handle('i'), Reset);
    }
    REQUIRE(Bench::resumes('i'));
    flash_ends_legs();   // the reflash, before the leg's reset came
    CHECK_FALSE(Bench::resumes('i'));   // the reflashed image does not resume it
    Capture::clear();
    Bench after;
    active = &after;
    after.letter('p', "plain", t_plain);
    (void)after.handle('p');
    CHECK_FALSE(contains(Capture::text, "HUNG"));   // and reports no hang either
}

TEST_CASE("a flash keeps a hang's record, which the next letter run reports") {
    REQUIRE(brio::letter_crumb_running == 0xB7C1u);
    no_crumb();
    {
        Bench b;
        active = &b;
        b.letter('h', "hangs", t_hangs);
        CHECK_THROWS_AS(b.handle('h'), Hang);
    }
    REQUIRE(crumb_armed());
    flash_ends_legs();
    CHECK(crumb_armed());
    Capture::clear();
    Bench after;
    active = &after;
    after.letter('p', "plain", t_plain);
    (void)after.handle('p');
    CHECK(contains(Capture::text, "!! HUNG  letter h after 3 verdicts\r\n"));
}

TEST_CASE("a letter that judges nothing says so on a line the judge reads") {
    no_crumb();
    Capture::clear();
    Bench b;
    active = &b;
    b.letter('f', "figures", t_figures);
    (void)b.handle('f');
    const std::regex figures_re(R"(^\s+FIGURES\s)");   // cli/bench/common.py's FIGURES_RE
    const std::regex empty_tally_re(R"(^\s+-> 0 pass, 0 fail(?:, \d+ lost)?\s*$)");   // EMPTY_TALLY_RE
    const std::string f = line_with(Capture::text, "FIGURES");
    CHECK(f == "  FIGURES  for a person to read");
    CHECK(std::regex_search(f, figures_re));
    CHECK(std::regex_match(line_with(Capture::text, "  -> "), empty_tally_re));
    CHECK(b.passed() == 0);
    CHECK(b.failed() == 0);
    CHECK(b.skipped() == 0);   // the declaration counts nothing
}

TEST_CASE("a deliberate end whose reset never came carries on and ends as any letter") {
    no_crumb();
    Capture::clear();
    Bench b;
    active = &b;
    b.letter('r', "resets", t_reset_never_came);
    const auto totals = b.handle('r');
    REQUIRE(totals.has_value());
    CHECK(totals->fail == 1);
    CHECK(contains(Capture::text, "!! DELIBERATE  letter r: a software reset\r\n"));
    CHECK(contains(Capture::text, "  -> 1 pass, 1 fail\r\n"));
    CHECK(brio::letter_crumb.magic == 0);
}

TEST_CASE("a letter that resumes after its own reset is not a hang: resume_letter takes the record") {
    no_crumb();
    {
        Bench b;
        active = &b;
        b.letter('r', "resets", t_resets);
        CHECK_THROWS_AS(b.handle('r'), Reset);
    }
    Capture::clear();
    Bench after;
    active = &after;
    after.letter('p', "plain", t_plain);
    after.resume_letter('r', 2, 0);   // the resume path
    CHECK(crumb_armed());
    CHECK(crumb_key() == 'r');
    CHECK(brio::letter_crumb.verdicts == 2);
    after.verdict("second half", true);
    CHECK(brio::letter_crumb.verdicts == 3);
    after.end_letter();
    CHECK(brio::letter_crumb.magic == 0);
    CHECK(contains(Capture::text, "  -> 3 pass, 0 fail\r\n"));
    (void)after.handle('p');
    CHECK_FALSE(contains(Capture::text, "HUNG"));
}

TEST_CASE("a resume after a reset that lost the RAM arms the record all the same") {
    no_crumb();
    {
        Bench b;
        active = &b;
        b.letter('r', "resets", t_resets);
        CHECK_THROWS_AS(b.handle('r'), Reset);
    }
    no_crumb();   // the power-down took the RAM; the tally was banked elsewhere
    {
        Bench after;
        after.resume_letter('r', 2, 1);
        CHECK(crumb_armed());
        CHECK(crumb_key() == 'r');
        CHECK(brio::letter_crumb.verdicts == 3);
        after.verdict("second half", true);
        // ...and the resumed half hangs here: its end never runs.
    }
    Capture::clear();
    Bench third;
    active = &third;
    third.letter('p', "plain", t_plain);
    (void)third.handle('p');
    CHECK(contains(Capture::text, "!! HUNG  letter r after 4 verdicts\r\n"));
}

TEST_CASE("resumes(key) answers only after that letter's deliberate end") {
    no_crumb();
    CHECK_FALSE(Bench::resumes('r'));   // a cold power-on: no record
    {
        Bench b;
        active = &b;
        b.letter('r', "resets", t_resets);
        CHECK_THROWS_AS(b.handle('r'), Reset);
    }
    CHECK(Bench::resumes('r'));          // the reset the leg asked for
    CHECK_FALSE(Bench::resumes('s'));    // another letter's leg does not resume
    {
        Bench after;                     // the boot resumes, then hangs
        after.resume_letter('r', 2, 0);
        CHECK_FALSE(Bench::resumes('r'));   // the record runs again
        after.verdict("second half", true);
    }
    // A reflash that kept the RAM: the token is still there, the record
    // says running - the leg does not resume, and the first letter reports.
    CHECK_FALSE(Bench::resumes('r'));
    Capture::clear();
    Bench third;
    active = &third;
    third.letter('p', "plain", t_plain);
    (void)third.handle('p');
    CHECK(contains(Capture::text, "!! HUNG  letter r after 3 verdicts\r\n"));
    CHECK_FALSE(Bench::resumes('r'));   // a letter's end leaves no record
    // A hang in a letter that never declared a reset is no resume either.
    {
        Bench b;
        active = &b;
        b.letter('h', "hangs", t_hangs);
        CHECK_THROWS_AS(b.handle('h'), Hang);
    }
    CHECK_FALSE(Bench::resumes('h'));
}

TEST_CASE("a hang inside a letter that resumed is reported at the boot after") {
    no_crumb();
    {
        Bench b;
        active = &b;
        b.letter('h', "hangs", t_hangs);
        CHECK_THROWS_AS(b.handle('h'), Hang);
    }
    {
        Bench after;   // the resume, which then hangs
        after.resume_letter('h', 3, 0);
        after.reset_tally();   // a pure clear: the record stays armed
        CHECK(crumb_armed());
    }
    Capture::clear();
    Bench third;
    active = &third;
    third.letter('p', "plain", t_plain);
    (void)third.handle('p');
    CHECK(contains(Capture::text, "!! HUNG  letter h after 3 verdicts\r\n"));
}

TEST_CASE("end_letter alone closes a resume, and a record that does not check is no record") {
    no_crumb();
    {
        Bench b;
        active = &b;
        b.letter('h', "hangs", t_hangs);
        CHECK_THROWS_AS(b.handle('h'), Hang);
    }
    Capture::clear();
    {
        Bench after;
        active = &after;
        after.letter('p', "plain", t_plain);
        after.end_letter();   // a resume path that only closes the letter
        CHECK(brio::letter_crumb.magic == 0);
        (void)after.handle('p');
        CHECK_FALSE(contains(Capture::text, "HUNG"));
    }
    // A magic one bit off: cold RAM's luck.
    brio::letter_crumb.magic = brio::letter_crumb_running ^ 0x0100u;
    brio::letter_crumb.key = 'x';
    brio::letter_crumb.verdicts = 9;
    Capture::clear();
    Bench cold;
    active = &cold;
    cold.letter('p', "plain", t_plain);
    (void)cold.handle('p');
    CHECK_FALSE(contains(Capture::text, "HUNG"));
}

// ---- the window ------------------------------------------------------------------------

namespace {

struct FakeRuler {
    static inline uint32_t count = 0;
    static uint32_t now() { return count += 48; }   // a microsecond a read
    static constexpr uint32_t hz() { return 48'000'000; }
};

struct FakePlatform {
    struct CriticalSection {};
    static inline uint32_t ticks = 0;
    static void idle() {}
    static void break_here() {}
    static uint32_t now() { return ticks; }
    static volatile brio::PanicRecord& panic_record() {
        static volatile brio::PanicRecord record{};
        return record;
    }
    static constexpr uint32_t ticks_per_second = 1000;
    static constexpr unsigned atomic_width = 4;
};
static_assert(brio::Platform<FakePlatform>);

/// A console idle from its `idle_after`-th ask (0: never).
struct FakeConsole {
    static inline uint32_t asks = 0;
    static inline uint32_t idle_after = 0;
    static bool tx_idle() { return idle_after != 0u && ++asks >= idle_after; }
    static void reset(uint32_t after) {
        asks = 0;
        idle_after = after;
    }
};

using TheWindow = brio::TimedWindow<FakeRuler, FakeConsole, FakePlatform>;

} // namespace

TEST_CASE("TimedWindow: a drained console and no tick is a quiet run") {
    FakeConsole::reset(3);
    FakePlatform::ticks = 100;
    const auto w = TheWindow::open();
    CHECK(w.drained());
    CHECK(w.state() == brio::WindowState::quiet);
    CHECK(w.quiet());
    CHECK(w.ticks() == 0);
}

TEST_CASE("TimedWindow: a tick inside the span lengthens the run") {
    FakeConsole::reset(1);
    FakePlatform::ticks = 7;
    const auto w = TheWindow::open();
    FakePlatform::ticks = 8;   // the span carried a tick
    CHECK(w.state() == brio::WindowState::lengthened);
    CHECK_FALSE(w.quiet());
    CHECK(w.ticks() == 1);
}

TEST_CASE("TimedWindow: a drain that ran out of budget is not judged, never quiet, though no tick landed") {
    FakeConsole::reset(0);   // never idle
    FakePlatform::ticks = 0;
    const auto w = TheWindow::open(1'000);
    CHECK_FALSE(w.drained());
    CHECK(w.ticks() == 0);
    CHECK(w.state() == brio::WindowState::not_judged);
    CHECK_FALSE(w.quiet());
}

TEST_CASE("TimedWindow: reopen drains again and restarts the witness") {
    FakeConsole::reset(0);
    FakePlatform::ticks = 0;
    auto w = TheWindow::open(500);
    CHECK(w.state() == brio::WindowState::not_judged);
    FakeConsole::reset(2);
    FakePlatform::ticks = 40;
    w.reopen();
    CHECK(w.state() == brio::WindowState::quiet);
    FakePlatform::ticks = 42;
    CHECK(w.ticks() == 2);
}

TEST_CASE("WindowTally: each run counted by its state, only the quiet ones judged") {
    brio::WindowTally tally;
    CHECK(tally.add(brio::WindowState::quiet));
    CHECK_FALSE(tally.add(brio::WindowState::lengthened));
    CHECK_FALSE(tally.add(brio::WindowState::not_judged));
    CHECK(tally.add(brio::WindowState::quiet));
    CHECK(tally.quiet == 2);
    CHECK(tally.lengthened == 1);
    CHECK(tally.not_judged == 1);
    brio::WindowTally full{.quiet = UINT16_MAX};
    (void)full.add(brio::WindowState::quiet);   // the count saturates
    CHECK(full.quiet == UINT16_MAX);
}

TEST_CASE("the header's TimedWindow excerpt, compiled: a quiet run judged with a typed verdict") {
    no_crumb();
    Capture::clear();
    Bench bench;
    FakeConsole::reset(1);
    FakePlatform::ticks = 0;
    const uint32_t bound = 100;
    auto w = brio::TimedWindow<FakeRuler, FakeConsole, FakePlatform>::open();
    const uint32_t t0 = FakeRuler::now();
    const uint32_t span = FakeRuler::now() - t0;
    const brio::WindowState state = w.state();
    if (state == brio::WindowState::quiet) {
        bench.at_most("the span", span, bound, "cycles");
    } else {
        brio::print(Capture{}, "  run not judged: ", span, " cycles", brio::crlf);
    }
    CHECK(Capture::text == "  PASS  the span = 48 cycles, bound <= 100\r\n");
}
