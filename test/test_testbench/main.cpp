// Host tests for util/testbench.hpp: the bench suite GRAMMAR, which is
// not decoration but the contract bin/brio parses. Every check
// here is about characters on the wire and about the counters behind
// them. Run with: ctest --preset host (or ctest --preset host -R <suite name>)

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <cstdint>
#include <regex>
#include <string>
#include <type_traits>

#include "util/testbench.hpp"

namespace {

// ---- a capture sink ---------------------------------------------------------
// A ByteSink is monostate (static write_byte), so the capture buffer is
// a static too; each test clears it first.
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

// The judge in bin/brio, verbatim: whatever the harness emits must
// still be read by THIS.
const std::regex summary_re(R"((\d+)\s+pass,\s*(\d+)\s+fail)");

/// The lines bench.py would keep: the ones that carry a summary.
std::string find_marked(const std::string& text, const std::string& marker) {
    size_t pos = 0;
    while (pos <= text.size()) {
        const size_t nl = text.find('\n', pos);
        const std::string line =
            text.substr(pos, (nl == std::string::npos ? text.size() : nl) - pos);
        if (line.find(marker) != std::string::npos &&
            std::regex_search(line, summary_re)) {
            return line;
        }
        if (nl == std::string::npos) {
            break;
        }
        pos = nl + 1;
    }
    return {};
}

bool contains(const std::string& text, const std::string& what) {
    return text.find(what) != std::string::npos;
}

// ---- the tests the bench drives ---------------------------------------------
// They are plain functions, so they reach the bench through a pointer.
// One bench instance per test case keeps them independent; the pointer
// below is what the free functions call into.
Bench* active = nullptr;
std::string order;                 ///< letters, in the order they ran

void ta() {
    order.push_back('a');
    active->verdict("alpha one", true);
    active->verdict("alpha two", true);
}
void tb() {
    order.push_back('b');
    active->verdict("beta one", true);
    active->verdict("beta two", false);
    active->verdict("beta three", true);
}
void tc() {
    order.push_back('c');
    active->verdict("gamma ", "with a runtime label", false);
}
void td() {
    order.push_back('d');
    active->verdict("delta only by name", true);
}

/// A bench with a..c in z and d by name only.
Bench make() {
    Bench b;
    REQUIRE(b.letter('a', "the first thing", ta));
    REQUIRE(b.letter('b', "the second thing", tb));
    REQUIRE(b.letter('c', "the third thing", tc));
    REQUIRE(b.letter('d', "the expensive thing", td, false));
    return b;
}

} // namespace

TEST_CASE("a verdict line is two spaces, PASS or FAIL, two spaces, the name") {
    Capture::clear();
    Bench b;
    active = &b;
    b.verdict("a thing that holds", true);
    b.verdict("a thing that does not", false);
    b.verdict("two ", "pieces", true);

    CHECK(Capture::text ==
          "  PASS  a thing that holds\r\n"
          "  FAIL  a thing that does not\r\n"
          "  PASS  two pieces\r\n");
    CHECK(b.passed() == 2);
    CHECK(b.failed() == 1);
}

TEST_CASE("one letter prints its title, its verdicts and its own tally") {
    Capture::clear();
    order.clear();
    Bench b = make();
    active = &b;

    const auto t = b.handle('b');
    REQUIRE(t.has_value());
    CHECK(t->pass == 2);
    CHECK(t->fail == 1);
    CHECK(order == "b");
    CHECK(Capture::text ==
          "-- [b] the second thing\r\n"
          "  PASS  beta one\r\n"
          "  FAIL  beta two\r\n"
          "  PASS  beta three\r\n"
          "  -> 2 pass, 1 fail\r\n"
          "\r\n");
}

TEST_CASE("the per-letter tally matches bench.py's summary regex") {
    Capture::clear();
    Bench b = make();
    active = &b;
    (void)b.handle('a');
    std::smatch m;
    REQUIRE(std::regex_search(Capture::text, m, summary_re));
    CHECK(m[1] == "2");
    CHECK(m[2] == "0");
}

TEST_CASE("counters are cleared at the start of every letter, never inherited") {
    Capture::clear();
    Bench b = make();
    active = &b;

    (void)b.handle('b');                       // 2 pass, 1 fail
    CHECK(b.passed() == 2);
    CHECK(b.failed() == 1);
    Capture::clear();
    const auto t = b.handle('a');              // 2 pass, 0 fail - not 4/1
    REQUIRE(t.has_value());
    CHECK(t->pass == 2);
    CHECK(t->fail == 0);
    CHECK(b.failed() == 0);
    CHECK(contains(Capture::text, "  -> 2 pass, 0 fail\r\n"));
    CHECK(!contains(Capture::text, "4 pass"));
}

TEST_CASE("the all-key runs every in_all letter in REGISTRATION order and "
          "closes with the ALL: line bench.py waits for") {
    Capture::clear();
    order.clear();
    Bench b = make();
    active = &b;

    const auto t = b.handle('z');
    REQUIRE(t.has_value());
    CHECK(order == "abc");                     // d is by name only
    CHECK(t->pass == 4);                       // 2 + 2 + 0
    CHECK(t->fail == 2);                       // 0 + 1 + 1

    // Each letter still closed with its own tally...
    CHECK(contains(Capture::text, "  -> 2 pass, 0 fail\r\n"));
    CHECK(contains(Capture::text, "  -> 2 pass, 1 fail\r\n"));
    CHECK(contains(Capture::text, "  -> 0 pass, 1 fail\r\n"));
    // ...and the run closed with the total, on a line bench.py picks by
    // its "ALL:" marker and parses with its own regex.
    const std::string marked = find_marked(Capture::text, "ALL:");
    CHECK(marked == "ALL: 4 pass, 2 fail\r");
    std::smatch m;
    REQUIRE(std::regex_search(marked, m, summary_re));
    CHECK(m[1] == "4");
    CHECK(m[2] == "2");
}

TEST_CASE("the all-key answers in upper case too, as every hand-written "
          "suite did") {
    Capture::clear();
    order.clear();
    Bench b = make();
    active = &b;
    const auto t = b.handle('Z');
    REQUIRE(t.has_value());
    CHECK(order == "abc");
    CHECK(contains(Capture::text, "ALL: 4 pass, 2 fail\r\n"));
}

TEST_CASE("a key the bench does not hold is answered by the bench, on the one line the "
          "judge reads; '?' by the menu; neither runs a letter") {
    Capture::clear();
    order.clear();
    Bench b = make();
    active = &b;

    CHECK(!b.handle('q').has_value());
    CHECK(Capture::text == "unknown letter (? for the menu)\r\n");
    Capture::clear();
    CHECK(!b.handle('?').has_value());
    CHECK(contains(Capture::text, "every letter above"));
    CHECK(order.empty());
}

TEST_CASE("registration refuses a duplicate key, the all-key, a null "
          "function and an overfull table") {
    Bench b = make();
    active = &b;
    CHECK(b.letter_count() == 4);
    CHECK(b.has_letter('a'));
    CHECK(!b.has_letter('q'));

    CHECK(!b.letter('a', "a second first thing", tb));   // duplicate
    CHECK(!b.letter('z', "the all-key itself", tb));     // collides with z
    CHECK(!b.letter('Z', "the all-key in caps", tb));
    CHECK(!b.letter('e', "no function", nullptr));
    CHECK(b.letter_count() == 4);                        // nothing was added

    // ...and the table is bounded by its template argument.
    brio::TestBench<Capture, 2> small;
    CHECK(small.letter('a', "one", ta));
    CHECK(small.letter('b', "two", tb));
    CHECK(!small.letter('c', "three", tc));
    CHECK(small.letter_count() == 2);
}

TEST_CASE("a refused registration leaves the original letter running") {
    Capture::clear();
    order.clear();
    Bench b = make();
    active = &b;
    CHECK(!b.letter('a', "an impostor", tb));
    (void)b.handle('a');
    CHECK(order == "a");                        // ta ran, not tb
    CHECK(contains(Capture::text, "-- [a] the first thing\r\n"));
}

TEST_CASE("a letter registration refused fails every run, by name included, and says so") {
    Capture::clear();
    order.clear();
    // Letters that judge nothing of their own (and touch no other bench):
    // every FAIL below is the refusal's.
    brio::TestBench<Capture, 2> small;
    REQUIRE(small.letter('a', "one", +[] { order.push_back('a'); }));
    REQUIRE(small.letter('b', "two", +[] { order.push_back('b'); }));
    CHECK(!small.letter('c', "three", tc));       // the table is full
    CHECK(!small.letter('a', "again", tb));       // the key is taken

    // The menu says it on its first line.
    small.menu();
    CHECK(Capture::text.rfind("  (a letter was refused at registration: see letter())\r\n", 0) == 0);

    // By name: the letter that did register runs, and its run fails on the
    // refusal, inside its own tally.
    Capture::clear();
    const auto one = small.handle('a');
    REQUIRE(one.has_value());
    CHECK(one->fail == 1);
    CHECK(contains(Capture::text, "  FAIL  a letter was refused at registration"));
    CHECK(find_marked(Capture::text, "-> ") != "");
    CHECK(contains(find_marked(Capture::text, "-> "), "1 fail"));

    // Under the all-key: each letter run fails once, and the run once more.
    Capture::clear();
    const auto all = small.handle('z');
    REQUIRE(all.has_value());
    CHECK(contains(Capture::text, "  FAIL  a letter was refused at registration"));
    CHECK(all->fail == 3);
    CHECK(contains(Capture::text, " fail\r\n"));

    // A half resumed after a reset, closed by hand through end_letter():
    // it fails on the refusal too.
    Capture::clear();
    small.reset_tally();
    small.verdict("the half after the reset", true);
    small.end_letter();
    CHECK(small.failed() == 1);
    CHECK(contains(Capture::text, "  FAIL  a letter was refused at registration"));
    CHECK(contains(find_marked(Capture::text, "-> "), "1 pass, 1 fail"));
}

TEST_CASE("a bench that refused nothing prints no such line") {
    Capture::clear();
    order.clear();
    Bench b = make();
    active = &b;
    (void)b.handle('z');
    (void)b.handle('a');
    b.menu();
    CHECK(!contains(Capture::text, "refused at registration"));
}

TEST_CASE("the menu lists every letter and marks the ones the all-key skips") {
    Capture::clear();
    Bench b = make();
    active = &b;
    b.menu();

    CHECK(contains(Capture::text, "  a  the first thing\r\n"));
    CHECK(contains(Capture::text, "  b  the second thing\r\n"));
    CHECK(contains(Capture::text, "  c  the third thing\r\n"));
    CHECK(contains(Capture::text,
                   "  d  the expensive thing   (by name only, not in z)\r\n"));
    CHECK(contains(Capture::text, "  z  every letter above\r\n"));
    // The menu says nothing that could be mistaken for a tally.
    CHECK(!std::regex_search(Capture::text, summary_re));
}

TEST_CASE("the prompt is exactly what bench.py waits for after the marker") {
    Capture::clear();
    Bench b;
    active = &b;
    b.prompt();
    CHECK(Capture::text == "> ");
}

TEST_CASE("a by-name letter runs when asked and is not counted in the "
          "all-key's total") {
    Capture::clear();
    order.clear();
    Bench b = make();
    active = &b;

    const auto t = b.handle('d');
    REQUIRE(t.has_value());
    CHECK(t->pass == 1);
    CHECK(t->fail == 0);
    CHECK(order == "d");
    CHECK(contains(Capture::text, "-- [d] the expensive thing\r\n"));
}

TEST_CASE("end_letter can be driven by hand, which is what a test that "
          "spans a reset needs") {
    Capture::clear();
    Bench b;
    active = &b;
    b.reset_tally();
    b.verdict("the half before the reset", true);
    b.verdict("the half after it", true);
    b.end_letter();
    CHECK(contains(Capture::text, "  -> 2 pass, 0 fail\r\n\r\n"));
    b.reset_tally();
    CHECK(b.passed() == 0);
    CHECK(b.failed() == 0);
}

TEST_CASE("an empty bench still closes an all-run with a well-formed line") {
    Capture::clear();
    Bench b;
    active = &b;
    const auto t = b.handle('z');
    REQUIRE(t.has_value());
    CHECK(t->pass == 0);
    CHECK(t->fail == 0);
    // An all-key with nothing to run says so before its ALL: line.
    CHECK(Capture::text == "!! EMPTY  key z runs no letter in this image\r\nALL: 0 pass, 0 fail\r\n");
    CHECK(!find_marked(Capture::text, "ALL:").empty());
}

TEST_CASE("a suite may name its own all-key") {
    Capture::clear();
    order.clear();
    brio::TestBench<Capture> b{'y'};
    active = &b;
    REQUIRE(b.letter('a', "the first thing", ta));
    CHECK(b.letter('z', "an ordinary z now", tb));

    (void)b.handle('y');
    CHECK(order == "ab");                     // ta then tb, in registration order
    CHECK(contains(Capture::text, "ALL: 4 pass, 1 fail\r\n"));

    // The all-key itself is refused as a letter, like any other refusal.
    brio::TestBench<Capture> refused{'y'};
    CHECK(!refused.letter('y', "the all-key", tb));
}

// ---- the second set ----------------------------------------------------------
// A bench with a second all-key: the single-board letters under z, the
// two-board ones under the second key, each set closed by its own ALL:.

namespace {

using TwoKey = brio::TwoKeyTestBench<Capture, 'y'>;
TwoKey* active2 = nullptr;

void t2a() {
    order.push_back('a');
    active2->verdict("single one", true);
}
void t2b() {
    order.push_back('b');
    active2->verdict("single two", false);
}
void t2j() {
    order.push_back('j');
    active2->verdict("peer one", true);
    active2->verdict("peer two", true);
}
void t2k() {
    order.push_back('k');
    active2->verdict("peer three", false);
}
void t_nothing() { order.push_back('n'); }
void t2v() {
    order.push_back('v');
    active2->verdict("by name", true);
}

/// The peer proof make_two() names: whether the peer answers, counted.
bool peer_there = true;
int proofs_run = 0;
bool proof() {
    ++proofs_run;
    return peer_there;
}

/// a, b in z; j, k in y, registered interleaved; v by name only; the
/// second set's peer proved on "the test wire".
TwoKey make_two() {
    peer_there = true;
    proofs_run = 0;
    TwoKey b;
    b.peer_proof(proof, "the test wire");
    REQUIRE(b.letter('a', "single a", t2a));
    REQUIRE(b.second_letter('j', "peer j", t2j));
    REQUIRE(b.letter('b', "single b", t2b));
    REQUIRE(b.second_letter('k', "peer k", t2k));
    REQUIRE(b.letter('v', "by name v", t2v, false));
    return b;
}

} // namespace

TEST_CASE("a bench without a second set pays nothing for the possibility") {
    // The empty member of the default bench: its size is that of the same
    // table with no mask at all, which the explicit NUL argument spells.
    static_assert(sizeof(brio::TestBench<Capture>) == sizeof(brio::TestBench<Capture, 24, '\0'>));
    // The second set's mask is a member of its own; on this host the
    // object's padding to a pointer's alignment may absorb its four bytes.
    static_assert(sizeof(brio::TestBench<Capture>) <= sizeof(brio::TwoKeyTestBench<Capture, 'y'>));
    CHECK(true);
}

TEST_CASE("the first all-key runs its own set alone, the second never") {
    Capture::clear();
    order.clear();
    TwoKey b = make_two();
    active2 = &b;
    const auto t = b.handle('z');
    REQUIRE(t.has_value());
    CHECK(order == "ab");
    CHECK(t->pass == 1);
    CHECK(t->fail == 1);
    CHECK(find_marked(Capture::text, "ALL:") == "ALL: 1 pass, 1 fail\r");
}

TEST_CASE("the second all-key runs its set alone, in registration order, "
          "and closes with an ALL: line of its own") {
    Capture::clear();
    order.clear();
    TwoKey b = make_two();
    active2 = &b;
    const auto t = b.handle('y');
    REQUIRE(t.has_value());
    CHECK(order == "jk");
    // Each letter proves its peer first, on a line no tally counts: the
    // counts are the letters' own verdicts.
    CHECK(t->pass == 2);
    CHECK(t->fail == 1);
    CHECK(proofs_run == 2);
    CHECK(contains(Capture::text, "-- [j] peer j\r\n  the peer answered on the test wire\r\n  PASS  peer one\r\n"));
    CHECK(contains(Capture::text, "  -> 2 pass, 0 fail\r\n"));
    CHECK(contains(Capture::text, "  -> 0 pass, 1 fail\r\n"));
    const std::string marked = find_marked(Capture::text, "ALL:");
    CHECK(marked == "ALL: 2 pass, 1 fail\r");
    std::smatch m;
    REQUIRE(std::regex_search(marked, m, summary_re));
    CHECK(m[1] == "2");

    Capture::clear();
    order.clear();
    REQUIRE(b.handle('Y').has_value());       // a lower-case key answers in caps too
    CHECK(order == "jk");
}

TEST_CASE("a second-set letter and a by-name letter each run by name") {
    Capture::clear();
    order.clear();
    TwoKey b = make_two();
    active2 = &b;
    const auto t = b.handle('k');
    REQUIRE(t.has_value());
    CHECK(t->fail == 1);
    CHECK(proofs_run == 1);             // by name, the second set's letter proves too
    (void)b.handle('v');
    CHECK(proofs_run == 1);             // a by-name letter outside the set does not
    CHECK(order == "kv");
    CHECK(Capture::text.find("ALL:") == std::string::npos);
}

TEST_CASE("a peer that does not answer fails each second-set letter on one verdict, "
          "its body not run, and the first set never asks") {
    Capture::clear();
    order.clear();
    TwoKey b = make_two();
    active2 = &b;
    peer_there = false;
    const auto t = b.handle('y');
    REQUIRE(t.has_value());
    CHECK(order.empty());
    CHECK(t->pass == 0);
    CHECK(t->fail == 2);
    CHECK(contains(Capture::text, "-- [j] peer j\r\n  FAIL  no peer answered on the test wire\r\n"
                                  "  -> 0 pass, 1 fail\r\n"));
    // A dark far end costs the run one proof: the next letter fails on it at
    // once, its own failing verdict naming the wire.
    CHECK(proofs_run == 1);
    CHECK(contains(Capture::text, "-- [k] peer k\r\n  FAIL  no peer answered on the test wire (silent earlier in "
                                  "this run)\r\n  -> 0 pass, 1 fail\r\n"));
    CHECK(find_marked(Capture::text, "ALL:") == "ALL: 0 pass, 2 fail\r");

    // A by-name run asks again, and so does the next run of the set.
    Capture::clear();
    proofs_run = 0;
    REQUIRE(b.handle('k').has_value());
    CHECK(proofs_run == 1);
    peer_there = true;
    REQUIRE(b.handle('y').has_value());
    CHECK(proofs_run == 3);
    CHECK(order == "jk");
    order.clear();
    peer_there = false;

    Capture::clear();
    proofs_run = 0;
    REQUIRE(b.handle('z').has_value());
    CHECK(proofs_run == 0);
    CHECK(order == "ab");
}

TEST_CASE("a second set with no proof named fails its letters, saying so") {
    Capture::clear();
    order.clear();
    TwoKey b;
    active2 = &b;
    REQUIRE(b.second_letter('j', "peer j", t2j));
    const auto t = b.handle('j');
    REQUIRE(t.has_value());
    CHECK(order.empty());
    CHECK(t->fail == 1);
    CHECK(contains(Capture::text, "  FAIL  no peer answered on \r\n"));
}

TEST_CASE("a bench with no second key holds a second-set letter by name alone") {
    // On the host the image carries every key: the letter is registered by
    // name, the first all-key never runs it, and peer_proof() does nothing.
    Capture::clear();
    order.clear();
    brio::TestBench<Capture> one;
    active2 = nullptr;
    one.peer_proof(proof, "the test wire");
    CHECK(one.second_letter('k', "peer k", t2v));
    CHECK(one.letter_count() == 1);
    REQUIRE(one.handle('z').has_value());
    CHECK(order.empty());
    // The first all-key holds no letter here, and says so in words.
    CHECK(contains(Capture::text, "!! EMPTY  key z runs no letter in this image\r\nALL: 0 pass, 0 fail\r\n"));
}

TEST_CASE("an all-key whose set holds letters prints no EMPTY line") {
    Capture::clear();
    order.clear();
    TwoKey b = make_two();
    active2 = &b;
    REQUIRE(b.handle('z').has_value());
    REQUIRE(b.handle('y').has_value());
    CHECK(Capture::text.find("!! EMPTY") == std::string::npos);
}

TEST_CASE("a two-board letter whose body judges nothing still tallies nothing: the proof "
          "counts no verdict") {
    Capture::clear();
    TwoKey b;
    active2 = &b;
    peer_there = true;
    b.peer_proof(proof, "the test wire");
    REQUIRE(b.second_letter('j', "judges nothing", t_nothing));
    const auto t = b.handle('j');
    REQUIRE(t.has_value());
    CHECK(t->pass == 0);
    CHECK(t->fail == 0);
    CHECK(contains(Capture::text, "  the peer answered on the test wire\r\n  -> 0 pass, 0 fail\r\n"));
}

TEST_CASE("a closing letter runs last in both sets and is never proved") {
    Capture::clear();
    order.clear();
    TwoKey b = make_two();
    active2 = &b;
    REQUIRE(b.closing_letter('i', "dark", t2a));
    peer_there = false;
    REQUIRE(b.handle('y').has_value());
    CHECK(order == "a");                      // j and k fail on the proof; i runs, unproved
    CHECK(contains(Capture::text, "-- [i] dark\r\n  PASS  single one\r\n"));
    order.clear();
    REQUIRE(b.handle('z').has_value());
    CHECK(order == "aba");
    Capture::clear();
    b.menu();
    CHECK(contains(Capture::text, "  i  dark   (in z, and last in y)\r\n"));
}

TEST_CASE("the second key of a split image: none for a group of one or a group without the "
          "set's letters, the upper-case marker not counted") {
    static_assert(brio::second_key_in(nullptr, "jk", 'y') == 'y');
    static_assert(brio::second_key_in("ajk", "jk", 'y') == 'y');
    static_assert(brio::second_key_in("ab", "jk", 'y') == '\0');
    static_assert(brio::second_key_in("j", "jk", 'y') == '\0');
    static_assert(brio::second_key_in("j.", "jk", 'y') == '\0');
    static_assert(brio::second_key_in("jK.", "jK", 'y') == 'y');
    CHECK(true);
}

TEST_CASE("peer() inside a letter: silence a failing verdict, never a skip; an answer a line "
          "no tally counts") {
    Capture::clear();
    brio::TestBench<Capture> one;
    peer_there = false;
    CHECK(!one.peer(proof, "another wire"));
    peer_there = true;
    CHECK(one.peer(proof, "another wire"));
    CHECK(contains(Capture::text, "  FAIL  no peer answered on another wire\r\n"
                                  "  the peer answered on another wire\r\n"));
    CHECK(one.passed() == 0);
    CHECK(one.failed() == 1);
    CHECK(one.skipped() == 0);
    // Asked again inside a pass: an answer prints nothing.
    Capture::clear();
    CHECK(one.peer(proof, "another wire", false));
    CHECK(Capture::text.empty());
}

TEST_CASE("the menu marks the second set and names its key") {
    Capture::clear();
    TwoKey b = make_two();
    active2 = &b;
    b.menu();
    CHECK(contains(Capture::text, "  a  single a\r\n"));
    CHECK(contains(Capture::text, "  j  peer j   (in y, not in z)\r\n"));
    CHECK(contains(Capture::text, "  v  by name v   (by name only, not in z)\r\n"));
    CHECK(contains(Capture::text, "  z  every letter above\r\n"));
    CHECK(contains(Capture::text, "  y  every letter marked in y\r\n"));
    CHECK(!std::regex_search(Capture::text, summary_re));
}

TEST_CASE("registration refuses the second all-key in either case and a key "
          "taken by the other set") {
    TwoKey b = make_two();
    active2 = &b;
    CHECK(!b.letter('y', "the second key", t2a));
    CHECK(!b.second_letter('Y', "the second key in caps", t2a));
    CHECK(!b.second_letter('a', "a first-set key", t2a));
    CHECK(!b.letter('j', "a second-set key", t2a));
    CHECK(!b.second_letter('z', "the first key", t2a));
    CHECK(b.letter_count() == 5);

    // An upper-case second key leaves its lower case free.
    brio::TwoKeyTestBench<Capture, 'Y'> upper;
    active2 = nullptr;
    CHECK(upper.letter('y', "an ordinary y", t2a));
    CHECK(upper.second_letter('j', "peer j", t2j));
    CHECK(!upper.letter('Y', "the key itself", t2a));
}

// ---- a second set past 32 letters ---------------------------------------------
// The mask is a bit per registered letter: 32 bits while the table fits
// them, 64 beyond - so a full bench's second set still reaches its last
// letters, and a bench of 32 or fewer pays nothing for the possibility.

namespace {

using Wide = brio::TwoKeyTestBench<Capture, 'y', 40>;
Wide* active_wide = nullptr;

void tw_first() {
    order.push_back('f');
    active_wide->verdict("first-set letter", true);
}
void tw_second() {
    order.push_back('s');
    active_wide->verdict("second-set letter", true);
}

} // namespace

TEST_CASE("a second set past 32 registered letters runs its late letters under its key") {
    static_assert(std::is_same_v<brio::TwoKeyTestBench<Capture, 'y', 32>::SecondMask, uint32_t>);
    static_assert(std::is_same_v<brio::TwoKeyTestBench<Capture, 'y', 33>::SecondMask, uint64_t>);
    static_assert(std::is_same_v<Wide::SecondMask, uint64_t>);
    // The first 34 keys go to the first set (lower-case letters but the
    // two all-keys, then upper case), the next six to the second: the
    // second set's letters sit at table positions 34..39, past a 32-bit
    // mask.
    constexpr const char keys[] = "abcdefghijklmnopqrstuvwxABCDEFGHIJKLMNOPQRSTUVWX";
    Capture::clear();
    order.clear();
    Wide b;
    active_wide = &b;
    peer_there = true;
    b.peer_proof(proof, "the test wire");
    uint8_t i = 0;
    for (; i < 34; ++i) {
        REQUIRE(b.letter(keys[i], "first", tw_first));
    }
    for (; i < 40; ++i) {
        REQUIRE(b.second_letter(keys[i], "second", tw_second));
    }
    CHECK(b.letter_count() == 40);

    const auto t2 = b.handle('y');
    REQUIRE(t2.has_value());
    CHECK(order == "ssssss");
    CHECK(t2->pass == 6);               // the letters' own verdicts; the proofs count none
    CHECK(find_marked(Capture::text, "ALL:") == "ALL: 6 pass, 0 fail\r");

    Capture::clear();
    order.clear();
    const auto t1 = b.handle('z');
    REQUIRE(t1.has_value());
    CHECK(order == std::string(34, 'f'));
    CHECK(t1->pass == 34);
}

// ---- the group selection ----------------------------------------------------
// A split part's build names one group's keys; the selection must carry a
// key the group names and drop one it does not - a digit key (a second
// set's) as well as a letter, or a two-board set rides in every group image.

TEST_CASE("a selection carries the letters and the digits it names, and no others") {
    constexpr const char* g1 = "abcdefghij";
    constexpr const char* g3 = "123456789";
    static_assert(brio::selection_carries(g1, 'a') && brio::selection_carries(g1, 'j'));
    static_assert(!brio::selection_carries(g1, 'k'));
    static_assert(!brio::selection_carries(g1, '1'), "a letter group does not carry a digit key");
    static_assert(brio::selection_carries(g3, '1') && brio::selection_carries(g3, '9'));
    static_assert(!brio::selection_carries(g3, '0'));
    static_assert(!brio::selection_carries(g3, 'a'), "a digit group does not carry a letter key");
    CHECK(brio::selection_carries("ab12", '2'));
    CHECK(!brio::selection_carries("ab12", '3'));
}

TEST_CASE("a selection that names an upper-case key gates them all; one that names none carries them all") {
    // A line that partitions only the lower-case letters and the digits:
    // each of its groups carries every upper-case key.
    static_assert(brio::selection_carries("abcdefghij", 'I') && brio::selection_carries("123", 'B'));
    static_assert(brio::upper_mask_of("abc123") == 0x03FFFFFFUL);
    // A line that names upper-case keys: a group carries the ones it names
    // and no other, and its lower-case and digit keys as before.
    constexpr const char* g1 = "abcIT";
    constexpr const char* g2 = "jkB";
    static_assert(brio::selection_carries(g1, 'I') && brio::selection_carries(g1, 'T'));
    static_assert(!brio::selection_carries(g1, 'B'));
    static_assert(brio::selection_carries(g2, 'B') && !brio::selection_carries(g2, 'I'));
    static_assert(brio::selection_carries(g1, 'a') && !brio::selection_carries(g1, 'j'));
    static_assert(!brio::selection_carries(g2, '1') && brio::selection_carries(g2, '#'));
    static_assert(brio::upper_mask_of(g1) == ((1UL << ('I' - 'A')) | (1UL << ('T' - 'A'))));
    CHECK(brio::selection_carries("xyzW", 'W'));
    CHECK(!brio::selection_carries("xyzW", 'V'));
}

TEST_CASE("the '.' marker: a group of a line that names upper-case keys carries only those it names, none included") {
    // The split build marks every group of such a line (each project's
    // CMakeLists.txt), so a group naming NO upper-case key carries none.
    constexpr const char* g1 = "abcIT.";
    constexpr const char* g2 = "jkl.";
    constexpr const char* g3 = "rsB.";
    static_assert(brio::upper_mask_of(g2) == 0u);
    static_assert(!brio::selection_carries(g2, 'I') && !brio::selection_carries(g2, 'B'));
    static_assert(brio::selection_carries(g2, 'j') && !brio::selection_carries(g2, 'a'));
    static_assert(brio::selection_carries(g1, 'I') && !brio::selection_carries(g1, 'B'));
    static_assert(brio::selection_carries(g3, 'B') && !brio::selection_carries(g3, 'T'));
    // The marker is no key: an unmarked group still carries every upper-case one.
    static_assert(brio::upper_mask_of("jkl") == 0x03FFFFFFUL);
    CHECK(!brio::selection_carries("jkl.", 'T'));
}

TEST_CASE("no selection carries every key, and a key that is neither letter nor digit is always carried") {
    static_assert(brio::selection_carries(nullptr, 'z') && brio::selection_carries(nullptr, '0') &&
                  brio::selection_carries(nullptr, '9'));
    static_assert(brio::letter_mask_of(nullptr) == 0x03FFFFFFUL && brio::digit_mask_of(nullptr) == 0x03FFu);
    static_assert(brio::selection_carries("abc", 'T') && brio::selection_carries("123", '#'));
    static_assert(brio::upper_mask_of(nullptr) == 0x03FFFFFFUL);
    // This test binary names no selection: the image carries everything.
    CHECK(brio::test_letter_carried('a'));
    CHECK(brio::test_letter_carried('7'));
}
