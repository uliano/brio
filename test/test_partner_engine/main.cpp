// The partner's grammar (test/partner/command.hpp), its engine and its watch
// (test/partner/partner.hpp) on a PC: lines in, answers out, and what the nets
// of the PIO's model do meanwhile. What a role does once armed is judged by
// the roles' own tests; here it is judged that a line arms the role it says,
// with the numbers it says, and that every way out lets go of every net.

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include <algorithm>
#include <fstream>
#include <map>
#include <string>
#include <vector>

#include "partner/partner.hpp"
#include "test_partner/bench.hpp"
#include "test_partner/house.hpp"

using namespace brio;
using namespace partner;

// =============================================================================
// The grammar
// =============================================================================

namespace {
/// What a keeper makes of a text: its lines, "?" for a spoiled one.
std::vector<std::string> kept(std::string_view text) {
    LineKeeper k{};
    std::vector<std::string> v;
    for (const char c : text) {
        switch (k.feed(static_cast<uint8_t>(c))) {
            case LineKeeper::Took::line: v.emplace_back(k.line()); break;
            case LineKeeper::Took::spoiled: v.emplace_back("?"); break;
            case LineKeeper::Took::nothing: break;
        }
    }
    return v;
}
using Lines = std::vector<std::string>;
std::string problem(std::string_view line) {
    Command c{};
    const Problem p = parse(line, c);
    return p ? std::string(p.field) + "|" + p.why : "";
}
} // namespace

TEST_CASE("the lines of a wire: only those with @ in the first column, every end of line, nothing too long") {
    CHECK(kept("@ping\n") == Lines{"@ping"});
    CHECK(kept("@ping\r\n@a\r\r\n@b") == Lines{"@ping", "@a"});
    CHECK(kept("> @ping\nPASS @x\n  @y\n@z\n") == Lines{"@z"});
    CHECK(kept("\n\n\r@\n") == Lines{"@"});
    const std::string longest = "@" + std::string(line_most - 1u, 'x');
    CHECK(kept(longest + "\n@a\n") == Lines{longest, "@a"});
    CHECK(kept(longest + "y\n@a\n") == Lines{"?", "@a"});
    CHECK(kept(longest + std::string(70'000, 'y') + "\n@a\n") == Lines{"?", "@a"});
    CHECK(kept("@a\x01" "b\n@b\n") == Lines{"?", "@b"});
    CHECK(kept("@a\xC3\xA8\n@b\n") == Lines{"?", "@b"});
    CHECK(kept(std::string("@a\0b\n@c\n", 8)) == Lines{"?", "@c"});
    CHECK(kept("noise\x01\xFF@a\n@c\n") == Lines{"@c"});                  // what is no line of its own is no fault of it
}

TEST_CASE("a line into a verb and its fields, and what is wrong with the others") {
    Command c{};
    REQUIRE(!parse("@uart-tx  net=tx_rx   baud=9600 ", c));
    CHECK(c.verb == "uart-tx");
    REQUIRE(c.count == 2);
    CHECK(c.fields[0].name == "net");
    CHECK(c.fields[0].value == "tx_rx");
    CHECK(c.find("baud") == "9600");
    CHECK(!c.find("bau"));
    CHECK(!c.find("baud9"));
    REQUIRE(!parse("@no sck is the wave's = 3", c));
    CHECK(c.verb == "no");
    CHECK(c.rest == "sck is the wave's = 3");
    CHECK(c.count == 0);
    REQUIRE(!parse("@ok a=b=c", c));                                      // a value may have any character but a space
    CHECK(c.find("a") == "b=c");

    CHECK(problem("") == "|no line of the partner's");
    CHECK(problem("ping") == "|no line of the partner's");
    CHECK(problem("@") == "|no verb after the @");
    CHECK(problem("@ ping") == "|no verb after the @");
    CHECK(problem("@Ping") == "|no verb after the @");
    CHECK(problem("@ping!") == "|no verb after the @");
    CHECK(problem("@a b") == "b|a field is name=value");
    CHECK(problem("@a b c=1") == "b|a field is name=value");
    CHECK(problem("@a =1") == "|a field is name=value");
    CHECK(problem("@a b=") == "b|no value");
    CHECK(problem("@a b= c=1") == "b|no value");
    CHECK(problem("@a b=1 c=2 b=3") == "b|twice on one line");
    std::string many = "@a";
    for (char n = 'a'; n < 'a' + Command::most_fields; ++n) {
        many += std::string(" ") + n + "=1";
    }
    CHECK(problem(many) == "");
    CHECK(problem(many + " z=1") == "z|too many fields");
}

TEST_CASE("texts into numbers, nets and edges") {
    CHECK(number_of("0") == 0u);
    CHECK(number_of("18446744073709551615") == ~uint64_t{0});
    CHECK(!number_of("18446744073709551616"));
    CHECK(!number_of("99999999999999999999999"));
    CHECK(number_of("0xfF") == 255u);
    CHECK(number_of("0xffffffffffffffff") == ~uint64_t{0});
    CHECK(!number_of("0x10000000000000000"));
    for (const char* bad : {"", "0x", "-1", "+1", "1 ", "1.5", "a", "0xg", "1e3", "0X1", "1_000"}) {
        CAPTURE(bad);
        CHECK(!number_of(bad));
    }
    for (uint8_t i = 0; i < net_count; ++i) {
        const Net n = static_cast<Net>(i);
        CHECK(net_of(name_of(n)) == n);
        const auto up = edge_of(std::string(name_of(n)) + "+");
        const auto down = edge_of(std::string(name_of(n)) + "-");
        REQUIRE(up);
        REQUIRE(down);
        CHECK((up->net == n && up->rising));
        CHECK((down->net == n && !down->rising));
    }
    for (const char* bad : {"", "+", "sck", "SCK+", "sck=", "sck++", "tx-rx+", " sck+"}) {
        CAPTURE(bad);
        CHECK(!edge_of(bad));
    }
}

TEST_CASE("the fields read by name: defaults, bounds, and the first thing wrong") {
    const auto wrong = [](std::string_view line, auto read) {
        Command c{};
        REQUIRE(!parse(line, c));
        Reading r{c};
        read(r);
        const Problem p = r.wrong();
        return p ? std::string(p.field) + "|" + p.why : std::string{};
    };
    const auto n = [](Reading& r) { CHECK(r.number("n", 7, 3, 9) >= 3u); };
    CHECK(wrong("@a", n) == "");
    CHECK(wrong("@a n=3", n) == "");
    CHECK(wrong("@a n=9", n) == "");
    CHECK(wrong("@a n=2", n) == "n|too small");
    CHECK(wrong("@a n=10", n) == "n|too large");
    CHECK(wrong("@a n=x", n) == "n|not a number");
    CHECK(wrong("@a m=3", n) == "m|no such field");
    CHECK(wrong("@a n=3 m=3 l=4", n) == "m|no such field");
    CHECK(wrong("@a m=3 n=x", n) == "n|not a number");                    // what was read comes before what was not
    CHECK(wrong("@a", [](Reading& r) { (void)r.number("n", {}, 0, 9); }) == "n|missing");
    CHECK(wrong("@a", [](Reading& r) { CHECK(r.number("n", 7, 0, 9) == 7u); }) == "");
    CHECK(wrong("@a", [](Reading& r) { CHECK(r.net("n", Net::sda) == Net::sda); }) == "");
    CHECK(wrong("@a", [](Reading& r) { (void)r.net("n"); }) == "n|missing");
    CHECK(wrong("@a n=foo", [](Reading& r) { (void)r.net("n", Net::sda); }) == "n|no net has this name");
    CHECK(wrong("@a", [](Reading& r) { CHECK(!r.edge("n")); }) == "");
    CHECK(wrong("@a", [](Reading& r) { CHECK(!r.edge("n", true)); }) == "n|missing");
    CHECK(wrong("@a n=sck", [](Reading& r) { CHECK(!r.edge("n")); }) == "n|an edge is a net and + or -");
    CHECK(wrong("@a n=2", [](Reading& r) { (void)r.flag("n"); }) == "n|too large");
    CHECK(wrong("@a", [](Reading& r) { CHECK(!r.flag("n")); }) == "");
    CHECK(wrong("@a", [](Reading& r) { (void)r.flag("n", std::nullopt); }) == "n|missing");
    constexpr std::array<std::string_view, 2> words{"yes", "no"};
    CHECK(wrong("@a n=no", [&](Reading& r) { CHECK(r.choice("n", words, 0) == 1u); }) == "");
    CHECK(wrong("@a n=si", [&](Reading& r) { CHECK(r.choice("n", words, 1) == 1u); }) == "n|not one of its words");
    std::array<uint32_t, 3> v{};
    CHECK(wrong("@a n=1ff,0,A5", [&](Reading& r) { CHECK(r.list("n", v, 0x1FF) == 3u); }) == "");
    CHECK(v == std::array<uint32_t, 3>{0x1FF, 0, 0xA5});
    CHECK(wrong("@a", [&](Reading& r) { CHECK(r.list("n", v, 0x1FF) == 0u); }) == "");
    CHECK(wrong("@a n=200", [&](Reading& r) { (void)r.list("n", v, 0x1FF); }) == "n|a value too large");
    CHECK(wrong("@a n=1,2,3,4", [&](Reading& r) { (void)r.list("n", v, 0x1FF); }) == "n|too long");
    for (const char* bad : {"@a n=1,", "@a n=,1", "@a n=1,,2", "@a n=1;2", "@a n=0x1", "@a n=g"}) {
        CAPTURE(bad);
        CHECK(wrong(bad, [&](Reading& r) { (void)r.list("n", v, 0x1FF); }) == "n|a list is hexadecimal numbers between commas");
    }
}

TEST_CASE("an answer: its numbers, and what does not fit left out whole") {
    Answer a{};
    a.ok().field("x", 0u).field("y", ~uint64_t{0}).hex("z", 0xA5).field("w", "word");
    CHECK(a.text() == "@ok x=0 y=18446744073709551615 z=000000a5 w=word");
    CHECK(a.whole());
    a.no("because", " of ", "that");
    CHECK(a.text() == "@no because of that");
    a.no(Problem{"too large", "n"});
    CHECK(a.text() == "@no n: too large");
    a.no(Problem{"no verb"});
    CHECK(a.text() == "@no no verb");
    a.clear();
    a.put(std::string(line_most - 2u, 'x'));
    CHECK(a.room() == 2u);
    a.put("abc");
    CHECK_FALSE(a.whole());
    CHECK(a.text().size() == line_most - 2u);
    a.put("ab");
    CHECK(a.text().size() == line_most);
    a.ok();
    CHECK(a.whole());
    // What one end writes the other reads.
    a.ok().field("role", "wave").field("for", 2'000u);
    Command c{};
    REQUIRE(!parse(a.text(), c));
    CHECK(c.verb == "ok");
    CHECK(c.find("for") == "2000");
}

TEST_CASE("the pattern and the sum: no value like its neighbour, no order like another") {
    for (const uint8_t bits : {5, 8, 9, 16, 32}) {
        uint32_t same = 0;
        for (uint32_t i = 0; i < 256u; ++i) {
            const uint32_t v = pattern(3, i, bits);
            CHECK((bits == 32 || v < (1ull << bits)));
            same += v == pattern(3, i + 1u, bits) || v == pattern(4, i, bits) ? 1u : 0u;
        }
        CHECK(same <= 256u * 2u * 2u / (1u << std::min<uint8_t>(bits, 9)));
    }
    const auto sum = [](std::initializer_list<uint32_t> v) {
        Sum s{};
        for (const uint32_t x : v) {
            s.add(x);
        }
        return s.value;
    };
    CHECK(sum({}) == 0x811C9DC5u);                                        // FNV-1a's own figures
    CHECK(sum({0x6261'6F66u}) == [] {                                     // "foab"
        uint32_t h = 0x811C9DC5u;
        for (const char ch : {'f', 'o', 'a', 'b'}) {
            h = (h ^ static_cast<uint8_t>(ch)) * 0x01000193u;
        }
        return h;
    }());
    CHECK(sum({1, 2}) != sum({2, 1}));
    CHECK(sum({0}) != sum({0, 0}));
}

// =============================================================================
// The engine: what a line does to the nets
// =============================================================================

namespace {

/// A recording's words, each look at one counted.
struct Counted {
    std::span<const uint32_t> words{};
    static inline uint64_t looks = 0;

    struct Step {
        const uint32_t* at;
        uint32_t operator*() const {
            ++looks;
            return *at;
        }
        Step& operator++() {
            ++at;
            return *this;
        }
        bool operator==(const Step&) const = default;
    };
    Step begin() const { return {words.data()}; }
    Step end() const { return {words.data() + words.size()}; }
};
constexpr uint32_t record_words = 4096;
using P = partner::Partner<Board, SimHouse, record_words, Counted>;

/// The partner up beside a powered board with a PC on the link.
void up(const SimPioPace& pace = {}) {
    power(pace);
    SimHouse::reset();
    P::begin();
}
std::string say(std::string_view line, bool from_board = false) {
    Answer a{};
    P::command(line, a, from_board);
    CHECK(a.text().size() <= line_most);
    return std::string(a.text());
}
bool ok(std::string_view line) {
    const std::string a = say(line);
    INFO(line << " -> " << a);
    const bool good = a.starts_with("@ok");
    CHECK(good);
    return good;
}
/// The fields of an answer.
std::map<std::string, std::string> fields(std::string_view answer) {
    std::map<std::string, std::string> m;
    Command c{};
    REQUIRE(!parse(answer, c));
    for (uint8_t i = 0; i < c.count; ++i) {
        m[std::string(c.fields[i].name)] = std::string(c.fields[i].value);
    }
    return m;
}
std::string field(std::string_view line, const std::string& name) {
    const std::string a = say(line);
    const auto m = fields(a);
    INFO(line << " -> " << a);
    CHECK(m.contains(name));
    return m.contains(name) ? m.at(name) : "";
}
/// Every arming command, one line each, all of them right.
struct Arming {
    std::string line;
    std::string role;
    std::vector<Net> drives;
};
const std::vector<Arming>& armings() {
    static const std::vector<Arming> v{
        {"@record", "record", {}},
        {"@fault watch=sck+ hold=nss level=0 time=1000", "fault", {Net::nss}},
        {"@stretch frame=0 bit=8 time=1000", "fault", {Net::scl}},
        {"@wave net=rdy hz=1000000 pulses=0", "wave", {Net::rdy}},
        {"@quadrature steps=4 step=1000 after=nss+", "quadrature", {Net::miso, Net::mosi}},
        {"@uart-tx data=55 after=nss+", "uart-tx", {Net::tx_rx}},
        {"@uart-rx n=4", "uart-rx", {}},
        {"@spi-client data=1,2", "spi-client", {Net::miso}},
        {"@spi-host data=1,2 after=rdy+", "spi-host", {Net::sck, Net::mosi, Net::nss}},
        {"@i2c-ear", "i2c-ear", {}},
        {"@i2c-target address=0x42", "i2c-target", {Net::sda}},
        {"@i2c-host address=0x42 after=rdy+", "i2c-host", {Net::scl, Net::sda}},
        {"@drive net=cts_rts level=1", "level", {Net::cts_rts}},
        {"@pull net=cts_rts up=1", "level", {Net::cts_rts}},
    };
    return v;
}

} // namespace

TEST_CASE("every command arms its role, names it, and takes its nets and no other") {
    for (const Arming& c : armings()) {
        up();
        CAPTURE(c.line);
        CHECK_FALSE(P::armed());
        const auto m = fields(say(c.line));
        REQUIRE(m.contains("role"));
        CHECK(m.at("role") == c.role);
        CHECK(m.at("for") == "2000000000");
        CHECK(P::armed());
        for (uint8_t i = 0; i < net_count; ++i) {
            const Net n = static_cast<Net>(i);
            CHECK(Nets<Board>::free(n) == (std::ranges::find(c.drives, n) == c.drives.end()));
        }
        CHECK(field("@report role=" + c.role, "armed") == "1");
        CHECK(ok("@release role=" + c.role));
        CHECK_FALSE(P::armed());
        CHECK(let_go());
        CHECK(field("@report role=" + c.role, "ended") == "asked");
        clean();
    }
}

TEST_CASE("a role that holds a net waits for the supply and lets go when it falls; one that only listens does neither") {
    for (const Arming& c : armings()) {
        CAPTURE(c.line);
        const bool listens = c.drives.empty();
        up();
        SimHouse::mv = 0;
        const std::string a = say(c.line);
        CHECK((listens ? a.starts_with("@ok") : a == "@no no supply is seen at the board"));
        P::poll();
        CHECK(P::armed() == listens);
        CHECK(let_go());
        SimHouse::mv = supply_seen_mv - 1u;
        CHECK(say(c.line).starts_with(listens ? "@ok" : "@no no supply"));
        SimHouse::mv = supply_seen_mv;
        CHECK(ok(c.line));
        SimHouse::mv = supply_lost_mv;                                    // a dip that is none
        P::poll();
        CHECK(P::armed());
        SimHouse::mv = supply_lost_mv - 1u;
        P::poll();
        CHECK(P::armed() == listens);
        CHECK(let_go());
        SimHouse::mv = supply_seen_mv - 1u;                               // not back yet
        P::poll();
        if (listens) {
            CHECK(field("@report role=" + c.role, "armed") == "1");
            // Its time, the link and a release end it, supply or none.
            SimHouse::pass(2'000'000);
            P::poll();
            CHECK(field("@report role=" + c.role, "ended") == "time");
            CHECK(ok(c.line));
            CHECK(ok("@release"));
            CHECK_FALSE(P::armed());
            CHECK(ok(c.line));
            SimHouse::link = false;
            P::poll();
            CHECK_FALSE(P::armed());
        } else {
            CHECK(field("@report role=" + c.role, "ended") == "supply");
            CHECK(say(c.line).starts_with("@no no supply"));
        }
        clean();
    }
}

TEST_CASE("a board's power-up and its power going away are recorded whole") {
    // Up: no supply, the lines low; then the supply, a millisecond later the
    // board lets its select rest high and makes three pulses on the clock.
    up();
    SimHouse::mv = 0;
    board(Net::nss, false);
    board(Net::sck, false);
    P::poll();
    CHECK(ok("@record after=nss+ every=100 n=3000"));
    CHECK(ok("@i2c-ear"));
    const auto turns = [](uint32_t n, uint32_t mv) {                      // the loop goes round meanwhile
        SimHouse::mv = mv;
        while (n-- != 0u) {
            cycles(100);
            P::poll();
        }
    };
    turns(100, 0);
    turns(100, 1'500);
    turns(100, 3'300);
    board(Net::nss, true);
    turns(10, 3'300);
    for (uint32_t i = 0; i < 3u; ++i) {
        board(Net::sck, true);
        turns(10, 3'300);
        board(Net::sck, false);
        turns(10, 3'300);
    }
    turns(500, 3'300);
    CHECK(say("@report role=record net=sck") ==
          "@ok role=record armed=1 done=1 samples=3000 rises=3 falls=3 period-least=13300 period-most=13400"
          " period-mean-ps=13350000 high-least=6600 high-most=6700 high-mean-ps=6666700");
    CHECK(field("@report role=i2c-ear", "armed") == "1");

    // Away: a level the partner drives beside the recorder is let go of at once,
    // the recorder goes on to its last sample.
    CHECK(ok("@drive net=rdy level=1"));
    CHECK(ok("@record after=nss- every=100 n=3000"));
    turns(10, 3'300);
    board(Net::nss, false);
    turns(10, 3'300);
    CHECK_FALSE(Nets<Board>::free(Net::rdy));
    turns(10, 1'000);
    CHECK(Nets<Board>::free(Net::rdy));
    board(Net::sck, true);
    turns(10, 0);
    board(Net::sck, false);
    turns(500, 0);
    CHECK(field("@report role=level", "ended") == "supply");
    const auto m = fields(say("@report role=record net=sck"));
    CHECK(m.at("armed") == "1");
    CHECK(m.at("done") == "1");
    CHECK(m.at("rises") == "1");
    CHECK(m.at("falls") == "1");
    clean();
}

TEST_CASE("scl and sda are never driven high: refused by name, and low is as free as on any net") {
    struct Line {
        const char* before;
        const char* after;                 // the net between the two
    };
    constexpr Line high[]{{"@drive net=", " level=1"},
                          {"@fault watch=nss- time=1000 level=1 hold=", ""},
                          {"@wave hz=1000000 net=", ""},
                          {"@wave hz=1000000 inverted=1 after=rdy+ net=", ""},
                          {"@uart-tx data=55 net=", ""},
                          {"@uart-tx break=20 inverted=1 net=", ""}};
    for (const char* net : {"scl", "sda", "sck"}) {
        for (const Line& l : high) {
            up();
            const std::string line = std::string(l.before) + net + l.after;
            CAPTURE(line);
            if (std::string_view{net} == "sck") {
                CHECK(ok(line));
            } else {
                CHECK(say(line) == "@no " + std::string(net) + " is open drain: nothing here drives it high");
                CHECK_FALSE(P::armed());
                CHECK(let_go());
            }
            clean();
        }
    }
    for (const char* pair : {"a=scl b=sda", "a=sda b=scl", "a=rdy b=scl", "a=sda b=tx_rx"}) {
        up();
        CAPTURE(pair);
        const std::string a = say("@quadrature steps=4 step=1000 " + std::string(pair));
        CHECK(a.ends_with(" is open drain: nothing here drives it high"));
        CHECK_FALSE(P::armed());
        clean();
    }
    up();
    for (const char* line : {"@drive net=scl level=0", "@drive net=sda level=0", "@let-go net=scl", "@pull net=scl up=1",
                             "@release", "@fault watch=scl- hold=sda level=0 time=1000", "@stretch frame=0 bit=0 time=1000",
                             "@uart-rx net=scl n=1"}) {
        CHECK(ok(line));
    }
    clean();
}

TEST_CASE("a line that arms and does not parse ends its role; a spoiled one, a drive and a pull refused end nothing") {
    for (const Arming& c : armings()) {
        up();
        if (c.role == "level") {
            continue;
        }
        CAPTURE(c.line);
        for (const char* worse : {" for=1 for=2", " x=", " x", " =3"}) {
            CHECK(ok(c.line));
            CHECK(ok("@drive net=cts_rts level=1"));
            CHECK(say(c.line + worse).starts_with("@no "));
            CHECK(field("@report role=" + c.role, "ended") == "again");
            CHECK(field("@report role=level", "armed") == "1");           // the others go on
        }
        // The beginning of a word is not the word.
        CHECK(ok(c.line));
        const size_t verb = std::min(c.line.find(' '), c.line.size());
        CHECK(say(c.line.substr(0, verb) + "!") == "@no no verb after the @");
        CHECK(field("@report role=" + c.role, "armed") == "1");
        LineKeeper k{};
        Answer a{};
        for (const char ch : c.line + "\t\n") {
            (void)P::take(k, static_cast<uint8_t>(ch), a);
        }
        CHECK(a.text() == "@no a line too long, or not text");
        CHECK(field("@report role=" + c.role, "armed") == "1");
        clean();
    }
    // A verb that arms nothing ends nothing: not the first role, not its own.
    up();
    CHECK(ok("@record after=rdy+"));
    CHECK(ok("@console on=1"));
    for (const char* line : {"@ping x", "@read net", "@console on", "@vcd x"}) {
        CHECK(say(line).starts_with("@no "));
        CHECK(field("@report role=record", "armed") == "1");
        CHECK(SimHouse::road);
    }
    clean();
    up();
    CHECK(ok("@drive net=sck level=1"));
    for (const char* line : {"@drive net=nss level=2", "@drive net=nss", "@pull net=nss up=1 up=0", "@pull net=foo up=1",
                             "@drive net=scl level=1", "@let-go net=nss"}) {
        CAPTURE(line);
        CHECK(say(line).starts_with("@no "));
        CHECK(wire(Net::sck));
        CHECK(field("@report role=level", "armed") == "1");
        CHECK(Nets<Board>::free(Net::nss));
    }
    clean();
}

TEST_CASE("the answer to the board's own release finds the road open; the PC's release closes it") {
    // What the program does with an answer: it is written on the road after
    // the command, and is lost when the road is closed.
    struct Road {
        std::vector<std::string> came{};
        uint32_t lost = 0;
        void ask(std::string_view line) {
            Answer a{};
            P::command(line, a, true);
            if (SimHouse::road) {
                came.emplace_back(a.text());
            } else {
                ++lost;
            }
        }
    } road;
    up();
    CHECK(ok("@console on=1"));
    road.ask("@i2c-ear");
    road.ask("@release");
    road.ask("@report role=i2c-ear");
    road.ask("@release role=console");
    road.ask("@console on=0");
    road.ask("@reset time=1000");
    road.ask("@release role=i2c-ear");
    CHECK(road.lost == 0u);
    CHECK(road.came == Lines{"@ok role=i2c-ear for=2000000000", "@ok", "@ok role=i2c-ear armed=0 ended=asked events=0 full=0",
                             "@no only the PC asks for this", "@no only the PC asks for this", "@ok", "@ok"});
    CHECK(SimHouse::road);
    CHECK(ok("@release"));                                                // the PC's
    CHECK_FALSE(SimHouse::road);
    CHECK(ok("@console on=1"));
    CHECK(ok("@release role=console"));
    CHECK_FALSE(SimHouse::road);
    clean();
}

TEST_CASE("the longest report looks at each word of the recording once") {
    up();
    CHECK(ok("@wave net=sck low=20 high=20 pulses=0"));                   // an edge at every third sample
    CHECK(ok("@record"));
    cycles(record_words * samples_per_word + 200u);
    Counted::looks = 0;
    CHECK(field("@report role=record", "done") == "1");
    CHECK(Counted::looks == 0u);                                          // no figure asked for, no look
    // One pass is a look a word, three samples each: 4096 looks for the 12288
    // samples of this recording, whatever is asked in one line. The program's
    // watchdog is set by that count.
    for (const char* line : {"@report role=record net=sck", "@report role=record from=sck+ to=sck-",
                             "@report role=record net=sck from=sck- to=sck+"}) {
        CAPTURE(line);
        Counted::looks = 0;
        CHECK(field(line, "samples") == std::to_string(record_words * samples_per_word));
        CHECK(Counted::looks == record_words);
    }
    const auto m = fields(say("@report role=record net=sck from=sck- to=sck+"));
    CHECK(m.at("period-mean-ps") == "40000");
    CHECK(m.at("delay-mean-ps") == "20000");
    // A line that is wrong is answered without a look.
    Counted::looks = 0;
    CHECK(say("@report role=record net=sck from=sck+") == "@no to: missing");
    CHECK(say("@report role=record net=sck to=sck+") == "@no from: missing");
    CHECK(say("@report role=record net=sck to=sck+ from=x") == "@no from: an edge is a net and + or -");
    CHECK(Counted::looks == 0u);
    clean();
}

TEST_CASE("the link gone, the board reset, the time over: every role lets go, and says why") {
    for (const Arming& c : armings()) {
        CAPTURE(c.line);
        up();
        CHECK(ok(c.line));
        SimHouse::link = false;
        P::poll();
        CHECK_FALSE(P::armed());
        CHECK(let_go());
        CHECK(field("@report role=" + c.role, "ended") == "link");
        CHECK(say(c.line) == "@no no program on the PC holds the link");
        SimHouse::link = true;

        CHECK(ok(c.line));
        CHECK(ok("@reset time=5000"));
        CHECK_FALSE(P::armed());
        CHECK(let_go());
        CHECK(SimHouse::reset_low);
        CHECK(field("@report role=" + c.role, "ended") == "reset");
        CHECK(say(c.line) == "@no the board is held in reset");
        SimHouse::pass(4);
        P::poll();
        CHECK(SimHouse::reset_low);
        SimHouse::pass(1);
        P::poll();
        CHECK_FALSE(SimHouse::reset_low);

        CHECK(ok(c.line));
        SimHouse::pass(1'999'990);
        P::poll();
        CHECK(P::armed());
        SimHouse::pass(10);
        P::poll();
        CHECK_FALSE(P::armed());
        CHECK(let_go());
        CHECK(field("@report role=" + c.role, "ended") == "time");
        CHECK(ok(c.line + " for=30000"));                                 // 30 us
        CHECK(field("@report role=" + c.role, "armed") == "1");
        SimHouse::pass(30);
        P::poll();
        CHECK_FALSE(P::armed());
        CHECK(say(c.line + " for=999") == "@no for: too small");
        CHECK(say(c.line + " for=60000000001") == "@no for: too large");
        CHECK(ok(c.line + " for=60000000000"));
        clean();
    }
}

TEST_CASE("each role has a longest time of its own") {
    up();
    CHECK(ok("@wave net=sck hz=1000 pulses=0 for=100000"));
    CHECK(ok("@uart-rx n=1 for=300000"));
    CHECK(ok("@drive net=sda level=0 for=200000"));
    SimHouse::pass(150);
    P::poll();
    CHECK(Nets<Board>::free(Net::sck));
    CHECK_FALSE(Nets<Board>::free(Net::sda));
    SimHouse::pass(100);
    P::poll();
    CHECK(Nets<Board>::free(Net::sda));
    CHECK(P::armed());
    SimHouse::pass(100);
    P::poll();
    CHECK_FALSE(P::armed());
    clean();
}

TEST_CASE("the numbers of a line are the instrument's: a wave, a fault, an edge to wait for") {
    up(fine);
    CHECK(say("@wave net=sck low=700 high=300 pulses=3 after=rdy+") ==
          "@ok role=wave for=2000000000 stays=7 low=700 high=300 hz=1000000");
    board(Net::rdy, false);
    cycles(10);
    {
        const Trace t{Net::sck};
        board(Net::rdy, true);
        cycles(1'000);
        REQUIRE(t.at.size() == 6u);
        for (size_t i = 0; i + 1u < t.at.size(); ++i) {
            CHECK(t.at[i + 1u] - t.at[i] == 16u * (i % 2u == 0u ? 45u : 105u));
        }
    }
    CHECK(field("@report role=wave", "done") == "1");
    CHECK(say("@wave net=sck hz=2000000 duty=30") == "@ok role=wave for=2000000000 low=347 high=153 hz=2000000");

    // The third rise of sck holds nss low 2 us, 1 us after it.
    up(fine);
    pulled(Net::nss, true);
    CHECK(ok("@fault watch=sck+ count=3 wait=1000 hold=nss level=0 time=2000"));
    CHECK(field("@report role=fault", "struck") == "0");
    CHECK(ok("@wave net=sck hz=1000000 pulses=5"));
    {
        const Trace t{Net::nss};
        cycles(1'000);
        REQUIRE(t.at.size() == 2u);
        CHECK(t.at[1] - t.at[0] == 16u * 300u);
    }
    CHECK(field("@report role=fault", "struck") == "1");
    CHECK(field("@report role=fault", "done") == "1");
    CHECK(ok("@release role=fault"));
    CHECK(field("@report role=fault", "struck") == "1");                  // known after it was let go of
    CHECK(ok("@fault watch=sck- hold=nss level=1 edges=4"));
    CHECK(field("@report role=fault", "struck") == "0");
    clean();
}

TEST_CASE("the ends of the links by their lines: what is sent is heard, counted, summed, compared") {
    up();
    CHECK(ok("@uart-rx net=tx_rx baud=1000000 bits=9 parity=odd stop=2 n=3"));
    CHECK(ok("@uart-tx baud=1000000 bits=9 parity=odd stop=2 data=155,0,1ff"));
    cycles(10'000);
    Sum s{};
    for (const uint32_t v : {0x155u, 0u, 0x1FFu}) {
        s.add(v);
    }
    Answer hex{};
    hex.hex("sum", s.value);
    CHECK(say("@report role=uart-rx from=0 data=155,0,1ff") ==
          "@ok role=uart-rx armed=1 done=1 faulty=none count=3" + std::string(hex.text()) + " bad=none data=155,0,1ff");
    CHECK(field("@report role=uart-rx data=155,1,1ff", "bad") == "1");
    CHECK(field("@report role=uart-rx data=155,0", "bad") == "2");
    CHECK(field("@report role=uart-rx data=155,0,1ff,7", "bad") == "3");
    CHECK(field("@report role=uart-rx from=2", "data") == "1ff");
    CHECK_FALSE(fields(say("@report role=uart-rx from=3")).contains("data"));
    CHECK(field("@report role=uart-tx", "done") == "1");
    CHECK(ok("@release role=uart-rx"));
    CHECK(field("@report role=uart-rx data=155,0,1ff", "bad") == "none");

    CHECK(ok("@uart-rx net=tx_rx baud=1000000 parity=even n=1"));
    CHECK(ok("@uart-tx baud=1000000 parity=even wrong-parity=1 data=31"));
    cycles(3'000);
    CHECK(field("@report role=uart-rx", "faulty") == "0");
    CHECK(ok("@uart-rx net=tx_rx baud=1000000 n=1"));
    CHECK(ok("@uart-tx baud=1000000 break=12"));
    cycles(3'000);
    CHECK(field("@report role=uart-rx", "faulty") == "0");
    CHECK(ok("@uart-rx net=rx_tx baud=115200 off=-20000 inverted=1 n=200"));
    CHECK(ok("@uart-tx net=rx_tx baud=115200 off=-20000 inverted=1 pattern=7 n=200"));
    cycles(200u * 10u * 1'330u + 3'000u);
    CHECK(field("@report role=uart-rx pattern=7 n=200", "bad") == "none");
    CHECK(field("@report role=uart-rx pattern=8 n=200", "bad") == "0");
    // As many as a line holds, no half value.
    const std::string some = field("@report role=uart-rx from=0", "data");
    CHECK(some.size() > 100u);
    CHECK(some.back() != ',');

    // The SPI's two ends: the host first, whose nets then rest as its mode has
    // them.
    board(Net::rdy, false);
    CHECK(say("@spi-host mode=3 bits=12 lsb-first=1 hz=5000000 gap=2 pulsed=1 after=rdy+ stays=7 pattern=2 n=20") ==
          "@ok role=spi-host for=2000000000 stays=7 hz=5000000 n=20");
    cycles(20);
    CHECK(ok("@spi-client mode=3 bits=12 lsb-first=1 hz=5000000 pattern=1 n=20"));
    board(Net::rdy, true);
    cycles(20'000);
    CHECK(field("@report role=spi-client pattern=2 n=20", "bad") == "none");
    CHECK(field("@report role=spi-host pattern=1 n=20", "bad") == "none");
    CHECK(field("@report role=spi-host", "done") == "1");
    CHECK(ok("@release"));
    CHECK(field("@report role=spi-host pattern=1 n=20", "bad") == "none");
    CHECK(field("@report role=spi-client", "count") == "20");
    clean();
}

TEST_CASE("the I2C by its lines: a controller heard by the ear, its outcome, a stretched clock's fall") {
    up();
    for (const Net n : {Net::scl, Net::sda}) {
        pulled(n, true);
    }
    CHECK(ok("@i2c-ear"));
    CHECK(say("@i2c-host address=0x42 hz=1000000 data=1,fe read=2") == "@ok role=i2c-host for=2000000000 hz=993377");
    cycles(20'000);
    CHECK(say("@report role=i2c-ear") ==
          "@ok role=i2c-ear armed=1 events=9 full=0 story=S,84-,01-,fe-,S,85-,ff+,ff-,P");
    CHECK(field("@report role=i2c-ear from=6", "story") == "ff+,ff-,P");
    CHECK_FALSE(fields(say("@report role=i2c-ear from=9")).contains("story"));
    CHECK(field("@report role=i2c-host", "clocks") == "54");
    CHECK(field("@report role=i2c-host", "refused") == "0");
    CHECK(field("@report role=i2c-host from=0", "data") == "ff,ff");
    CHECK(field("@report role=i2c-host data=ff,ff", "bad") == "none");
    CHECK(ok("@i2c-host address=0x155 ten=1 hz=1000000 cut=13"));
    cycles(10'000);
    CHECK(field("@report role=i2c-ear from=9", "story") == "S,f2-,P4");
    CHECK(ok("@i2c-host address=0x55 hz=1000000 alone=10000"));
    cycles(10'000);
    CHECK(field("@report role=i2c-ear from=12", "story") == "S,P");
    // Past what a line holds the story stops at a whole word.
    for (uint8_t i = 0; i < 6u; ++i) {
        CHECK(ok("@i2c-host address=0x55 hz=1000000 pattern=1 n=20"));
        cycles(60'000);
    }
    const std::string story = field("@report role=i2c-ear", "story");
    CHECK(story.size() > 150u);
    CHECK(story.back() != ',');
    CHECK(say("@i2c-target address=0x31") == "@no its place is taken by i2c-host");
    CHECK(ok("@release role=i2c-host"));
    CHECK(ok("@i2c-target address=0x31 second=0 take=2 hold=100 data=5"));
    CHECK(say("@i2c-host address=0x42") == "@no its place is taken by i2c-target");
    clean();
}

TEST_CASE("the I2C's target by its line, against the board's hand on the wires") {
    up();
    for (const Net n : {Net::scl, Net::sda}) {
        pulled(n, true);
    }
    CHECK(ok("@i2c-ear"));
    CHECK(ok("@i2c-target address=0x31 second=0 take=2 data=5a"));
    const auto bit = [](bool out) {
        board(Net::scl, false);
        cycles(30);
        out ? unboard(Net::sda) : board(Net::sda, false);
        cycles(45);
        unboard(Net::scl);
        cycles(75);
    };
    const auto byte = [&](uint8_t v) {
        for (uint8_t b = 0; b < 8u; ++b) {
            bit((v & (0x80u >> b)) != 0u);
        }
        bit(true);
    };
    const auto start = [&] {
        bit(true);
        board(Net::sda, false);
        cycles(75);
    };
    start();
    byte(0x62);
    byte(0x11);
    start();
    byte(0x00);
    byte(0x22);
    start();
    byte(0x63);
    byte(0xFF);
    bit(false);
    unboard(Net::sda);
    cycles(75);
    // A START after a written byte costs one acknowledge: of two, none is left.
    CHECK(field("@report role=i2c-ear", "story") == "S,62+,11+,S,00+,22-,S,63+,5a-,P");
    clean();
}

TEST_CASE("a level too short for the role that waits for it is refused, whichever is armed first") {
    // At 115200 baud the transmitter looks at its edge every 21 cycles.
    up();
    CHECK(field("@uart-tx data=1 after=sck+", "stays") == "140");
    CHECK(ok("@release"));
    for (const uint32_t ns : {133u, 140u}) {
        CAPTURE(ns);
        const bool enough = ns == 140u;
        const std::string wave = "@wave net=sck pulses=1 low=100000 high=" + std::to_string(ns);
        up();
        CHECK(ok(wave));
        const std::string a = say("@uart-tx data=1 after=sck+");
        CHECK(a.starts_with(enough ? "@ok" : "@no a level too short for the role that waits for it: wave"));
        up();
        CHECK(ok("@uart-tx data=1 after=sck+"));
        CHECK(say(wave).starts_with(enough ? "@ok" : "@no a level too short for the role that waits for it: uart-tx"));
        CHECK(say("@uart-tx data=1 after=nss+ stays=" + std::to_string(ns)).starts_with(
            enough ? "@ok" : "@no stays: too short a level to be seen at this rate"));
        clean();
    }
    // What it says is enough is enough, wherever the edge falls.
    for (uint32_t phase = 0; phase < 256u; phase += 32u) {
        up({.sys_hz = Board::sys_hz, .bus_hz = 16u * Board::sys_hz, .phase = phase});
        board(Net::sck, false);
        CHECK(ok("@uart-tx data=1 after=sck+"));
        cycles(100 + phase % 21u);
        board(Net::sck, true);
        cycles(21);
        board(Net::sck, false);
        cycles(20'000);
        CHECK(field("@report role=uart-tx", "done") == "1");
        clean();
    }
    up();
    CHECK(say("@uart-tx data=1 after=tx_rx-") == "@no after: a net the role drives itself");
    CHECK(say("@wave net=sck low=20 high=20 after=sck-") == "@no after: a net the role drives itself");
    CHECK(say("@spi-host data=1 after=nss-") == "@no after: a net the role drives itself");
    CHECK(say("@quadrature steps=1 step=100 after=mosi-") == "@no after: a net the role drives itself");
    CHECK(ok("@i2c-host address=1 after=sda-"));                          // the second controller
    CHECK(field("@spi-host hz=100000 data=1 after=rdy+", "stays") == "314");
    CHECK(field("@i2c-host address=1 after=rdy+", "stays") == "27");      // 100 kHz: a divider of 4
    CHECK(ok("@release"));
    CHECK(field("@quadrature steps=1 step=1000000 after=rdy+", "stays") == "31254");
    CHECK(field("@record after=rdy+ every=1000", "stays") == "1000");
    CHECK(field("@fault watch=rdy+ hold=cts_rts level=0 time=100", "stays") == "7");
    clean();
}

TEST_CASE("what a role holds is not taken from it, and a refusal leaves the refused one nothing") {
    up();
    CHECK(ok("@wave net=nss hz=1000000 pulses=0"));
    CHECK(say("@spi-host data=1") == "@no nss is driven by wave");
    CHECK(say("@drive net=nss level=1") == "@no nss is driven by wave");
    CHECK(say("@let-go net=nss") == "@no nss is not held by hand");
    CHECK(say("@fault watch=sck+ hold=nss level=1 time=100") == "@no nss is driven by wave");
    CHECK(ok("@i2c-ear"));
    CHECK(say("@quadrature steps=1 step=100") == "@no its place is taken by i2c-ear");
    CHECK(ok("@release role=i2c-ear"));
    CHECK(ok("@quadrature steps=1 step=100"));
    CHECK(say("@i2c-ear") == "@no its place is taken by quadrature");
    CHECK(say("@spi-client data=1") == "@no miso is driven by quadrature");
    // The wave armed again on a net it cannot have: the old wave is over too.
    CHECK(ok("@drive net=cts_rts level=0"));
    CHECK(say("@wave net=cts_rts hz=1000 pulses=0") == "@no cts_rts is driven by level");
    CHECK(Nets<Board>::free(Net::nss));
    CHECK(field("@report role=wave", "ended") == "again");
    CHECK(ok("@wave net=nss hz=1000 pulses=0"));
    CHECK(say("@wave net=nss hz=1000 pulse=0") == "@no pulse: no such field");
    CHECK(Nets<Board>::free(Net::nss));
    clean();
}

TEST_CASE("nets by hand: driven, pulled, read, let go of one at a time") {
    up();
    CHECK(ok("@drive net=sck level=1"));
    CHECK(ok("@drive net=miso level=0"));
    CHECK(ok("@pull net=mosi up=1"));
    board(Net::nss, true);
    CHECK(field("@read net=sck", "sck") == "1");
    CHECK(fields(say("@read net=sck")).size() == 1u);
    const auto all = fields(say("@read"));
    CHECK(all.size() == net_count);
    CHECK(all.at("sck") == "1");
    CHECK(all.at("miso") == "0");
    CHECK(all.at("mosi") == "1");
    CHECK(all.at("nss") == "1");
    CHECK(ok("@pull net=mosi up=0"));
    CHECK(field("@read net=mosi", "mosi") == "0");
    CHECK(ok("@drive net=sck level=0"));
    CHECK_FALSE(wire(Net::sck));
    CHECK(ok("@let-go net=miso"));
    CHECK(Nets<Board>::free(Net::miso));
    CHECK_FALSE(Nets<Board>::free(Net::sck));
    CHECK(say("@let-go net=miso") == "@no miso is not held by hand");
    CHECK(ok("@let-go net=mosi"));
    CHECK(P::armed());
    CHECK(ok("@let-go net=sck"));
    CHECK_FALSE(P::armed());
    unboard(Net::nss);
    CHECK(let_go());
    CHECK(say("@drive net=sck") == "@no level: missing");
    CHECK(say("@let-go") == "@no net: missing");
    CHECK(say("@read net=foo") == "@no net: no net has this name");
    clean();
}

TEST_CASE("the recorder by its line: figures in nanoseconds, the text of a recording and its count") {
    up();
    CHECK(say("@report role=record") == "@no never armed: record");
    CHECK(say("@vcd") == "@no nothing is recorded");
    CHECK(ok("@wave net=sck low=300 high=100 pulses=0"));
    CHECK(say("@record n=1000") == "@ok role=record for=2000000000 sample-ps=6667 n=1002");
    CHECK(say("@vcd") == "@no the recorder is not full; `@release role=record` ends it");
    cycles(1'100);
    CHECK(say("@report role=record net=sck") ==
          "@ok role=record armed=1 done=1 samples=1002 rises=17 falls=17 period-least=400 period-most=400"
          " period-mean-ps=400000 high-least=100 high-most=100 high-mean-ps=100000");
    CHECK(say("@report role=record from=sck+ to=sck-") ==
          "@ok role=record armed=1 done=1 samples=1002 delays=17 delay-least=100 delay-most=100 delay-mean-ps=100000");
    CHECK(say("@report role=record from=sck+") == "@no to: missing");
    CHECK(say("@report role=record net=sck foo=1") == "@no foo: no such field");
    CHECK(say("@record n=1 every=7000") == "@ok role=record for=2000000000 sample-ps=7000000 n=3");
    CHECK(ok("@record n=300 every=20 after=nss-"));
    board(Net::nss, true);
    cycles(300);
    CHECK(field("@report role=record", "samples") == "0");
    board(Net::nss, false);
    cycles(100);
    CHECK(ok("@release role=record"));                                    // before it was full
    const uint32_t samples = static_cast<uint32_t>(std::stoul(field("@report role=record", "samples")));
    CHECK(samples > 20u);
    CHECK(samples < 40u);
    CHECK(field("@report role=record", "done") == "0");

    Answer a{};
    CHECK_FALSE(P::more(a));
    CHECK(say("@vcd") == "@ok samples=" + std::to_string(samples));
    std::string t;
    uint32_t n = 0;
    while (P::more(a) && a.text()[0] != '@') {
        t += std::string(a.text()) + "\n";
        ++n;
    }
    CHECK(a.text() == "@end lines=" + std::to_string(n));
    CHECK(t.starts_with("$timescale 1ps $end\n"));
    CHECK(t.find("\n#0\n") != std::string::npos);
    CHECK_FALSE(P::more(a));
    // The recorder armed again while the text is on its way.
    CHECK(ok("@vcd"));
    CHECK(P::more(a));
    CHECK(P::more(a));
    CHECK(ok("@record n=3"));
    CHECK(P::more(a));
    CHECK(a.text() == "@end lines=2 cut=1");
    CHECK_FALSE(P::more(a));
    // The PC gone in the middle of it: the next one is not sent the rest.
    cycles(100);
    CHECK(ok("@vcd"));
    CHECK(P::more(a));
    SimHouse::link = false;
    P::poll();
    SimHouse::link = true;
    P::poll();
    CHECK_FALSE(P::more(a));
    CHECK(ok("@record level=sck+ n=3"));
    CHECK(say("@record level=sck+ after=sck+") == "@no level: beside `after`: one of the two");
    CHECK(say("@record n=12289") == "@no n: too large");
    clean();
}

TEST_CASE("the house's commands, and what the board may not ask for") {
    up();
    CHECK(say("@ping") == "@ok partner=1 sys-hz=150000000 supply=1 revision=8");
    CHECK(say("@ping x=1") == "@no x: no such field");
    CHECK(say("@ping " + std::string(231, 'x') + "=1") == "@no the answer does not fit on a line");
    CHECK(say("@supply") == "@ok mv=3300 seen=1");
    CHECK(say("@pong") == "@no no such command: pong");
    CHECK(say("ping") == "@no no line of the partner's");
    CHECK(say("@console on=1", true) == "@no only the PC asks for this");
    CHECK(say("@vcd", true) == "@no only the PC asks for this");
    CHECK(say("@ping", true) == "@ok partner=1 sys-hz=150000000 supply=1 revision=8");
    CHECK_FALSE(SimHouse::road);
    CHECK(ok("@console on=1"));
    CHECK(SimHouse::road);
    CHECK(P::armed());
    SimHouse::pass(3'600'000'000);
    P::poll();
    CHECK(SimHouse::road);                                                // no longest time
    CHECK(ok("@reset"));
    CHECK(SimHouse::road);                                                // and the board asks again after its reset
    SimHouse::mv = 0;
    P::poll();
    CHECK_FALSE(SimHouse::road);
    CHECK(say("@console on=1") == "@no no supply is seen at the board");
    SimHouse::mv = 3'300;
    CHECK(ok("@console on=1"));
    SimHouse::link = false;
    P::poll();
    CHECK_FALSE(SimHouse::road);
    CHECK(say("@console on=1") == "@no no program on the PC holds the link");
    SimHouse::link = true;
    CHECK(ok("@console on=1"));
    CHECK(ok("@console on=0"));
    CHECK_FALSE(SimHouse::road);
    CHECK(ok("@console on=1"));
    CHECK(ok("@release"));
    CHECK_FALSE(SimHouse::road);
    CHECK(say("@release role=foo") == "@no role: not one of its words");
    CHECK(say("@reset time=1") == "@no time: too small");
    CHECK(say("@reset time=1000000001") == "@no time: too large");
    CHECK(say("@report") == "@no role: missing");
    clean();
}

TEST_CASE("a road's characters: an answer for each line of the partner's, none for the others") {
    up();
    const auto road = [](std::string_view text, bool from_board) {
        LineKeeper k{};
        std::vector<std::string> v;
        for (const char c : text) {
            Answer a{};
            if (P::take(k, static_cast<uint8_t>(c), a, from_board)) {
                v.emplace_back(a.text());
            }
        }
        return v;
    };
    CHECK(road("PASS @x\r\n@ping\r\n\r\n@report\n@ping", false) ==
          Lines{"@ok partner=1 sys-hz=150000000 supply=1 revision=8", "@no role: missing"});
    CHECK(road("@" + std::string(line_most, 'x') + "\n@ping\n", false) ==
          Lines{"@no a line too long, or not text", "@ok partner=1 sys-hz=150000000 supply=1 revision=8"});
    CHECK(road("@console on=1\n", true) == Lines{"@no only the PC asks for this"});
    CHECK_FALSE(SimHouse::road);
    CHECK(road("@console on=1\n", false) == Lines{"@ok"});
    CHECK(SimHouse::road);
    CHECK(ok("@release"));
    clean();
}

TEST_CASE("past a role's ceiling, or outside what it is: no, and with the field's name") {
    const std::vector<std::pair<std::string, std::string>> lines{
        {"@spi-client hz=12000001 data=1", "hz: too large"},
        {"@spi-client hz=37000001 listen=1 data=1", "hz: too large"},
        {"@spi-client data=100", "data: a value too large"},
        {"@spi-client", "data: missing, and no pattern"},
        {"@spi-client pattern=1", "n: missing"},
        {"@spi-client pattern=1 n=257", "n: too large"},
        {"@spi-client pattern=1 n=3 data=1", "data: no such field"},
        {"@spi-client bits=3 data=1", "bits: too small"},
        {"@spi-client mode=4 data=1", "mode: too large"},
        {"@spi-host hz=25000001 data=1", "hz: too large"},
        {"@spi-host hz=18750001 mode=1 data=1", "hz: too large"},
        {"@spi-host hz=1 data=1", "not within what the role can do"},
        {"@spi-host gap=33 data=1", "gap: too large"},
        {"@uart-rx baud=15000001 n=1", "baud: too large"},
        {"@uart-rx n=257", "n: too large"},
        {"@uart-tx baud=1 data=1", "not within what the role can do"},
        {"@uart-tx off=x data=1", "off: not a number of parts per million"},
        {"@uart-tx off=-500001 data=1", "off: not a number of parts per million"},
        {"@uart-tx parity=mark data=1", "parity: not one of its words"},
        {"@uart-tx stop=3 data=1", "stop: not one of its words"},
        {"@uart-tx wrong-parity=1 data=1", "wrong-parity: of one frame that has a parity"},
        {"@uart-tx wrong-parity=1 parity=odd data=1,2", "wrong-parity: of one frame that has a parity"},
        {"@uart-tx break=1001", "break: too large"},
        {"@uart-tx data=1 stays=100", "stays: no such field"},
        {"@uart-tx data=1 after=sck+ stays=x", "stays: not a time"},
        {"@wave net=sck hz=40000000", "hz: no whole cycles make this wave"},
        {"@wave net=sck low=1 high=100", "low: shorter than the partner's cycles"},
        {"@wave net=sck low=100 high=10", "high: shorter than the partner's cycles"},
        {"@wave net=sck low=100", "high: missing"},
        {"@wave net=sck hz=1000 again=1", "again: one pulse after each edge: with `after`, without `pulses`"},
        {"@quadrature a=miso b=nss steps=1 step=10", "b: no neighbour of a"},
        {"@quadrature steps=1025 step=10", "steps: too large"},
        {"@quadrature steps=1 step=20000000", "not within what the role can do"},
        {"@fault watch=sck+ hold=sck level=0 edges=2", "edges: of the net that is held: there are none"},
        {"@fault watch=sck+ hold=nss level=0", "time: missing"},
        {"@fault watch=sck+ hold=nss time=10", "level: missing"},
        {"@fault hold=nss level=0 time=10", "watch: missing"},
        {"@fault watch=sck+ hold=nss level=0 time=10 count=0", "count: too small"},
        {"@fault watch=sck+ hold=nss level=0 time=28633115307", "time: too large"},
        {"@stretch frame=0 bit=9 time=10", "bit: too large"},
        {"@record every=1", "every: shorter than the partner's cycles"},
        {"@record every=436901", "every: too large"},
        {"@i2c-target address=0x80", "address: too large"},
        {"@i2c-target", "address: missing"},
        {"@i2c-target address=1 hold=214", "hold: too large"},
        {"@i2c-host address=1 hz=2272728", "hz: too large"},
        {"@i2c-host address=1 cut=10", "not within what the role can do"},
        {"@i2c-host address=1 read=200 pattern=1 n=57", "not within what the role can do"},
    };
    up();
    for (const auto& [line, why] : lines) {
        CAPTURE(line);
        CHECK(say(line) == "@no " + why);
        CHECK_FALSE(P::armed());
    }
    CHECK(let_go());
    clean();
    // At their edges the same fields are taken.
    for (const char* line : {"@spi-client hz=12000000 data=1", "@spi-client hz=37000000 listen=1 data=1",
                             "@spi-host hz=25000000 data=1", "@spi-host hz=18750000 mode=1 data=1",
                             "@uart-rx baud=15000000 n=1", "@uart-tx baud=75000000 data=1", "@uart-tx off=-500000 data=1",
                             "@record every=436900", "@i2c-target address=1 hold=207", "@i2c-host address=1 hz=2272727",
                             "@quadrature steps=1024 step=20", "@fault watch=sck+ hold=nss level=0 time=28633115300"}) {
        CHECK(ok(line));
        CHECK(ok("@release"));
    }
    clean();
}

TEST_CASE("whatever comes on the line, the partner answers and nothing is held that no line armed") {
    up();
    uint32_t x = 1;
    const auto random = [&x](uint32_t n) {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        return x % n;
    };
    LineKeeper k{};
    uint32_t armed = 0;
    for (uint32_t round = 0; round < 4'000u; ++round) {
        // One of the right lines with a few characters gone wrong.
        std::string line = armings()[random(static_cast<uint32_t>(armings().size()))].line;
        for (uint32_t n = random(4); n != 0u; --n) {
            const uint32_t i = 1u + random(static_cast<uint32_t>(line.size()) - 1u);
            switch (random(3)) {
                case 0: line[i] = static_cast<char>(' ' + random(95)); break;
                case 1: line.erase(i, 1); break;
                default: line.insert(i, 1, static_cast<char>(' ' + random(95))); break;
            }
        }
        line += "\n";
        for (const char c : line) {
            if (k.feed(static_cast<uint8_t>(c)) != LineKeeper::Took::line) {
                continue;
            }
            const std::string a = say(k.line());
            CHECK((a.starts_with("@ok") || a.starts_with("@no ")));
            // The nets held are the armed roles', which the answers named.
            uint16_t held = 0;
            for (uint8_t i = 0; i < net_count; ++i) {
                held = static_cast<uint16_t>(held | (Nets<Board>::free(static_cast<Net>(i)) ? 0u : 1u << i));
            }
            if (!P::armed()) {
                CHECK(held == 0u);
            }
            armed += a.starts_with("@ok role=") ? 1u : 0u;
        }
        if (round % 8u == 0u) {
            CHECK(ok("@release"));
            CHECK_FALSE(P::armed());
        }
    }
    CHECK(armed > 500u);
    CHECK(ok("@release"));
    CHECK(let_go());
    clean();
}

TEST_CASE("the partner's beginning: whatever was held or armed is let go of") {
    up();
    CHECK(ok("@drive net=sck level=1"));
    CHECK(ok("@reset"));
    CHECK(SimHouse::reset_low);
    CHECK(ok("@release"));
    P::begin();
    CHECK_FALSE(SimHouse::reset_low);
    CHECK(ok("@drive net=sck level=1"));
    CHECK(ok("@wave net=rdy hz=1000000 pulses=0"));
    P::begin();
    CHECK_FALSE(P::armed());
    CHECK(let_go());
    CHECK_FALSE((partner::Seats<Board, 4096>::Clocked::Place::taken()));
    CHECK(say("@report role=wave") == "@no never armed: wave");
    clean();
}

TEST_CASE("a role let go of is at rest: it hears nothing, keeps what it had, and its nets are nobody's") {
    up();
    board(Net::nss, true);
    CHECK(ok("@uart-rx net=tx_rx n=4 baud=1000000"));
    CHECK(ok("@uart-tx data=11,22 baud=1000000"));
    cycles(6'000);
    CHECK(ok("@release role=uart-rx"));
    CHECK(ok("@uart-tx data=33 baud=1000000"));
    cycles(6'000);
    CHECK(field("@report role=uart-rx from=0", "data") == "11,22");
    CHECK(field("@report role=uart-rx", "done") == "0");

    CHECK(ok("@record after=nss- n=300"));
    CHECK(ok("@release role=record"));
    board(Net::nss, false);
    cycles(1'000);
    using Record = partner::Seats<Board, 4096>::Record;
    CHECK_FALSE(Record::Place::taken());
    CHECK(Record::samples().size() == 0u);
    CHECK(ok("@record n=300"));
    cycles(1'000);
    CHECK(ok("@release role=record"));
    CHECK(field("@report role=record", "done") == "1");

    // A recording in which one net moves once: its text says the ten nets at
    // the beginning, and then that one alone.
    CHECK(ok("@record n=300"));
    cycles(50);
    board(Net::nss, true);
    cycles(1'000);
    CHECK(say("@vcd") == "@ok samples=300");
    Answer a{};
    std::vector<std::string> lines;
    while (P::more(a)) {
        lines.emplace_back(a.text());
    }
    REQUIRE(lines.size() == 14u + 1u + 10u + 2u + 1u);
    CHECK(lines[18] == "0d");
    CHECK(lines[25].starts_with("#"));
    CHECK(lines[26] == "1d");
    CHECK(lines[27] == "@end lines=27");

    CHECK(ok("@drive net=cts_rts level=1"));
    CHECK(ok("@release role=level"));
    CHECK(ok("@drive net=rdy level=1"));
    CHECK(say("@let-go net=cts_rts") == "@no cts_rts is not held by hand");
    CHECK(ok("@wave net=cts_rts hz=1000000"));
    CHECK(ok("@release"));
    clean();
}

namespace {
uint32_t number_in(std::string_view line, const std::string& name) {
    return static_cast<uint32_t>(std::stoul(field(line, name)));
}
/// Recorded at every cycle, 7 ns, while `line`'s role is at work; the report
/// asked for.
uint32_t measured(std::string_view line, const std::string& report, const std::string& name, uint32_t time) {
    up();
    pulled(Net::nss, true);                                               // an edge before the frames would be one more
    CHECK(ok("@record n=12000"));
    CHECK(ok(line));
    cycles(time);
    CHECK(ok("@release"));
    return number_in("@report role=record " + report, name);
}
/// Within two samples.
bool near(uint32_t v, uint32_t want) { return v + 14u >= want && v <= want + 14u; }
} // namespace

TEST_CASE("the fields of a line on the wires: a wave, a pull, an encoder, a fault") {
    up();
    // Times to the nearest cycle of 6.67 ns, the longest one to the next microsecond.
    CHECK(say("@wave net=sck low=17 high=30 for=1001") == "@ok role=wave for=2000 low=20 high=33 hz=18750000");
    CHECK(ok("@wave net=sck low=1000 high=500 inverted=1 after=rdy+"));
    cycles(100);
    CHECK(wire(Net::sck));                                                // rests high, and its pulse is low
    board(Net::rdy, false);
    cycles(100);
    board(Net::rdy, true);
    cycles(180);
    CHECK_FALSE(wire(Net::sck));
    cycles(300);
    CHECK(wire(Net::sck));
    CHECK(ok("@pull net=cts_rts up=1"));
    CHECK(wire(Net::cts_rts));
    board(Net::cts_rts, false);                                           // a pull yields, a level would fight
    CHECK_FALSE(wire(Net::cts_rts));
    unboard(Net::cts_rts);
    clean();

    up();
    CHECK(ok("@quadrature steps=1 step=1000"));
    cycles(2'000);
    CHECK(field("@report role=quadrature", "phase") == "1");
    CHECK(ok("@quadrature steps=1 step=1000 back=1"));
    cycles(2'000);
    CHECK(field("@report role=quadrature", "phase") == "3");
    CHECK(ok("@quadrature steps=1 step=1000 from=2"));
    cycles(2'000);
    CHECK(field("@report role=quadrature", "phase") == "3");
    CHECK(ok("@quadrature steps=1 step=1000 from=2 back=1"));
    cycles(2'000);
    CHECK(field("@report role=quadrature", "phase") == "1");

    // A level that stands already starts a recording, an edge that was does not.
    board(Net::sck, true);
    cycles(100);
    CHECK(ok("@record level=sck+ n=300"));
    cycles(1'000);
    CHECK(field("@report role=record", "done") == "1");
    CHECK(ok("@record after=sck+ n=300"));
    cycles(1'000);
    CHECK(field("@report role=record", "samples") == "0");

    // From the watched edge to the hold, with and without a wait of 2 us.
    uint32_t delay[2]{};
    for (const uint32_t wait : {0u, 2'000u}) {
        up();
        pulled(Net::nss, false);
        CHECK(ok("@record n=12000"));
        CHECK(ok("@fault watch=sck+ hold=nss level=1 time=1000 wait=" + std::to_string(wait)));
        CHECK(ok("@wave net=sck low=1000 high=5000"));
        cycles(5'000);
        CHECK(ok("@release"));
        delay[wait != 0u] = number_in("@report role=record from=sck+ to=nss+", "delay-least");
    }
    CHECK(delay[0] < 60u);
    CHECK(near(delay[1], delay[0] + 2'000u));
    clean();
}

TEST_CASE("a clock stretched at the bit its line says: held from the fall, and at no other") {
    up();
    pulled(Net::scl, true);
    pulled(Net::sda, true);
    CHECK(ok("@stretch frame=1 bit=4 time=1000000"));
    uint32_t falls = 0;
    bool rose = true;
    while (rose && falls < 40u) {
        board(Net::scl, false);
        ++falls;
        cycles(75);
        unboard(Net::scl);
        rose = false;
        for (uint32_t i = 0; i < 75u; ++i) {
            rose = rose || wire(Net::scl);
            cycles(1);
        }
    }
    CHECK(falls == 1u + 9u + 4u);                                         // the START's, a frame's, and the fifth bit's own
    CHECK(ok("@release"));
    CHECK(wire(Net::scl));
    clean();
}

TEST_CASE("the fields of a line on the wires: a UART's frame and an SPI's") {
    // 0x55 is a wave of two bits: 2 us at 1 Mbaud, less when the rate is higher.
    CHECK(near(measured("@uart-tx data=55 baud=1000000", "net=tx_rx", "period-most", 3'000), 2'000));
    CHECK(near(measured("@uart-tx data=55 baud=1000000 off=100000", "net=tx_rx", "period-most", 3'000), 1'818));
    CHECK(near(measured("@uart-tx data=55 baud=1000000 off=-100000", "net=tx_rx", "period-most", 3'000), 2'222));
    // A zero turned over is one high from the start to the last bit that is 0:
    // eight of data, and the parity when it is even.
    CHECK(near(measured("@uart-tx data=0 baud=1000000 inverted=1 parity=even", "net=tx_rx", "high-most", 3'000), 10'000));
    CHECK(near(measured("@uart-tx data=0 baud=1000000 inverted=1 parity=odd", "net=tx_rx", "high-most", 3'000), 9'000));
    CHECK(near(measured("@uart-tx data=0 baud=1000000 inverted=1", "net=tx_rx", "high-most", 3'000), 9'000));

    // The select between two frames: high only when it is pulsed, and longer
    // by the gap: eight half periods of 500 ns, and the instruction that counts
    // them, one cycle of a machine that divides by five.
    CHECK(measured("@spi-host data=1,2 gap=8", "net=nss", "falls", 6'000) == 1u);
    CHECK(measured("@spi-host data=1,2 gap=8 pulsed=1", "net=nss", "falls", 6'000) == 2u);
    const uint32_t without = measured("@spi-host data=1,2 gap=0 pulsed=1", "net=nss", "high-least", 6'000);
    const uint32_t with = measured("@spi-host data=1,2 gap=8 pulsed=1", "net=nss", "high-least", 6'000);
    CAPTURE(with);
    CAPTURE(without);
    CHECK(near(without, 100u));
    CHECK(near(with, without + 4'033u));

    up();
    CHECK(ok("@spi-host data=1,80 lsb-first=1 select-high=1 after=rdy+"));
    cycles(100);
    CHECK_FALSE(wire(Net::nss));                                          // selected high, so it rests low
    CHECK(ok("@spi-client data=1,80 select-high=1"));                     // the one end alone sends the low bit first
    board(Net::rdy, false);
    cycles(100);
    board(Net::rdy, true);
    cycles(200);
    CHECK(wire(Net::nss));
    cycles(4'000);
    CHECK(field("@report role=spi-client from=0", "data") == "80,1");
    CHECK(field("@report role=spi-host from=0", "data") == "80,1");
    clean();
}

TEST_CASE("the I2C target's hold: from the clock's fall to its acknowledge") {
    uint64_t late[2]{};
    for (const uint32_t hold : {0u, 200u}) {
        up();
        pulled(Net::scl, true);
        pulled(Net::sda, true);
        CHECK(ok("@i2c-target address=0x7f hold=" + std::to_string(hold)));
        cycles(75);
        board(Net::sda, false);                                           // a START, then 0xFE
        cycles(75);
        for (uint8_t b = 0; b < 8u; ++b) {
            board(Net::scl, false);
            cycles(40);
            b < 7u ? unboard(Net::sda) : board(Net::sda, false);
            cycles(35);
            unboard(Net::scl);
            cycles(75);
        }
        // The eighth bit is a 0: sda is let go of with scl low, and pulled
        // again by the target when the hold is over.
        board(Net::scl, false);
        const uint64_t fall = SimBus::now();
        unboard(Net::sda);
        cycles(2);
        (void)when(Net::sda, true, 10);
        late[hold != 0u] = when(Net::sda, false, 100) - fall;
        clean();
    }
    CHECK(late[1] - late[0] == 30u);                                      // 200 ns at 150 MHz
}

TEST_CASE("the examples of the harness's page: every line of it, and the answer printed under it") {
    // A block of the page is one start of the partner; between two of its
    // lines a fifth of a millisecond goes by.
    const std::string here = __FILE__;
    std::ifstream page(here.substr(0, here.rfind("test/test_partner_engine")) + "docs/boards/harness.md");
    REQUIRE(page.good());
    std::string line;
    uint32_t examples = 0;
    bool block = false;
    while (std::getline(page, line)) {
        if (line.starts_with("```")) {
            block = !block;
            if (block) {
                up();
                pulled(Net::scl, true);
                pulled(Net::sda, true);
            }
            continue;
        }
        if (!block || !line.starts_with("@")) {
            continue;
        }
        std::string printed;
        REQUIRE(std::getline(page, printed));
        const std::string said = say(line);
        CAPTURE(line);
        CHECK(printed == said);
        ++examples;
        cycles(30'000);
    }
    CHECK(examples > 30u);
    CHECK(ok("@release"));
    clean();
}
