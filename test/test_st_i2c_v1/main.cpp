// The suite of ST's I2C, version 1 (test/st/i2c_v1_suite.hpp), on the block's
// model (brio/host/sim_i2c_v1.hpp): the letters a board runs, on a machine of
// three instances, under cores from one that polls a register in a cycle to
// one that takes two hundred, on a bus clock a quarter of the core's and on
// one as fast as it, with the noise filters and without. A letter must pass on
// all of them, and the driver must break no rule of the manual on the way: the
// model lists each one broken (SimBus::breaches()).
//
// The machine runs it once more with wires as slow as a board's jumpers on the
// pads' own pull-ups, with each answer the manual leaves open turned the other
// way, and as a board does: every letter after another, forwards and backwards,
// no reset between.
//
// After the suite, what no board can stage: a DMA stream that fails at a beat
// of the test's choice or is starved for as long as it likes, a wait the
// clock refuses, a START that never comes out, a bus error out of nothing, an
// interrupt that comes late.

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include <algorithm>
#include <array>
#include <string>
#include <vector>

#include "host/sim_i2c_v1_chip.hpp"
#include "../st/i2c_v1_suite.hpp"
#include "../st/sim_bench.hpp"

using namespace brio;

namespace {

using SimPins = I2cV1Pins<SimPinSel, SimPinSpeed>;
constexpr SimPins first_pins{.scl = {'B', 6, SimPinFunction::af4},
                             .sda = {'B', 7, SimPinFunction::af4},
                             .smba = {'B', 5, SimPinFunction::af4}};
constexpr SimPins second_pins{.scl = {'B', 10, SimPinFunction::af4},
                              .sda = {'B', 12, SimPinFunction::af4},
                              .smba = {'B', 11, SimPinFunction::af4}};

/// The host's streams, on the cells the model wires its requests to.
template <typename Chip>
using TxOf = DmaV2TxEngine<Chip, 1, Chip::cell(1, true).stream, Chip::cell(1, true).channel>;
template <typename Chip>
using RxOf = DmaV2RxEngine<Chip, 1, Chip::cell(1, false).stream, Chip::cell(1, false).channel>;
constexpr uint8_t tx_stream = 6;
constexpr uint8_t rx_stream = 0;

/// A stream of the host's controller that never pauses while its block lasts,
/// at the highest level: it reads a register of the instance no desk uses as
/// fast as the controller moves.
template <typename Chip>
struct Copies {
    using Engine = DmaV2RxEngine<Chip, 1, 3, 5>;
    static inline std::array<uint8_t, 640> into{};
    static inline bool running = false;
    static inline uint32_t blocks = 0;

    static void run(bool on) {
        using Source = I2cV1<Chip, 3>;
        running = on;
        if (on) {
            Source::bus_clock(true);
            SimDmaV2Chip::model<1>().request(3, 5, {[](const void*) { return true; }});
            Engine::arm(Source::data_address(), Chip::DmaPriority::very_high, SimDmaV2Irq::none);
            blocks = 0;
        } else {
            Engine::stop();
            Source::bus_clock(false);
        }
    }
    static void feed() {
        if (running && !SimDmaV2Chip::model<1>().running(3)) {
            Engine::stop();
            blocks += Engine::start(std::span<uint8_t>(into)) ? 1u : 0u;
        }
    }
};

/// Two instances on two wires.
template <typename SimChipType, typename SimClockType>
struct SimDesk {
    using Chip = SimChipType;
    using Clock = SimClockType;
    static constexpr Clock clock{};
    static constexpr uint8_t host = 1;
    static constexpr uint8_t client = 2;
    static constexpr SimPins host_pins = first_pins;
    static constexpr SimPins client_pins = second_pins;
    static constexpr bool internal_pull_up = true;
    static constexpr I2cV1Speed fastest = I2cV1Speed::fast_400k;
    using HostTx = TxOf<Chip>;
    using HostRx = RxOf<Chip>;

    static uint32_t cycles() { return static_cast<uint32_t>(SimBus::now()); }
    static void idle() {
        Copies<Chip>::feed();
        SimBus::advance(16);
    }
    static const uint8_t* nowhere() { return reinterpret_cast<const uint8_t*>(SimAddresses::hole); }
    static void others(bool on) { Copies<Chip>::run(on); }
    static bool others_right() { return Copies<Chip>::blocks != 0u; }

    using Console = SimConsole;
    static inline SimBench bench{};
};
/// The bus clock a quarter of the core's; the bus clock the core's, no
/// filters, and an odd rate.
using Slow = SimDesk<SimI2cV1Chip<>, SimClock<64'000'000>>;
using Even = SimDesk<SimI2cV1Chip<1, false>, SimClock<45'000'000>>;

/// No engine, and no third wire.
struct Plain : Slow {
    static constexpr SimPins host_pins{.scl = first_pins.scl, .sda = first_pins.sda};
    static constexpr SimPins client_pins{.scl = second_pins.scl, .sda = second_pins.sda};
    using HostTx = SimNoEngine;
    using HostRx = SimNoEngine;
    static inline SimBench bench{};
};

/// A board's wires, raised by the pads' own pull-ups alone, two on each, and
/// both of one capacitance: after a stretch the block lets SCL go a set-up time
/// behind SDA, which FREQ alone decides (27.6.2), so an SDA slower than SCL by
/// more than that is read wrong whatever the driver does.
template <typename Base>
struct SlowWires : Base {
    static constexpr I2cV1Speed fastest = I2cV1Speed::standard_100k;
    static constexpr uint32_t picofarads = 110;
    static inline SimBench bench{};

    /// One pull-up of 40 kOhm raises a wire to six tenths of the supply, where
    /// an input reads it high, in 0.92 RC: cycles of the core.
    static constexpr uint32_t rise() {
        return static_cast<uint32_t>(92ULL * 40'000u * picofarads * (Base::Clock::hz / 1'000'000u) / 100'000'000u);
    }
};

/// The answers the manual leaves open (the model's opening comment), turned.
using Turn = void (*)(SimI2cV1::Choices&);
template <typename Chip>
void turned(Turn turn) {
    turn(Chip::template model<1>().choices);
    turn(Chip::template model<2>().choices);
    turn(Chip::template model<3>().choices);
}

/// The machine at time zero, its wires, and the vectors of `Desk` bound.
template <typename Desk>
void power(const SimPace& pace, const SimDmaPace& dma, bool alert_wired = true) {
    using Suite = I2cV1Suite<Desk>;
    using Chip = typename Desk::Chip;
    Chip::reset(pace, dma);
    SimPads::join({'B', 6}, {'B', 10});
    SimPads::join({'B', 7}, {'B', 12});
    if (alert_wired) {
        SimPads::join({'B', 5}, {'B', 11});
    }
    if constexpr (requires { Desk::rise(); }) {
        SimPads::slow({'B', 6}, Desk::rise());
        SimPads::slow({'B', 7}, Desk::rise());
    }
    SimBus::handler(I2cV1<Chip, 1>::event_irq, &Suite::host_isr);
    SimBus::handler(I2cV1<Chip, 1>::error_irq, &Suite::host_error_isr);
    SimBus::handler(I2cV1<Chip, 2>::event_irq, &Suite::client_isr);
    SimBus::handler(I2cV1<Chip, 2>::error_irq, &Suite::client_error_isr);
    for (const uint8_t s : {tx_stream, rx_stream}) {
        SimBus::handler(SimDmaV2Chip::dma_irq<1>(s), &Suite::dma_isr);
    }
}

struct Core {
    const char* name;
    SimPace pace;
    SimDmaPace dma;
};
constexpr Core cores[] = {
    {"a register a cycle", {.access = 1}, {.beat = 2}},
    {"a Cortex-M's pace", {.access = 8, .jitter = 3, .latency = 6, .seed = 11}, {.beat = 4}},
    {"slow", {.access = 24, .jitter = 12, .latency = 40, .seed = 5}, {.beat = 4}},
    {"slower than most bits", {.access = 200, .jitter = 50, .seed = 3}, {.beat = 4}},
};

std::string joined(const std::vector<std::string>& lines) {
    std::string all;
    for (const std::string& l : lines) {
        all += "  " + l + "\n";
    }
    return all;
}

template <typename Desk>
const std::vector<SimLetter>& letters() {
    if (Desk::bench.letters().empty()) {
        I2cV1Suite<Desk>::letters();
    }
    return Desk::bench.letters();
}
template <typename Desk>
void judge(const SimLetter& l, const std::string& name) {
    const SimScore s = Desk::bench.run(l);
    INFO(name << "\n" << s.text);
    CHECK(s.fail == 0u);
    CHECK(s.pass + s.skipped > 0u);
    const auto broken = SimBus::take_breaches();
    INFO("breaches:\n" << joined(broken));
    CHECK(broken.empty());
}

/// On the cores from `first` to `last`.
template <typename Desk>
void whole_suite(const char* machine, size_t first, size_t last, Turn turn = nullptr) {
    for (const SimLetter& l : letters<Desk>()) {
        for (size_t i = first; i <= last; ++i) {
            const Core& core = cores[i];
            const std::string name = std::string("[") + l.key + "] " + l.title + ", " + machine + ", on a core: " + core.name;
            SUBCASE(name.c_str()) {
                power<Desk>(core.pace, core.dma);
                if (turn != nullptr) {
                    turned<typename Desk::Chip>(turn);
                }
                judge<Desk>(l, name);
            }
        }
    }
}
/// As a board runs them: twice over, then backwards, on one machine whose
/// console takes a board's time.
template <typename Desk>
void in_a_row(const Core& core) {
    std::vector<SimLetter> row = letters<Desk>();
    const std::vector<SimLetter> once = row;
    row.insert(row.end(), once.begin(), once.end());
    row.insert(row.end(), once.rbegin(), once.rend());
    power<Desk>(core.pace, core.dma);
    SimConsole::take_time(Desk::Clock::hz);
    char before = '-';
    for (const SimLetter& l : row) {
        judge<Desk>(l, std::string("[") + l.key + "] after [" + before + "]");
        before = l.key;
    }
    SimConsole::take_no_time();
}

} // namespace

// The slowest core runs at 100 kHz alone, on the slow wires: at 400 kHz one
// store takes it longer than a bit, and the driver's repeated START rests on two
// stores in a row being closer than SCL's high phase (request_restart()).
TEST_CASE("the suite of the I2C on the model, the bus clock a quarter of the core's") { whole_suite<Slow>("clock / 4", 0, 2); }
TEST_CASE("the suite on a chip without filters, the bus clock the core's") { whole_suite<Even>("clock / 1, no FLTR", 0, 2); }
TEST_CASE("the suite with no engine and no third wire") { whole_suite<Plain>("no DMA", 1, 1); }
TEST_CASE("the suite on wires the pads' pull-ups raise") { whole_suite<SlowWires<Slow>>("slow wires", 0, 3); }
TEST_CASE("the same without filters") { whole_suite<SlowWires<Even>>("slow wires, no FLTR", 1, 2); }
TEST_CASE("the jumper of the alert: judged where it is in, skipped where it is not") {
    for (const bool in : {true, false}) {
        CAPTURE(in);
        for (const SimLetter& l : letters<Slow>()) {
            if (l.key != 'n') {
                continue;
            }
            power<Slow>(cores[1].pace, cores[1].dma, in);
            const SimScore s = Slow::bench.run(l);
            INFO(s.text);
            CHECK(s.fail == 0u);
            CHECK((s.text.find("raises SMBALERT at the host") != std::string::npos) == in);
            CHECK((s.text.find("the jumper of the alert is not in") != std::string::npos) == !in);
            CHECK(SimBus::take_breaches().empty());
            CHECK(SimPads::mode({'B', 5}) == SimPadMode::analog);
            CHECK(SimPads::mode({'B', 11}) == SimPadMode::analog);
        }
    }
}
TEST_CASE("the letters one after another, forwards twice and backwards") {
    SUBCASE("fast wires") { in_a_row<Slow>(cores[1]); }
    SUBCASE("slow wires") { in_a_row<SlowWires<Slow>>(cores[2]); }
    SUBCASE("no filters") { in_a_row<SlowWires<Even>>(cores[1]); }
}

// Each answer the manual leaves open, or gives otherwise than the silicon
// measured, the other way round.
TEST_CASE("the suite where a byte moves between DR and the shifter at once") {
    whole_suite<Slow>("TXE and RXNE stay up", 1, 1, [](SimI2cV1::Choices& c) { c.moves_late = false; });
}
TEST_CASE("the suite where a STOP clears ADD10 and an empty DR") {
    whole_suite<Slow>("a STOP clears", 1, 1, [](SimI2cV1::Choices& c) { c.header_stands = c.empty_stands = false; });
}
TEST_CASE("the suite where an address matches with ACK clear") {
    whole_suite<Slow>("deaf and matching", 1, 1, [](SimI2cV1::Choices& c) { c.deaf_matches = true; });
}
TEST_CASE("the suite where a target is told the STOP behind a byte it refused") {
    whole_suite<Slow>("STOPF after a refusal", 1, 1, [](SimI2cV1::Choices& c) { c.stop_after_refusal = true; });
}
TEST_CASE("the suite with a bus error out of nothing in each letter") {
    whole_suite<Slow>("a stray BERR", 1, 1, [](SimI2cV1::Choices& c) { c.stray_bus_error = true; });
}

// =============================================================================
// What only a simulator can stage
// =============================================================================

namespace {

using Chip = Slow::Chip;
using Flag = I2cV1Flag;
using Enable = I2cV1Enable;
using Cr1 = I2cV1Regs::Cr1;
using H = I2cV1<Chip, 1>;
using P = I2cV1<Chip, 2>;
using Host = I2cV1Host<Chip, 1, first_pins>;
using DmaHost = I2cV1Host<Chip, 1, first_pins, Slow::HostTx, Slow::HostRx>;
using Client = I2cV1Client<Chip, 2, second_pins>;
/// Core cycles in one bit at 100 kHz.
constexpr uint32_t bit = Slow::Clock::hz / 100'000u;
constexpr uint8_t at = 0x33;
constexpr uint8_t tx_line = SimDmaV2Chip::dma_irq<1>(tx_stream);
constexpr uint8_t rx_line = SimDmaV2Chip::dma_irq<1>(rx_stream);

unsigned ends = 0;
std::vector<uint8_t> heard;
unsigned stops = 0;
unsigned closes = 0;   // the refusal that ends a read
uint8_t given = 0;
bool zeros = false;     // it answers nothing else
std::array<uint8_t, 64> out, in;

constexpr uint8_t there(uint8_t i) { return static_cast<uint8_t>(0x91u + 37u * i); }

/// A client that hears everything and answers there(0), there(1), ...
void serve(I2cV1ClientEvent e) {
    switch (e) {
        case I2cV1ClientEvent::addressed: given = 0; break;
        case I2cV1ClientEvent::byte_received: heard.push_back(Client::take()); break;
        case I2cV1ClientEvent::byte_wanted: Client::give(zeros ? uint8_t{0} : there(given++)); break;
        case I2cV1ClientEvent::nacked: ++closes; (void)Client::flush(); break;
        case I2cV1ClientEvent::stop: ++stops; break;
        default: break;
    }
}

/// The machine at time zero, every task of the one before let go first: the
/// count of a line's users is the driver's and not the machine's.
void anew(const SimPace& pace, const SimDmaPace& dma = {.beat = 2}) {
    if (!SimBus::mapped(&H::regs())) {
        Chip::reset(pace, dma);   // the first test of a run
    }
    Host::release();
    DmaHost::release();
    Client::release();
    Chip::reset(pace, dma);
}
/// Both ends up, the host `Task`; the vectors count what they are told.
template <typename Task>
void link(const SimPace& pace, const SimDmaPace& dma = {.beat = 2}) {
    anew(pace, dma);
    SimPads::join({'B', 6}, {'B', 10});
    SimPads::join({'B', 7}, {'B', 12});
    SimBus::handler(H::event_irq, [] { ends += Task::isr(); });
    SimBus::handler(H::error_irq, [] { ends += Task::error_isr(); });
    SimBus::handler(P::event_irq, [] { serve(Client::service()); });
    SimBus::handler(P::error_irq, [] { serve(Client::error_service()); });
    SimBus::handler(tx_line, [] { ends += Task::dma_isr(); });
    SimBus::handler(rx_line, [] { ends += Task::dma_isr(); });
    REQUIRE(Task::init(Slow::clock, {.internal_pull_up = true}));
    REQUIRE(Client::init(Slow::clock, {.own = at}, {.internal_pull_up = true}));
}
template <typename Task>
typename Task::Request ask(uint8_t to, uint8_t tx, uint8_t rx, I2cEngine engine) {
    for (size_t i = 0; i < out.size(); ++i) {
        out[i] = static_cast<uint8_t>(i * 29u + 5u);
    }
    in.fill(0xEE);
    heard.clear();
    ends = stops = closes = 0;
    typename Task::Request r{};
    r.addr = to;
    r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(out.data()));
    r.tx_len = tx;
    r.rx = lend<Lease::reply>(in.data());
    r.rx_len = rx;
    r.engine = engine;
    return r;
}
/// Until `cond`, a tenth of a second of the machine at most.
template <typename Cond>
bool until(Cond cond) {
    for (unsigned i = 0; i < 1'600'000u && !cond(); ++i) {
        SimBus::advance(4);
    }
    return cond();
}
bool told() {
    for (unsigned i = 0; i < 100'000u && ends == 0u; ++i) {
        SimBus::advance(16);
    }
    // A second end would show, and the client is as late as the host.
    for (unsigned i = 0; i < 10'000u; ++i) {
        SimBus::advance(16);
    }
    return ends == 1u;
}
template <typename Task>
bool crosses(uint8_t tx, uint8_t rx, I2cEngine engine) {
    const bool begun = !Task::start(ask<Task>(at, tx, rx, engine));
    bool ok = begun && told() && Task::status() == i2c_ok && stops + closes == 1u && heard.size() == tx && in[rx] == 0xEEu;
    for (uint8_t i = 0; ok && i < tx; ++i) {
        ok = heard[i] == out[i];
    }
    for (uint8_t i = 0; ok && i < rx; ++i) {
        ok = in[i] == there(i);
    }
    return ok;
}
void no_breach() {
    const auto broken = SimBus::take_breaches();
    INFO("breaches:\n" << joined(broken));
    CHECK(broken.empty());
}
bool stream_runs(uint8_t s) { return SimDmaV2Chip::model<1>().running(s); }
/// The receive stream has stopped at an error not yet served.
bool stream_failed() { return !stream_runs(rx_stream) && SimBus::raised(rx_line); }
uint32_t enables() { return H::regs().CR2 & Enable::all; }

} // namespace

TEST_CASE("the interrupts of a request are its events, its bytes and its end, no more") {
    struct Case {
        uint8_t tx, rx;
        unsigned events, streams;
    };
    // SB and ADDR of each address, then: a write's bytes past the two the ADDR
    // entry loads, and BTF; a read's bytes down to three, and two BTFs, or the
    // one entry of a read of one or two. The repeated START behind a written
    // byte costs its TXE from two bytes on.
    link<Host>({.access = 4, .latency = 6});
    for (const Case& c : {Case{0, 0, 2, 0}, Case{1, 0, 3, 0}, Case{2, 0, 3, 0}, Case{9, 0, 10, 0}, Case{0, 1, 3, 0},
                          Case{0, 2, 3, 0}, Case{0, 3, 4, 0}, Case{0, 9, 10, 0}, Case{1, 1, 5, 0}, Case{2, 1, 6, 0},
                          Case{3, 5, 10, 0}}) {
        CAPTURE(c.tx);
        CAPTURE(c.rx);
        const auto before = SimBus::entries(H::event_irq);
        const auto errors = SimBus::entries(H::error_irq);
        CHECK(crosses<Host>(c.tx, c.rx, I2cEngine::interrupt));
        CHECK(SimBus::entries(H::event_irq) - before == c.events);
        CHECK(SimBus::entries(H::error_irq) == errors);
    }
    // With the engines SB, ADDR and a write's BTF, or the TXE the repeated
    // START is asked at, and one end a stream; a read of two takes none.
    link<DmaHost>({.access = 4, .latency = 6});
    for (const Case& c : {Case{1, 0, 3, 1}, Case{9, 0, 3, 1}, Case{0, 1, 2, 1}, Case{0, 2, 3, 0}, Case{0, 3, 2, 1},
                          Case{0, 9, 2, 1}, Case{3, 5, 5, 2}, Case{3, 2, 6, 1}}) {
        CAPTURE(c.tx);
        CAPTURE(c.rx);
        const auto before = SimBus::entries(H::event_irq);
        const auto streams = SimBus::entries(tx_line) + SimBus::entries(rx_line);
        CHECK(crosses<DmaHost>(c.tx, c.rx, I2cEngine::dma));
        CHECK(SimBus::entries(H::event_irq) - before == c.events);
        CHECK(SimBus::entries(tx_line) + SimBus::entries(rx_line) - streams == c.streams);
        CHECK_FALSE(Slow::HostTx::busy());
    }
    // The same host asked for the interrupt leaves its streams alone.
    const auto streams = SimBus::entries(tx_line) + SimBus::entries(rx_line);
    CHECK(crosses<DmaHost>(9, 9, I2cEngine::interrupt));
    CHECK(SimBus::entries(tx_line) + SimBus::entries(rx_line) == streams);
    no_breach();
}

TEST_CASE("a stream that fails at any beat: one i2c_v1_dma_fault, the wire let go by a STOP, the next request exact") {
    struct Case {
        uint8_t tx, rx, stream;
        uint32_t good;
    };
    for (const Case& c : {Case{9, 0, tx_stream, 0}, Case{9, 0, tx_stream, 1}, Case{9, 0, tx_stream, 4},
                          Case{9, 0, tx_stream, 8}, Case{0, 9, rx_stream, 0}, Case{0, 9, rx_stream, 4},
                          Case{0, 9, rx_stream, 7}, Case{0, 9, rx_stream, 8}, Case{0, 1, rx_stream, 0},
                          Case{0, 3, rx_stream, 1}, Case{4, 4, tx_stream, 1}, Case{4, 4, rx_stream, 2},
                          Case{4, 4, rx_stream, 3}}) {
        for (const uint32_t latency : {0u, 900u, 7'000u}) {   // up to a byte's time late
            CAPTURE(c.tx);
            CAPTURE(c.rx);
            CAPTURE(c.good);
            CAPTURE(latency);
            link<DmaHost>({.access = 4, .latency = latency});
            SimDmaV2Chip::model<1>().fail_after(c.stream, c.good);
            CHECK_FALSE(DmaHost::start(ask<DmaHost>(at, c.tx, c.rx, I2cEngine::dma)));
            CHECK(told());
            CHECK(DmaHost::status() == i2c_v1_dma_fault);
            CHECK(DmaHost::lines_high());
            CHECK_FALSE(H::busy());
            CHECK(stops + closes == 1u);
            CHECK(enables() == Enable::error);
            CHECK_FALSE(stream_runs(tx_stream));
            CHECK_FALSE(stream_runs(rx_stream));
            CHECK(crosses<DmaHost>(5, 5, I2cEngine::dma));
            CHECK(crosses<DmaHost>(5, 5, I2cEngine::interrupt));
            no_breach();
        }
    }
}

TEST_CASE("a stream's error served anywhere in the bytes behind it: the read still ends with its STOP") {
    // Every quarter of a bit over two bytes and a half, the acknowledges
    // included; the error at the second item of nine, and at each of the last
    // five, where LAST and the count of the stream come in. The client answers
    // at once, and its bytes are zeros: an SDA it holds stays low. Each with
    // the item that failed counted in SxNDTR and not.
    for (const uint32_t place : {1u, 4u, 5u, 6u, 7u, 8u, 14u, 15u, 16u, 17u, 18u}) {
        const uint32_t good = place % 10u;
        const bool counted = place < 10u;
        for (uint32_t late = 0; late < 24u * bit; late += bit / 4u) {
            CAPTURE(good);
            CAPTURE(counted);
            CAPTURE(late);
            link<DmaHost>({.access = 4});
            zeros = true;
            SimBus::disable(rx_line);
            SimDmaV2Chip::model<1>().fail_after(rx_stream, good, counted);
            CHECK_FALSE(DmaHost::start(ask<DmaHost>(at, 0, 9, I2cEngine::dma)));
            REQUIRE(until([] { return stream_failed(); }));
            SimBus::advance(late + 1u);
            SimBus::enable(rx_line);
            CHECK(told());
            CHECK(DmaHost::status() == i2c_v1_dma_fault);
            CHECK(closes == 1u);
            CHECK(DmaHost::lines_high());
            CHECK_FALSE(H::busy());
            zeros = false;
            CHECK(crosses<DmaHost>(2, 5, I2cEngine::dma));
            no_breach();
        }
    }
}

TEST_CASE("a stream's error and a byte refused in one write: one end, and the wire let go") {
    for (const uint32_t latency : {0u, 2'000u}) {
        CAPTURE(latency);
        link<DmaHost>({.access = 4, .latency = latency});
        SimDmaV2Chip::model<1>().fail_after(tx_stream, 1);
        CHECK_FALSE(DmaHost::start(ask<DmaHost>(at, 9, 0, I2cEngine::dma)));
        REQUIRE(until([] { return SimBus::entries(tx_line) != 0u; }));
        // The stream has failed with a byte in flight, which nobody takes now.
        Client::release();
        CHECK(told());
        CHECK(DmaHost::status() == i2c_v1_dma_fault);
        CHECK(DmaHost::lines_high());
        CHECK_FALSE(H::flag(Flag::ack_failure));
        no_breach();
    }
}

TEST_CASE("a stream's error with no tenure in flight moves nothing") {
    link<DmaHost>({.access = 4});
    CHECK(crosses<DmaHost>(3, 3, I2cEngine::dma));
    // The host's own stream, in somebody else's hands for a moment.
    static std::array<uint8_t, 4> sink{};
    SimDmaV2Chip::model<1>().fail_after(rx_stream, 0);
    SimDmaV2Chip::model<1>().request(rx_stream, 1, {[](const void*) { return true; }});
    const uint32_t cr1 = H::regs().CR1;
    const uint32_t cr2 = H::regs().CR2;
    const auto before = SimBus::entries(rx_line);
    CHECK(Slow::HostRx::start(std::span<uint8_t>(sink)));
    SimBus::advance(2'000);
    CHECK(SimBus::entries(rx_line) - before == 1u);
    CHECK(H::regs().CR1 == cr1);
    CHECK(H::regs().CR2 == cr2);
    CHECK(DmaHost::status() == i2c_ok);
    CHECK(ends == 1u);
}

TEST_CASE("a stream held off costs time and no byte, wherever it is held") {
    // Another stream of the controller, never pausing, on the highest level.
    using Other = Copies<Chip>;
    struct Case {
        uint8_t tx, rx;
        uint8_t left;   ///< items of the read, or of the write, left when it begins
    };
    for (const Case& c : {Case{0, 1, 1}, Case{0, 2, 2}, Case{0, 3, 3}, Case{0, 3, 2}, Case{0, 3, 1}, Case{0, 8, 3},
                          Case{0, 8, 2}, Case{0, 8, 1}, Case{6, 0, 5}, Case{6, 0, 1}, Case{3, 3, 1}}) {
        CAPTURE(c.tx);
        CAPTURE(c.rx);
        CAPTURE(c.left);
        link<DmaHost>({.access = 4}, {.beat = 64});
        const auto before = SimBus::entries(H::event_irq);
        CHECK_FALSE(DmaHost::start(ask<DmaHost>(at, c.tx, c.rx, I2cEngine::dma)));
        const uint8_t stream = c.rx != 0u ? rx_stream : tx_stream;
        REQUIRE(until([&] {
            return c.rx == 2u ? closes == 0u && H::host()
                              : stream_runs(stream) && SimDmaV2Chip::model<1>().left(stream) == c.left;
        }));
        Other::run(true);
        for (unsigned i = 0; i < 40u * bit / 16u; ++i) {   // four bytes' time
            Other::feed();
            SimBus::advance(16);
        }
        CHECK(Other::blocks != 0u);
        Other::run(false);
        CHECK(told());
        CHECK(DmaHost::status() == i2c_ok);
        CHECK(stops + closes == 1u);
        CHECK(heard.size() == c.tx);
        bool exact = in[c.rx] == 0xEEu;
        for (uint8_t i = 0; i < c.rx; ++i) {
            exact = exact && in[i] == there(i);
        }
        CHECK(exact);
        // The wait is nobody's interrupt: the entries of a request not held.
        CHECK(SimBus::entries(H::event_irq) - before == (c.tx != 0u && c.rx != 0u ? 5u : c.rx > 2u || c.rx == 1u ? 2u : 3u));
        CHECK(crosses<DmaHost>(3, 3, I2cEngine::dma));
        no_breach();
    }
}

TEST_CASE("an entry of the vectors with nothing due moves nothing, wherever it falls") {
    struct Case {
        uint8_t tx, rx;
        I2cEngine engine;
    };
    for (const Case& c : {Case{3, 0, I2cEngine::interrupt}, Case{2, 1, I2cEngine::interrupt}, Case{0, 5, I2cEngine::interrupt},
                          Case{1, 2, I2cEngine::interrupt}, Case{4, 0, I2cEngine::dma}, Case{3, 3, I2cEngine::dma},
                          Case{1, 1, I2cEngine::dma}}) {
        for (uint32_t offset = 0; offset < 2u * bit; offset += bit / 5u) {
            CAPTURE(c.tx);
            CAPTURE(c.rx);
            CAPTURE(offset);
            link<DmaHost>({.access = 4}, {.beat = 64});
            CHECK_FALSE(DmaHost::start(ask<DmaHost>(at, c.tx, c.rx, c.engine)));
            SimBus::advance(offset + 1u);
            for (unsigned i = 0; i < 100u && ends == 0u; ++i) {
                SimBus::set_pending(H::event_irq);
                SimBus::set_pending(H::error_irq);
                SimBus::set_pending(tx_line);
                SimBus::set_pending(rx_line);
                SimBus::advance(2u * bit);
            }
            CHECK(ends == 1u);
            CHECK(DmaHost::status() == i2c_ok);
            SimBus::advance(5u * bit);
            CHECK(stops + closes == 1u);
            bool exact = heard.size() == c.tx && in[c.rx] == 0xEEu;
            for (uint8_t i = 0; exact && i < c.tx; ++i) {
                exact = heard[i] == out[i];
            }
            for (uint8_t i = 0; exact && i < c.rx; ++i) {
                exact = in[i] == there(i);
            }
            CHECK(exact);
            CHECK(crosses<DmaHost>(2, 2, c.engine));
            no_breach();
        }
    }
}

TEST_CASE("a core that takes up to a bit over an access: every end exact") {
    for (const uint32_t access : {16u, 80u, 240u, 320u, 640u}) {
        CAPTURE(access);
        link<DmaHost>({.access = access});
        for (const uint8_t n : {uint8_t{1}, uint8_t{2}, uint8_t{3}, uint8_t{5}}) {
            CAPTURE(n);
            const uint32_t before = Chip::model<1>().counts().received;
            CHECK(crosses<DmaHost>(0, n, I2cEngine::interrupt));
            CHECK(crosses<DmaHost>(n, 0, I2cEngine::interrupt));
            CHECK(crosses<DmaHost>(n, n, I2cEngine::interrupt));
            CHECK(crosses<DmaHost>(n, n, I2cEngine::dma));
            CHECK(Chip::model<1>().counts().received - before == 3u * n);   // none clocked and thrown away
        }
        no_breach();
    }
}

TEST_CASE("vectors late by up to three bytes: every status named, no byte lost") {
    for (const uint32_t latency : {0u, 3'000u, 20'000u}) {
        CAPTURE(latency);
        link<Host>({.access = 4, .latency = latency});
        for (const uint8_t rx : {uint8_t{1}, uint8_t{2}, uint8_t{3}, uint8_t{4}, uint8_t{9}}) {
            CAPTURE(rx);
            CHECK(crosses<Host>(0, rx, I2cEngine::interrupt));
            CHECK(crosses<Host>(1, rx, I2cEngine::interrupt));
            CHECK(crosses<Host>(4, rx, I2cEngine::interrupt));
        }
        CHECK(crosses<Host>(6, 0, I2cEngine::interrupt));
        CHECK_FALSE(Host::start(ask<Host>(0x44, 4, 0, I2cEngine::interrupt)));
        CHECK(told());
        CHECK(Host::status() == i2c_nack_addr);
        CHECK_FALSE(Host::start(ask<Host>(at, 4, 0, I2cEngine::interrupt)));
        REQUIRE(until([] { return !heard.empty(); }));
        Client::acknowledge(false);
        CHECK(told());
        CHECK(Host::status() == i2c_nack_data);
        Client::acknowledge(true);
        // The last byte before a repeated START: its SB may be seen first.
        CHECK_FALSE(Host::start(ask<Host>(at, 1, 2, I2cEngine::interrupt)));
        REQUIRE(until([] { return P::flag(Flag::address) || !P::acknowledging() || P::busy(); }));
        Client::acknowledge(false);
        CHECK(told());
        CHECK((Host::status() == i2c_nack_data || Host::status() == i2c_nack_addr));
        CHECK(in[0] == 0xEEu);
        Client::acknowledge(true);
        CHECK(crosses<Host>(4, 4, I2cEngine::interrupt));
        no_breach();
    }
}

TEST_CASE("the event vector served before the error's: the refused byte is still the answer") {
    // The two vectors have one level each in an interrupt controller, and a
    // program may give the event's the higher. The error's comes after the
    // tenure, or in the address that ends it, acknowledged this time.
    for (const bool inside : {false, true}) {
        CAPTURE(inside);
        link<Host>({.access = 4});
        CHECK_FALSE(Host::start(ask<Host>(at, 1, 2, I2cEngine::interrupt)));
        SimBus::disable(H::error_irq);
        REQUIRE(until([] { return P::host() || P::busy(); }));
        Client::acknowledge(true);
        REQUIRE(until([] { return H::starting() && SimBus::entries(P::event_irq) != 0u; }));
        Client::acknowledge(false);
        if (inside) {
            REQUIRE(until([] { return H::stopping(); }));
            Client::acknowledge(true);
        } else {
            SimBus::advance(20u * bit);
        }
        SimBus::enable(H::error_irq);
        CHECK(told());
        CHECK(Host::status() == i2c_nack_data);
        CHECK(in[0] == 0xEEu);
        CHECK_FALSE(H::flag(Flag::errors));
        CHECK_FALSE(H::busy());
        Client::acknowledge(true);
        CHECK(crosses<Host>(1, 2, I2cEngine::interrupt));
        no_breach();
    }
}

/// Something that happens once, at an instant between two accesses.
struct Moment {
    uint64_t due = SimBus::never;
    void (*what)() = nullptr;

    uint32_t read(uint32_t, uint8_t) { return 0; }
    void write(uint32_t, uint32_t, uint8_t) {}
    uint64_t next() const { return due; }
    void run() {
        due = SimBus::never;
        what();
    }
};

TEST_CASE("clear_errors(): an error raised at any cycle of it stands") {
    link<Host>({.access = 4});
    static Moment moment;
    SimBus::attach(moment);
    // The alert of a device on SMBA, as an error whose instant a test can choose.
    SimPads::join({'A', 1}, {'B', 5});
    H::error_interrupt(false);
    H::smbus({.enabled = true, .host = true});
    Host::claim_smba_pad(true);
    SimBus::advance(bit);
    H::clear_errors(Flag::errors);
    moment.what = [] { SimPads::drive({'A', 1}, false); };
    for (uint32_t after = 1; after <= 16u; ++after) {
        CAPTURE(after);
        moment.due = SimBus::now() + after;
        H::clear_errors(Flag::ack_failure);
        SimBus::advance(40);
        CHECK(H::flag(Flag::smb_alert));
        SimPads::let_go({'A', 1});
        SimBus::advance(bit);
        H::clear_errors(Flag::smb_alert);
        CHECK_FALSE(H::flag(Flag::smb_alert));
    }
    no_breach();
}

TEST_CASE("pe_cycle(): a handler at any cycle of it finds PE and ACK up") {
    link<Host>({.access = 4, .entry = 1});
    static Moment moment;
    SimBus::attach(moment);
    static constexpr uint8_t line = 120;
    static unsigned seen, whole;
    seen = whole = 0;
    SimBus::handler(line, [] {
        ++seen;
        whole += P::enabled() && P::acknowledging() ? 1u : 0u;
    });
    SimBus::wire(line, [](const void*) { return false; }, nullptr);   // software alone raises it
    SimBus::enable(line);
    moment.what = [] { SimBus::set_pending(line); };
    for (uint32_t after = 1; after <= 60u; ++after) {
        moment.due = SimBus::now() + after;
        P::pe_cycle();
        SimBus::advance(80);
    }
    CHECK(seen == 60u);
    CHECK(whole == seen);
    SimBus::disable(line);
    no_breach();
}

TEST_CASE("clear_addr(): the pair of reads, whoever read SR1 before") {
    link<Host>({.access = 4});
    SimBus::disable(P::event_irq);
    (void)P::status1();
    (void)P::status2();
    CHECK_FALSE(Host::start(ask<Host>(at, 1, 0, I2cEngine::interrupt)));
    // The match, seen with no access of this end.
    REQUIRE(until([] { return (Chip::model<2>().peek(I2cV1Regs::Sr1::reg) & Flag::address) != 0u; }));
    CHECK((P::clear_addr() & I2cV1Regs::Sr2::busy) != 0u);
    CHECK_FALSE(P::flag(Flag::address));
    SimBus::enable(P::event_irq);
    CHECK(told());
    CHECK(Host::status() == i2c_ok);
    CHECK(heard.size() == 1u);
    no_breach();
}

TEST_CASE("init() behind a request at 400 kHz and inside one: 100 kHz in the registers, and no tenure") {
    link<Host>({.access = 4});
    auto r = ask<Host>(at, 1, 1, I2cEngine::interrupt);
    r.speed = I2cV1Speed::fast_400k;
    CHECK_FALSE(Host::start(r));
    CHECK(told());
    CHECK(H::timing() == Host::timing_of(I2cV1Speed::fast_400k));
    CHECK(Host::init(Slow::clock, {.internal_pull_up = true}));
    CHECK(H::timing() == Host::timing_of(I2cV1Speed::standard_100k));
    CHECK(crosses<Host>(2, 2, I2cEngine::interrupt));
    no_breach();
    CHECK_FALSE(Host::start(ask<Host>(at, 3, 0, I2cEngine::interrupt)));
    SimBus::advance(12u * bit);
    CHECK_FALSE(Host::idle());
    CHECK(Host::init(Slow::clock, {.internal_pull_up = true}));
    CHECK(Host::idle());
    CHECK(Host::prepare(Slow::Clock::hz) == ClockReady::ready);
    SimBus::advance(bit);
    CHECK(ends == 0u);
    P::pe_cycle();   // the far end was left inside a tenure
    CHECK(crosses<Host>(2, 2, I2cEngine::interrupt));
    SimBus::take_breaches();
}

TEST_CASE("a bus error out of nothing is counted and changes nothing") {
    link<Host>({.access = 4});
    Host::clear_spurious_bus_errors();
    Chip::model<1>().choices.stray_bus_error = true;
    CHECK(crosses<Host>(3, 3, I2cEngine::interrupt));
    CHECK(Host::spurious_bus_errors() == 1u);
    CHECK_FALSE(H::flag(Flag::errors));
    no_breach();
}

TEST_CASE("a START that never comes out: nobody is told, and recover() is the way back") {
    for (const I2cEngine engine : {I2cEngine::interrupt, I2cEngine::dma}) {
        link<DmaHost>({.access = 4});
        Chip::model<1>().choices.start_deaf = true;
        CHECK_FALSE(DmaHost::start(ask<DmaHost>(at, 3, 3, engine)));
        SimBus::advance(100u * bit);
        CHECK(ends == 0u);
        CHECK(H::starting());
        CHECK_FALSE(DmaHost::idle());
        CHECK(DmaHost::prepare(Slow::Clock::hz) == ClockReady::busy);
        CHECK(DmaHost::recover());
        CHECK(DmaHost::idle());
        CHECK(crosses<DmaHost>(3, 3, engine));
        no_breach();
    }
}

TEST_CASE("a START where the address should have been acknowledged: i2c_bus_error, and no endless handler") {
    // Nobody at the address and the error vector away: a START the resource
    // asks for goes out, and its SB stands in an address phase.
    for (const uint8_t rx : {uint8_t{0}, uint8_t{4}}) {
        CAPTURE(rx);
        link<DmaHost>({.access = 4});
        SimBus::disable(H::error_irq);
        CHECK_FALSE(DmaHost::start(ask<DmaHost>(0x44, rx == 0u ? 3 : 0, rx, I2cEngine::dma)));
        REQUIRE(until([] { return H::flag(Flag::ack_failure); }));
        CHECK(stream_runs(rx_stream) == (rx != 0u));
        const auto before = SimBus::entries(H::event_irq);
        H::start();
        CHECK(told());
        CHECK(DmaHost::status() == i2c_bus_error);
        CHECK(SimBus::entries(H::event_irq) - before == 1u);
        CHECK_FALSE(stream_runs(rx_stream));
        CHECK(DmaHost::lines_high());
        CHECK_FALSE(H::flag(Flag::start_bit));
        SimBus::enable(H::error_irq);
        SimBus::advance(bit);
        CHECK(ends == 1u);
        CHECK(crosses<DmaHost>(3, 3, I2cEngine::dma));
        SimBus::take_breaches();
    }
}

TEST_CASE("a flag nobody armed for: the host's vector takes its enables down and ends nothing") {
    link<Host>({.access = 4});
    ends = 0;
    H::event_interrupt(true);
    H::start();   // the resource's, with no tenure
    SimBus::advance(5u * bit);
    CHECK(H::flag(Flag::start_bit));
    CHECK(enables() == Enable::error);
    CHECK(SimBus::entries(H::event_irq) == 1u);
    H::data(0x44 << 1);   // nobody's: its AF is the error vector's, and no end either
    SimBus::advance(15u * bit);
    CHECK_FALSE(H::flag(Flag::ack_failure));
    H::stop();
    SimBus::advance(5u * bit);
    CHECK(ends == 0u);
    CHECK(crosses<Host>(2, 2, I2cEngine::interrupt));
    no_breach();
}

/// The third instance on the wires, a controller by the resource's verbs.
using T = I2cV1<Chip, 3>;
void third_up() {
    SimPads::join({'A', 8}, {'B', 10});
    SimPads::join({'C', 9}, {'B', 12});
    T::bus_clock(true);
    Chip::Pad<SimPinSel{'A', 8, SimPinFunction::af4}>::function(SimPinFunction::af4, {.pull = SimPull::up, .open_drain = true});
    Chip::Pad<SimPinSel{'C', 9, SimPinFunction::af4}>::function(SimPinFunction::af4, {.pull = SimPull::up, .open_drain = true});
    T::software_reset();
    T::timing(H::timing());
    T::enable();
}
void third_down() {
    T::disable();
    SimBus::advance(100);
    T::bus_clock(false);
}
/// A general call, up to its acknowledge.
bool third_calls() {
    T::start();
    if (!until([] { return T::flag(Flag::start_bit); })) {
        return false;
    }
    T::data(0x00);
    return until([] { return T::flag(Flag::address); });
}

TEST_CASE("arbitration lost to a controller of the same write: no stream left running") {
    for (const uint8_t rx : {uint8_t{0}, uint8_t{4}}) {
        CAPTURE(rx);
        link<DmaHost>({.access = 4});
        third_up();
        auto r = ask<DmaHost>(at, 6, rx, I2cEngine::dma);
        out.fill(0xFF);
        CHECK_FALSE(DmaHost::start(r));
        T::start();
        REQUIRE(until([] { return T::flag(Flag::start_bit); }));
        T::data(at << 1);
        REQUIRE(until([] { return T::flag(Flag::address); }));
        (void)T::clear_addr();
        REQUIRE(until([] { return T::flag(Flag::tx_empty); }));
        T::data(0x7F);
        CHECK(told());
        CHECK(DmaHost::status() == i2c_arb_lost);
        CHECK_FALSE(stream_runs(tx_stream));
        CHECK_FALSE(stream_runs(rx_stream));
        CHECK(enables() == Enable::error);
        CHECK(T::host());   // the winner's tenure goes on
        T::stop();
        REQUIRE(until([] { return !H::busy(); }));
        CHECK(crosses<DmaHost>(5, 5, I2cEngine::dma));
        third_down();
        no_breach();
    }
}

TEST_CASE("another controller's general call between tenures: a host that has read does not answer it") {
    // OAR1 has no enable, so a block answers address 0 while ACK is up. ACK was
    // up in each of these tenures: a run LAST refused the end of, an address
    // nobody answered, an address lost to a smaller one.
    enum class Before : uint8_t { a_run, a_refusal, a_loss };
    for (const Before b : {Before::a_run, Before::a_refusal, Before::a_loss}) {
        CAPTURE(static_cast<int>(b));
        link<DmaHost>({.access = 4});
        third_up();
        if (b == Before::a_run) {
            CHECK(crosses<DmaHost>(0, 3, I2cEngine::dma));
        } else {
            CHECK_FALSE(DmaHost::start(ask<DmaHost>(0x44, 0, 3, I2cEngine::dma)));
            if (b == Before::a_loss) {
                T::start();
                REQUIRE(until([] { return T::flag(Flag::start_bit); }));
                T::data(0x08 << 1);   // nobody's
            }
            CHECK(told());
            CHECK(DmaHost::status() == (b == Before::a_loss ? i2c_arb_lost : i2c_nack_addr));
            if (b == Before::a_loss) {
                REQUIRE(until([] { return T::flag(Flag::ack_failure); }));
                T::clear_errors(Flag::ack_failure);
                T::stop();
            }
        }
        REQUIRE(until([] { return !H::busy() && !T::busy() && !H::stopping() && !T::stopping(); }));
        CHECK_FALSE(H::acknowledging());
        T::start();
        REQUIRE(until([] { return T::flag(Flag::start_bit); }));
        T::data(0x00);
        CHECK(until([] { return T::flag(Flag::ack_failure); }));
        CHECK_FALSE(H::flag(Flag::address));
        T::clear_errors(Flag::ack_failure);
        T::stop();
        REQUIRE(until([] { return !H::busy(); }));
        CHECK(crosses<DmaHost>(2, 2, I2cEngine::interrupt));
        third_down();
        no_breach();
    }
}

TEST_CASE("another controller's general call to a host whose program left ACK up: the next request is not in its way") {
    link<DmaHost>({.access = 4});
    CHECK(crosses<DmaHost>(0, 3, I2cEngine::dma));
    H::ack(true);   // the resource's
    third_up();
    REQUIRE(third_calls());
    CHECK(DmaHost::start(ask<DmaHost>(at, 2, 2, I2cEngine::interrupt)));   // that tenure is on the wire
    CHECK_FALSE(H::flag(Flag::address));
    (void)T::clear_addr();
    REQUIRE(until([] { return T::flag(Flag::tx_empty); }));
    T::stop();
    REQUIRE(until([] { return !H::busy(); }));
    CHECK(H::flag(Flag::stop));
    const auto before = SimBus::entries(H::event_irq);
    CHECK(crosses<DmaHost>(1, 1, I2cEngine::interrupt));
    CHECK_FALSE(H::flag(Flag::stop));
    CHECK(SimBus::entries(H::event_irq) - before == 5u);   // the request's own
    third_down();
    no_breach();
}

TEST_CASE("the host's vector finds another's STOP: cleared, but not while a START stands") {
    for (const bool asked : {false, true}) {
        CAPTURE(asked);
        link<Host>({.access = 4});
        H::ack(true);
        third_up();
        REQUIRE(third_calls());
        (void)H::clear_addr();
        if (asked) {
            H::start();   // the resource's: it waits for the bus, and CR1 with it
        }
        H::event_interrupt(true);
        (void)T::clear_addr();
        REQUIRE(until([] { return T::flag(Flag::tx_empty); }));
        T::stop();
        REQUIRE(until([] { return SimBus::entries(H::event_irq) != 0u; }));
        no_breach();
        CHECK(H::flag(Flag::stop) == asked);
        CHECK(enables() == Enable::error);
        SimBus::advance(3u * bit);
        CHECK(H::flag(Flag::start_bit) == asked);
        third_down();
        CHECK(Host::recover());
        P::pe_cycle();
        CHECK(crosses<Host>(2, 2, I2cEngine::interrupt));
        SimBus::take_breaches();
    }
}

TEST_CASE("start(): ACK and POS of the read before are down with its START, and a line fallen just now is seen") {
    link<Host>({.access = 1});
    for (const uint8_t rx : {uint8_t{2}, uint8_t{5}}) {
        CHECK(crosses<Host>(0, rx, I2cEngine::interrupt));
        H::acknowledge_as(Cr1::ack | Cr1::pos);   // whatever it left
        CHECK_FALSE(Host::start(ask<Host>(at, 1, 0, I2cEngine::interrupt)));
        CHECK((H::regs().CR1 & (Cr1::ack | Cr1::pos)) == 0u);
        CHECK(told());
    }
    // BUSY follows a line through the filters; the pad says it at once.
    SimPads::join({'A', 0}, {'B', 12});
    CHECK_FALSE(H::busy());
    SimPads::drive({'A', 0}, false);
    CHECK(Host::start(ask<Host>(at, 1, 0, I2cEngine::interrupt)));
    CHECK(Host::status() == i2c_line_held);
    CHECK_FALSE(H::starting());
    SimPads::let_go({'A', 0});
    SimBus::advance(20u * bit);
    P::pe_cycle();
    CHECK(Host::recover());
    CHECK(crosses<Host>(1, 1, I2cEngine::interrupt));
    SimBus::take_breaches();
}

TEST_CASE("start() inside another controller's tenure: i2c_bus_busy wherever in a byte it falls") {
    for (uint32_t offset = 0; offset < 35u; ++offset) {
        CAPTURE(offset);
        link<Host>({.access = 4});
        ends = 0;
        const auto unwedged = Host::unwedges();
        third_up();
        T::disable();   // at 10 kHz, SMBus's floor: a line may be still for 50 us
        auto slow = H::timing();
        slow.ccr = static_cast<uint16_t>(10u * slow.ccr);
        T::timing(slow);
        T::enable();
        T::start();
        REQUIRE(until([] { return T::flag(Flag::start_bit); }));
        T::data(at << 1);
        SimBus::advance(offset * bit * 2u);
        CHECK(Host::start(ask<Host>(at, 2, 0, I2cEngine::interrupt)));
        CHECK(Host::status() == i2c_bus_busy);
        CHECK(Host::unwedges() == unwedged);
        REQUIRE(until([] { return T::flag(Flag::address); }));
        (void)T::clear_addr();
        T::stop();
        REQUIRE(until([] { return !H::busy(); }));
        third_down();
        no_breach();
    }
}

TEST_CASE("a client's commit() between two requests: its vectors stay armed") {
    link<Host>({.access = 4});
    CHECK(crosses<Host>(2, 2, I2cEngine::interrupt));
    const uint32_t armed = P::regs().CR2 & Enable::all;
    Client::commit(Slow::clock.hz / 2u);
    CHECK((P::regs().CR2 & Enable::all) == armed);
    Client::commit(Slow::clock.hz);
    CHECK(crosses<Host>(2, 2, I2cEngine::interrupt));
    no_breach();
}

TEST_CASE("unstick()'s STOP: the listeners hear it, and a clock held or a wait refused inside it is told") {
    enum class Inside : uint8_t { nothing, clock_held, stop_refused, rest_refused };
    static Inside inside;
    static uint8_t step;
    static uint32_t third;
    static Moment moment;
    // Watched at every cycle: SDA let go in the low half of the third pulse,
    // then what the case wants in the STOP behind it.
    moment.what = [] {
        const bool scl = SimPads::level({'B', 6});
        const bool sda = SimPads::level({'B', 7});
        if (step == 0u && SimPads::falls({'B', 6}) == third) {
            SimPads::let_go({'A', 0});
            step = 1;
        } else if (step == 1u && scl) {
            SimChip::refuse_waits = inside == Inside::stop_refused;
            step = 2;
        } else if (step == 2u && !sda) {
            SimChip::refuse_waits = inside == Inside::rest_refused;   // one wait alone is refused
            if (inside == Inside::clock_held) {
                SimPads::drive({'A', 1}, false);
            }
            step = 3;
            return;
        }
        moment.due = SimBus::now() + 1u;
    };
    for (const Inside i : {Inside::nothing, Inside::clock_held, Inside::stop_refused, Inside::rest_refused}) {
        CAPTURE(static_cast<int>(i));
        link<Host>({.access = 4});
        SimBus::attach(moment);
        SimPads::join({'A', 0}, {'B', 12});
        SimPads::join({'A', 1}, {'B', 10});
        SimPads::drive({'A', 0}, false);   // with SCL high: a START to whoever listens
        SimBus::advance(2'000);
        CHECK(P::busy());
        inside = i;
        step = 0;
        third = SimPads::falls({'B', 6}) + 3u;
        moment.due = SimBus::now() + 1u;
        const uint8_t answer = Host::unstick();
        moment.due = SimBus::never;
        SimChip::refuse_waits = false;
        SimPads::let_go({'A', 1});
        CHECK(answer == (i == Inside::nothing      ? 3u
                         : i == Inside::clock_held ? i2c_unstick_clock_held
                                                   : i2c_unstick_untimed));
        CHECK(step == 3u);
        if (i == Inside::nothing) {
            CHECK_FALSE(P::busy());
            CHECK(Host::recover());
            CHECK(crosses<Host>(2, 2, I2cEngine::interrupt));
        }
        no_breach();
    }
}

TEST_CASE("unstick(): no pad moves without its wait, and nine pulses are the most it makes") {
    link<Host>({.access = 4});
    const auto falls = SimPads::falls({'B', 6});
    SimChip::refuse_waits = true;
    CHECK(Host::unstick() == i2c_unstick_untimed);
    CHECK(SimPads::mode({'B', 6}) == SimPadMode::function);
    SimChip::refuse_waits = false;
    CHECK(Host::unstick() == 0u);
    CHECK(SimPads::falls({'B', 6}) == falls);
    CHECK(enables() == Enable::error);
    // A data line nobody lets go of: nine pulses and no clock for the STOP.
    SimPads::join({'A', 0}, {'B', 12});
    SimPads::drive({'A', 0}, false);
    CHECK(Host::unstick() == i2c_unstick_short);
    CHECK(SimPads::falls({'B', 6}) == falls + 9u);
    SimPads::let_go({'A', 0});
    CHECK(Host::recover());
    P::pe_cycle();
    CHECK(crosses<Host>(2, 2, I2cEngine::interrupt));
    no_breach();
}

/// A target transmitter abandoned in bit `clocked` of `v`, a zero, SCL high;
/// then the host brought up over that wire, and its unstick().
struct Freed {
    uint8_t pulses;
    bool high;   ///< SDA, read before anything else touches the wire
};
Freed abandoned(uint8_t v, uint8_t clocked) {
    using Hand = I2cHand<SuiteTools<Slow>, Chip, first_pins, SimPull::up>;
    link<Host>({.access = 4});
    Host::release();
    Hand::take();
    SimBus::disable(P::event_irq);
    SimBus::disable(P::error_irq);
    Hand::start();
    (void)Hand::address(at, true);
    (void)P::clear_addr();
    REQUIRE(until([] { return P::flag(Flag::tx_empty); }));
    P::data(v);
    for (uint8_t i = 1; i < clocked; ++i) {
        (void)Hand::bit(true);
    }
    Hand::sda(true);
    Hand::raise();
    SimBus::advance(1'000);
    REQUIRE_FALSE(Hand::data_high());
    REQUIRE(Host::init(Slow::clock, {.internal_pull_up = true}));
    const uint8_t pulses = Host::unstick();
    return {pulses, SimPads::level({'B', 7})};
}

TEST_CASE("unstick() against a target abandoned in any zero of any byte: SDA let go at its next one or the ninth") {
    for (unsigned v = 0; v < 256u; ++v) {
        for (uint8_t clocked = 1; clocked <= 8u; ++clocked) {
            if (((v >> (8u - clocked)) & 1u) != 0u) {
                continue;
            }
            CAPTURE(v);
            CAPTURE(clocked);
            const Freed f = abandoned(static_cast<uint8_t>(v), clocked);
            CHECK(f.pulses == i2c_clocks_to_free(static_cast<uint8_t>(v), clocked));
            CHECK(f.high);
            no_breach();
        }
    }
}

TEST_CASE("release(): the pads of both roles are analog again") {
    link<Host>({.access = 4});
    Host::claim_smba_pad(true);
    CHECK(SimPads::mode({'B', 5}) == SimPadMode::function);
    CHECK(SimPads::mode({'B', 7}) == SimPadMode::function);
    CHECK(SimPads::mode({'B', 12}) == SimPadMode::function);
    Host::release();
    Client::release();
    for (const SimPadName pad : {SimPadName{'B', 5}, SimPadName{'B', 6}, SimPadName{'B', 7}, SimPadName{'B', 10}, SimPadName{'B', 12}}) {
        CHECK(SimPads::mode(pad) == SimPadMode::analog);
    }
    no_breach();
}

TEST_CASE("fail_over() against a tenure that ends under it: one answer, the vector's or its own") {
    // A probe takes the same cycles each time; the failure falls a cycle later
    // at every turn, from before its last vector to after it.
    link<Host>({.access = 4});
    const auto probe = [] { return !Host::start(ask<Host>(at, 0, 0, I2cEngine::interrupt)); };
    CHECK(probe());
    unsigned whole = 0;
    for (; ends == 0u && whole < 40'000u; ++whole) {
        SimBus::advance(1);
    }
    REQUIRE(ends == 1u);
    unsigned cut = 0, over = 0;
    for (unsigned at_cycle = whole - 150u; at_cycle < whole + 50u; ++at_cycle) {
        CAPTURE(at_cycle);
        SimBus::advance(5u * bit);
        Client::release();   // cut or not, its next tenure starts from nothing
        REQUIRE(Client::init(Slow::clock, {.own = at}, {.internal_pull_up = true}));
        SimBus::advance(bit);
        CHECK(probe());
        for (unsigned i = 0; i < at_cycle; ++i) {
            SimBus::advance(1);
        }
        CHECK(Host::fail_over(Slow::Clock::hz));
        const bool lost = Host::clock_lost();
        CHECK(ends + lost == 1u);
        cut += lost;
        over += ends;
    }
    CHECK(cut != 0u);
    CHECK(over != 0u);
    no_breach();
}

TEST_CASE("fail_over() to the rate a crystal's fall leaves: the tenure cut, the registers solved for it") {
    for (const bool inside : {true, false}) {
        CAPTURE(inside);
        link<Host>({.access = 4});
        if (inside) {
            CHECK_FALSE(Host::start(ask<Host>(at, 3, 0, I2cEngine::interrupt)));
            SimBus::advance(12u * bit);
        }
        CHECK(Host::fail_over(16'000'000));
        CHECK(Host::clock_lost() == inside);
        CHECK_FALSE(Host::clock_lost());
        CHECK(Host::reference_hz() == 4'000'000u);
        CHECK(H::timing() == *i2c_v1_timing_for(4'000'000, I2cV1Speed::standard_100k));
        CHECK(H::enabled());
        Host::commit(Slow::Clock::hz);   // the model's clock never fell
        P::pe_cycle();
        SimBus::advance(bit);
        CHECK(crosses<Host>(2, 2, I2cEngine::interrupt));
        SimBus::take_breaches();
    }
}

TEST_CASE("release() and recover() at any instant of a tenure leave nothing running") {
    for (const uint8_t rx : {uint8_t{0}, uint8_t{6}}) {
        for (uint32_t after = 0; after < 80u * bit; after += 7u * bit / 3u) {
            for (const bool whole : {false, true}) {
                CAPTURE(rx);
                CAPTURE(after);
                CAPTURE(whole);
                link<DmaHost>({.access = 4});
                CHECK_FALSE(DmaHost::start(ask<DmaHost>(at, rx == 0u ? 6 : 0, rx, I2cEngine::dma)));
                SimBus::advance(after + 1u);
                const unsigned before = ends;
                whole ? DmaHost::release() : static_cast<void>(DmaHost::recover());
                CHECK(DmaHost::idle());
                CHECK_FALSE(stream_runs(tx_stream));
                CHECK_FALSE(stream_runs(rx_stream));
                SimBus::advance(30u * bit);
                CHECK(ends == before);
                // The client may be in the middle of a byte.
                Client::release();
                SimBus::advance(bit);
                SimBus::take_breaches();   // PE cleared in a tenure is what release() is for
                if (whole) {
                    CHECK(DmaHost::init(Slow::clock, {.internal_pull_up = true}));
                }
                REQUIRE(Client::init(Slow::clock, {.own = at}, {.internal_pull_up = true}));
                SimBus::advance(bit);
                CHECK(crosses<DmaHost>(3, 3, I2cEngine::dma));
                no_breach();
            }
        }
    }
}

TEST_CASE("the interrupt lines are enabled by an init() and let go by release()") {
    link<Host>({.access = 4});
    for (const uint8_t line : {H::event_irq, H::error_irq, P::event_irq, P::error_irq}) {
        CHECK(SimBus::enabled(line));
    }
    Client::release();
    CHECK(SimBus::enabled(H::event_irq));
    CHECK_FALSE(SimBus::enabled(P::event_irq));
    CHECK_FALSE(SimBus::enabled(P::error_irq));
    Host::release();
    CHECK_FALSE(SimBus::enabled(H::event_irq));
    CHECK_FALSE(SimBus::enabled(H::error_irq));
    no_breach();
}

TEST_CASE("a client that streams all it can: the wire's other end decides, and flush() keeps nothing over") {
    // The byte asked for ahead of the refusal, at every pace of the vectors.
    for (const uint32_t latency : {0u, 1'000u, 5'000u}) {
        CAPTURE(latency);
        link<Host>({.access = 4, .latency = latency});
        for (uint8_t n = 1; n <= 5u; ++n) {
            CHECK(crosses<Host>(0, n, I2cEngine::interrupt));
        }
        no_breach();
    }
}
