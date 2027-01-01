// The suite of ST's I2C, versions 2 and 3 (test/st/i2c_v2_suite.hpp), on the
// block's model (brio/host/sim_i2c_v2.hpp): the letters a board runs, on a
// machine of three instances, under cores from one that polls a register in a
// cycle to one that takes two hundred, on a kernel clock that is the core's
// and on one of its own. A letter must pass on all of them, and the driver
// must break no rule of the manual on the way: the model lists each one broken
// (SimBus::breaches()).
//
// The machine runs it once more with wires as slow as a board's jumpers on the
// pads' own pull-ups.
//
// After the suite, what no board can stage: a DMA channel that fails at a beat
// of the test's choice or is starved for as long as it likes, a wait the
// kernel refuses, a bus error out of nothing, an interrupt that comes late.

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include <string>

#include "host/sim_i2c_v2.hpp"
#include "../st/i2c_v2_suite.hpp"
#include "../st/sim_bench.hpp"

using namespace brio;

namespace {

constexpr StI2cPins<SimPinSel, SimPinSpeed> first_pins{.scl = {'B', 6, SimPinFunction::af4},
                                                       .sda = {'B', 7, SimPinFunction::af4},
                                                       .smba = {'B', 5, SimPinFunction::af4}};
constexpr StI2cPins<SimPinSel, SimPinSpeed> second_pins{.scl = {'B', 10, SimPinFunction::af4},
                                                        .sda = {'B', 12, SimPinFunction::af4},
                                                        .smba = {'B', 11, SimPinFunction::af4}};

/// Copies that never pause while their block lasts, half a byte's time at 100
/// kHz: channel 0, the first between equals and here above them, reading a
/// register of the instance no desk uses as fast as the controller moves.
template <typename Chip>
struct Copies {
    using Engine = SimDmaRx<0, uint8_t>;
    static constexpr uint16_t beats = 1'280;
    static inline uint8_t into = 0;
    static inline bool running = false;
    static inline uint32_t blocks = 0;

    static void run(bool on) {
        using Source = I2cV2<Chip, 3>;
        running = on;
        if (on) {
            Source::bus_clock(true);
            SimDma::request(99, [](const void*) { return true; }, nullptr);
            Engine::arm(Source::rx_address(), 99, SimDmaPriority::very_high);
            blocks = 0;
        } else {
            Engine::stop();
        }
    }
    static void feed() {
        if (running && SimDma::left(0) == 0u) {
            ++blocks;
            (void)Engine::start_discard(&into, beats);
        }
    }
};

/// Two instances of version `R` on two wires, the kernel clock `k`.
template <typename R, SimI2cClock k>
struct SimDesk {
    using Chip = SimI2c<R>;
    using Clock = SimClock<Chip::core_hz>;
    static constexpr Clock clock{};
    static constexpr uint8_t host = 1;
    static constexpr uint8_t client = 2;
    static constexpr auto host_pins = first_pins;
    static constexpr auto client_pins = second_pins;
    static constexpr StI2cSetup<Chip> setup{.kernel = k, .internal_pull_up = true};
    static constexpr StI2cSpeed fastest = StI2cSpeed::fast_plus_1m;
    using HostTx = SimDmaTx<1, uint8_t>;
    using HostRx = SimDmaRx<2, uint8_t>;

    static uint32_t cycles() { return static_cast<uint32_t>(SimBus::now()); }
    /// Sixteen cycles a turn: a bit at 1 MHz is four of them, and nothing here
    /// waits on less.
    static void idle() {
        Copies<Chip>::feed();
        SimBus::advance(16);
    }
    /// Any address does here: the engine's next beat is told to fail.
    static const uint8_t* nowhere(bool source) {
        static std::array<uint8_t, 4> somewhere{0xB2, 0x4D};
        SimDma::fail(source ? HostTx::channel : HostRx::channel, 0);
        return somewhere.data();
    }
    static void others(bool on) { Copies<Chip>::run(on); }
    static bool others_right() { return Copies<Chip>::blocks != 0u; }

    using Console = SimConsole;
    static inline SimBench bench{};
};
using V2 = SimDesk<I2cV2Regs, SimI2cClock::core>;
using V3 = SimDesk<I2cV3Regs, SimI2cClock::fixed>;

/// One instance, and two free pads on its wires.
struct Solo : SimDesk<I2cV2Regs, SimI2cClock::fixed> {
    static constexpr uint8_t client = 1;
    static constexpr auto client_pins = first_pins;
    static constexpr StI2cPins<SimPinSel, SimPinSpeed> hand{.scl = {'B', 10}, .sda = {'B', 12}};
    using HostTx = SimNoEngine;
    using HostRx = SimNoEngine;
    static inline SimBench bench{};
};

/// The same with two channels.
struct SoloDma : Solo {
    using HostTx = SimDmaTx<1, uint8_t>;
    using HostRx = SimDmaRx<2, uint8_t>;
    static inline SimBench bench{};
};

/// A board's wires, raised by the pads' own pull-ups alone: SCL's capacitance
/// and SDA's in picofarads. Two pads pull on each; SDA's jumpers reach a third
/// pad, which brings its capacitance and no pull.
template <typename Base>
struct SlowWires : Base {
    static constexpr StI2cSetup<typename Base::Chip> setup{.kernel = Base::setup.kernel, .internal_pull_up = true,
                                                           .bus = StI2cBusTiming{3000, 300, 250, 0}};
    static constexpr StI2cSpeed fastest = StI2cSpeed::standard_100k;
    static constexpr uint32_t scl_picofarads = 60;
    static constexpr uint32_t sda_picofarads = 130;
    static inline SimBench bench{};

    /// One pull-up of 40 kOhm raises a wire to six tenths of the supply, where
    /// an input reads it high, in 0.92 RC: cycles of the core.
    static constexpr uint32_t rise(uint32_t picofarads) {
        return static_cast<uint32_t>(92ULL * 40'000u * picofarads * (Base::Clock::hz / 1'000'000u) / 100'000'000u);
    }
};

/// The machine at time zero, its wires, and the vectors of `Desk` bound.
template <typename Desk>
void power(const SimPace& pace, const SimDmaPace& dma) {
    using Suite = I2cV2Suite<Desk>;
    using Chip = typename Desk::Chip;
    Chip::reset(pace, dma);
    SimPads::join({'B', 6}, {'B', 10});
    SimPads::join({'B', 7}, {'B', 12});
    SimPads::join({'B', 5}, {'B', 11});
    if constexpr (requires { Desk::scl_picofarads; }) {
        SimPads::slow({'B', 6}, Desk::rise(Desk::scl_picofarads));
        SimPads::slow({'B', 7}, Desk::rise(Desk::sda_picofarads));
    }
    SimBus::handler(I2cV2<Chip, 1>::event_irq, &Suite::host_isr);
    SimBus::handler(I2cV2<Chip, 2>::event_irq, &Suite::client_isr);
    if (!I2cV2<Chip, 1>::one_line) {
        SimBus::handler(I2cV2<Chip, 1>::error_irq, &Suite::host_error_isr);
        SimBus::handler(I2cV2<Chip, 2>::error_irq, &Suite::client_error_isr);
    }
    for (uint8_t channel = 1; channel <= 2u; ++channel) {
        SimDma::wire(channel, static_cast<uint8_t>(8u + channel));
        SimBus::handler(static_cast<uint8_t>(8u + channel), &Suite::dma_isr);
    }
}

struct Core {
    const char* name;
    SimPace pace;
    SimDmaPace dma;
};
constexpr Core cores[] = {
    {"a register a cycle", {.access = 1}, {.beat = 2}},
    {"a Cortex-M's pace", {.access = 8, .jitter = 3, .latency = 6, .seed = 11}, {.beat = 2}},
    {"slow", {.access = 24, .jitter = 12, .latency = 40, .seed = 5}, {.beat = 2}},
    {"slower than most bits", {.access = 200, .jitter = 50, .seed = 3}, {.beat = 2}},
};

std::string joined(const std::vector<std::string>& lines) {
    std::string all;
    for (const std::string& l : lines) {
        all += "  " + l + "\n";
    }
    return all;
}

/// On the cores from `first` to `last`.
template <typename Desk>
void whole_suite(const char* machine, size_t first, size_t last) {
    if (Desk::bench.letters().empty()) {
        I2cV2Suite<Desk>::letters();
    }
    for (const SimLetter& l : Desk::bench.letters()) {
        for (size_t i = first; i <= last; ++i) {
            const Core& core = cores[i];
            const std::string name = std::string("[") + l.key + "] " + l.title + ", " + machine + ", on a core: " + core.name;
            SUBCASE(name.c_str()) {
                power<Desk>(core.pace, core.dma);
                const SimScore s = Desk::bench.run(l);
                INFO(s.text);
                CHECK(s.fail == 0u);
                CHECK(s.pass + s.skipped > 0u);
                const auto broken = SimBus::take_breaches();
                INFO("breaches:\n" << joined(broken));
                CHECK(broken.empty());
            }
        }
    }
}

} // namespace

TEST_CASE("the suite of the I2C on the model of version 2, the kernel clock the core's") { whole_suite<V2>("version 2", 0, 3); }
TEST_CASE("the suite of the I2C on the model of version 3, a kernel clock of its own") { whole_suite<V3>("version 3", 1, 2); }
TEST_CASE("the suite on a chip with one instance") { whole_suite<Solo>("one instance", 1, 1); }
TEST_CASE("the same with a DMA") { whole_suite<SoloDma>("one instance and two channels", 1, 1); }
TEST_CASE("the suite on wires the pads' pull-ups raise, version 2") { whole_suite<SlowWires<V2>>("version 2, slow wires", 0, 3); }
TEST_CASE("the suite on wires the pads' pull-ups raise, version 3") { whole_suite<SlowWires<V3>>("version 3, slow wires", 1, 2); }

// =============================================================================
// What only a simulator can stage
// =============================================================================

namespace {

using Chip = SimI2c<I2cV2Regs>;
using H = I2cV2<Chip, 1>;
using P = I2cV2<Chip, 2>;
using Host = I2cV2Host<Chip, 1, first_pins>;
using DmaHost = I2cV2Host<Chip, 1, first_pins, V2::HostTx, V2::HostRx>;
using Client = I2cV2Client<Chip, 2, second_pins>;
constexpr uint8_t at = 0x33;
constexpr uint8_t tx_channel = V2::HostTx::channel;
constexpr uint8_t rx_channel = V2::HostRx::channel;

unsigned ends = 0;
std::vector<uint8_t> heard;
unsigned stops = 0;
uint8_t given = 0;
bool sending = false;
std::array<uint8_t, 64> out, in;

constexpr uint8_t there(uint8_t i) { return static_cast<uint8_t>(0x91u + 37u * i); }

/// A client that hears everything and answers there(0), there(1), ...
template <typename Ear>
void serve_as() {
    switch (Ear::service()) {
        case StI2cClientEvent::addressed:
            sending = Ear::host_reads_last();
            given = 0;
            break;
        case StI2cClientEvent::byte_received: heard.push_back(Ear::take()); break;
        case StI2cClientEvent::byte_wanted:
            Ear::give(there(given++));
            if (!sending) {
                Ear::flush();
            }
            break;
        case StI2cClientEvent::nacked: Ear::flush(); sending = false; break;
        case StI2cClientEvent::stop: ++stops; Ear::flush(); sending = false; break;
        default: break;
    }
}
void serve() { serve_as<Client>(); }

/// The machine at time zero, every task of the one before let go first: the
/// count of a line's users is the driver's and not the machine's.
void anew(const SimPace& pace, const SimDmaPace& dma = {.beat = 2}) {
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
    SimBus::handler(P::event_irq, &serve);
    for (const uint8_t channel : {tx_channel, rx_channel}) {
        SimDma::wire(channel, static_cast<uint8_t>(8u + channel));
        SimBus::handler(static_cast<uint8_t>(8u + channel), [] { ends += Task::dma_isr(); });
    }
    REQUIRE(Task::init(V2::clock, V2::setup));
    REQUIRE(Client::init(V2::clock, {.own = at}, StI2cSpeed::standard_100k, V2::setup));
    Client::interrupt(StI2cInterrupt::all, true);
}
template <typename Task>
typename Task::Request ask(uint8_t to, uint8_t tx, uint8_t rx, I2cEngine engine) {
    for (size_t i = 0; i < out.size(); ++i) {
        out[i] = static_cast<uint8_t>(i * 29u + 5u);
    }
    in.fill(0xEE);
    heard.clear();
    ends = stops = 0;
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
    bool ok = begun && told() && Task::status() == i2c_ok && stops == 1u && heard.size() == tx && in[rx] == 0xEEu;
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

} // namespace

TEST_CASE("the interrupts of a request are its bytes and its end, no more") {
    link<Host>({.access = 4, .latency = 6});
    struct Case {
        uint8_t tx, rx;
        unsigned entries;
    };
    // Around the byte alone: the first is loaded before the START, the last
    // read at the STOP; TC in the middle of a write-then-read.
    for (const Case& c : {Case{0, 0, 1}, Case{1, 0, 1}, Case{2, 0, 2}, Case{9, 0, 9}, Case{0, 1, 1}, Case{0, 9, 9},
                          Case{1, 1, 2}, Case{3, 5, 8}}) {
        CAPTURE(c.tx);
        CAPTURE(c.rx);
        const auto before = SimBus::entries(H::event_irq);
        CHECK(crosses<Host>(c.tx, c.rx, I2cEngine::interrupt));
        CHECK(SimBus::entries(H::event_irq) - before == c.entries);
    }
    link<DmaHost>({.access = 4, .latency = 6});
    for (const Case& c : {Case{9, 0, 1}, Case{0, 9, 1}, Case{3, 5, 2}, Case{1, 0, 1}, Case{0, 1, 1}}) {
        CAPTURE(c.tx);
        CAPTURE(c.rx);
        const auto before = SimBus::entries(H::event_irq);
        CHECK(crosses<DmaHost>(c.tx, c.rx, I2cEngine::dma));
        CHECK(SimBus::entries(H::event_irq) - before == c.entries);
        CHECK(SimBus::entries(8u + tx_channel) + SimBus::entries(8u + rx_channel) == 0u);
    }
    CHECK(SimDma::beats(tx_channel) == 8u + 2u);   // the byte loaded before the START is not a beat
    CHECK(SimDma::beats(rx_channel) == 9u + 5u + 1u);
    // The same host asked for the interrupt leaves its channels alone.
    const auto before = SimBus::entries(H::event_irq);
    CHECK(crosses<DmaHost>(9, 9, I2cEngine::interrupt));
    CHECK(SimBus::entries(H::event_irq) - before == 18u);
    CHECK(SimDma::beats(tx_channel) == 8u + 2u);
    CHECK(SimDma::beats(rx_channel) == 9u + 5u + 1u);
    no_breach();
}

TEST_CASE("a DMA channel that fails: one i2c_dma_fault, the wire let go by a STOP, the next request exact") {
    struct Case {
        uint8_t tx, rx, channel;
        uint32_t beats;
    };
    for (const Case& c : {Case{9, 0, tx_channel, 0}, Case{9, 0, tx_channel, 3}, Case{9, 0, tx_channel, 7},
                          Case{0, 9, rx_channel, 0}, Case{0, 9, rx_channel, 4}, Case{0, 9, rx_channel, 7},
                          Case{0, 9, rx_channel, 8}, Case{0, 1, rx_channel, 0}, Case{4, 4, tx_channel, 1},
                          Case{4, 4, rx_channel, 2}, Case{4, 4, rx_channel, 3}}) {
        for (const uint32_t latency : {0u, 900u, 7'000u}) {   // up to a byte's time late
            CAPTURE(c.tx);
            CAPTURE(c.rx);
            CAPTURE(c.beats);
            CAPTURE(latency);
            link<DmaHost>({.access = 4, .latency = latency});
            SimDma::fail(c.channel, c.beats);
            CHECK_FALSE(DmaHost::start(ask<DmaHost>(at, c.tx, c.rx, I2cEngine::dma)));
            CHECK(told());
            CHECK(DmaHost::status() == st_i2c_dma_fault);
            CHECK(DmaHost::lines_high());
            CHECK_FALSE(H::busy());
            CHECK(stops == 1u);
            CHECK(H::interrupts() == StI2cInterrupt::error);
            CHECK_FALSE(H::dma_transmit());
            CHECK_FALSE(H::dma_receive());
            CHECK_FALSE(SimDma::running(tx_channel));
            CHECK_FALSE(SimDma::running(rx_channel));
            CHECK(DmaHost::late_reads() == 0u);   // a channel that failed is not a late one
            CHECK(crosses<DmaHost>(5, 5, I2cEngine::dma));
            CHECK(crosses<DmaHost>(5, 5, I2cEngine::interrupt));
            no_breach();
        }
    }
}

TEST_CASE("a channel's error served anywhere in the bytes behind it: the read still ends with its STOP") {
    // A bit at 100 kHz is some 640 cycles here: every quarter of one, over two
    // bytes, the acknowledge bits included, where the count moves for the next
    // byte and no longer for the one under way.
    for (uint32_t latency = 0; latency < 12'000u; latency += 160u) {
        CAPTURE(latency);
        link<DmaHost>({.access = 4, .latency = latency});
        SimDma::fail(rx_channel, 1);
        CHECK_FALSE(DmaHost::start(ask<DmaHost>(at, 0, 9, I2cEngine::dma)));
        CHECK(told());
        CHECK(DmaHost::status() == st_i2c_dma_fault);
        CHECK(stops == 1u);
        CHECK(DmaHost::lines_high());
        no_breach();
    }
}

TEST_CASE("a channel's error and a byte refused in one write: the error is the answer") {
    link<DmaHost>({.access = 4});
    SimDma::fail(tx_channel, 1);
    CHECK_FALSE(DmaHost::start(ask<DmaHost>(at, 9, 0, I2cEngine::dma)));
    // The channel has failed with a byte in flight, which nobody takes now.
    REQUIRE(until([] { return SimBus::entries(8u + tx_channel) != 0u; }));
    CHECK(P::disable());
    CHECK(told());
    CHECK(DmaHost::status() == st_i2c_dma_fault);
    CHECK(DmaHost::lines_high());
    no_breach();
}

TEST_CASE("a channel's error with no tenure in flight moves nothing") {
    using Idle = I2cV2<Chip, 3>;
    static uint8_t sink = 0;
    link<DmaHost>({.access = 4});
    CHECK(crosses<DmaHost>(3, 3, I2cEngine::dma));
    // The host's own channel, in somebody else's hands for a moment.
    SimDma::request(99, [](const void*) { return true; }, nullptr);
    Idle::bus_clock(true);
    V2::HostRx::arm(Idle::rx_address(), 99, SimDmaPriority::very_high);
    SimDma::fail(rx_channel, 0);
    const auto word = H::cr2();
    const auto before = SimBus::entries(8u + rx_channel);
    CHECK(V2::HostRx::start_discard(&sink, 4));
    SimBus::advance(2'000);
    CHECK(SimBus::entries(8u + rx_channel) - before == 1u);
    CHECK(H::cr2() == word);
    CHECK(DmaHost::status() == i2c_ok);
    CHECK(H::interrupts() == StI2cInterrupt::error);
}

TEST_CASE("a receive channel held off at the last byte: the host reads it by hand, or says it is missing") {
    // Another channel, its request never down, on a lower number and the
    // highest level: it takes the controller for `beats` of 2 cycles.
    using Other = SimDmaRx<0, uint8_t>;
    using Idle = I2cV2<Chip, 3>;
    static uint8_t sink = 0;
    for (const uint8_t n : {uint8_t{1}, uint8_t{2}, uint8_t{6}}) {
        CAPTURE(n);
        link<DmaHost>({.access = 4});
        SimDma::request(99, [](const void*) { return true; }, nullptr);
        Idle::bus_clock(true);
        Other::arm(Idle::rx_address(), 99, SimDmaPriority::very_high);
        CHECK_FALSE(DmaHost::start(ask<DmaHost>(at, 0, n, I2cEngine::dma)));
        // The last byte is on its way in when one is left to move: from there
        // for twenty bits, past its STOP.
        REQUIRE(until([&] { return SimDma::left(rx_channel) == 1u && (n != 1u || H::flag(StI2cFlag::busy)); }));
        CHECK(Other::start_discard(&sink, 6'400));
        CHECK(told());
        CHECK(DmaHost::status() == i2c_ok);
        CHECK(DmaHost::late_reads() == 1u);
        CHECK_FALSE(SimDma::running(rx_channel));
        CHECK(in[n - 1u] == there(static_cast<uint8_t>(n - 1u)));
        CHECK(in[n] == 0xEEu);
        Other::stop();
        CHECK(crosses<DmaHost>(3, 3, I2cEngine::dma));
        CHECK(DmaHost::late_reads() == 1u);
        no_breach();
    }
    // The last byte read by somebody else.
    link<DmaHost>({.access = 4});
    CHECK_FALSE(DmaHost::start(ask<DmaHost>(at, 0, 4, I2cEngine::dma)));
    REQUIRE(until([] { return SimDma::left(rx_channel) == 1u; }));
    H::dma_receive(false);
    REQUIRE(until([] { return H::flag(StI2cFlag::rxne); }));
    (void)H::data();
    CHECK(told());
    CHECK(DmaHost::status() == st_i2c_dma_fault);
    CHECK(crosses<DmaHost>(3, 3, I2cEngine::dma));
}

TEST_CASE("a vector as late as the wire allows: a refusal is named, the last byte is not lost") {
    for (const uint32_t latency : {0u, 3'000u, 20'000u}) {   // to three bytes' time
        CAPTURE(latency);
        link<Host>({.access = 4, .latency = latency});
        CHECK(crosses<Host>(4, 4, I2cEngine::interrupt));
        CHECK_FALSE(Host::start(ask<Host>(0x44, 4, 0, I2cEngine::interrupt)));
        CHECK(told());
        CHECK(Host::status() == i2c_nack_addr);
        CHECK(H::flag(StI2cFlag::txe));   // its first byte does not wait in TXDR
        // The second byte refused: TXIS for the third stands beside STOPF.
        CHECK_FALSE(Host::start(ask<Host>(at, 4, 0, I2cEngine::interrupt)));
        REQUIRE(until([] { return !heard.empty(); }));
        P::nack_next(true);
        CHECK(told());
        CHECK(Host::status() == i2c_nack_data);
        CHECK(crosses<Host>(4, 4, I2cEngine::interrupt));
        no_breach();
    }
}

TEST_CASE("a bus error out of nothing is counted and changes nothing") {
    link<Host>({.access = 4});
    Chip::model<1>().stray_bus_error = true;
    CHECK(crosses<Host>(3, 3, I2cEngine::interrupt));
    CHECK(Host::spurious_bus_errors() == 1u);
    CHECK_FALSE(H::flag(StI2cFlag::errors));
    no_breach();
}

TEST_CASE("a START that stands through ADDRCF is not written over: i2c_bus_error, until recover()") {
    for (const I2cEngine engine : {I2cEngine::interrupt, I2cEngine::dma}) {
        link<DmaHost>({.access = 4});
        Chip::model<1>().start_stands = true;
        SimPads::join({'A', 0}, {'B', 10});
        // The resource's own probe, asked for under a clock held low.
        SimPads::drive({'A', 0}, false);
        SimBus::advance(2'000);
        CHECK(H::transfer_now(0x44, false, 0, true));
        SimPads::let_go({'A', 0});
        SimBus::advance(2'000);
        REQUIRE(H::starting());
        CHECK(DmaHost::start(ask<DmaHost>(at, 3, 3, engine)));
        CHECK(DmaHost::status() == i2c_bus_error);
        CHECK(H::cr2() == (I2cV2Regs::Cr2::start | I2cV2Regs::Cr2::autoend | (0x44u << 1)));
        CHECK(H::interrupts() == StI2cInterrupt::error);
        CHECK_FALSE(SimDma::running(tx_channel));
        CHECK_FALSE(SimDma::running(rx_channel));
        CHECK(DmaHost::recover());
        CHECK(crosses<DmaHost>(3, 3, engine));
        no_breach();
    }
}

TEST_CASE("a flag nobody armed for: the host's vector takes it down and ends nothing") {
    link<Host>({.access = 4});
    ends = 0;
    // A probe by the resource's verbs with STOPIE up and no tenure.
    H::interrupt(StI2cInterrupt::stop | StI2cInterrupt::nack | StI2cInterrupt::transfer_complete, true);
    (void)H::transfer_now(at, false, 0, false);
    SimBus::advance(20'000);
    CHECK(ends == 0u);
    CHECK(H::interrupts() == StI2cInterrupt::error);
    H::stop();
    SimBus::advance(4'000);
    CHECK(H::flag(StI2cFlag::stop));
    // Its STOPF stands, and a byte nobody sends in TXDR: a request sweeps both.
    H::data(0x99);
    CHECK_FALSE(H::flag(StI2cFlag::txe));
    CHECK(crosses<Host>(2, 2, I2cEngine::interrupt));
    // And in a tenure, enables a program put up beside the host's: none is an
    // endless handler, and the tenure ends as it would.
    CHECK_FALSE(Host::start(ask<Host>(0x44, 1, 0, I2cEngine::interrupt)));
    H::interrupt(StI2cInterrupt::nack | StI2cInterrupt::addr, true);
    const auto before = SimBus::entries(H::event_irq);
    CHECK(told());
    CHECK(Host::status() == i2c_nack_addr);
    CHECK(SimBus::entries(H::event_irq) - before == 2u);   // the NACK's, whose enable goes down, and the STOP's
    CHECK(crosses<Host>(2, 2, I2cEngine::interrupt));
    no_breach();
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
    // A probe by the resource, for a STOPF that stands: a refusal touches no
    // flag, and an unstick() that ran sweeps it.
    CHECK(H::transfer_now(0x44, false, 0, true));
    SimBus::advance(20'000);
    CHECK(H::flag(StI2cFlag::stop));
    const auto falls = SimPads::falls({'B', 6});
    SimChip::refuse_waits = true;
    CHECK(Host::unstick() == i2c_unstick_untimed);
    SimChip::refuse_waits = false;
    CHECK(SimPads::falls({'B', 6}) == falls);
    CHECK(H::flag(StI2cFlag::stop));
    CHECK(Host::unstick() == 0u);
    CHECK(SimPads::falls({'B', 6}) == falls);
    CHECK_FALSE(H::flag(StI2cFlag::stop));
    CHECK(H::interrupts() == StI2cInterrupt::error);
    // A data line nobody lets go of: nine pulses and no clock for the STOP.
    SimPads::join({'A', 0}, {'B', 12});
    SimPads::drive({'A', 0}, false);
    CHECK(Host::unstick() == i2c_unstick_short);
    CHECK(SimPads::falls({'B', 6}) == falls + 9u);
    SimPads::let_go({'A', 0});
    CHECK(Host::recover());
    CHECK(P::cycle());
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
    using Hand = I2cHand<SuiteTools<V2>, Chip, first_pins, SimPull::up>;
    link<Host>({.access = 4});
    Host::release();
    Hand::take();
    SimBus::disable(P::event_irq);
    Hand::start();
    for (uint8_t i = 0; i < 8u; ++i) {
        (void)Hand::bit((((at << 1) | 1u) & (0x80u >> i)) != 0u);
    }
    P::clear(StI2cClear::addr);   // the acknowledge comes once the match is answered
    REQUIRE_FALSE(Hand::bit(true));
    P::data(v);
    for (uint8_t i = 1; i < clocked; ++i) {
        (void)Hand::bit(true);
    }
    Hand::sda(true);
    Hand::raise();
    SimBus::advance(1'000);
    REQUIRE_FALSE(Hand::data_high());
    REQUIRE(Host::init(V2::clock, V2::setup));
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
    CHECK(SimPads::mode({'B', 7}) == SimPadMode::function);
    CHECK(SimPads::mode({'B', 12}) == SimPadMode::function);
    Host::release();
    Client::release();
    for (const SimPadName pad : {SimPadName{'B', 6}, SimPadName{'B', 7}, SimPadName{'B', 10}, SimPadName{'B', 12}}) {
        CHECK(SimPads::mode(pad) == SimPadMode::analog);
    }
    no_breach();
}

TEST_CASE("a kernel clock that does not run: init() is false and the gate stays shut") {
    anew({.access = 4});
    Chip::kernel_absent = true;
    CHECK_FALSE(Host::init(V2::clock, V2::setup));
    CHECK_FALSE(Client::init(V2::clock, {.own = at}, StI2cSpeed::standard_100k, V2::setup));
    CHECK_FALSE(H::bus_clock());
    CHECK_FALSE(P::bus_clock());
    Chip::kernel_absent = false;
    CHECK(Host::init(V2::clock, V2::setup));
    CHECK_FALSE(Host::init(V2::clock, static_cast<SimI2cClock>(7)));
}

TEST_CASE("fail_over() against a tenure that ends under it: one answer, the vector's or its own") {
    // A probe takes the same cycles each time; the failure falls a cycle later
    // at every turn, from before its STOP to after its vector.
    link<Host>({.access = 4});
    const auto probe = [] { return !Host::start(ask<Host>(0x44, 0, 0, I2cEngine::interrupt)); };
    SimBus::advance(2'000);   // a START waits tBUF from PE: here and below it is over
    CHECK(probe());
    unsigned whole = 0;
    for (; ends == 0u && whole < 20'000u; ++whole) {
        SimBus::advance(1);
    }
    REQUIRE(ends == 1u);
    unsigned cut = 0, over = 0;
    for (unsigned at_cycle = whole - 150u; at_cycle < whole + 50u; ++at_cycle) {
        CAPTURE(at_cycle);
        SimBus::advance(2'000);
        CHECK(probe());
        for (unsigned i = 0; i < at_cycle; ++i) {
            SimBus::advance(1);
        }
        CHECK(Host::fail_over(V2::Clock::hz));
        const bool lost = Host::clock_lost();
        CHECK(ends + lost == 1u);
        cut += lost;
        over += ends;
    }
    CHECK(cut != 0u);
    CHECK(over != 0u);
    no_breach();
}

TEST_CASE("recover() with the engines running stops both and tells nobody") {
    for (const uint8_t rx : {uint8_t{0}, uint8_t{20}}) {
        link<DmaHost>({.access = 4});
        CHECK_FALSE(DmaHost::start(ask<DmaHost>(at, rx == 0u ? 20 : 0, rx, I2cEngine::dma)));
        SimBus::advance(30'000);
        const uint8_t channel = rx == 0u ? tx_channel : rx_channel;
        CHECK(SimDma::running(channel));
        CHECK(DmaHost::recover());
        CHECK_FALSE(SimDma::running(channel));
        SimBus::advance(50'000);
        CHECK(ends == 0u);
        CHECK(H::interrupts() == StI2cInterrupt::error);
        (void)P::cycle();   // the client saw half a byte and no STOP
        P::flush_tx();
        CHECK(crosses<DmaHost>(3, 3, I2cEngine::dma));
        DmaHost::release();
        CHECK_FALSE(SimDma::running(channel));
        no_breach();
    }
}

/// A channel other channels hold off: the tenure stands on its request, the
/// arbiter's time-out drops it with recover(), and the block still remembers
/// the request.
template <typename Desk>
void dropped_over_a_request() {
    using Table = typename Desk::Chip;
    using Task = I2cV2Host<Table, 1, first_pins, typename Desk::HostTx, typename Desk::HostRx>;
    using Ear = I2cV2Client<Table, 2, second_pins>;
    using Own = I2cV2<Table, 1>;
    using Far = I2cV2<Table, 2>;
    for (const bool write : {true, false}) {
        for (const bool same : {true, false}) {   // the next request's way
            CAPTURE(write);
            CAPTURE(same);
            Task::release();
            Ear::release();
            Table::reset({.access = 4}, {.beat = 2});
            SimPads::join({'B', 6}, {'B', 10});
            SimPads::join({'B', 7}, {'B', 12});
            SimBus::handler(Own::event_irq, [] { ends += Task::isr(); });
            SimBus::handler(Far::event_irq, &serve_as<Ear>);
            REQUIRE(Task::init(Desk::clock, Desk::setup));
            REQUIRE(Ear::init(Desk::clock, {.own = at}, StI2cSpeed::standard_100k, Desk::setup));
            Ear::interrupt(StI2cInterrupt::all, true);
            CHECK(crosses<Task>(5, 5, I2cEngine::dma));
            const uint8_t channel = write ? Desk::HostTx::channel : Desk::HostRx::channel;
            SimDma::hold(channel, true);
            CHECK_FALSE(Task::start(ask<Task>(at, write ? 5 : 0, write ? 0 : 5, I2cEngine::dma)));
            REQUIRE(until([&] { return Own::flag(write ? StI2cFlag::txis : StI2cFlag::rxne); }));
            CHECK(Task::recover());
            SimDma::hold(channel, false);
            if (same) {
                Task::commit(Desk::Clock::hz);   // a clock's round before the next request
            }
            SimBus::advance(50'000);
            CHECK(ends == 0u);
            (void)Far::cycle();   // the client saw half a tenure and no STOP
            Far::flush_tx();
            CHECK(crosses<Task>(write == same ? 5 : 0, write == same ? 0 : 5, I2cEngine::dma));
            CHECK(crosses<Task>(5, 5, I2cEngine::dma));
            no_breach();
            Task::release();
            Ear::release();
        }
    }
}
TEST_CASE("recover() over a request no channel answered: the next block starts at its first byte, version 2") {
    dropped_over_a_request<V2>();
}
TEST_CASE("recover() over a request no channel answered: the next block starts at its first byte, version 3") {
    dropped_over_a_request<V3>();
}

TEST_CASE("the interrupt lines are enabled by an init() and let go by the last release()") {
    using Third = I2cV2Client<Chip, 3, StI2cPins<SimPinSel, SimPinSpeed>{.scl = {'A', 8, SimPinFunction::af4},
                                                                        .sda = {'C', 9, SimPinFunction::af4}}>;
    static_assert(I2cV2<Chip, 3>::event_irq == P::event_irq, "the last two instances share a line");
    link<Host>({.access = 4});
    CHECK(SimBus::enabled(H::event_irq));
    CHECK(SimBus::enabled(P::event_irq));
    CHECK(Third::init(V2::clock, {.own = at}, StI2cSpeed::standard_100k, V2::setup));
    Client::release();
    CHECK(SimBus::enabled(P::event_irq));
    Third::release();
    CHECK_FALSE(SimBus::enabled(P::event_irq));
    Host::release();
    CHECK_FALSE(SimBus::enabled(H::event_irq));
    using V3Host = I2cV2Host<SimI2c<I2cV3Regs>, 1, first_pins>;
    using V3Client = I2cV2Client<SimI2c<I2cV3Regs>, 2, second_pins>;
    SimI2c<I2cV3Regs>::reset({.access = 4});
    CHECK(V3Host::init(V3::clock, V3::setup));
    CHECK(V3Client::init(V3::clock, {.own = at}, StI2cSpeed::standard_100k, V3::setup));
    for (const uint8_t line : {V3Host::Resource::event_irq, V3Host::Resource::error_irq, V3Client::Resource::event_irq,
                               V3Client::Resource::error_irq}) {
        CHECK(SimBus::enabled(line));
    }
    V3Host::release();
    V3Client::release();
    for (const uint8_t line : {V3Host::Resource::event_irq, V3Host::Resource::error_irq, V3Client::Resource::event_irq,
                               V3Client::Resource::error_irq}) {
        CHECK_FALSE(SimBus::enabled(line));
    }
    no_breach();
}

TEST_CASE("another controller's tenure is left alone, though both lines read high at the first look") {
    using Rival = I2cV2Host<Chip, 3, StI2cPins<SimPinSel, SimPinSpeed>{.scl = {'A', 8, SimPinFunction::af4},
                                                                      .sda = {'C', 9, SimPinFunction::af4}}>;
    static unsigned rivals;
    rivals = 0;
    link<Host>({.access = 4});
    SimPads::join({'A', 8}, {'B', 10});
    SimPads::join({'C', 9}, {'B', 12});
    SimBus::handler(P::event_irq, [] {
        serve();
        rivals += Rival::isr();
    });
    REQUIRE(Rival::init(V2::clock, V2::setup));
    const auto mine = ask<Host>(at, 2, 0, I2cEngine::interrupt);
    const auto theirs = ask<Rival>(at, 6, 0, I2cEngine::interrupt);
    out.fill(0xFF);   // SDA rests high: only the clock tells the tenure
    CHECK_FALSE(Rival::start(theirs));
    REQUIRE(until([] { return heard.size() == 1u; }));
    REQUIRE(until([] { return H::busy() && !SimPads::level({'B', 6}); }));
    REQUIRE(until([] { return SimPads::level({'B', 6}) && SimPads::level({'B', 7}); }));
    const auto unwedges = Host::unwedges();
    CHECK(Host::start(mine));
    CHECK(Host::status() == i2c_bus_busy);
    CHECK(Host::unwedges() == unwedges);
    CHECK(H::enabled());
    REQUIRE(until([] { return rivals == 1u && stops == 1u; }));
    CHECK(Rival::status() == i2c_ok);
    CHECK(heard == std::vector<uint8_t>(6, 0xFF));
    CHECK(crosses<Host>(2, 2, I2cEngine::interrupt));
    Rival::release();
    no_breach();
}

TEST_CASE("the wake from Stop: WUPEN, ADDRIE and the instance's line, or nothing") {
    link<Host>({.access = 4});
    CHECK_FALSE(Client::wake_from_stop(true));   // the core's clock stops in Stop
    CHECK_FALSE(Chip::wake_line<2>());
    auto s = V2::setup;
    s.kernel = SimI2cClock::fixed;
    CHECK(Client::init(V2::clock, {.own = at}, StI2cSpeed::standard_100k, s));
    CHECK(P::interrupts() == 0u);
    CHECK(Client::wake_from_stop(true));
    CHECK(Client::wake_from_stop());
    CHECK(Chip::wake_line<2>());
    CHECK(P::interrupts() == StI2cInterrupt::addr);
    CHECK(Client::wake_from_stop(false));
    CHECK_FALSE(Client::wake_from_stop());
    CHECK_FALSE(Chip::wake_line<2>());
    no_breach();
}
