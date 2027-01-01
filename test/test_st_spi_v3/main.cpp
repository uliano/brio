// The suite of ST's SPI, version 3 (test/st/spi_v3_suite.hpp, and its I2S
// half, test/st/spi_v3_i2s_suite.hpp), on the block's model
// (brio/host/sim_spi_v3.hpp): the letters a board runs, on a machine of
// three instances, under cores from one that polls a register in a cycle to
// one that takes two hundred. A letter must pass on all of them, and the
// driver must break no rule of the manual on the way: the model lists each
// one broken (SimBus::breaches()).
//
// After the suite, what no board can stage: a DMA channel that fails or is
// starved, a wait the kernel refuses, a clock gate closed under the driver,
// an interrupt at every instant of a race, a wire moved in the middle of a
// frame.

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include <string>

#include "host/sim_spi_v3.hpp"
#include "../st/sim_bench.hpp"
#include "../st/spi_v3_i2s_suite.hpp"
#include "../st/spi_v3_suite.hpp"

using namespace brio;

namespace {

struct SimDesk {
    using Chip = SimSpi;
    using Clock = SimClock<64'000'000>;
    static constexpr Clock clock{};
    static constexpr uint8_t host = 1;
    static constexpr uint8_t client = 2;
    static constexpr StSpiPins<SimPinSel> host_pins{.sck = {'A', 5, SimPinFunction::af5},
                                                    .miso = {'A', 6, SimPinFunction::af5},
                                                    .mosi = {'A', 7, SimPinFunction::af5},
                                                    .nss = {'A', 4, SimPinFunction::af5}};
    static constexpr StSpiPins<SimPinSel> client_pins{.sck = {'B', 13, SimPinFunction::af5},
                                                      .miso = {'B', 14, SimPinFunction::af5},
                                                      .mosi = {'B', 15, SimPinFunction::af5},
                                                      .nss = {'B', 12, SimPinFunction::af5}};
    static constexpr SimPinSel dc{'C', 0};
    static constexpr SimPull pull_up = SimPull::up;
    static constexpr SimPull pull_down = SimPull::down;
    static constexpr SimPinSpeed speed = SimPinSpeed::very_high;
    static constexpr SpiClock fastest = SpiClock::div2;

    using HostTx = SimDmaTx<1, uint16_t>;
    using HostRx = SimDmaRx<2, uint16_t>;
    using ClientTx = SimDmaTx<3, uint16_t>;
    using ClientRx = SimDmaRx<4, uint16_t>;
    /// Four beats of two cycles inside the sixteen of a frame of 8 bits at
    /// PCLK/2.
    static constexpr SpiClock dma_fastest = SpiClock::div2;

    static uint32_t cycles() { return static_cast<uint32_t>(SimBus::now()); }
    static void idle() { SimBus::idle(); }
    static bool pending(uint8_t line) { return SimBus::pending(line); }
    static void clear_pending(uint8_t line) { SimBus::clear_pending(line); }

    using Console = SimConsole;
    static inline SimBench bench{};

    /// The machine at time zero, the four wires on it and the vectors bound.
    static void power(const SimPace& pace, const SimDmaPace& dma);
};

using Suite = SpiV3Suite<SimDesk>;
using I2sSuite = SpiV3I2sSuite<SimDesk>;

void SimDesk::power(const SimPace& pace, const SimDmaPace& dma) {
    SimSpi::reset(pace, dma);
    SimPads::join({'A', 5}, {'B', 13});
    SimPads::join({'A', 6}, {'B', 14});
    SimPads::join({'A', 7}, {'B', 15});
    SimPads::join({'A', 4}, {'B', 12});
    SimBus::handler(SpiV3<SimSpi, host>::irq(), [] {
        if (!I2sSuite::host_isr()) {
            Suite::host_isr();
        }
    });
    SimBus::handler(SpiV3<SimSpi, client>::irq(), [] {
        if (!I2sSuite::client_isr()) {
            Suite::client_isr();
        }
    });
    for (uint8_t channel = 1; channel <= 4u; ++channel) {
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
    {"the same, another seed", {.access = 8, .jitter = 3, .latency = 6, .seed = 1234567}, {.beat = 2}},
    {"slow", {.access = 24, .jitter = 12, .latency = 40, .seed = 5}, {.beat = 2}},
    {"slower than the fast rates", {.access = 48, .seed = 9}, {.beat = 2}},
    {"slower than most of them", {.access = 200, .jitter = 50, .seed = 3}, {.beat = 2}},
};

std::string joined(const std::vector<std::string>& lines) {
    std::string all;
    for (const std::string& l : lines) {
        all += "  " + l + "\n";
    }
    return all;
}

/// The same machine with a client that has no I2S.
struct SpiOnlyDesk : SimDesk {
    static constexpr uint8_t client = 3;
    static inline SimBench bench{};
};

} // namespace

TEST_CASE("the I2S letters are not there on an instance without an I2S, and the console says so") {
    SimConsole::text.clear();
    SpiV3I2sSuite<SpiOnlyDesk>::letters();
    CHECK(SpiOnlyDesk::bench.letters().empty());
    CHECK(SimConsole::text == "    no I2S letters: instance 3 has no I2S\r\n");
}

TEST_CASE("the suite of the SPI, version 3, on the model") {
    if (SimDesk::bench.letters().empty()) {
        Suite::letters();
        I2sSuite::letters();
    }
    for (const SimLetter& l : SimDesk::bench.letters()) {
        for (const Core& core : cores) {
            const std::string name = std::string("[") + l.key + "] " + l.title + ", on a core: " + core.name;
            SUBCASE(name.c_str()) {
                SimDesk::power(core.pace, core.dma);
                const SimScore s = SimDesk::bench.run(l);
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

// =============================================================================
// What only a simulator can stage
// =============================================================================

namespace {

using H = SpiV3<SimSpi, SimDesk::host>;
using P = SpiV3<SimSpi, SimDesk::client>;
using Host = SpiV3Host<SimSpi, SimDesk::host, SimDesk::host_pins>;
using DmaHost = SpiV3Host<SimSpi, SimDesk::host, SimDesk::host_pins, SimDesk::HostTx, SimDesk::HostRx>;
using Client = SpiV3Client<SimSpi, SimDesk::client, SimDesk::client_pins>;
using Select = SimPin<SimDesk::host_pins.nss>;
using Dc = SimPin<SimDesk::dc>;

constexpr uint8_t tx_channel = SimDesk::HostTx::channel;
constexpr uint8_t rx_channel = SimDesk::HostRx::channel;
constexpr SimPadName select_pad = SimDesk::host_pins.nss.name();
constexpr SimPadName dc_pad = SimDesk::dc.name();

/// How many times the host's vectors told of an end.
unsigned ends = 0;

/// One host whose MOSI comes back on its MISO, so that a frame received is
/// the frame sent: enough where the far end is not what is judged.
void loop_back(const SimPace& pace, const SimDmaPace& dma = {.beat = 2}) {
    SimSpi::reset(pace, dma);
    SimPads::join({'A', 6}, {'A', 7});
    SimBus::handler(H::irq(), [] { ends += DmaHost::error_isr(); });
    for (const uint8_t channel : {tx_channel, rx_channel}) {
        SimDma::wire(channel, static_cast<uint8_t>(8u + channel));
        SimBus::handler(static_cast<uint8_t>(8u + channel), [] { ends += DmaHost::dma_isr(); });
    }
    Select::output(true);
    Dc::output(true);
    ends = 0;
}

constexpr uint16_t most = 64;
alignas(2) std::array<uint8_t, 2u * most> out, in;

template <typename Task>
typename Task::Request request(uint16_t len, SpiEngine engine, SpiClock clock = SpiClock::div8,
                               SpiDataSize bits = SpiDataSize::bits8) {
    static uint8_t salt = 0;
    ++salt;   // no request's frames are the last one's
    for (size_t i = 0; i < out.size(); ++i) {
        out[i] = static_cast<uint8_t>(i * 29u + salt * 71u + 1u);
    }
    in.fill(0);
    typename Task::Request r{};
    r.cs = Select::ref();
    r.dc = Dc::ref();
    r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(out.data()));
    r.rx = lend<Lease::reply>(in.data());
    r.len = len;
    r.clock = clock;
    r.bits = bits;
    r.engine = engine;
    return r;
}
/// Wait for the vectors to tell of an end: a frame at PCLK/8 is 64 cycles, the
/// longest request 64 of them, and a core here takes a few accesses for each.
bool told() {
    for (unsigned i = 0; i < 100'000u && ends == 0u; ++i) {
        SimBus::idle();
    }
    return ends == 1u;
}
bool lines_high() { return SimPads::level(select_pad) && SimPads::level(dc_pad); }
/// A request whole: every frame back, one end told, the lines let go.
template <typename Task>
bool crosses(uint16_t len, SpiEngine engine, SpiClock clock = SpiClock::div8, SpiDataSize bits = SpiDataSize::bits8) {
    ends = 0;
    const SpiStart s = Task::start(request<Task>(len, engine, clock, bits));
    const bool over = engine == SpiEngine::polled ? s.ended && s.status == spi_ok : !s.ended && told();
    const size_t bytes = spi_frame_is_halfword(bits) ? 2u * len : len;
    return over && Task::status() == spi_ok && lines_high() &&
           std::equal(out.begin(), out.begin() + static_cast<ptrdiff_t>(bytes), in.begin());
}

/// A hand on the machine at an instant: a device of the bus with no register.
struct Hand {
    uint64_t at = SimBus::never;
    void (*act)() = nullptr;

    uint32_t read(uint32_t, uint8_t) { return 0; }
    void write(uint32_t, uint32_t, uint8_t) {}
    uint64_t next() const { return at; }
    void run() {
        at = SimBus::never;
        act();
    }
    void in_cycles(uint64_t cycles, void (*what)()) {
        at = SimBus::now() + cycles;
        act = what;
    }
};
Hand hand;

void no_breach() {
    const auto broken = SimBus::take_breaches();
    INFO("breaches:\n" << joined(broken));
    CHECK(broken.empty());
}

} // namespace

TEST_CASE("a DMA channel that fails: spi_dma_fault once, both channels stopped, the next request exact") {
    for (const uint8_t channel : {tx_channel, rx_channel}) {
        for (const uint32_t beats : {0u, 1u, 5u}) {
            for (const SpiEngine after : {SpiEngine::polled, SpiEngine::dma}) {
                CAPTURE(channel);
                CAPTURE(beats);
                loop_back({.access = 4});
                REQUIRE(DmaHost::init(SimDesk::clock));
                SimDma::fail(channel, beats);
                CHECK_FALSE(DmaHost::start(request<DmaHost>(16, SpiEngine::dma)).ended);
                CHECK(told());
                CHECK(DmaHost::status() == spi_dma_fault);
                CHECK(lines_high());
                CHECK(H::interrupts() == 0u);
                CHECK_FALSE(SimDma::running(tx_channel));
                CHECK_FALSE(SimDma::running(rx_channel));
                CHECK(crosses<DmaHost>(9, after));
                CHECK(crosses<DmaHost>(9, SpiEngine::dma));
                DmaHost::release();
                no_breach();
            }
        }
    }
}

TEST_CASE("a receive channel starved until a frame is lost: error_isr() ends the block, the next one is exact") {
    loop_back({.access = 4});
    REQUIRE(DmaHost::init(SimDesk::clock));
    // Another transfer of the receive channel's level on a lower number, whose
    // request never falls: 200 beats of 2 cycles. A frame of 16 bits at PCLK/2
    // is 32, so twelve go by, and the three that the transmit FIFO and the
    // shifter hold are one more than the receive FIFO's two.
    using Other = SimDmaRx<0, uint8_t>;
    using S3 = SpiV3<SimSpi, 3>;
    static uint8_t sink = 0;
    S3::bus_clock(true);
    SimDma::request(99, [](const void*) { return true; }, nullptr);
    Other::arm(S3::data_address(), 99, SimDmaPriority::very_high);
    CHECK_FALSE(DmaHost::start(request<DmaHost>(40, SpiEngine::dma, SpiClock::div2, SpiDataSize::bits16)).ended);
    SimBus::advance(300);
    REQUIRE(ends == 0u);
    CHECK(Other::start_discard(&sink, 200));
    CHECK(told());
    CHECK(SimSpi::model<1>().counts().lost > 0u);
    CHECK(DmaHost::status() == spi_dma_fault);
    CHECK(lines_high());
    CHECK(H::interrupts() == 0u);
    Other::stop();
    CHECK(crosses<DmaHost>(40, SpiEngine::dma, SpiClock::div2, SpiDataSize::bits16));
    DmaHost::release();
    no_breach();
}

TEST_CASE("a DMA slower than the wire: the receive channel goes first and no frame is lost") {
    // A frame of 8 bits at PCLK/2 is 16 cycles and wants two beats of 12: the
    // channel that waits must be the transmit one, which only stops the clock.
    loop_back({.access = 4}, {.beat = 12});
    REQUIRE(DmaHost::init(SimDesk::clock));
    CHECK(crosses<DmaHost>(most, SpiEngine::dma, SpiClock::div2));
    CHECK(SimSpi::model<1>().counts().lost == 0u);
    DmaHost::release();
    no_breach();
}

TEST_CASE("a request on the engines takes one interrupt, the receive channel's") {
    loop_back({.access = 4});
    REQUIRE(DmaHost::init(SimDesk::clock));
    CHECK(crosses<DmaHost>(16, SpiEngine::dma));
    CHECK(SimBus::entries(8u + rx_channel) == 1u);
    CHECK(SimBus::entries(8u + tx_channel) == 0u);
    CHECK(SimBus::entries(H::irq()) == 0u);
    DmaHost::release();
    no_breach();
}

TEST_CASE("release() under a block leaves neither channel running over the lent buffers") {
    loop_back({.access = 4});
    REQUIRE(DmaHost::init(SimDesk::clock));
    CHECK_FALSE(DmaHost::start(request<DmaHost>(16, SpiEngine::dma)).ended);
    REQUIRE(SimDma::running(tx_channel));
    REQUIRE(SimDma::running(rx_channel));
    DmaHost::release();
    CHECK_FALSE(SimDma::running(tx_channel));
    CHECK_FALSE(SimDma::running(rx_channel));
    CHECK(ends == 0u);
    no_breach();
}

/// The select's setup refused by the wait: before anything moves, and once the
/// select has fallen.
template <typename Task>
void refuses_a_setup(SpiEngine engine) {
    loop_back({.access = 4});
    REQUIRE(Task::init(SimDesk::clock));
    SimBus::attach(hand);
    REQUIRE(crosses<Task>(3, engine));

    const uint32_t frames = SimSpi::model<1>().counts().frames;
    const uint32_t select_falls = SimPads::falls(select_pad);
    const uint32_t dc_falls = SimPads::falls(dc_pad);
    auto r = request<Task>(3, engine);
    r.cs_setup_us = 10;
    r.cmd = r.tx;
    r.cmd_len = 2;
    SimChip::refuse_waits = true;
    SpiStart s = Task::start(r);
    CHECK(s.ended);
    CHECK(s.status == spi_rejected);
    CHECK(SimPads::falls(select_pad) == select_falls);
    CHECK(SimPads::falls(dc_pad) == dc_falls);

    // The first judgement takes no time on the bus; the first access after it
    // finds the clock changed.
    SimChip::refuse_waits = false;
    hand.in_cycles(1, [] { SimChip::refuse_waits = true; });
    s = Task::start(r);
    CHECK(s.ended);
    CHECK(s.status == spi_rejected);
    CHECK(SimPads::falls(select_pad) == select_falls + 1u);
    CHECK(lines_high());
    CHECK(SimSpi::model<1>().counts().frames == frames);

    SimChip::refuse_waits = false;
    CHECK(crosses<Task>(3, engine));
    Task::release();
    no_breach();
}
TEST_CASE("a select setup the kernel's wait refuses: spi_rejected, nothing clocked, both lines high") {
    refuses_a_setup<Host>(SpiEngine::polled);
    refuses_a_setup<DmaHost>(SpiEngine::polled);
    refuses_a_setup<DmaHost>(SpiEngine::dma);
}

TEST_CASE("a refused request never moves the select or the D/C") {
    loop_back({.access = 4});
    REQUIRE(Host::init(SimDesk::clock));
    uint32_t select_falls = SimPads::falls(select_pad);
    uint32_t dc_falls = SimPads::falls(dc_pad);
    auto plain = request<Host>(4, SpiEngine::dma);   // engines this host has not
    plain.cmd = plain.tx;
    plain.cmd_len = 2;
    CHECK(Host::start(plain).status == spi_rejected);
    CHECK(Host::status() == spi_rejected);
    CHECK(SimPads::falls(select_pad) == select_falls);
    CHECK(SimPads::falls(dc_pad) == dc_falls);
    Host::release();

    REQUIRE(DmaHost::init(SimDesk::clock));
    auto r = request<DmaHost>(4, SpiEngine::dma, SpiClock::div8, SpiDataSize::bits16);
    r.cmd = r.tx;
    r.cmd_len = 2;
    r.rx = lend<Lease::reply>(in.data() + 1);        // no address for a half-word beat
    CHECK(DmaHost::start(r).status == spi_rejected);
    CHECK(DmaHost::status() == spi_rejected);
    CHECK(SimPads::falls(select_pad) == select_falls);
    CHECK(SimPads::falls(dc_pad) == dc_falls);

    CHECK_FALSE(DmaHost::start(request<DmaHost>(16, SpiEngine::dma)).ended);
    select_falls = SimPads::falls(select_pad);
    dc_falls = SimPads::falls(dc_pad);
    auto under = request<DmaHost>(4, SpiEngine::polled);   // one in flight
    under.cmd = under.tx;
    under.cmd_len = 2;
    CHECK(DmaHost::start(under).status == spi_rejected);
    CHECK(SimPads::falls(select_pad) == select_falls);
    CHECK(SimPads::falls(dc_pad) == dc_falls);
    CHECK(told());
    DmaHost::release();
    no_breach();
}

TEST_CASE("the clock gate closed under the host: every access a breach, recover() false until it opens") {
    loop_back({.access = 4});
    REQUIRE(Host::init(SimDesk::clock));
    H::bus_clock(false);
    CHECK(Host::start(request<Host>(4, SpiEngine::polled)).status == spi_stalled);
    CHECK(lines_high());
    CHECK_FALSE(Host::recover());
    const auto broken = SimBus::take_breaches();
    CHECK_FALSE(broken.empty());
    for (const std::string& b : broken) {
        CHECK_MESSAGE(b.find("clock gate closed") != std::string::npos, b);
    }
    H::bus_clock(true);
    CHECK(Host::recover());
    CHECK(crosses<Host>(9, SpiEngine::polled));
    Host::release();
    no_breach();
}

TEST_CASE("one line both ways, the host's MOSI on the client's MISO, turned round between two runs") {
    SimSpi::reset({.access = 4});
    SimPads::join({'A', 5}, {'B', 13});
    SimPads::join({'A', 7}, {'B', 14});
    SimPin<SimDesk::host_pins.sck>::function(SimPinFunction::af5);
    SimPin<SimDesk::host_pins.mosi>::function(SimPinFunction::af5);
    SimPin<SimDesk::client_pins.sck>::function(SimPinFunction::af5);
    SimPin<SimDesk::client_pins.miso>::function(SimPinFunction::af5);
    H::bus_clock(true);
    P::bus_clock(true);
    SpiConfig host{.clock = SpiClock::div64, .direction = SpiDirection::bidi_receive};
    SpiConfig client{.role = SpiRole::client, .direction = SpiDirection::bidi_transmit};
    REQUIRE(H::configure(host));
    REQUIRE(P::configure(client));
    P::enable();
    P::data_halfword(0x3CA5);
    P::data_halfword(0x0F96);
    H::enable();   // the clock runs from here to disable_receive_only() (35.5.8)
    for (const uint8_t due : {0xA5, 0x3C, 0x96}) {
        CHECK(H::wait_sr(SpiFlag::rxne, true, H::bsy_spins));
        CHECK(H::data_byte() == due);
    }
    SimBus::advance(2u * 64u);   // into the fourth frame, past its first bit
    CHECK(H::disable_receive_only());
    CHECK(SimSpi::model<1>().counts().frames == 4u);
    CHECK(P::disable());

    host.direction = SpiDirection::bidi_transmit;
    client.direction = SpiDirection::bidi_receive;
    REQUIRE(P::configure(client));
    REQUIRE(H::configure(host));
    P::enable();
    H::enable();
    H::data_halfword(0x5AC3);
    CHECK(H::disable());   // the two frames gone first
    CHECK(P::data_byte() == 0xC3);
    CHECK(P::data_byte() == 0x5A);
    CHECK(H::rx_level() == 0u);
    (void)P::disable();
    no_breach();
}

TEST_CASE("the select lost in the middle of a frame: the run ends with the whole ones, and the next window is exact") {
    SimDesk::power({.access = 4}, {.beat = 2});
    SimBus::attach(hand);
    Select::output(true);
    REQUIRE(Host::init(SimDesk::clock));
    REQUIRE(Client::init(SimDesk::clock));
    Client::enable();
    REQUIRE(H::disable());
    REQUIRE(H::configure({.clock = SpiClock::div256}));
    H::data_halfword(0x2211);
    H::data_byte(0x33);
    Select::clear();
    H::enable();
    // A frame is 2048 cycles: two and a half of them.
    hand.in_cycles(5u * 2048u / 2u, [] { SimPads::output_level(select_pad, true); });
    std::array<uint8_t, 3> got{};
    const auto cut = Client::receive(std::span<uint8_t>(got), 100'000);
    CHECK(cut.end == Client::RunEnd::closed);
    CHECK(cut.count == 2u);
    CHECK(got == std::array<uint8_t, 3>{0x11, 0x22, 0x00});
    CHECK(SimSpi::model<2>().counts().broken == 1u);
    CHECK(H::disable());

    REQUIRE(Client::init(SimDesk::clock));
    Client::enable();
    REQUIRE(H::configure({.clock = SpiClock::div256}));
    H::data_halfword(0x5544);
    H::data_byte(0x66);
    Select::clear();
    H::enable();
    const auto whole = Client::receive(std::span<uint8_t>(got), 100'000);
    CHECK(whole.end == Client::RunEnd::complete);
    CHECK(got == std::array<uint8_t, 3>{0x44, 0x55, 0x66});
    CHECK(H::disable());
    Select::set();
    Client::release();
    Host::release();
    no_breach();
}

TEST_CASE("a stall's reset moves SCK behind a released select") {
    // A pull-down on the clock's wire and a mode that rests it high: SCK falls
    // when SPE does and rises on the enable after the reset.
    SimDesk::power({.access = 4}, {.beat = 2});
    SimPads::join({'A', 5}, {'D', 0});
    SimPads::configure({'D', 0}, SimPadMode::input, SimPull::down, false, 0);
    Select::output(true);
    REQUIRE(Host::init(SimDesk::clock));
    Host::prime(SpiMode::mode3, SpiClock::div8);
    REQUIRE(Client::init(SimDesk::clock, {.mode = SpiMode::mode3}));
    Client::enable(0x81, 0x42);
    H::regs().CR1 = H::regs().CR1 & ~SpiV3Regs::Cr1::spe;
    auto r = request<Host>(3, SpiEngine::polled);
    r.mode = SpiMode::mode3;
    const uint32_t rises = SimPads::rises({'A', 5});
    CHECK(Host::start(r).status == spi_stalled);
    CHECK(SimPads::rises({'A', 5}) == rises + 1u);
    CHECK(SimSpi::model<2>().counts().broken == 0u);   // a selected client would have taken a bit
    r.len = 2;
    CHECK(Host::start(r).status == spi_ok);
    CHECK(in[0] == 0x81);
    CHECK(in[1] == 0x42);
    Client::release();
    Host::release();
    no_breach();
}

TEST_CASE("an enable moved while the vector drops its own: CR2 keeps both, at every instant") {
    // A frame of 8 bits at PCLK/2 is 16 cycles and two accesses of 4 are what
    // the store takes, so forty cover the frame's end wherever it falls.
    for (uint32_t k = 0; k < 40u; ++k) {
        SimDesk::power({.access = 4}, {.beat = 2});
        SimBus::handler(P::irq(), [] {
            P::rxne_interrupt(false);
            (void)P::data_byte();
        });
        SimPin<SimDesk::host_pins.sck>::function(SimPinFunction::af5);
        SimPin<SimDesk::client_pins.sck>::function(SimPinFunction::af5);
        H::bus_clock(true);
        P::bus_clock(true);
        REQUIRE(H::configure({.clock = SpiClock::div2}));
        REQUIRE(P::configure({.role = SpiRole::client}));
        P::enable();
        P::rxne_interrupt(true);
        SimBus::enable(P::irq());
        H::enable();
        H::data_byte(0x5A);
        SimBus::advance(k);
        P::error_interrupt(true);
        SimBus::advance(200);
        CAPTURE(k);
        CHECK(SimBus::entries(P::irq()) == 1u);
        CHECK(P::interrupts() == SpiInterrupt::error);
        no_breach();
    }
}

TEST_CASE("fail_over() against a block's own end: one answer, never two, at every instant") {
    // Eight frames of 16 cycles, their beats, the vector's latency of up to 40
    // and its entry: all over within 300.
    bool cut = false;
    bool ended = false;
    for (uint32_t k = 0; k < 300u; ++k) {
        loop_back({.access = 4, .latency = 40, .seed = k + 1u});
        REQUIRE(DmaHost::init(SimDesk::clock));
        CHECK_FALSE(DmaHost::start(request<DmaHost>(8, SpiEngine::dma, SpiClock::div2)).ended);
        SimBus::advance(k);
        CHECK(DmaHost::fail_over(SimDesk::Clock::hz));
        const bool lost = DmaHost::clock_lost();
        SimBus::advance(1000);
        CAPTURE(k);
        CHECK(ends + lost == 1u);
        cut = cut || lost;
        ended = ended || ends != 0u;
        DmaHost::release();
        no_breach();
    }
    CHECK(cut);
    CHECK(ended);
}

TEST_CASE("a released host refuses no clock, whatever its ceiling was") {
    constexpr uint32_t hz = SimDesk::Clock::hz;
    loop_back({.access = 4});
    REQUIRE(Host::init(SimDesk::clock, hz / 256u));
    const uint32_t cr1 = H::regs().CR1;
    CHECK(Host::prepare(2u * hz) == ClockReady::cannot);
    CHECK(H::regs().CR1 == cr1);
    CHECK(Host::reference_hz() == hz);
    Host::release();
    CHECK(Host::prepare(2u * hz) == ClockReady::ready);
    no_breach();
}

TEST_CASE("an SCK that never rests: the vector gives up after half a bit, spi_stalled, and the next request is exact") {
    // One frame of 2048 cycles, its RXNE half a bit ahead of the last edge: the
    // pad is taken from the block before either, and reads high from there on.
    loop_back({.access = 4});
    SimBus::attach(hand);
    REQUIRE(DmaHost::init(SimDesk::clock));
    CHECK_FALSE(DmaHost::start(request<DmaHost>(1, SpiEngine::dma, SpiClock::div256)).ended);
    hand.in_cycles(1700, [] { SimPads::configure({'A', 5}, SimPadMode::input, SimPull::up, false, 0); });
    CHECK(told());
    CHECK(DmaHost::status() == spi_stalled);
    CHECK(lines_high());
    SimPin<SimDesk::host_pins.sck>::function(SimPinFunction::af5);
    CHECK(crosses<DmaHost>(9, SpiEngine::dma));
    DmaHost::release();
    no_breach();
}

TEST_CASE("a window that opens and closes behind an interrupt: the run that waits for it takes its frames") {
    // The handler holds the core over the whole window, three frames of 2048
    // cycles, while the run polls a pad that reads high before and after.
    static bool knock;
    constexpr uint8_t line = 40;
    for (const bool answering : {false, true}) {
        SimDesk::power({.access = 4}, {.beat = 2});
        SimBus::attach(hand);
        knock = false;
        SimBus::wire(line, [](const void*) { return knock; }, nullptr);
        SimBus::handler(line, [] {
            knock = false;
            Select::clear();
            H::data_halfword(0x2211);
            H::data_byte(0x33);
            SimBus::advance(4u * 2048u);
            Select::set();
        });
        SimBus::enable(line);
        Select::output(true);
        REQUIRE(Host::init(SimDesk::clock));
        REQUIRE(Client::init(SimDesk::clock));
        Client::enable();
        REQUIRE(H::disable());
        REQUIRE(H::configure({.clock = SpiClock::div256}));
        H::enable();
        hand.in_cycles(2000, [] { knock = true; });
        std::array<uint8_t, 3> got{};
        const std::array<uint8_t, 3> mine{0xA1, 0xB2, 0xC3};
        const auto r = answering ? Client::exchange(std::span<const uint8_t>(mine), std::span<uint8_t>(got), 10'000)
                                 : Client::receive(std::span<uint8_t>(got), 10'000);
        CAPTURE(answering);
        CHECK(r.end == Client::RunEnd::complete);
        CHECK(r.count == 3u);
        CHECK(got == std::array<uint8_t, 3>{0x11, 0x22, 0x33});
        SimBus::disable(line);
        Client::release();
        Host::release();
        no_breach();
    }
}

TEST_CASE("exchange() with its window on no pad: in TI mode and under the software select, with an NSS named") {
    for (const SpiFrameFormat f : {SpiFrameFormat::ti, SpiFrameFormat::motorola}) {
        SimDesk::power({.access = 4}, {.beat = 2});
        SimBus::attach(hand);
        const bool ti = f == SpiFrameFormat::ti;
        CAPTURE(ti);
        if (ti) {
            Select::function(SimPinFunction::af5);
        } else {
            SimPin<SimDesk::client_pins.nss>::output(true);
        }
        SimPin<SimDesk::host_pins.sck>::function(SimPinFunction::af5);
        SimPin<SimDesk::host_pins.mosi>::function(SimPinFunction::af5);
        SimPin<SimDesk::host_pins.miso>::function(SimPinFunction::af5);
        H::bus_clock(true);
        REQUIRE(H::configure({.clock = SpiClock::div64, .format = f}));
        H::enable();
        REQUIRE(Client::init(SimDesk::clock, {.nss = ti ? SpiNss::hardware_input : SpiNss::software, .format = f}));
        Client::enable();
        hand.in_cycles(2000, [] {
            H::data_halfword(0x2211);
            H::data_halfword(0x4433);
        });
        const std::array<uint8_t, 4> mine{0xA1, 0xB2, 0xC3, 0xD4};
        std::array<uint8_t, 4> got{};
        const auto r = Client::exchange(std::span<const uint8_t>(mine), std::span<uint8_t>(got), 10'000);
        CHECK(r.end == Client::RunEnd::complete);
        CHECK(got == std::array<uint8_t, 4>{0x11, 0x22, 0x33, 0x44});
        SimBus::advance(200);
        CHECK(H::data_halfword() == 0xB2A1);
        CHECK(H::data_halfword() == 0xD4C3);
        Client::release();
        CHECK(SimPads::mode(SimDesk::client_pins.nss.name()) == (ti ? SimPadMode::analog : SimPadMode::output));
        (void)H::disable();
        no_breach();
    }
}

TEST_CASE("a mode fault whose select is still low does not clear, and clear_mode_fault() says so") {
    SimDesk::power({.access = 4}, {.beat = 2});
    Select::function(SimPinFunction::af5);
    SimPads::drive(select_pad, true);
    H::bus_clock(true);
    REQUIRE(H::configure({.nss = SpiNss::hardware_input}));
    H::enable();
    SimPads::drive(select_pad, false);
    CHECK(H::wait_sr(SpiFlag::mode_fault, true, 100));
    CHECK_FALSE(H::clear_mode_fault());
    CHECK(H::mode_fault());
    SimPads::drive(select_pad, true);
    CHECK(H::clear_mode_fault());
    CHECK_FALSE(H::mode_fault());
    no_breach();
}

TEST_CASE("the pads: each at the class it was given, and all of them let go by release()") {
    using Sck = SimPin<SimDesk::host_pins.sck>;
    using Mosi = SimPin<SimDesk::host_pins.mosi>;
    using ClientMiso = SimPin<SimDesk::client_pins.miso>;
    SimDesk::power({.access = 4}, {.beat = 2});
    REQUIRE(Host::init(SimDesk::clock, {.sck_speed = SimPinSpeed::very_high, .mosi_speed = SimPinSpeed::low}));
    CHECK(Sck::speed == SimPinSpeed::very_high);
    CHECK(Mosi::speed == SimPinSpeed::low);
    Host::claim_nss_pad(true);
    CHECK(SimPads::mode(select_pad) == SimPadMode::function);
    CHECK(Select::speed == SimPinSpeed::very_high);
    Host::sck_speed(SimPinSpeed::high);
    Host::mosi_speed(SimPinSpeed::medium);
    CHECK(Sck::speed == SimPinSpeed::high);
    CHECK(Select::speed == SimPinSpeed::high);
    CHECK(Mosi::speed == SimPinSpeed::medium);
    Host::claim_nss_pad(false);
    CHECK(SimPads::mode(select_pad) == SimPadMode::analog);
    REQUIRE(Client::init(SimDesk::clock, {.miso_speed = SimPinSpeed::high}));
    CHECK(ClientMiso::speed == SimPinSpeed::high);
    Client::release();
    Host::release();
    for (const SimPinSel& pad : {SimDesk::host_pins.sck, SimDesk::host_pins.miso, SimDesk::host_pins.mosi,
                                 SimDesk::client_pins.sck, SimDesk::client_pins.miso, SimDesk::client_pins.mosi,
                                 SimDesk::client_pins.nss}) {
        CAPTURE(pad.port);
        CHECK(SimPads::mode(pad.name()) == SimPadMode::analog);
    }
    no_breach();
}
