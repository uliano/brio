// The suite of ST's SPI, version 5 (test/st/spi_v5_suite.hpp), on the
// block's model (brio/host/sim_spi_v5.hpp): the letters a board runs, on a
// machine of four instances, under cores from one that polls a register in a
// cycle to one that takes two hundred, and once more on the block's smaller
// class. Then the letters a chip runs for a host of its smaller class whose
// client is of the larger, and the whole suite with resistors on two wires, as
// a board has them. A letter must pass on all of them, and the driver must
// break no rule of the manual on the way: the model lists each one broken
// (SimBus::breaches()).
//
// After the suite, what no board can stage: a DMA channel that fails or is
// starved, a wait the kernel refuses, a clock gate closed under the driver,
// an interrupt at every instant of a race, a wire moved in the middle of a
// frame.

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include <algorithm>
#include <deque>
#include <optional>
#include <string>
#include <utility>

#include "host/sim_spi_v5.hpp"
#include "st/spi_v3.hpp"   // the two versions sit in one program
#include "../st/sim_bench.hpp"
#include "../st/spi_v5_suite.hpp"

using namespace brio;

namespace {

constexpr auto af = SimPinFunction::af5;
using Pins = SpiV5Pins<SimPinSel, SimPinSpeed>;

/// A receive engine that refuses a block while it runs one, as a controller
/// does whose channel cannot be written then.
template <uint8_t n>
class RefusingRx : public SimDmaRx<n, uint32_t> {
    using Base = SimDmaRx<n, uint32_t>;

public:
    template <typename T>
    static bool start(std::span<T> run) {
        return free() && Base::start(run) && take(run.size());
    }
    template <typename T>
    static bool start_discard(T* cell, uint16_t length) {
        return free() && Base::start_discard(cell, length) && take(length);
    }

private:
    static bool free() { return !SimDma::running(n) || SimDma::beats(n) >= last_; }
    static bool take(size_t beats) {
        last_ = SimDma::beats(n) + beats;
        return true;
    }
    static inline uint64_t last_ = 0;
};

/// What the two desks share.
struct Machine {
    using Chip = SimSpi5;
    using Clock = SimClock<SimSpi5::core_hz>;
    static constexpr Clock clock{};
    static constexpr SimPinSel dc{'E', 0};
    static constexpr SpiV5Clock fastest = SpiV5Clock::div2;
    static constexpr SimSpiKernel second_kernel = SimSpiKernel::pll;
    static constexpr uint8_t no_kernel_code = 7;
    static constexpr uint32_t kernel_permille = 0;

    static uint32_t cycles() { return static_cast<uint32_t>(SimBus::now()); }
    static void idle() { SimBus::idle(); }
    static bool pending(uint8_t line) { return SimBus::pending(line); }
    static void clear_pending(uint8_t line) { SimBus::clear_pending(line); }
    using Console = SimConsole;
};

/// Copies that never pause: channel 0, the first between equals, reading a
/// register of an instance no desk uses as fast as the controller moves, in
/// blocks many times longer than the FIFOs can wait.
struct Copies {
    using Engine = SimDmaRx<0, uint32_t>;
    static constexpr uint32_t value = 0x5AA5;
    static inline uint32_t into = 0;
    static inline bool running = false;
    static inline bool exact = false;
    static inline uint32_t blocks = 0;

    static void run(bool on) {
        using Source = SpiV5<SimSpi5, 4>;
        if (on) {
            Source::bus_clock(true);
            Source::reset();
            Source::regs().CR2 = value;
            SimDma::request(99, [](const void*) { return true; }, nullptr);
            Engine::arm(&Source::regs().CR2, 99, SimSpi5::dma_level_copy);
            exact = true;
            blocks = 0;
            running = true;
            next();
        } else {
            running = false;
            Engine::stop();
        }
    }
    static void next() {
        into = 0;
        (void)Engine::start_discard(&into, 10'000);
    }
    static void feed() {
        if (running && (Engine::service() & Engine::flag_complete) != 0u) {
            exact = exact && into == value;
            ++blocks;
            next();
        }
    }
};

/// Two instances of the larger class, a fifth wire for RDY, and all that a
/// desk may leave out.
struct SimDesk : Machine {
    static constexpr uint8_t host = 1;
    static constexpr uint8_t client = 2;
    static constexpr Pins host_pins{.sck = {'A', 5, af}, .miso = {'A', 6, af}, .mosi = {'A', 7, af}, .nss = {'A', 4, af}};
    static constexpr Pins client_pins{.sck = {'B', 13, af}, .miso = {'B', 14, af}, .mosi = {'B', 15, af}, .nss = {'B', 12, af}};
    static constexpr SimPinSel host_ready{'A', 8, af};
    static constexpr SimPinSel client_ready{'B', 11, af};
    static constexpr bool ready_wired = true;
    static constexpr uint8_t spare = 3;
    static constexpr SimPinSel spare_sck{'C', 10, af};
    using HostTx = SimDmaTx<1, uint32_t>;
    using HostRx = RefusingRx<2>;
    using ClientTx = SimDmaTx<3, uint32_t>;
    using ClientRx = SimDmaRx<4, uint32_t>;
    static inline SimBench bench{};

    static void idle() {
        Copies::feed();
        SimBus::idle();
    }
    /// Any address does here: the engine's next beat is told to fail.
    static const uint8_t* nowhere(bool source) {
        alignas(4) static std::array<uint8_t, 64> somewhere{};
        SimDma::fail(source ? HostTx::channel : HostRx::channel, 0);
        return somewhere.data();
    }
    static void starve(bool on) { SimDma::hold(HostRx::channel, on); }
    static void others(bool on) { Copies::run(on); }
    static bool others_right() { return Copies::exact && Copies::blocks != 0u; }
    static void divert_kernel(bool on) { SimSpi5::hsi_diverted = on; }
};
/// The same without the fifth wire.
struct FourWires : SimDesk {
    static constexpr bool ready_wired = false;
    static inline SimBench bench{};
};
/// Two of the smaller, one of them with no RDY pad.
struct SmallDesk : Machine {
    static constexpr uint8_t host = 4;
    static constexpr uint8_t client = 3;
    static constexpr Pins host_pins{.sck = {'D', 10, af}, .miso = {'D', 11, af}, .mosi = {'D', 12, af}, .nss = {'D', 9, af}};
    static constexpr Pins client_pins{.sck = {'C', 10, af}, .miso = {'C', 11, af}, .mosi = {'C', 12, af}, .nss = {'C', 9, af}};
    static constexpr SimPinSel host_ready{};
    static constexpr SimPinSel client_ready{};
    static constexpr bool ready_wired = false;
    using HostTx = SimDmaTx<5, uint32_t>;
    using HostRx = SimDmaRx<6, uint32_t>;
    using ClientTx = SimDmaTx<7, uint32_t>;
    using ClientRx = SimDmaRx<8, uint32_t>;
    static inline SimBench bench{};
};

/// A host of the smaller class and a client of the larger.
struct MixedDesk : Machine {
    static constexpr uint8_t host = SmallDesk::host;
    static constexpr uint8_t client = SimDesk::client;
    static constexpr Pins host_pins = SmallDesk::host_pins;
    static constexpr Pins client_pins = SimDesk::client_pins;
    static constexpr SimPinSel host_ready{};
    static constexpr SimPinSel client_ready{};
    static constexpr bool ready_wired = false;
    using HostTx = SmallDesk::HostTx;
    using HostRx = SmallDesk::HostRx;
    using ClientTx = SimDesk::ClientTx;
    using ClientRx = SimDesk::ClientRx;
    static inline SimBench bench{};
};

/// The machine at time zero, a desk's wires on it and its vectors bound.
template <typename Desk>
void power(const SimPace& pace, const SimDmaPace& dma = {.beat = 2}) {
    using Suite = SpiV5Suite<Desk>;
    SimSpi5::reset(pace, dma);
    SimPads::join(Desk::host_pins.sck.name(), Desk::client_pins.sck.name());
    SimPads::join(Desk::host_pins.miso.name(), Desk::client_pins.miso.name());
    SimPads::join(Desk::host_pins.mosi.name(), Desk::client_pins.mosi.name());
    SimPads::join(Desk::host_pins.nss.name(), Desk::client_pins.nss.name());
    if constexpr (Desk::ready_wired) {
        SimPads::join(Desk::host_ready.name(), Desk::client_ready.name());
        SimBus::handler(SpiV5<SimSpi5, Desk::spare>::irq(), &Suite::spare_isr);
    }
    SimBus::handler(SpiV5<SimSpi5, Desk::host>::irq(), &Suite::host_isr);
    SimBus::handler(SpiV5<SimSpi5, Desk::client>::irq(), &Suite::client_isr);
    for (const uint8_t channel : {Desk::HostTx::channel, Desk::HostRx::channel, Desk::ClientTx::channel, Desk::ClientRx::channel}) {
        SimDma::wire(channel, static_cast<uint8_t>(8u + channel));
        SimBus::handler(static_cast<uint8_t>(8u + channel), &Suite::dma_isr);
    }
}

struct Core {
    const char* name;
    SimPace pace;
};
constexpr Core cores[] = {
    {"a register a cycle", {.access = 1}},
    {"a Cortex-M's pace", {.access = 8, .jitter = 3, .latency = 6, .seed = 11}},
    {"the same, another seed", {.access = 8, .jitter = 3, .latency = 6, .seed = 1234567}},
    {"slow", {.access = 24, .jitter = 12, .latency = 40, .seed = 5}},
    {"slower than the fast rates", {.access = 48, .seed = 9}},
    {"slower than most of them", {.access = 200, .jitter = 50, .seed = 3}},
};

std::string joined(const std::vector<std::string>& lines) {
    std::string all;
    for (const std::string& l : lines) {
        all += "  " + l + "\n";
    }
    return all;
}

/// What letter a does on purpose: the configuration written under SPE and
/// under IOLOCK, which the model tells and does not take.
bool meant(char key, const std::string& breach) {
    return key == 'a' && (breach.ends_with("CFG1 written with SPE set") || breach.ends_with("CFG2 written with SPE set") ||
                          breach.ends_with("CRCPOLY written with SPE set") || breach.ends_with("UDRDR written with SPE set") ||
                          breach.ends_with("CFG2 written with IOLOCK set"));
}

template <typename Desk>
void whole_suite(std::span<const Core> on) {
    if (Desk::bench.letters().empty()) {
        SpiV5Suite<Desk>::letters();
    }
    for (const SimLetter& l : Desk::bench.letters()) {
        for (const Core& core : on) {
            const std::string name = std::string("[") + l.key + "] " + l.title + ", on a core: " + core.name;
            SUBCASE(name.c_str()) {
                power<Desk>(core.pace);
                const SimScore s = Desk::bench.run(l);
                INFO(s.text);
                CHECK(s.fail == 0u);
                CHECK(s.pass + s.skipped > 0u);
                auto broken = SimBus::take_breaches();
                std::erase_if(broken, [&](const std::string& b) { return meant(l.key, b); });
                INFO("breaches:\n" << joined(broken));
                CHECK(broken.empty());
            }
        }
    }
}

} // namespace

TEST_CASE("the suite of the SPI, version 5, on the model") { whole_suite<SimDesk>(cores); }

TEST_CASE("the same on the block's smaller class") { whole_suite<SmallDesk>(std::span(cores).subspan(0, 2)); }

TEST_CASE("a host of the smaller class with a client of the larger: the letters that move frames") {
    for (const Core& core : cores) {
        CAPTURE(core.name);
        power<MixedDesk>(core.pace);
        const SimScore s = MixedDesk::bench.run({'y', "the smaller class", &SpiV5Suite<MixedDesk>::lesser});
        INFO(s.text);
        CHECK(s.fail == 0u);
        CHECK(s.pass > 0u);
        const auto broken = SimBus::take_breaches();
        INFO("breaches:\n" << joined(broken));
        CHECK(broken.empty());
    }
}

TEST_CASE("the whole suite with a resistor on the select's wire and one on the host's RDY pad") {
    // As a board may have them: the select held up through a few kilohms, the
    // RDY pad held to ground. Stronger than any pad's pull, weaker than an
    // output, so no letter may count on a pull there.
    if (SimDesk::bench.letters().empty()) {
        SpiV5Suite<SimDesk>::letters();
    }
    for (const bool up : {true, false}) {
        for (const SimLetter& l : SimDesk::bench.letters()) {
            CAPTURE(l.key);
            CAPTURE(up);
            power<SimDesk>(cores[1].pace);
            SimPads::lean(SimDesk::host_pins.nss.name(), up ? SimPull::up : SimPull::down);
            SimPads::lean(SimDesk::host_ready.name(), SimPull::down);
            const SimScore s = SimDesk::bench.run(l);
            INFO(s.text);
            CHECK(s.fail == 0u);
            CHECK(s.skipped == (l.key == 't' ? 1u : 0u));   // the level the resistor refuses
            auto broken = SimBus::take_breaches();
            std::erase_if(broken, [&](const std::string& b) { return meant(l.key, b); });
            INFO("breaches:\n" << joined(broken));
            CHECK(broken.empty());
        }
    }
}

TEST_CASE("a window cut in the middle of a frame is closed, whichever edge of a frame CTSIZE counts at") {
    for (const bool early : {false, true}) {
        CAPTURE(early);
        power<SimDesk>(cores[1].pace);
        SimSpi5::model<SimDesk::client>().counts_early = early;
        const SimScore s = SimDesk::bench.run({'w', "a cut window", &SpiV5Suite<SimDesk>::cut_letter});
        SimSpi5::model<SimDesk::client>().counts_early = false;
        INFO(s.text);
        CHECK(s.fail == 0u);
        CHECK(s.skipped == 0u);
        CHECK(s.text.find(early ? "CTSIZE 0 in the middle" : "CTSIZE 1 in the middle") != std::string::npos);
    }
}

// =============================================================================
// What only a simulator can stage
// =============================================================================

namespace {

using H = SpiV5<SimSpi5, SimDesk::host>;
using P = SpiV5<SimSpi5, SimDesk::client>;
using Host = SpiV5Host<SimSpi5, SimDesk::host, SimDesk::host_pins>;
using DmaHost = SpiV5Host<SimSpi5, SimDesk::host, SimDesk::host_pins, SimDesk::HostTx, SimDesk::HostRx>;
using Client = SpiV5Client<SimSpi5, SimDesk::client, SimDesk::client_pins>;
using Select = SimPin<SimDesk::host_pins.nss>;
using Dc = SimPin<SimDesk::dc>;

constexpr uint8_t tx_channel = SimDesk::HostTx::channel;
constexpr uint8_t rx_channel = SimDesk::HostRx::channel;
constexpr SimPadName sck_pad = SimDesk::host_pins.sck.name();
constexpr SimPadName select_pad = SimDesk::host_pins.nss.name();
constexpr SimPadName dc_pad = SimDesk::dc.name();

/// How many times the host's vectors told of an end.
unsigned ends = 0;

/// One host whose MOSI comes back on its MISO, so that a frame received is
/// the frame sent: enough where the far end is not what is judged.
void loop_back(const SimPace& pace, const SimDmaPace& dma = {.beat = 2}) {
    SimSpi5::reset(pace, dma);
    SimPads::join({'A', 6}, {'A', 7});
    for (const uint8_t channel : {tx_channel, rx_channel}) {
        SimDma::wire(channel, static_cast<uint8_t>(8u + channel));
        SimBus::handler(static_cast<uint8_t>(8u + channel), [] { ends += DmaHost::dma_isr(); });
    }
    Select::output(true);
    Dc::output(true);
    ends = 0;
}

constexpr uint16_t most = 120;
alignas(4) std::array<uint8_t, 4u * most> out, in;

template <typename Task>
typename Task::Request request(uint16_t len, SpiEngine engine, SpiV5Clock clock = SpiV5Clock::div8,
                               SpiV5DataSize bits = SpiV5DataSize::bits8) {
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
/// Wait for the vectors to tell of an end: a frame of 8 bits at kernel/8 is
/// 256 cycles, the longest request 120 of them.
bool told() {
    for (unsigned i = 0; i < 100'000u && ends == 0u; ++i) {
        SimBus::idle();
    }
    return ends == 1u;
}
bool lines_high() { return SimPads::level(select_pad) && SimPads::level(dc_pad); }
/// A request whole: every frame back, one end told, the lines let go.
template <typename Task>
bool crosses(uint16_t len, SpiEngine engine, SpiV5Clock clock = SpiV5Clock::div8,
             SpiV5DataSize bits = SpiV5DataSize::bits8) {
    ends = 0;
    const SpiStart s = Task::start(request<Task>(len, engine, clock, bits));
    const bool over = engine == SpiEngine::polled ? s.ended && s.status == spi_ok : !s.ended && told();
    const ptrdiff_t bytes = static_cast<ptrdiff_t>(len) * spi_access_bytes(spi_data_bits(bits));
    return over && Task::status() == spi_ok && lines_high() && std::equal(out.begin(), out.begin() + bytes, in.begin());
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

TEST_CASE("a DMA channel that fails, at any beat: spi_dma_fault once, both lines let go, the next request exact") {
    // The transmit channel's first beats go while start() has still to lower
    // the select or to set CSTART, and they fill the FIFO before the clock
    // runs; past the sixteenth it fails under the run. How many beats fit
    // ahead of what is the controller's pace against the core's.
    for (const uint8_t channel : {tx_channel, rx_channel}) {
        for (const uint32_t beat : {1u, 2u, 6u}) {
            for (uint32_t beats = 0; beats < 24u; ++beats) {
                for (const SpiEngine after : {SpiEngine::polled, SpiEngine::dma}) {
                    CAPTURE(channel);
                    CAPTURE(beat);
                    CAPTURE(beats);
                    loop_back({.access = 4}, {.beat = beat});
                    REQUIRE(DmaHost::init(SimDesk::clock));
                    SimDma::fail(channel, beats);
                    CHECK_FALSE(DmaHost::start(request<DmaHost>(40, SpiEngine::dma)).ended);
                    CHECK(told());
                    CHECK(DmaHost::status() == spi_dma_fault);
                    CHECK(lines_high());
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
}

TEST_CASE("the reset a fault leaves owed is paid by prime() as well: SCK at the new rest, the FIFOs empty") {
    loop_back({.access = 4});
    REQUIRE(DmaHost::init(SimDesk::clock));
    SimDma::fail(rx_channel, 1);
    CHECK_FALSE(DmaHost::start(request<DmaHost>(40, SpiEngine::dma)).ended);
    CHECK(told());
    DmaHost::prime(SpiMode::mode3, SpiV5Clock::div8);
    CHECK(SimPads::level(sck_pad));
    CHECK_FALSE(H::enabled());
    // Paid here and not by the start() that follows, which may stand under a
    // select the caller has lowered already: no reset lets SCK go there. The
    // wire's resistor would take it down.
    SimPads::lean(sck_pad, SimPull::down);
    const uint32_t falls = SimPads::falls(sck_pad);
    auto r = request<DmaHost>(1, SpiEngine::polled);
    r.cs = {};
    r.mode = SpiMode::mode3;
    Select::clear();
    CHECK(DmaHost::start(r).status == spi_ok);
    Select::set();
    CHECK(SimPads::falls(sck_pad) - falls == 8u);
    CHECK(crosses<DmaHost>(9, SpiEngine::dma));
    DmaHost::release();
    no_breach();
}

TEST_CASE("a receive channel starved until a frame is lost: spi_overrun, and the next request is exact") {
    loop_back({.access = 4});
    REQUIRE(DmaHost::init(SimDesk::clock));
    // Another transfer of the receive channel's level on a lower number, whose
    // request never falls: a frame of 8 bits at kernel/2 is 64 cycles and the
    // FIFO holds sixteen, so 1200 beats of 2 cycles are more than twice that.
    using Other = SimDmaRx<0, uint8_t>;
    using S3 = SpiV5<SimSpi5, 3>;
    static uint8_t sink = 0;
    S3::bus_clock(true);
    SimDma::request(99, [](const void*) { return true; }, nullptr);
    Other::arm(&S3::regs().CR2, 99, SimDmaPriority::very_high);
    CHECK_FALSE(DmaHost::start(request<DmaHost>(60, SpiEngine::dma, SpiV5Clock::div2)).ended);
    SimBus::advance(1200);
    REQUIRE(ends == 0u);
    CHECK(Other::start_discard(&sink, 1200));
    CHECK(told());
    CHECK(SimSpi5::model<1>().counts().lost > 0u);
    CHECK(DmaHost::status() == spi_overrun);
    CHECK(lines_high());
    Other::stop();
    CHECK(crosses<DmaHost>(60, SpiEngine::dma, SpiV5Clock::div2));
    DmaHost::release();
    no_breach();
}

TEST_CASE("a DMA slower than the wire: the receive channel goes first and no frame is lost") {
    // A frame of 8 bits at kernel/2 is 64 cycles and wants two beats of 40:
    // the channel that waits must be the transmit one, which only stops the
    // clock. The other way round, the receive one is 16 cycles short a frame,
    // and forty frames fill its FIFO.
    loop_back({.access = 4}, {.beat = 40});
    REQUIRE(DmaHost::init(SimDesk::clock));
    CHECK(crosses<DmaHost>(most, SpiEngine::dma, SpiV5Clock::div2));
    CHECK(SimSpi5::model<1>().counts().lost == 0u);
    DmaHost::release();
    no_breach();
}

TEST_CASE("a request on the engines takes one interrupt, the receive channel's") {
    loop_back({.access = 4});
    REQUIRE(DmaHost::init(SimDesk::clock));
    CHECK(crosses<DmaHost>(60, SpiEngine::dma));
    CHECK(SimBus::entries(8u + rx_channel) == 1u);
    CHECK(SimBus::entries(8u + tx_channel) == 0u);
    CHECK(SimBus::entries(H::irq()) == 0u);
    DmaHost::release();
    no_breach();
}

TEST_CASE("release() and recover() under a block leave neither channel running over the lent buffers") {
    for (const bool whole : {true, false}) {
        loop_back({.access = 4});
        REQUIRE(DmaHost::init(SimDesk::clock));
        CHECK_FALSE(DmaHost::start(request<DmaHost>(60, SpiEngine::dma)).ended);
        REQUIRE(SimDma::running(tx_channel));
        REQUIRE(SimDma::running(rx_channel));
        if (whole) {
            DmaHost::release();
        } else {
            CHECK(DmaHost::recover());
        }
        CHECK_FALSE(SimDma::running(tx_channel));
        CHECK_FALSE(SimDma::running(rx_channel));
        CHECK(lines_high());
        SimBus::advance(100'000);
        CHECK(ends == 0u);
        no_breach();
    }
}

TEST_CASE("an SCK that never rests: the vector gives up after half a period, spi_stalled") {
    loop_back({.access = 4});
    SimBus::attach(hand);
    REQUIRE(DmaHost::init(SimDesk::clock));
    // The pad is taken once EOT stands, for the run's end goes by the clock it
    // reads. At kernel/256 half a period is 512 cycles and the one frame's last
    // sample the 25th of them after CSTART; the last edge is the 26th.
    CHECK_FALSE(DmaHost::start(request<DmaHost>(1, SpiEngine::dma, SpiV5Clock::div256)).ended);
    hand.in_cycles(25u * 512u + 256u, [] { SimPads::configure(sck_pad, SimPadMode::input, SimPull::up, false, 0); });
    CHECK(told());
    CHECK(DmaHost::status() == spi_stalled);
    CHECK(lines_high());
    REQUIRE(DmaHost::init(SimDesk::clock));
    CHECK(crosses<DmaHost>(8, SpiEngine::dma));
    DmaHost::release();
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

    const uint32_t frames = SimSpi5::model<1>().counts().frames;
    const uint32_t select_falls = SimPads::falls(select_pad);
    const uint32_t dc_falls = SimPads::falls(dc_pad);
    auto r = request<Task>(3, engine);
    r.cs_setup_us = 10;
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
    CHECK(SimSpi5::model<1>().counts().frames == frames);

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

TEST_CASE("a select's setup stands once in a request, ahead of its command and not of its data") {
    loop_back({.access = 4});
    REQUIRE(DmaHost::init(SimDesk::clock));
    for (const SpiEngine engine : {SpiEngine::polled, SpiEngine::dma}) {
        const auto lasts = [engine](uint8_t setup_us) {
            auto r = request<DmaHost>(3, engine);
            r.cmd = r.tx;
            r.cmd_len = 2;
            r.cs_setup_us = setup_us;
            ends = 0;
            const uint64_t from = SimBus::now();
            const SpiStart s = DmaHost::start(r);
            CHECK((s.ended ? s.status == spi_ok : told()));
            return SimBus::now() - from;
        };
        constexpr uint64_t setup = 10u * (SimSpi5::core_hz / 1'000'000u);
        const uint64_t bare = lasts(0);
        const uint64_t held = lasts(10);
        // Once, and neither never nor twice: an end is seen by a loop of a few
        // accesses, so the figure is not exact to the cycle.
        CHECK(held > bare + setup / 2u);
        CHECK(held < bare + 3u * setup / 2u);
    }
    DmaHost::release();
    no_breach();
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
    auto r = request<DmaHost>(4, SpiEngine::dma, SpiV5Clock::div8, SpiV5DataSize::bits16);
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

TEST_CASE("engines narrower than the frame refuse it, and carry what fits them; a slow SCK pad is the ceiling") {
    using Narrow = SpiV5Host<SimSpi5, 3, SmallDesk::client_pins, SimDmaTx<7, uint8_t>, SimDmaRx<8, uint8_t>>;
    loop_back({.access = 4});
    SimPads::join({'C', 11}, {'C', 12});
    SimDma::wire(8, 16);
    SimBus::handler(16, [] { ends += Narrow::dma_isr(); });
    REQUIRE(Narrow::init(SimDesk::clock));
    CHECK(Narrow::max_sck_hz() == 3'000'000u);
    CHECK(Narrow::ceiling_clock() == SpiV5Clock::div8);     // 16 MHz / 8 = 2 MHz
    CHECK(crosses<Narrow>(9, SpiEngine::dma, SpiV5Clock::div2));
    // Before the command, which the loop would carry, has gone out.
    auto wide = request<Narrow>(4, SpiEngine::dma, SpiV5Clock::div2, SpiV5DataSize::bits16);
    wide.cmd = wide.tx;
    wide.cmd_len = 2;
    const uint32_t falls = SimPads::falls(select_pad);
    CHECK(Narrow::start(wide).status == spi_rejected);
    CHECK(SimPads::falls(select_pad) == falls);
    CHECK(crosses<Narrow>(9, SpiEngine::polled, SpiV5Clock::div2, SpiV5DataSize::bits16));
    CHECK(Narrow::start(request<Narrow>(4, SpiEngine::polled, SpiV5Clock::div2, SpiV5DataSize::bits24)).status ==
          spi_rejected);                                    // not this class's
    Narrow::release();
    no_breach();
}

TEST_CASE("the clock gate closed under the host: every access a breach, recover() false until it opens") {
    loop_back({.access = 4});
    REQUIRE(Host::init(SimDesk::clock));
    H::bus_clock(false);
    CHECK(Host::prepare(SimDesk::Clock::hz) == ClockReady::ready);   // it holds no block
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

TEST_CASE("a kernel source whose selector has been moved ahead of the block's: init() says no at both ends") {
    loop_back({.access = 4});
    SimSpi5::hsi_diverted = true;
    CHECK_FALSE(Host::init(SimDesk::clock));
    CHECK_FALSE(Client::init(SimDesk::clock));
    CHECK(SimPads::mode(sck_pad) != SimPadMode::function);
    SimSpi5::hsi_diverted = false;
    CHECK(Host::init(SimDesk::clock));
    CHECK(Client::init(SimDesk::clock));
    Host::release();
    Client::release();
    no_breach();
}

TEST_CASE("a host whose kernel clock is the core's: the ceiling's division follows it, or the rate cannot be served") {
    using Follows = SpiV5Host<SimSpi5, SimDesk::host, SimDesk::host_pins, SimNoEngine, SimNoEngine, SimSpiKernel::core>;
    loop_back({.access = 4});
    REQUIRE(Follows::init(SimDesk::clock, 1'000'000));
    CHECK(Follows::ceiling_clock() == SpiV5Clock::div64);
    CHECK(Follows::prepare(16'000'000) == ClockReady::ready);
    Follows::commit(16'000'000);
    CHECK(Follows::reference_hz() == 16'000'000u);
    CHECK(Follows::ceiling_clock() == SpiV5Clock::div16);
    CHECK(Follows::prepare(257'000'000) == ClockReady::cannot);
    CHECK_FALSE(Follows::fail_over(300'000'000));
    CHECK(Follows::ceiling_clock() == SpiV5Clock::div256);   // the closest there is
    CHECK(Follows::fail_over(64'000'000));
    CHECK(crosses<Follows>(9, SpiEngine::polled));
    Follows::release();
    CHECK(Follows::prepare(300'000'000) == ClockReady::ready);
    no_breach();
}

TEST_CASE("the select lost in the middle of a frame: the run ends with the whole ones, and the next window is exact") {
    for (const bool answers : {false, true}) {
        power<SimDesk>({.access = 4});
        SimBus::attach(hand);
        Select::output(true);
        REQUIRE(Host::init(SimDesk::clock));
        REQUIRE(Client::init(SimDesk::clock));
        const auto open = [](uint32_t frames_word, uint16_t n) {
            H::disable();
            Host::prime(SpiMode::mode0, SpiV5Clock::div256);
            REQUIRE(H::size(n));
            H::enable();
            for (uint16_t i = 0; i < n; ++i) {
                H::write8(static_cast<uint8_t>(frames_word >> (8u * i)));
            }
        };
        open(0x332211, 3);
        // The client arms itself with the select high, so a hand lowers it, and
        // lifts it two frames and a half after the first: a frame is 8192
        // cycles, and it begins five periods of 1024 after CSTART.
        hand.in_cycles(400, [] {
            SimPads::output_level(select_pad, false);
            H::start();
            hand.in_cycles(5u * 1024u + 5u * 8192u / 2u, [] { SimPads::output_level(select_pad, true); });
        });
        std::array<uint8_t, 3> got{};
        const std::array<uint8_t, 3> said{0x5A, 0xC3, 0x96};
        const auto cut = answers ? Client::exchange(std::span<const uint8_t>(said), std::span<uint8_t>(got), 100'000)
                                 : Client::receive(std::span<uint8_t>(got), 100'000);
        CHECK(cut.end == Client::RunEnd::closed);
        CHECK(cut.count == 2u);
        CHECK(got == std::array<uint8_t, 3>{0x11, 0x22, 0x00});
        CHECK(SimSpi5::model<2>().counts().broken == 1u);
        SimBus::advance(20'000);

        open(0x665544, 3);
        hand.in_cycles(400, [] {
            SimPads::output_level(select_pad, false);
            H::start();
        });
        const auto whole = Client::receive(std::span<uint8_t>(got), 100'000);
        CHECK(whole.end == Client::RunEnd::complete);
        CHECK(got == std::array<uint8_t, 3>{0x44, 0x55, 0x66});
        SimBus::advance(2'000);
        Select::set();
        Client::release();
        Host::release();
        no_breach();
    }
}

TEST_CASE("a window that opens and closes behind an interrupt: the run that waits for it takes its frames") {
    // The handler holds the core over the whole window, three frames of 8192
    // cycles, while the run polls a pad that reads high before and after.
    static bool knock;
    static constexpr uint8_t line = 40;
    for (const unsigned verb : {0u, 1u, 2u}) {
        power<SimDesk>({.access = 4});
        SimBus::attach(hand);
        knock = false;
        SimBus::wire(line, [](const void*) { return knock; }, nullptr);
        SimBus::handler(line, [] {
            knock = false;
            Select::clear();
            H::start();
            SimBus::advance(5u * 8192u);
            Select::set();
        });
        SimBus::enable(line);
        Select::output(true);
        REQUIRE(Host::init(SimDesk::clock));
        REQUIRE(Client::init(SimDesk::clock));
        Host::prime(SpiMode::mode0, SpiV5Clock::div256);
        H::disable();
        REQUIRE(H::size(3));
        H::enable();
        for (const uint8_t v : {0x11, 0x22, 0x33}) {
            H::write8(v);
        }
        hand.in_cycles(2000, [] { knock = true; });
        std::array<uint8_t, 3> got{};
        const std::array<uint8_t, 3> said{0x5A, 0xC3, 0x96};
        const auto r = verb == 0u   ? Client::receive(std::span<uint8_t>(got), 10'000)
                       : verb == 1u ? Client::exchange(std::span<const uint8_t>(said), std::span<uint8_t>(got), 10'000)
                                    : Client::answer(std::span<const uint8_t>(said), 10'000);
        CAPTURE(verb);
        CHECK(r.end == Client::RunEnd::complete);
        CHECK(r.count == 3u);
        CHECK((verb == 2u || got == std::array<uint8_t, 3>{0x11, 0x22, 0x33}));
        SimBus::disable(line);
        Client::release();
        Host::release();
        no_breach();
    }
}

TEST_CASE("a stall's reset moves SCK behind a released select") {
    // A pull-down on the clock's wire and a mode that rests it high: SCK falls
    // when the reset takes AFCNTR away and rises when the setting is written
    // back.
    power<SimDesk>({.access = 4});
    SimPads::join(sck_pad, {'E', 1});
    SimPads::configure({'E', 1}, SimPadMode::input, SimPull::down, false, 0);
    Select::output(true);
    REQUIRE(Host::init(SimDesk::clock));
    Host::prime(SpiMode::mode3, SpiV5Clock::div8);
    REQUIRE(Client::init(SimDesk::clock, {.mode = SpiMode::mode3}));
    REQUIRE(Client::arm(2));
    Client::write(0x81);
    Client::write(0x42);
    SimSpi5::kernel_stopped<1>(true);
    auto r = request<Host>(2, SpiEngine::polled);
    r.mode = SpiMode::mode3;
    const uint32_t rises = SimPads::rises(sck_pad);
    CHECK(Host::start(r).status == spi_stalled);
    CHECK(SimPads::rises(sck_pad) == rises + 1u);
    SimSpi5::kernel_stopped<1>(false);
    CHECK(SimSpi5::model<2>().counts().broken == 0u);   // a selected client would have taken a bit
    CHECK(Host::start(r).status == spi_ok);
    CHECK(in[0] == 0x81);
    CHECK(in[1] == 0x42);
    Client::release();
    Host::release();
    no_breach();
}

/// The chip with a guard that lets the machine go on as it opens: what was
/// held under the mask is taken at the very next instruction, as it is on a
/// processor.
struct OpeningGuard {
    std::optional<SimGuard> held{std::in_place};
    ~OpeningGuard() {
        held.reset();
        SimBus::idle();
    }
};
struct OpeningChip : SimSpi5 {
    using Guard = OpeningGuard;
};

TEST_CASE("fail_over() against a block's own end: one answer, never two, at every instant") {
    using DmaHost = SpiV5Host<OpeningChip, SimDesk::host, SimDesk::host_pins, SimDesk::HostTx, SimDesk::HostRx>;
    // Eight frames of 64 cycles after five periods of 8, their beats, the
    // vector's latency of up to 40 and its entry: all over within 800.
    bool cut = false;
    bool ended = false;
    for (uint32_t k = 0; k < 800u; ++k) {
        loop_back({.access = 4, .latency = 40, .seed = k + 1u});
        for (const uint8_t channel : {tx_channel, rx_channel}) {
            SimBus::handler(static_cast<uint8_t>(8u + channel), [] { ends += DmaHost::dma_isr(); });
        }
        REQUIRE(DmaHost::init(SimDesk::clock));
        CHECK_FALSE(DmaHost::start(request<DmaHost>(8, SpiEngine::dma, SpiV5Clock::div2)).ended);
        SimBus::advance(k);
        CHECK(DmaHost::fail_over(SimDesk::Clock::hz));
        const bool lost = DmaHost::clock_lost();
        SimBus::advance(2000);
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

/// Letter q alone, the host's RDY pad held to ground by a resistor off the
/// chip, as a board's socket or divider does, or let be.
template <typename Desk>
SimScore ready_letter(bool held) {
    power<Desk>({.access = 8, .jitter = 3, .latency = 6, .seed = 11});
    if (held) {
        SimPads::lean(Desk::host_ready.name(), SimPull::down);
    }
    const SimScore s = Desk::bench.run({'q', "RDY", &SpiV5Suite<Desk>::ready_letter});
    INFO(s.text);
    CHECK(s.fail == 0u);
    no_breach();
    return s;
}

TEST_CASE("RDY's letter leans on no pull of the pad: with the wire it judges the same on a pad the board holds low") {
    const SimScore free = ready_letter<SimDesk>(false);
    const SimScore held = ready_letter<SimDesk>(true);
    CHECK(free.skipped == 0u);
    CHECK(held.skipped == 0u);
    CHECK(held.pass == free.pass);
}

TEST_CASE("RDY's letter without the wire: the pad's pulls, or what the board leaves of them") {
    const SimScore free = ready_letter<FourWires>(false);
    CHECK(free.skipped == 1u);   // the two pads' half
    const SimScore held = ready_letter<FourWires>(true);
    CHECK(held.skipped == 3u);   // and the two levels the resistor refuses
    CHECK(held.pass + 2u == free.pass);
}

TEST_CASE("a RDY pad nobody drives holds the host back, at either level") {
    static constexpr Pins pins{.sck = {'A', 5, af}, .miso = {'A', 6, af}, .mosi = {'A', 7, af}, .rdy = {'A', 8, af}};
    using Waiting = SpiV5Host<SimSpi5, 1, pins>;
    for (const bool low : {false, true}) {
        CAPTURE(low);
        power<SimDesk>({.access = 4});
        REQUIRE(Waiting::init(SimDesk::clock, {.ready_wait_min_us = 50, .ready_active_low = low}));
        uint8_t in[2] = {};
        Waiting::Request r{};
        r.rx = lend<Lease::reply>(static_cast<uint8_t*>(in));
        r.len = 2;
        CHECK(SimPads::level(pins.rdy.name()) == low);
        CHECK(Waiting::start(r).status == spi_stalled);
        Waiting::release();
    }
    no_breach();
}

TEST_CASE("a request whose bound passes 32 bits is refused before anything moves") {
    static constexpr Pins pins{.sck = {'A', 5, af}, .miso = {'A', 6, af}, .mosi = {'A', 7, af}, .rdy = {'A', 8, af}};
    using Waiting = SpiV5Host<SimSpi5, 1, pins>;
    power<SimDesk>({.access = 4});
    // A frame of 32 bits and 15 periods at kernel/256, the kernel a quarter of
    // the core: 47 x 256 x 4 = 48128 cycles. 65535 of them and the two more of
    // the bound are 3154164736, and a wait of 17825041 us at 64 MHz makes it
    // 2^32 + 64: cut to 32 bits, a bound of 64 polls.
    REQUIRE(Waiting::init(SimDesk::clock, {.frame_gap = 15, .ready_wait_min_us = 17'825'041}));
    Select::output(true);
    Waiting::Request r{};
    r.cs = Select::ref();
    r.len = 0xFFFF;
    r.clock = SpiV5Clock::div256;
    r.bits = SpiV5DataSize::bits32;
    const uint32_t falls = SimPads::falls(select_pad);
    const SpiStart s = Waiting::start(r);
    CHECK(s.ended);
    CHECK(s.status == spi_rejected);
    CHECK(SimPads::falls(select_pad) == falls);
    CHECK(SimPads::level(select_pad));
    Waiting::release();
    no_breach();
}

/// A long line on MISO: the client's pad reaches the host's `delay` cycles
/// late. It hears the client on a pad of its own, joined to the client's.
struct LongLine {
    static constexpr SimPadName near{'E', 5};
    uint64_t delay = 0;
    SimPadName far{};
    SimSignal in{};
    std::deque<std::pair<uint64_t, bool>> on_the_way{};

    void lay(SimPadName from, SimPadName to, uint64_t cycles) {
        delay = cycles;
        far = to;
        in.self = this;
        in.moved = [](void* self) {
            auto& line = *static_cast<LongLine*>(self);
            line.on_the_way.emplace_back(SimBus::now() + line.delay, line.in.seen);
        };
        SimPads::route(near, 1, in);
        SimPads::join(near, from);
        SimPads::configure(near, SimPadMode::function, SimPull::none, false, 1);
        SimPads::drive(far, in.seen);
        SimBus::attach(*this);
    }
    uint32_t read(uint32_t, uint8_t) { return 0; }
    void write(uint32_t, uint32_t, uint8_t) {}
    uint64_t next() const { return on_the_way.empty() ? SimBus::never : on_the_way.front().first; }
    void run() {
        const bool level = on_the_way.front().second;
        on_the_way.pop_front();
        SimPads::drive(far, level);
    }
};

TEST_CASE("MISO sampled half a period late: a long line's bytes are right with it alone, a short one's with none") {
    using Host = SpiV5Host<SimSpi5, 1, SimDesk::host_pins>;
    using Client = SpiV5Client<SimSpi5, 2, SimDesk::client_pins>;
    using Cs = SimPin<SimDesk::host_pins.nss>;
    // kernel/16 of the core's clock over four: an SCK period of 64 core cycles.
    constexpr uint64_t period = 64;
    struct Line {
        const char* name;
        uint64_t delay;
        bool prompt;   ///< exact with the sample on its own edge
        bool late;     ///< exact with the sample half a period after it
    };
    constexpr Line lines[] = {{"no delay", 0, true, true},
                              {"a third of a period", period / 3u, true, true},
                              {"three quarters of a period", 3u * period / 4u, false, true}};
    for (const Line& line : lines) {
        for (const bool late : {false, true}) {
            CAPTURE(line.name);
            CAPTURE(late);
            SimSpi5::reset({.access = 1});
            SimPads::join(SimDesk::host_pins.sck.name(), SimDesk::client_pins.sck.name());
            SimPads::join(SimDesk::host_pins.mosi.name(), SimDesk::client_pins.mosi.name());
            SimPads::join(SimDesk::host_pins.nss.name(), SimDesk::client_pins.nss.name());
            LongLine wire;
            wire.lay(SimDesk::client_pins.miso.name(), SimDesk::host_pins.miso.name(), line.delay);
            Cs::output(true);
            REQUIRE(Host::init(SimDesk::clock, {.sample_late = late}));
            for (const SpiMode mode : {SpiMode::mode0, SpiMode::mode1, SpiMode::mode2, SpiMode::mode3}) {
                const uint8_t out[6] = {0x3C, 0xA5, 0x01, 0x80, 0x5A, 0xF0};
                const uint8_t answers[6] = {0x96, 0x2D, 0xB1, 0x4E, 0x01, 0x80};
                uint8_t in[6] = {};
                Host::prime(mode, SpiV5Clock::div16);
                REQUIRE(Client::init(SimDesk::clock, {.mode = mode}));
                REQUIRE(Client::arm(6));
                for (const uint8_t v : answers) {
                    Client::write(v);
                }
                Host::Request r{};
                r.cs = Cs::ref();
                r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(out));
                r.rx = lend<Lease::reply>(static_cast<uint8_t*>(in));
                r.len = 6;
                r.cs_setup_us = 2;   // the first bit's own way down the line
                r.mode = mode;
                CHECK(Host::start(r).status == spi_ok);
                bool heard = true;
                for (const uint8_t v : out) {
                    heard = Client::poll() == std::optional<uint32_t>{v} && heard;
                }
                CHECK(heard);   // MOSI is the client's to sample, on its own edge
                CAPTURE(mode);
                CHECK(std::equal(std::begin(in), std::end(in), std::begin(answers)) == (late ? line.late : line.prompt));
            }
            no_breach();
            Client::release();
            Host::release();
        }
    }
}

TEST_CASE("an instance without the sampling delay: init() refuses it, and takes the same without it") {
    using Host = SpiV5Host<SimSpi5, 4, SmallDesk::host_pins>;
    static_assert(!Host::Resource::instance_class.sampling_delay);
    power<SmallDesk>({.access = 1});
    CHECK_FALSE(Host::init(SimDesk::clock, {.sample_late = true}));
    CHECK(Host::init(SimDesk::clock, {}));
    no_breach();
}

TEST_CASE("a client's vector is off after init(), whatever ran on the instance before it") {
    power<SimDesk>({.access = 4});
    SimBus::enable(SpiV5<SimSpi5, SimDesk::client>::irq());
    REQUIRE(Client::init(SimDesk::clock));
    CHECK_FALSE(SimBus::enabled(SpiV5<SimSpi5, SimDesk::client>::irq()));
    Client::release();
    no_breach();
}

TEST_CASE("the pads: each at the class it was given, and all of them let go by release()") {
    static constexpr Pins fast{.sck = {'A', 5, af}, .miso = {'A', 6, af}, .mosi = {'A', 7, af}, .rdy = {'A', 8, af},
                               .speed = SimPinSpeed::very_high};
    static constexpr Pins slow{.sck = {'B', 13, af}, .miso = {'B', 14, af}, .mosi = {'B', 15, af}, .nss = {'B', 12, af},
                               .rdy = {'B', 11, af}, .speed = SimPinSpeed::low};
    using Fast = SpiV5Host<SimSpi5, 1, fast>;
    using Slow = SpiV5Client<SimSpi5, 2, slow>;
    power<SimDesk>({.access = 4});
    REQUIRE(Fast::init(SimDesk::clock));
    REQUIRE(Slow::init(SimDesk::clock));
    CHECK(SimPin<fast.sck>::speed == SimPinSpeed::very_high);
    CHECK(SimPin<fast.mosi>::speed == SimPinSpeed::very_high);
    CHECK(SimPin<slow.miso>::speed == SimPinSpeed::low);
    CHECK(SimPin<slow.rdy>::speed == SimPinSpeed::low);
    Slow::release();
    Fast::release();
    for (const SimPinSel& pad : {fast.sck, fast.miso, fast.mosi, fast.rdy, slow.sck, slow.miso, slow.mosi, slow.nss,
                                 slow.rdy}) {
        CAPTURE(pad.port);
        CAPTURE(pad.pin);
        CHECK(SimPads::mode(pad.name()) == SimPadMode::analog);
    }
    no_breach();
}
