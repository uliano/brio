// The suite of ST's SPI, version 2 (test/st/spi_v2_suite.hpp), on the
// block's model (brio/host/sim_spi_v2.hpp): the letters a board runs, on a
// machine of three instances, under cores from one that polls a register in
// a cycle to one that takes two hundred. Then once more with the host on a
// bus four times slower than the core, with a resistor on the select's
// wire, and each letter behind every other with no reset between, as a
// person at a board's menu runs them. A letter must pass on all of them,
// and the driver must break no rule of the manual on the way: the model
// lists each one broken (SimBus::breaches()).
//
// After the suite, what no board can stage: a DMA channel that fails at a
// given beat, a wait the kernel refuses, a clock gate closed under the
// driver, an interrupt at every instant of a race.

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include <algorithm>
#include <span>
#include <string>

#include "host/sim_spi_v2.hpp"
#include "st/spi_v3.hpp"   // two versions sit in one program
#include "../st/sim_bench.hpp"
#include "../st/spi_v2_i2s_suite.hpp"
#include "../st/spi_v2_suite.hpp"

using namespace brio;

namespace {

constexpr auto af = SimPinFunction::af5;
using Pins = SpiV2Pins<SimPinSel>;

/// What the desks share.
struct Machine {
    using Chip = SimSpiV2Chip;
    using Clock = SimClock<64'000'000>;
    static constexpr Clock clock{};
    static constexpr SimPinSel dc{'D', 0};
    static constexpr SimPull pull_up = SimPull::up;
    static constexpr SimPull pull_down = SimPull::down;
    static constexpr SimPinSpeed speed = SimPinSpeed::very_high;

    static uint32_t cycles() { return static_cast<uint32_t>(SimBus::now()); }
    static void idle() { SimBus::idle(); }
    static bool pending(uint8_t line) { return SimBus::pending(line); }
    static void clear_pending(uint8_t line) { SimBus::clear_pending(line); }
    using Console = SimConsole;

    static constexpr SimPinFunction host_ext_function = SimPinFunction::af6;
    static constexpr SimPinFunction client_ext_function = SimPinFunction::af6;
    static uint32_t i2s_kernel_hz() { return Clock::hz / SimI2sV2::kernel_cycles; }
};

/// Copies that never pause: channel 0, the first between equals, reading a
/// register of the instance no desk uses as fast as the controller moves.
struct Copies {
    using Engine = SimDmaRx<0, uint16_t>;
    static constexpr uint16_t value = 0x1021;
    static inline uint16_t into = 0;
    static inline bool running = false;
    static inline bool exact = false;
    static inline uint32_t blocks = 0;

    static void run(bool on) {
        using Source = SpiV2<SimSpiV2Chip, 3>;
        if (on) {
            Source::bus_clock(true);
            Source::reset();
            (void)Source::crc_polynomial(value);
            SimDma::request(99, [](const void*) { return true; }, nullptr);
            Engine::arm(&Source::regs().CRCPR, 99, SimDmaPriority::low);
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

/// The host on the core's own clock, the client on a bus at half of it, and
/// all that a desk may leave out.
struct SimDesk : Machine {
    static constexpr uint8_t host = 1;
    static constexpr uint8_t client = 2;
    static constexpr Pins host_pins{.sck = {'A', 5, af}, .miso = {'A', 6, af}, .mosi = {'A', 7, af}, .nss = {'A', 4, af}};
    static constexpr Pins client_pins{.sck = {'B', 13, af}, .miso = {'B', 14, af}, .mosi = {'B', 15, af}, .nss = {'B', 12, af}};
    static constexpr SpiV2Clock fastest = SpiV2Clock::div4;
    using HostTx = SimDmaTx<1, uint16_t>;
    using HostRx = SimDmaRx<2, uint16_t>;
    using ClientTx = SimDmaTx<3, uint16_t>;
    using ClientRx = SimDmaRx<4, uint16_t>;
    static constexpr SpiV2Clock dma_fastest = SpiV2Clock::div4;
    static inline SimBench bench{};

    static void idle() {
        Copies::feed();
        SimBus::idle();
    }
    static const uint8_t* refused_memory() {
        alignas(2) static std::array<uint8_t, 8> far{};
        SimSpiV2Chip::unreached = far.data();
        SimSpiV2Chip::unreached_bytes = far.size();
        return far.data();
    }
    /// Any address does here: the engines' next beat is told to fail.
    static const uint8_t* nowhere(bool source) {
        alignas(2) static std::array<uint8_t, 256> somewhere{};
        SimDma::fail(source ? HostTx::channel : HostRx::channel, 0);
        return somewhere.data();
    }
    static void others(bool on) { Copies::run(on); }
    static bool others_right() { return Copies::exact && Copies::blocks != 0u; }
    static constexpr const char* others_share = "the copies are a fifth channel of the one controller here";
};

/// The host on a bus at a quarter of the core's clock, the client on the
/// core's own, at a part's lowest rate, and nothing a desk may leave out.
struct SlowBusDesk : Machine {
    using Clock = SimClock<16'000'000>;   // a slow part's, which no letter's time may count on
    static constexpr Clock clock{};
    static constexpr uint8_t host = 3;
    static constexpr uint8_t client = 1;
    static constexpr Pins host_pins{.sck = {'C', 10, af}, .miso = {'C', 11, af}, .mosi = {'C', 12, af}, .nss = {'C', 9, af}};
    static constexpr Pins client_pins = SimDesk::host_pins;
    static constexpr SpiV2Clock fastest = SpiV2Clock::div2;
    using HostTx = SimDmaTx<5, uint16_t>;
    using HostRx = SimDmaRx<6, uint16_t>;
    using ClientTx = SimDesk::HostTx;   // an instance's requests have one channel each in a program
    using ClientRx = SimDesk::HostRx;
    static constexpr SpiV2Clock dma_fastest = SpiV2Clock::div2;
    static inline SimBench bench{};
};

/// And one with no engines at all.
struct NoDmaDesk : SimDesk {
    using HostTx = SimNoEngine;
    using HostRx = SimNoEngine;
    using ClientTx = SimNoEngine;
    using ClientRx = SimNoEngine;
    static inline SimBench bench{};
};

/// The machine at time zero, a desk's wires on it and its vectors bound.
template <typename Desk>
void power(const SimPace& pace, const SimDmaPace& dma = {.beat = 2}) {
    using Suite = SpiV2Suite<Desk>;
    using I2sSuite = SpiV2I2sSuite<Desk>;
    using C = SimSpiV2Chip;
    C::reset(pace, dma);
    SimPads::join(Desk::host_pins.sck.name(), Desk::client_pins.sck.name());
    SimPads::join(Desk::host_pins.miso.name(), Desk::client_pins.miso.name());
    SimPads::join(Desk::host_pins.mosi.name(), Desk::client_pins.mosi.name());
    SimPads::join(Desk::host_pins.nss.name(), Desk::client_pins.nss.name());
    SimBus::handler(SpiV2<C, Desk::host>::irq, [] {
        if (!I2sSuite::host_isr()) {
            Suite::host_isr();
        }
    });
    SimBus::handler(SpiV2<C, Desk::client>::irq, [] {
        if (!I2sSuite::client_isr()) {
            Suite::client_isr();
        }
    });
    if constexpr (Desk::HostTx::present) {
        for (const uint8_t channel :
             {Desk::HostTx::channel, Desk::HostRx::channel, Desk::ClientTx::channel, Desk::ClientRx::channel}) {
            SimDma::wire(channel, static_cast<uint8_t>(8u + channel));
            SimBus::handler(static_cast<uint8_t>(8u + channel), [] {
                if (!I2sSuite::dma_isr()) {
                    Suite::dma_isr();
                }
            });
        }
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
void no_breach() {
    const auto broken = SimBus::take_breaches();
    INFO("breaches:\n" << joined(broken));
    CHECK(broken.empty());
}
template <typename Desk>
SimScore exact(const SimLetter& l) {
    const SimScore s = Desk::bench.run(l);
    CAPTURE(l.key);
    INFO(s.text);
    CHECK(s.fail == 0u);
    CHECK(s.pass + s.skipped > 0u);
    no_breach();
    return s;
}
template <typename Desk>
const std::vector<SimLetter>& letters() {
    if (Desk::bench.letters().empty()) {
        SpiV2Suite<Desk>::letters();
        SpiV2I2sSuite<Desk>::letters();
    }
    return Desk::bench.letters();
}

template <typename Desk>
void whole_suite(std::span<const Core> on) {
    for (const SimLetter& l : letters<Desk>()) {
        for (const Core& core : on) {
            const std::string name = std::string("[") + l.key + "] " + l.title + ", on a core: " + core.name;
            SUBCASE(name.c_str()) {
                power<Desk>(core.pace);
                (void)exact<Desk>(l);
            }
        }
    }
}

} // namespace

TEST_CASE("the suite of the SPI, version 2, on the model") { whole_suite<SimDesk>(cores); }

TEST_CASE("the same with the host on a bus four times slower than the core") {
    // The first core turns a poll in a cycle: the waits the driver counts in
    // polls are as short there as they can be.
    whole_suite<SlowBusDesk>(std::span(cores).first(2));
}

TEST_CASE("the same on a desk with no engines") { whole_suite<NoDmaDesk>(std::span(cores).subspan(1, 1)); }

/// How many times a letter says that a resistor keeps it from something: the
/// pads' pull-ups where the select is held low, and an I2S standard whose WS
/// rests at the level the resistor refuses, four of five where it is held high.
static unsigned left_out(char key, bool up) {
    switch (key) {
        case 'e':
        case 't': return up ? 0u : 1u;
        case 'p': return 1u;
        case 'u': return up ? 2u : 1u;
        case 'y': return up ? 4u : 1u;
        default: return 0u;
    }
}
TEST_CASE("the whole suite with a resistor on the select's wire") {
    // As a board may have it: the select held up, or down, through a few
    // kilohms. Stronger than any pad's pull, weaker than an output, so no
    // letter may count on a pull there but where the pull is what it judges,
    // and there it says that it cannot.
    for (const bool up : {true, false}) {
        for (const SimLetter& l : letters<SimDesk>()) {
            CAPTURE(up);
            power<SimDesk>(cores[1].pace);
            SimPads::lean(SimDesk::host_pins.nss.name(), up ? SimPull::up : SimPull::down);
            const SimScore s = exact<SimDesk>(l);
            CHECK(s.skipped == left_out(l.key, up));
        }
    }
}

namespace {

/// The I2S letters on SimDesk, each on a fresh machine that `set` prepares and
/// each looked at by `after`; nothing may fail and nothing be left out.
template <typename Set, typename After>
void i2s_letters(Set set, After after) {
    for (const SimLetter& l : letters<SimDesk>()) {
        if (l.title[0] == 'I' && l.title[1] == '2') {
            power<SimDesk>(cores[1].pace);
            set();
            const SimScore s = exact<SimDesk>(l);
            CHECK(s.skipped == 0u);
            after(l.key, s.text);
        }
    }
}
bool says(const std::string& text, const char* what) { return text.find(what) != std::string::npos; }

} // namespace

TEST_CASE("the I2S letters, whichever way the manual's open questions are answered") {
    // 28.4.6 does not say whether a waiting slave starts on the level of WS or
    // on its transition, nor 28.4.8 whether an emptied buffer takes a half-word
    // under a standing OVR, so the letters must not count on either.
    for (const bool on_level : {true, false}) {
        for (const bool lost : {true, false}) {
            for (const uint32_t cycles : {1u, 3u}) {
                CAPTURE(on_level);
                CAPTURE(lost);
                CAPTURE(cycles);
                i2s_letters(
                    [&] {
                        SimI2sV2::starts_on_level = on_level;
                        SimI2sV2::lost_until_cleared = lost;
                        SimI2sV2::kernel_cycles = cycles;
                    },
                    [&](char key, const std::string& text) {
                        if (key == 'r') {
                            CHECK(says(text, "starts at once, on the level, and is out of step") == on_level);
                            CHECK(says(text, "waits for the transition, and is in step") == !on_level);
                            CHECK(says(text, "OVR still up is lost") == lost);
                        }
                    });
            }
        }
    }
}

TEST_CASE("the I2S letters above the errata's row: a host's last bit is counted and not judged") {
    // The host's bus runs at the core's 64 MHz.
    for (const bool late : {false, true}) {
        CAPTURE(late);
        i2s_letters(
            [&] {
                SimSpiV2Chip::i2s_ceiling = 42'000'000;
                SimI2sV2::late_bits = late ? 1 : 0;
            },
            [&](char key, const std::string& text) {
                if (key == 'p' || key == 'r' || key == 'u' || key == 'y') {
                    CHECK(says(text, "above the errata's row"));
                    CHECK(says(text, " 0 have the last bit wrong") == !late);
                }
            });
    }
}

TEST_CASE("...and below the row the same bit fails, above it any other, in each letter whose host's side receives") {
    for (const bool above : {false, true}) {
        for (const SimLetter& l : letters<SimDesk>()) {
            if (l.key == 'p' || l.key == 'r' || l.key == 'u' || l.key == 'y') {
                CAPTURE(above);
                CAPTURE(l.key);
                power<SimDesk>(cores[1].pace);
                SimI2sV2::late_bits = above ? 2 : 1;
                SimSpiV2Chip::i2s_ceiling = above ? 42'000'000 : SimDesk::Clock::hz;
                const SimScore s = SimDesk::bench.run(l);
                CHECK(s.fail != 0u);
                CHECK(says(s.text, "above the errata's row") == above);
                (void)SimBus::take_breaches();
            }
        }
    }
}

TEST_CASE("each letter behind every other, with no reset between") {
    // Twice each in order, then backwards, then forwards again: what a person
    // does at a board's menu.
    power<SimDesk>(cores[1].pace);
    const auto& all = letters<SimDesk>();
    for (const SimLetter& l : all) {
        CHECK(exact<SimDesk>(l).skipped == 0u);
        CHECK(exact<SimDesk>(l).skipped == 0u);
    }
    for (auto l = all.rbegin(); l != all.rend(); ++l) {
        (void)exact<SimDesk>(*l);
    }
    for (const SimLetter& l : all) {
        (void)exact<SimDesk>(l);
    }
}

// =============================================================================
// What only a simulator can stage
// =============================================================================

namespace {

using H = SpiV2<SimSpiV2Chip, SimDesk::host>;
using P = SpiV2<SimSpiV2Chip, SimDesk::client>;
using Host = SpiV2Host<SimSpiV2Chip, SimDesk::host, SimDesk::host_pins>;
using DmaHost = SpiV2Host<SimSpiV2Chip, SimDesk::host, SimDesk::host_pins, SimDesk::HostTx, SimDesk::HostRx>;
using Client = SpiV2Client<SimSpiV2Chip, SimDesk::client, SimDesk::client_pins>;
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
    SimSpiV2Chip::reset(pace, dma);
    SimPads::join({'A', 6}, {'A', 7});
    SimBus::handler(H::irq, [] { ends += DmaHost::error_isr(); });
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
typename Task::Request request(uint16_t len, SpiEngine engine, SpiV2Clock clock = SpiV2Clock::div8,
                               SpiV2DataSize bits = SpiV2DataSize::bits8) {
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
bool crosses(uint16_t len, SpiEngine engine, SpiV2Clock clock = SpiV2Clock::div8, SpiV2DataSize bits = SpiV2DataSize::bits8) {
    ends = 0;
    const SpiStart s = Task::start(request<Task>(len, engine, clock, bits));
    const bool over = engine == SpiEngine::polled ? s.ended && s.status == spi_ok : !s.ended && told();
    const size_t bytes = spi_v2_frame_is_halfword(bits) ? 2u * len : len;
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

} // namespace

TEST_CASE("a DMA channel that fails at any beat: spi_dma_fault once, both channels stopped, the next request exact") {
    // The fault is told long before the frames already in the block are gone
    // when the transmit channel dies: the select waits for them.
    for (const SpiV2Clock clock : {SpiV2Clock::div2, SpiV2Clock::div8, SpiV2Clock::div64}) {
        for (const uint8_t channel : {tx_channel, rx_channel}) {
            for (uint32_t beats = 0; beats < 24u; ++beats) {
                CAPTURE(static_cast<int>(clock));
                CAPTURE(channel);
                CAPTURE(beats);
                loop_back({.access = 4});
                REQUIRE(DmaHost::init(SimDesk::clock));
                SimDma::fail(channel, beats);
                CHECK_FALSE(DmaHost::start(request<DmaHost>(24, SpiEngine::dma, clock)).ended);
                CHECK(told());
                CHECK(DmaHost::status() == spi_dma_fault);
                CHECK(lines_high());
                CHECK((H::regs().CR2 & (SpiV2Regs::Cr2::txeie | SpiV2Regs::Cr2::rxneie | SpiV2Regs::Cr2::errie)) == 0u);
                CHECK_FALSE(SimDma::running(tx_channel));
                CHECK_FALSE(SimDma::running(rx_channel));
                SimBus::advance(4096);
                CHECK(ends == 1u);
                CHECK(lines_high());
                CHECK(crosses<DmaHost>(9, beats % 2u == 0u ? SpiEngine::polled : SpiEngine::dma, clock));
                CHECK(crosses<DmaHost>(9, SpiEngine::dma, clock));
                DmaHost::release();
                no_breach();
            }
        }
    }
}

TEST_CASE("a DMA slower than the wire: the receive channel goes first and no frame is lost") {
    // A frame of 8 bits at PCLK/2 is 16 cycles and wants two beats of 12: the
    // channel that waits must be the transmit one, which only stops the clock.
    loop_back({.access = 4}, {.beat = 12});
    REQUIRE(DmaHost::init(SimDesk::clock));
    CHECK(crosses<DmaHost>(most, SpiEngine::dma, SpiV2Clock::div2));
    CHECK(SimSpiV2Chip::model<1>().counts().lost == 0u);
    DmaHost::release();
    no_breach();
}

TEST_CASE("a request on the engines takes one interrupt, the receive channel's") {
    loop_back({.access = 4});
    REQUIRE(DmaHost::init(SimDesk::clock));
    CHECK(crosses<DmaHost>(16, SpiEngine::dma));
    CHECK(SimBus::entries(8u + rx_channel) == 1u);
    CHECK(SimBus::entries(8u + tx_channel) == 0u);
    CHECK(SimBus::entries(H::irq) == 0u);
    DmaHost::release();
    no_breach();
}

TEST_CASE("one command frame and 65535 of data: a count of 65536 frames is not a count of none") {
    static std::array<uint8_t, 65535> far_out, far_in;
    static constexpr uint8_t command = 0xA5;
    for (size_t i = 0; i < far_out.size(); ++i) {
        far_out[i] = static_cast<uint8_t>(i * 29u + (i >> 8u));
    }
    for (const SpiEngine engine : {SpiEngine::polled, SpiEngine::dma}) {
        CAPTURE(static_cast<int>(engine));
        loop_back({.access = 1});
        REQUIRE(DmaHost::init(SimDesk::clock));
        far_in.fill(0);
        DmaHost::Request r = request<DmaHost>(65535, engine, SpiV2Clock::div2);
        r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(far_out.data()));
        r.rx = lend<Lease::reply>(far_in.data());
        r.cmd = lend<Lease::reply>(&command);
        r.cmd_len = 1;
        const uint64_t from = SimBus::now();
        const SpiStart s = DmaHost::start(r);
        for (unsigned i = 0; i < 4'000'000u && !s.ended && ends == 0u; ++i) {
            SimBus::idle();
        }
        CHECK(s.ended == (engine == SpiEngine::polled));
        CHECK(ends == (engine == SpiEngine::polled ? 0u : 1u));
        CHECK(DmaHost::status() == spi_ok);
        CHECK(far_in == far_out);
        CHECK(SimBus::now() - from >= 65536u * 16u);   // a frame at PCLK/2 is 16 cycles
        CHECK(lines_high());
        DmaHost::release();
        no_breach();
    }
}

TEST_CASE("no verb that drops a block leaves a channel running over the lent buffers") {
    void (*const drops[])() = {[] { DmaHost::release(); }, [] { CHECK(DmaHost::recover()); },
                               [] { CHECK(DmaHost::fail_over(SimDesk::Clock::hz)); }};
    for (auto* const drop : drops) {
        loop_back({.access = 4});
        REQUIRE(DmaHost::init(SimDesk::clock));
        CHECK_FALSE(DmaHost::start(request<DmaHost>(16, SpiEngine::dma)).ended);
        REQUIRE(SimDma::running(tx_channel));
        REQUIRE(SimDma::running(rx_channel));
        drop();
        CHECK_FALSE(SimDma::running(tx_channel));
        CHECK_FALSE(SimDma::running(rx_channel));
        CHECK(ends == 0u);
        CHECK(lines_high());
        if (H::bus_clock()) {
            DmaHost::release();
        }
        no_breach();
    }
}

/// The select's setup refused by the wait: before anything moves, and once the
/// select has fallen.
template <typename Task>
void refuses_a_setup(SpiEngine engine) {
    loop_back({.access = 4});
    REQUIRE(Task::init(SimDesk::clock));
    SimBus::attach(hand);
    REQUIRE(crosses<Task>(3, engine));

    const uint32_t frames = SimSpiV2Chip::model<1>().counts().frames;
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
    CHECK(SimSpiV2Chip::model<1>().counts().frames == frames);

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
    auto r = request<DmaHost>(4, SpiEngine::dma, SpiV2Clock::div8, SpiV2DataSize::bits16);
    r.cmd = r.tx;
    r.cmd_len = 2;
    r.rx = lend<Lease::reply>(in.data() + 1);        // no address for a half-word beat
    CHECK(DmaHost::start(r).status == spi_rejected);
    CHECK(DmaHost::status() == spi_rejected);
    r.len = 0;                                       // a command alone is a block: its own address counts
    r.cmd = lend<Lease::reply>(static_cast<const uint8_t*>(out.data() + 1));
    CHECK(DmaHost::start(r).status == spi_rejected);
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
    SimSpiV2Chip::reset({.access = 4});
    SimPads::join({'A', 5}, {'B', 13});
    SimPads::join({'A', 7}, {'B', 14});
    SimPin<SimDesk::host_pins.sck>::function(SimPinFunction::af5);
    SimPin<SimDesk::host_pins.mosi>::function(SimPinFunction::af5);
    SimPin<SimDesk::client_pins.sck>::function(SimPinFunction::af5);
    SimPin<SimDesk::client_pins.miso>::function(SimPinFunction::af5);
    H::bus_clock(true);
    P::bus_clock(true);
    SpiV2Config host{.clock = SpiV2Clock::div64, .direction = SpiV2Direction::half_duplex_in};
    SpiV2Config client{.role = SpiRole::client, .direction = SpiV2Direction::half_duplex_out};
    const auto came = [](bool (*what)()) {
        for (unsigned i = 0; i < 2000u; ++i) {
            if (what()) {
                return true;
            }
        }
        return false;
    };
    REQUIRE(H::configure(host));
    REQUIRE(P::configure(client));
    P::enable();
    P::data8(0xA5);
    H::enable();   // the clock runs from here until SPE falls (28.3.8)
    for (const uint8_t due : {0xA5, 0x3C, 0x96}) {
        CHECK(came([] { return P::tx_empty(); }));
        P::data8(due == 0xA5 ? 0x3C : due == 0x3C ? 0x96 : 0x0F);
        CHECK(came([] { return H::rx_ready(); }));
        CHECK(H::data8() == due);
    }
    SimBus::advance(2u * 64u);   // into the fourth frame, past its first bit
    CHECK(H::disable());
    CHECK(came([] { return H::rx_ready(); }));
    CHECK(H::data8() == 0x0F);
    SimBus::advance(8u * 64u);
    CHECK(SimSpiV2Chip::model<1>().counts().frames == 4u);
    CHECK(P::disable());

    // Turned round by BIDIOE alone at the host, by a configuration at the client.
    client.direction = SpiV2Direction::half_duplex_in;
    REQUIRE(P::configure(client));
    H::bidirectional_output(true);
    P::enable();
    H::enable();
    for (const uint8_t due : {0xC3, 0x5A}) {
        H::data8(due);
        CHECK(came([] { return P::rx_ready(); }));
        CHECK(P::data8() == due);
    }
    CHECK(H::disable());
    CHECK_FALSE(H::rx_ready());
    P::flush_rx();
    (void)P::disable();
    no_breach();
}

TEST_CASE("a stall's reset moves SCK behind a released select") {
    // A pull-down on the clock's wire and a mode that rests it high: SCK falls
    // when SPE does and rises on the enable after the reset.
    power<SimDesk>({.access = 4}, {.beat = 2});
    SimPads::join({'A', 5}, {'D', 0});
    SimPads::configure({'D', 0}, SimPadMode::input, SimPull::down, false, 0);
    Select::output(true);
    REQUIRE(Host::init(SimDesk::clock));
    Host::prime(SpiMode::mode3, SpiV2Clock::div8);
    REQUIRE(Client::init(SimDesk::clock, {.mode = SpiMode::mode3}));
    Client::enable(0x81);
    H::regs().CR1 = H::regs().CR1 & ~SpiV2Regs::Cr1::spe;
    auto r = request<Host>(3, SpiEngine::polled);
    r.mode = SpiMode::mode3;
    const uint32_t rises = SimPads::rises({'A', 5});
    CHECK(Host::start(r).status == spi_stalled);
    CHECK(SimPads::rises({'A', 5}) == rises + 1u);
    CHECK(SimSpiV2Chip::model<2>().counts().broken == 0u);   // a selected client would have taken a bit
    r.len = 1;
    CHECK(Host::start(r).status == spi_ok);
    CHECK(in[0] == 0x81);
    Client::release();
    Host::release();
    no_breach();
}

TEST_CASE("a verb of CR2 while the vector drops its own enable: the register keeps both, at every instant") {
    using Cr2 = SpiV2Regs::Cr2;
    struct Verb {
        const char* name;
        void (*raise)();
        uint32_t leaves;
    };
    static constexpr Verb verbs[] = {
        {"error_interrupt()", [] { P::error_interrupt(true); }, 0x0020},
        {"dma_requests()", [] { P::dma_requests(true, false); }, 0x0002},
        {"engine_requests()", [] { P::engine_requests(true, false); }, 0x0022},
        {"nss_output()", [] { P::nss_output(true); }, 0x0004},
    };
    // A frame of 8 bits at PCLK/2 is 16 cycles and two accesses of 4 are what
    // the store takes, so forty cover the frame's end wherever it falls.
    for (const Verb& v : verbs) {
        CAPTURE(v.name);
        for (uint32_t k = 0; k < 40u; ++k) {
            CAPTURE(k);
            power<SimDesk>({.access = 4}, {.beat = 2});
            SimBus::handler(P::irq, [] {
                P::rxne_interrupt(false);
                (void)P::data8();
            });
            SimPin<SimDesk::host_pins.sck>::function(SimPinFunction::af5);
            SimPin<SimDesk::client_pins.sck>::function(SimPinFunction::af5);
            H::bus_clock(true);
            P::bus_clock(true);
            REQUIRE(H::configure({.clock = SpiV2Clock::div2}));
            REQUIRE(P::configure({.role = SpiRole::client, .nss = SpiV2Nss::software}));
            P::software_select(true);
            P::enable();
            P::rxne_interrupt(true);
            SimBus::enable(P::irq);
            H::enable();
            H::data8(0x5A);
            SimBus::advance(k);
            v.raise();
            SimBus::advance(200);
            CHECK(SimBus::entries(P::irq) == 1u);
            CHECK((P::regs().CR2 & Cr2::reg.defined()) == v.leaves);
            no_breach();
        }
    }
}

TEST_CASE("a handler longer than a frame beside the polled loop is a gap on the wire, and no frame is lost") {
    // A frame of 8 bits at PCLK/8 is 64 cycles. The handler keeps the core for
    // three of them, every five: with two frames in flight the second would
    // find the first unread.
    static bool knock;
    static constexpr uint8_t line = 40;
    static_assert(line != H::irq && line != P::irq);
    for (const uint16_t len : {uint16_t{1}, uint16_t{2}, uint16_t{33}, most}) {
        for (uint32_t from = 0; from < 64u; from += 3u) {
            CAPTURE(len);
            CAPTURE(from);
            loop_back({.access = 4});
            SimBus::attach(hand);
            knock = false;
            SimBus::wire(line, [](const void*) { return knock; }, nullptr);
            SimBus::handler(line, [] {
                knock = false;
                SimBus::advance(192);
                hand.in_cycles(128, [] { knock = true; });
            });
            SimBus::enable(line);
            REQUIRE(Host::init(SimDesk::clock));
            hand.in_cycles(from, [] { knock = true; });
            CHECK(crosses<Host>(len, SpiEngine::polled));
            CHECK(SimBus::entries(line) != 0u);
            CHECK(SimSpiV2Chip::model<1>().counts().lost == 0u);
            SimBus::disable(line);
            Host::release();
            no_breach();
        }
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
        CHECK_FALSE(DmaHost::start(request<DmaHost>(8, SpiEngine::dma, SpiV2Clock::div2)).ended);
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

TEST_CASE("a clock too fast for the ceiling: prepare() refuses it, a forced change holds every request at PCLK/256") {
    // A ceiling the slowest division just meets: at twice the clock none does.
    constexpr uint32_t hz = SimDesk::Clock::hz;
    constexpr uint32_t pclk = SimSpiV2Chip::pclk_hz_at<SimDesk::host>(hz);
    loop_back({.access = 4});
    REQUIRE(Host::init(SimDesk::clock, pclk / 256u));
    const uint32_t cr1 = H::regs().CR1;
    CHECK(Host::prepare(hz) == ClockReady::ready);
    CHECK(Host::prepare(hz / 2u) == ClockReady::ready);
    CHECK(Host::prepare(2u * hz) == ClockReady::cannot);
    CHECK(H::regs().CR1 == cr1);
    CHECK(Host::reference_hz() == pclk);
    CHECK_FALSE(Host::fail_over(2u * hz));
    CHECK_FALSE(Host::clock_lost());   // no transfer was under way
    CHECK(Host::reference_hz() == 2u * pclk);
    CHECK(Host::ceiling_clock() == SpiV2Clock::div256);
    CHECK(crosses<Host>(3, SpiEngine::polled, SpiV2Clock::div2));
    CHECK(SpiV2Regs::Cr1::br.in(H::regs().CR1) == static_cast<uint32_t>(SpiV2Clock::div256));
    CHECK(Host::fail_over(hz));
    // A host that holds no block has no say: another one has set it its own
    // way, or it is released.
    REQUIRE(DmaHost::init(SimDesk::clock));
    DmaHost::prime(SpiMode::mode3, SpiV2Clock::div8);
    CHECK(Host::prepare(2u * hz) == ClockReady::ready);
    DmaHost::release();
    CHECK(Host::prepare(2u * hz) == ClockReady::ready);
    no_breach();
}

TEST_CASE("a window that opens and closes behind an interrupt: the run that waits for it takes its frame") {
    // The handler holds the core over the whole window, one frame of 2048 bus
    // cycles, while the run polls a pad that reads high before and after.
    static bool knock;
    static constexpr uint8_t line = 40;
    for (const bool answering : {false, true}) {
        power<SimDesk>({.access = 4}, {.beat = 2});
        SimBus::attach(hand);
        knock = false;
        SimBus::wire(line, [](const void*) { return knock; }, nullptr);
        SimBus::handler(line, [] {
            knock = false;
            Select::clear();
            H::data8(0x5A);
            SimBus::advance(3u * 2048u);
            Select::set();
        });
        SimBus::enable(line);
        Select::output(true);
        REQUIRE(Host::init(SimDesk::clock));
        REQUIRE(Client::init(SimDesk::clock));
        Client::enable();
        REQUIRE(H::disable());
        REQUIRE(H::configure({.clock = SpiV2Clock::div256}));
        H::enable();
        hand.in_cycles(2000, [] { knock = true; });
        std::array<uint8_t, 1> got{};
        const std::array<uint8_t, 1> mine{0xA1};
        const auto r = answering ? Client::exchange(std::span<const uint8_t>(mine), std::span<uint8_t>(got), 10'000)
                                 : Client::receive(std::span<uint8_t>(got), 10'000);
        CAPTURE(answering);
        CHECK(r.end == Client::RunEnd::complete);
        CHECK(r.count == 1u);
        CHECK(got[0] == 0x5A);
        SimBus::disable(line);
        Client::release();
        Host::release();
        no_breach();
    }
}

TEST_CASE("exchange() with its window on no pad: in TI mode and under the software select, with an NSS named") {
    for (const SpiFrameFormat f : {SpiFrameFormat::ti, SpiFrameFormat::motorola}) {
        power<SimDesk>({.access = 4}, {.beat = 2});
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
        REQUIRE(H::configure({.clock = SpiV2Clock::div64,
                              .nss = ti ? SpiV2Nss::hardware_output : SpiV2Nss::software,
                              .frame_format = f}));
        H::enable();
        REQUIRE(Client::init(SimDesk::clock, {.nss = ti ? SpiV2Nss::hardware_input : SpiV2Nss::software,
                                              .frame_format = f}));
        Client::enable();
        static std::array<uint8_t, 4> back;
        static uint8_t at;
        back = {};
        at = 0;
        SimBus::handler(H::irq, [] {
            back[at++] = H::data8();
            if (at < back.size()) {
                H::data8(static_cast<uint8_t>(0x11u * (at + 1u)));
            }
        });
        H::rxne_interrupt(true);
        SimBus::enable(H::irq);
        hand.in_cycles(2000, [] { H::data8(0x11); });
        const std::array<uint8_t, 4> mine{0xA1, 0xB2, 0xC3, 0xD4};
        std::array<uint8_t, 4> got{};
        const auto r = Client::exchange(std::span<const uint8_t>(mine), std::span<uint8_t>(got), 10'000);
        CHECK(r.end == Client::RunEnd::complete);
        CHECK(got == std::array<uint8_t, 4>{0x11, 0x22, 0x33, 0x44});
        SimBus::advance(200);
        CHECK(back == mine);
        SimBus::disable(H::irq);
        Client::release();
        CHECK(SimPads::mode(SimDesk::client_pins.nss.name()) == (ti ? SimPadMode::analog : SimPadMode::output));
        (void)H::disable();
        no_breach();
    }
}

TEST_CASE("a mode fault whose select is still low does not clear, and clear_mode_fault() says so") {
    power<SimDesk>({.access = 4}, {.beat = 2});
    Select::function(SimPinFunction::af5);
    SimPads::drive(select_pad, true);
    H::bus_clock(true);
    REQUIRE(H::configure({.nss = SpiV2Nss::hardware_input}));
    H::enable();
    SimPads::drive(select_pad, false);
    SimBus::advance(200);
    CHECK(H::mode_fault());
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
    power<SimDesk>({.access = 4}, {.beat = 2});
    REQUIRE(Host::init(SimDesk::clock, {.sck_speed = SimPinSpeed::very_high, .mosi_speed = SimPinSpeed::low}));
    CHECK(Sck::speed == SimPinSpeed::very_high);
    CHECK(Mosi::speed == SimPinSpeed::low);
    // A MISO nobody drives reads as ones, by the host's own pull.
    CHECK(SimPads::level(SimDesk::host_pins.miso.name()));
    Host::claim_nss_pad(true);
    CHECK(SimPads::mode(select_pad) == SimPadMode::function);
    CHECK(Select::speed == SimPinSpeed::medium);   // an edge a request, whatever SCK asks
    Host::sck_speed(SimPinSpeed::high);
    Host::mosi_speed(SimPinSpeed::medium);
    CHECK(Sck::speed == SimPinSpeed::high);
    CHECK(Select::speed == SimPinSpeed::medium);
    CHECK(Mosi::speed == SimPinSpeed::medium);
    Host::claim_nss_pad(false);
    CHECK(SimPads::mode(select_pad) == SimPadMode::analog);
    REQUIRE(Client::init(SimDesk::clock, {.miso_speed = SimPinSpeed::high}));
    CHECK(ClientMiso::speed == SimPinSpeed::high);
    // The client's own pull keeps a select nobody drives high, and a client
    // whose select is SSI claims no pad for it.
    CHECK(SimPads::level(SimDesk::client_pins.nss.name()));
    Client::release();
    REQUIRE(Client::init(SimDesk::clock, {.nss = SpiV2Nss::software}));
    CHECK(SimPads::mode(SimDesk::client_pins.nss.name()) == SimPadMode::analog);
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

TEST_CASE("a client whose BSY stays high after its transfer (ES0206 2.12.5): no run and no verb waits on it") {
    // The errata's workaround is not to look at the flag, so the client's
    // letters must not tell the difference.
    for (const SimLetter& l : letters<SimDesk>()) {
        if (l.key == 'j' || l.key == 'k' || l.key == 't' || l.key == 'w') {
            power<SimDesk>(cores[1].pace);
            SimSpiV2Chip::model<SimDesk::client>().busy_sticks = true;
            (void)exact<SimDesk>(l);
        }
    }
}
