// The suites of ST's USART, version 4, and of its low-power sibling
// (test/st/usart_v4_suite.hpp, lpuart_v4_suite.hpp), on the blocks' model
// (brio/host/sim_usart_v4.hpp): the letters a board runs, on a
// machine of four USARTs and a low-power UART, under cores from one that
// polls a register in a cycle to one that takes two hundred. A letter must
// pass on all of them, and the driver must break no rule of the manual on
// the way: the model lists each one broken (SimBus::breaches()).
//
// After the suites, what no board can stage or no letter can see: noise on
// the wire, a DMA channel that fails or is starved, a clock source that is
// off, a byte written at every instant of the frame before it, and the
// instances that lack a mode.

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include <algorithm>
#include <array>
#include <span>
#include <string>
#include <type_traits>
#include <vector>

#include "host/sim_usart_v4.hpp"
#include "../st/lpuart_v4_suite.hpp"
#include "../st/sim_bench.hpp"
#include "../st/usart_v4_suite.hpp"

using namespace brio;

namespace {

struct SimDesk {
    using Chip = SimUsart;
    using Clock = SimClock<64'000'000>;
    static constexpr Clock clock{};
    static constexpr uint8_t near = 1;
    static constexpr uint8_t far = 4;
    static constexpr UsartV4Pins<SimPinSel> near_pins{.tx = {'A', 9, SimPinFunction::af7}, .rx = {'A', 10, SimPinFunction::af7}};
    static constexpr UsartV4Pins<SimPinSel> far_pins{.tx = {'C', 6, SimPinFunction::af7}, .rx = {'C', 7, SimPinFunction::af7}};
    static constexpr SimPinSel near_cts{'A', 11, SimPinFunction::af7};
    static constexpr SimPinSel near_rts{'A', 12, SimPinFunction::af7};
    static constexpr SimPinSel near_ck{'A', 8, SimPinFunction::af7};
    static constexpr SimPinSpeed speed = SimPinSpeed::high;
    static constexpr SimUsartClock awake = SimUsartClock::hsi;

    using NearTx = SimDmaTx<1>;
    using NearRx = SimDmaRx<2>;
    using FarTx = SimDmaTx<3>;
    using FarRx = SimDmaRx<4>;

    using LowPower = SimLpuart;
    static constexpr uint8_t low_power = 1;
    static constexpr SimPinSel low_power_wire{'B', 6, SimPinFunction::af6};
    using LowPowerTx = SimDmaTx<5>;
    using LowPowerRx = SimDmaRx<6>;

    static uint32_t cycles() { return static_cast<uint32_t>(SimBus::now()); }
    /// An access's time and a little more, so that the quickest core's waits do
    /// not cost the PC a look a cycle.
    static void idle() {
        SimBus::idle();
        SimBus::advance(7);
    }

    using Console = SimConsole;
    static inline SimBench bench{};

    /// The machine at time zero, the wires on it and the vectors bound.
    static void power(const SimPace& pace, const SimDmaPace& dma);
};

/// The tables as an STM32H5's or, but for the kick, an STM32G4's: no instance
/// states a wake line, and the receive engine's request is not restarted.
struct NoWakeUsart : SimUsart {
    static constexpr bool rx_request_restart = false;
    template <uint8_t n>
    static constexpr UsartV4Features features() {
        UsartV4Features f = SimUsart::features<n>();
        f.exti_line = 0xFF;
        return f;
    }
};
struct NoKickLpuart : SimLpuart {
    static constexpr bool rx_request_restart = false;
};
struct NoWakeDesk : SimDesk {
    using Chip = NoWakeUsart;
    using LowPower = NoKickLpuart;
    static inline SimBench bench{};
    static void power(const SimPace& pace, const SimDmaPace& dma);
};

using Suite = UsartV4Suite<SimDesk>;
using LowPowerSuite = LpuartV4Suite<SimDesk>;

template <typename Desk>
void power_on(const SimPace& pace, const SimDmaPace& dma) {
    using Suite = UsartV4Suite<Desk>;
    using LowPowerSuite = LpuartV4Suite<Desk>;
    constexpr uint8_t near = Desk::near, far = Desk::far, low_power = Desk::low_power;
    SimUsart::reset(pace, dma);
    SimPads::join({'A', 9}, {'C', 7});
    SimPads::join({'A', 10}, {'C', 6});
    SimPads::join({'A', 11}, {'A', 12});
    SimBus::handler(SimUsart::irq<near>(), &Suite::near_isr);
    SimBus::handler(SimUsart::irq<far>(), &Suite::far_isr);
    SimBus::handler(SimLpuart::irq<low_power>(), &LowPowerSuite::isr);
    for (uint8_t channel = 1; channel <= 6u; ++channel) {
        SimDma::wire(channel, static_cast<uint8_t>(8u + channel));
        SimBus::handler(static_cast<uint8_t>(8u + channel), channel <= 4u ? &Suite::dma_isr : &LowPowerSuite::dma_isr);
    }
    SimUsart::model<near>().has = Desk::Chip::template features<near>();
    SimUsart::model<far>().has = Desk::Chip::template features<far>();
}
void SimDesk::power(const SimPace& pace, const SimDmaPace& dma) { power_on<SimDesk>(pace, dma); }
void NoWakeDesk::power(const SimPace& pace, const SimDmaPace& dma) { power_on<NoWakeDesk>(pace, dma); }

/// Every instance of the machine.
template <typename Do>
void each_model(Do does) {
    does(SimUsart::model<1>());
    does(SimUsart::model<2>());
    does(SimUsart::model<3>());
    does(SimUsart::model<4>());
    does(SimLpuart::model());
}

struct Core {
    const char* name;
    SimPace pace;
    SimDmaPace dma;
    double told_late = 0.0;     ///< SimUsartV4's: its two ends are both run
};
constexpr double latest = SimUsartV4::latest_told;
constexpr Core cores[] = {
    {"a register a cycle", {.access = 1}, {.beat = 2}},
    {"a Cortex-M's pace", {.access = 8, .jitter = 3, .latency = 6, .seed = 11}, {.beat = 2}},
    {"the same, another seed", {.access = 8, .jitter = 3, .latency = 6, .seed = 1234567}, {.beat = 2}},
    {"slow", {.access = 24, .jitter = 12, .latency = 40, .seed = 5}, {.beat = 2}, latest},
    {"slower than the fast rates", {.access = 48, .seed = 9}, {.beat = 2}},
    {"slower than most of them", {.access = 200, .jitter = 50, .seed = 3}, {.beat = 2}, latest},
    {"a register a cycle, characters told late", {.access = 1}, {.beat = 2}, latest},
    {"a Cortex-M's pace, characters told late", {.access = 8, .jitter = 3, .latency = 6, .seed = 11}, {.beat = 2}, latest},
};

std::string joined(const std::vector<std::string>& lines) {
    std::string all;
    for (const std::string& l : lines) {
        all += "  " + l + "\n";
    }
    return all;
}

/// The rules a letter breaks because breaking them is what it judges: `u`
/// releases a port under its block, and leaves an instance running behind a
/// closed clock gate. Each once, and nothing else.
std::vector<std::string> on_purpose(char key) {
    if (key != 'u') {
        return {};
    }
    return {"USART1: UE cleared before the last frame was out (33.5.5)", "USART1: its clock gate closed with UE set"};
}

template <typename Desk>
const std::vector<SimLetter>& letters_of() {
    if (Desk::bench.letters().empty()) {
        UsartV4Suite<Desk>::letters();
        LpuartV4Suite<Desk>::letters();
    }
    return Desk::bench.letters();
}
/// One letter on a machine just set to its pace.
template <typename Desk>
void judge(const SimLetter& l) {
    const SimScore s = Desk::bench.run(l);
    INFO(s.text);
    CHECK(s.fail == 0u);
    CHECK(s.pass + s.skipped > 0u);
    const auto broken = SimBus::take_breaches();
    INFO("breaches:\n" << joined(broken));
    CHECK(broken == on_purpose(l.key));
}
template <typename Desk>
void set_up(const Core& core, bool rests_low = false) {
    Desk::power(core.pace, core.dma);
    each_model([&](SimUsartV4& m) {
        m.told_late = core.told_late;
        m.rests_low = rests_low;
    });
}

} // namespace

TEST_CASE("the suite of the USART, version 4, on the model") {
    for (const SimLetter& l : letters_of<SimDesk>()) {
        for (const Core& core : cores) {
            const std::string name = std::string("[") + l.key + "] " + l.title + ", on a core: " + core.name;
            SUBCASE(name.c_str()) {
                set_up<SimDesk>(core);
                judge<SimDesk>(l);
            }
        }
    }
}

TEST_CASE("the same on tables with no wake line and no kick, and on pads held low while UE is down") {
    static_assert(!UsartV4Uart<UsartV4<NoWakeUsart, 1>, SimDesk::near_pins, 64, 32, SimDmaTx<1>, SimDmaRx<2>>::rx_kick);
    for (const SimLetter& l : letters_of<NoWakeDesk>()) {
        const std::string name = std::string("[") + l.key + "] " + l.title + ", no wake line, no kick";
        SUBCASE(name.c_str()) {
            set_up<NoWakeDesk>(cores[7]);
            judge<NoWakeDesk>(l);
        }
    }
    for (const SimLetter& l : letters_of<SimDesk>()) {
        const std::string name = std::string("[") + l.key + "] " + l.title + ", pads held low";
        SUBCASE(name.c_str()) {
            set_up<SimDesk>(cores[1], true);
            judge<SimDesk>(l);
        }
    }
}

TEST_CASE("the suite's letters in any order, with no power-on between them") {
    // Forward, back and each twice, on one machine: a letter's verdicts do not
    // rest on what the one before left. `releases`' two breaches come each time.
    const auto& all = letters_of<SimDesk>();
    set_up<SimDesk>(cores[1]);
    for (size_t i = 0; i < all.size(); ++i) {
        CAPTURE(all[i].key);
        judge<SimDesk>(all[i]);
    }
    for (size_t i = all.size(); i-- != 0u;) {
        CAPTURE(all[i].key);
        judge<SimDesk>(all[i]);
        judge<SimDesk>(all[i]);
    }
}

// =============================================================================
// What only a simulator can stage
// =============================================================================

namespace {

using Options = SimUsart::Options;
using Near = UsartV4<SimUsart, SimDesk::near>;
using Far = UsartV4<SimUsart, SimDesk::far>;
constexpr SimDesk::Clock clk{};
constexpr uint32_t bit = 1024;
constexpr uint32_t baud = SimDesk::Clock::hz / bit;
constexpr SimPace a_core{.access = 8, .jitter = 3, .latency = 6, .seed = 21};

template <Options opts = Options{}, typename Tx = SimNoEngine, typename Rx = SimNoEngine>
using NearPort = UsartV4Uart<Near, SimDesk::near_pins, 64, 32, Tx, Rx, opts>;
template <Options opts = Options{}>
using FarPort = UsartV4Uart<Far, SimDesk::far_pins, 64, 32, SimNoEngine, SimNoEngine, opts>;

unsigned near_edges = 0;

/// The machine with its wires and one transport on each end's vector.
template <typename A, typename B>
void ports(const SimPace& pace = a_core) {
    SimDesk::power(pace, {.beat = 2});
    SimBus::handler(Near::irq(), [] { near_edges += A::isr(); });
    SimBus::handler(Far::irq(), [] { (void)B::isr(); });
    if constexpr (A::has_tx_engine || A::has_rx_engine) {
        for (const uint8_t line : {uint8_t{9}, uint8_t{10}}) {
            SimBus::handler(line, [] { near_edges += A::dma_isr(); });
        }
    }
    near_edges = 0;
}
void frames_pass(uint32_t n) {
    for (const uint64_t end = SimBus::now() + uint64_t{n} * 10u * bit; SimBus::now() < end;) {
        SimBus::idle();
    }
}
template <typename Cond>
bool within_frames(Cond cond, uint32_t n) {
    for (const uint64_t end = SimBus::now() + uint64_t{n} * 10u * bit; SimBus::now() < end;) {
        if (cond()) {
            return true;
        }
        SimBus::idle();
    }
    return cond();
}
void no_breach() {
    const auto broken = SimBus::take_breaches();
    INFO("breaches:\n" << joined(broken));
    CHECK(broken.empty());
}

} // namespace

TEST_CASE("an instance answers by its row of the implementation table") {
    SimDesk::power(a_core, {});
    using Basic = UsartV4<SimUsart, 2>;      // synchronous mode and nothing more
    using Other = UsartV4<SimUsart, 3>;      // everything but it and the smartcard
    Basic::bus_clock(true);
    Basic::reset();
    Other::bus_clock(true);
    Other::reset();
    CHECK(Basic::fifo_depth == 1u);
    CHECK_FALSE(Basic::is_full);
    CHECK_FALSE(Basic::fifo(true));
    CHECK_FALSE(Basic::fifo_thresholds(UartFifoThreshold::half, UartFifoThreshold::half));
    CHECK_FALSE(Basic::prescaler(UsartPrescaler::div2));
    CHECK(Basic::kernel_clock(SimUsartClock::pclk));
    CHECK_FALSE(Basic::kernel_clock(SimUsartClock::hsi));
    CHECK_FALSE(Basic::lin({}));
    CHECK_FALSE(Basic::irda({}));
    CHECK_FALSE(Basic::smartcard({}));
    CHECK_FALSE(Basic::receiver_timeout_enable(true));
    CHECK_FALSE(Basic::receiver_timeout(10));
    CHECK(Basic::configure({}, 512));
    CHECK_FALSE(Basic::auto_baud(AutoBaudMode::start_bit));
    CHECK_FALSE(Basic::wake_from_stop(UsartWakeSource::start_bit));
    CHECK_FALSE(Basic::wake_line(true));
    CHECK(Basic::synchronous({}));
    CHECK(Other::fifo_depth == 8u);
    CHECK(Other::fifo(true));
    CHECK(Other::prescaler(UsartPrescaler::div4));
    CHECK_FALSE(Other::synchronous({}));
    CHECK_FALSE(Other::smartcard({}));
    CHECK(Other::fifo(false));
    CHECK(Other::irda({.prescaler = 1}));
    CHECK(Other::kernel_clock(SimUsartClock::lse));
    CHECK(Other::kernel_clock() == SimUsartClock::lse);
    no_breach();
}

TEST_CASE("an instance with no FIFO carries a stream, by the character") {
    constexpr UsartV4Pins<SimPinSel> pins{.tx = {'A', 2, SimPinFunction::af7}, .rx = {'A', 3, SimPinFunction::af7}};
    using Port = UsartV4Uart<UsartV4<SimUsart, 2>, pins, 64, 32>;
    static_assert(!Port::fifo_mode && Port::tx_tail_frames == 2u);
    SimDesk::power(a_core, {});
    SimPads::join({'A', 2}, {'A', 3});
    SimBus::handler(SimUsart::irq<2>(), [] { (void)Port::isr(); });
    REQUIRE(Port::init(clk, baud));
    uint32_t got = 0, wrong = 0, sent = 0;
    CHECK(within_frames([&] {
        sent += sent < 60u && Port::write_byte(static_cast<uint8_t>(sent * 7u));
        uint8_t b = 0;
        while (Port::read_byte(b)) {
            wrong += b != static_cast<uint8_t>(got * 7u);
            ++got;
        }
        return got == 60u;
    }, 90));
    CHECK(wrong == 0u);
    CHECK(within_frames([] { return Port::tx_idle(); }, 3));
    Port::release();
    no_breach();
}

TEST_CASE("noise: the character is kept, the count tells of it") {
    using Port = NearPort<>;
    ports<Port, FarPort<>>();
    REQUIRE(Port::init(clk, baud));
    // The far end is this test's own hand on the wire: 0x55, and in its third
    // bit, a one, a pulse low for one sixteenth of a bit: it covers one of the
    // three samples in the middle of the bit and no more (33.5.6).
    constexpr SimPadName wire = SimDesk::far_pins.tx.name();
    SimPads::drive(wire, true);
    frames_pass(3);
    const auto frame = [&](bool noisy) {
        for (uint32_t i = 0; i < 10u; ++i) {
            const bool level = i != 0u && (i == 9u || ((0x55u >> (i - 1u)) & 1u) != 0u);
            SimPads::drive(wire, level);
            if (noisy && i == 3u) {
                SimBus::advance(8u * bit / 16u);
                SimPads::drive(wire, !level);
                SimBus::advance(bit / 16u);
                SimPads::drive(wire, level);
                SimBus::advance(7u * bit / 16u);
            } else {
                SimBus::advance(bit);
            }
        }
    };
    uint8_t b = 0;
    const uint32_t skips = Port::rx_skips();   // counted over the program's life
    frame(false);
    CHECK(within_frames([&] { return Port::read_byte(b); }, 3));
    CHECK(b == 0x55u);
    CHECK(Port::noise_errors() == 0u);
    frame(true);
    CHECK(within_frames([&] { return Port::read_byte(b); }, 3));
    CHECK(b == 0x55u);
    CHECK(Port::noise_errors() == 1u);
    CHECK(Port::rx_skips() == skips);
    CHECK(Port::frame_errors() == 0u);
    Port::release();
    SimPads::let_go(wire);
    no_breach();
}

TEST_CASE("a bring-up keeps the wire at rest and its idle frame on it") {
    for (const bool low : {false, true}) {
        using A = NearPort<>;
        using B = FarPort<>;
        ports<A, B>();
        SimUsart::model<SimDesk::near>().rests_low = low;
        SimUsart::model<SimDesk::far>().rests_low = low;
        REQUIRE(B::init(clk, baud));
        frames_pass(3);
        uint8_t b = 0;
        while (B::read_byte(b)) {
        }
        B::clear_errors();
        REQUIRE(A::init(clk, baud));
        CHECK(A::write_byte(0x69));
        frames_pass(6);
        // The idle frame is a frame of ones on the pad: the byte behind it is
        // whole for a receiver that saw the pad low before it.
        CHECK(SimUsart::model<SimDesk::near>().counts().unseen == 0u);
        CHECK(SimUsart::model<SimDesk::near>().counts().preambles == 1u);
        if (!low) {
            CHECK(B::rx_pending() == 1u);
            CHECK(B::frame_errors() == 0u);
        }
        A::release();
        B::release();
        no_breach();
    }
}

TEST_CASE("a byte written at every instant of the frame before it goes out") {
    using A = NearPort<>;
    using P = NearPort<Options{.fifo = false}>;
    using B = FarPort<>;
    const auto sweep = [](auto port) {
        using Port = typename decltype(port)::type;
        unsigned lost = 0;
        for (uint32_t delay = 0; delay < 11u * bit; delay += 97u) {
            uint32_t from = B::rx_pending();
            CHECK(from == 0u);
            (void)Port::write_byte(0x3A);
            SimBus::advance(delay);
            (void)Port::write_byte(0xC5);
            uint8_t first = 0, second = 0;
            const bool came = within_frames([] { return B::rx_pending() == 2u; }, 6) && B::read_byte(first) &&
                              B::read_byte(second) && first == 0x3Au && second == 0xC5u;
            lost += !came;
            lost += !within_frames([] { return Port::tx_idle(); }, 3);
            while (B::read_byte(first)) {
            }
        }
        CHECK(lost == 0u);
        Port::release();
        B::release();
    };
    ports<A, B>();
    REQUIRE(B::init(clk, baud));
    REQUIRE(A::init(clk, baud));
    frames_pass(3);
    sweep(std::type_identity<A>{});
    ports<P, B>();
    REQUIRE(B::init(clk, baud));
    REQUIRE(P::init(clk, baud));
    frames_pass(3);
    sweep(std::type_identity<P>{});
    no_breach();
}

TEST_CASE("what the transport costs its vectors, in entries") {
    using A = NearPort<>;
    using B = FarPort<>;
    ports<A, B>();
    REQUIRE(A::init(clk, baud));
    REQUIRE(B::init(clk, baud));
    frames_pass(3);
    const uint32_t near = SimBus::entries(Near::irq()), far = SimBus::entries(Far::irq());
    uint32_t sent = 0, got = 0;
    CHECK(within_frames([&] {
        const std::array<uint8_t, 16> run{};
        sent += sent < 256u ? A::write_bulk({run.data(), std::min<size_t>(run.size(), 256u - sent)}) : 0u;
        uint8_t b = 0;
        while (B::read_byte(b)) {
            ++got;
        }
        return got == 256u;
    }, 400));
    // Eight bytes an entry out of an empty FIFO, and four an entry at half of
    // it: the ends of the runs and the tail add a few.
    CHECK(SimBus::entries(Near::irq()) - near <= 256u / 8u + 20u);
    CHECK(SimBus::entries(Far::irq()) - far <= 256u / 4u + 4u);
    frames_pass(1);
    A::release();
    B::release();
    no_breach();
}

TEST_CASE("a channel that fails is counted, and the port goes on") {
    using A = NearPort<Options{}, SimDesk::NearTx, SimDesk::NearRx>;
    using B = FarPort<>;
    ports<A, B>();
    REQUIRE(A::init(clk, baud));
    REQUIRE(B::init(clk, baud));
    frames_pass(4);
    uint8_t b = 0;
    while (A::read_byte(b) || B::read_byte(b)) {
    }
    A::clear_errors();
    // The transmit channel: its block stays in the ring, and goes out again
    // from its start with the next write.
    SimDma::fail(SimDesk::NearTx::channel, 3);
    const std::array<uint8_t, 6> run{1, 2, 3, 4, 5, 6};
    CHECK(A::write_bulk(run) == 6u);
    frames_pass(10);
    CHECK(A::dma_faults() == 1u);
    while (B::read_byte(b)) {
    }
    CHECK(A::write_byte(0x77));
    CHECK(within_frames([] { return A::tx_idle(); }, 12));
    frames_pass(3);
    std::array<uint8_t, 8> got{};
    CHECK(B::read_bulk(got) == 7u);
    CHECK(std::equal(run.begin(), run.end(), got.begin()));
    CHECK(got[6] == 0x77u);
    // The receive channel: started again, the reader told of a hole.
    const uint32_t skips = A::rx_skips();
    SimDma::fail(SimDesk::NearRx::channel, 2);
    CHECK(B::write_bulk(run) == 6u);
    frames_pass(10);
    CHECK(A::dma_faults() == 2u);
    CHECK(SimDma::running(SimDesk::NearRx::channel));
    while (A::read_byte(b)) {
    }
    CHECK(A::rx_skips() > skips);
    CHECK(B::write_byte(0x5B));
    CHECK(within_frames([&] { return A::read_byte(b); }, 4));
    CHECK(b == 0x5Bu);
    frames_pass(1);
    A::release();
    B::release();
    no_breach();
}

TEST_CASE("a starved receive channel: the kick frees a request that stuck, and storms never") {
    using A = NearPort<Options{}, SimDesk::NearTx, SimDesk::NearRx>;
    using B = FarPort<>;
    static_assert(SimUsart::rx_request_restart);
    for (const bool wedges : {true, false}) {
        CAPTURE(wedges);
        ports<A, B>();
        SimUsart::model<SimDesk::near>().wedges = wedges;
        REQUIRE(A::init(clk, baud));
        REQUIRE(B::init(clk, baud));
        frames_pass(4);
        uint8_t b = 0;
        while (A::read_byte(b)) {
        }
        A::clear_errors();
        CHECK(A::rx_kicks() == 0u);
        // 33.5.19, step 6: TC is cleared before the channel starts, and stays so
        // until the block is out, however late the channel comes.
        SimDma::pace({.beat = 50u * bit});
        CHECK((Near::status() & UsartFlag::tc) != 0u);
        CHECK(A::write_byte(0x77));
        CHECK((Near::status() & UsartFlag::tc) == 0u);
        CHECK(!A::tx_idle());
        SimDma::pace({.beat = 2});
        CHECK(within_frames([] { return A::tx_idle(); }, 10));
        // Five frames with the channel held off, a burst that ends in silence.
        SimDma::pace({.beat = 50u * bit});
        const std::array<uint8_t, 5> run{11, 12, 13, 14, 15};
        CHECK(B::write_bulk(run) == 5u);
        CHECK(within_frames([] { return near_edges != 0u || A::rx_kicks() != 0u; }, 12));
        SimDma::pace({.beat = 2});
        frames_pass(12);
        std::array<uint8_t, 8> got{};
        CHECK(A::read_bulk(got) == 5u);
        CHECK(std::equal(run.begin(), run.end(), got.begin()));
        CHECK(A::hw_overruns() == 0u);
        // A healthy stream kicks nothing more.
        const uint8_t kicks = A::rx_kicks();
        for (uint32_t i = 0; i < 40u; ++i) {
            CHECK(B::write_byte(static_cast<uint8_t>(i)));
            CHECK(within_frames([&] { return A::read_byte(b); }, 4));
            CHECK(b == i);
        }
        CHECK(A::rx_kicks() == kicks);
        // A request that stuck in the middle of a run, where no idle line comes to
        // tell: the threshold does, before the FIFO is full.
        SimDma::pace({.beat = 30u * bit});
        std::array<uint8_t, 24> longer{};
        for (uint32_t i = 0; i < longer.size(); ++i) {
            longer[i] = static_cast<uint8_t>(100u + i);
        }
        CHECK(B::write_bulk(longer) == longer.size());
        frames_pass(4);
        SimDma::pace({.beat = 2});
        std::array<uint8_t, 24> whole{};
        uint32_t came = 0;
        CHECK(within_frames([&] {
            came += A::read_bulk(std::span{whole}.subspan(came));
            return came == whole.size();
        }, 30));
        CHECK(whole == longer);
        CHECK(A::hw_overruns() == 0u);
        frames_pass(3);
        // Held off for longer than the FIFO lasts: the vector is entered a few
        // times and not for ever, and a look brings the receiver back.
        SimDma::pace({.beat = 400u * bit});
        const uint32_t entries = SimBus::entries(Near::irq());
        for (uint32_t i = 0; i < 25u; ++i) {
            CHECK(within_frames([&] { return B::write_byte(static_cast<uint8_t>(i)); }, 3));
        }
        CHECK(within_frames([] { return B::tx_idle(); }, 30));
        CHECK(SimBus::entries(Near::irq()) - entries <= 8u);
        CHECK(A::rx_parks() >= 1u);
        // Taken down, and up again at a look: the channel is still held off, so the
        // threshold enters twice more and is taken down once more.
        frames_pass(2);   // past the idle line, which brings it back once
        const uint32_t parks = A::rx_parks();
        frames_pass(2);
        CHECK(A::rx_parks() == parks);
        (void)A::read_byte(b);
        frames_pass(1);
        CHECK(A::rx_parks() == parks + 1u);
        SimDma::pace({.beat = 2});
        frames_pass(45);
        while (A::read_byte(b)) {
        }
        frames_pass(2);
        while (A::read_byte(b)) {
        }
        CHECK(A::hw_overruns() >= 1u);
        CHECK(B::write_byte(0x3D));
        CHECK(within_frames([&] { return A::read_byte(b); }, 4));
        CHECK(b == 0x3Du);
        frames_pass(1);
        A::release();
        B::release();
        no_breach();
    }
}

TEST_CASE("a starved receive channel where the table has no kick: it empties the FIFO when it comes back") {
    using N = UsartV4<NoWakeUsart, SimDesk::near>;
    using A = UsartV4Uart<N, SimDesk::near_pins, 64, 32, SimDesk::NearTx, SimDesk::NearRx, NoWakeUsart::Options{}>;
    using B = FarPort<>;
    ports<A, B>();
    REQUIRE(A::init(clk, baud));
    REQUIRE(B::init(clk, baud));
    frames_pass(4);
    uint8_t b = 0;
    while (A::read_byte(b)) {
    }
    A::clear_errors();
    // Six frames with the channel held off: the FIFO's eight cells hold them.
    SimDma::pace({.beat = 100u * bit});
    const std::array<uint8_t, 6> run{21, 22, 23, 24, 25, 26};
    CHECK(B::write_bulk(run) == run.size());
    frames_pass(8);
    SimDma::pace({.beat = 2});
    frames_pass(12);
    std::array<uint8_t, 8> got{};
    CHECK(A::read_bulk(got) == run.size());
    CHECK(std::equal(run.begin(), run.end(), got.begin()));
    CHECK(A::hw_overruns() == 0u);
    // Held off for longer than the FIFO lasts: the loss is counted and the
    // stream goes on after. The vector is entered once a character lost (all but
    // the FIFO's eight and the one behind it) and once an idle line, never more.
    SimDma::pace({.beat = 400u * bit});
    const uint32_t entries = SimBus::entries(Near::irq());
    for (uint32_t i = 0; i < 25u; ++i) {
        CHECK(within_frames([&] { return B::write_byte(static_cast<uint8_t>(i)); }, 3));
    }
    CHECK(within_frames([] { return B::tx_idle(); }, 30));
    CHECK(SimBus::entries(Near::irq()) - entries <= 25u - 9u + 1u);
    SimDma::pace({.beat = 2});
    frames_pass(45);
    while (A::read_byte(b)) {
    }
    CHECK(A::hw_overruns() >= 1u);
    CHECK(B::write_byte(0x3D));
    CHECK(within_frames([&] { return A::read_byte(b); }, 4));
    CHECK(b == 0x3Du);
    CHECK(A::rx_kicks() == 0u);
    CHECK(A::rx_parks() == 0u);
    frames_pass(1);
    A::release();
    B::release();
    no_breach();
}

namespace {

/// Instances 1 and 4 on one interrupt line, as USART3 to USART6 and LPUART1 are
/// on an STM32G0B1.
struct SharedLine : SimUsart {
    static constexpr uint8_t line = 60;
    template <uint8_t n>
    static constexpr uint8_t irq() { return line; }
};
/// The ports the line's vector calls: those that are up.
bool near_up = false, far_up = false;

} // namespace

TEST_CASE("two ports on one interrupt line: neither's bring-up nor release silences the other") {
    using N = UsartV4<SharedLine, SimDesk::near>;
    using F = UsartV4<SharedLine, SimDesk::far>;
    using A = UsartV4Uart<N, SimDesk::near_pins, 64, 32, SimNoEngine, SimNoEngine, Options{}>;
    using B = UsartV4Uart<F, SimDesk::far_pins, 64, 32, SimNoEngine, SimNoEngine, Options{}>;
    using Line = StLine<SharedLine::Chip, SharedLine::line>;
    SimDesk::power(a_core, {.beat = 2});
    const auto level = [](const void* m) { return static_cast<const SimUsartV4*>(m)->raised(); };
    SimBus::wire(SharedLine::line, level, &SimUsart::model<SimDesk::near>());
    SimBus::wire(SharedLine::line, level, &SimUsart::model<SimDesk::far>());
    near_up = far_up = false;
    SimBus::handler(SharedLine::line, [] {
        if (near_up) {
            (void)A::isr();
        }
        if (far_up) {
            (void)B::isr();
        }
    });
    near_up = A::init(clk, baud);
    far_up = B::init(clk, baud);
    REQUIRE(near_up);
    REQUIRE(far_up);
    CHECK(Line::users() == 2u);
    frames_pass(4);
    uint8_t b = 0;
    while (A::read_byte(b) || B::read_byte(b)) {
    }
    const auto carries = [&](uint8_t byte) {
        return A::write_byte(byte) && within_frames([&] { return B::read_byte(b); }, 4) && b == byte;
    };
    CHECK(carries(0x31));
    CHECK(within_frames([] { return A::tx_idle(); }, 2));
    // One brought up again: it holds the line once still.
    CHECK(B::init(clk, baud));
    CHECK(Line::users() == 2u);
    frames_pass(4);
    while (A::read_byte(b) || B::read_byte(b)) {
    }
    CHECK(carries(0x32));
    // One let go with the other's ring full: the ring goes out.
    const std::array<uint8_t, 20> run{1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20};
    CHECK(A::write_bulk(run) == run.size());
    frames_pass(1);
    far_up = false;
    B::release();
    CHECK(SimBus::enabled(SharedLine::line));
    CHECK(Line::users() == 1u);
    CHECK(within_frames([] { return A::tx_idle(); }, 24));
    CHECK(A::tx_room() == A::tx_capacity());
    near_up = false;
    A::release();
    CHECK(Line::users() == 0u);
    CHECK_FALSE(SimBus::enabled(SharedLine::line));
    no_breach();
}

namespace {

/// Bursts of one character to `most` behind a receive channel that takes each
/// `beat` cycles after it asks, so that the line falls idle before the channel
/// has moved them, or with a part of them moved. The consumer reads when an edge
/// tells it to and at no other time.
template <typename A, typename B>
void told_of_every_burst(uint32_t most) {
    for (const uint32_t beat : {2u, 11u * bit, 14u * bit, 20u * bit, 50u * bit, 100u * bit}) {
        for (uint32_t n = 1; n <= most; ++n) {
            CAPTURE(beat);
            CAPTURE(n);
            ports<A, B>();
            REQUIRE(A::init(clk, baud));
            REQUIRE(B::init(clk, baud));
            frames_pass(4);
            uint8_t b = 0;
            while (A::read_byte(b)) {
            }
            A::clear_errors();
            near_edges = 0;
            SimDma::pace({.beat = beat});
            unsigned served = 0;
            uint32_t got = 0, wrong = 0;
            for (uint32_t burst = 0; burst < 2u; ++burst) {
                for (uint32_t i = 0; i < n; ++i) {
                    (void)B::write_byte(static_cast<uint8_t>(0x40u + got + i));
                }
                const uint32_t whole = got + n;
                const bool came = within_frames([&] {
                    if (near_edges != served) {
                        served = near_edges;
                        while (A::read_byte(b)) {
                            wrong += b != static_cast<uint8_t>(0x40u + got);
                            ++got;
                        }
                    }
                    return got == whole;
                }, 80);
                CHECK(came);
                got = whole;
            }
            CHECK(wrong == 0u);
            CHECK(A::hw_overruns() == 0u);
            SimDma::pace({.beat = 2});
            frames_pass(3);
            A::release();
            B::release();
            no_breach();
        }
    }
}

} // namespace

TEST_CASE("a burst the channel moves after the line fell idle is told to its consumer") {
    told_of_every_burst<NearPort<Options{}, SimDesk::NearTx, SimDesk::NearRx>, FarPort<>>(6);
    using N = UsartV4<NoWakeUsart, SimDesk::near>;
    told_of_every_burst<UsartV4Uart<N, SimDesk::near_pins, 64, 32, SimDesk::NearTx, SimDesk::NearRx, NoWakeUsart::Options{}>, FarPort<>>(6);
    told_of_every_burst<NearPort<Options{.fifo = false}, SimDesk::NearTx, SimDesk::NearRx>, FarPort<>>(1);   // RDR alone holds it
}

TEST_CASE("a polled link's receive() keeps the next character's errors its own") {
    // Two characters back to back, each with the wrong parity, and the first read
    // at every instant around the second one's arrival: the one that comes second
    // is given with its PE wherever the first read fell.
    using Irda = UsartV4IrdaLink<SimUsart, SimDesk::near, SimDesk::near_pins>;
    using Light = UsartV4IrdaLink<SimUsart, SimDesk::far, SimDesk::far_pins>;
    constexpr IrdaInversion through{.tx = true};
    constexpr IrdaConfig light{.prescaler = 20};
    unsigned seconds = 0, bare = 0;
    for (uint32_t at = 0; at < 2u * bit; at += 40u) {
        SimDesk::power({.access = 200}, {});
        REQUIRE(Irda::init(clk, baud, light, UartParity::even, through));
        REQUIRE(Light::init(clk, baud, light, UartParity::odd, through));
        frames_pass(2);
        uint32_t flags = 0;
        while (Irda::receive(flags)) {
        }
        CHECK(Light::send(0x15));
        CHECK(Light::send(0x26));
        CHECK(within_frames([] { return Near::flag(UsartFlag::rxne); }, 3));
        // The second arrives a frame behind the first.
        SimBus::advance(9u * bit + at);
        CHECK(Irda::receive(flags) == uint8_t{0x15});
        CHECK((flags & UsartFlag::pe) != 0u);
        frames_pass(2);
        if (const auto second = Irda::receive(flags)) {
            ++seconds;
            bare += (flags & UsartFlag::pe) == 0u;
        }
        Irda::release();
        Light::release();
    }
    CHECK(seconds != 0u);
    CHECK(bare == 0u);
}

TEST_CASE("a card reader's receive() keeps the next character's errors its own") {
    using Reader = UsartV4Smartcard<SimUsart, SimDesk::near, SimDesk::near_pins.tx>;
    unsigned seconds = 0, bare = 0;
    for (uint32_t at = 0; at < 3u * bit; at += 40u) {
        SimDesk::power({.access = 200}, {});
        REQUIRE(Reader::init(clk, baud, {.nack = false}));
        Far::bus_clock(true);
        Far::reset();
        REQUIRE(Far::configure({.bits = UartBits::nine, .parity = UartParity::odd, .stop_bits = 2}, static_cast<uint16_t>(bit)));
        REQUIRE(Far::swap(true));
        SimUsart::Pad<SimDesk::far_pins.rx>::function(SimDesk::far_pins.rx.function, {.pull = SimPull::up, .open_drain = true});
        Far::enable(true);
        frames_pass(3);
        uint32_t flags = 0;
        while (Reader::receive(flags)) {
        }
        Far::write_data(0x15);
        CHECK(within_frames([] { return Far::flag(UsartFlag::txe); }, 2));
        Far::write_data(0x26);
        CHECK(within_frames([] { return Near::flag(UsartFlag::rxne); }, 3));
        // The second arrives a frame of twelve bits behind the first.
        SimBus::advance(10u * bit + at);
        CHECK(Reader::receive(flags) == uint8_t{0x15});
        CHECK((flags & UsartFlag::pe) != 0u);
        frames_pass(3);
        if (const auto second = Reader::receive(flags)) {
            ++seconds;
            bare += (flags & UsartFlag::pe) == 0u;
        }
        Reader::release();
    }
    CHECK(seconds != 0u);
    CHECK(bare == 0u);
}

TEST_CASE("a smartcard's clock output is set up in the manual's order, again over itself too") {
    SimDesk::power(a_core, {});
    Near::bus_clock(true);
    Near::reset();
    for (const uint8_t psc : {uint8_t{5}, uint8_t{9}}) {
        CHECK(Near::configure({.bits = UartBits::nine, .parity = UartParity::even}, 512));
        CHECK(Near::smartcard({.guard_time = 3, .clock_prescaler = psc, .clock_output = true}));
        CHECK((Near::regs().CR2 & UsartV4Regs::Cr2::clken) != 0u);
        CHECK(Near::regs().GTPR == (UsartV4Regs::Gtpr::gt.of(3) | psc));
        Near::enable(true);
        frames_pass(1);
        Near::enable(false);
    }
    no_breach();
}

TEST_CASE("a receive ring whose vectors are late by up to three laps tells every gap") {
    // The channel writes on while both vectors are held off, for 0 to 200
    // characters, from six places of the ring's lap of 64; the reader reads on
    // meanwhile, or does not. Each character is its number modulo 256, so one out
    // of its place has a number of its own, and the reader's rule is
    // util/line_reader.hpp's: a gap is where rx_skips() moved.
    using A = NearPort<Options{}, SimDesk::NearTx, SimDesk::NearRx>;
    using B = FarPort<>;
    ports<A, B>({.access = 8});
    REQUIRE(A::init(clk, baud));
    REQUIRE(B::init(clk, baud));
    frames_pass(4);
    uint8_t b = 0;
    while (A::read_byte(b)) {
    }
    uint32_t cases = 0, place = 0;         // the channel's, in the lap
    uint32_t silent = 0, repeated = 0, short_of = 0, gaps = 0;
    uint8_t sent = 0, next = 0, seen = A::rx_skips();
    const auto read_on = [&] {
        while (A::read_byte(b)) {
            const uint8_t ahead = static_cast<uint8_t>(b - next);
            if (ahead > 200u) {
                ++repeated;
                continue;
            }
            const uint8_t skips = A::rx_skips();
            gaps += ahead != 0u;
            silent += ahead != 0u && skips == seen;
            seen = skips;
            next = static_cast<uint8_t>(b + 1u);
        }
    };
    const auto send = [&](uint32_t n, bool reading) {
        for (uint32_t i = 0; i < n; ++i) {
            while (!B::write_byte(sent)) {
                SimBus::advance(bit);
            }
            ++sent;
            place = (place + 1u) % 64u;
            if (reading) {
                SimBus::advance(9u * bit);
                read_on();
            }
        }
        while (!B::tx_idle()) {
            SimBus::advance(bit);
        }
        SimBus::advance(bit);
    };
    for (const uint32_t from : {0u, 1u, 31u, 32u, 40u, 63u}) {
        for (uint32_t held = 0; held <= 200u; ++held, ++cases) {
            const bool reading = (held + from) % 2u != 0u;
            send((from + 64u - place) % 64u, true);
            SimBus::advance(12u * bit);
            read_on();
            SimBus::disable(Near::irq());
            SimBus::disable(10);
            send(held, reading);
            SimBus::enable(10);
            SimBus::enable(Near::irq());
            SimBus::advance(12u * bit);
            read_on();
            send(3, true);
            SimBus::advance(12u * bit);
            read_on();
            short_of += next != sent;
        }
    }
    CHECK(cases == 1206u);
    CHECK(gaps != 0u);
    CHECK(silent == 0u);
    CHECK(repeated == 0u);
    CHECK(short_of == 0u);
    CHECK(A::hw_overruns() == 0u);
    A::release();
    B::release();
    no_breach();
}

TEST_CASE("a kernel clock that is off is refused with nothing touched, and one that does not follow is left") {
    constexpr UsartV4Pins<SimPinSel> wire{.tx = SimDesk::low_power_wire, .rx = {}};
    using Low = UsartV4Uart<LpuartV4<SimLpuart, 1>, wire, 64, 32, SimNoEngine, SimNoEngine,
                            SimLpuart::Options{.kernel_clock = SimUsartClock::lse, .half_duplex = true}>;
    SimDesk::power(a_core, {});
    SimBus::handler(SimLpuart::irq<1>(), [] { (void)Low::isr(); });
    SimUsartClocks::sources_off = true;
    CHECK_FALSE(Low::init(clk, 9600));
    CHECK_FALSE(SimLpuart::model().bus_clock());
    CHECK(SimLpuart::model().kernel_clock() == static_cast<uint8_t>(SimUsartClock::pclk));
    CHECK(SimPads::mode(SimDesk::low_power_wire.name()) == SimPadMode::analog);
    SimUsartClocks::sources_off = false;
    REQUIRE(Low::init(clk, 9600));
    CHECK(LpuartV4<SimLpuart, 1>::brr() == 874u);      // 256 x 32768 / 9600
    CHECK(Low::kernel_hz<SimDesk::Clock>() == 32'768u);
    CHECK(Low::prepare(16'000'000) == ClockReady::ready);
    Low::commit(16'000'000);
    CHECK(LpuartV4<SimLpuart, 1>::brr() == 874u);
    // A frame on it: ten bits at 9597 baud.
    for (const uint64_t end = SimBus::now() + 64'000'000u / 300u; SimBus::now() < end;) {
        SimBus::idle();
    }
    CHECK(Low::write_byte(0x7E));
    uint8_t b = 0;
    for (const uint64_t end = SimBus::now() + 64'000'000u / 300u; SimBus::now() < end;) {
        SimBus::idle();
    }
    CHECK(Low::read_byte(b));
    CHECK(b == 0x7Eu);
    Low::release();
    no_breach();
}

TEST_CASE("a clock's user follows the core, the frame on its way kept whole") {
    // prepare() and commit() with a clock that does move: the model's bus clock
    // is the core's, so here the divisor alone is looked at.
    using A = NearPort<Options{.prescaler = UsartPrescaler::div2}>;
    ports<A, FarPort<>>();
    REQUIRE(A::init(clk, 9600));
    CHECK(Near::brr() == 3333u);
    CHECK(A::write_byte(0x5A));
    CHECK(A::prepare(32'000'000) == ClockReady::busy);
    CHECK(A::prepare(1'000) == ClockReady::cannot);
    CHECK(within_frames([] { return A::tx_idle(); }, 200));
    CHECK(A::prepare(32'000'000) == ClockReady::ready);
    A::commit(32'000'000);
    CHECK(Near::brr() == 1667u);
    A::release();
    no_breach();
}

TEST_CASE("the pads as the options ask for them") {
    using Pull = NearPort<Options{.half_duplex = true}>;
    using Push = NearPort<Options{.half_duplex = true, .single_wire_push_pull = true}>;
    constexpr SimPadName tx = SimDesk::near_pins.tx.name(), rx = SimDesk::near_pins.rx.name();
    ports<Pull, FarPort<>>();
    REQUIRE(Pull::init(clk, baud));
    CHECK(SimPads::mode(rx) == SimPadMode::analog);    // not claimed on a single wire
    // Open drain: another end pulls the wire low under a one and nobody fights.
    const auto pulled = [] {
        SimPads::drive(tx, false);
        SimBus::advance(bit);
        SimPads::let_go(tx);
        frames_pass(4);
    };
    frames_pass(3);
    CHECK(Pull::write_byte(0xFF));
    SimBus::advance(5u * bit);
    pulled();
    Pull::release();
    CHECK(SimPads::mode(tx) == SimPadMode::analog);
    CHECK_FALSE(SimBus::enabled(Near::irq()));
    CHECK_FALSE(SimUsart::model<SimDesk::near>().bus_clock());
    no_breach();
    ports<Push, FarPort<>>();
    REQUIRE(Push::init(clk, baud));
    frames_pass(3);
    CHECK(Push::write_byte(0xFF));
    SimBus::advance(5u * bit);
    pulled();
    CHECK(SimBus::take_breaches().size() == 1u);       // two ends drive one wire
    Push::release();
    no_breach();
}
