// The suite of ST's USART, version 2 (test/st/usart_v2_suite.hpp), on the
// block's model (brio/host/sim_usart_v2.hpp): the letters a board runs, on a
// machine of four instances, under cores from one that polls a register in a
// cycle to one that takes two hundred. A letter must pass on all of them, and
// the driver must break no rule of the manual on the way: the model lists
// each one broken (SimBus::breaches()).
//
// After the suite, what no board can stage or no letter can see: noise on the
// wire, a parity flag that never comes, a character that ends at every instant
// of the vector serving the one before it, a DMA channel that fails or is
// starved, a byte written at every instant of the frame before it, vectors late
// by laps of the receive ring, a bus divider that moves, and the instances that
// lack a mode.

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include <algorithm>
#include <array>
#include <span>
#include <string>
#include <type_traits>
#include <vector>

#include "host/sim_usart_v2.hpp"
// Both versions of the block stand in one program: nothing here uses the
// other, whose names must not meet these.
#include "host/sim_usart_v4.hpp"
#include "../st/sim_bench.hpp"
#include "../st/usart_v2_suite.hpp"

using namespace brio;

namespace {

/// The two ends: instance 1, with every feature and a bus at the core's rate,
/// and instance 2, on a bus at half of it.
struct SimDesk {
    using Chip = SimUsart2;
    using Clock = SimClock<SimUsart2::core_hz>;
    static constexpr Clock clock{};
    static constexpr uint8_t near = 1;
    static constexpr uint8_t far = 2;
    static constexpr UsartV2Pins<SimPinSel> near_pins{.tx = {'A', 9, SimPinFunction::af7}, .rx = {'A', 10, SimPinFunction::af7}};
    static constexpr UsartV2Pins<SimPinSel> far_pins{.tx = {'A', 2, SimPinFunction::af7}, .rx = {'A', 3, SimPinFunction::af7}};
    static constexpr SimPinSel near_cts{'A', 11, SimPinFunction::af7};
    static constexpr SimPinSel near_rts{'A', 12, SimPinFunction::af7};
    static constexpr SimPinSel near_ck{'A', 8, SimPinFunction::af7};
    static constexpr SimPinSpeed speed = SimPinSpeed::high;

    using NearTx = SimDmaTx<1>;
    using NearRx = SimDmaRx<2>;
    using FarTx = SimDmaTx<3>;
    using FarRx = SimDmaRx<4>;

    static uint32_t cycles() { return static_cast<uint32_t>(SimBus::now()); }
    /// An access's time and a little more, so that the quickest core's waits do
    /// not cost the PC a look a cycle.
    static void idle() {
        SimBus::idle();
        SimBus::advance(7);
    }

    static void near_rx_fails() { SimDma::fail(NearRx::channel, 0); }

    using Console = SimConsole;
    static inline SimBench bench{};
};
/// The near end an instance with every mode and neither oversampling by 8 nor
/// the one-sample method, the far one with no mode of its own but those two.
struct OlderDesk : SimDesk {
    static constexpr uint8_t near = 4;
    static constexpr uint8_t far = 3;
    static constexpr UsartV2Pins<SimPinSel> near_pins{.tx = {'C', 6, SimPinFunction::af7}, .rx = {'C', 7, SimPinFunction::af7}};
    static constexpr UsartV2Pins<SimPinSel> far_pins{.tx = {'B', 10, SimPinFunction::af7}, .rx = {'B', 11, SimPinFunction::af7}};
    static constexpr SimPinSel near_cts{'C', 9, SimPinFunction::af7};
    static constexpr SimPinSel near_rts{'C', 10, SimPinFunction::af7};
    static constexpr SimPinSel near_ck{'C', 8, SimPinFunction::af7};
    using NearTx = SimDmaTx<5>;
    using NearRx = SimDmaRx<6>;
    using FarTx = SimDmaTx<7>;
    using FarRx = SimDmaRx<8>;
    static void near_rx_fails() { SimDma::fail(NearRx::channel, 0); }
    static inline SimBench bench{};
};
/// The near end a UART: what it has not got is skipped.
struct UartDesk : OlderDesk {
    static constexpr uint8_t near = 3;
    static constexpr uint8_t far = 4;
    static constexpr UsartV2Pins<SimPinSel> near_pins = OlderDesk::far_pins;
    static constexpr UsartV2Pins<SimPinSel> far_pins = OlderDesk::near_pins;
    static constexpr SimPinSel near_cts{};
    static constexpr SimPinSel near_rts{};
    static constexpr SimPinSel near_ck{};
    using NearTx = OlderDesk::FarTx;
    using NearRx = OlderDesk::FarRx;
    using FarTx = OlderDesk::NearTx;
    using FarRx = OlderDesk::NearRx;
    static void near_rx_fails() { SimDma::fail(NearRx::channel, 0); }
    static inline SimBench bench{};
};

/// The interrupt line of a DMA channel.
constexpr uint8_t dma_line(uint8_t channel) { return static_cast<uint8_t>(8u + channel); }

/// The machine at time zero, the desk's wires on it and its vectors bound.
template <typename Desk>
void power_on(const SimPace& pace, const SimDmaPace& dma) {
    using Suite = UsartV2Suite<Desk>;
    SimUsart2::reset(pace, dma);
    SimPads::join(Desk::near_pins.tx.name(), Desk::far_pins.rx.name());
    SimPads::join(Desk::near_pins.rx.name(), Desk::far_pins.tx.name());
    if constexpr (Desk::near_cts.valid()) {
        SimPads::join(Desk::near_cts.name(), Desk::near_rts.name());
    }
    SimBus::handler(SimUsart2::irq<Desk::near>(), &Suite::near_isr);
    SimBus::handler(SimUsart2::irq<Desk::far>(), &Suite::far_isr);
    for (uint8_t channel = 1; channel <= 8u; ++channel) {
        SimDma::wire(channel, dma_line(channel));
        SimBus::handler(dma_line(channel), &Suite::dma_isr);
    }
}

/// What the manual leaves open, or a measurement on one chip closed.
struct Open {
    double told_late = 0.0;
    bool rests_low = false;
    bool as_measured = true;    ///< SimUsartV2::idle_forgotten and breaks_without_lin
    bool tc_as_seen = false;    ///< a TC that rose behind the last read of SR outlives a write of DR
};
struct Core {
    const char* name;
    SimPace pace;
    Open open{};
};
constexpr double latest = SimUsartV2::latest_told;
constexpr Core quick{"a register a cycle", {.access = 1}};
constexpr Core quick_late{"a register a cycle, characters told late", {.access = 1}, {.told_late = latest}};
constexpr Core cortex{"a Cortex-M's pace", {.access = 8, .jitter = 3, .latency = 6, .seed = 11}};
constexpr Core cortex_late{"a Cortex-M's pace, characters told late", {.access = 8, .jitter = 3, .latency = 6, .seed = 1234567},
                           {.told_late = latest}};
constexpr Core slow{"slow", {.access = 24, .jitter = 12, .latency = 40, .seed = 5}, {.told_late = latest, .tc_as_seen = true}};
constexpr Core slower{"slower than the fast rates", {.access = 48, .seed = 9}};
constexpr Core slowest{"slower than most of them", {.access = 150, .jitter = 50, .seed = 3}, {.told_late = latest}};
constexpr Core low{"pads held low while UE is down", {.access = 8, .jitter = 3, .latency = 6, .seed = 77}, {.rests_low = true}};
constexpr Core unmeasured{"as the manual reads, not as one chip was measured",
                          {.access = 8, .jitter = 3, .latency = 6, .seed = 78},
                          {.told_late = latest, .as_measured = false, .tc_as_seen = true}};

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
template <typename Desk>
std::vector<std::string> on_purpose(char key) {
    if (key != 'u') {
        return {};
    }
    const std::string who = Desk::near == 1u ? "USART1" : Desk::near == 4u ? "USART4" : "UART3";
    return {who + ": UE cleared before the last frame was out (25.4.2)", who + ": its clock gate closed with UE set"};
}

template <typename Desk>
const std::vector<SimLetter>& letters_of() {
    if (Desk::bench.letters().empty()) {
        UsartV2Suite<Desk>::letters();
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
    CHECK(broken == on_purpose<Desk>(l.key));
}
template <typename Desk>
void set_up(const Core& core) {
    power_on<Desk>(core.pace, {.beat = 2});
    const auto set = [&core](SimUsartV2& m) {
        m.told_late = core.open.told_late;
        m.rests_low = core.open.rests_low;
        m.idle_forgotten = m.breaks_without_lin = core.open.as_measured;
        m.tc_as_seen = core.open.tc_as_seen;
    };
    set(SimUsart2::model<1>());
    set(SimUsart2::model<2>());
    set(SimUsart2::model<3>());
    set(SimUsart2::model<4>());
}
template <typename Desk>
void run_on(std::span<const Core> cores) {
    for (const SimLetter& l : letters_of<Desk>()) {
        for (const Core& core : cores) {
            const std::string name = std::string("[") + l.key + "] " + l.title + ", on a core: " + core.name;
            SUBCASE(name.c_str()) {
                set_up<Desk>(core);
                judge<Desk>(l);
            }
        }
    }
}

} // namespace

TEST_CASE("the suite of the USART, version 2, on the model") {
    static constexpr Core cores[] = {quick, quick_late, cortex, cortex_late, slow, slower, slowest, low, unmeasured};
    run_on<SimDesk>(cores);
}

TEST_CASE("the same on an instance with neither eight samples a bit nor one, and on a UART") {
    static constexpr Core cores[] = {cortex_late};
    run_on<OlderDesk>(cores);
    run_on<UartDesk>(cores);
}

TEST_CASE("the suite's letters in any order, with no power-on between them") {
    // Forward, back and each twice, on one machine: a letter's verdicts do not
    // rest on what the one before left. `releases`' two breaches come each time.
    const auto& all = letters_of<SimDesk>();
    set_up<SimDesk>(cortex);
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

using Options = SimUsart2::Options;
using Near = UsartV2<SimUsart2, SimDesk::near>;
using Far = UsartV2<SimUsart2, SimDesk::far>;
constexpr SimDesk::Clock clk{};
constexpr uint32_t bit = 1024;
constexpr uint32_t baud = SimDesk::Clock::hz / bit;
constexpr SimPace a_core{.access = 8, .jitter = 3, .latency = 6, .seed = 21};

template <Options opts = Options{}, typename Tx = SimNoEngine, typename Rx = SimNoEngine>
using NearPort = UsartV2Uart<Near, SimDesk::near_pins, 64, 32, Tx, Rx, opts>;
template <Options opts = Options{}>
using FarPort = UsartV2Uart<Far, SimDesk::far_pins, 64, 32, SimNoEngine, SimNoEngine, opts>;
using Engined = NearPort<Options{}, SimDesk::NearTx, SimDesk::NearRx>;

unsigned near_edges = 0;

/// The machine with its wires and one transport on each end's vector.
template <typename A, typename B>
void ports(const SimPace& pace = a_core) {
    power_on<SimDesk>(pace, {.beat = 2});
    SimBus::handler(Near::irq, [] { near_edges += A::isr(); });
    SimBus::handler(Far::irq, [] { (void)B::isr(); });
    if constexpr (A::has_tx_engine || A::has_rx_engine) {
        for (const uint8_t channel : {uint8_t{1}, uint8_t{2}}) {
            SimBus::handler(dma_line(channel), [] { near_edges += A::dma_isr(); });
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
/// Both ends up, what each bring-up put on the wire forgotten.
template <typename A, typename B>
void both_up() {
    REQUIRE(A::init(clk, baud));
    REQUIRE(B::init(clk, baud));
    frames_pass(4);
    uint8_t b = 0;
    while (A::read_byte(b) || B::read_byte(b)) {
    }
    A::clear_errors();
    B::clear_errors();
}
template <typename A, typename B>
void both_down() {
    CHECK(within_frames([] { return A::tx_idle() && B::tx_idle(); }, 80));
    A::release();
    B::release();
}
template <typename T>
bool clean_of_loss() {
    return T::rx_overruns() == 0u && T::frame_errors() == 0u && T::parity_errors() == 0u && T::noise_errors() == 0u &&
           T::dma_faults() == 0u;
}
void no_breach() {
    const auto broken = SimBus::take_breaches();
    INFO("breaches:\n" << joined(broken));
    CHECK(broken.empty());
}

} // namespace

template <typename R>
concept HasOver8 = requires { R::oversampling8(true); };
template <typename R>
concept HasOneBit = requires { R::one_bit_sampling(true); };
template <typename R>
concept HasClock = requires { R::synchronous({}); };
template <typename R>
concept HasCard = requires { R::smartcard({}); };
template <typename R>
concept HasFlow = requires { R::flow_control(true, true); };

TEST_CASE("an instance answers by its row of the table of features") {
    power_on<SimDesk>(a_core, {});
    using Uart3 = UsartV2<SimUsart2, 3>;
    using Older = UsartV2<SimUsart2, 4>;
    static_assert(HasOver8<Near> && HasOneBit<Near> && HasClock<Near> && HasCard<Near> && HasFlow<Near> && Near::is_full);
    static_assert(HasOver8<Uart3> && HasOneBit<Uart3> && !HasClock<Uart3> && !HasCard<Uart3> && !HasFlow<Uart3> && !Uart3::is_full);
    static_assert(!HasOver8<Older> && !HasOneBit<Older> && HasClock<Older> && HasCard<Older> && HasFlow<Older>);
    static_assert(!Uart3::accepts({.stop = UartStop::half}) && !Uart3::accepts({.stop = UartStop::one_and_half}));
    static_assert(Uart3::accepts({.stop = UartStop::two}) && Older::accepts({.stop = UartStop::one_and_half}));
    Uart3::bus_clock(true);
    Uart3::reset();
    Older::bus_clock(true);
    Older::reset();
    CHECK(Uart3::configure({}, 512));
    CHECK_FALSE(Uart3::synchronous_enabled());
    CHECK_FALSE(Uart3::smartcard_enabled());
    CHECK_FALSE(Older::oversampling8());
    CHECK(Older::set_brr(0x0208));
    CHECK(Older::actual_baud(8'000'000) == 8'000'000u / 0x208u);
    no_breach();
}

TEST_CASE("noise: the character is kept, the count tells of it") {
    constexpr Options one{.one_bit = true};
    // The far end is this test's own hand on the wire: 0x55, and in its third
    // bit, a one, a pulse low for one sixteenth of a bit: it covers one of the
    // three samples in the middle of the bit and no more (25.4.3).
    constexpr SimPadName wire = SimDesk::far_pins.tx.name();
    const auto frame = [](bool noisy) {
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
    const auto hears = [&](auto port, uint32_t noises, uint8_t second) {
        using Port = typename decltype(port)::type;
        ports<Port, FarPort<>>();
        SimPads::drive(wire, true);
        REQUIRE(Port::init(clk, baud));
        frames_pass(3);
        uint8_t b = 0;
        const uint32_t skips = Port::rx_skips();   // counted over the program's life
        frame(false);
        CHECK(within_frames([&] { return Port::read_byte(b); }, 3));
        CHECK(b == 0x55u);
        CHECK(Port::noise_errors() == 0u);
        frame(true);
        CHECK(within_frames([&] { return Port::read_byte(b); }, 3));
        CHECK(b == second);
        CHECK(Port::noise_errors() == noises);
        CHECK(Port::rx_skips() == skips);
        CHECK(Port::frame_errors() == 0u);
        Port::release();
        SimPads::let_go(wire);
        no_breach();
    };
    hears(std::type_identity<NearPort<>>{}, 1, 0x55);
    // One sample, the one the pulse covers: the bit is read wrong and nobody
    // is told (25.4.3, ONEBIT).
    hears(std::type_identity<NearPort<one>>{}, 0, 0x55u & ~0x04u);
    hears(std::type_identity<Engined>{}, 1, 0x55);
}

TEST_CASE("a bring-up keeps the wire at rest and its idle frame on it") {
    for (const bool low : {false, true}) {
        using A = NearPort<>;
        using B = FarPort<>;
        ports<A, B>();
        SimUsart2::model<SimDesk::near>().rests_low = low;
        SimUsart2::model<SimDesk::far>().rests_low = low;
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
        CHECK(SimUsart2::model<SimDesk::near>().counts().unseen == 0u);
        CHECK(SimUsart2::model<SimDesk::near>().counts().preambles == 1u);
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
    using B = FarPort<>;
    const auto sweep = [](auto port) {
        using Port = typename decltype(port)::type;
        ports<Port, B>();
        both_up<Port, B>();
        unsigned lost = 0;
        for (uint32_t delay = 0; delay < 11u * bit; delay += 97u) {
            CHECK(B::rx_pending() == 0u);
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
        both_down<Port, B>();
        no_breach();
    };
    sweep(std::type_identity<NearPort<>>{});
    sweep(std::type_identity<Engined>{});
}

TEST_CASE("a character whose parity flag never came is still dropped, and counted") {
    // What ES0298 2.13.2 leaves a receiver: the option looks at the word itself.
    constexpr Options checked{.parity = true};
    using A = NearPort<checked>;
    using B = FarPort<checked>;
    for (const bool unflagged : {false, true}) {
        CAPTURE(unflagged);
        ports<A, B>();
        SimUsart2::model<SimDesk::near>().parity_unflagged = unflagged;
        REQUIRE(A::init(clk, baud, {.parity = UartParity::even}));
        REQUIRE(B::init(clk, baud, {.parity = UartParity::odd}));
        frames_pass(4);
        A::clear_errors();
        for (uint8_t i = 0; i < 5u; ++i) {
            CHECK(B::write_byte(static_cast<uint8_t>(i * 51u)));
        }
        frames_pass(8);
        CHECK(A::parity_errors() == 5u);
        CHECK(A::rx_pending() == 0u);
        // The count stops at its top and does not begin again.
        for (uint32_t sent = 0; sent < 256u;) {
            sent += B::write_byte(0x0F);
            SimBus::idle();
        }
        CHECK(within_frames([] { return B::tx_idle(); }, 40));
        frames_pass(1);
        CHECK(A::parity_errors() == 255u);
        both_down<A, B>();
        no_breach();
    }
}

TEST_CASE("a second character ending at every instant of the vector that takes the first") {
    // Both with a wrong parity. The second ends before the vector's read of SR
    // (an overrun seen with the first), after its read of DR (a character of its
    // own), or between the two: the overrun then stands with nothing in DR to
    // take, asks for the vector by itself, and the word read again is not judged
    // again. Whichever it is, two characters are lost and each is told once.
    constexpr Options checked{.parity = true};
    using A = NearPort<checked>;
    using B = FarPort<checked>;
    ports<A, B>();
    REQUIRE(A::init(clk, baud, {.parity = UartParity::even}));
    REQUIRE(B::init(clk, baud, {.parity = UartParity::odd}));
    frames_pass(4);
    const auto& counts = SimUsart2::model<SimDesk::near>().counts();
    const auto two = [&] {
        A::clear_errors();
        SimUsart2::Interrupts::disable(Near::irq);
        CHECK(B::write_byte(0x5A));
        CHECK(B::write_byte(0xA5));
        // The first one is in DR: the second ends one frame of eleven bits later.
        const uint32_t before = counts.received;
        while (counts.received == before) {
            SimBus::advance(1);
        }
    };
    unsigned alone = 0, together = 0, apart = 0, wrong = 0;
    // The step is under an access of this core (8 cycles): none of its reads
    // is stepped over.
    for (uint32_t ahead = 400; ahead > 0u; ahead -= 4u) {
        two();
        SimBus::advance(11u * bit - ahead);
        const uint32_t empty = counts.empty_reads;
        SimUsart2::Interrupts::enable(Near::irq);
        frames_pass(2);
        const uint32_t overruns = A::hw_overruns(), parities = A::parity_errors();
        wrong += overruns + parities != 2u || overruns > 1u || A::rx_pending() != 0u;
        const bool nothing_to_take = counts.empty_reads != empty;
        alone += nothing_to_take && overruns == 1u;
        together += !nothing_to_take && overruns == 1u;
        apart += overruns == 0u;
    }
    INFO(alone << " alone, " << together << " together, " << apart << " apart");
    CHECK(wrong == 0u);
    CHECK(alone != 0u);
    CHECK(together != 0u);
    CHECK(apart != 0u);
    both_down<A, B>();
    no_breach();
}

TEST_CASE("tx_idle() is never true before the last stop bit is over") {
    // Asked at every look from the write on, against the block's own count of
    // frames gone out: on an engine the flag of the frame before must not answer.
    const auto watch = [](auto port) {
        using Port = typename decltype(port)::type;
        ports<Port, FarPort<>>();
        both_up<Port, FarPort<>>();
        const auto& counts = SimUsart2::model<SimDesk::near>().counts();
        const std::array<uint8_t, 3> run{1, 2, 3};
        for (uint32_t round = 0; round < 6u; ++round) {
            const uint32_t before = counts.sent;
            CHECK(Port::write_bulk(run) == 3u);
            unsigned early = 0;
            CHECK(within_frames([&] {
                const uint32_t sent = counts.sent - before;
                const bool idle = Port::tx_idle();
                early += idle && sent != 3u && counts.sent - before != 3u;
                return idle;
            }, 5));
            CHECK(early == 0u);
        }
        both_down<Port, FarPort<>>();
        no_breach();
    };
    watch(std::type_identity<NearPort<>>{});
    watch(std::type_identity<Engined>{});
    // The channel held off: neither the wait for it nor a gap it leaves inside
    // the block, the wire idle and TC up each time, is the end.
    ports<Engined, FarPort<>>();
    both_up<Engined, FarPort<>>();
    SimDma::hold(SimDesk::NearTx::channel, true);
    CHECK(Near::tx_complete());
    CHECK(Engined::write_bulk(std::array<uint8_t, 5>{1, 2, 3, 4, 5}) == 5u);
    frames_pass(3);
    CHECK(Near::tx_complete());
    CHECK_FALSE(Engined::tx_idle());
    const auto& near = SimUsart2::model<SimDesk::near>().counts();
    const uint32_t before = near.sent;
    SimDma::hold(SimDesk::NearTx::channel, false);
    CHECK(within_frames([&] { return near.sent == before + 1u; }, 4));
    SimDma::hold(SimDesk::NearTx::channel, true);
    frames_pass(4);
    CHECK(Near::tx_complete());
    CHECK_FALSE(Engined::tx_idle());
    SimDma::hold(SimDesk::NearTx::channel, false);
    unsigned early = 0;
    CHECK(within_frames([&] {
        const bool idle = Engined::tx_idle();
        early += idle && near.sent != before + 5u;
        return idle;
    }, 8));
    CHECK(early == 0u);
    both_down<Engined, FarPort<>>();
    no_breach();
}

TEST_CASE("tx_idle() with a byte written at every cycle around the end of the frame before it") {
    // The frame before ends at any point of the write, of the vectors and of the
    // channel's way to DR, and raises its own TC there. Asked three bits into the
    // second frame and at its end: by both transmitters, with the channel serving
    // at once, late, and later than a frame of ten bits, for one byte and for
    // four, under both readings of what a write of DR does to a TC it did not see.
    const auto sweep = [](auto port, uint32_t beat, uint32_t count) {
        using Port = typename decltype(port)::type;
        using B = FarPort<>;
        for (const bool as_seen : {false, true}) {
            CAPTURE(beat);
            CAPTURE(count);
            CAPTURE(as_seen);
            ports<Port, B>();
            SimUsart2::model<SimDesk::near>().tc_as_seen = as_seen;
            both_up<Port, B>();
            SimDma::pace({.beat = beat});
            const auto& counts = SimUsart2::model<SimDesk::near>().counts();
            const std::array<uint8_t, 4> run{0xC5, 0x3C, 0x99, 0x5A};
            unsigned early = 0, never = 0, wrong = 0;
            const uint32_t step = beat > 100u || count > 1u ? 7u : 1u;
            for (uint32_t delay = 10u * bit - 300u; delay < 10u * bit + 200u; delay += step) {
                const uint32_t before = counts.sent;
                CHECK(Port::write_byte(0x3A));
                while (SimPads::level(SimDesk::near_pins.tx.name())) {
                    SimBus::advance(1);
                }
                SimBus::advance(delay);
                CHECK(Port::write_bulk({run.data(), count}) == count);
                SimBus::advance(3u * bit);
                const auto wrong_yes = [&] {
                    const uint32_t sent = counts.sent - before;
                    const bool idle = Port::tx_idle();
                    early += idle && sent != 1u + count && counts.sent - before != 1u + count;
                    return idle;
                };
                (void)wrong_yes();
                never += !within_frames(wrong_yes, (count + 2u) * (1u + beat / (10u * bit)) + 3u);
                frames_pass(1);
                uint8_t b = 0;
                wrong += !(B::read_byte(b) && b == 0x3Au);
                for (uint32_t i = 0; i < count; ++i) {
                    wrong += !(B::read_byte(b) && b == run[i]);
                }
                wrong += B::read_byte(b);
            }
            CHECK(early == 0u);
            CHECK(never == 0u);
            CHECK(wrong == 0u);
            both_down<Port, B>();
            no_breach();
        }
    };
    using TxOnly = NearPort<Options{}, SimDesk::NearTx>;
    for (const uint32_t count : {1u, 4u}) {
        sweep(std::type_identity<NearPort<>>{}, 2, count);
        for (const uint32_t beat : {2u, 60u, 11u * bit}) {
            sweep(std::type_identity<Engined>{}, beat, count);
            sweep(std::type_identity<TxOnly>{}, beat, count);
        }
    }
}

TEST_CASE("tx_idle() behind blocks whose vectors come late") {
    // Longer than the block and its frames, or in the middle of them; and the
    // next bytes queued behind the last one, so that every vector finds one more
    // thing to start.
    using A = Engined;
    using B = FarPort<>;
    ports<A, B>();
    both_up<A, B>();
    const auto& counts = SimUsart2::model<SimDesk::near>().counts();
    const std::array<uint8_t, 6> run{1, 2, 3, 4, 5, 6};
    unsigned early = 0, wrong = 0;
    for (uint32_t held = 0; held < 9u * 10u * bit; held += 701u) {
        const uint32_t before = counts.sent;
        CHECK(A::write_bulk(run) == 6u);
        SimBus::disable(Near::irq);
        SimBus::disable(dma_line(1));
        SimBus::advance(held);
        early += A::tx_idle();
        const bool more = held % 2u != 0u;
        CHECK((!more || A::write_byte(7)));
        SimBus::enable(dma_line(1));
        SimBus::enable(Near::irq);
        const uint32_t all = more ? 7u : 6u;
        CHECK(within_frames([&] {
            const bool idle = A::tx_idle();
            early += idle && counts.sent - before != all;
            return idle;
        }, 12));
        frames_pass(1);
        uint8_t b = 0;
        for (uint8_t i = 1; i <= all; ++i) {
            wrong += !(B::read_byte(b) && b == i);
        }
        wrong += B::read_byte(b);
    }
    CHECK(early == 0u);
    CHECK(wrong == 0u);
    both_down<A, B>();
    no_breach();
}

TEST_CASE("what the transport costs its vectors, in entries") {
    using A = NearPort<>;
    using B = FarPort<>;
    ports<A, B>();
    both_up<A, B>();
    const uint32_t near = SimBus::entries(Near::irq), far = SimBus::entries(Far::irq);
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
    // One entry a byte each way, one that disarms at the end of the run, and
    // one more where the ring ran dry behind a run's first byte.
    CHECK(SimBus::entries(Near::irq) - near <= 256u + 2u);
    CHECK(SimBus::entries(Far::irq) - far == 256u);
    both_down<A, B>();
    no_breach();
    // On the engines, a stream of eight laps of the receive ring with no
    // silence in it: two marks a lap, and two turns of the vector.
    using E = Engined;
    ports<E, B>();
    both_up<E, B>();
    const uint32_t vector = SimBus::entries(Near::irq), marks = SimBus::entries(dma_line(2));
    sent = got = 0;
    uint32_t wrong = 0;
    CHECK(within_frames([&] {
        sent += sent < 512u && B::write_byte(static_cast<uint8_t>(sent * 7u));
        uint8_t b = 0;
        while (E::read_byte(b)) {
            wrong += b != static_cast<uint8_t>(got * 7u);
            ++got;
        }
        return got == 512u;
    }, 600));
    CHECK(wrong == 0u);
    CHECK(SimBus::entries(dma_line(2)) - marks <= 16u);
    CHECK(SimBus::entries(Near::irq) - vector <= 2u + 2u);
    both_down<E, B>();
    no_breach();
    // A run over the end of the transmit ring: two blocks, and one entry for its
    // last byte, which alone tells the edge.
    ports<E, B>();
    both_up<E, B>();
    const std::array<uint8_t, 24> run{};
    uint8_t b = 0;
    const auto idle = [] { return E::tx_idle(); };
    for (uint32_t i = 0; i < E::tx_capacity() + 1u - 12u; ++i) {   // twelve places before the ring's end
        CHECK(E::write_byte(0));
        CHECK(within_frames(idle, 4));
    }
    (void)E::tx_drained();
    const uint32_t blocks = SimBus::entries(dma_line(1)), lasts = SimBus::entries(Near::irq);
    CHECK(E::write_bulk(run) == run.size());
    CHECK(within_frames(idle, 30));
    CHECK(SimBus::entries(dma_line(1)) - blocks == 2u);
    CHECK(SimBus::entries(Near::irq) - lasts == 1u);
    CHECK(E::tx_drained());
    // Two bytes on their way, one that waits for its entry and one behind it:
    // the entry that finds the ring not empty tells nothing.
    for (int i = 0; i < 4; ++i) {
        CHECK(E::write_byte(0));
        SimBus::advance(bit);
    }
    (void)E::tx_drained();
    frames_pass(1);
    CHECK_FALSE(E::tx_drained());
    CHECK(within_frames(idle, 6));
    CHECK(E::tx_drained());
    // Nor does the end of a block, its last byte still to come.
    SimBus::disable(Near::irq);
    CHECK(E::write_bulk({run.data(), 4}) == 4u);
    frames_pass(5);
    CHECK_FALSE(E::tx_drained());
    SimBus::enable(Near::irq);
    CHECK(within_frames(idle, 4));
    CHECK(E::tx_drained());
    // A byte sent in the middle of a burst received is one entry more, and does
    // not turn the receiver's watch: the burst keeps its two.
    frames_pass(3);
    while (E::read_byte(b)) {
    }
    const uint32_t both = SimBus::entries(Near::irq);
    CHECK(B::write_bulk(run) == run.size());
    frames_pass(10);
    CHECK(E::write_byte(0));
    frames_pass(20);
    CHECK(E::rx_pending() == run.size());
    CHECK(SimBus::entries(Near::irq) - both == 3u);
    both_down<E, B>();
    no_breach();
}

TEST_CASE("the edge from the vector: a burst of one, a burst of many, and none twice") {
    using A = Engined;
    using B = FarPort<>;
    for (const bool forgotten : {true, false}) {
        CAPTURE(forgotten);
        ports<A, B>();
        SimUsart2::model<SimDesk::near>().idle_forgotten = forgotten;
        both_up<A, B>();
        uint8_t b = 0;
        // Where the line's idle was seen, the next burst is told at its first
        // frame. That frame's idle is forgotten when it is alone (the model's
        // idle_forgotten), and the burst after it is told at its own idle. The
        // line at rest since the receiver's enable was an idle, and was seen.
        bool idle_seen = true;
        for (const uint32_t n : {1u, 1u, 16u, 1u, 5u}) {
            CAPTURE(n);
            const std::array<uint8_t, 16> run{};
            CHECK_FALSE(A::read_byte(b));
            near_edges = 0;
            CHECK(B::write_bulk({run.data(), n}) == n);
            // Once, and nothing more until the reader comes.
            CHECK(within_frames([] { return near_edges != 0u; }, idle_seen ? 2u : n + 2u));
            idle_seen = !idle_seen || n != 1u || !forgotten;
            CHECK(within_frames([] { return B::tx_idle(); }, n + 2u));
            frames_pass(3);
            CHECK(near_edges == 1u);
            CHECK(A::rx_pending() == n);
            uint32_t got = 0;
            while (A::read_byte(b)) {
                ++got;
            }
            CHECK(got == n);
        }
        // harvest() is the same gate from the main context.
        CHECK_FALSE(A::harvest());
        SimBus::disable(Near::irq);
        CHECK(B::write_byte(9));
        CHECK(within_frames([] { return A::rx_pending() == 1u; }, 3));
        CHECK(A::harvest());
        CHECK_FALSE(A::harvest());
        SimBus::enable(Near::irq);
        frames_pass(3);
        CHECK(near_edges == 1u);
        CHECK(A::read_byte(b));
        CHECK_FALSE(B::harvest());
        // An idle line whose vector is held off, SR read by the program and the
        // next character taken by the channel: the flag is gone when the vector
        // runs, and that character is told all the same.
        const std::array<uint8_t, 3> burst{};
        CHECK(B::write_bulk(burst) == 3u);
        CHECK(within_frames([] { return A::rx_pending() == 3u; }, 5));
        SimBus::disable(Near::irq);
        while (A::read_byte(b)) {
        }
        frames_pass(2);
        CHECK(A::tx_idle());
        CHECK(B::write_byte(9));
        CHECK(within_frames([] { return A::rx_pending() == 1u; }, 3));
        near_edges = 0;
        SimBus::enable(Near::irq);
        frames_pass(3);
        CHECK(near_edges == 1u);
        CHECK(A::read_byte(b));
        both_down<A, B>();
        no_breach();
    }
}

TEST_CASE("a character alone, ending at every instant of the vector that serves the idle line before it, is told") {
    // The engine takes it whatever the vector does. Between the vector's read
    // of SR and its arming of RXNEIE it raises nothing by itself, and behind it
    // comes no other to be told with. The second is a character or a break,
    // zeros with FE, whose count may wait for the character after it and no
    // longer.
    using A = Engined;
    using B = FarPort<>;
    ports<A, B>();
    both_up<A, B>();
    unsigned untold = 0, lost = 0, late = 0, uncounted = 0;
    uint8_t b = 0;
    for (uint32_t i = 0; i < 200u; ++i) {
        const uint32_t ahead = 400u - 4u * (i / 2u);
        const bool broken = i % 2u != 0u;
        A::clear_errors();
        near_edges = 0;
        CHECK(B::write_byte(0x31));
        CHECK(within_frames([] { return near_edges != 0u; }, 4));
        SimUsart2::Interrupts::disable(Near::irq);
        while (A::read_byte(b)) {
        }
        frames_pass(3);                      // its idle line, which the vector has not seen
        near_edges = 0;
        const uint32_t before = SimUsart2::model<SimDesk::near>().counts().received;
        if (broken) {
            Far::send_break();
        } else {
            CHECK(B::write_byte(0x32));
        }
        CHECK(within_frames([&] { return !SimPads::level(SimDesk::near_pins.rx.name()); }, 2));
        SimBus::advance(10u * bit - ahead);
        SimUsart2::Interrupts::enable(Near::irq);
        frames_pass(4);
        untold += near_edges == 0u;
        late += A::frame_errors() != (broken ? 1u : 0u);
        lost += !(A::read_byte(b) && b == (broken ? 0u : 0x32u)) || A::read_byte(b) ||
                SimUsart2::model<SimDesk::near>().counts().received != before + 1u;
        CHECK(B::write_byte(0x33));
        frames_pass(4);
        lost += !A::read_byte(b) || b != 0x33u || A::read_byte(b);
        uncounted += A::frame_errors() != (broken ? 1u : 0u);
    }
    INFO(late << " counted with the character after");
    CHECK(untold == 0u);
    CHECK(uncounted == 0u);
    CHECK(lost == 0u);
    both_down<A, B>();
    no_breach();
}

TEST_CASE("an error is counted however late the channel takes its character") {
    // A break alone, then a good character: the vector's read of SR falls before
    // or after the channel's read of DR, and each order is a way to clear FE.
    using A = Engined;
    using B = FarPort<>;
    unsigned miscounted = 0, lost = 0;
    for (const uint32_t beat : {2u, 8u, 16u, 20u, 24u, 28u, 32u, 40u, 48u, 60u, 80u, 100u, 200u}) {
        ports<A, B>();
        both_up<A, B>();
        SimDma::pace({.beat = beat});
        uint8_t b = 0;
        for (uint32_t i = 0; i < 40u; ++i) {
            frames_pass(3);
            SimBus::advance(i);
            A::clear_errors();
            Far::send_break();
            frames_pass(3);
            CHECK(B::write_byte(0x33));
            frames_pass(4);
            miscounted += A::frame_errors() != 1u;
            lost += !(A::read_byte(b) && b == 0u) || !(A::read_byte(b) && b == 0x33u) || A::read_byte(b);
        }
        both_down<A, B>();
        no_breach();
    }
    CHECK(miscounted == 0u);
    CHECK(lost == 0u);
}

TEST_CASE("a channel that fails is counted, and the port goes on") {
    using A = Engined;
    using B = FarPort<>;
    ports<A, B>();
    both_up<A, B>();
    uint8_t b = 0;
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
    // The ring full behind a block that failed: a byte refused starts the block
    // again, or a writer that tries until it succeeds would try for ever.
    std::array<uint8_t, 31> all{};
    SimDma::fail(SimDesk::NearTx::channel, 3);
    CHECK(A::write_bulk(all) == 31u);
    frames_pass(6);
    CHECK(A::dma_faults() == 2u);
    CHECK(A::tx_room() == 0u);
    CHECK(within_frames([] { return A::write_byte(0x78); }, 40));
    CHECK(within_frames([] { return A::tx_idle(); }, 40));
    frames_pass(3);
    CHECK(B::rx_pending() == 3u + 31u + 1u);
    while (B::read_byte(b)) {
    }
    CHECK(b == 0x78u);
    // The receive channel: started again, the reader told of a hole.
    const uint32_t skips = A::rx_skips();
    near_edges = 0;
    CHECK_FALSE(A::read_byte(b));
    SimDma::fail(SimDesk::NearRx::channel, 2);
    CHECK(B::write_bulk(run) == 6u);
    frames_pass(10);
    CHECK(A::dma_faults() == 3u);
    CHECK(near_edges != 0u);
    CHECK_FALSE(SimDma::running(SimDesk::NearRx::channel));
    while (A::read_byte(b)) {
    }
    CHECK(SimDma::running(SimDesk::NearRx::channel));
    CHECK(A::rx_skips() > skips);
    frames_pass(3);
    CHECK(B::write_byte(0x5B));
    CHECK(within_frames([&] { return A::read_byte(b) && b == 0x5Bu; }, 4));
    // harvest() binds it again too.
    SimDma::fail(SimDesk::NearRx::channel, 1);
    CHECK(B::write_bulk(run) == 6u);
    frames_pass(10);
    CHECK_FALSE(SimDma::running(SimDesk::NearRx::channel));
    (void)A::harvest();
    CHECK(SimDma::running(SimDesk::NearRx::channel));
    A::clear_errors();
    CHECK(A::dma_faults() == 0u);
    both_down<A, B>();
    no_breach();
}

TEST_CASE("a starved receive channel: the vector does not storm, the reader is told, an overrun counts once") {
    using A = Engined;
    using B = FarPort<>;
    ports<A, B>();
    both_up<A, B>();
    uint8_t b = 0;
    CHECK(A::rx_parks() == 0u);
    CHECK_FALSE(A::read_byte(b));
    // One character, the channel held off for a long while: RXNE stands, and
    // nothing but the channel may take it.
    near_edges = 0;
    SimDma::hold(SimDesk::NearRx::channel, true);
    uint32_t entries = SimBus::entries(Near::irq);
    CHECK(B::write_byte(0x41));
    frames_pass(30);
    // The end of the burst if it had not come, the two entries let by to a
    // channel that is only late, and the one that parks.
    CHECK(SimBus::entries(Near::irq) - entries >= 3u);
    CHECK(SimBus::entries(Near::irq) - entries <= 4u);
    CHECK(A::rx_parks() == 1u);
    CHECK(near_edges == 1u);
    // A look brings the wait back and finds the channel still behind: one entry,
    // and the reader is told again.
    for (uint32_t look = 0; look < 5u; ++look) {
        entries = SimBus::entries(Near::irq);
        near_edges = 0;
        CHECK_FALSE(A::read_byte(b));
        frames_pass(1);
        CHECK(SimBus::entries(Near::irq) - entries == 1u);
        CHECK(near_edges == 1u);
    }
    CHECK(A::rx_parks() == 6u);
    // harvest() brings the wait back as a look at the ring does.
    entries = SimBus::entries(Near::irq);
    CHECK_FALSE(A::harvest());
    frames_pass(1);
    CHECK(SimBus::entries(Near::irq) - entries == 1u);
    CHECK(A::rx_parks() == 7u);
    SimDma::hold(SimDesk::NearRx::channel, false);
    frames_pass(2);
    CHECK(A::read_byte(b));
    CHECK(b == 0x41u);
    CHECK(A::hw_overruns() == 0u);
    CHECK(clean_of_loss<A>());
    // More than DR holds: one overrun however many were lost, and the stream
    // after it is whole.
    const uint32_t skips = A::rx_skips();
    SimDma::hold(SimDesk::NearRx::channel, true);
    const std::array<uint8_t, 6> run{1, 2, 3, 4, 5, 6};
    CHECK(B::write_bulk(run) == 6u);
    frames_pass(10);
    SimDma::hold(SimDesk::NearRx::channel, false);
    frames_pass(4);
    (void)A::read_byte(b);
    frames_pass(4);
    CHECK(A::hw_overruns() == 1u);
    CHECK(A::rx_skips() == skips + 1u);
    while (A::read_byte(b)) {
    }
    entries = SimBus::entries(Near::irq);
    frames_pass(40);
    CHECK(SimBus::entries(Near::irq) - entries <= 1u);
    for (uint32_t i = 0; i < 40u; ++i) {
        CHECK(B::write_byte(static_cast<uint8_t>(i)));
        CHECK(within_frames([&] { return A::read_byte(b); }, 4));
        CHECK(b == i);
    }
    // A break in DR and an overrun behind it, a look at each step: one of each,
    // however many entries find both standing.
    A::clear_errors();
    SimDma::hold(SimDesk::NearRx::channel, true);
    Far::send_break();
    frames_pass(3);
    CHECK(B::write_byte(0x20));
    for (uint32_t look = 0; look < 4u; ++look) {
        frames_pass(2);
        (void)A::read_byte(b);
    }
    frames_pass(1);
    SimDma::hold(SimDesk::NearRx::channel, false);
    frames_pass(3);
    CHECK(A::frame_errors() == 1u);
    CHECK(A::hw_overruns() == 1u);
    // Nobody looks: the channel's mark, its proof of moving, brings the wait
    // back, and the errors behind it are counted one by one.
    while (A::read_byte(b)) {
    }
    A::clear_errors();
    const uint32_t parks = A::rx_parks();
    SimDma::hold(SimDesk::NearRx::channel, true);
    CHECK(B::write_byte(0x10));
    frames_pass(4);
    CHECK(A::rx_parks() == parks + 1u);
    SimDma::hold(SimDesk::NearRx::channel, false);
    for (uint32_t i = 0; i < 32u; ++i) {     // half a lap: a mark, wherever it began
        CHECK(within_frames([] { return B::write_byte(0x11); }, 4));
    }
    CHECK(within_frames([] { return B::tx_idle(); }, 40));
    for (uint32_t i = 0; i < 2u; ++i) {
        Far::send_break();
        frames_pass(3);
        CHECK(B::write_byte(0x12));
        frames_pass(3);
    }
    CHECK(A::frame_errors() == 2u);
    CHECK(A::rx_overruns() == 0u);
    while (A::read_byte(b)) {
    }
    both_down<A, B>();
    no_breach();
}

TEST_CASE("an overrun left with nothing to take is cleared, whatever read SR in between") {
    // The channel held off until the overrun, then let go before the vector
    // looks: ORE stands with RXNE down, and RXNEIE enters on ORE alone (25.6.4).
    using A = Engined;
    using B = FarPort<>;
    for (uint32_t hold = 15; hold < 60u; hold += 3u) {
        CAPTURE(hold);
        ports<A, B>();
        both_up<A, B>();
        uint8_t b = 0;
        const uint32_t skips = A::rx_skips();
        SimBus::disable(Near::irq);
        SimDma::hold(SimDesk::NearRx::channel, true);
        const std::array<uint8_t, 4> run{1, 2, 3, 4};
        CHECK(B::write_bulk(run) == 4u);
        SimBus::advance(hold * bit);
        SimDma::hold(SimDesk::NearRx::channel, false);
        SimBus::enable(Near::irq);
        frames_pass(8);
        while (A::read_byte(b)) {
        }
        frames_pass(2);
        const uint32_t entries = SimBus::entries(Near::irq);
        frames_pass(20);
        CHECK(SimBus::entries(Near::irq) - entries <= 1u);
        CHECK(A::hw_overruns() == (hold < 21u ? 0u : 1u));
        CHECK(A::rx_skips() - skips == A::hw_overruns());
        CHECK_FALSE(Near::flag(UsartV2Flag::ore));
        CHECK(B::write_byte(0x3D));
        CHECK(within_frames([&] { return A::read_byte(b); }, 4));
        CHECK(b == 0x3Du);
        both_down<A, B>();
        no_breach();
    }
}

TEST_CASE("a receive ring whose vectors are late by up to three laps tells every gap") {
    // The channel writes on while both vectors are held off, for 0 to 200
    // characters, from six places of the ring's lap of 64; the reader reads on
    // meanwhile, or does not. Each character is its number modulo 256, so one out
    // of its place has a number of its own, and the reader's rule is
    // util/line_reader.hpp's: a gap is where rx_skips() moved.
    using A = Engined;
    using B = FarPort<>;
    ports<A, B>({.access = 8});
    both_up<A, B>();
    uint8_t b = 0;
    uint32_t cases = 0, place = 0;         // the channel's, in the lap
    uint32_t silent = 0, repeated = 0, short_of = 0, gaps = 0, needless = 0;
    uint8_t sent = 0, next = 0;
    uint32_t seen = A::rx_skips();
    const auto read_on = [&] {
        while (A::read_byte(b)) {
            const uint8_t ahead = static_cast<uint8_t>(b - next);
            if (ahead > 200u) {
                ++repeated;
                continue;
            }
            const uint32_t skips = A::rx_skips();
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
        // Every hold-off about the marks, and a scatter of the long ones.
        for (uint32_t held = 0; held <= 200u; held += held % 32u < 3u || held % 32u > 28u ? 1u : 5u) {
            ++cases;
            const bool reading = (held + from) % 2u != 0u;
            send((from + 64u - place) % 64u, true);
            SimBus::advance(12u * bit);
            read_on();
            SimBus::disable(Near::irq);
            SimBus::disable(dma_line(2));
            send(held, reading);
            SimBus::enable(dma_line(2));
            SimBus::enable(Near::irq);
            SimBus::advance(12u * bit);
            const uint32_t before = seen;
            read_on();
            needless += held < 32u && seen != before;
            send(3, true);
            SimBus::advance(12u * bit);
            read_on();
            short_of += next != sent;
        }
    }
    CHECK(cases == 6u * 53u);
    CHECK(gaps != 0u);
    CHECK(silent == 0u);
    CHECK(repeated == 0u);
    CHECK(short_of == 0u);
    CHECK(needless == 0u);                 // half a lap late costs nothing
    CHECK(A::hw_overruns() == 0u);
    both_down<A, B>();
    no_breach();
}

TEST_CASE("a clock's user follows the core, by the bus rate each clock gives") {
    // Instance 2, whose bus stays at 32 MHz or below: 64 MHz of the core and 32
    // are one bus rate, 16 MHz another.
    constexpr uint32_t rate = 31'250;
    using B = FarPort<>;
    ports<NearPort<>, B>();
    REQUIRE(B::init(clk, rate));
    CHECK(Far::brr() == 1024u);
    CHECK(B::write_byte(0x5A));
    CHECK(B::prepare(16'000'000) == ClockReady::busy);
    CHECK(B::prepare(400'000) == ClockReady::cannot);
    CHECK(within_frames([] { return B::tx_idle(); }, 30));
    CHECK(B::prepare(16'000'000) == ClockReady::ready);
    CHECK(Far::brr() == 1024u);
    B::commit(32'000'000);
    CHECK(Far::brr() == 1024u);
    B::commit(16'000'000);
    CHECK(Far::brr() == 512u);
    CHECK(B::fail_over(64'000'000));
    CHECK(Far::brr() == 1024u);
    // 40 MHz of the core are 20 of this bus, too few for a rate that 32 make.
    CHECK(B::set_baud(64'000'000, 2'000'000) == BaudChange::done);
    CHECK(B::prepare(40'000'000) == ClockReady::cannot);
    CHECK(B::set_baud(64'000'000, rate) == BaudChange::done);
    // The dividers moved by another hand: set_baud() goes by those in force.
    SimUsart2::bus_divider<SimDesk::far>(4);
    CHECK(B::set_baud(64'000'000, rate) == BaudChange::done);
    CHECK(Far::brr() == 512u);
    CHECK(B::actual_baud(16'000'000) == rate);
    // Frames at the rate it says, by its own timing on the pad.
    CHECK(SimUsart2::model<SimDesk::far>().bit_cycles() == doctest::Approx(64e6 / rate));
    B::release();
    // And with eight samples a bit.
    constexpr Options eight{.over8 = true};
    using E = FarPort<eight>;
    ports<NearPort<>, E>();
    REQUIRE(E::init(clk, rate));
    CHECK(Far::brr() == 0x0800u);
    CHECK(E::prepare(500'000) == ClockReady::ready);
    CHECK(E::prepare(200'000) == ClockReady::cannot);
    E::commit(16'000'000);
    CHECK(Far::brr() == 0x0400u);
    CHECK(E::set_baud(64'000'000, 2 * rate) == BaudChange::done);
    CHECK(E::actual_baud(32'000'000) == 2u * rate);
    CHECK(E::min_hz_for(1000) == 8000u);
    CHECK(E::can_baud(8'000'000, 1'000'000));
    CHECK_FALSE(NearPort<>::can_baud(8'000'000, 1'000'000));
    E::release();
    no_breach();
}

TEST_CASE("the pads as the options ask for them") {
    using Pull = NearPort<Options{.half_duplex = true}>;
    using Push = NearPort<Options{.half_duplex = true, .tx_speed = SimPinSpeed::high, .single_wire_push_pull = true}>;
    constexpr SimPadName tx = SimDesk::near_pins.tx.name(), rx = SimDesk::near_pins.rx.name();
    const auto pulled = [] {
        SimPads::drive(tx, false);
        SimBus::advance(bit);
        SimPads::let_go(tx);
        frames_pass(4);
    };
    ports<Pull, FarPort<>>();
    REQUIRE(Pull::init(clk, baud));
    CHECK(SimPads::mode(rx) == SimPadMode::analog);    // not claimed on a single wire
    CHECK(SimPin<SimDesk::near_pins.tx>::speed == SimPinSpeed::low);
    frames_pass(3);
    CHECK(SimPads::level(tx));                         // the pull-up's
    // Open drain: another end pulls the wire low under a one and nobody fights.
    CHECK(Pull::write_byte(0xFF));
    SimBus::advance(5u * bit);
    pulled();
    Pull::release();
    CHECK(SimPads::mode(tx) == SimPadMode::analog);
    CHECK_FALSE(SimBus::enabled(Near::irq));
    CHECK_FALSE(SimUsart2::model<SimDesk::near>().bus_clock());
    no_breach();
    ports<Push, FarPort<>>();
    REQUIRE(Push::init(clk, baud));
    CHECK(SimPin<SimDesk::near_pins.tx>::speed == SimPinSpeed::high);
    frames_pass(3);
    CHECK(Push::write_byte(0xFF));
    SimBus::advance(5u * bit);
    pulled();
    CHECK(SimBus::take_breaches().size() == 1u);       // two ends drive one wire
    Push::release();
    no_breach();
    // RTS is handed over once the receiver runs, and taken back before it stops.
    constexpr Options flow{.rts = true, .cts = true, .rts_pin = SimDesk::near_rts, .cts_pin = SimDesk::near_cts};
    using Guarded = NearPort<flow>;
    ports<Guarded, FarPort<>>();
    REQUIRE(Guarded::init(clk, baud));
    CHECK(SimPads::mode(SimDesk::near_rts.name()) == SimPadMode::function);
    CHECK(SimPads::mode(SimDesk::near_cts.name()) == SimPadMode::function);
    Guarded::release();
    CHECK(SimPads::mode(SimDesk::near_rts.name()) == SimPadMode::analog);
    CHECK(SimPads::mode(SimDesk::near_cts.name()) == SimPadMode::analog);
    no_breach();
}
