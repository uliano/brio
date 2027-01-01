// The suite of WCH's USART, version 1 (test/wch/usart_v1_suite.hpp), on the
// block's model (brio/host/sim_wch_usart_v1.hpp): the letters a board runs, on
// a machine of three instances, under cores from one that polls a register in a
// cycle to one that takes two hundred. A letter must pass on all of them, and
// the driver must break no rule of the manual on the way: the model lists each
// one broken (SimBus::breaches()).
//
// After the suite, what no board can stage or no letter can see: a character
// that ends at every instant of the vector serving the one before it, a DMA
// channel that fails or is starved, a request held by nobody's answer, a byte
// written at every instant of the frame before it, vectors late by laps of the
// receive ring, the lots a part may be of.

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include <algorithm>
#include <array>
#include <span>
#include <string>
#include <type_traits>
#include <vector>

#include "host/sim_wch_usart_v1.hpp"
#include "util/cycle_count.hpp"
#include "../st/sim_bench.hpp"
#include "../wch/usart_v1_suite.hpp"

using namespace brio;

namespace {

using Dma = SimWchUsart::Dma;
template <uint8_t n>
using TxE = WchDmaTxEngine<Dma, 1, SimWchUsart::channel<n, true>(), uint8_t>;
template <uint8_t n>
using RxE = WchDmaRxEngine<Dma, 1, SimWchUsart::channel<n, false>(), uint8_t>;
/// The interrupt line of a channel of the first controller.
constexpr uint8_t dma_line(uint8_t channel) { return Dma::dma_irq<1>(channel); }

/// A channel sent to an address where a beat ends in a transfer error, under its
/// engine.
template <typename E>
void fail() {
    auto& r = Dma::dma_regs<1>().channel[E::channel - 1u];
    const uint32_t ccr = r.CCR;
    r.CCR = ccr & ~uint32_t{BdmaV1Regs::Ccr::en};
    r.CMAR = SimAddresses::hole;
    r.CNDTR = static_cast<uint32_t>(r.CNDTR);   // a stopped channel is enabled with its count written
    r.CCR = ccr;
}

/// The counter of the boards' desks, the kernel tick's (qingke/ticker.hpp): a
/// timer that starts its period again by itself, one flag that says so, and a
/// count of ticks its interrupt makes. The flag is one bit, so of the periods that
/// pass with interrupts masked all but one are lost: a letter that holds the guard
/// for longer than a tick, and looks at the time meanwhile, fails here as it would
/// on a board. The period is the shortest a board's has, a millisecond at 48 MHz.
struct Tick {
    static constexpr uint32_t period = 48'000;
    static constexpr uint8_t line = 12;       // ahead of every other, as the core's own

    uint32_t read(uint32_t, uint8_t) { return 0; }   // no register of it on the bus
    void write(uint32_t, uint32_t, uint8_t) {}
    uint64_t next() const { return start_ + period; }
    void run() {
        start_ += period;
        flag_ = true;
    }
    static void power_on() {
        it = Tick{};
        SimBus::attach(it);
        SimBus::wire(line, [](const void* self) { return static_cast<const Tick*>(self)->flag_; }, &it);
        SimBus::handler(line, [] {
            it.flag_ = false;
            ++it.ticks_;
        });
        SimBus::enable(line);
    }
    static uint32_t cycles() {
        const auto position = static_cast<uint32_t>(SimBus::now() - it.start_);
        return ticker_compose({.t0 = it.ticks_, .p0 = it.flag_, .position = position, .p1 = it.flag_, .t1 = it.ticks_}, period);
    }

    static Tick it;

private:
    uint64_t start_ = 0;
    bool flag_ = false;
    uint32_t ticks_ = 0;
};
constinit Tick Tick::it{};

/// Instance 1, with every mode and a bus at the core's rate, its RTS on its CTS.
template <uint8_t n>
struct SimPort {
    using Chip = SimWchUsart;
    using Clock = SimClock<SimWchUsart::core_hz>;
    static constexpr Clock clock{};
    using Pull = SimPull;
    static constexpr uint8_t port = n;
    static constexpr uint8_t code = 0;
    static constexpr bool open_drain = true;
    static constexpr bool flow_joined = n != 3u;
    static constexpr bool clock_pad = n == 1u;
    using TxEngine = TxE<n>;
    using RxEngine = RxE<n>;
    static constexpr auto pads = SimWchUsart::column<n>(code);

    static void hand_clock_over() { SimPin<pads.ck>::function(SimPinFunction::af7); }
    /// An open drain with nothing to send drives nothing.
    static void tx_listens() { SimWchUsart::tx_pad<pads.tx>(true); }
    static void rx_fails() { fail<RxEngine>(); }
    /// The rules `f` breaks on purpose leave the list as it was.
    template <typename F>
    static void against_the_rules(F f) {
        const auto before = SimBus::take_breaches();
        f();
        (void)SimBus::take_breaches();
        for (const std::string& b : before) {
            SimBus::breach(b);
        }
    }
    static uint32_t cycles() { return Tick::cycles(); }
    /// An access's time and a little more, so that the quickest core's waits do
    /// not cost the PC a look a cycle.
    static void idle() {
        SimBus::idle();
        SimBus::advance(7);
    }
    using Console = SimConsole;
    static inline SimBench bench{};
};
using FullDesk = SimPort<1>;
/// As a CH32V006's: no clock and no smartcard.
using PlainDesk = SimPort<2>;
/// A UART of a part that may be of a later lot. The driver keeps a die's answer
/// for the whole program, so each die here is a chip of its own.
template <int die>
struct SimDie : SimWchUsart {};
template <int die>
struct UartDesk : SimPort<3> {
    using Chip = SimDie<die>;
    static inline SimBench bench{};
};
/// A part whose pads are no open drain, with every mode, as a CH32X035's.
struct PushPullDesk : FullDesk {
    static constexpr bool open_drain = false;
    static constexpr bool flow_joined = false;
    static constexpr bool clock_pad = false;
    static inline SimBench bench{};
};

/// The machine at time zero, the desk's wires on it and its vectors bound.
template <typename Desk>
void power_on(const SimPace& pace, const SimDmaPace& dma = {.beat = 2}) {
    using Suite = WchUsartV1Suite<Desk>;
    SimWchUsart::reset(pace, dma);
    Tick::power_on();
    SimPads::join(Desk::pads.tx.name(), Desk::pads.rx.name());
    if constexpr (Desk::flow_joined) {
        SimPads::join(Desk::pads.cts.name(), Desk::pads.rts.name());
    }
    SimBus::handler(SimWchUsart::irq<Desk::port>(), &Suite::isr);
    SimBus::handler(dma_line(Desk::TxEngine::channel), &Suite::dma_isr);
    SimBus::handler(dma_line(Desk::RxEngine::channel), &Suite::dma_isr);
}

using Kind = SimWchUsart::Kind;
struct Core {
    const char* name;
    SimPace pace;
    Kind kind{};
};
constexpr double latest = SimWchUsartV1::latest_told;
constexpr SimPace qingke{.access = 8, .jitter = 3, .latency = 6, .seed = 11};
constexpr Core quick{"a register a cycle", {.access = 1}};
constexpr Core quick_late{"a register a cycle, characters told late", {.access = 1},
                          {.repeats_behind_break = true, .whole_stops = true, .told_late = latest}};
constexpr Core paced{"a CH32's pace", qingke};
constexpr Core paced_late{"a CH32's pace, characters told late", {.access = 8, .jitter = 3, .latency = 6, .seed = 1234567},
                          {.repeats_behind_break = true, .whole_stops = true, .told_late = latest}};
constexpr Core slow{"slow", {.access = 24, .jitter = 12, .latency = 40, .seed = 5}, {.tc_as_seen = true, .told_late = latest}};
constexpr Core slower{"slower than the fast rates", {.access = 48, .seed = 9}};
constexpr Core slowest{"slower than most of them", {.access = 150, .jitter = 50, .seed = 3}, {.told_late = latest}};
constexpr Core deaf{"as a CH32V006, which does not hear itself", qingke, {.hears_itself = false}};
constexpr Core x035{"as a CH32X035: deaf to itself, IDLE cleared as it was seen", qingke, {.hears_itself = false, .idle_as_seen = true}};
constexpr Core as_read{"as the manual reads, not as the chips were measured", qingke,
                       {.clears_standing = false, .idle_forgotten = false, .tc_as_seen = true, .lbcl_puts_out = false, .told_late = latest}};
constexpr Core low{"pads held low while UE is down", qingke, {.rests_low = true}};
constexpr Core later{"of a later lot", qingke, {.of_a_later_lot = true, .repeats_behind_break = true, .whole_stops = true}};
constexpr Core as_named{"of a later lot, the check bit held as it is sent", qingke, {.of_a_later_lot = true, .holds_sent_check = true}};
constexpr Core mirrored{"of an early lot, whose CTLR4 mirrors BRR", qingke, {.mirrors = WchUsartV1Regs::Brr::reg.offset}};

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
const std::vector<SimLetter>& letters_of() {
    if (Desk::bench.letters().empty()) {
        WchUsartV1Suite<Desk>::letters();
    }
    return Desk::bench.letters();
}
template <typename Desk>
void judge(const SimLetter& l) {
    const SimScore s = Desk::bench.run(l);
    INFO(s.text);
    CHECK(s.fail == 0u);
    CHECK(s.pass + s.skipped > 0u);
    CHECK(SimBus::masked_most() < Tick::period);   // or a board's tick loses time
    no_breach();
}
template <typename Desk>
void set_up(const Core& core) {
    power_on<Desk>(core.pace);
    SimWchUsart::model<Desk::port>().kind = core.kind;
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

TEST_CASE("the suite of the USART, version 1, on the model") {
    static constexpr Core cores[] = {quick, quick_late, paced, paced_late, slow, slower, slowest, deaf, as_read, low};
    run_on<FullDesk>(cores);
}

TEST_CASE("the same on an instance without the clock and the smartcard, and where the pads are no open drain") {
    static constexpr Core plain[] = {deaf, slow};
    run_on<PlainDesk>(plain);
    static constexpr Core push_pull[] = {x035};
    run_on<PushPullDesk>(push_pull);
}

TEST_CASE("the same on a UART, of each lot") {
    static constexpr Core early[] = {paced}, late[] = {later}, held[] = {as_named}, mirror[] = {mirrored};
    run_on<UartDesk<0>>(early);
    run_on<UartDesk<1>>(late);
    run_on<UartDesk<2>>(held);
    run_on<UartDesk<3>>(mirror);
}

TEST_CASE("the suite's letters in any order, with no power-on between them") {
    // Forward, back and each twice, on one machine: a letter's verdicts do not rest
    // on what the one before left.
    const auto& all = letters_of<FullDesk>();
    set_up<FullDesk>(paced);
    for (size_t i = 0; i < all.size(); ++i) {
        CAPTURE(all[i].key);
        judge<FullDesk>(all[i]);
    }
    for (size_t i = all.size(); i-- != 0u;) {
        CAPTURE(all[i].key);
        judge<FullDesk>(all[i]);
        judge<FullDesk>(all[i]);
    }
}

// =============================================================================
// What only a simulator can stage
// =============================================================================

namespace {

using Options = WchUsartV1Options<SimWchUsart>;
/// Two ends here, crossed: instance 1 is judged, instance 2 talks to it.
using Near = WchUsartV1<SimWchUsart, 1>;
using Far = WchUsartV1<SimWchUsart, 2>;
constexpr FullDesk::Clock clk{};
constexpr uint32_t bit = 1024;
constexpr uint32_t baud = FullDesk::Clock::hz / bit;

template <Options opts = Options{}, typename Tx = SimNoEngine, typename Rx = SimNoEngine, uint8_t code = 0>
using NearPort = WchUsartV1Uart<SimWchUsart, Near, HostPlatform, 64, 32, Tx, Rx, code, opts>;
template <Options opts = Options{}>
using FarPort = WchUsartV1Uart<SimWchUsart, Far, HostPlatform, 64, 32, SimNoEngine, SimNoEngine, 0, opts>;
using Engined = NearPort<Options{}, TxE<1>, RxE<1>>;
constexpr uint8_t tx_line = dma_line(TxE<1>::channel);
constexpr uint8_t rx_line = dma_line(RxE<1>::channel);
constexpr SimPadName near_tx = FullDesk::pads.tx.name(), near_rx = FullDesk::pads.rx.name();
constexpr SimPadName far_tx = PlainDesk::pads.tx.name(), far_rx = PlainDesk::pads.rx.name();

unsigned near_edges = 0;

SimWchUsartV1& near_model() { return SimWchUsart::model<1>(); }

/// The machine with its wires and one transport on each end's vector.
template <typename A, typename B = FarPort<>>
void ports(const Kind& kind = {}, const SimPace& pace = qingke, uint32_t beat = 2) {
    SimWchUsart::reset(pace, {.beat = beat});
    near_model().kind = kind;
    SimPads::join(near_tx, far_rx);
    SimPads::join(near_rx, far_tx);
    SimBus::handler(Near::irq, [] { near_edges += A::isr(); });
    SimBus::handler(Far::irq, [] { (void)B::isr(); });
    for (const uint8_t line : {tx_line, rx_line}) {
        SimBus::handler(line, [] { near_edges += A::dma_isr(); });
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
template <typename T>
uint32_t empty_ring() {
    uint32_t n = 0;
    for (uint8_t b = 0; T::read_byte(b);) {
        ++n;
    }
    return n;
}
/// Both ends up, what each bring-up put on the wire forgotten.
template <typename A, typename B = FarPort<>>
void both_up() {
    REQUIRE(A::init(clk, baud));
    REQUIRE(B::init(clk, baud));
    frames_pass(4);
    (void)empty_ring<A>();
    (void)empty_ring<B>();
    A::clear_errors();
    B::clear_errors();
}
template <typename A, typename B = FarPort<>>
void both_down() {
    CHECK(within_frames([] { return A::tx_idle() && B::tx_idle(); }, 80));
    A::release();
    B::release();
    no_breach();
}
template <typename T>
bool clean_of_loss() {
    return T::rx_overruns() == 0u && T::hw_overruns() == 0u && T::frame_errors() == 0u && T::parity_errors() == 0u &&
           T::noise_errors() == 0u && T::dma_faults() == 0u;
}
/// The bytes `run` off T's ring, and none behind them.
template <typename T>
bool holds(std::span<const uint8_t> run) {
    bool right = true;
    uint8_t b = 0;
    for (const uint8_t v : run) {
        right = T::read_byte(b) && b == v && right;
    }
    return !T::read_byte(b) && right;
}

} // namespace

template <typename R>
concept HasClock = requires { R::synchronous({}); };
template <typename R>
concept HasCard = requires { R::smartcard({}); };
template <typename R>
concept HasFlow = requires { R::flow_control(true, true); };
template <typename R>
concept HasLot = requires { R::ctlr4_present(); };

TEST_CASE("an instance answers by its row of the table of features, and a die by its lot") {
    using Uart = WchUsartV1<SimWchUsart, 3>;
    static_assert(HasClock<Near> && HasCard<Near> && HasFlow<Near> && !HasLot<Near> && Near::is_full);
    static_assert(!HasClock<Far> && !HasCard<Far> && HasFlow<Far> && !HasLot<Far> && !Far::is_full);
    static_assert(!HasClock<Uart> && !HasCard<Uart> && !HasFlow<Uart> && HasLot<Uart> && !Uart::is_full);
    // An enabled port is not asked, and not written; the same one disabled is.
    using Later = WchUsartV1<SimDie<10>, 3>;
    ports<NearPort<>>();
    auto& model = SimWchUsart::model<3>();
    model.kind.of_a_later_lot = true;
    Later::bus_clock(true);
    Later::reset();
    REQUIRE(Later::configure({}, 512));
    Later::enable(true);
    CHECK_FALSE(Later::ctlr4_present());
    CHECK_FALSE(Later::mark_space(WchUsartV1MarkSpace::mark));
    CHECK_FALSE(Later::ctlr4_known());
    Later::enable(false);
    CHECK(Later::ctlr4_present());
    CHECK(Later::ctlr4_known());
    CHECK(Later::regs().CTLR4 == 0u);
    // A word that cannot be CTLR4's is another register's: nothing is written
    // and nothing reset, so a TC taken down stays down.
    using Mirror = WchUsartV1<SimDie<11>, 3>;
    model.kind = {.mirrors = WchUsartV1Regs::Brr::reg.offset};
    Mirror::reset();
    REQUIRE(Mirror::configure({}, 512));
    Mirror::clear_flags(WchUsartV1Flag::tc);
    REQUIRE_FALSE(Mirror::tx_complete());
    CHECK_FALSE(Mirror::ctlr4_present());
    CHECK_FALSE(Mirror::tx_complete());
    // One that reads as an empty CTLR4 is found by the write, and the block has
    // the program's own words again.
    using Hidden = WchUsartV1<SimDie<12>, 3>;
    model.kind = {.mirrors = WchUsartV1Regs::Gpr::reg.offset};
    Hidden::reset();
    REQUIRE(Hidden::configure({.stop = WchUsartV1Stop::two}, 512));
    REQUIRE(Hidden::regs().GPR == 0u);
    CHECK_FALSE(Hidden::ctlr4_present());
    CHECK(Hidden::regs().GPR == 0u);
    CHECK(Hidden::brr() == 512u);
    CHECK(WchUsartV1Regs::Ctlr2::stop.in(Hidden::regs().CTLR2) == 2u);
    no_breach();
}

TEST_CASE("a column is refused where the debug port has it, and taken by its code") {
    using Second = NearPort<Options{}, SimNoEngine, SimNoEngine, 1>;
    ports<Second>();
    SimWchUsart::debug_port = true;
    CHECK_FALSE(Second::init(clk, baud));
    CHECK_FALSE(Near::bus_clock());
    CHECK(SimPads::mode({'B', 6}) == SimPadMode::analog);
    SimWchUsart::debug_port = false;
    SimPads::join({'B', 6}, {'B', 7});
    REQUIRE(Second::init(clk, baud));
    frames_pass(3);
    CHECK(Second::write_byte(0x5C));
    CHECK(within_frames([] { return Second::rx_pending() == 1u; }, 3));
    CHECK(holds<Second>(std::array<uint8_t, 1>{0x5C}));
    Second::release();
    no_breach();
}

TEST_CASE("a bring-up and a release keep the wire at rest, and the idle frame is on it") {
    for (const bool low : {false, true}) {
        using A = NearPort<>;
        ports<A>({.rests_low = low});
        REQUIRE(FarPort<>::init(clk, baud));
        frames_pass(3);
        (void)empty_ring<FarPort<>>();
        FarPort<>::clear_errors();
        REQUIRE(A::init(clk, baud));
        CHECK(A::write_byte(0x69));
        frames_pass(6);
        CHECK(near_model().counts().unseen == 0u);
        CHECK(near_model().counts().preambles == 1u);
        if (!low) {
            CHECK(holds<FarPort<>>(std::array<uint8_t, 1>{0x69}));
            CHECK(FarPort<>::frame_errors() == 0u);
        }
        // Closed, the port lets go of the wire at the level it rests at.
        CHECK(within_frames([] { return A::tx_idle(); }, 4));
        const uint32_t falls = SimPads::falls(near_tx);
        A::release();
        frames_pass(2);
        CHECK(SimPads::falls(near_tx) == falls);
        CHECK(SimPads::level(near_tx));
        FarPort<>::release();
        no_breach();
    }
}

TEST_CASE("a byte written at every instant of the frame before it goes out") {
    using B = FarPort<>;
    const auto sweep = [](auto port) {
        using Port = decltype(port);
        ports<Port>();
        both_up<Port>();
        unsigned lost = 0;
        for (uint32_t delay = 0; delay < 11u * bit; delay += 97u) {
            CHECK(B::rx_pending() == 0u);
            (void)Port::write_byte(0x3A);
            SimBus::advance(delay);
            (void)Port::write_byte(0xC5);
            lost += !within_frames([] { return B::rx_pending() == 2u; }, 6);
            lost += !within_frames([] { return Port::tx_idle(); }, 3);
            lost += !holds<B>(std::array<uint8_t, 2>{0x3A, 0xC5});
        }
        CHECK(lost == 0u);
        both_down<Port>();
    };
    sweep(NearPort<>{});
    sweep(Engined{});
}

TEST_CASE("a second character ending at every instant of the vector that takes the first") {
    // The second ends before the vector's read of STATR (an overrun seen with the
    // first, which is dropped beside it), after its read of DATAR (a character of
    // its own), or between the two. There the read of DATAR clears what the read of
    // STATR did not see, and one loss goes uncounted (the driver's header); on a
    // part that would keep the flag the vector enters once more on ORE alone. No
    // order leaves the vector entering for ever, or a wrong character in the ring.
    using A = NearPort<>;
    using B = FarPort<>;
    for (const bool standing : {true, false}) {
        CAPTURE(standing);
        ports<A>({.clears_standing = standing});
        both_up<A>();
        const auto& counts = near_model().counts();
        unsigned together = 0, apart = 0, between = 0, wrong = 0;
        // The step is under an access of this core (8 cycles): none of its reads is
        // stepped over.
        for (uint32_t ahead = 400; ahead > 0u; ahead -= 4u) {
            A::clear_errors();
            SimWchUsart::Interrupts::disable(Near::irq);
            CHECK(B::write_byte(0x5A));
            CHECK(B::write_byte(0xA5));
            const uint32_t before = counts.received, lost = counts.lost;
            while (counts.received == before) {
                SimBus::advance(1);
            }
            SimBus::advance(10u * bit - ahead);
            const uint32_t entries = SimBus::entries(Near::irq);
            SimWchUsart::Interrupts::enable(Near::irq);
            frames_pass(2);
            wrong += SimBus::entries(Near::irq) - entries > 2u;
            const uint32_t told = A::hw_overruns(), gone = counts.lost - lost;
            if (gone == 0u) {
                ++apart;
                wrong += told != 0u || !holds<A>(std::array<uint8_t, 2>{0x5A, 0xA5});
            } else if (A::rx_pending() == 0u) {
                ++together;
                wrong += told != 1u;
                uint8_t b = 0;
                wrong += A::read_byte(b);
            } else {
                ++between;
                wrong += told != (standing ? 0u : 1u);
                (void)empty_ring<A>();
            }
        }
        INFO(together << " together, " << between << " between, " << apart << " apart");
        CHECK(wrong == 0u);
        CHECK(together != 0u);
        CHECK(between + (standing ? 0u : 1u) != 0u);
        CHECK(apart != 0u);
        both_down<A>();
    }
}

TEST_CASE("tx_idle() is never true before the last stop bit is over") {
    // Asked at every look from the write on, against the block's own count of
    // frames gone out: on an engine the flag of the frame before must not answer.
    const auto watch = [](auto port) {
        using Port = decltype(port);
        ports<Port>();
        both_up<Port>();
        const auto& counts = near_model().counts();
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
        both_down<Port>();
    };
    watch(NearPort<>{});
    watch(Engined{});
    // The channel held off: neither the wait for it nor a gap it leaves inside the
    // block, the wire idle and TC up each time, is the end.
    using A = Engined;
    ports<A>();
    both_up<A>();
    const auto hold = [](bool on) { SimWchUsart::withhold<1, true>(on); };
    hold(true);
    CHECK(Near::tx_complete());
    CHECK(A::write_bulk(std::array<uint8_t, 5>{1, 2, 3, 4, 5}) == 5u);
    frames_pass(3);
    CHECK(Near::tx_complete());
    CHECK_FALSE(A::tx_idle());
    const auto& near = near_model().counts();
    const uint32_t before = near.sent;
    hold(false);
    CHECK(within_frames([&] { return near.sent == before + 1u; }, 4));
    hold(true);
    frames_pass(4);
    CHECK(Near::tx_complete());
    CHECK_FALSE(A::tx_idle());
    hold(false);
    unsigned early = 0;
    CHECK(within_frames([&] {
        const bool idle = A::tx_idle();
        early += idle && near.sent != before + 5u;
        return idle;
    }, 8));
    CHECK(early == 0u);
    both_down<A>();
}

TEST_CASE("tx_idle() with a byte written at every cycle around the end of the frame before it") {
    // The frame before ends at any point of the write, of the vectors and of the
    // channel's way to DATAR, and raises its own TC there. Asked three bits into
    // the second frame and at its end: by both transmitters, with the channel
    // serving at once, late, and later than a frame of ten bits, for one byte and
    // for four, under both readings of what a write of DATAR does to a TC it did
    // not see.
    using B = FarPort<>;
    const auto sweep = [](auto port, uint32_t beat, uint32_t count) {
        using Port = decltype(port);
        for (const bool as_seen : {false, true}) {
            CAPTURE(beat);
            CAPTURE(count);
            CAPTURE(as_seen);
            ports<Port>({.tc_as_seen = as_seen}, qingke, beat);
            both_up<Port>();
            const auto& counts = near_model().counts();
            const std::array<uint8_t, 64> all{0x3A, 0xC5, 0x3C, 0x99, 0x5A};
            unsigned early = 0, never = 0, wrong = 0;
            const uint32_t step = beat > 100u || count > 1u ? 7u : 1u;
            for (uint32_t delay = 10u * bit - 300u; delay < 10u * bit + 200u; delay += step) {
                const uint32_t before = counts.sent;
                CHECK(Port::write_byte(all[0]));
                while (SimPads::level(near_tx)) {
                    SimBus::advance(1);
                }
                SimBus::advance(delay);
                CHECK(Port::write_bulk({all.data() + 1, count}) == count);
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
                wrong += !holds<B>({all.data(), count + 1u});
            }
            CHECK(early == 0u);
            CHECK(never == 0u);
            CHECK(wrong == 0u);
            both_down<Port>();
        }
    };
    using TxOnly = NearPort<Options{}, TxE<1>>;
    for (const uint32_t count : {1u, 4u}) {
        sweep(NearPort<>{}, 2, count);
        for (const uint32_t beat : {2u, 60u, 11u * bit}) {
            sweep(Engined{}, beat, count);
            sweep(TxOnly{}, beat, count);
        }
    }
}

TEST_CASE("tx_idle() behind blocks whose vectors come late") {
    // Longer than the block and its frames, or in the middle of them; and the next
    // bytes queued behind the last one, so that every vector finds one more thing
    // to start.
    using A = Engined;
    ports<A>();
    both_up<A>();
    const auto& counts = near_model().counts();
    const std::array<uint8_t, 7> run{1, 2, 3, 4, 5, 6, 7};
    unsigned early = 0, wrong = 0;
    for (uint32_t held = 0; held < 9u * 10u * bit; held += 701u) {
        const uint32_t before = counts.sent;
        CHECK(A::write_bulk({run.data(), 6}) == 6u);
        SimBus::disable(Near::irq);
        SimBus::disable(tx_line);
        SimBus::advance(held);
        early += A::tx_idle();
        const bool more = held % 2u != 0u;
        CHECK((!more || A::write_byte(7)));
        SimBus::enable(tx_line);
        SimBus::enable(Near::irq);
        const uint32_t all = more ? 7u : 6u;
        CHECK(within_frames([&] {
            const bool idle = A::tx_idle();
            early += idle && counts.sent - before != all;
            return idle;
        }, 12));
        frames_pass(1);
        wrong += !holds<FarPort<>>({run.data(), all});
    }
    CHECK(early == 0u);
    CHECK(wrong == 0u);
    both_down<A>();
}

TEST_CASE("what the transport costs its vectors, in entries") {
    using A = NearPort<>;
    using B = FarPort<>;
    ports<A>();
    both_up<A>();
    const uint32_t near = SimBus::entries(Near::irq), far = SimBus::entries(Far::irq);
    uint32_t sent = 0, got = 0;
    CHECK(within_frames([&] {
        const std::array<uint8_t, 16> run{};
        sent += sent < 256u ? A::write_bulk({run.data(), std::min<size_t>(run.size(), 256u - sent)}) : 0u;
        got += empty_ring<B>();
        return got == 256u;
    }, 400));
    // One entry a byte each way, one that disarms at the end of the run, and one
    // more where the ring ran dry behind a run's first byte.
    CHECK(SimBus::entries(Near::irq) - near <= 256u + 2u);
    CHECK(SimBus::entries(Far::irq) - far == 256u);
    both_down<A>();
    // On the engines, a stream of eight laps of the receive ring with no silence in
    // it: two marks a lap, and two turns of the vector.
    using E = Engined;
    ports<E>();
    both_up<E>();
    const uint32_t vector = SimBus::entries(Near::irq), marks = SimBus::entries(rx_line);
    sent = got = 0;
    uint32_t wrong = 0;
    CHECK(within_frames([&] {
        sent += sent < 512u && B::write_byte(static_cast<uint8_t>(sent * 7u));
        for (uint8_t b = 0; E::read_byte(b);) {
            wrong += b != static_cast<uint8_t>(got * 7u);
            ++got;
        }
        return got == 512u;
    }, 600));
    CHECK(wrong == 0u);
    CHECK(SimBus::entries(rx_line) - marks <= 16u);
    CHECK(SimBus::entries(Near::irq) - vector <= 2u + 2u);
    both_down<E>();
    // A run over the end of the transmit ring: two blocks, and one entry for its
    // last byte, which alone tells the edge.
    ports<E>();
    both_up<E>();
    const std::array<uint8_t, 24> run{};
    const auto idle = [] { return E::tx_idle(); };
    for (uint32_t i = 0; i < E::tx_capacity() + 1u - 12u; ++i) {   // twelve places before the ring's end
        CHECK(E::write_byte(0));
        CHECK(within_frames(idle, 4));
    }
    (void)E::tx_drained();
    const uint32_t blocks = SimBus::entries(tx_line), lasts = SimBus::entries(Near::irq);
    CHECK(E::write_bulk(run) == run.size());
    CHECK(within_frames(idle, 30));
    CHECK(SimBus::entries(tx_line) - blocks == 2u);
    CHECK(SimBus::entries(Near::irq) - lasts == 1u);
    CHECK(E::tx_drained());
    // The end of a block tells nothing, its last byte still to come.
    SimBus::disable(Near::irq);
    CHECK(E::write_bulk({run.data(), 4}) == 4u);
    frames_pass(5);
    CHECK_FALSE(E::tx_drained());
    SimBus::enable(Near::irq);
    CHECK(within_frames(idle, 4));
    CHECK(E::tx_drained());
    // A byte sent in the middle of a burst received is one entry more, and does not
    // turn the receiver's watch: the burst keeps its two.
    frames_pass(3);
    (void)empty_ring<E>();
    const uint32_t both = SimBus::entries(Near::irq);
    CHECK(B::write_bulk(run) == run.size());
    frames_pass(10);
    CHECK(E::write_byte(0));
    frames_pass(20);
    CHECK(E::rx_pending() == run.size());
    CHECK(SimBus::entries(Near::irq) - both <= 4u);
    both_down<E>();
}

TEST_CASE("the edge from the vector: bursts of one and of many, each told, none twice") {
    using A = Engined;
    using B = FarPort<>;
    for (const Kind& kind : {Kind{}, Kind{.idle_forgotten = false}, Kind{.idle_as_seen = true}, Kind{.clears_standing = false}}) {
        CAPTURE(kind.idle_forgotten);
        CAPTURE(kind.idle_as_seen);
        CAPTURE(kind.clears_standing);
        ports<A>(kind);
        both_up<A>();
        uint8_t b = 0;
        for (const uint32_t n : {1u, 1u, 16u, 1u, 5u, 1u, 2u, 1u}) {
            CAPTURE(n);
            const std::array<uint8_t, 16> run{};
            CHECK_FALSE(A::read_byte(b));
            near_edges = 0;
            CHECK(B::write_bulk({run.data(), n}) == n);
            // Once, by the time the line has been silent for a frame, and nothing
            // more until the reader comes.
            CHECK(within_frames([] { return near_edges != 0u; }, n + 3u));
            CHECK(within_frames([] { return B::tx_idle(); }, n + 2u));
            frames_pass(3);
            CHECK(near_edges == 1u);
            CHECK(A::rx_pending() == n);
            CHECK(empty_ring<A>() == n);
        }
        // An idle line whose vector is held off, STATR read by the program and the
        // next character taken by the channel: the flag is gone when the vector runs,
        // and that character is told all the same.
        const std::array<uint8_t, 3> burst{};
        for (uint32_t again = 0; again < 4u; ++again) {
            CHECK(B::write_bulk(burst) == 3u);
            CHECK(within_frames([] { return A::rx_pending() == 3u; }, 5));
            SimBus::disable(Near::irq);
            (void)empty_ring<A>();
            frames_pass(2);
            CHECK(A::tx_idle());
            near_edges = 0;                    // one of the four falls on no mark of the ring's
            CHECK(B::write_byte(9));
            CHECK(within_frames([] { return A::rx_pending() == 1u; }, 3));
            SimBus::enable(Near::irq);
            frames_pass(3);
            CHECK(near_edges == 1u);
            CHECK(A::read_byte(b));
            CHECK_FALSE(A::read_byte(b));
        }
        both_down<A>();
    }
}

TEST_CASE("a character alone, ending at every instant of the vector that serves the idle line before it, is told") {
    // The engine takes it whatever the vector does. Between the vector's read of
    // STATR and its arming of RXNEIE it raises nothing by itself, and behind it
    // comes no other to be told with.
    using A = Engined;
    using B = FarPort<>;
    for (const Kind& kind : {Kind{}, Kind{.idle_as_seen = true}, Kind{.clears_standing = false, .idle_forgotten = false}}) {
        CAPTURE(kind.idle_as_seen);
        CAPTURE(kind.clears_standing);
        ports<A>(kind);
        both_up<A>();
        unsigned untold = 0, lost = 0;
        for (uint32_t i = 0; i < 100u; ++i) {
            const uint32_t ahead = 400u - 4u * i;
            near_edges = 0;
            CHECK(B::write_byte(0x31));
            CHECK(within_frames([] { return near_edges != 0u; }, 4));
            SimWchUsart::Interrupts::disable(Near::irq);
            (void)empty_ring<A>();
            frames_pass(3);                  // its idle line, which the vector has not seen
            near_edges = 0;
            CHECK(B::write_byte(0x32));
            CHECK(within_frames([&] { return !SimPads::level(near_rx); }, 2));
            SimBus::advance(10u * bit - ahead);
            SimWchUsart::Interrupts::enable(Near::irq);
            frames_pass(4);
            untold += near_edges == 0u;
            lost += !holds<A>(std::array<uint8_t, 1>{0x32});
            CHECK(B::write_byte(0x33));
            frames_pass(4);
            lost += !holds<A>(std::array<uint8_t, 1>{0x33});
        }
        CHECK(untold == 0u);
        CHECK(lost == 0u);
        CHECK(clean_of_loss<A>());
        both_down<A>();
    }
}

TEST_CASE("an error between good characters is never counted twice, however late the channel takes it") {
    // The vector's read of STATR falls before or after the channel's read of DATAR.
    // Where the channel's comes between the vector's look at its count and the
    // status read, that status read opens the clear of the next character's flags,
    // and an error there goes uncounted (the driver's header): it takes a channel
    // that serves later than the vector's entry, so one that serves at once counts
    // every error.
    using A = Engined;
    using B = FarPort<>;
    unsigned twice = 0, missed = 0, missed_at_once = 0, lost = 0;
    for (const uint32_t beat : {2u, 8u, 16u, 24u, 32u, 40u, 60u, 80u, 100u, 200u}) {
        ports<A>({}, qingke, beat);
        both_up<A>();
        for (uint32_t i = 0; i < 40u; ++i) {
            frames_pass(3);
            SimBus::advance(i);
            A::clear_errors();
            // Three characters, the break asked for behind the second.
            CHECK(B::write_bulk(std::array<uint8_t, 2>{0x31, 0x32}) == 2u);
            CHECK(within_frames([] { return B::tx_drained(); }, 3));
            CHECK(within_frames([] { return Far::tx_empty(); }, 3));
            Far::send_break();
            CHECK(B::write_byte(0x33));
            CHECK(within_frames([] { return B::tx_idle() && !Far::break_pending(); }, 6));
            frames_pass(3);
            twice += A::frame_errors() > 1u;
            missed += A::frame_errors() == 0u;
            missed_at_once += A::frame_errors() == 0u && beat == 2u;
            lost += !holds<A>(std::array<uint8_t, 4>{0x31, 0x32, 0x00, 0x33});
        }
        both_down<A>();
    }
    MESSAGE(missed, " of 400 uncounted");
    CHECK(twice == 0u);
    CHECK(missed_at_once == 0u);
    CHECK(lost == 0u);
}

TEST_CASE("a parity error between good characters under the receive engine is counted where it stands") {
    // Words of nine bits from the other end carry the check bit as it is asked for:
    // every other one is wrong, the first right, and no silence comes to tell it late.
    using A = NearPort<Options{.format = {.parity = WchUsartV1Parity::even}}, TxE<1>, RxE<1>>;
    // Behind traffic, and as the first burst since the port came up.
    for (const bool first : {false, true}) {
        CAPTURE(first);
        ports<A>();
        if (first) {
            REQUIRE(FarPort<>::init(clk, baud));
            frames_pass(3);
            REQUIRE(A::init(clk, baud));
        } else {
            both_up<A>();
        }
        REQUIRE(Far::configure({.bits = WchUsartV1Bits::nine}, Far::brr()));
        Far::rxne_interrupt(false);
        std::array<uint8_t, 12> sent{};
        for (uint32_t i = 0; i < sent.size(); ++i) {
            sent[i] = static_cast<uint8_t>(0x35u + 7u * i);
            const bool odd = (std::popcount(sent[i]) & 1) != 0;
            CHECK(within_frames([] { return Far::tx_empty(); }, 3));
            Far::write_word(static_cast<uint16_t>(sent[i] | (odd != (i % 2u != 0u) ? 0x100u : 0u)));
        }
        CHECK(within_frames([] { return Far::tx_complete() && Far::tx_empty(); }, 4));
        frames_pass(3);
        CHECK(A::parity_errors() == 6u);
        CHECK(A::frame_errors() == 0u);
        CHECK(holds<A>(sent));
        both_down<A>();
    }
}

TEST_CASE("a program that polls STATR under a receive engine loses no character and no edge") {
    // Each read of it arms a clear the channel's next read finishes: counts may go,
    // and nothing else.
    using A = Engined;
    using B = FarPort<>;
    ports<A>();
    both_up<A>();
    uint32_t sent = 0, got = 0, wrong = 0;
    CHECK(within_frames([&] {
        sent += sent < 200u && B::write_byte(static_cast<uint8_t>(sent * 7u));
        (void)A::tx_idle();
        if (near_edges != 0u) {
            near_edges = 0;
            for (uint8_t b = 0; A::read_byte(b);) {
                wrong += b != static_cast<uint8_t>(got * 7u);
                ++got;
            }
        }
        return got == 200u;
    }, 260));
    CHECK(wrong == 0u);
    CHECK(clean_of_loss<A>());
    both_down<A>();
}

TEST_CASE("a channel that fails is counted, and the port goes on") {
    using A = Engined;
    using B = FarPort<>;
    ports<A>();
    both_up<A>();
    // The transmit channel, in the middle of its block: the block stays in the ring,
    // and goes out again from its start with the next write.
    const std::array<uint8_t, 7> run{1, 2, 3, 4, 5, 6, 0x77};
    CHECK(A::write_bulk({run.data(), 6}) == 6u);
    SimBus::advance(25u * bit);
    fail<TxE<1>>();
    frames_pass(10);
    CHECK(A::dma_faults() == 1u);
    CHECK_FALSE(A::tx_idle());
    CHECK(empty_ring<B>() >= 2u);
    CHECK(A::write_byte(0x77));
    CHECK(within_frames([] { return A::tx_idle(); }, 12));
    frames_pass(3);
    CHECK(holds<B>(run));
    // The ring full behind a block that failed: a byte refused starts the block
    // again, or a writer that tries until it succeeds would try for ever.
    std::array<uint8_t, 31> all{};
    CHECK(A::write_bulk(all) == 31u);
    SimBus::advance(25u * bit);
    fail<TxE<1>>();
    frames_pass(6);
    CHECK(A::dma_faults() == 2u);
    CHECK(A::tx_room() == 0u);
    CHECK(within_frames([] { return A::write_byte(0x78); }, 40));
    CHECK(within_frames([] { return A::tx_idle(); }, 40));
    frames_pass(3);
    uint8_t b = 0;
    uint32_t came = 0;
    while (B::read_byte(b)) {
        ++came;
    }
    CHECK(came >= 32u);
    CHECK(b == 0x78u);
    // The receive channel: started again, the reader told of a hole.
    for (const bool by_harvest : {false, true}) {
        const uint32_t skips = A::rx_skips(), faults = A::dma_faults();
        CHECK_FALSE(A::read_byte(b));
        near_edges = 0;
        fail<RxE<1>>();
        const uint32_t entries = SimBus::entries(Near::irq);
        CHECK(B::write_bulk({run.data(), 6}) == 6u);
        frames_pass(10);
        // Characters go on coming and nothing takes them: the instance's vector is
        // left alone.
        CHECK(SimBus::entries(Near::irq) - entries <= 8u);
        CHECK(A::dma_faults() == faults + 1u);
        CHECK(near_edges != 0u);
        CHECK(RxE<1>::idle());
        if (by_harvest) {
            (void)A::harvest();
        } else {
            (void)A::read_byte(b);
        }
        CHECK_FALSE(RxE<1>::idle());
        CHECK(A::rx_skips() > skips);
        (void)empty_ring<A>();
        frames_pass(3);
        CHECK(B::write_byte(0x5B));
        CHECK(within_frames([&] { return A::read_byte(b) && b == 0x5Bu; }, 4));
    }
    A::clear_errors();
    CHECK(A::dma_faults() == 0u);
    both_down<A>();
}

TEST_CASE("a receive ring started again tells its next burst, of any length") {
    // One of the lengths brings the channel's count back to where the failure left
    // it, which the vector must not take for a count that never moved.
    using A = Engined;
    using B = FarPort<>;
    const std::array<uint8_t, 12> run{};
    for (uint32_t before = 0; before < 6u; ++before) {
        for (uint32_t behind = 1; behind < 12u; ++behind) {
            CAPTURE(before);
            CAPTURE(behind);
            ports<A>();
            both_up<A>();
            uint8_t b = 0;
            if (before != 0u) {
                CHECK(B::write_bulk({run.data(), before}) == before);
                frames_pass(before + 3u);
            }
            CHECK(empty_ring<A>() == before);
            fail<RxE<1>>();
            CHECK(B::write_byte(1));
            frames_pass(4);
            CHECK(A::dma_faults() == 1u);
            while (A::read_byte(b)) {}
            frames_pass(2);
            (void)empty_ring<A>();
            near_edges = 0;
            const uint32_t entries = SimBus::entries(Near::irq);
            CHECK(B::write_bulk({run.data(), behind}) == behind);
            frames_pass(behind + 3u);
            CHECK(near_edges == 1u);
            CHECK(SimBus::entries(Near::irq) - entries <= 4u);
            CHECK(empty_ring<A>() == behind);
            both_down<A>();
        }
    }
}

TEST_CASE("a look at a failed ring starts it again ahead of the channel's own vector") {
    using A = Engined;
    using B = FarPort<>;
    ports<A>();
    both_up<A>();
    uint8_t b = 0;
    SimBus::disable(dma_line(RxE<1>::channel));
    fail<RxE<1>>();
    CHECK(B::write_byte(1));
    frames_pass(3);
    CHECK(RxE<1>::idle());
    const uint32_t skips = A::rx_skips();
    CHECK_FALSE(A::read_byte(b));
    CHECK_FALSE(RxE<1>::idle());
    CHECK(A::rx_skips() == skips + 1u);
    SimBus::enable(dma_line(RxE<1>::channel));
    CHECK(B::write_byte(0x2C));
    frames_pass(4);
    CHECK(holds<A>(std::array<uint8_t, 1>{0x2C}));
    both_down<A>();
}

TEST_CASE("the transmitter's entry inside a burst tells the reader of nothing") {
    using A = Engined;
    using B = FarPort<>;
    ports<A>();
    both_up<A>();
    uint8_t b = 0;
    CHECK(B::write_bulk(std::array<uint8_t, 8>{}) == 8u);
    CHECK(within_frames([] { return A::rx_pending() == 3u; }, 6));
    SimBus::advance(3u * bit);           // inside the fourth
    CHECK(empty_ring<A>() == 3u);
    CHECK_FALSE(A::read_byte(b));
    near_edges = 0;
    const uint32_t entries = SimBus::entries(Near::irq);
    CHECK(A::write_byte(0x11));
    SimBus::advance(3u * bit);
    CHECK(SimBus::entries(Near::irq) - entries == 1u);
    CHECK(near_edges == 0u);
    CHECK(A::rx_pending() == 0u);
    frames_pass(10);
    CHECK(near_edges != 0u);
    CHECK(empty_ring<A>() == 5u);
    both_down<A>();
}

TEST_CASE("the entry that gives the channel up calls a reader that has looked since the last") {
    using A = Engined;
    using B = FarPort<>;
    ports<A>();
    both_up<A>();
    uint8_t b = 0;
    CHECK_FALSE(A::read_byte(b));
    SimBus::disable(Near::irq);
    SimWchUsart::withhold<1, false>(true);
    CHECK(B::write_byte(0x42));
    frames_pass(3);
    // The vector's body called by hand: the reader looks behind every entry, and
    // finds nothing.
    bool told = false;
    uint32_t entries = 0;
    while (A::dma_faults() == 0u && entries < 300u) {
        told = A::isr();
        ++entries;
        if (A::dma_faults() == 0u) {
            CHECK_FALSE(A::read_byte(b));
        }
    }
    CHECK(entries >= 255u);
    CHECK(entries < 300u);
    CHECK(told);
    SimWchUsart::withhold<1, false>(false);
    SimBus::enable(Near::irq);
    (void)A::read_byte(b);
    both_down<A>();
}

TEST_CASE("a starved receive channel: given up after a bound of entries, and started again by a look") {
    using A = Engined;
    using B = FarPort<>;
    const auto hold = [](bool on) { SimWchUsart::withhold<1, false>(on); };
    ports<A>();
    both_up<A>();
    uint8_t b = 0;
    CHECK_FALSE(A::read_byte(b));
    // The channel late by less than the bound: nothing but its own delay.
    near_edges = 0;
    hold(true);
    CHECK(B::write_byte(0x41));
    CHECK(within_frames([] { return Near::rx_ready(); }, 3));
    uint32_t entries = SimBus::entries(Near::irq);
    while (SimBus::entries(Near::irq) - entries < 100u) {
        SimBus::advance(8);
    }
    hold(false);
    frames_pass(3);
    CHECK(near_edges >= 1u);
    CHECK(holds<A>(std::array<uint8_t, 1>{0x41}));
    CHECK(clean_of_loss<A>());
    // And for good: the vector gives the channel up, counts it once, and comes no
    // more; the reader is called and its look starts the ring again.
    CHECK_FALSE(A::read_byte(b));
    const uint32_t skips = A::rx_skips();
    near_edges = 0;
    hold(true);
    entries = SimBus::entries(Near::irq);
    CHECK(B::write_byte(0x42));
    frames_pass(30);
    const uint32_t spent = SimBus::entries(Near::irq) - entries;
    CHECK(spent >= 255u);
    CHECK(spent <= 260u);
    CHECK(A::dma_faults() == 1u);
    CHECK(near_edges >= 1u);
    // The transmitter's entries go on, and are not counted against the channel.
    CHECK(A::write_bulk(std::array<uint8_t, 3>{7, 8, 9}) == 3u);
    CHECK(within_frames([] { return A::tx_idle(); }, 6));
    frames_pass(1);
    CHECK(holds<B>(std::array<uint8_t, 3>{7, 8, 9}));
    CHECK(A::dma_faults() == 1u);
    hold(false);
    (void)A::read_byte(b);
    CHECK(A::rx_skips() > skips);
    frames_pass(3);
    (void)empty_ring<A>();
    A::clear_errors();
    for (uint32_t i = 0; i < 80u; ++i) {
        CHECK(B::write_byte(static_cast<uint8_t>(i)));
        CHECK(within_frames([&] { return A::read_byte(b); }, 4));
        CHECK(b == i);
    }
    CHECK(clean_of_loss<A>());
    both_down<A>();
}

TEST_CASE("an overrun left with nothing to take is cleared, and the vector does not enter for ever") {
    // The channel held off until the overrun, then let go before the vector looks:
    // ORE stands with RXNE down, and RXNEIE enters on ORE alone (18.10.1).
    using A = Engined;
    using B = FarPort<>;
    const auto hold = [](bool on) { SimWchUsart::withhold<1, false>(on); };
    for (const bool standing : {true, false}) {
        for (uint32_t held = 15; held < 60u; held += 3u) {
            CAPTURE(standing);
            CAPTURE(held);
            ports<A>({.clears_standing = standing});
            both_up<A>();
            const uint32_t skips = A::rx_skips();
            SimBus::disable(Near::irq);
            hold(true);
            CHECK(B::write_bulk(std::array<uint8_t, 4>{1, 2, 3, 4}) == 4u);
            SimBus::advance(held * bit);
            hold(false);
            SimBus::enable(Near::irq);
            frames_pass(8);
            (void)empty_ring<A>();
            frames_pass(2);
            const uint32_t entries = SimBus::entries(Near::irq);
            frames_pass(20);
            CHECK(SimBus::entries(Near::irq) - entries <= 1u);
            // The status read behind the bring-up's last character is still open where
            // that read clears what stands: the channel's own read, coming before the
            // vector's, takes ORE with it and the loss goes untold (the driver's
            // header). Elsewhere it is counted, once.
            CHECK(A::hw_overruns() == (standing || held < 21u ? 0u : 1u));
            CHECK(A::rx_skips() - skips == A::hw_overruns());
            CHECK(B::write_byte(0x3D));
            frames_pass(3);
            CHECK(holds<A>(std::array<uint8_t, 1>{0x3D}));
            both_down<A>();
        }
    }
}

TEST_CASE("a receive ring whose vectors are late by up to three laps tells every gap") {
    // The channel writes on while both vectors are held off, for 0 to 200
    // characters, from six places of the ring's lap of 64; the reader reads on
    // meanwhile, or does not. Each character is its number modulo 256, so one out of
    // its place has a number of its own, and the reader's rule is
    // util/line_reader.hpp's: a gap is where rx_skips() moved.
    using A = Engined;
    using B = FarPort<>;
    ports<A>({}, {.access = 8});
    both_up<A>();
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
            SimBus::disable(rx_line);
            send(held, reading);
            SimBus::enable(rx_line);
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
    both_down<A>();
}

TEST_CASE("a clock's user follows the core, by the bus rate each clock gives") {
    // Instance 2, whose bus runs at half the core's rate.
    constexpr uint32_t rate = 31'250;
    using B = FarPort<>;
    ports<NearPort<>>();
    REQUIRE(B::init(clk, rate));
    CHECK(Far::brr() == 1024u);
    CHECK(B::write_byte(0x5A));
    CHECK(B::prepare(16'000'000) == ClockReady::busy);
    CHECK(B::prepare(400'000) == ClockReady::cannot);
    CHECK(within_frames([] { return B::tx_idle(); }, 30));
    CHECK(B::prepare(16'000'000) == ClockReady::ready);
    CHECK(Far::brr() == 1024u);
    B::commit(16'000'000);
    CHECK(Far::brr() == 256u);
    B::commit(400'000);                    // out of its reach: nothing written
    CHECK(Far::brr() == 256u);
    CHECK(B::fail_over(64'000'000));
    CHECK(Far::brr() == 1024u);
    CHECK_FALSE(B::fail_over(400'000));
    CHECK(Far::brr() == 1024u);
    CHECK(B::write_byte(0x5B));
    CHECK(B::fail_over(32'000'000));       // the clock fell: it asks nobody
    CHECK(Far::brr() == 512u);
    // Frames at the rate it says, by its own timing on the pad.
    CHECK(SimWchUsart::model<2>().bit_cycles() == doctest::Approx(1024.0));
    CHECK(within_frames([] { return B::tx_idle(); }, 30));
    B::release();
    (void)SimBus::take_breaches();         // the divisor moved under a frame, as a fallen clock's must
}

TEST_CASE("the pads as the options ask for them, and the gate that needs a pad") {
    using One = NearPort<Options{.half_duplex = true}>;
    ports<One>();
    SimPads::lean(near_tx, SimPull::up);                    // the wire's own resistor (18.5)
    REQUIRE(One::init(clk, baud));
    CHECK(SimPads::mode(near_tx) == SimPadMode::function);
    CHECK(SimPads::mode(near_rx) == SimPadMode::analog);    // not claimed on a single wire
    frames_pass(3);
    // Another node pulls the wire down inside this one's ones: an open drain
    // fights nobody.
    CHECK(One::write_byte(0xFF));
    CHECK(within_frames([] { return !SimPads::level(near_tx); }, 2));
    CHECK(within_frames([] { return SimPads::level(near_tx); }, 2));
    SimBus::advance(2u * bit);
    SimPads::drive(near_tx, false);
    SimBus::advance(bit);
    CHECK_FALSE(SimPads::level(near_tx));
    SimPads::let_go(near_tx);
    CHECK(within_frames([] { return One::tx_idle(); }, 3));
    One::release();
    CHECK(SimPads::mode(near_tx) == SimPadMode::analog);
    CHECK_FALSE(SimBus::enabled(Near::irq));
    CHECK_FALSE(near_model().bus_clock());
    no_breach();
    using Guarded = NearPort<Options{.rts = true, .cts = true}>;
    constexpr SimPadName rts = FullDesk::pads.rts.name(), cts = FullDesk::pads.cts.name();
    ports<Guarded>();
    REQUIRE(Guarded::init(clk, baud));
    CHECK(SimPads::mode(rts) == SimPadMode::function);
    CHECK(SimPads::mode(cts) == SimPadMode::function);
    // Nobody on CTS: its pull holds the port (18.10.6).
    CHECK(Guarded::write_byte(1));
    frames_pass(3);
    CHECK_FALSE(Guarded::tx_idle());
    SimPads::drive(cts, false);
    CHECK(within_frames([] { return Guarded::tx_idle(); }, 3));
    SimPads::let_go(cts);
    Guarded::release();
    CHECK(SimPads::mode(rts) == SimPadMode::analog);
    CHECK(SimPads::mode(cts) == SimPadMode::analog);
    no_breach();
}
