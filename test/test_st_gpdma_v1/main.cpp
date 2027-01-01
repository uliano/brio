// The suite of ST's GPDMA, version 1 (test/st/gpdma_v1_suite.hpp), on the
// block's model (brio/host/sim_gpdma_v1.hpp): the letters a board runs, on a
// machine of two controllers, under cores from one that reads a register in
// a cycle to one that takes two hundred. A letter must pass on all of them,
// and the driver must break no rule of the manual on the way: the model
// lists each one broken (SimBus::breaches()).
//
// After the suite, what no board can stage or show: the shape of each burst
// on the two ports, the registers a running channel locks, the linked list's
// corners, an end that lands between any two accesses of a verb.

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include <string>

#include "host/sim_gpdma_v1.hpp"
#include "../st/gpdma_v1_suite.hpp"
#include "../st/sim_bench.hpp"

using namespace brio;

namespace {

SimDmaLoop loop;
alignas(8) uint8_t hole[256];
alignas(1024) uint8_t other_slave[4096];

struct SimDesk {
    using Chip = SimGpdma;
    using Clock = SimClock<64'000'000>;
    static constexpr Clock clock{};

    static constexpr uint8_t tx_n = 1;
    static constexpr uint8_t tx_ch = 0;
    static constexpr uint8_t rx_n = 1;
    static constexpr uint8_t rx_ch = 1;
    static constexpr uint8_t play_n = 2;
    static constexpr uint8_t play_ch = 0;

    /// The peripheral that hears itself, behind two numbers of table 142.
    struct Loop {
        static constexpr uint8_t out_request = 26;
        static constexpr uint8_t in_request = 25;
        static constexpr uint32_t frame = 640;
        static constexpr uint32_t lead = 1;
        static void begin(bool out_asks, bool in_asks) {
            SimBus::idle();
            loop.configure(frame, out_asks, in_asks);
        }
        static void end() {
            SimBus::idle();
            loop.off();
        }
        static volatile void* out() { return &loop.block.out; }
        static volatile void* in() { return &loop.block.in; }
        static bool overrun() {
            SimBus::idle();
            return loop.overrun();
        }
        static void clear_input() {
            SimBus::idle();
            loop.flush();
            SimBus::idle();
            loop.forgive();
        }
        static void feed() {
            SimBus::idle();
            if (loop.out_empty()) {
                loop.block.out = 0xFF;
            }
        }
    };

    static constexpr uint32_t far_bytes = sizeof other_slave;
    static uint8_t* far() { return other_slave; }
    static void* nowhere() { return hole; }
    static constexpr uint32_t samples = 80;
    /// Four cycles a beat, and the jitter.
    static constexpr uint32_t access_most = 8;

    static uint32_t cycles() { return static_cast<uint32_t>(SimBus::now()); }
    static void idle() { SimBus::idle(); }
    static bool pending(uint8_t line) { return SimBus::pending(line); }
    static void clear_pending(uint8_t line) { SimBus::clear_pending(line); }

    using Console = SimConsole;
    static inline SimBench bench{};

    /// The machine at time zero, the peripheral on it and the vectors bound.
    static void power(const SimPace& pace, const SimGpdmaPace& dma);
};

using Suite = GpdmaV1Suite<SimDesk>;

void SimDesk::power(const SimPace& pace, const SimGpdmaPace& dma) {
    SimGpdma::reset(pace, dma);
    loop.off();
    SimBus::attach(loop, &loop.block, sizeof loop.block);
    SimGpdmaMap::peripheral(&loop.block, sizeof loop.block);
    SimGpdmaMap::nothing(hole, sizeof hole);
    SimGpdmaMap::far(other_slave, sizeof other_slave);
    SimGpdma::request(Loop::out_request, [](const void* l) { return static_cast<const SimDmaLoop*>(l)->out_request(); }, &loop,
                      [](void* l) { static_cast<SimDmaLoop*>(l)->out_served(); });
    SimGpdma::request(Loop::in_request, [](const void* l) { return static_cast<const SimDmaLoop*>(l)->in_request(); }, &loop);
    SimBus::handler(SimGpdma::line(tx_n, tx_ch), &Suite::tx_isr);
    SimBus::handler(SimGpdma::line(rx_n, rx_ch), &Suite::rx_isr);
    SimBus::handler(SimGpdma::line(play_n, play_ch), &Suite::play_isr);
}

struct Core {
    const char* name;
    SimPace pace;
    SimGpdmaPace dma;
};
constexpr Core cores[] = {
    {"a register a cycle", {.access = 1}, {}},
    {"a Cortex-M's pace", {.access = 8, .jitter = 3, .latency = 6, .seed = 11}, {}},
    {"the same, another seed, the FIFO by halves", {.access = 8, .jitter = 3, .latency = 6, .seed = 1234567}, {.deep = false}},
    {"slow", {.access = 24, .jitter = 12, .latency = 40, .seed = 5}, {.jitter = 3}},
    {"slower than a block of the copy engine", {.access = 48, .seed = 9}, {.grant = 4}},
    {"slower than most of them", {.access = 200, .jitter = 50, .seed = 3}, {}},
};

std::string joined(const std::vector<std::string>& lines) {
    std::string all;
    for (const std::string& l : lines) {
        all += "  " + l + "\n";
    }
    return all;
}

} // namespace

TEST_CASE("the suite of the GPDMA, version 1, on the model") {
    if (SimDesk::bench.letters().empty()) {
        Suite::letters();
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

TEST_CASE("the letters one after another on one machine, twice, as a board runs them") {
    if (SimDesk::bench.letters().empty()) {
        Suite::letters();
    }
    for (const size_t core : {size_t{1}, size_t{2}, size_t{4}}) {
        SimDesk::power(cores[core].pace, cores[core].dma);
        for (unsigned turn = 0; turn < 2u; ++turn) {
            for (const SimLetter& l : SimDesk::bench.letters()) {
                const SimScore s = SimDesk::bench.run(l);
                INFO("[" << l.key << "], turn " << turn << ", on a core: " << cores[core].name << "\n" << s.text);
                CHECK(s.fail == 0u);
            }
        }
    }
    const auto broken = SimBus::take_breaches();
    INFO("breaches:\n" << joined(broken));
    CHECK(broken.empty());
}

// =============================================================================
// What only a simulator can stage, or show
// =============================================================================

namespace {

using Regs = GpdmaV1Regs;
using Ccr = Regs::Ccr;
using Ctr1 = Regs::Ctr1;
using Ctr2 = Regs::Ctr2;
using Cllr = Regs::CllrTwo;   // channels 0 to 5 have the same bits, but for two
using Kind = SimGpdmaV1::Burst::Kind;
using Level = SimGpdmaPriority;
using Irq = SimGpdmaIrq;
template <uint8_t n, uint8_t ch>
using Channel = GpdmaV1Channel<SimGpdma, n, ch>;
using Big = GpdmaV1CopyEngine<SimGpdma, 1, 4>;
using Small = GpdmaV1CopyEngine<SimGpdma, 2, 2>;
using Tx = GpdmaV1TxEngine<SimGpdma, 1, 0>;
using Rx = GpdmaV1RxEngine<SimGpdma, 1, 1>;
using Play = GpdmaV1LoopEngine<SimGpdma, 2, 0, uint8_t>;

alignas(1024) uint8_t from[4096];
alignas(1024) uint8_t to[4096];

uint32_t bus(const volatile void* p) { return SimGpdma::address(p); }

void machine(const SimPace& pace = {.access = 1}, const SimGpdmaPace& dma = {}) {
    SimDesk::power(pace, dma);
    for (size_t i = 0; i < sizeof from; ++i) {
        from[i] = static_cast<uint8_t>(i * 37u + (i >> 8) + 1u);
        to[i] = 0xEE;
    }
}
void pass(uint32_t cycles) {
    const uint64_t t0 = SimBus::now();
    while (SimBus::now() - t0 < cycles) {
        SimBus::idle();
    }
}
/// Wait for an end that comes, or say so: no block here lasts as long.
template <typename Cond>
bool comes(Cond cond) {
    for (unsigned i = 0; i < 200'000u; ++i) {
        if (cond()) {
            return true;
        }
        SimBus::idle();
    }
    return false;
}
void no_breach() {
    const auto broken = SimBus::take_breaches();
    INFO("breaches:\n" << joined(broken));
    CHECK(broken.empty());
}
bool one_breach(const char* text) {
    const auto broken = SimBus::take_breaches();
    INFO("breaches:\n" << joined(broken));
    return broken.size() == 1u && broken[0].find(text) != std::string::npos;
}

/// Every burst of `kind` on controller n: how many, and whether each went over
/// `port`, `width` bytes a beat, in `beats`.
struct Shape {
    uint32_t bursts = 0;
    bool same = true;
};
Shape shape(uint8_t n, uint8_t channel, Kind kind, uint8_t port, uint8_t width, uint8_t beats) {
    Shape s;
    for (const auto& b : SimGpdma::model(n).log()) {
        if (b.channel == channel && b.kind == kind) {
            ++s.bursts;
            s.same = s.same && b.port == port && b.width == width && b.beats == beats;
        }
    }
    return s;
}
template <typename E, typename T>
void copy_goes(T* dst, const T* src, uint32_t count, bool fill, uint8_t port, uint8_t beats) {
    SimGpdmaV1& m = SimGpdma::model(E::controller);
    m.clear_log();
    REQUIRE((fill ? E::fill(dst, src, count) : E::copy(dst, src, count)));
    REQUIRE(comes([] { return !E::busy(); }));
    const Shape r = shape(E::controller, E::channel, Kind::read, 0, sizeof(T), beats);
    const Shape w = shape(E::controller, E::channel, Kind::write, port, sizeof(T), beats);
    CHECK(r.same);
    CHECK(w.same);
    CHECK(r.bursts == count / beats);
    CHECK(w.bursts == count / beats);
}

} // namespace

TEST_CASE("a copy goes in bursts of half the FIFO, over one port on one slave and over two between two") {
    machine();
    Big::arm();
    Small::arm();
    // 64 beats from round addresses: no burst is cut.
    copy_goes<Big>(reinterpret_cast<uint32_t*>(to), reinterpret_cast<const uint32_t*>(from), 64, false, 0, 4);
    copy_goes<Big>(reinterpret_cast<uint16_t*>(to), reinterpret_cast<const uint16_t*>(from), 64, false, 0, 8);
    copy_goes<Big>(to, from, 64, false, 0, 16);
    copy_goes<Big>(to, from, 64, true, 0, 16);
    copy_goes<Big>(reinterpret_cast<uint32_t*>(other_slave), reinterpret_cast<const uint32_t*>(from), 64, false, 1, 4);
    copy_goes<Big>(reinterpret_cast<uint32_t*>(to), reinterpret_cast<const uint32_t*>(other_slave), 64, false, 1, 4);
    copy_goes<Big>(other_slave + 1024, static_cast<const uint8_t*>(other_slave), 64, false, 0, 16);
    copy_goes<Small>(reinterpret_cast<uint32_t*>(to), reinterpret_cast<const uint32_t*>(from), 64, false, 0, 1);
    copy_goes<Small>(reinterpret_cast<uint16_t*>(to), reinterpret_cast<const uint16_t*>(from), 64, false, 0, 2);
    copy_goes<Small>(other_slave, static_cast<const uint8_t*>(from), 64, false, 1, 4);
    no_breach();
}

TEST_CASE("an engine moves single beats, its memory on port 1 and its peripheral on port 0") {
    machine();
    SimDesk::Loop::begin(true, true);
    static uint8_t ring[8];
    Tx::arm(SimDesk::Loop::out(), SimDesk::Loop::out_request, Level::high, Irq::none);
    Rx::arm(SimDesk::Loop::in(), SimDesk::Loop::in_request, ring);
    SimBus::handler(SimGpdma::line(1, 1), [] { Rx::count_marks(Rx::service()); });
    SimGpdma::model(1).clear_log();
    REQUIRE(Rx::start());
    REQUIRE(Tx::start(std::span<const uint8_t>(from, 20)));
    REQUIRE(comes([] { return Rx::laps() == 2u && Rx::remaining() == 4u; }));
    const Shape tx_read = shape(1, 0, Kind::read, 1, 1, 1);
    const Shape tx_write = shape(1, 0, Kind::write, 0, 1, 1);
    const Shape rx_read = shape(1, 1, Kind::read, 0, 1, 1);
    const Shape rx_write = shape(1, 1, Kind::write, 1, 1, 1);
    const Shape rx_link = shape(1, 1, Kind::link, 1, 4, 1);
    CHECK((tx_read.same && tx_read.bursts == 20u));
    CHECK((tx_write.same && tx_write.bursts == 20u));
    CHECK((rx_read.same && rx_read.bursts == 20u));
    CHECK((rx_write.same && rx_write.bursts == 20u));
    CHECK((rx_link.same && rx_link.bursts == 2u));   // one word a lap
    Tx::stop();
    Rx::stop();
    // The run after the ring, on one binding: no list left behind.
    SimGpdma::model(1).clear_log();
    SimDesk::Loop::begin(true, true);
    REQUIRE(Rx::start(std::span<uint8_t>(to, 5)));
    REQUIRE(Tx::start(std::span<const uint8_t>(from, 5)));
    REQUIRE(comes([] { return Rx::idle(); }));
    CHECK(shape(1, 1, Kind::link, 1, 4, 1).bursts == 0u);
    CHECK((shape(1, 1, Kind::read, 0, 1, 1).same && shape(1, 1, Kind::write, 1, 1, 1).same));

    SimDesk::Loop::begin(true, false);
    Play::arm(SimDesk::Loop::out(), SimDesk::Loop::out_request);
    SimBus::handler(SimGpdma::line(2, 0), [] {
        if ((Play::service() & Play::flag_complete) != 0u) {
            (void)Play::complete();
        }
    });
    SimGpdma::model(2).clear_log();
    REQUIRE(Play::start(std::span<const uint8_t>(from, 6)));
    REQUIRE(comes([] { return Play::laps() == 3u; }));
    Play::stop();
    CHECK(shape(2, 0, Kind::read, 1, 1, 1).same);
    CHECK(shape(2, 0, Kind::write, 0, 1, 1).same);
    CHECK((shape(2, 0, Kind::link, 1, 4, 1).same && shape(2, 0, Kind::link, 1, 4, 1).bursts == 3u));
    no_breach();
}

/// The controllers with a guard that counts its sections.
struct WatchedGpdma : SimGpdma {
    struct Guard : SimGuard {
        static inline uint32_t taken = 0;
        Guard() { ++taken; }
    };
};

TEST_CASE("a transmit block given up or ended, whichever access of the race the end falls on") {
    // The interrupt may fall between any two accesses of stop() and
    // abandon(): exactly one of the handler's complete() and the verb takes
    // the block, and the engine starts the next. The verb decides in its
    // masked section: from there on a handler that enters is told nothing
    // and claims nothing.
    using Tx = GpdmaV1TxEngine<WatchedGpdma, 1, 0>;
    static constexpr uint32_t never = ~0u;
    static uint32_t sections;   // taken before the verb, or `never` outside it
    static uint32_t late;
    static uint32_t claimed;
    static uint32_t errors;   // a channel enabled again over its ended block says one (16.4.17)
    static uint32_t told;
    static uint32_t moved;
    uint32_t by_handler = 0;
    uint32_t by_verb = 0;
    for (uint32_t delay = 0; delay < 360u; ++delay) {
        machine({.access = 1 + delay % 5u, .latency = delay % 3u});
        loop.configure(32, true, false);
        SimBus::handler(SimGpdma::line(1, 0), [] {
            const uint8_t f = Tx::service();
            errors += (f & Tx::flag_error) != 0u ? 1u : 0u;
            if ((f & Tx::flag_complete) != 0u) {
                const uint16_t n = Tx::complete();
                told += n != 0u ? 1u : 0u;
                moved += n;
                if (sections != never && WatchedGpdma::Guard::taken != sections) {
                    late += n != 0u ? 1u : 0u;
                    claimed += Tx::claim() ? 1u : 0u;
                }
            }
        });
        Tx::arm(SimDesk::Loop::out(), SimDesk::Loop::out_request);
        errors = 0;
        told = 0;
        moved = 0;
        late = 0;
        claimed = 0;
        sections = never;
        const uint32_t faults = Tx::faults();
        REQUIRE(Tx::start(std::span<const uint8_t>(from, 8)));
        pass(delay);
        const bool was_busy = Tx::busy();
        const bool stopping = delay % 2u == 0u;
        bool gave_up = false;
        sections = WatchedGpdma::Guard::taken;
        if (stopping) {
            Tx::stop();
        } else {
            gave_up = Tx::abandon();
        }
        sections = never;
        const uint32_t told_by_then = told;
        CHECK(errors == 0u);
        CHECK(late == 0u);
        CHECK(claimed == 0u);
        const uint32_t counted = Tx::faults() - faults;
        CHECK_FALSE(Tx::busy());
        CHECK_FALSE(Channel<1, 0>::enabled());
        CHECK(counted == (gave_up ? 1u : 0u));
        CHECK(told + counted <= 1u);
        CHECK((stopping || told + counted == 1u));
        CHECK((was_busy || told == 1u));
        CHECK(moved == 8u * told);
        (told != 0u ? by_handler : by_verb) += 1u;
        pass(200);
        CHECK(told == told_by_then);   // nothing of it comes later
        REQUIRE(Tx::claim());
        CHECK(Tx::in_flight() == 0u);   // nor is its length counted again
        Tx::unclaim();
        REQUIRE(Tx::start(std::span<const uint8_t>(from, 3)));
        CHECK(comes([] { return !Tx::busy(); }));
        CHECK(told == told_by_then + 1u);
        no_breach();
    }
    CHECK(by_handler > 0u);
    CHECK(by_verb > 0u);

    // An engine with no block, stopped, and a handler of something else
    // that would start one: refused from the decision to the stop's end.
    using Other = Channel<2, 3>;
    static uint32_t asked;
    asked = 0;
    for (uint32_t delay = 0; delay < 40u; ++delay) {
        machine({.access = 1 + delay % 3u});
        Tx::arm(SimDesk::Loop::out(), SimDesk::Loop::out_request);
        claimed = 0;
        sections = never;
        SimBus::handler(Other::irq(), [] {
            Other::clear(DmaFlag::all);
            if (sections != never && WatchedGpdma::Guard::taken != sections) {
                asked += 1u;
                claimed += Tx::claim() ? 1u : 0u;
            }
        });
        GpdmaV1<SimGpdma, 2>::init();
        REQUIRE(Other::load({.source = SimGpdma::address(from), .destination = SimGpdma::address(to), .bytes = 16}));
        Other::regs().CCR = Ccr::tcie;
        SimGpdma::Interrupts::enable(Other::irq());
        Other::enable();
        pass(delay);
        sections = WatchedGpdma::Guard::taken;
        Tx::stop();
        sections = never;
        CHECK(claimed == 0u);
        CHECK_FALSE(Tx::busy());
        no_breach();
    }
    CHECK(asked > 0u);
}

TEST_CASE("a receive run given up under a handler that chains the next, whichever access the end falls on") {
    // The run may end between any two accesses of stop() and abandon(), and
    // its handler start the next one. From the verb's first store to its last
    // that start is refused, so the channel stands still when the verb is
    // back. A handler that gives the run up itself, before it starts the next,
    // does not reopen the engine under the verb it interrupted.
    static uint32_t chained;
    static uint32_t refused;
    static bool gives_up;
    uint32_t cut = 0;
    uint32_t met = 0;
    for (uint32_t delay = 0; delay < 1500u; ++delay) {
        machine({.access = 1 + delay % 5u, .latency = delay % 3u});
        loop.configure(32, true, true);
        SimBus::handler(SimGpdma::line(1, 1), [] {
            if ((Rx::service() & Rx::flag_complete) != 0u) {
                if (gives_up) {
                    (void)Rx::abandon();
                }
                (Rx::start(std::span<uint8_t>(to, 4)) ? chained : refused) += 1u;
            }
        });
        Rx::arm(SimDesk::Loop::in(), SimDesk::Loop::in_request);
        Tx::arm(SimDesk::Loop::out(), SimDesk::Loop::out_request, Level::high, SimGpdmaIrq::none);
        chained = 0;
        refused = 0;
        gives_up = delay % 4u >= 2u;
        REQUIRE(Rx::start(std::span<uint8_t>(to, 4)));
        REQUIRE(Tx::start(std::span<const uint8_t>(from, 200)));
        pass(delay);
        const uint32_t faults = Rx::faults();
        const uint32_t seen = chained;
        const uint32_t turned_away = refused;
        if (delay % 2u == 0u) {
            Rx::stop();
        } else {
            CHECK(Rx::abandon());
            CHECK(Rx::faults() > faults);
        }
        INFO("after " << delay << " cycles");
        CHECK_FALSE(Channel<1, 1>::enabled());
        CHECK(Rx::capacity() == 0u);
        CHECK(Rx::taken() == 0u);
        cut += refused == turned_away ? 1u : 0u;
        met += refused != turned_away ? 1u : 0u;
        CHECK(chained <= seen + 1u);   // one that came before the verb's first store
        // Nothing starts it behind the verb, and the program's own start does.
        const uint32_t then = chained;
        pass(300);
        CHECK(chained == then);
        CHECK_FALSE(Channel<1, 1>::enabled());
        CHECK(Rx::start(std::span<uint8_t>(to + 64, 4)));
        no_breach();
    }
    CHECK(cut > 0u);
    CHECK(met > 0u);
    MESSAGE("runs that ended inside the verb, their handler's start refused: " << met << " of 1500");
}

TEST_CASE("a channel that does not stop: reset() gives up after its turns, and says so") {
    machine({.access = 1}, {.settle = 1'000'000});
    using Ch = Channel<1, 4>;
    Big::arm(Level::low_weight_mid);
    REQUIRE(Big::copy(to, from, 4096u));
    const uint64_t t0 = SimBus::now();
    CHECK_FALSE(Ch::reset(100));
    // Two loads a turn, and the three accesses before and after them.
    CHECK(SimBus::now() - t0 >= 200u);
    CHECK(SimBus::now() - t0 <= 210u);
    CHECK((Ch::control() & Ccr::susp.mask) != 0u);
    CHECK(Big::busy());
    CHECK_FALSE(Big::copy(to, from, 4u));
    no_breach();
    const uint32_t f0 = Big::faults();
    CHECK_FALSE(Big::abandon());   // at the default limit: 200 000 turns, under the million it would take
    CHECK(Big::faults() == f0);
    pass(1'100'000);
    CHECK(Big::abandon());
    CHECK(Big::faults() == f0 + 1u);
    // Rings and tables start only on a channel that stopped.
    SimDesk::Loop::begin(false, false);
    static uint8_t ring[8];
    Rx::arm(SimDesk::Loop::in(), SimDesk::Loop::in_request, ring);
    REQUIRE(Rx::start());
    CHECK_FALSE(Rx::start());
    Play::arm(SimDesk::Loop::out(), SimDesk::Loop::out_request);
    REQUIRE(Play::start(std::span<const uint8_t>(from, 6)));
    CHECK_FALSE(Play::start(std::span<const uint8_t>(from, 6)));
    no_breach();
}

TEST_CASE("the driver opens a closed gate and leaves an open one's channels running") {
    machine();
    GpdmaV1<SimGpdma, 1>::init();
    Big::arm();
    REQUIRE(Big::copy(to, from, 4096u));
    GpdmaV1<SimGpdma, 1>::init();
    Tx::arm(SimDesk::Loop::out(), SimDesk::Loop::out_request);
    CHECK(Big::busy());
    CHECK(comes([] { return !Big::busy(); }));
    CHECK(std::equal(from, from + 4096, to));
    no_breach();
}

// ---- the model held against the manual, where no engine takes it ----------------------

namespace {

/// Channel 7 of controller 1 programmed by hand, with a software request.
void by_hand(uint32_t tr1, uint32_t bytes, uint32_t s, uint32_t d, uint32_t llr = 0, uint32_t lbar = 0) {
    auto& r = Channel<1, 7>::regs();
    r.CTR1 = tr1;
    r.CTR2 = Ctr2::swreq.mask;
    r.CBR1 = bytes;
    r.CSAR = s;
    r.CDAR = d;
    r.CLBAR = lbar;
    r.CLLR = llr;
}
uint32_t converted(uint32_t tr1, uint32_t bytes) {
    alignas(4) static uint32_t in;
    alignas(4) static uint32_t out;
    in = 0x8182'8384u;
    out = 0;
    by_hand(tr1 | Ctr1::sinc.mask | Ctr1::dinc.mask, bytes, bus(&in), bus(&out));
    Channel<1, 7>::enable();
    CHECK(comes([] { return !Channel<1, 7>::enabled(); }));
    CHECK((Channel<1, 7>::flags() & DmaFlag::error) == 0u);
    return out;
}

} // namespace

TEST_CASE("the model: data handling between two widths (table 148)") {
    machine();
    GpdmaV1<SimGpdma, 1>::init();
    constexpr uint32_t byte_to_word = Ctr1::ddw_log2.of(2);
    constexpr uint32_t half_to_word = Ctr1::sdw_log2.of(1) | Ctr1::ddw_log2.of(2);
    constexpr uint32_t word_to_byte = Ctr1::sdw_log2.of(2);
    constexpr uint32_t word_to_half = Ctr1::sdw_log2.of(2) | Ctr1::ddw_log2.of(1);
    CHECK(converted(byte_to_word, 1) == 0x0000'0084u);
    CHECK(converted(byte_to_word | Ctr1::pam.of(1), 1) == 0xFFFF'FF84u);
    CHECK(converted(byte_to_word | Ctr1::pam.of(2), 4) == 0x8182'8384u);
    CHECK(converted(half_to_word, 2) == 0x0000'8384u);
    CHECK(converted(word_to_byte, 4) == 0x84u);
    CHECK(converted(word_to_byte | Ctr1::pam.of(1), 4) == 0x81u);
    CHECK(converted(word_to_byte | Ctr1::pam.of(2), 4) == 0x8182'8384u);
    CHECK(converted(word_to_half, 4) == 0x8384u);
    CHECK(converted(word_to_half | Ctr1::pam.of(1), 4) == 0x8182u);
    constexpr uint32_t words = Ctr1::sdw_log2.of(2) | Ctr1::ddw_log2.of(2);
    CHECK(converted(words | Ctr1::sbx.mask, 4) == 0x8183'8284u);
    CHECK(converted(words | Ctr1::dbx.mask, 4) == 0x8281'8483u);
    CHECK(converted(words | Ctr1::dhx.mask, 4) == 0x8384'8182u);
    no_breach();
}

TEST_CASE("the model: a linked list of three items, its events, and one item an enable") {
    using Ch = Channel<1, 7>;
    constexpr uint32_t words = Ctr1::sdw_log2.of(2) | Ctr1::sinc.mask | Ctr1::ddw_log2.of(2) | Ctr1::dinc.mask;
    struct Item {
        uint32_t br1, sar, dar, llr;
    };
    alignas(64) static Item items[2];
    constexpr uint32_t all = Cllr::ub1.mask | Cllr::usa.mask | Cllr::uda.mask | Cllr::ull.mask;
    const uint32_t la = Cllr::la.mask;
    items[0] = {64, bus(from + 1000), bus(to + 100), all | (bus(&items[1]) & la)};
    items[1] = {32, bus(from + 2000), bus(to + 200), 0};
    const auto list = [&](uint32_t tcem, uint32_t cr) {
        machine();
        GpdmaV1<SimGpdma, 1>::init();
        by_hand(words, 16, bus(from), bus(to), all | (bus(&items[0]) & la), bus(items) & Regs::Clbar::lba.mask);
        Ch::regs().CTR2 = Ctr2::swreq.mask | Ctr2::tcem.of(tcem);
        Ch::regs().CCR = cr | Ccr::en;
    };
    const auto done = [](uint32_t at, uint32_t source, uint32_t n) { return std::equal(from + source, from + source + n, to + at); };
    for (const uint32_t tcem : {0u, 3u}) {
        list(tcem, 0);
        // The first block over: its end is an event at the block's level alone.
        REQUIRE(comes([] { return Ch::destination() >= bus(to + 100); }));
        CHECK(((Ch::flags() & DmaFlag::complete) != 0u) == (tcem == 0u));
        REQUIRE(comes([] { return !Ch::enabled(); }));
        CHECK((Ch::flags() & DmaFlag::complete) != 0u);
        CHECK((done(0, 0, 16) && done(100, 1000, 64) && done(200, 2000, 32)));
        CHECK((to[16] == 0xEE && to[99] == 0xEE && to[164] == 0xEE && to[232] == 0xEE));
        CHECK(Ch::regs().CLLR == 0u);
        no_breach();
    }
    list(0, Ccr::lsm);
    REQUIRE(comes([] { return !Ch::enabled(); }));
    CHECK((done(0, 0, 16) && to[100] == 0xEE));
    CHECK(Ch::source() == bus(from + 1000));   // the next item is loaded
    Ch::enable();
    REQUIRE(comes([] { return !Ch::enabled(); }));
    CHECK((done(100, 1000, 64) && to[200] == 0xEE));
    no_breach();
    // An item that loads a size of nothing is a setting error (16.4.17), and a
    // first one written so is not: its list says the rest (16.4.6).
    items[0].br1 = 0;
    list(0, 0);
    REQUIRE(comes([] { return !Ch::enabled(); }));
    CHECK((Ch::flags() & DmaFlag::error) == Regs::Csr::usef.mask);
    CHECK((done(0, 0, 16) && to[100] == 0xEE && to[200] == 0xEE));
    items[0].br1 = 64;
    machine();
    GpdmaV1<SimGpdma, 1>::init();
    by_hand(words, 0, bus(from), bus(to), all | (bus(&items[0]) & la), bus(items) & Regs::Clbar::lba.mask);
    Ch::enable();
    REQUIRE(comes([] { return !Ch::enabled(); }));
    CHECK((Ch::flags() & DmaFlag::error) == 0u);
    CHECK((to[0] == 0xEE && done(100, 1000, 64) && done(200, 2000, 32)));
    no_breach();
}

TEST_CASE("the model tells of what the manual forbids") {
    using Ch = Channel<1, 7>;
    constexpr uint32_t bytes = Ctr1::sinc.mask | Ctr1::dinc.mask;
    const auto running = [&] {
        machine({.access = 1}, {.settle = 50});
        GpdmaV1<SimGpdma, 1>::init();
        by_hand(bytes, 4096, bus(from), bus(to));
        Ch::enable();
        (void)SimBus::take_breaches();
    };
    machine();
    (void)Ch::status();
    CHECK(one_breach("clock gate closed"));
    running();
    Ch::regs().CSAR = bus(to);
    CHECK(one_breach("CSAR"));
    running();
    Ch::regs().CCR = Ccr::reset.mask;
    CHECK(one_breach("neither suspended nor idle"));
    CHECK(Ch::enabled());
    running();
    Ch::regs().CCR = Ccr::susp.mask;
    Ch::regs().CCR = 0;
    CHECK(one_breach("before its suspension was complete"));
    running();
    CHECK(Ch::reset());
    no_breach();
    Ch::enable();
    CHECK(one_breach("not written again"));
    running();
    CHECK(Ch::reset());
    by_hand(bytes, 4, bus(hole), bus(to));
    Ch::enable();
    CHECK(comes([] { return !Ch::enabled(); }));
    by_hand(bytes, 4, bus(from), bus(to));
    Ch::enable();
    CHECK(one_breach("with no reset"));
    // A link error leaves the whole register file to write, reset or not.
    machine();
    GpdmaV1<SimGpdma, 1>::init();
    by_hand(bytes, 4, bus(from), bus(to), Cllr::uda | (bus(hole) & Cllr::la), bus(hole) & Regs::Clbar::lba.mask);
    Ch::enable();
    CHECK(comes([] { return !Ch::enabled(); }));
    CHECK((Ch::flags() & DmaFlag::error) == Regs::Csr::ulef.mask);
    CHECK(Ch::reset());
    no_breach();
    Ch::regs().CBR1 = 4;
    Ch::regs().CSAR = bus(from);
    Ch::regs().CDAR = bus(to);
    Ch::regs().CLLR = 0;
    Ch::enable();
    CHECK(one_breach("not written again"));
    // One request, two channels.
    machine();
    SimDesk::Loop::begin(false, false);
    Tx::arm(SimDesk::Loop::out(), SimDesk::Loop::out_request);
    Play::arm(SimDesk::Loop::out(), SimDesk::Loop::out_request);
    REQUIRE(Tx::start(std::span<const uint8_t>(from, 4)));
    no_breach();
    REQUIRE(Play::start(std::span<const uint8_t>(from, 4)));
    CHECK(one_breach("another enabled channel selects"));
}
