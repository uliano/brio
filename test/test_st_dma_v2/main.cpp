// The suite of ST's DMA controller, version 2 (test/st/dma_v2_suite.hpp), on
// the block's model (brio/host/sim_dma_v2.hpp): the letters a board runs, on
// a chip of two controllers whose requester sits on one or on the other,
// under cores from one that reads a register in a cycle to one that takes two
// hundred. A letter must pass on all of them, and the driver must break no
// rule of the manual on the way: the model lists each one broken
// (SimBus::breaches()).

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include <algorithm>
#include <array>
#include <span>
#include <string>
#include <vector>

#include "host/sim_dma_v2.hpp"
#include "../st/dma_v2_suite.hpp"
#include "../st/sim_bench.hpp"
#include "../st/sim_echo_device.hpp"

using namespace brio;

namespace {

/// The requester on two cells of the chip.
template <DmaV2Cell tx_at, DmaV2Cell rx_at>
struct SimStreamPort {
    static constexpr DmaV2Cell tx_cell = tx_at;
    static constexpr DmaV2Cell rx_cell = rx_at;
    static constexpr uint32_t shortest_bit = 16;

    /// After SimDmaV2Chip::reset().
    static void attach() {
        echo_.power_on(10u * shortest_bit);
        SimBus::attach(echo_, &echo_.block, sizeof echo_.block);
        SimDmaV2Chip::model<tx_at.controller>().request(tx_at.stream, tx_at.channel, {&SimEcho::asks_tx, nullptr, &echo_});
        SimDmaV2Chip::model<rx_at.controller>().request(rx_at.stream, rx_at.channel, {&SimEcho::asks_rx, nullptr, &echo_});
    }
    static bool open(uint32_t bit) {
        echo_.power_on(10u * bit);
        return true;
    }
    static void close() { echo_.block.CR = 0; }
    static volatile void* tx() { return &echo_.block.DR; }
    static volatile void* rx() { return &echo_.block.DR; }
    static void ask_tx(bool on) { ask(SimEcho::dmat, on); }
    static void ask_rx(bool on) { ask(SimEcho::dmar, on); }
    static bool sent() { return (echo_.block.SR & SimEcho::tc) != 0u; }
    static bool overrun() { return (echo_.block.SR & SimEcho::ore) != 0u; }
    static void drain() {
        (void)static_cast<uint32_t>(echo_.block.DR);
        echo_.block.SR = 0;
    }

private:
    static void ask(uint32_t bit, bool on) {
        echo_.block.CR = on ? (echo_.block.CR | bit) : (echo_.block.CR & ~bit);
    }
    static inline SimEcho echo_{};
};

template <typename P>
struct SimDesk {
    using Chip = SimDmaV2Chip;
    using Clock = SimClock<64'000'000>;
    static constexpr Clock clock{};
    using Port = P;
    static volatile void* reserved() { return reinterpret_cast<volatile void*>(SimAddresses::hole); }

    static uint32_t cycles() { return static_cast<uint32_t>(SimBus::now()); }
    static void idle() { SimBus::idle(); }
    static void clear_pending(uint8_t line) { SimBus::clear_pending(line); }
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

    using Console = SimConsole;
    static inline SimBench bench{};
};

/// The requester beside the copies' streams, and on the other controller, the
/// receive stream's number above the transmit one's and below it.
using Port = SimStreamPort<DmaV2Cell{2, 6, 5}, DmaV2Cell{2, 1, 5}>;
using FarPort = SimStreamPort<DmaV2Cell{1, 3, 4}, DmaV2Cell{1, 5, 4}>;

template <typename P>
void power(const SimPace& pace, const SimDmaPace& dma, void (*body)()) {
    SimDmaV2Chip::reset(pace, dma);
    P::attach();
    for (uint8_t s = 0; s < 8u; ++s) {
        SimBus::handler(SimDmaV2Chip::dma_irq<1>(s), body);
        SimBus::handler(SimDmaV2Chip::dma_irq<2>(s), body);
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
    {"the same, another seed", {.access = 8, .jitter = 3, .latency = 6, .seed = 1234567}, {.beat = 4, .jitter = 3}},
    {"slow", {.access = 24, .jitter = 12, .latency = 40, .seed = 5}, {.beat = 4}},
    {"slower than a frame", {.access = 200, .jitter = 50, .seed = 3}, {.beat = 4}},
};

std::string joined(const std::vector<std::string>& lines) {
    std::string all;
    for (const std::string& l : lines) {
        all += "  " + l + "\n";
    }
    return all;
}

template <typename D>
void judge(const SimLetter& l, const std::string& name) {
    const SimScore s = D::bench.run(l);
    INFO(name << "\n" << s.text);
    CHECK(s.fail == 0u);
    CHECK(s.pass + s.skipped > 0u);
    const auto broken = SimBus::take_breaches();
    INFO("breaches:\n" << joined(broken));
    CHECK(broken.empty());
}

template <typename P>
const std::vector<SimLetter>& letters() {
    using D = SimDesk<P>;
    if (D::bench.letters().empty()) {
        DmaV2Suite<D>::letters();
    }
    return D::bench.letters();
}

/// Every letter on every core, each from power-on.
template <typename P>
void every_letter() {
    for (const SimLetter& l : letters<P>()) {
        for (const Core& core : cores) {
            power<P>(core.pace, core.dma, &DmaV2Suite<SimDesk<P>>::isr);
            judge<SimDesk<P>>(l, std::string("[") + l.key + "] " + l.title + ", on a core: " + core.name);
        }
    }
}

} // namespace

TEST_CASE("the suite of the DMA, version 2, on the model") { every_letter<Port>(); }
TEST_CASE("the same, the requester on the controller that copies no memory") { every_letter<FarPort>(); }

TEST_CASE("the letters in any order, on a machine never reset") {
    using D = SimDesk<Port>;
    const Core& core = cores[1];
    power<Port>(core.pace, core.dma, &DmaV2Suite<D>::isr);
    const auto& all = letters<Port>();
    for (const SimLetter& l : all) {
        judge<D>(l, std::string("first round, ") + l.key);
    }
    for (auto l = all.rbegin(); l != all.rend(); ++l) {
        judge<D>(*l, std::string("backwards, ") + l->key);
    }
    for (const SimLetter& l : all) {
        judge<D>(l, std::string("twice, ") + l.key);
        judge<D>(l, std::string("twice, ") + l.key);
    }
}

// =============================================================================
// What only a simulator can stage: an interrupt at every instant of a verb
// =============================================================================

namespace {

using Tx = DmaV2TxEngine<SimDmaV2Chip, 2, 6, 5>;
using TxSt = DmaV2Stream<SimDmaV2Chip, 2, 6>;
using Rx = DmaV2RxEngine<SimDmaV2Chip, 2, 1, 5>;
using RxSt = DmaV2Stream<SimDmaV2Chip, 2, 1>;
using Copy = DmaV2CopyEngine<SimDmaV2Chip, 2, 4>;
using CopySt = DmaV2Stream<SimDmaV2Chip, 2, 4>;
using One = DmaV2Stream<SimDmaV2Chip, 2, 0>;
using Cr = DmaV2Regs::Cr;

unsigned ends = 0;
unsigned items = 0;
unsigned chained = 0;
bool chain = false;
alignas(16) std::array<uint8_t, 64> out, in, other;

void prepare(void (*body)(), const SimPace& pace = {.access = 3}, const SimDmaPace& dma = {.beat = 2}) {
    power<Port>(pace, dma, body);
    ends = 0;
    items = 0;
    chained = 0;
    chain = false;
    for (size_t i = 0; i < out.size(); ++i) {
        out[i] = static_cast<uint8_t>(i * 29u + 3u);
        in[i] = other[i] = 0;
    }
    // What a test before this one left in the engines, and none of it counted.
    DmaV2<SimDmaV2Chip, 2>::init();
    Tx::stop();
    Rx::stop();
    Copy::arm();
    Tx::clear_faults();
    Rx::clear_faults();
}
/// A handler that starts the next block at the end of one, by the claim and
/// by the mark, as a transport's does.
void tx_body() {
    if ((Tx::service() & Tx::flag_complete) == 0u) {
        return;
    }
    const uint16_t n = Tx::complete();
    ends += n != 0u;
    items += n;
    if (chain) {
        chain = false;
        const std::span<const uint8_t> next(out.data() + 8, 5);
        chained += Tx::start(next) || Tx::start_claimed(next);
    }
}
void rx_body() {
    if ((Rx::service() & Rx::flag_complete) != 0u) {
        ++ends;
        if (chain) {
            chain = false;
            chained += Rx::start(std::span<uint8_t>(other).first(5)) || Rx::start_discard(other.data(), 5);
        }
    }
}
void open_port(bool transmit, bool receive) {
    Port::open(16);
    Port::ask_rx(receive);
    Port::ask_tx(transmit);
}

/// A block of three bytes ends some two frames after it began: every instant
/// from the start to well past it.
constexpr uint32_t instants = 420;

} // namespace

TEST_CASE("the transmit engine's abandon() against the end, at every instant: one end each") {
    unsigned given_up = 0;
    for (const bool chaining : {false, true}) {
        for (uint32_t at = 0; at < instants; ++at) {
            prepare(&tx_body);
            Tx::arm(Port::tx());
            open_port(true, false);
            REQUIRE(Tx::start(std::span<const uint8_t>(out).first(3)));
            chain = chaining;
            SimBus::advance(at);
            const bool taken = Tx::abandon();
            chain = false;
            given_up += taken;
            CHECK_MESSAGE(Tx::faults() == (taken ? 1u : 0u), "at ", at);
            if (chained == 0u) {
                CHECK_MESSAGE(ends + (taken ? 1u : 0u) == 1u, "at ", at);
                CHECK(items == (taken ? 0u : 3u));
                CHECK(!Tx::busy());
                CHECK(!TxSt::enabled());
            }
            const unsigned before = ends;
            SimBus::advance(1'500);
            CHECK_MESSAGE(!Tx::busy(), "at ", at);
            // Nothing pended fires late, and a block chained and not given up
            // came to its end.
            CHECK(ends - before <= chained);
            CHECK(ends + (taken ? 1u : 0u) == 1u + chained);
            CHECK(joined(SimBus::take_breaches()) == "");
        }
    }
    CHECK(given_up > 0u);
    CHECK(given_up < 2u * instants);
}

TEST_CASE("the transmit engine's stop() and arm() against the end, at every instant: stopped when they return") {
    for (const bool binding : {false, true}) {
        for (const bool chaining : {false, true}) {
            for (uint32_t at = 0; at < instants; ++at) {
                prepare(&tx_body);
                Tx::arm(Port::tx());
                open_port(true, false);
                REQUIRE(Tx::start(std::span<const uint8_t>(out).first(3)));
                chain = chaining;
                SimBus::advance(at);
                if (binding) {
                    Tx::arm(Port::tx(), SimDmaPriority::low);
                } else {
                    Tx::stop();
                }
                chain = false;
                CHECK_MESSAGE((!Tx::busy() && !TxSt::enabled() && Tx::faults() == 0u && Tx::in_flight() == 0u), "at ", at);
                const unsigned after = ends;
                SimBus::advance(600);
                CHECK(ends == after);
                CHECK_MESSAGE(!TxSt::enabled(), "at ", at);
                // The engine is whole: the next block runs to its end.
                ends = 0;
                REQUIRE(Tx::start(std::span<const uint8_t>(out).first(2)));
                SimBus::advance(600);
                CHECK(ends == 1u);
                CHECK(joined(SimBus::take_breaches()) == "");
            }
        }
    }
}

TEST_CASE("the receive engine's verbs against the end, at every instant: stopped when they return") {
    enum class Verb { stop, abandon, arm, ring };
    for (const Verb verb : {Verb::stop, Verb::abandon, Verb::arm, Verb::ring}) {
        unsigned met = 0;
        for (uint32_t at = 0; at < 800u; ++at) {
            prepare([] {
                tx_body();
                rx_body();
            });
            Rx::arm(Port::rx());
            Tx::arm(Port::tx());
            open_port(true, true);
            REQUIRE(Rx::start(std::span<uint8_t>(in).first(3)));
            REQUIRE(Tx::start(std::span<const uint8_t>(out).first(16)));
            SimBus::advance(at);
            chain = ends < 2u;   // for the receiver's end, whichever comes first
            const unsigned before = ends;
            bool ok = true;
            switch (verb) {
                case Verb::stop: Rx::stop(); break;
                case Verb::abandon: ok = Rx::abandon() && Rx::faults() == 1u; break;
                case Verb::arm: Rx::arm(Port::rx()); break;
                case Verb::ring: ok = Rx::arm(Port::rx(), std::span<uint8_t>(in)); break;
            }
            met += ends != before;
            chain = false;
            SimBus::advance(20);
            if (verb == Verb::ring) {
                CHECK_MESSAGE((ok && RxSt::enabled() && RxSt::circular() && Rx::laps() == 0u), "at ", at);
            } else {
                CHECK_MESSAGE((ok && Rx::idle() && Rx::capacity() == 0u && Rx::take() == 0u), "at ", at);
                // And whole: the next run is taken.
                CHECK(Rx::start(std::span<uint8_t>(in).first(2)));
            }
            Rx::stop();
            CHECK(joined(SimBus::take_breaches()) == "");
        }
        CHECK(met > 0u);
    }
}

TEST_CASE("the copy's abandon() against the end, and its verbs in a handler: one end each") {
    // Another stream's end interrupts, and its handler does one of these to the copy.
    enum class Act { nothing, asks, gives_up, starts };
    static Act act;
    static unsigned by_handler;
    static bool restarted;
    unsigned given_up = 0;
    unsigned restarts = 0;
    unsigned given_up_inside = 0;
    unsigned rounds = 0;
    // Off sixteen bytes, so in single accesses: the other stream gets its turns.
    const std::span<uint8_t> to(in.data() + 1, 20);
    const uint8_t* const from = out.data() + 1;
    const auto copied = [&] { return std::equal(to.begin(), to.end(), from); };
    for (const Act what : {Act::nothing, Act::asks, Act::gives_up, Act::starts}) {
        // The second bus is slow enough for the handler to come in while the
        // copy's stream has not stopped yet.
        for (const auto& [other_block, beat] : {std::pair{uint16_t{4}, uint8_t{2}}, std::pair{uint16_t{16}, uint8_t{2}},
                                                std::pair{uint16_t{24}, uint8_t{2}}, std::pair{uint16_t{2}, uint8_t{40}}}) {
            for (uint32_t at = 0; at < (beat == 2u ? 160u : 500u); ++at) {
                act = what;
                by_handler = 0;
                restarted = false;
                prepare([] {
                    if ((One::isr() & DmaFlag::complete) == 0u) {
                        return;
                    }
                    switch (act) {
                        case Act::nothing: break;
                        case Act::asks: (void)Copy::busy(); break;
                        case Act::gives_up: by_handler += Copy::abandon(); break;
                        case Act::starts:
                            restarted = !Copy::busy() && Copy::copy(in.data() + 1, static_cast<const uint8_t*>(out.data() + 1), 20);
                            break;
                    }
                }, {.access = 3}, {.beat = beat});
                ++rounds;
                const uint32_t faults = Copy::faults();
                REQUIRE(One::prepare({.peripheral = out.data(), .memory = other.data(), .count = other_block,
                                      .config = {.direction = DmaDirection::memory_to_memory,
                                                 .priority = SimDmaPriority::very_high,
                                                 .use_fifo = true}}));
                One::arm(DmaFlag::complete, true);
                SimBus::enable(One::irq());
                REQUIRE(Copy::copy(to.data(), from, 20));
                REQUIRE(One::trigger());
                SimBus::advance(at);
                const bool taken = Copy::abandon();
                if (!restarted) {
                    CHECK(!Copy::busy());
                    CHECK(!CopySt::enabled());
                }
                SimBus::advance(200u * beat);
                given_up += taken;
                restarts += restarted;
                given_up_inside += by_handler;
                CHECK_MESSAGE(Copy::faults() - faults == by_handler + (taken ? 1u : 0u), "at ", at);
                CHECK(by_handler + (taken ? 1u : 0u) <= 1u);
                CHECK(!Copy::busy());
                CHECK((taken || by_handler != 0u || copied()));
                CHECK(Copy::copy(to.data(), from, 20));
                SimBus::advance(200u * beat);
                CHECK(!Copy::busy());
                CHECK(copied());
                CHECK(joined(SimBus::take_breaches()) == "");
            }
        }
    }
    CHECK(given_up > 0u);
    CHECK(given_up < rounds);
    CHECK(restarts > 0u);
    CHECK(given_up_inside > 0u);
}

TEST_CASE("the copy's start, its verbs in a handler at every instant of it: the block runs as the engine's, or not at all") {
    static bool gives_up;
    static unsigned taken;
    unsigned inside = 0;
    for (const bool giving_up : {false, true}) {
        for (uint32_t at = 0; at < 120u; ++at) {
            prepare([] {
                if ((One::isr() & DmaFlag::complete) != 0u) {
                    taken += gives_up ? Copy::abandon() : !Copy::busy();
                    ++ends;
                }
            });
            // A first block over and its end taken: its flags stand.
            REQUIRE(Copy::copy(other.data(), static_cast<const uint8_t*>(out.data()), 4));
            while (Copy::busy()) {
                SimBus::idle();
            }
            const uint32_t faults = Copy::faults();
            REQUIRE(One::prepare({.peripheral = out.data(), .memory = other.data(), .count = 4,
                                  .config = {.direction = DmaDirection::memory_to_memory,
                                             .priority = SimDmaPriority::very_high,
                                             .use_fifo = true}}));
            One::arm(DmaFlag::complete, true);
            SimBus::enable(One::irq());
            gives_up = giving_up;
            taken = 0;
            REQUIRE(One::trigger());
            SimBus::advance(at);
            const unsigned before = ends;
            REQUIRE(Copy::copy(in.data() + 1, static_cast<const uint8_t*>(out.data() + 1), 40));
            inside += before == 0u && ends != 0u;
            // Forty bytes take longer than the verb: nothing has ended the
            // block but the handler, and it says so.
            if (giving_up) {
                CHECK_MESSAGE(Copy::faults() - faults == taken, "at ", at);
            }
            {
                SimDmaV2Chip::Guard guard;
                CHECK_MESSAGE(Copy::busy() == CopySt::enabled(), "at ", at);
            }
            SimBus::advance(600);
            CHECK(!Copy::busy());
            CHECK(joined(SimBus::take_breaches()) == "");
        }
    }
    CHECK(inside > 0u);
}

TEST_CASE("load() over a block that interrupts, at every instant: the end of the one it stops is not reported") {
    unsigned stopped = 0;
    for (uint32_t at = 0; at < 200u; ++at) {
        prepare([] {
            const uint32_t f = One::isr();
            ends += (f & DmaFlag::complete) != 0u;
        });
        const auto block = [](uint16_t count, uint8_t* to) {
            return DmaV2Transfer<SimDmaPriority>{.peripheral = out.data(), .memory = to, .count = count,
                                                 .config = {.direction = DmaDirection::memory_to_memory,
                                                            .peripheral_increment = true,
                                                            .use_fifo = true}};
        };
        REQUIRE(One::prepare(block(32, in.data())));
        One::arm(DmaFlag::complete, true);
        SimBus::enable(One::irq());
        REQUIRE(One::trigger());
        SimBus::advance(at);
        REQUIRE(One::load(block(8, other.data())));
        const bool whole = std::equal(in.begin(), in.begin() + 32, out.begin());
        stopped += !whole;
        SimBus::advance(600);
        // A first block that ended by itself may be reported or not; one that
        // was stopped is not.
        CHECK_MESSAGE((ends == 1u || (whole && ends == 2u)), "at ", at);
        CHECK(One::armed() == DmaFlag::complete);
        CHECK(joined(SimBus::take_breaches()) == "");
    }
    CHECK(stopped > 0u);
}

TEST_CASE("a copy ended by an error, asked for by the program and by a handler at every instant: one fault") {
    for (const uint16_t other_block : {uint16_t{8}, uint16_t{16}, uint16_t{24}}) {
        for (uint32_t lead = 0; lead < 90u; ++lead) {
            prepare([] {
                if ((One::isr() & DmaFlag::complete) != 0u) {
                    (void)Copy::busy();
                }
            });
            const uint32_t faults = Copy::faults();
            REQUIRE(One::prepare({.peripheral = out.data(), .memory = other.data(), .count = other_block,
                                  .config = {.direction = DmaDirection::memory_to_memory, .use_fifo = true}}));
            One::arm(DmaFlag::complete, true);
            SimBus::enable(One::irq());
            REQUIRE(One::trigger());
            SimBus::advance(lead);
            REQUIRE(Copy::copy(in.data(), reinterpret_cast<const uint8_t*>(SimAddresses::hole), 4));
            while (Copy::busy()) {
            }
            SimBus::advance(100);
            CHECK_MESSAGE(Copy::faults() - faults == 1u, "at ", lead);
        }
    }
}

TEST_CASE("a verb inside another: a handler's stop() under the program's, at every instant") {
    enum class Outer { tx_abandon, tx_stop, tx_arm, rx_abandon, rx_stop, rx_arm };
    for (const Outer outer : {Outer::tx_abandon, Outer::tx_stop, Outer::tx_arm, Outer::rx_abandon, Outer::rx_stop, Outer::rx_arm}) {
        unsigned inside = 0;
        for (uint32_t at = 0; at < 90u; ++at) {
            static bool in_verb;
            static unsigned nested;
            static bool transmitter;
            static bool counted;
            in_verb = false;
            nested = 0;
            counted = false;
            transmitter = outer == Outer::tx_abandon || outer == Outer::tx_stop || outer == Outer::tx_arm;
            // Another stream's end is what interrupts; the start it then asks
            // for must be refused, the verb under it not being over.
            prepare([] {
                if ((One::isr() & DmaFlag::complete) != 0u && in_verb) {
                    ++nested;
                    Tx::stop();
                    counted |= Tx::abandon();   // stop() left it no block
                    Rx::stop();
                    (void)Rx::abandon();
                    // Refused under the verb; before its first store taken,
                    // and stopped by it.
                    if (transmitter) {
                        (void)Tx::start(std::span<const uint8_t>(out).first(3));
                    } else {
                        (void)Rx::start(std::span<uint8_t>(in).first(3));
                    }
                }
            });
            Tx::arm(Port::tx());
            Rx::arm(Port::rx());
            open_port(false, false);
            REQUIRE(Tx::start(std::span<const uint8_t>(out).first(3)));
            REQUIRE(Rx::start(std::span<uint8_t>(in).first(3)));
            REQUIRE(One::prepare({.peripheral = out.data(), .memory = other.data(), .count = 16,
                                  .config = {.direction = DmaDirection::memory_to_memory, .use_fifo = true}}));
            One::arm(DmaFlag::complete, true);
            SimBus::enable(One::irq());
            REQUIRE(One::trigger());
            SimBus::advance(at);
            in_verb = true;
            switch (outer) {
                case Outer::tx_abandon: (void)Tx::abandon(); break;
                case Outer::tx_stop: Tx::stop(); break;
                case Outer::tx_arm: Tx::arm(Port::tx()); break;
                case Outer::rx_abandon: (void)Rx::abandon(); break;
                case Outer::rx_stop: Rx::stop(); break;
                case Outer::rx_arm: Rx::arm(Port::rx()); break;
            }
            in_verb = false;
            inside += nested;
            CHECK_FALSE_MESSAGE(counted, "at ", at);
            CHECK_FALSE_MESSAGE((transmitter ? Tx::busy() || TxSt::enabled() : RxSt::enabled()), "at ", at);
            Tx::stop();
            Rx::stop();
            CHECK((!Tx::busy() && Rx::idle()));
            CHECK_MESSAGE(Tx::start(std::span<const uint8_t>(out).first(3)), "at ", at);
            CHECK_MESSAGE(Rx::start(std::span<uint8_t>(in).first(3)), "at ", at);
            Tx::stop();
            Rx::stop();
            CHECK(joined(SimBus::take_breaches()) == "");
        }
        CHECK(inside > 0u);
    }
}

TEST_CASE("arm() over a block bound to no interrupt, whose end stands: the new binding meets no old flag") {
    prepare(&tx_body);
    Tx::arm(Port::tx(), SimDmaPriority::high, SimDmaV2Irq::none);
    open_port(true, false);
    REQUIRE(Tx::start(std::span<const uint8_t>(out).first(3)));
    SimBus::advance(600);
    CHECK((Tx::busy() && ends == 0u));
    CHECK_FALSE(SimBus::enabled(TxSt::irq()));
    Rx::arm(Port::rx());
    CHECK(SimBus::enabled(RxSt::irq()));
    Rx::arm(Port::rx(), SimDmaPriority::high, SimDmaV2Irq::none);
    CHECK_FALSE(SimBus::enabled(RxSt::irq()));
    Tx::arm(Port::tx());
    SimBus::enable(CopySt::irq());
    Copy::arm();
    CHECK_FALSE(SimBus::enabled(CopySt::irq()));   // its end is asked for, never told
    SimBus::advance(100);
    CHECK(ends == 0u);
    CHECK((SimBus::entries(TxSt::irq()) == 0u && SimBus::enabled(TxSt::irq())));
    REQUIRE(Tx::start(std::span<const uint8_t>(out).first(3)));
    SimBus::advance(600);
    CHECK(ends == 1u);
    CHECK(joined(SimBus::take_breaches()) == "");
}

TEST_CASE("DmaStream's arm() and stop() over a handler that writes the same register, at every instant: neither is lost") {
    static bool in_verb;
    static unsigned inside;
    inside = 0;
    for (const bool stopping : {false, true})
    for (uint32_t at = 0; at < 120u; ++at) {
        in_verb = false;
        prepare([] {
            if ((CopySt::isr() & DmaFlag::complete) != 0u && in_verb) {
                ++inside;
                One::arm(DmaFlag::half, true);
                (void)One::configure({.channel = 3});
            }
        });
        REQUIRE(CopySt::prepare({.peripheral = out.data(), .memory = in.data(), .count = 16,
                                 .config = {.direction = DmaDirection::memory_to_memory, .use_fifo = true}}));
        CopySt::arm(DmaFlag::complete, true);
        SimBus::enable(CopySt::irq());
        REQUIRE(CopySt::trigger());
        SimBus::advance(at);
        in_verb = true;
        const unsigned before = inside;
        if (stopping) {
            One::stop();
        } else {
            One::arm(DmaFlag::complete, true);
        }
        in_verb = false;
        CHECK_MESSAGE(One::channel() == (inside != before ? 3u : 0u), "at ", at);
        if (stopping) {
            continue;
        }
        CHECK_MESSAGE(One::armed() == (DmaFlag::complete | (inside != before ? DmaFlag::half : 0u)), "at ", at);
        CHECK(joined(SimBus::take_breaches()) == "");
    }
    CHECK(inside > 0u);
}

TEST_CASE("DmaStream::stop() against the end, at every instant: nothing standing after it") {
    for (uint32_t at = 0; at < 120u; ++at) {
        prepare([] { ends += (One::isr() & DmaFlag::complete) != 0u; });
        REQUIRE(One::prepare({.peripheral = out.data(), .memory = in.data(), .count = 16,
                              .config = {.direction = DmaDirection::memory_to_memory, .use_fifo = true}}));
        One::arm(DmaFlag::all, true);
        SimBus::enable(One::irq());
        REQUIRE(One::trigger());
        SimBus::advance(at);
        One::stop();
        CHECK_MESSAGE((!One::enabled() && One::flags() == 0u && One::armed() == 0u), "at ", at);
        const unsigned before = ends;
        SimBus::advance(200);
        CHECK(ends == before);
        CHECK(One::flags() == 0u);
        CHECK(joined(SimBus::take_breaches()) == "");
    }
}

TEST_CASE("a stream whose bus does not answer: the wait ends, and a start refuses") {
    prepare(&tx_body);
    Tx::arm(Port::tx());
    open_port(true, false);
    SimDmaV2Chip::dma_pace({.beat = 100'000});
    REQUIRE(One::load({.peripheral = out.data(), .memory = in.data(), .count = 16,
                       .config = {.direction = DmaDirection::memory_to_memory, .use_fifo = true}}));
    SimBus::advance(20);
    CHECK_FALSE(One::abort(10));
    CHECK(One::enabled());
    CHECK_FALSE(One::configure({}));
    // EN set behind the engine's back stands for a stop that gave up.
    TxSt::regs().NDTR = 4;
    TxSt::regs().CR = TxSt::regs().CR | Cr::en;
    SimBus::advance(20);
    CHECK_FALSE(Tx::start(std::span<const uint8_t>(out).first(3)));
    CHECK_FALSE(Tx::busy());
    (void)SimBus::take_breaches();   // the enable by hand gave no address
}

TEST_CASE("what the interrupts are masked for: a register's change, and an end's taking") {
    constexpr uint32_t access = 10;
    prepare(&tx_body, {.access = access});
    Tx::arm(Port::tx());
    Rx::arm(Port::rx());
    open_port(true, true);
    REQUIRE(Tx::start(std::span<const uint8_t>(out).first(16)));
    REQUIRE(Tx::abandon());
    REQUIRE(Tx::start(std::span<const uint8_t>(out).first(16)));
    Tx::stop();
    REQUIRE(Rx::start(std::span<uint8_t>(in).first(16)));
    REQUIRE(Rx::abandon());
    REQUIRE(Copy::copy(in.data(), static_cast<const uint8_t*>(out.data()), 60));
    REQUIRE(Copy::abandon());
    One::arm(DmaFlag::complete, true);
    CHECK(SimBus::masked_most() <= 2u * access);
}

TEST_CASE("a block's start: one read of SxCR before the stores, five at most, and none after EN") {
    prepare(&tx_body);
    Tx::arm(Port::tx());
    open_port(false, false);
    uint64_t before = SimBus::accesses();
    REQUIRE(Tx::start(std::span<const uint8_t>(out).first(4)));
    CHECK(SimBus::accesses() - before == 6u);   // SxCR read and, its beat new, written
    Tx::stop();
    REQUIRE(Tx::start(std::span<const uint8_t>(out).first(4)));
    Port::ask_tx(true);
    SimBus::advance(1'000);
    REQUIRE_FALSE(Tx::busy());
    before = SimBus::accesses();
    REQUIRE(Tx::start(std::span<const uint8_t>(out).first(4)));
    CHECK(SimBus::accesses() - before == 5u);
    CHECK(joined(SimBus::take_breaches()) == "");
}

TEST_CASE("the copy engine's bursts: sixteen bytes each, at a port on sixteen bytes") {
    const SimDmaV2& dma = SimDmaV2Chip::model<2>();
    prepare([] {});
    const auto run = [&](size_t to, size_t from) {
        REQUIRE(Copy::copy(in.data() + to, static_cast<const uint8_t*>(out.data()) + from, 36));
        SimBus::advance(2'000);
        REQUIRE_FALSE(Copy::busy());
        return dma.accesses(4);
    };
    auto a = run(0, 0);
    CHECK((a.peripheral_bursts == 2u && a.peripheral_singles == 4u && a.memory_bursts == 2u && a.memory_singles == 4u));
    a = run(3, 16);
    CHECK((a.peripheral_bursts == 2u && a.memory_bursts == 0u && a.memory_singles == 36u));
    a = run(16, 1);
    CHECK((a.peripheral_bursts == 0u && a.peripheral_singles == 36u && a.memory_bursts == 2u));
    CHECK(joined(SimBus::take_breaches()) == "");
}

// =============================================================================
// The model itself: what no board's requester does, and the rules it lists
// =============================================================================

TEST_CASE("the peripheral ends the block: the count it reached, and what the FIFO held in memory") {
    static unsigned served;
    prepare([] {});
    static uint8_t source = 0x5A;
    served = 0;
    SimDmaV2Chip::model<2>().request(3, 4, {[](const void*) { return served < 7u; }, [](void*) { ++served; }, &served, nullptr,
                                            [](const void*) { return served == 7u; }});
    using Card = DmaV2Stream<SimDmaV2Chip, 2, 3>;
    REQUIRE(Card::load({.peripheral = &source, .memory = in.data(), .count = 0,
                        .config = {.channel = 4, .peripheral_flow_control = true, .use_fifo = true,
                                   .fifo_threshold = DmaFifoThreshold::full}}));
    SimBus::advance(400);
    CHECK(Card::flag(DmaFlag::complete));
    CHECK_FALSE(Card::enabled());
    CHECK(Card::progress(dma_flow_control_count).done == 7u);
    CHECK((in[6] == 0x5Au && in[7] == 0u));
    CHECK(joined(SimBus::take_breaches()) == "");
}

TEST_CASE("an item that finds the one before it waiting: the direct mode's error, reported when armed") {
    static bool asks;
    asks = true;
    static uint8_t source = 1;
    static uint32_t seen;
    seen = 0;
    prepare([] { seen |= One::isr(); }, {.access = 3}, {.beat = 20});
    SimDmaV2Chip::model<2>().request(0, 1, {[](const void*) { return asks; }, nullptr, &asks});
    REQUIRE(One::prepare({.peripheral = &source, .memory = in.data(), .count = 8,
                          .config = {.channel = 1, .memory_increment = false}}));
    One::arm(DmaFlag::direct_mode_error, true);
    SimBus::enable(One::irq());
    REQUIRE(One::trigger());
    SimBus::advance(2'000);
    CHECK(seen == DmaFlag::direct_mode_error);
    CHECK(One::flag(DmaFlag::complete));   // it does not stop the stream (10.3.18)
}

TEST_CASE("the model reports the rules broken by hand") {
    prepare([] {});
    auto& r = One::regs();
    const auto broken = [] { return !SimBus::take_breaches().empty(); };
    const auto down = [&] {
        r.CR = 0;
        SimBus::advance(50);
        One::clear(DmaFlag::all);
        r.NDTR = 8;
        r.PAR = SimDmaV2Chip::dma_address(out.data());
        r.M0AR = SimDmaV2Chip::dma_address(in.data());
        r.M1AR = SimDmaV2Chip::dma_address(other.data());
        r.FCR = 0;
        (void)SimBus::take_breaches();
    };
    const auto enabled_with = [&](uint32_t cr, uint32_t fcr = 0) {
        r.FCR = fcr;
        r.CR = cr | Cr::en;
        SimBus::advance(4);
        return broken();
    };
    constexpr uint32_t fifo = DmaV2Regs::Fcr::dmdis | 3u;
    constexpr uint32_t copy = Cr::dir.of(2) | Cr::pinc | Cr::minc;

    DmaV2<SimDmaV2Chip, 2>::bus_clock(false);
    (void)static_cast<uint32_t>(r.CR);
    CHECK(broken());
    DmaV2<SimDmaV2Chip, 2>::bus_clock(true);
    down();
    CHECK_FALSE(enabled_with(Cr::minc));
    r.NDTR = 4;
    CHECK(broken());
    r.M0AR = SimDmaV2Chip::dma_address(other.data());
    CHECK(broken());
    r.M1AR = 0;
    CHECK(broken());
    r.CR = Cr::minc | Cr::en | Cr::pinc;
    CHECK(broken());
    r.FCR = fifo;
    CHECK(broken());
    CHECK(static_cast<uint32_t>(r.NDTR) == 8u);
    r.CR = Cr::minc;
    SimBus::advance(50);
    CHECK_FALSE(broken());
    CHECK((One::flag(DmaFlag::complete) && !One::enabled()));
    CHECK(enabled_with(Cr::minc));   // the flag stands, the count was not written
    down();
    r.CR = Cr::minc | Cr::en;
    (void)static_cast<uint32_t>(r.CR);
    CHECK(broken());   // read at once
    down();
    CHECK_FALSE(enabled_with(copy, fifo));
    down();
    CHECK(enabled_with(copy));   // direct mode
    down();
    CHECK(enabled_with(copy | Cr::circ, fifo));
    down();
    CHECK(enabled_with(Cr::minc | Cr::pfctrl | Cr::circ));
    down();
    CHECK(enabled_with(Cr::minc | Cr::psize.of(3)));
    down();
    CHECK(enabled_with(Cr::minc | Cr::msize.of(1)));
    down();
    r.M0AR = SimDmaV2Chip::dma_address(in.data() + 1);
    CHECK(enabled_with(Cr::minc | Cr::msize.of(1) | Cr::psize.of(1)));
    down();
    r.NDTR = 3;
    CHECK(enabled_with(Cr::minc | Cr::msize.of(2), fifo));
    down();
    r.NDTR = 6;
    CHECK(enabled_with(Cr::minc | Cr::circ | Cr::mburst.of(1), fifo));
    down();
    // The peripheral's burst in a circular block: beats times bytes (10.3.8).
    constexpr uint32_t halves = Cr::minc | Cr::circ | Cr::psize.of(1) | Cr::msize.of(1);
    r.NDTR = 12;
    CHECK(enabled_with(halves | Cr::pburst.of(1), fifo));
    down();
    CHECK_FALSE(enabled_with(halves | Cr::pburst.of(1), fifo));
    down();
    r.NDTR = 7;
    CHECK_FALSE(enabled_with(halves, fifo));
    down();
    // PBURST in direct mode, no stream enabled (10.5.5).
    r.CR = Cr::pburst.of(3) | Cr::mburst.of(3);
    CHECK(static_cast<uint32_t>(r.CR) == Cr::mburst.of(3));
    r.FCR = fifo;
    r.CR = Cr::pburst.of(3) | Cr::mburst.of(3);
    CHECK(static_cast<uint32_t>(r.CR) == (Cr::pburst.of(3) | Cr::mburst.of(3)));
    r.FCR = 0;
    CHECK(static_cast<uint32_t>(r.CR) == Cr::mburst.of(3));
    down();
    CHECK(enabled_with(Cr::minc | Cr::pburst.of(3) | Cr::psize.of(1) | Cr::msize.of(1), fifo));
    down();
    alignas(1024) static std::array<uint8_t, 2048> wide;
    r.M0AR = SimDmaV2Chip::dma_address(wide.data() + 1024 - 8);
    r.NDTR = 16;
    r.FCR = fifo;
    r.CR = copy | Cr::mburst.of(3) | Cr::en;
    SimBus::advance(400);
    CHECK(broken());   // a burst across the boundary
    down();
}
