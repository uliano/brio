// The suite of the CH32's I2C (test/wch/i2c_v1_suite.hpp) on the block's model
// (brio/host/sim_wch_i2c_v1.hpp): the letters a board runs, on the three forms the
// block has - the CH32V00x's, the CH32X035's, the CH32V203's and CH32V303's with
// two instances - under cores from one that polls a register in a cycle to one that
// takes thirty. A letter must pass on all of them, and the driver must break no rule
// of the manuals on the way: the model lists each one broken (SimBus::breaches()).
//
// The machine runs it once more with wires as slow as a board's jumpers on a pad's
// own pull-up, with no engines, with each answer the manuals leave open turned the
// other way, and as a board does: every letter after another, forwards and
// backwards, no reset between.
//
// After the suite, what no board can stage: a channel starved for as long as the
// test likes, a wait the clock refuses, a START that never comes out, an interrupt
// that comes late, a lot of the chip without the block.

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include <algorithm>
#include <array>
#include <string>
#include <vector>

#include "../wch/sim_i2c_desk.hpp"

using namespace brio;

namespace {

using V00x = SimWchI2cDesk<SimWchI2cPart::v00x>;
using X035 = SimWchI2cDesk<SimWchI2cPart::x035>;
using V303 = SimWchI2cPairDesk;

template <typename Desk>
const std::vector<SimLetter>& letters() {
    if (Desk::bench.letters().empty()) {
        WchI2cV1Suite<Desk>::letters();
    }
    return Desk::bench.letters();
}

/// An answer the manuals leave open, turned on every instance.
using Turn = void (*)(SimI2cV1::Choices&);
template <typename Desk>
void turned(Turn turn) {
    if (turn != nullptr) {
        turn(Desk::Chip::template model<1>().choices);
        if constexpr (Desk::Chip::large) {
            turn(Desk::Chip::template model<2>().choices);
        }
    }
}

/// On the cores from `first` to `last`.
template <typename Desk>
void whole_suite(size_t first, size_t last, Turn turn = nullptr, bool slow = false) {
    for (const SimLetter& l : letters<Desk>()) {
        for (size_t i = first; i <= last; ++i) {
            const SimI2cCore& core = sim_i2c_cores[i];
            const std::string name = std::string("[") + l.key + "] " + l.title + ", on a core: " + core.name;
            SUBCASE(name.c_str()) {
                Desk::template power<WchI2cV1Suite<Desk>>(core.pace, core.dma, slow);
                turned<Desk>(turn);
                (void)sim_i2c_exact<Desk>(l);
            }
        }
    }
}
/// As a board runs them: twice over, then twice backwards, on one machine whose
/// console takes a board's time.
template <typename Desk>
void in_a_row(const SimI2cCore& core) {
    const std::vector<SimLetter> once = letters<Desk>();
    std::vector<SimLetter> row;
    for (int again = 0; again < 2; ++again) {
        row.insert(row.end(), once.begin(), once.end());
    }
    for (int again = 0; again < 2; ++again) {
        row.insert(row.end(), once.rbegin(), once.rend());
    }
    Desk::template power<WchI2cV1Suite<Desk>>(core.pace, core.dma);
    SimConsole::take_time(Desk::Clock::hz);
    char before = '-';
    for (const SimLetter& l : row) {
        CAPTURE(before);
        (void)sim_i2c_exact<Desk>(l);
        before = l.key;
    }
    SimConsole::take_no_time();
}

} // namespace

TEST_CASE("the suite on the CH32V00x's block") { whole_suite<V00x>(0, 3); }
TEST_CASE("the suite on the CH32X035's block") { whole_suite<X035>(0, 3); }
TEST_CASE("the suite on the CH32V203's and the CH32V303's block") { whole_suite<V303>(0, 3); }
TEST_CASE("the suite on wires one pad's pull-up raises") {
    SUBCASE("CH32V00x") { whole_suite<V00x>(1, 1, nullptr, true); }
    SUBCASE("CH32X035") { whole_suite<X035>(3, 3, nullptr, true); }
}
TEST_CASE("the letters one after another, forwards twice and backwards twice") {
    SUBCASE("CH32V00x") { in_a_row<V00x>(sim_i2c_cores[1]); }
    SUBCASE("CH32X035") { in_a_row<X035>(sim_i2c_cores[3]); }
    SUBCASE("CH32V303") { in_a_row<V303>(sim_i2c_cores[2]); }
}
TEST_CASE("the suite on a desk with no engines: the letters that need one say so") {
    using Desk = SimWchI2cPlainDesk<SimWchI2cPart::x035>;
    std::string keys;
    unsigned skipped = 0;
    for (const SimLetter& l : letters<Desk>()) {
        keys += l.key;
        if (l.key == 'd' || l.key == 'r') {
            Desk::power<WchI2cV1Suite<Desk>>(sim_i2c_cores[1].pace);
            skipped += sim_i2c_exact<Desk>(l).skipped;
        }
    }
    CHECK(keys == "abcdefghijklnopqr");
    CHECK(skipped == 1u);
}

// Each answer the manuals leave open, or give otherwise than the silicon measured,
// the other way round.
TEST_CASE("the suite where a byte moves between DATAR and the shifter at once") {
    whole_suite<V303>(1, 1, [](SimI2cV1::Choices& c) { c.moves_late = false; });
}
TEST_CASE("the suite where a STOP clears ADD10 and an empty DATAR") {
    whole_suite<V303>(1, 1, [](SimI2cV1::Choices& c) { c.header_stands = c.empty_stands = false; });
}
TEST_CASE("the suite where an address matches with ACK clear") {
    whole_suite<V00x>(1, 1, [](SimI2cV1::Choices& c) { c.deaf_matches = true; });
}
TEST_CASE("the suite where a target is told the STOP behind a byte it refused") {
    whole_suite<V303>(1, 1, [](SimI2cV1::Choices& c) { c.stop_after_refusal = true; });
}

// =============================================================================
// What only a simulator can stage
// =============================================================================

namespace {

using Chip = V303::Chip;
using Dma = Chip::Dma;
using Flag = WchI2cV1Flag;
using Enable = WchI2cV1Enable;
using Ctlr1 = WchI2cV1Regs::Ctlr1;
using Ctlr2 = WchI2cV1Regs::Ctlr2;
using Speed = WchI2cV1Speed;
constexpr auto near_pins = Chip::pads(1, 0);
constexpr auto far_pins = Chip::pads(2, 0);
using H = WchI2cV1<Chip, 1>;
using P = WchI2cV1<Chip, 2>;
using Host = WchI2cV1Host<Chip, 1, near_pins>;
using DmaHost = WchI2cV1Host<Chip, 1, near_pins, V303::Tx, V303::Rx>;
using Client = WchI2cV1Client<Chip, 2, far_pins>;
/// Core cycles in one bit at 100 kHz.
constexpr uint32_t bit = V303::Clock::hz / 100'000u;
constexpr uint8_t at = 0x33;
constexpr uint8_t h_event = Chip::event_irq<1>(), h_error = Chip::error_irq<1>();
constexpr uint8_t p_event = Chip::event_irq<2>(), p_error = Chip::error_irq<2>();
constexpr uint8_t tx_channel = Chip::dma_tx_channel<1>(), rx_channel = Chip::dma_rx_channel<1>();
constexpr uint8_t tx_line = Dma::first_line + tx_channel - 1u, rx_line = Dma::first_line + rx_channel - 1u;
constexpr uint32_t all_enables = Enable::event | Enable::buffer | Enable::error | Enable::dma | Enable::dma_last;

unsigned ends = 0;
uint32_t settle = 200u * bit;
std::vector<uint8_t> heard;
unsigned stops = 0;
unsigned closes = 0;   // the refusal that ends a read
uint8_t given = 0;
int all_bytes = -1;   // from 0 on, what the client answers instead of there()
std::array<uint8_t, 64> out, in;

constexpr uint8_t there(uint8_t i) { return static_cast<uint8_t>(0x91u + 37u * i); }

/// A client that hears everything and answers there(0), there(1), ...
void serve(WchI2cV1ClientEvent e) {
    switch (e) {
        case WchI2cV1ClientEvent::addressed: given = 0; break;
        case WchI2cV1ClientEvent::byte_received: heard.push_back(Client::take()); break;
        case WchI2cV1ClientEvent::byte_wanted:
            Client::give(all_bytes < 0 ? there(given) : static_cast<uint8_t>(all_bytes));
            ++given;
            break;
        case WchI2cV1ClientEvent::nacked: ++closes; (void)Client::flush(); break;
        case WchI2cV1ClientEvent::stop: ++stops; break;
        default: break;
    }
}

/// The machine at time zero, both ends up, the host `Task`; the vectors count what
/// they are told.
template <typename Task>
void link(const SimPace& pace, const SimDmaPace& dma = {.beat = 2}) {
    Chip::reset(pace, dma);
    SimPads::join(near_pins.scl.name(), far_pins.scl.name());
    SimPads::join(near_pins.sda.name(), far_pins.sda.name());
    SimPads::lean(near_pins.scl.name(), SimPull::up);
    SimPads::lean(near_pins.sda.name(), SimPull::up);
    SimBus::handler(h_event, [] { ends += Task::isr(); });
    SimBus::handler(h_error, [] { ends += Task::error_isr(); });
    SimBus::handler(p_event, [] { serve(Client::service()); });
    // A line's lateness is its own on this machine; a controller with both pending
    // takes the lower one first.
    SimBus::handler(p_error, [] {
        if (SimBus::raised(p_event)) {
            serve(Client::service());
        }
        serve(Client::error_service());
    });
    SimBus::handler(tx_line, [] { ends += Task::dma_isr(); });
    SimBus::handler(rx_line, [] { ends += Task::dma_isr(); });
    REQUIRE(Task::init(V303::clock));
    REQUIRE(Client::init(V303::clock, {.own = at}));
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
    for (unsigned i = 0; i < 1'200'000u && !cond(); ++i) {
        SimBus::advance(8);
    }
    return cond();
}
bool told() {
    for (unsigned i = 0; i < 150'000u && ends == 0u; ++i) {
        SimBus::advance(32);
    }
    // A second end would show, and the client is as late as the host.
    for (uint32_t i = 0; i < settle; i += 64u) {
        SimBus::advance(64);   // a late line is taken between two advances
    }
    return ends == 1u;
}
template <typename Task>
bool landed(uint8_t tx, uint8_t rx) {
    bool ok = heard.size() == tx && in[rx] == 0xEEu;
    for (uint8_t i = 0; ok && i < tx; ++i) {
        ok = heard[i] == out[i];
    }
    for (uint8_t i = 0; ok && i < rx; ++i) {
        ok = in[i] == there(i);
    }
    return ok;
}
template <typename Task>
bool crosses(uint8_t tx, uint8_t rx, I2cEngine engine) {
    const bool begun = !Task::start(ask<Task>(at, tx, rx, engine));
    return begun && told() && Task::status() == i2c_ok && stops + closes == 1u && landed<Task>(tx, rx);
}
void no_breach() {
    const auto broken = SimBus::take_breaches();
    INFO("breaches:\n" << sim_i2c_lines(broken));
    CHECK(broken.empty());
}
bool runs(uint8_t ch) { return Dma::model<1>().running(ch); }
uint32_t enables() { return H::regs().CTLR2 & all_enables; }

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

} // namespace

TEST_CASE("the interrupts of a request are its events, its bytes and its end, no more") {
    struct Case {
        uint8_t tx, rx;
        unsigned events, channels;
    };
    // SB and ADDR of each address, then: a write's bytes past the two the ADDR entry
    // loads, and BTF; a read's bytes down to three, and two BTFs, or the one entry of
    // a read of one or two. The repeated START behind a written byte costs its TXE
    // from two bytes on.
    link<Host>({.access = 4, .latency = 6});
    for (const Case& c : {Case{0, 0, 2, 0}, Case{1, 0, 3, 0}, Case{2, 0, 3, 0}, Case{9, 0, 10, 0}, Case{0, 1, 3, 0},
                          Case{0, 2, 3, 0}, Case{0, 3, 4, 0}, Case{0, 9, 10, 0}, Case{1, 1, 5, 0}, Case{2, 1, 6, 0},
                          Case{3, 5, 10, 0}}) {
        CAPTURE(c.tx);
        CAPTURE(c.rx);
        const auto before = SimBus::entries(h_event);
        const auto errors = SimBus::entries(h_error);
        CHECK(crosses<Host>(c.tx, c.rx, I2cEngine::interrupt));
        CHECK(SimBus::entries(h_event) - before == c.events);
        CHECK(SimBus::entries(h_error) == errors);
    }
    // With the engines SB, ADDR and a write's BTF, or the TXE the repeated START is
    // asked at, and one end a channel.
    link<DmaHost>({.access = 4, .latency = 6});
    for (const Case& c : {Case{1, 0, 3, 1}, Case{9, 0, 3, 1}, Case{0, 1, 2, 1}, Case{0, 2, 2, 1}, Case{0, 3, 2, 1},
                          Case{0, 9, 2, 1}, Case{3, 5, 5, 2}, Case{3, 2, 5, 2}}) {
        CAPTURE(c.tx);
        CAPTURE(c.rx);
        const auto before = SimBus::entries(h_event);
        const auto channels = SimBus::entries(tx_line) + SimBus::entries(rx_line);
        CHECK(crosses<DmaHost>(c.tx, c.rx, I2cEngine::dma));
        CHECK(SimBus::entries(h_event) - before == c.events);
        CHECK(SimBus::entries(tx_line) + SimBus::entries(rx_line) - channels == c.channels);
        CHECK_FALSE(V303::Tx::busy());
        CHECK_FALSE(runs(tx_channel));
        CHECK_FALSE(runs(rx_channel));
    }
    // The same host asked for the interrupt leaves its channels alone.
    const auto channels = SimBus::entries(tx_line) + SimBus::entries(rx_line);
    CHECK(crosses<DmaHost>(9, 9, I2cEngine::interrupt));
    CHECK(SimBus::entries(tx_line) + SimBus::entries(rx_line) == channels);
    no_breach();
}

TEST_CASE("a channel that fails at any beat, its vector late: one i2c_dma_fault, a STOP, and the next request exact") {
    struct Case {
        uint8_t tx, rx, channel;
        uint32_t good;
    };
    for (const Case& c : {Case{9, 0, tx_channel, 0}, Case{9, 0, tx_channel, 4}, Case{9, 0, tx_channel, 8},
                          Case{4, 4, tx_channel, 1}, Case{0, 9, rx_channel, 0}, Case{0, 9, rx_channel, 4},
                          Case{0, 9, rx_channel, 7}, Case{0, 9, rx_channel, 8}, Case{0, 1, rx_channel, 0},
                          Case{0, 2, rx_channel, 0}, Case{0, 2, rx_channel, 1}, Case{0, 3, rx_channel, 1},
                          Case{4, 4, rx_channel, 2}, Case{4, 1, rx_channel, 0}}) {
        for (const uint32_t latency : {0u, 900u, 9'000u}) {   // up to a byte's time late
            CAPTURE(c.tx);
            CAPTURE(c.rx);
            CAPTURE(c.good);
            CAPTURE(latency);
            link<DmaHost>({.access = 4, .latency = latency});
            Dma::model<1>().fail_after(c.channel, c.good);
            CHECK_FALSE(DmaHost::start(ask<DmaHost>(at, c.tx, c.rx, I2cEngine::dma)));
            CHECK(told());
            CHECK(DmaHost::status() == wch_i2c_v1_dma_fault);
            CHECK(DmaHost::lines_high());
            CHECK_FALSE(H::busy());
            CHECK(stops + closes == 1u);
            CHECK(enables() == Enable::error);
            CHECK_FALSE(runs(tx_channel));
            CHECK_FALSE(runs(rx_channel));
            CHECK_FALSE((Dma::dma_told<1, tx_channel>()));   // or the core would never sleep again
            CHECK_FALSE((Dma::dma_told<1, rx_channel>()));
            CHECK_FALSE(DmaHost::busy());
            CHECK(crosses<DmaHost>(5, 5, I2cEngine::dma));
            CHECK(crosses<DmaHost>(5, 5, I2cEngine::interrupt));
            no_breach();
        }
    }
}

TEST_CASE("a channel's error served anywhere in the bytes behind it: the read still ends with its STOP") {
    // Every quarter of a bit over two bytes and a half, the acknowledges included; the
    // error at the first item, in the middle and at each of the last three, where LAST
    // comes in, and in a read of two, where POS does. A target that sends zeros holds
    // SDA low wherever it is left.
    struct Case {
        uint8_t rx;
        uint32_t good;
    };
    for (const Case& c : {Case{9, 0}, Case{9, 4}, Case{9, 6}, Case{9, 7}, Case{9, 8}, Case{2, 0}, Case{2, 1}}) {
        for (const int value : {0x00, 0x55}) {
            for (uint32_t late = 0; late < 24u * bit; late += bit / 4u) {
                CAPTURE(c.rx);
                CAPTURE(c.good);
                CAPTURE(value);
                CAPTURE(late);
                link<DmaHost>({.access = 4});
                all_bytes = value;
                SimBus::disable(rx_line);
                Dma::model<1>().fail_after(rx_channel, c.good);
                CHECK_FALSE(DmaHost::start(ask<DmaHost>(at, 0, c.rx, I2cEngine::dma)));
                REQUIRE(until([] { return SimBus::raised(rx_line); }));
                SimBus::advance(late + 1u);
                const uint64_t before = SimBus::now();
                SimBus::enable(rx_line);
                REQUIRE(until([] { return ends == 1u; }));
                // The entry's wait is bounded, a bit and a half with the accesses around it;
                // and with two bytes unread, the next one in DATAR at once, there is none.
                const bool full = c.rx == 9u && c.good <= 6u && late > 20u * bit;
                CHECK(SimBus::now() - before < (full ? bit : 2u * bit));
                CHECK(told());
                all_bytes = -1;
                CHECK(DmaHost::status() == wch_i2c_v1_dma_fault);
                CHECK(closes == 1u);
                CHECK(DmaHost::lines_high());
                CHECK_FALSE(H::busy());
                CHECK(crosses<DmaHost>(2, 5, I2cEngine::dma));
                no_breach();
            }
        }
    }
}

TEST_CASE("a channel's error in a write: its entry waits for nothing") {
    link<DmaHost>({.access = 4});
    SimBus::disable(tx_line);
    Dma::model<1>().fail_after(tx_channel, 2);
    CHECK_FALSE(DmaHost::start(ask<DmaHost>(at, 9, 0, I2cEngine::dma)));
    REQUIRE(until([] { return SimBus::raised(tx_line); }));
    const uint64_t before = SimBus::now();
    SimBus::enable(tx_line);
    REQUIRE(until([] { return ends == 1u; }));
    CHECK(SimBus::now() - before < bit);
    CHECK(told());
    CHECK(DmaHost::lines_high());
    no_breach();
}

TEST_CASE("a channel's error and a BTF standing from an earlier byte") {
    // The channel held off over a byte's end leaves BTF up behind it, for its reads of
    // DATAR have no read of STAR1 before them.
    for (const uint32_t good : {3u, 6u, 7u, 8u}) {
        for (uint32_t late = 0; late < 12u * bit; late += bit / 2u) {
            CAPTURE(good);
            CAPTURE(late);
            link<DmaHost>({.access = 4}, {.beat = 8});
            all_bytes = 0;
            CHECK_FALSE(DmaHost::start(ask<DmaHost>(at, 0, 9, I2cEngine::dma)));
            REQUIRE(until([] { return Dma::model<1>().left(rx_channel) == 7u; }));
            Chip::starved = true;
            SimBus::advance(20u * bit);
            Dma::model<1>().fail_after(rx_channel, good - 2u);
            SimBus::disable(rx_line);
            Chip::starved = false;
            REQUIRE(until([] { return SimBus::raised(rx_line); }));
            CHECK((Chip::model<1>().peek(WchI2cV1Regs::Star1::reg) & Flag::byte_done) != 0u);
            SimBus::advance(late + 1u);
            SimBus::enable(rx_line);
            CHECK(told());
            all_bytes = -1;
            CHECK(DmaHost::status() == wch_i2c_v1_dma_fault);
            CHECK(closes == 1u);
            CHECK(DmaHost::lines_high());
            CHECK_FALSE(H::busy());
            CHECK(crosses<DmaHost>(2, 5, I2cEngine::interrupt));
            no_breach();
        }
    }
}

TEST_CASE("a channel's error with no tenure in flight moves nothing") {
    link<DmaHost>({.access = 4});
    CHECK(crosses<DmaHost>(3, 3, I2cEngine::dma));
    const uint32_t c1 = H::regs().CTLR1;
    const uint32_t c2 = H::regs().CTLR2;
    const auto before = SimBus::entries(rx_line);
    // The host's own channel, asked by somebody else for a moment.
    Dma::wire(rx_channel, [](const void*) { return true; }, nullptr);
    CHECK(V303::Rx::start(std::span<uint8_t>(const_cast<uint8_t*>(V303::nowhere()), 4)));
    SimBus::advance(2'000);
    CHECK(SimBus::entries(rx_line) - before == 1u);
    CHECK(H::regs().CTLR1 == c1);
    CHECK(H::regs().CTLR2 == c2);
    CHECK(DmaHost::status() == i2c_ok);
    CHECK(ends == 1u);
}

TEST_CASE("a bus error inside a DMA block: the tenure ends with both channels disabled") {
    for (const uint8_t rx : {uint8_t{0}, uint8_t{9}}) {
        CAPTURE(rx);
        link<DmaHost>({.access = 4});
        Chip::model<1>().choices.stray_bus_error = true;
        CHECK_FALSE(DmaHost::start(ask<DmaHost>(at, rx == 0u ? 9 : 0, rx, I2cEngine::dma)));
        CHECK(told());
        CHECK(DmaHost::status() == i2c_bus_error);
        CHECK_FALSE(runs(tx_channel));
        CHECK_FALSE(runs(rx_channel));
        CHECK(enables() == Enable::error);
        Client::release();   // cut inside a byte
        REQUIRE(Client::init(V303::clock, {.own = at}));
        CHECK(DmaHost::recover());
        CHECK(crosses<DmaHost>(4, 4, I2cEngine::dma));
        SimBus::take_breaches();
    }
}

TEST_CASE("a bus error inside a read: the byte in flight is refused, and the wire comes free") {
    // Each bit of four bytes of a read of nine, and of a read of one. What no order of
    // the STOP mends is an error beside the acknowledge, already given: the target goes
    // on with a zero, and the program's recover() and unstick() free the wire.
    for (const I2cEngine engine : {I2cEngine::interrupt, I2cEngine::dma}) {
        for (const uint8_t rx : {uint8_t{9}, uint8_t{1}}) {
            unsigned held = 0, seen = 0;
            for (uint32_t when = 11; when < (rx == 1u ? 20u : 47u); ++when) {
                CAPTURE(rx);
                CAPTURE(when);
                link<DmaHost>({.access = 4});
                all_bytes = 0;
                CHECK_FALSE(DmaHost::start(ask<DmaHost>(at, 0, rx, engine)));
                SimBus::advance(when * bit + bit / 3u);
                Chip::model<1>().choices.stray_bus_error = true;
                CHECK(told());
                Chip::model<1>().choices.stray_bus_error = false;
                all_bytes = -1;
                if (DmaHost::status() != i2c_bus_error) {
                    continue;
                }
                ++seen;
                no_breach();
                if (!DmaHost::lines_high()) {
                    ++held;
                    CHECK(DmaHost::recover());
                    CHECK(DmaHost::unstick() <= 9u);
                    CHECK(DmaHost::recover());
                    P::pe_cycle();   // the far end keeps a byte nobody took
                }
                CHECK(DmaHost::lines_high());
                CHECK(crosses<DmaHost>(2, 5, engine));
                no_breach();
            }
            CHECK(seen >= (rx == 1u ? 5u : 30u));
            CHECK(held <= (rx == 1u ? 0u : 4u));   // one a byte, its acknowledge bit
        }
    }
}

TEST_CASE("a channel held off costs time and no byte, wherever it is held") {
    struct Case {
        uint8_t tx, rx;
        uint8_t left;   ///< transfers of the read, or of the write, left when it begins
    };
    // A read of three or more held at the one next to last asks the target for a byte
    // past the end (the driver's opening comment): its bytes are exact all the same.
    // A write held further from its end is the next case's, whose far end needs no core.
    for (const Case& c : {Case{0, 1, 1}, Case{0, 2, 2}, Case{0, 2, 1}, Case{0, 3, 3}, Case{0, 3, 2}, Case{0, 3, 1},
                          Case{0, 8, 5}, Case{0, 8, 2}, Case{0, 8, 1}, Case{6, 0, 6}, Case{6, 0, 1},
                          Case{1, 0, 1}, Case{3, 3, 1}}) {
        CAPTURE(c.tx);
        CAPTURE(c.rx);
        CAPTURE(c.left);
        link<DmaHost>({.access = 4}, {.beat = 8});
        const auto before = SimBus::entries(h_event);
        const uint8_t channel = c.rx != 0u ? rx_channel : tx_channel;
        Chip::starved = c.left == c.tx + c.rx;   // from its first transfer
        CHECK_FALSE(DmaHost::start(ask<DmaHost>(at, c.tx, c.rx, I2cEngine::dma)));
        for (uint32_t i = 0; i < 100u * bit && !(runs(channel) && Dma::model<1>().left(channel) == c.left); ++i) {
            SimBus::advance(1);
        }
        REQUIRE(runs(channel));
        Chip::starved = true;
        SimBus::advance(40u * bit);
        const auto held = SimBus::entries(h_event);
        CHECK(ends == 0u);
        Chip::starved = false;
        CHECK(told());
        CHECK(DmaHost::status() == i2c_ok);
        CHECK(stops + closes == 1u);
        CHECK(landed<DmaHost>(c.tx, c.rx));
        // The wait is nobody's interrupt.
        CHECK(held - before == (c.tx != 0u && c.rx != 0u ? 5u : 2u));
        CHECK(enables() == Enable::error);
        CHECK(crosses<DmaHost>(3, 3, I2cEngine::dma));
        no_breach();
    }
}

TEST_CASE("a channel that never serves: no vector entered for ever, and recover() is the way back") {
    for (const uint8_t rx : {uint8_t{0}, uint8_t{1}, uint8_t{2}, uint8_t{6}}) {
        CAPTURE(rx);
        link<DmaHost>({.access = 4});
        Chip::starved = true;
        CHECK_FALSE(DmaHost::start(ask<DmaHost>(at, rx == 0u ? 6 : 0, rx, I2cEngine::dma)));
        SimBus::advance(1'000u * bit);
        CHECK(SimBus::entries(h_event) == 2u);
        CHECK(ends == 0u);
        CHECK(DmaHost::busy());
        CHECK(DmaHost::recover());
        CHECK_FALSE(runs(tx_channel));
        CHECK_FALSE(runs(rx_channel));
        Chip::starved = false;
        CHECK(enables() == Enable::error);
        (void)DmaHost::unstick();   // a read's target may hold SDA
        (void)DmaHost::recover();
        P::pe_cycle();
        SimBus::advance(bit);
        SimBus::take_breaches();
        CHECK(crosses<DmaHost>(3, 3, I2cEngine::dma));
        no_breach();
    }
}

TEST_CASE("a write's end served behind its last byte: the byte's own answer, and the read to follow") {
    // The channel's vector so late that BTF is up when it comes: the end is made
    // there, and a last byte refused is told as such.
    for (const uint8_t rx : {uint8_t{0}, uint8_t{3}}) {
        for (const bool refused : {false, true}) {
            CAPTURE(rx);
            CAPTURE(refused);
            link<DmaHost>({.access = 4});
            CHECK_FALSE(DmaHost::start(ask<DmaHost>(at, 4, rx, I2cEngine::dma)));
            REQUIRE(until([] { return runs(tx_channel); }));
            SimBus::disable(tx_line);
            REQUIRE(until([] { return heard.size() == 3u; }));
            if (refused) {
                Client::acknowledge(false);
            }
            SimBus::advance(12u * bit);   // past the last byte's end
            CHECK(ends == (refused ? 1u : 0u));   // its AF is the error vector's, and served
            SimBus::enable(tx_line);
            CHECK(told());
            CHECK(DmaHost::status() == (refused ? i2c_nack_data : i2c_ok));
            CHECK_FALSE(H::busy());
            CHECK(enables() == Enable::error);
            Client::acknowledge(true);
            if (!refused) {
                CHECK(landed<DmaHost>(4, rx));
            }
            CHECK(crosses<DmaHost>(4, 4, I2cEngine::dma));
            no_breach();
        }
    }
}

namespace {

/// A target that needs no core: it acknowledges what it hears from the wires alone, but
/// byte `refused` counted from the address, and holds SCL for good behind byte `holds`.
/// What the end behind a late channel needs, the host's vector having the core.
struct Ear {
    static inline unsigned bytes = 0, bits = 0, starts = 0, stops = 0;
    static inline unsigned refused = 99, holds = 99;
    static inline bool clock = true, data = true;
    static constexpr SimPadName sda{'A', 3}, scl{'A', 4};

    uint32_t read(uint32_t, uint8_t) { return 0; }
    void write(uint32_t, uint32_t, uint8_t) {}
    uint64_t next() const { return at_; }
    void run() {
        at_ = SimBus::now() + 4u;
        const bool c = SimPads::level(near_pins.scl.name());
        const bool d = SimPads::level(near_pins.sda.name());
        if (c && clock && d != data) {
            d ? ++stops : ++starts;
            bits = 0;
            bytes = 0;
        } else if (clock && !c) {
            // The fall behind the START, then one behind each bit.
            if (bits == 8u && bytes != refused) {
                SimPads::drive(sda, false);
            } else if (bits == 9u) {
                SimPads::let_go(sda);
                bits = 0;
                if (bytes++ == holds) {
                    SimPads::drive(scl, false);
                }
            }
            ++bits;
        }
        clock = c;
        data = d;
    }
    static void listen(unsigned refuse, unsigned hold) {
        static Ear ear;
        bytes = bits = starts = stops = 0;
        refused = refuse;
        holds = hold;
        clock = data = true;
        SimPads::join(sda, near_pins.sda.name());
        SimPads::join(scl, near_pins.scl.name());
        SimPads::let_go(sda);
        SimPads::let_go(scl);
        ear.at_ = SimBus::now() + 1u;
        SimBus::attach(ear);
    }

private:
    uint64_t at_ = 0;
};

} // namespace

TEST_CASE("a write behind a late channel: its end waited for in the vector, and the last byte's own answer") {
    // Four bytes, the channel held at the last two: BTF stands from there on, and the
    // block's end comes with both still to go.
    struct Case {
        uint8_t rx;
        unsigned refused, holds;
        uint8_t answer;
        unsigned starts;
    };
    for (const Case& c : {Case{0, 99, 99, i2c_ok, 1}, Case{0, 4, 99, i2c_nack_data, 1}, Case{0, 3, 99, i2c_nack_data, 1},
                          Case{0, 99, 3, wch_i2c_v1_dma_fault, 1}, Case{3, 0, 99, i2c_nack_addr, 2},
                          Case{3, 4, 99, i2c_nack_data, 2}, Case{3, 3, 99, i2c_nack_data, 1},
                          Case{3, 99, 3, wch_i2c_v1_dma_fault, 1}}) {
        for (const uint32_t latency : {0u, 2'000u}) {
            CAPTURE(c.rx);
            CAPTURE(c.refused);
            CAPTURE(c.holds);
            CAPTURE(latency);
            link<DmaHost>({.access = 4}, {.beat = 8});
            Client::release();
            Ear::listen(c.refused == 0u ? 99u : c.refused, c.holds);
            CHECK_FALSE(DmaHost::start(ask<DmaHost>(at, 4, c.rx, I2cEngine::dma)));
            REQUIRE(until([] { return runs(tx_channel) && Dma::model<1>().left(tx_channel) == 2u; }));
            Chip::starved = true;
            SimBus::advance(25u * bit);
            CHECK(Ear::bytes == 3u);
            if (c.refused == 0u) {
                Ear::refused = 0;   // the second address
            }
            Chip::starved = false;
            CHECK(until([] { return ends == 1u; }));
            CHECK(DmaHost::status() == c.answer);
            SimBus::advance(30u * bit);
            CHECK(ends == 1u);
            CHECK(Ear::starts == c.starts);
            if (c.holds == 99u) {
                CHECK(Ear::stops == 1u);
                CHECK_FALSE(H::busy());
            }
            CHECK(enables() == Enable::error);
            CHECK_FALSE(H::flag(H::errors));
            Ear::listen(99, 99);
            CHECK(DmaHost::recover());
            SimBus::advance(3u * bit);
            CHECK_FALSE(DmaHost::start(ask<DmaHost>(at, 5, 0, I2cEngine::dma)));
            CHECK(told());
            CHECK(DmaHost::status() == i2c_ok);
            SimBus::take_breaches();
        }
    }
}

TEST_CASE("a run across 64 KB, written or read: the engine refuses it and the event vector carries it") {
    link<DmaHost>({.access = 4});
    uint8_t* const run = const_cast<uint8_t*>(V303::across()) - 3;
    for (const bool read : {false, true}) {
        CAPTURE(read);
        auto r = ask<DmaHost>(at, read ? 2 : 7, read ? 7 : 0, I2cEngine::dma);
        std::fill_n(run, 8, uint8_t{0});
        if (read) {
            r.rx = lend<Lease::reply>(run);
        } else {
            std::copy_n(out.begin(), 7, run);
            r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(run));
        }
        const auto channels = SimBus::entries(read ? rx_line : tx_line);
        CHECK_FALSE(DmaHost::start(r));
        CHECK(told());
        CHECK(DmaHost::status() == i2c_ok);
        CHECK(SimBus::entries(read ? rx_line : tx_line) == channels);
        bool exact = read ? run[7] == 0u : heard.size() == 7u;
        for (uint8_t i = 0; exact && i < 7u; ++i) {
            exact = read ? run[i] == there(i) : heard[i] == out[i];
        }
        CHECK(exact);
    }
    no_breach();
}

TEST_CASE("an entry of the vectors with nothing due moves nothing, wherever it falls") {
    struct Case {
        uint8_t tx, rx;
        I2cEngine engine;
    };
    for (const Case& c : {Case{0, 0, I2cEngine::interrupt}, Case{3, 0, I2cEngine::interrupt}, Case{2, 1, I2cEngine::interrupt},
                          Case{0, 5, I2cEngine::interrupt}, Case{1, 2, I2cEngine::interrupt}, Case{4, 0, I2cEngine::dma},
                          Case{3, 3, I2cEngine::dma}, Case{1, 1, I2cEngine::dma}}) {
        for (uint32_t offset = 0; offset < 2u * bit; offset += bit / 5u) {
            CAPTURE(c.tx);
            CAPTURE(c.rx);
            CAPTURE(offset);
            link<DmaHost>({.access = 4}, {.beat = 64});
            CHECK_FALSE(DmaHost::start(ask<DmaHost>(at, c.tx, c.rx, c.engine)));
            SimBus::advance(offset + 1u);
            for (unsigned i = 0; i < 100u && ends == 0u; ++i) {
                SimBus::set_pending(h_event);
                SimBus::set_pending(h_error);
                SimBus::set_pending(tx_line);
                SimBus::set_pending(rx_line);
                SimBus::advance(2u * bit);
            }
            CHECK(ends == 1u);
            CHECK(DmaHost::status() == i2c_ok);
            SimBus::advance(5u * bit);
            CHECK(stops + closes == 1u);
            CHECK(landed<DmaHost>(c.tx, c.rx));
            CHECK(crosses<DmaHost>(2, 2, c.engine));
            no_breach();
        }
    }
}

TEST_CASE("a core that takes up to a bit over an access: every end exact") {
    for (const uint32_t access : {1u, 16u, 80u, 240u, 480u, 960u}) {
        CAPTURE(access);
        link<DmaHost>({.access = access});
        for (const uint8_t n : {uint8_t{1}, uint8_t{2}, uint8_t{3}, uint8_t{5}}) {
            CAPTURE(n);
            CHECK(crosses<DmaHost>(0, n, I2cEngine::interrupt));
            CHECK(crosses<DmaHost>(n, 0, I2cEngine::interrupt));
            CHECK(crosses<DmaHost>(n, n, I2cEngine::interrupt));
            CHECK(crosses<DmaHost>(n, n, I2cEngine::dma));
        }
        no_breach();
    }
}

TEST_CASE("DATAR slow to empty into the shifter: the buffer's interrupt takes what the ADDR entry left") {
    link<Host>({.access = 2});
    Chip::model<1>().choices.moving = 250;   // longer than the entry looks for TXE
    for (const uint8_t tx : {uint8_t{1}, uint8_t{2}, uint8_t{3}, uint8_t{6}}) {
        CAPTURE(tx);
        CHECK(crosses<Host>(tx, 0, I2cEngine::interrupt));
        CHECK(crosses<Host>(tx, 2, I2cEngine::interrupt));
    }
    no_breach();
}

TEST_CASE("vectors late by up to two bytes: every status named, no byte lost") {
    for (const uint32_t latency : {0u, 3'000u, 20'000u}) {
        CAPTURE(latency);
        link<Host>({.access = 4, .latency = latency});
        settle = 200u * bit + 12u * latency;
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
        CHECK(crosses<Host>(4, 4, I2cEngine::interrupt));
        no_breach();
    }
    settle = 200u * bit;
}

TEST_CASE("the event vector served before the error's: the refused byte is still the answer") {
    // The two vectors have one level each in an interrupt controller, and a program may
    // give the event's the higher. The error's comes after the tenure, or in the address
    // that ends it, acknowledged this time.
    for (const bool inside : {false, true}) {
        CAPTURE(inside);
        link<Host>({.access = 4});
        CHECK_FALSE(Host::start(ask<Host>(at, 1, 2, I2cEngine::interrupt)));
        SimBus::disable(h_error);
        REQUIRE(until([] { return H::starting() && SimBus::entries(p_event) != 0u; }));
        Client::acknowledge(false);
        if (inside) {
            REQUIRE(until([] { return H::stopping(); }));
            Client::acknowledge(true);
        } else {
            SimBus::advance(20u * bit);
        }
        SimBus::enable(h_error);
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

TEST_CASE("clear_errors(): an error raised at any cycle of it stands") {
    link<Host>({.access = 4});
    static Moment moment;
    SimBus::attach(moment);
    // A START and a STOP out of place: a bus error at a target inside a byte, whose
    // instant a test can choose by its last edge.
    SimPads::join({'A', 1}, near_pins.sda.name());
    SimPads::join({'A', 2}, near_pins.scl.name());
    Client::release();
    SimBus::disable(h_error);
    SimBus::disable(h_event);
    CHECK(H::addresses({.own = 0x7F}));
    const auto edge = [](bool clock, bool level) {
        const SimPadName pad = clock ? SimPadName{'A', 2} : SimPadName{'A', 1};
        level ? SimPads::let_go(pad) : SimPads::drive(pad, false);
        SimBus::advance(bit / 2u);
    };
    constexpr uint32_t ahead = 40;   // the block tells an edge some cycles behind the pad
    for (uint32_t after = 1; after <= ahead + 24u; ++after) {
        CAPTURE(after);
        H::ack(true);
        edge(false, false);   // START, then 0x7F and the write bit, acknowledged
        edge(true, false);
        for (unsigned i = 0; i < 9u; ++i) {
            edge(false, i < 7u || i == 8u);
            edge(true, true);
            edge(true, false);
        }
        REQUIRE(H::flag(Flag::addressed));
        (void)H::clear_addr();
        for (unsigned i = 0; i < 2u; ++i) {
            edge(true, true);
            edge(true, false);
        }
        edge(false, false);
        edge(true, true);
        moment.what = [] { SimPads::let_go({'A', 1}); };   // the STOP
        moment.due = SimBus::now() + after;
        SimBus::advance(ahead);
        H::clear_errors(Flag::nacked);
        SimBus::advance(bit);
        CHECK(H::flag(Flag::bus_error));
        if (after % 2u == 0u) {
            H::clear_errors(Flag::bus_error);
        } else {
            CHECK(Host::unstick() == 0u);   // a wire nobody holds; what stood is cleared all the same
            CHECK_FALSE(H::flag(Flag::stopped));
        }
        CHECK_FALSE(H::flag(Flag::bus_error));
        if (H::flag(Flag::stopped)) {
            H::clear_stopf();
        }
        H::pe_cycle();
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
        whole += P::enabled() && (P::regs().CTLR1 & Ctlr1::ack) != 0u ? 1u : 0u;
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

TEST_CASE("clear_addr(): the pair of reads, whoever read STAR1 before") {
    link<Host>({.access = 4});
    SimBus::disable(p_event);
    (void)P::status1();
    (void)P::status2();
    CHECK_FALSE(Host::start(ask<Host>(at, 1, 0, I2cEngine::interrupt)));
    // The match, seen with no access of this end.
    REQUIRE(until([] { return (Chip::model<2>().peek(I2cV1Regs::Sr1::reg) & Flag::addressed) != 0u; }));
    CHECK((P::clear_addr() & WchI2cV1Regs::Star2::busy) != 0u);
    CHECK_FALSE(P::flag(Flag::addressed));
    SimBus::enable(p_event);
    CHECK(told());
    CHECK(Host::status() == i2c_ok);
    CHECK(heard.size() == 1u);
    no_breach();
}

TEST_CASE("init() behind a request at 400 kHz and inside one: 100 kHz in the registers, and no tenure") {
    link<Host>({.access = 4});
    auto r = ask<Host>(at, 1, 1, I2cEngine::interrupt);
    r.speed = Speed::fast_400k;
    CHECK_FALSE(Host::start(r));
    CHECK(told());
    CHECK(H::regs().CKCFGR == Host::timing_of(Speed::fast_400k).ckcfgr);
    CHECK(Host::init(V303::clock));
    CHECK(H::regs().CKCFGR == Host::timing_of(Speed::standard_100k).ckcfgr);
    r = ask<Host>(at, 1, 1, I2cEngine::interrupt);   // and 400 kHz is a change again
    r.speed = Speed::fast_400k;
    CHECK_FALSE(Host::start(r));
    CHECK(told());
    CHECK(H::regs().CKCFGR == Host::timing_of(Speed::fast_400k).ckcfgr);
    CHECK(crosses<Host>(2, 2, I2cEngine::interrupt));
    no_breach();
    CHECK_FALSE(Host::start(ask<Host>(at, 3, 0, I2cEngine::interrupt)));
    SimBus::advance(12u * bit);
    CHECK(Host::busy());
    CHECK(Host::init(V303::clock));
    CHECK_FALSE(Host::busy());
    CHECK(Host::prepare(V303::Clock::hz) == ClockReady::ready);
    SimBus::advance(bit);
    CHECK(ends == 0u);
    P::pe_cycle();   // the far end was left inside a tenure
    CHECK(crosses<Host>(2, 2, I2cEngine::interrupt));
    SimBus::take_breaches();
}

TEST_CASE("a START that never comes out: nobody is told, and recover() is the way back") {
    for (const I2cEngine engine : {I2cEngine::interrupt, I2cEngine::dma}) {
        link<DmaHost>({.access = 4});
        Chip::model<1>().choices.start_deaf = true;
        CHECK_FALSE(DmaHost::start(ask<DmaHost>(at, 3, 3, engine)));
        SimBus::advance(100u * bit);
        CHECK(ends == 0u);
        CHECK(H::starting());
        CHECK(DmaHost::busy());
        CHECK(DmaHost::prepare(V303::Clock::hz) == ClockReady::busy);
        CHECK(DmaHost::recover());
        CHECK_FALSE(DmaHost::busy());
        CHECK(crosses<DmaHost>(3, 3, engine));
        no_breach();
    }
}

TEST_CASE("a START where the address should have been acknowledged: i2c_bus_error, and no endless handler") {
    // Nobody at the address and the error vector away: a START the resource asks for
    // goes out, and its SB stands in an address phase.
    for (const uint8_t rx : {uint8_t{0}, uint8_t{4}}) {
        CAPTURE(rx);
        link<DmaHost>({.access = 4});
        SimBus::disable(h_error);
        CHECK_FALSE(DmaHost::start(ask<DmaHost>(0x44, rx == 0u ? 3 : 0, rx, I2cEngine::dma)));
        REQUIRE(until([] { return H::flag(Flag::nacked); }));
        const auto before = SimBus::entries(h_event);
        H::start();
        CHECK(told());
        CHECK(DmaHost::status() == i2c_bus_error);
        CHECK(SimBus::entries(h_event) - before == 1u);
        CHECK_FALSE(H::flag(Flag::started));
        SimBus::enable(h_error);
        SimBus::advance(20u * bit);
        CHECK(ends == 1u);
        CHECK(DmaHost::recover());
        P::pe_cycle();
        SimBus::take_breaches();
        CHECK(crosses<DmaHost>(3, 3, I2cEngine::dma));
        no_breach();
    }
}

TEST_CASE("a flag nobody armed for: the host's vector takes its enables down and ends nothing") {
    link<Host>({.access = 4});
    ends = 0;
    H::event_interrupt(true);
    H::start();   // the resource's, with no tenure
    SimBus::advance(5u * bit);
    CHECK(H::flag(Flag::started));
    CHECK(enables() == Enable::error);
    CHECK(SimBus::entries(h_event) == 1u);
    H::data(0x44 << 1);   // nobody's: its AF is the error vector's, and no end either
    SimBus::advance(15u * bit);
    CHECK_FALSE(H::flag(Flag::nacked));
    H::stop();
    SimBus::advance(5u * bit);
    CHECK(ends == 0u);
    CHECK(crosses<Host>(2, 2, I2cEngine::interrupt));
    no_breach();
}

namespace {

/// The second instance as another controller, by the resource's verbs.
void rival_up(uint32_t slower = 1) {
    Client::release();
    P::bus_clock(true);
    P::reset();
    Chip::drive<far_pins.scl>();
    Chip::drive<far_pins.sda>();
    P::software_reset();
    auto t = P::solve(Chip::bus_hz_at<2>(V303::clock.hz), Speed::standard_100k).value();
    t.ckcfgr = static_cast<uint16_t>(slower * t.ckcfgr);
    P::timing(t);
    P::enable();
}
/// Its START, `byte` behind it, and up to `flag`.
bool rival_sends(uint8_t byte, uint32_t flag) {
    P::start();
    if (!until([] { return P::flag(Flag::started); })) {
        return false;
    }
    P::data(byte);
    return until([flag] { return P::flag(flag); });
}
void rival_down() {
    P::reset();
    P::bus_clock(false);
    REQUIRE(Client::init(V303::clock, {.own = at}));
}
/// Another controller's wires by hand, a bit for each move.
constexpr SimPadName rival_scl{'A', 0}, rival_sda{'A', 1};
void rival_line(const SimPadName& pad, bool high) {
    high ? SimPads::let_go(pad) : SimPads::drive(pad, false);
    SimBus::advance(bit);
}

} // namespace

TEST_CASE("another controller's general call between tenures: a host that has read does not answer it") {
    // OADDR1 has no enable, so a block answers address 0 while ACK is up. ACK was up in
    // each of these tenures: a run LAST refused the end of, an address nobody answered,
    // an address lost to a smaller one.
    enum class Before : uint8_t { a_run, a_refusal, a_loss };
    for (const Before b : {Before::a_run, Before::a_refusal, Before::a_loss}) {
        CAPTURE(static_cast<int>(b));
        link<DmaHost>({.access = 4});
        if (b == Before::a_run) {
            CHECK(crosses<DmaHost>(0, 3, I2cEngine::dma));
            rival_up();
        } else {
            rival_up();
            CHECK_FALSE(DmaHost::start(ask<DmaHost>(0x44, 0, 3, I2cEngine::dma)));
            if (b == Before::a_loss) {   // a hand holds SDA low from the START on
                SimPads::join(rival_sda, near_pins.sda.name());
                REQUIRE(until([] { return !SimPads::level(near_pins.sda.name()); }));
                rival_line(rival_sda, false);
            }
            CHECK(told());
            CHECK(DmaHost::status() == (b == Before::a_loss ? i2c_arb_lost : i2c_nack_addr));
            if (b == Before::a_loss) {
                rival_line(rival_sda, true);   // its STOP
            }
        }
        REQUIRE(until([] { return !H::busy() && !P::busy() && !H::stopping() && !P::stopping(); }));
        CHECK((H::regs().CTLR1 & Ctlr1::ack) == 0u);
        CHECK(rival_sends(0x00, Flag::nacked));
        CHECK_FALSE(H::flag(Flag::addressed));
        P::clear_errors(Flag::nacked);
        P::stop();
        REQUIRE(until([] { return !H::busy(); }));
        rival_down();
        CHECK(crosses<DmaHost>(2, 2, I2cEngine::interrupt));
        no_breach();
    }
}

TEST_CASE("another controller's general call to a host whose program left ACK up: the next request is not in its way") {
    link<DmaHost>({.access = 4});
    CHECK(crosses<DmaHost>(0, 3, I2cEngine::dma));
    rival_up();
    H::ack(true);
    REQUIRE(rival_sends(0x00, Flag::addressed));
    CHECK(DmaHost::start(ask<DmaHost>(at, 2, 2, I2cEngine::interrupt)));   // that tenure is on the wire
    CHECK_FALSE(H::flag(Flag::addressed));
    (void)P::clear_addr();
    REQUIRE(until([] { return P::flag(Flag::tx_empty); }));
    P::stop();
    REQUIRE(until([] { return !H::busy(); }));
    CHECK(H::flag(Flag::stopped));
    rival_down();
    const auto before = SimBus::entries(h_event);
    CHECK(crosses<DmaHost>(1, 1, I2cEngine::interrupt));
    CHECK_FALSE(H::flag(Flag::stopped));
    CHECK(SimBus::entries(h_event) - before == 5u);   // the request's own
    no_breach();
}

TEST_CASE("the host's vector finds another's STOP: cleared, but not while a START stands") {
    for (const bool asked : {false, true}) {
        CAPTURE(asked);
        link<Host>({.access = 4});
        H::ack(true);
        rival_up();
        REQUIRE(rival_sends(0x00, Flag::addressed));
        (void)H::clear_addr();
        if (asked) {
            H::start();   // the resource's: it waits for the bus, and CTLR1 with it
        }
        H::event_interrupt(true);
        (void)P::clear_addr();
        REQUIRE(until([] { return P::flag(Flag::tx_empty); }));
        P::stop();
        REQUIRE(until([] { return SimBus::entries(h_event) != 0u; }));
        no_breach();
        CHECK(H::flag(Flag::stopped) == asked);
        CHECK(enables() == Enable::error);
        SimBus::advance(3u * bit);
        CHECK(H::flag(Flag::started) == asked);
        CHECK(Host::recover());
        rival_down();
        SimBus::advance(bit);
        CHECK(crosses<Host>(2, 2, I2cEngine::interrupt));
        SimBus::take_breaches();
    }
}

TEST_CASE("the host's vector finds a match of another's: cleared, and SCL let go") {
    link<Host>({.access = 4});
    H::ack(true);
    rival_up();
    REQUIRE(rival_sends(0x00, Flag::addressed));
    H::event_interrupt(true);
    SimBus::advance(bit);
    CHECK_FALSE(H::flag(Flag::addressed));
    CHECK(SimBus::entries(h_event) == 1u);
    CHECK(enables() == Enable::error);
    (void)P::clear_addr();
    REQUIRE(until([] { return P::flag(Flag::tx_empty); }));
    P::stop();
    CHECK(until([] { return !P::busy(); }));   // no one holds the clock
    no_breach();
}

TEST_CASE("start(): ACK and POS of the read before are down with its START, and a line fallen just now is seen") {
    link<Host>({.access = 1});
    for (const uint8_t rx : {uint8_t{2}, uint8_t{5}}) {
        CHECK(crosses<Host>(0, rx, I2cEngine::interrupt));
        H::ack(true);   // whatever it left
        H::pos(true);
        CHECK_FALSE(Host::start(ask<Host>(at, 1, 0, I2cEngine::interrupt)));
        CHECK((H::regs().CTLR1 & (Ctlr1::ack | Ctlr1::pos)) == 0u);
        CHECK(told());
    }
    // BUSY follows a line through the filter; the pad says it at once.
    SimPads::join({'A', 0}, near_pins.sda.name());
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
    // I2C2's filter here is the longer one: BUSY still down at start()'s second look.
    using Other = WchI2cV1Host<Chip, 2, far_pins>;
    Client::release();
    REQUIRE(Other::init(V303::clock));
    SimBus::advance(20u * bit);
    SimPads::drive({'A', 0}, false);
    CHECK(Other::start(ask<Other>(at, 1, 0, I2cEngine::interrupt)));
    CHECK(Other::status() == i2c_line_held);
    CHECK_FALSE(P::starting());
    SimPads::let_go({'A', 0});
    SimBus::take_breaches();
}

TEST_CASE("start() inside another controller's tenure: i2c_bus_busy wherever in a byte it falls") {
    // At 25 kHz: a line may be still for 20 us, well inside the 100 the look lasts.
    for (uint32_t offset = 0; offset < 33u; ++offset) {
        CAPTURE(offset);
        link<Host>({.access = 4});
        const auto unwedged = Host::unwedges();
        rival_up(4);
        P::start();
        REQUIRE(until([] { return P::flag(Flag::started); }));
        P::data(at << 1);
        SimBus::advance(offset * bit);
        CHECK(Host::start(ask<Host>(at, 2, 0, I2cEngine::interrupt)));
        CHECK(Host::status() == i2c_bus_busy);
        CHECK(Host::unwedges() == unwedged);
        CHECK_FALSE(H::starting());
        REQUIRE(until([] { return P::flag(Flag::nacked); }));
        P::clear_errors(Flag::nacked);
        P::stop();
        REQUIRE(until([] { return !H::busy(); }));
        no_breach();
    }
}

/// Its START and three bits of an address; its STOP inside that byte is then SDA let go.
void rival_begins() {
    rival_line(rival_sda, false);
    for (unsigned i = 0; i < 3u; ++i) {
        rival_line(rival_scl, false);
        rival_line(rival_scl, true);
    }
}

TEST_CASE("another controller's bus error before this tenure's START is out: one answer, and the START served") {
    // A handler longer than a byte comes in between two accesses of start(), and another
    // controller begins an address under it. It breaks it off with a STOP inside the byte
    // (19.5.1) under that handler, or once start() has returned and its START waits.
    static constexpr uint8_t spare = 20;
    static Moment moment;
    static bool raised, whole, asked;
    for (const bool within : {true, false}) {
        CAPTURE(within);
        unsigned seen = 0;
        asked = false;
        for (uint32_t when = 1;; ++when) {
            CAPTURE(when);
            link<Host>({.access = 4});
            SimPads::join(rival_scl, near_pins.scl.name());
            SimPads::join(rival_sda, near_pins.sda.name());
            raised = false;
            whole = within;
            SimBus::wire(spare, [](const void*) { return raised; }, nullptr);
            SimBus::enable(spare);
            SimBus::handler(spare, [] {
                raised = false;
                asked = H::starting();
                if (asked) {
                    return;
                }
                rival_begins();
                if (whole) {
                    rival_line(rival_sda, true);
                }
            });
            moment.what = [] { raised = true; };
            moment.due = SimBus::never;
            SimBus::attach(moment);
            const auto request = ask<Host>(at, 2, 2, I2cEngine::interrupt);
            moment.due = SimBus::now() + when;
            const bool at_once = Host::start(request);
            if (asked || SimBus::entries(spare) == 0u) {
                break;   // the START was asked for before it
            }
            const bool waits = H::starting();
            if (!within) {
                rival_line(rival_sda, true);
            }
            CHECK(SimBus::entries(h_error) == 1u);
            if (at_once) {
                CHECK(ends == 0u);
            } else {
                CHECK(told());
                CHECK(Host::status() == i2c_ok);
                seen += within || waits;
            }
            CHECK_FALSE(Host::busy());
            CHECK(Host::lines_high());
            Client::release();   // it heard half an address
            REQUIRE(Client::init(V303::clock, {.own = at}));
            CHECK(crosses<Host>(2, 2, I2cEngine::interrupt));
            no_breach();
        }
        CHECK(seen != 0u);
    }
}

TEST_CASE("start()'s two bounds hold over a counter that starts again and one that stands") {
    struct Case {
        uint32_t top;
        bool stands;
    };
    for (const Case& c : {Case{48'000, false}, Case{1'000, false}, Case{48'000, true}}) {
        CAPTURE(c.top);
        CAPTURE(c.stands);
        link<Host>({.access = 6});
        Chip::counter_top = c.top;
        Chip::counter_stands = c.stands;
        SimPads::join({'A', 0}, near_pins.scl.name());
        // BUSY over a line held: a hundred microseconds of looking, then the answer.
        SimPads::drive({'A', 0}, false);
        SimBus::advance(bit);
        uint64_t t0 = SimBus::now();
        CHECK(Host::start(ask<Host>(at, 2, 0, I2cEngine::interrupt)));
        CHECK(Host::status() == i2c_line_held);
        const uint64_t busy = SimBus::now() - t0;
        SimPads::let_go({'A', 0});
        SimBus::advance(20u * bit);
        P::pe_cycle();
        CHECK(Host::recover());
        // A STOP held back: five milliseconds.
        CHECK_FALSE(Host::start(ask<Host>(at, 1, 0, I2cEngine::interrupt)));
        REQUIRE(until([] { return ends == 1u; }));
        SimPads::drive({'A', 0}, false);
        REQUIRE(H::stopping());
        t0 = SimBus::now();
        CHECK(Host::start(ask<Host>(at, 1, 0, I2cEngine::interrupt)));
        CHECK(Host::status() == i2c_timeout);
        const uint64_t stop = SimBus::now() - t0;
        SimPads::let_go({'A', 0});
        CHECK(until([] { return !H::stopping(); }));
        CHECK(busy >= 10u * bit);
        CHECK(stop >= 500u * bit);
        if (!c.stands) {
            // At most twice, a turn of the loop being a few accesses.
            CHECK(busy < 20u * bit);
            CHECK(stop < 1'000u * bit);
        }
        SimBus::take_breaches();
    }
}

TEST_CASE("a client's commit() between two requests: its vectors stay armed") {
    link<Host>({.access = 4});
    CHECK(crosses<Host>(2, 2, I2cEngine::interrupt));
    const uint32_t armed = P::regs().CTLR2 & all_enables;
    Client::commit(V303::Clock::hz / 2u);
    CHECK((P::regs().CTLR2 & all_enables) == armed);
    Client::commit(V303::Clock::hz);
    CHECK(crosses<Host>(2, 2, I2cEngine::interrupt));
    // The role an instance has not got writes nothing of it.
    const uint32_t c2 = H::regs().CTLR2;
    WchI2cV1Client<Chip, 1, near_pins>::commit(V303::Clock::hz / 2u);
    CHECK(H::regs().CTLR2 == c2);
    no_breach();
}

TEST_CASE("a client brought up over what another use left: nothing of it stays") {
    link<Host>({.access = 4});
    P::pec(true);
    P::no_stretch(true);
    REQUIRE(Client::init(V303::clock, {.own = at}));
    CHECK(P::regs().CTLR1 == (Ctlr1::pe | Ctlr1::ack));
    CHECK(crosses<Host>(2, 2, I2cEngine::interrupt));
    no_breach();
}

TEST_CASE("flush() at the end of a read that left no byte over: false") {
    link<Host>({.access = 4});
    static bool flushed;
    flushed = true;
    SimBus::handler(p_event, [] {
        if (Client::service() == WchI2cV1ClientEvent::byte_wanted) {
            P::buffer_interrupt(false);   // not asked for another
            Client::give(there(0));
        }
    });
    SimBus::handler(p_error, [] {
        if (Client::error_service() == WchI2cV1ClientEvent::nacked) {
            flushed = Client::flush();
        }
    });
    CHECK_FALSE(Host::start(ask<Host>(at, 0, 1, I2cEngine::interrupt)));
    CHECK(told());
    CHECK(Host::status() == i2c_ok);
    CHECK(in[0] == there(0));
    CHECK_FALSE(flushed);
    no_breach();
}

namespace {

/// A chip's own way of holding a pad low differs (a port with no open drain): what
/// unstick() does to a wire, on each.
template <typename Desk>
struct Stuck {
    using C = typename Desk::Chip;
    using Host = WchI2cV1Host<C, 1, Desk::pins>;
    using S = WchI2cV1<C, 1>;
    static constexpr SimPadName scl = Desk::pins.scl.name();
    static constexpr SimPadName sda = Desk::pins.sda.name();

    enum class Inside : uint8_t { nothing, pulse_held, clock_held, stop_refused, rest_refused };
    static inline Inside inside = Inside::nothing;
    static inline uint8_t step = 0;
    static inline uint32_t last = 0;
    static inline uint32_t pads_left = 0;
    static inline Moment moment{};

    /// Watched at every cycle: SDA let go in the low half of the last pulse due, then
    /// what the case wants in the STOP behind it.
    static void watch() {
        const bool clock = SimPads::level(scl);
        const bool data = SimPads::level(sda);
        if (step == 0u && SimPads::falls(scl) == last) {
            if (inside == Inside::pulse_held) {
                // SCL kept down behind the pulse, and SDA; let go after the look at it.
                SimPads::drive({'A', 1}, false);
                moment.what = [] { SimPads::let_go({'A', 1}); };
                moment.due = SimBus::now() + Desk::Clock::hz / 1'000'000u * 14u;
                step = 3;
                return;
            }
            SimPads::let_go({'A', 0});
            step = 1;
        } else if (step == 1u && clock) {
            SimChip::refuse_waits = inside == Inside::stop_refused;
            step = 2;
        } else if (step == 2u && !data) {
            SimChip::refuse_waits = inside == Inside::rest_refused;
            if (inside == Inside::clock_held) {
                SimPads::drive({'A', 1}, false);
            }
            step = 3;
            return;
        }
        moment.due = SimBus::now() + 1u;
    }
    static uint8_t frees(uint8_t pulses, Inside what) {
        C::reset({.access = 4});
        SimPads::lean(scl, SimPull::up);
        SimPads::lean(sda, SimPull::up);
        SimPads::join({'A', 0}, sda);
        SimPads::join({'A', 1}, scl);
        SimBus::handler(C::template event_irq<1>(), [] { (void)Host::isr(); });
        SimBus::handler(C::template error_irq<1>(), [] { (void)Host::error_isr(); });
        REQUIRE(Host::init(Desk::clock));
        SimPads::drive({'A', 0}, false);
        SimBus::advance(2'000);
        CHECK(S::busy());
        inside = what;
        step = 0;
        last = SimPads::falls(scl) + pulses;
        moment.what = &watch;
        SimBus::attach(moment);
        moment.due = SimBus::now() + 1u;
        const uint8_t answer = Host::unstick();
        moment.due = SimBus::never;
        SimChip::refuse_waits = false;
        SimPads::let_go({'A', 1});
        CHECK(step == 3u);
        return answer;
    }
    static void every() {
        for (uint8_t pulses = 1; pulses <= 9u; ++pulses) {
            CAPTURE(pulses);
            CHECK(frees(pulses, Inside::nothing) == pulses);
            // The listener heard a STOP, no clock was given for it, and nothing stands.
            CHECK_FALSE(S::busy());
            CHECK(SimPads::falls(scl) == last);
            CHECK_FALSE(S::flag(Flag::stopped | S::errors));
            CHECK((S::regs().CTLR2 & all_enables) == Enable::error);
            CHECK(SimPads::mode(scl) == SimPadMode::function);
            CHECK(SimPads::mode(sda) == SimPadMode::function);
            no_breach();
        }
        CHECK(frees(3, Inside::pulse_held) == i2c_unstick_clock_held);
        CHECK(SimPads::falls(scl) == last);   // the pulse that found it was the last
        CHECK(frees(3, Inside::clock_held) == i2c_unstick_clock_held);
        CHECK(frees(3, Inside::stop_refused) == i2c_unstick_untimed);
        CHECK(frees(3, Inside::rest_refused) == i2c_unstick_untimed);
        no_breach();
        // SDA held for good: nine pulses and no more; no wait at all: no pad moved.
        SimPads::drive({'A', 0}, false);
        SimBus::advance(2'000);
        auto falls = SimPads::falls(scl);
        CHECK(Host::unstick() == i2c_unstick_short);
        CHECK(SimPads::falls(scl) - falls == 9u);
        falls = SimPads::falls(scl);
        SimChip::refuse_waits = true;
        pads_left = 0;
        moment.what = [] {
            pads_left += SimPads::mode(scl) != SimPadMode::function ? 1u : 0u;
            moment.due = SimBus::now() + 1u;
        };
        moment.due = SimBus::now() + 1u;
        CHECK(Host::unstick() == i2c_unstick_untimed);
        moment.due = SimBus::never;
        CHECK(pads_left == 0u);
        CHECK(SimPads::falls(scl) == falls);
        CHECK(SimPads::mode(scl) == SimPadMode::function);
        SimChip::refuse_waits = false;
    }
};

} // namespace

TEST_CASE("unstick(): the pulses due, a STOP the listeners hear, and what goes wrong inside it told") {
    SUBCASE("CH32V00x") { Stuck<V00x>::every(); }
    SUBCASE("CH32X035, no open drain") { Stuck<X035>::every(); }
    SUBCASE("CH32V303") { Stuck<V303>::every(); }
}

TEST_CASE("release(): the pads of both roles are analog again, the lines disabled, the STOP out") {
    link<Host>({.access = 4});
    for (const uint8_t line : {h_event, h_error, p_event, p_error}) {
        CHECK(SimBus::enabled(line));
    }
    CHECK_FALSE(Host::start(ask<Host>(at, 1, 0, I2cEngine::interrupt)));
    REQUIRE(until([] { return ends == 1u; }));
    const auto before = Chip::model<1>().counts().stops;
    CHECK(H::stopping());
    CHECK(Host::prepare(V303::Clock::hz) == ClockReady::busy);
    Host::release();
    CHECK(Chip::model<1>().counts().stops - before == 1u);
    CHECK_FALSE(SimBus::enabled(h_event));
    CHECK_FALSE(SimBus::enabled(h_error));
    CHECK(SimBus::enabled(p_event));
    Client::release();
    CHECK_FALSE(SimBus::enabled(p_event));
    CHECK_FALSE(SimBus::enabled(p_error));
    for (const SimPadName pad : {near_pins.scl.name(), near_pins.sda.name(), far_pins.scl.name(), far_pins.sda.name()}) {
        CHECK(SimPads::mode(pad) == SimPadMode::analog);
    }
    CHECK_FALSE(H::bus_clock());
    CHECK_FALSE(P::bus_clock());
    P::bus_clock(true);   // whoever opens the gate next
    CHECK(P::regs().CTLR1 == 0u);
    CHECK(P::regs().OADDR1 == 0u);
    // A polled client leaves its lines down.
    REQUIRE(Client::init(V303::clock, {.own = at}, {.interrupts = false}));
    CHECK_FALSE(SimBus::enabled(p_event));
    CHECK((P::regs().CTLR2 & all_enables) == 0u);
    no_breach();
}

TEST_CASE("release() withdraws a DMA request the block has raised") {
    link<DmaHost>({.access = 4});
    Chip::starved = true;
    CHECK_FALSE(DmaHost::start(ask<DmaHost>(at, 6, 0, I2cEngine::dma)));
    SimBus::advance(100u * bit);
    CHECK(Chip::model<1>().dma_tx());
    DmaHost::release();
    H::bus_clock(true);   // whoever opens the gate next
    CHECK((H::regs().CTLR2 & all_enables) == 0u);
    CHECK_FALSE(Chip::model<1>().dma_tx());
    CHECK_FALSE(runs(tx_channel));
    SimBus::take_breaches();
}

TEST_CASE("fail_over() against a tenure that ends under it: one answer, the vector's or its own") {
    // A probe takes the same cycles each time; the failure falls a cycle later at every
    // turn, from before its last vector to after it.
    link<Host>({.access = 4});
    const auto probe = [] { return !Host::start(ask<Host>(at, 0, 0, I2cEngine::interrupt)); };
    CHECK(probe());
    unsigned whole = 0;
    for (; ends == 0u && whole < 60'000u; ++whole) {
        SimBus::advance(1);
    }
    REQUIRE(ends == 1u);
    unsigned cut = 0, over = 0;
    for (unsigned at_cycle = whole - 1'000u; at_cycle < whole; ++at_cycle) {
        CAPTURE(at_cycle);
        SimBus::advance(5u * bit);
        Client::release();   // cut or not, its next tenure starts from nothing
        REQUIRE(Client::init(V303::clock, {.own = at}));
        SimBus::advance(bit);
        CHECK(probe());
        for (unsigned i = 0; i < at_cycle; ++i) {
            SimBus::advance(1);
        }
        CHECK(Host::fail_over(V303::Clock::hz));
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
        CHECK(Host::fail_over(8'000'000));
        CHECK(Host::clock_lost() == inside);
        CHECK_FALSE(Host::clock_lost());
        CHECK(Host::reference_hz() == 4'000'000u);
        const auto t = *wch_i2c_v1_timing_for(Chip::limits, 4'000'000, Speed::standard_100k);
        CHECK(H::regs().CKCFGR == t.ckcfgr);
        CHECK(H::regs().RTR == t.trise);
        CHECK((H::regs().CTLR2 & Ctlr2::freq) == 4u);
        CHECK(H::enabled());
        Host::commit(V303::Clock::hz);   // the model's clock never fell
        P::pe_cycle();
        SimBus::advance(bit);
        CHECK(crosses<Host>(2, 2, I2cEngine::interrupt));
        SimBus::take_breaches();
    }
    // Behind a request that has ended, its STOP still to leave: the STOP goes out, and
    // nothing was lost.
    link<Host>({.access = 4});
    CHECK_FALSE(Host::start(ask<Host>(at, 1, 0, I2cEngine::interrupt)));
    REQUIRE(until([] { return ends == 1u; }));
    REQUIRE(H::stopping());
    CHECK(Host::fail_over(V303::Clock::hz));
    CHECK_FALSE(Host::clock_lost());
    SimBus::advance(3u * bit);
    CHECK(stops == 1u);
    CHECK(Chip::model<1>().counts().stops == 1u);
    no_breach();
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
                CHECK_FALSE(DmaHost::busy());
                CHECK_FALSE(runs(tx_channel));
                CHECK_FALSE(runs(rx_channel));
                SimBus::advance(30u * bit);
                CHECK(ends == before);
                // The client may be in the middle of a byte.
                Client::release();
                SimBus::advance(bit);
                SimBus::take_breaches();
                if (whole) {
                    CHECK(DmaHost::init(V303::clock));
                }
                REQUIRE(Client::init(V303::clock, {.own = at}));
                SimBus::advance(bit);
                CHECK(crosses<DmaHost>(3, 3, I2cEngine::dma));
                no_breach();
            }
        }
    }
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

TEST_CASE("a chip whose lot has no I2C, a column somebody has, a column with no pads of its own") {
    using C = X035::Chip;
    using XHost = WchI2cV1Host<C, 1, X035::pins>;
    using XClient = WchI2cV1Client<C, 1, X035::pins>;
    constexpr auto second = C::pads(1, 1);
    using Second = WchI2cV1Host<C, 1, second>;
    using SecondClient = WchI2cV1Client<C, 1, second>;
    using S = WchI2cV1<C, 1>;

    C::reset({.access = 4});
    CHECK(S::present());
    CHECK(S::bus_clock());
    CHECK(static_cast<uint16_t>(S::regs().CKCFGR) == 0u);   // the word it tried with is gone
    C::absent = true;
    CHECK_FALSE(S::present());
    CHECK_FALSE(XHost::init(X035::clock));
    CHECK_FALSE(S::bus_clock());
    CHECK_FALSE(XClient::init(X035::clock, {.own = at}));
    CHECK_FALSE(S::bus_clock());
    CHECK_FALSE(SimBus::enabled(S::event_irq()));
    CHECK(SimPads::mode(X035::pins.scl.name()) == SimPadMode::analog);

    C::reset({.access = 4});
    C::column_held = true;
    CHECK_FALSE(Second::init(X035::clock));
    CHECK_FALSE(SecondClient::init(X035::clock, {.own = at}));
    CHECK_FALSE(S::bus_clock());
    CHECK(XHost::init(X035::clock));
    C::column_held = false;
    // The second column's wires: the request goes out there, so the AFIO was told.
    CHECK(Second::init(X035::clock));
    SimPads::lean(second.scl.name(), SimPull::up);
    SimPads::lean(second.sda.name(), SimPull::up);
    SimBus::advance(bit);
    const auto falls = SimPads::falls(second.scl.name());
    static unsigned over;
    over = 0;
    SimBus::handler(S::event_irq(), [] { over += Second::isr(); });
    SimBus::handler(S::error_irq(), [] { over += Second::error_isr(); });
    CHECK_FALSE(Second::start(Second::Request{.addr = 0x44, .tx = {}, .tx_len = 0, .rx = {}, .rx_len = 0, .reply = {}}));
    CHECK(until([] { return over == 1u; }));
    CHECK(Second::status() == i2c_nack_addr);
    CHECK(SimPads::falls(second.scl.name()) - falls >= 9u);
    // A client on that column hears it.
    CHECK(SecondClient::init(X035::clock, {.own = at}));
    CHECK(S::holds_target());
    SimBus::take_breaches();
}

// ---- the arithmetic, on the three parts' windows ------------------------------------

namespace {

constexpr WchI2cV1Limits small{8'000'000, 48'000'000, false};
constexpr WchI2cV1Limits whole{4'000'000, 60'000'000, true};
constexpr auto fast = Speed::fast_400k;
constexpr auto standard = Speed::standard_100k;

static_assert(!wch_i2c_v1_timing_for(small, 7'999'999, standard) && wch_i2c_v1_timing_for(small, 8'000'000, standard));
static_assert(!wch_i2c_v1_timing_for(small, 48'000'001, standard) && wch_i2c_v1_timing_for(small, 48'000'000, standard));
static_assert(!wch_i2c_v1_timing_for(whole, 3'999'999, standard) && wch_i2c_v1_timing_for(whole, 60'000'000, standard));
static_assert(wch_i2c_v1_timing_for(small, 48'000'000, standard)->ckcfgr == 240u &&
              wch_i2c_v1_timing_for(small, 48'000'000, standard)->freq_mhz == 48u &&
              wch_i2c_v1_timing_for(small, 48'000'000, standard)->trise == 0u);
static_assert(wch_i2c_v1_timing_for(small, 48'000'000, fast)->ckcfgr == (0x8000u | 40u));
static_assert(wch_i2c_v1_timing_for(whole, 48'000'000, fast, WchI2cV1Duty::ratio_16_9)->ckcfgr == (0xC000u | 5u));
static_assert(wch_i2c_v1_timing_for(whole, 48'000'000, standard)->trise == 49u &&
              wch_i2c_v1_timing_for(whole, 48'000'000, fast)->trise == 15u &&
              wch_i2c_v1_timing_for(whole, 48'000'000, standard, WchI2cV1Duty::ratio_2, 500)->trise == 25u);
static_assert(!wch_i2c_v1_timing_for(whole, 48'000'000, standard, WchI2cV1Duty::ratio_2, 1'313));
// Rounded up: never faster than asked.
static_assert([] {
    for (uint32_t hz = 8'000'000; hz <= 48'000'000; hz += 100'000) {
        for (const Speed s : {standard, fast}) {
            for (const WchI2cV1Duty d : {WchI2cV1Duty::ratio_2, WchI2cV1Duty::ratio_16_9}) {
                const uint32_t scl = wch_i2c_v1_scl_hz(hz, *wch_i2c_v1_timing_for(small, hz, s, d));
                if (scl > wch_i2c_v1_speed_hz(s) || scl < wch_i2c_v1_speed_hz(s) / 2u) {
                    return false;
                }
            }
        }
    }
    return true;
}());
static_assert(wch_i2c_v1_scl_hz(48'000'000, {}) == 0u);

} // namespace
