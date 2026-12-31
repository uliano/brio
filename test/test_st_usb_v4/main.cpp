// The suite of ST's USB device block, version 4 (test/st/usb_v4_suite.hpp),
// on the block's model with the simulated host at the other end of the cable
// (brio/host/sim_usb_v4.hpp): the letters a board runs, under cores from one
// that reaches a register in a cycle to one that takes two hundred, 4 us. A
// letter must pass on all of them, and neither the driver nor the device may
// break a rule on the way: the model lists each one broken
// (SimBus::breaches()).
//
// After the letters, what only a simulator can stage: a halt, a dropped
// request or a new configuration at each instant of a packet, a wire that
// loses things, a boot of every kind.

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include <algorithm>
#include <array>
#include <functional>
#include <string>
#include <vector>

#include "../st/usb_v4_sim_desk.hpp"
#include "../st/usb_v4_suite.hpp"

using namespace brio;

namespace {

using Desk = SimUsbDesk<>;
using Suite = UsbV4Suite<Desk>;

struct Core {
    const char* name;
    SimPace pace;
};
constexpr Core cores[] = {
    {"a register a cycle", {.access = 1}},
    {"a fast one", {.access = 4, .jitter = 3, .latency = 6, .seed = 11}},
    {"a Cortex-M's pace", {.access = 8, .jitter = 3, .latency = 12, .seed = 1234567}},
    {"slow", {.access = 24, .jitter = 12, .latency = 40, .seed = 5}},
    {"slower than a packet's gaps", {.access = 200, .jitter = 50, .seed = 3}},
};

std::string joined(const std::vector<std::string>& lines) {
    std::string all;
    for (const std::string& l : lines) {
        all += "  " + l + "\n";
    }
    return all;
}
/// Neither the driver nor the device broke a rule since this was asked last.
void no_breach() {
    const auto broken = SimBus::take_breaches();
    INFO("breaches:\n" << joined(broken));
    CHECK(broken.empty());
}

} // namespace

TEST_CASE("the suite of the USB, version 4, on the model") {
    if (Desk::bench.letters().empty()) {
        Suite::letters();
    }
    for (const SimLetter& l : Desk::bench.letters()) {
        for (const Core& core : cores) {
            const std::string name = std::string("[") + l.key + "] " + l.title + ", on a core: " + core.name;
            SUBCASE(name.c_str()) {
                Desk::power<Suite>(core.pace);
                const SimScore s = Desk::bench.run(l);
                INFO(s.text);
                CHECK(s.fail == 0u);
                CHECK(s.pass > 0u);
                CHECK(s.skipped == 0u);
                no_breach();
            }
        }
    }
}

TEST_CASE("the suite on a core with no counter, that loads words from their own addresses alone") {
    using PlainDesk = SimUsbDesk<1, false>;
    using PlainSuite = UsbV4Suite<PlainDesk>;
    if (PlainDesk::bench.letters().empty()) {
        PlainSuite::letters();
    }
    for (const SimLetter& l : PlainDesk::bench.letters()) {
        const std::string name = std::string("[") + l.key + "] " + l.title;
        SUBCASE(name.c_str()) {
            PlainDesk::power<PlainSuite>({.access = 8, .jitter = 3, .seed = 21});
            SimUsbMachine::waits_whole = true;
            const SimScore s = PlainDesk::bench.run(l);
            INFO(s.text);
            CHECK(s.fail == 0u);
            CHECK(s.pass > 0u);
            no_breach();
        }
    }
}

TEST_CASE("the letters one after another on one machine, as a board runs them, in three orders") {
    using RowDesk = SimUsbDesk<2>;
    using RowSuite = UsbV4Suite<RowDesk>;
    if (RowDesk::bench.letters().empty()) {
        RowSuite::letters();
    }
    const auto& letters = RowDesk::bench.letters();
    const size_t n = letters.size();
    REQUIRE(n % 7u != 0u);   // or the shuffled order would leave letters out
    struct Order {
        const char* name;
        size_t (*at)(size_t i, size_t round, size_t n);
    };
    constexpr Order orders[] = {
        {"as registered", [](size_t i, size_t, size_t) { return i; }},
        {"reversed", [](size_t i, size_t, size_t all) { return all - 1u - i; }},
        {"shuffled", [](size_t i, size_t round, size_t all) { return (7u * i + 3u + 5u * round) % all; }},
    };
    for (const Order& order : orders) {
        SUBCASE(order.name) {
            RowDesk::power<RowSuite>({.access = 8, .jitter = 3, .latency = 12, .seed = 99});
            for (size_t round = 0; round < 2u; ++round) {
                for (size_t i = 0; i < n; ++i) {
                    const SimLetter& l = letters[order.at(i, round, n)];
                    const SimScore s = RowDesk::bench.run(l);
                    INFO("letter " << std::string(1, l.key) << " in round " << round << "\n" << s.text);
                    CHECK(s.fail == 0u);
                    CHECK(s.pass > 0u);
                    no_breach();
                }
            }
        }
    }
}

// =============================================================================
// The halt's release, over every value a read can give
// =============================================================================
// Each release store is computed from one read; UsbV4Chep::stored() applies it
// to the register as it stands at the store, either the read itself or what a
// transaction ending in between made of it (61.5.2: a single buffer's VALID
// turned to NAK, its toggle flipped, its flag set).
namespace release_check {

using Chep = UsbV4Chep;
using Chepr = UsbV4Regs::Chepr;
using Stat = UsbV4Regs::Stat;

constexpr uint32_t plain = Chepr::ea.of(5);   // and bulk
constexpr uint32_t tx_done(uint32_t c) {
    return ((c & ~Chepr::stattx.mask) | Chepr::stattx.of(Stat::nak) | Chepr::vttx.mask) ^ Chepr::dtogtx.mask;
}
constexpr uint32_t rx_done(uint32_t c) {
    return ((c & ~Chepr::statrx.mask) | Chepr::statrx.of(Stat::nak) | Chepr::vtrx.mask) ^ Chepr::dtogrx.mask;
}
/// What the release leaves of the other direction and of the plain fields.
constexpr bool rest_kept(uint32_t before, uint32_t after, uint32_t mine) {
    const uint32_t other = ~(mine | Chepr::setup.mask);
    return (before & other) == (after & other);
}

constexpr bool tx_exact() {
    constexpr uint32_t mine = Chepr::stattx.mask | Chepr::dtogtx.mask | Chepr::vttx.mask;
    for (uint32_t stat = 1; stat <= 3u; ++stat) {
        for (uint32_t bits = 0; bits < 8u; ++bits) {
            const uint32_t c = plain | Chepr::stattx.of(stat) | Chepr::dtogtx.of(bits & 1u) | Chepr::vttx.of((bits >> 1) & 1u) |
                               ((bits & 4u) != 0u ? Chepr::statrx.of(Stat::valid) | Chepr::dtogrx.mask : 0u);
            for (uint32_t back = Stat::nak; back <= Stat::valid; ++back) {
                const uint32_t store = Chep::release_tx(c, back);
                const uint32_t after = Chep::stored(c, store);
                if (Chepr::stattx.in(after) != (stat == Stat::stall ? back : stat) || (after & Chepr::dtogtx.mask) != 0u ||
                    ((after ^ c) & Chepr::vttx.mask) != 0u || !rest_kept(c, after, mine)) {
                    return false;
                }
                // The IN ends between the read and the store: the NAK stays,
                // and the packet the host has is not offered again.
                const uint32_t raced = Chep::stored(tx_done(c), store);
                if (stat == Stat::valid && (Chepr::stattx.in(raced) != Stat::nak || (raced & Chepr::vttx.mask) == 0u ||
                                            !rest_kept(c, raced, mine))) {
                    return false;
                }
            }
        }
    }
    return true;
}

constexpr bool rx_exact() {
    constexpr uint32_t mine = Chepr::statrx.mask | Chepr::dtogrx.mask | Chepr::vtrx.mask;
    for (uint32_t stat = 1; stat <= 3u; ++stat) {
        for (uint32_t bits = 0; bits < 8u; ++bits) {
            const uint32_t c = plain | Chepr::statrx.of(stat) | Chepr::dtogrx.of(bits & 1u) | Chepr::vtrx.of((bits >> 1) & 1u) |
                               ((bits & 4u) != 0u ? Chepr::stattx.of(Stat::valid) | Chepr::dtogtx.mask : 0u);
            for (const bool credit : {false, true}) {
                const uint32_t store = Chep::release_rx(c, credit);
                const uint32_t after = Chep::stored(c, store);
                const bool grant = credit && (c & Chepr::vtrx.mask) == 0u;
                const uint32_t want = stat != Stat::stall ? stat : grant ? Stat::valid : Stat::nak;
                if (Chepr::statrx.in(after) != want || (after & Chepr::dtogrx.mask) != 0u ||
                    ((after ^ c) & Chepr::vtrx.mask) != 0u || !rest_kept(c, after, mine)) {
                    return false;
                }
                // The OUT ends in between: no VALID over a packet nobody has
                // read.
                const uint32_t raced = Chep::stored(rx_done(c), store);
                if (stat == Stat::valid && (Chepr::statrx.in(raced) != Stat::nak || (raced & Chepr::vtrx.mask) == 0u ||
                                            !rest_kept(c, raced, mine))) {
                    return false;
                }
            }
        }
    }
    return true;
}

/// Two buffers for a reception (61.5.3): DTOGRX the block's, DTOGTX the
/// driver's SW_BUF, a grant when they differ. Not halted, a grant is kept
/// and a conflict is kept; from STALL the grant is a credit with no
/// completion standing.
constexpr bool double_exact() {
    constexpr uint32_t mine = Chepr::statrx.mask | Chepr::dtogrx.mask | Chepr::dtogtx.mask | Chepr::vtrx.mask;
    for (uint32_t stat = 1; stat <= 3u; ++stat) {
        for (uint32_t bits = 0; bits < 8u; ++bits) {
            const bool differ = (bits & 1u) != ((bits >> 1) & 1u);
            const bool stands = (bits & 4u) != 0u;
            if (stat != Stat::stall && stands && differ) {
                continue;   // a completion always leaves the conflict
            }
            const uint32_t c = plain | Chepr::epkind.mask | Chepr::statrx.of(stat) | Chepr::dtogrx.of(bits & 1u) |
                               Chepr::dtogtx.of((bits >> 1) & 1u) | (stands ? Chepr::vtrx.mask : 0u);
            for (const bool credit : {false, true}) {
                const uint32_t after = Chep::stored(c, Chep::release_double(c, credit));
                const bool grant = stat == Stat::stall ? credit && !stands : differ;
                const uint32_t want = stat != Stat::stall ? stat : grant ? Stat::valid : Stat::nak;
                if (Chepr::statrx.in(after) != want || (after & Chepr::dtogrx.mask) != 0u ||
                    ((after & Chepr::dtogtx.mask) != 0u) != grant || Chep::conflict(after) == grant ||
                    ((after ^ c) & Chepr::vtrx.mask) != 0u || !rest_kept(c, after, mine)) {
                    return false;
                }
            }
        }
    }
    return true;
}

} // namespace release_check

TEST_CASE("the release of a halt: the status from STALL alone, the toggle at DATA0, a race keeps its NAK") {
    CHECK(release_check::tx_exact());
    CHECK(release_check::rx_exact());
    CHECK(release_check::double_exact());
}

// =============================================================================
// What only a simulator can stage: the instant
// =============================================================================

namespace {

using Host = SimUsbHost;
using Machine = SimUsbMachine;
using Regs = UsbV4Regs;
using Chepr = Regs::Chepr;
using Stat = Regs::Stat;
using Bytes = std::vector<uint8_t>;

Host& host() { return Machine::host(); }
SimUsbV4& block() { return Machine::model(); }

/// A hand on the machine at an instant: a device of the bus with no register.
struct Hand {
    uint64_t at = SimBus::never;
    std::function<void()> act{};

    uint32_t read(uint32_t, uint8_t) { return 0; }
    void write(uint32_t, uint32_t, uint8_t) {}
    uint64_t next() const { return at; }
    void run() {
        at = SimBus::never;
        act();
    }
    void in_cycles(uint64_t cycles, std::function<void()> what) {
        at = SimBus::now() + cycles;
        act = std::move(what);
    }
};
Hand hand;

Bytes pattern(uint32_t seed, uint32_t n) { return SimUsbOrders::bytes(seed, n); }
Bytes joined(const std::vector<Bytes>& parts) {
    Bytes all;
    for (const Bytes& p : parts) {
        all.insert(all.end(), p.begin(), p.end());
    }
    return all;
}

/// The driver without the device above it: the block up, a host that only
/// does as it is told, the vector's verbs called from here with the line
/// off. Each packet reported is kept, in its order.
struct Bare {
    using Chip = SimUsb<2>;
    using Usb = UsbV4<Chip, SimUsbKernel::hsi48>;
    static constexpr SimClock<48'000'000> clock{};

    std::vector<Bytes> out[16]{};
    unsigned in[16]{};
    uint16_t refills = 0;   ///< the OUT numbers whose every packet is answered with a new reception
    unsigned setups = 0;
    unsigned resets = 0;
    unsigned more = 0;

    explicit Bare(const SimPace& pace = {.access = 4}) {
        Machine::reset(clock.hz, pace);
        host().enumerates = false;
        host().debounce_ms = host().reset_ms = 1;
        SimBus::attach(hand);
        SimBus::handler(Chip::irq, [] {});
        REQUIRE(Usb::init<HostPlatform>(clock));
        SimBus::disable(Chip::irq);
        Usb::connect<HostPlatform>(true);
        until([this] { return resets == 1u && host().state() == Host::State::enumerating; });
        REQUIRE(resets == 1u);
    }
    ~Bare() { Usb::release<HostPlatform>(); }

    void serve() {
        const UsbReport r = Usb::take_events();
        resets += r.has(UsbEvent::reset) ? 1u : 0u;
        setups += r.has(UsbEvent::setup) ? 1u : 0u;
        more += r.has(UsbEvent::more) ? 1u : 0u;
        for (uint8_t n = 0; n < 16u; ++n) {
            in[n] += (r.in_done >> n) & 1u;
            if (((r.out_done >> n) & 1u) != 0u) {
                const auto d = Usb::out_data(n);
                out[n].emplace_back(d.begin(), d.end());
                if (((refills >> n) & 1u) != 0u) {
                    (void)Usb::submit_out(n, 64);
                }
            }
        }
    }
    /// The vector served until `cond`, for 20 ms at most, a few bit times
    /// going by between two looks.
    template <typename Cond>
    void until(Cond cond) {
        const uint64_t end = SimBus::now() + 20u * 48'000u;
        while (!cond() && SimBus::now() < end) {
            serve();
            pass(20);
        }
    }
    /// Time gone by with nobody serving.
    static void pass(uint64_t cycles) { SimBus::advance(cycles); }
    /// To just after a start of frame, where a sweep of instants begins.
    void frame() {
        const uint16_t f = host().frame();
        serve();
        while (host().frame() == f) {
            pass(16);
        }
        pass(300);
        serve();
    }
    static uint32_t chep(uint8_t address) { return block().look(Chepr::reg, Usb::register_of(address)); }
    static uint32_t rx(uint8_t n) { return Chepr::statrx.in(chep(usb_ep_out(n))); }
    static uint32_t tx(uint8_t n) { return Chepr::stattx.in(chep(usb_ep_in(n))); }
};
using Usb = Bare::Usb;

/// A packet of 64 bytes on the wire, from its token to its handshake.
constexpr uint32_t packet_cycles = 4u * (35 + 2 + 35 + 512 + 7 + 19 + 2);

} // namespace

TEST_CASE("a setup packet at every instant of endpoint zero's hand-over: nothing of the old request is left") {
    // The host drops a request and sends the next one while the answer to the
    // first is handed over: what stands on endpoint zero once the second setup
    // packet is taken must be NAK both ways, or the host's next token takes
    // the dropped request's answer.
    for (const uint32_t access : {1u, 4u, 12u}) {
        for (const int what : {0, 1, 2}) {
            unsigned overtaken = 0;
            unsigned offered = 0;
            unsigned wrong = 0;
            Bare b({.access = access});
            for (uint32_t d = 0; d < 1'400u; d += 3u) {
                b.frame();
                const unsigned before = b.setups;
                host().control({.request_type = 0x80, .request = 6, .value = 1, .index = 0, .length = 64}, {}, nullptr);
                b.until([&] { return b.setups != before; });
                host().drop_control();
                host().control({.request_type = 0x00, .request = 9, .value = 2, .index = 0, .length = 0}, {}, nullptr);
                Bare::pass(d);
                const UsbSubmit s = what == 0 ? Usb::submit_in(0, {}) : what == 1 ? Usb::submit_out(0, 64) : Usb::stall_control();
                const uint32_t after = block().look(Chepr::reg, 0);
                const bool stands = (after & Chepr::vtrx.mask) != 0u;
                const bool quiet = Chepr::stattx.in(after) == Stat::nak && Chepr::statrx.in(after) == Stat::nak;
                overtaken += s == UsbSubmit::overtaken ? 1u : 0u;
                offered += s == UsbSubmit::offered ? 1u : 0u;
                // Overtaken: both at NAK, whichever side of the store the setup
                // packet fell on. Offered: no setup packet at the last look, or
                // one a moment later, which itself sets both to NAK.
                wrong += s == UsbSubmit::overtaken && !(stands && quiet) ? 1u : 0u;
                wrong += s == UsbSubmit::offered && stands && !quiet ? 1u : 0u;
                wrong += s == UsbSubmit::offered && !stands && quiet ? 1u : 0u;
                b.until([&] { return b.setups == before + 2u; });
                wrong += b.setups != before + 2u || Usb::setup().request != 9u ? 1u : 0u;
                // No token of the second request found the first one's answer.
                wrong += host().waiting() != 1u ? 1u : 0u;
                const uint32_t end = block().look(Chepr::reg, 0);
                wrong += Chepr::stattx.in(end) != Stat::nak || Chepr::statrx.in(end) != Stat::nak ? 1u : 0u;
                (void)Usb::submit_in(0, {});   // the second request's status
                b.until([] { return host().waiting() == 0u; });
                wrong += host().waiting() != 0u ? 1u : 0u;
            }
            CAPTURE(access);
            CAPTURE(what);
            CHECK(wrong == 0u);
            CHECK(overtaken > 0u);
            CHECK(offered > 0u);
        }
    }
    no_breach();
}

TEST_CASE("a wake-up at every instant of the suspend's service: both reported, each once") {
    for (const uint32_t access : {1u, 4u, 12u}) {
        CAPTURE(access);
        Bare b({.access = access});
        unsigned wrong = 0;
        for (uint32_t d = 0; d < 12u * access; ++d) {
            b.frame();
            host().suspend();
            while ((block().look(Regs::Istr::reg) & Regs::Istr::susp.mask) == 0u) {
                Bare::pass(400);
            }
            hand.in_cycles(d, [] { host().resume(); });
            unsigned suspends = 0;
            unsigned resumes = 0;
            const uint64_t end = SimBus::now() + 25u * 48'000u;
            while (SimBus::now() < end) {
                const UsbReport r = Usb::take_events();
                suspends += r.has(UsbEvent::suspend) ? 1u : 0u;
                resumes += r.has(UsbEvent::resume) ? 1u : 0u;
                Bare::pass(400);
            }
            wrong += suspends != 1u || resumes != 1u || Usb::suspended() ? 1u : 0u;
        }
        CHECK(wrong == 0u);
    }
    no_breach();
}

TEST_CASE("a bus reset while the device signals its wake-up: the signalling and the suspend are over") {
    Bare b;
    b.frame();
    host().suspend();
    b.until([] { return Usb::suspend_effective(); });
    REQUIRE(Usb::suspended());
    Usb::remote_wakeup(true);
    Bare::pass(1'000);   // 20 us, before the host has seen it
    host().reset_bus();
    b.until([&] { return b.resets == 2u; });
    CHECK(b.resets == 2u);
    CHECK_FALSE(Usb::suspended());
    CHECK((block().look(Regs::Cntr::reg) & Regs::Cntr::l2res.mask) == 0u);
    no_breach();
}

TEST_CASE("requests dropped at every stage: the device's answer to the next one is its own") {
    Desk::power<Suite>({.access = 8, .jitter = 3, .seed = 77});
    SimBus::attach(hand);
    REQUIRE(Suite::attach());
    REQUIRE(Suite::ask(UsbOrder::open, 0, 0, 0, 0, 1'000).ok());
    REQUIRE(Suite::turn_until(&Suite::configured, 10));
    unsigned dropped = 0;
    unsigned exact = 0;
    unsigned wrong = 0;
    for (const int first : {0, 1, 2}) {
        // Past the first request's whole length, some 20'000 cycles.
        for (uint32_t d = 0; d < 24'000u; d += 131u) {
            bool over = false;
            bool was_dropped = false;
            const auto end = [&](SimUsbTransfer& t) {
                over = true;
                was_dropped = t.end == SimUsbEnd::dropped;
            };
            if (first == 0) {
                host().control({.request_type = 0xC1, .request = 1, .value = 150, .index = 0, .length = 200}, {}, end);
            } else if (first == 1) {
                host().control({.request_type = 0x41, .request = 2, .value = 7, .index = 0, .length = 64}, pattern(7, 64), end);
            } else {
                host().control({.request_type = 0xC1, .request = 99, .value = 0, .index = 0, .length = 8}, {}, end);
            }
            hand.in_cycles(d, [&over] {
                if (!over) {
                    host().drop_control();
                }
            });
            const auto n = static_cast<uint16_t>(1u + d % 199u);
            SimUsbEnd how = SimUsbEnd::pending;
            Bytes got;
            host().control({.request_type = 0xC1, .request = 1, .value = n, .index = 0, .length = 200}, {}, [&](SimUsbTransfer& t) {
                how = t.end;
                got = t.in;
            });
            (void)Suite::turn_until([] { return host().waiting() == 0u; }, 30);
            REQUIRE(host().waiting() == 0u);
            dropped += was_dropped ? 1u : 0u;
            if (how == SimUsbEnd::done && got == pattern(n, n)) {
                ++exact;
            } else {
                ++wrong;
            }
        }
    }
    CHECK(wrong == 0u);
    CHECK(dropped > 100u);
    CHECK(exact == 3u * 184u);
    CHECK(Suite::detach());
    no_breach();
}

namespace {

/// Three pipes and the host's ends of them, everything at DATA0: a bulk OUT
/// with two buffers (1), a bulk IN (2), a number with both (3).
void claim(Bare& b) {
    REQUIRE(Usb::configure_endpoint(usb_ep_out(1), UsbEndpointType::bulk, 64));
    REQUIRE(Usb::configure_endpoint(usb_ep_in(2), UsbEndpointType::bulk, 64));
    REQUIRE(Usb::configure_endpoint(usb_ep_out(3), UsbEndpointType::bulk, 64));
    REQUIRE(Usb::configure_endpoint(usb_ep_in(3), UsbEndpointType::bulk, 64));
    for (const uint8_t a : {usb_ep_out(1), usb_ep_in(2), usb_ep_out(3), usb_ep_in(3)}) {
        host().open_pipe(a, 2, 64);
    }
    b.refills = 0;
}
void arm(Bare& b, uint8_t n) {
    b.refills = static_cast<uint16_t>(b.refills | (1u << n));
    CHECK(Usb::submit_out(n, 64) != UsbSubmit::refused);
    CHECK(Usb::submit_out(n, 64) != UsbSubmit::refused);
}

} // namespace

TEST_CASE("an OUT endpoint halted at every instant of its packets: none lost, none twice") {
    for (const uint8_t n : {uint8_t{1}, uint8_t{3}}) {
        for (const uint32_t access : {1u, 8u, 40u}) {
            CAPTURE(int{n});
            CAPTURE(access);
            Bare b({.access = access});
            claim(b);
            arm(b, n);
            Bytes sent;
            unsigned stalled = 0;
            unsigned wrong = 0;
            for (uint32_t d = 0; d < 3u * packet_cycles; d += 61u) {
                b.frame();
                const Bytes run = pattern(d, 192);
                size_t taken = 0;
                bool over = false;
                host().out(n, run, [&](SimUsbTransfer& t) {
                    taken = t.sent;
                    stalled += t.end == SimUsbEnd::stalled ? 1u : 0u;
                    over = true;
                });
                // Served for a while, then halted at an instant of its own.
                const uint64_t at = SimBus::now() + d;
                while (SimBus::now() < at) {
                    b.serve();
                }
                Usb::stall(usb_ep_out(n), true);
                // STALL, or the NAK of a packet that has just ended: never the
                // DISABLED a store computed a moment too early leaves.
                const size_t had = b.out[n].size();
                wrong += Usb::stalled(usb_ep_out(n)) && Bare::rx(n) != Stat::disabled ? 0u : 1u;
                b.until([&] { return over; });
                b.serve();
                wrong += !over || (taken < run.size() && Bare::rx(n) != Stat::stall) || !Usb::stalled(usb_ep_out(n)) ? 1u : 0u;
                // After the halt, the packet under way and, with two buffers,
                // the one before it nobody had read yet.
                wrong += b.out[n].size() - had > (n == 1u ? 2u : 1u) ? 1u : 0u;
                sent.insert(sent.end(), run.begin(), run.begin() + static_cast<ptrdiff_t>(taken));
                wrong += joined(b.out[n]) != sent ? 1u : 0u;
                // CLEAR_FEATURE: both toggles at DATA0, the armed receptions back.
                Usb::stall(usb_ep_out(n), false);
                host().open_pipe(usb_ep_out(n), 2, 64);
                wrong += Usb::stalled(usb_ep_out(n)) || Bare::rx(n) != Stat::valid || Usb::out_armed(n) != 2u ? 1u : 0u;
                if (wrong != 0u) {
                    CAPTURE(d);
                    CHECK(wrong == 0u);
                    break;
                }
            }
            CHECK(stalled > 20u);
        }
    }
    no_breach();
}

TEST_CASE("an IN endpoint halted at every instant of its packet: the packet once, before the halt or after it") {
    // The halt's store is its third access, and the block looks at the status
    // 116 cycles after the host was told to ask.
    for (const uint32_t access : {1u, 8u, 20u}) {
        CAPTURE(access);
        Bare b({.access = access});
        claim(b);
        unsigned before = 0;
        unsigned after = 0;
        unsigned wrong = 0;
        for (uint32_t d = 0; d < packet_cycles + 1'200u; d += 13u) {
            b.frame();
            const Bytes packet = pattern(d, 64);
            const unsigned gone = b.in[2];
            wrong += Usb::submit_in(2, packet) != UsbSubmit::offered ? 1u : 0u;
            Bytes got;
            SimUsbEnd end = SimUsbEnd::pending;
            host().in(2, 64, [&](SimUsbTransfer& t) {
                end = t.end;
                got = t.in;
            });
            Bare::pass(d);
            Usb::stall(usb_ep_in(2), true);
            wrong += Bare::tx(2) == Stat::disabled ? 1u : 0u;
            b.until([&] { return end != SimUsbEnd::pending; });
            b.serve();
            wrong += Bare::tx(2) != Stat::stall || !Usb::stalled(usb_ep_in(2)) ? 1u : 0u;
            const bool went = end == SimUsbEnd::done;
            (went ? before : after) += 1u;
            wrong += went != (b.in[2] == gone + 1u) || (went && got != packet) ? 1u : 0u;
            Usb::stall(usb_ep_in(2), false);
            host().open_pipe(usb_ep_in(2), 2, 64);
            wrong += Bare::tx(2) != (went ? Stat::nak : Stat::valid) ? 1u : 0u;
            if (!went) {
                end = SimUsbEnd::pending;
                host().in(2, 64, [&](SimUsbTransfer& t) {
                    end = t.end;
                    got = t.in;
                });
                b.until([&] { return end != SimUsbEnd::pending; });
                b.serve();
                wrong += end != SimUsbEnd::done || got != packet || b.in[2] != gone + 1u ? 1u : 0u;
            }
            // The packet after it, from DATA0 or DATA1 as the host has it.
            const Bytes next = pattern(d + 1u, 10);
            wrong += Usb::submit_in(2, next) != UsbSubmit::offered ? 1u : 0u;
            end = SimUsbEnd::pending;
            host().in(2, 64, [&](SimUsbTransfer& t) {
                end = t.end;
                got = t.in;
            });
            b.until([&] { return end != SimUsbEnd::pending; });
            b.serve();
            wrong += got != next ? 1u : 0u;
            if (wrong != 0u) {
                CAPTURE(d);
                CHECK(wrong == 0u);
                break;
            }
        }
        CHECK(before > 5u);
        CHECK(after > 2u);
    }
    no_breach();
}

TEST_CASE("the last packet of a halted endpoint served at every instant: no other one is taken") {
    // Two receptions armed, the halt while the first packet is on the wire,
    // its service at a moment of its own against the host's next tries.
    for (const uint8_t n : {uint8_t{1}, uint8_t{3}}) {
        CAPTURE(int{n});
        Bare b({.access = 40});
        claim(b);
        unsigned wrong = 0;
        for (uint32_t d = 0; d < packet_cycles + 100u; d += 31u) {
            b.frame();
            b.out[n].clear();
            while (Usb::out_armed(n) < 2u) {
                CHECK(Usb::submit_out(n, 64) != UsbSubmit::refused);
            }
            SimUsbEnd end = SimUsbEnd::pending;
            host().out(n, pattern(d, 256), [&end](SimUsbTransfer& t) { end = t.end; });
            Bare::pass(packet_cycles / 2u);
            wrong += block().in_flight() ? 0u : 1u;
            Usb::stall(usb_ep_out(n), true);
            Bare::pass(packet_cycles / 2u + 100u + d);
            b.until([&] { return end != SimUsbEnd::pending; });
            b.serve();  // the host may have had its STALL before the first service
            wrong += end != SimUsbEnd::stalled || b.out[n].size() != 1u || Bare::rx(n) != Stat::stall ? 1u : 0u;
            Usb::stall(usb_ep_out(n), false);
            host().open_pipe(usb_ep_out(n), 2, 64);
        }
        CHECK(wrong == 0u);
    }
    no_breach();
}

TEST_CASE("a packet submitted while a halt stands over a transaction under way is held") {
    // The transaction the block took before the halt's store writes NAK over
    // STALL when it ends: the driver's own halt is what holds the next packet.
    // An OUT on the wire, then an IN; the other direction's halt is at rest.
    for (const bool out : {true, false}) {
        CAPTURE(out);
        Bare b({.access = 1});
        claim(b);
        b.frame();
        CHECK(Usb::submit_in(2, pattern(1, 64)) == UsbSubmit::offered);
        CHECK(Usb::submit_out(3, 64) == UsbSubmit::offered);
        if (out) {
            host().out(3, pattern(2, 64), nullptr);
        } else {
            host().in(2, 64, nullptr);
        }
        Bare::pass(packet_cycles / 2u);
        REQUIRE(block().in_flight());
        Usb::stall(usb_ep_in(2), true);
        Usb::stall(usb_ep_out(3), true);
        // It ends, nobody serving.
        Bare::pass(3u * packet_cycles);
        CHECK(host().waiting() == 0u);
        CHECK(Bare::tx(2) == (out ? Stat::stall : Stat::nak));
        CHECK(Bare::rx(3) == (out ? Stat::nak : Stat::stall));
        CHECK(Usb::stalled(usb_ep_in(2)));
        CHECK(Usb::stalled(usb_ep_out(3)));
        CHECK(Usb::submit_out(3, 64) == UsbSubmit::held);
        CHECK(Bare::rx(3) == (out ? Stat::nak : Stat::stall));
        b.serve();
        CHECK(Bare::tx(2) == Stat::stall);
        CHECK(Bare::rx(3) == Stat::stall);
        CHECK(b.in[2] == (out ? 0u : 1u));
        CHECK(b.out[3].size() == (out ? 1u : 0u));
    }
    no_breach();
}

TEST_CASE("a halt set and cleared over a completion nobody has served: the packet once, the next ones after it") {
    for (const uint8_t n : {uint8_t{1}, uint8_t{3}}) {
        // The packet in the first buffer or in the second, one more reception
        // armed behind it or none, the release once or twice.
        for (unsigned shape = 0; shape < 8u; ++shape) {
            CAPTURE(int{n});
            CAPTURE(shape);
            Bare b({.access = 2});
            claim(b);
            Bytes sent;
            const auto send = [&](uint32_t seed, uint32_t bytes) {
                const Bytes run = pattern(seed, bytes);
                sent.insert(sent.end(), run.begin(), run.end());
                host().out(n, run, nullptr);
            };
            if ((shape & 1u) != 0u) {
                CHECK(Usb::submit_out(n, 64) == UsbSubmit::offered);
                send(1, 20);
                b.until([&] { return b.out[n].size() == 1u; });
            }
            CHECK(Usb::submit_out(n, 64) == UsbSubmit::offered);
            if ((shape & 2u) != 0u) {
                CHECK(Usb::submit_out(n, 64) == UsbSubmit::offered);
            }
            send(2, 33);
            Bare::pass(3u * packet_cycles + 48'000u);
            REQUIRE((Bare::chep(usb_ep_out(n)) & Chepr::vtrx.mask) != 0u);
            for (unsigned times = 0; times <= shape / 4u; ++times) {
                Usb::stall(usb_ep_out(n), true);
                Usb::stall(usb_ep_out(n), false);
            }
            host().open_pipe(usb_ep_out(n), 2, 64);
            CHECK((Bare::chep(usb_ep_out(n)) & (Chepr::statrx.mask | Chepr::dtogrx.mask)) == Chepr::statrx.of(Stat::nak));
            send(3, 64);
            Bare::pass(3u * packet_cycles);
            CHECK(host().waiting() == 1u);   // NAK until the packet is read
            const size_t more = (shape & 2u) != 0u ? 2u : 1u;
            b.serve();
            b.until([&] { return b.out[n].size() >= (shape & 1u) + more; });
            if ((shape & 2u) == 0u) {
                CHECK(Bare::rx(n) == Stat::nak);
                CHECK(Usb::submit_out(n, 64) == UsbSubmit::offered);
            }
            b.until([] { return host().waiting() == 0u; });
            CHECK(Usb::submit_out(n, 64) == UsbSubmit::offered);
            CHECK(Usb::submit_out(n, 64) != UsbSubmit::refused);
            send(4, 100);
            b.until([&] { return joined(b.out[n]).size() == sent.size(); });
            CHECK(joined(b.out[n]) == sent);
        }
    }
    no_breach();
}

TEST_CASE("a configuration taken away at every instant of a transaction: the next one starts clean") {
    unsigned late = 0;
    for (const bool served : {false, true}) {
        for (const uint8_t address : {usb_ep_out(1), usb_ep_in(2), usb_ep_out(3), usb_ep_in(3)}) {
            CAPTURE(served);
            CAPTURE(int{address});
            Bare b({.access = served ? 30u : 2u});   // the slower, the likelier an end between a read and its store
            const uint8_t n = address & 15u;
            const bool in = (address & 0x80u) != 0u;
            for (uint32_t d = 0; d < packet_cycles + 400u; d += 53u) {
                claim(b);
                b.out[n].clear();
                b.in[n] = 0;
                b.frame();
                if (in) {
                    (void)Usb::submit_in(n, pattern(1, 64));
                    host().in(n, 128, nullptr);
                } else {
                    (void)Usb::submit_out(n, 64);
                    host().out(n, pattern(1, 128), nullptr);
                }
                Bare::pass(d);
                const uint8_t r = Usb::register_of(address);
                Usb::deconfigure_endpoints();
                const uint64_t t0 = SimBus::now();
                host().cancel(address);
                // Disabled, or at the NAK of a completion that came as the
                // others were being disabled.
                const uint32_t left = block().look(Chepr::reg, r);
                CHECK(((left & (Chepr::statrx.mask | Chepr::stattx.mask)) == 0u ||
                       (left & (Chepr::vtrx.mask | Chepr::vttx.mask)) != 0u));
                CHECK(Chepr::statrx.in(left) != Stat::stall);
                CHECK(Chepr::stattx.in(left) != Stat::stall);
                if (served) {
                    // The vector meets the late completion first.
                    Bare::pass(packet_cycles + 100u);
                    const bool stood = (block().look(Chepr::reg, r) & (Chepr::vtrx.mask | Chepr::vttx.mask)) != 0u;
                    late += stood ? 1u : 0u;
                    b.serve();
                    if (stood) {
                        CHECK(block().look(Chepr::reg, r) == 0u);
                    }
                }
                claim(b);
                CHECK(SimBus::now() - t0 >= block().ns(usb_v4_transaction_ns));
                CHECK(b.out[n].empty());
                CHECK(b.in[n] == 0u);
                CHECK((Bare::chep(address) & (Chepr::vtrx.mask | Chepr::vttx.mask | Chepr::dtogtx.mask | Chepr::dtogrx.mask)) == 0u);
                CHECK((in ? Bare::tx(n) : Bare::rx(n)) == Stat::nak);
                b.serve();
                CHECK(b.out[n].empty());
                CHECK(b.in[n] == 0u);
                b.until([] { return host().waiting() == 0u; });
                // The new configuration's own packet, from DATA0.
                const Bytes fresh = pattern(d + 2u, 40);
                Bytes got;
                if (in) {
                    (void)Usb::submit_in(n, fresh);
                    host().in(n, 64, [&](SimUsbTransfer& t) { got = t.in; });
                    b.until([&] { return b.in[n] == 1u; });
                } else {
                    (void)Usb::submit_out(n, 64);
                    host().out(n, fresh, nullptr);
                    b.until([&] { return b.out[n].size() == 1u; });
                    got = joined(b.out[n]);
                }
                CHECK(got == fresh);
                Usb::deconfigure_endpoints();
            }
        }
    }
    CHECK(late > 20u);
    no_breach();
}

TEST_CASE("one register drained by its late completion, the claim after it does not wait") {
    Bare b({.access = 1});
    REQUIRE(Usb::configure_endpoint(usb_ep_in(2), UsbEndpointType::interrupt, 64));
    host().open_pipe(usb_ep_in(2), 2, 64);
    b.frame();
    (void)Usb::submit_in(2, pattern(1, 64));
    host().in(2, 64, nullptr);
    Bare::pass(packet_cycles - 400u);
    REQUIRE(block().in_flight());
    Usb::deconfigure_endpoints();
    Bare::pass(500);
    b.serve();
    const uint64_t t0 = SimBus::now();
    CHECK(Usb::configure_endpoint(usb_ep_in(2), UsbEndpointType::bulk, 64));
    CHECK(SimBus::now() - t0 < 200u);
    CHECK(b.in[2] == 0u);
    // A bus reset ends every transaction: nothing drains past one, on a core
    // that waits the whole time either.
    b.frame();
    (void)Usb::submit_in(2, pattern(1, 64));
    Usb::deconfigure_endpoints();
    host().reset_bus();
    b.until([&] { return b.resets == 2u; });
    REQUIRE(b.resets == 2u);
    Machine::waits_whole = true;
    const uint64_t t1 = SimBus::now();
    CHECK(Usb::configure_endpoint(usb_ep_in(2), UsbEndpointType::bulk, 64));
    CHECK(SimBus::now() - t1 < 200u);
    Machine::waits_whole = false;
    Usb::deconfigure_endpoints();
    // A register never enabled has nothing to drain.
    b.frame();
    CHECK(Usb::register_of(usb_ep_in(2)) == 0xFFu);
    no_breach();
}

// =============================================================================
// A wire that loses things
// =============================================================================

TEST_CASE("packets spoiled on the wire: counted, sent again by the host, every byte once") {
    Desk::power<Suite>({.access = 8});
    REQUIRE(Suite::attach());
    REQUIRE(Suite::ask(UsbOrder::open, 0, 0, 0, 0, 1'000).ok());
    REQUIRE(Suite::turn_until(&Suite::configured, 10));
    using Block = Suite::Usb;
    const auto run = [](uint32_t seed) {
        {
            const Suite::Far::Hold hold;
            Suite::Far::expect(1, seed);
            Suite::Far::send(2, 1'000, seed);
        }
        const bool out = Suite::ask(UsbOrder::out, 1, 1'000, seed).ok();
        const bool in = Suite::ask(UsbOrder::in, 2, 1'000, seed).ok();
        Suite::turn_for(2);
        return out && in && Suite::Far::out(1).bytes == 1'000u && Suite::Far::out(1).wrong == 0u && Suite::Far::out(1).packets == 16u &&
               Suite::Far::in(2).packets == 16u;
    };
    struct Spoil {
        const char* what;
        uint8_t endpoint;
        SimUsbFault fault;
        uint16_t errors;   ///< what ISTR.ERR tells the device of
        uint32_t repeats;
    };
    // A data packet with a wrong CRC gets no answer and an error; an ACK of
    // the host's that never comes is a time-out, also an error, and the packet
    // comes again with the toggle it had; the block's own ACK lost, the host
    // sends the same packet again and nobody is told.
    for (const Spoil& s : {Spoil{"OUT data", 0x01, SimUsbFault::out_crc, 2, 0}, Spoil{"IN data", 0x82, SimUsbFault::in_crc, 2, 0},
                           Spoil{"the host's ACK", 0x82, SimUsbFault::lost_ack, 2, 2}, Spoil{"the block's ACK", 0x01, SimUsbFault::lost_answer, 0, 0}}) {
        CAPTURE(s.what);
        const auto e0 = Block::tallies();
        const uint32_t silences = host().counts(s.endpoint).silences;
        const uint32_t repeats = host().counts(s.endpoint).repeats;
        host().fault(s.endpoint, s.fault, 1, 3);
        host().fault(s.endpoint, s.fault, 1, 9);
        CHECK(run(100u + s.endpoint));
        const auto e1 = Block::tallies();
        CHECK(since(e1.errors, e0.errors) == s.errors);
        CHECK(since(e1.overruns, e0.overruns) == 0u);
        CHECK(host().counts(s.endpoint).repeats - repeats == s.repeats);
        CHECK(host().counts(s.endpoint).silences - silences == (s.repeats == 0u ? 2u : 0u));
    }
    // The packet memory not served in time, either way (61.6.2).
    const auto e0 = Block::tallies();
    block().overruns = 2;
    CHECK(run(7));
    CHECK(since(Block::tallies().overruns, e0.overruns) == 2u);
    CHECK(since(Block::tallies().errors, e0.errors) == 0u);
    CHECK(Suite::detach());
    no_breach();
}

TEST_CASE("a setup packet that is not eight bytes: both directions stalled, the next one answered") {
    Bare b;
    host().short_setup = true;
    SimUsbEnd end = SimUsbEnd::pending;
    const auto over = [&end](SimUsbTransfer& t) { end = t.end; };
    host().control({.request_type = 0x00, .request = 9, .value = 1, .index = 0, .length = 0}, {}, over);
    b.until([&] { return end != SimUsbEnd::pending; });
    CHECK(end == SimUsbEnd::stalled);
    CHECK(b.setups == 0u);
    CHECK(Usb::stalled(usb_ep_in(0)));
    CHECK(Usb::stalled(usb_ep_out(0)));
    host().short_setup = false;
    end = SimUsbEnd::pending;
    host().control({.request_type = 0x12, .request = 0x34, .value = 0x5678, .index = 0x9ABC, .length = 0}, {}, over);
    b.until([&] { return b.setups == 1u; });
    const UsbSetup s = Usb::setup();
    CHECK(s.request_type == 0x12u);
    CHECK(s.request == 0x34u);
    CHECK(s.value == 0x5678u);
    CHECK(s.index == 0x9ABCu);
    CHECK(s.length == 0u);
    CHECK(Usb::submit_in(0, {}) == UsbSubmit::offered);
    b.until([&] { return end != SimUsbEnd::pending; });
    CHECK(end == SimUsbEnd::done);
    no_breach();
}

TEST_CASE("a data packet standing unserved on endpoint zero is no setup packet: the hand-over goes on") {
    Bare b;
    SimUsbEnd end = SimUsbEnd::pending;
    host().control({.request_type = 0x40, .request = 1, .value = 0, .index = 0, .length = 8}, pattern(3, 8),
                   [&end](SimUsbTransfer& t) { end = t.end; });
    b.until([&] { return b.setups == 1u; });
    REQUIRE(b.setups == 1u);
    CHECK(Usb::submit_out(0, 64) == UsbSubmit::offered);
    Bare::pass(3u * packet_cycles);
    REQUIRE((block().look(Chepr::reg, 0) & (Chepr::vtrx.mask | Chepr::setup.mask)) == Chepr::vtrx.mask);
    CHECK(Usb::submit_in(0, {}) == UsbSubmit::offered);
    b.until([&] { return end != SimUsbEnd::pending; });
    CHECK(end == SimUsbEnd::done);
    REQUIRE(b.out[0].size() == 1u);
    CHECK(b.out[0][0] == pattern(3, 8));
    no_breach();
}

TEST_CASE("a second packet on one endpoint within one call ends it, and is taken by the next") {
    // The service of a packet lasts longer here than the next one takes to
    // come: 16 words out of the packet memory at 200 cycles each.
    Bare b({.access = 200});
    claim(b);
    arm(b, 1);
    const Bytes run = pattern(5, 1'000);
    host().out(1, run, nullptr);
    b.until([&] { return joined(b.out[1]).size() == run.size(); });
    CHECK(joined(b.out[1]) == run);
    CHECK(b.more > 0u);
    no_breach();
}

// =============================================================================
// What the version offers beside what the driver uses
// =============================================================================

TEST_CASE("the block's isochronous endpoints, by their registers") {
    // 61.5.4: one direction a register, two buffers, no handshake, no NAK;
    // the packet just taken is in the buffer the toggle no longer names.
    Bare b;
    auto& regs = block().block;
    auto& pma = block().pma.word;
    using Type = Regs::Type;
    pma[2 * 5] = Regs::RxBd::room(64) | 0x400u;
    pma[2 * 5 + 1] = Regs::RxBd::room(64) | 0x440u;
    pma[2 * 6] = 0x480u | Regs::TxBd::count.of(8);
    pma[2 * 6 + 1] = 0x4C0u | Regs::TxBd::count.of(8);
    for (uint32_t i = 0; i < 2u; ++i) {
        pma[0x480 / 4 + i] = 0x1111'1111u;
        pma[0x4C0 / 4 + i] = 0x2222'2222u;
    }
    regs.CHEPR[5] = 5u | Chepr::utype.of(Type::isochronous) | Chepr::cleared_by_zero | Chepr::statrx.of(Stat::valid);
    regs.CHEPR[6] = 6u | Chepr::utype.of(Type::isochronous) | Chepr::cleared_by_zero | Chepr::stattx.of(Stat::valid);
    host().open_pipe(usb_ep_out(5), 1, 64);
    host().open_pipe(usb_ep_in(6), 1, 64);
    const Bytes run = pattern(1, 3 * 64);
    host().out(5, run, nullptr);
    std::vector<Bytes> read;
    for (int i = 0; i < 2; ++i) {
        host().in(6, 8, [&](SimUsbTransfer& t) { read.push_back(t.in); });
    }
    Bytes taken;
    std::vector<uint16_t> frames;
    for (unsigned turns = 0; turns < 200'000u && (taken.size() < run.size() || read.size() < 2u); ++turns) {
        const uint32_t istr = regs.ISTR;
        if ((istr & Regs::Istr::ctr.mask) == 0u) {
            continue;
        }
        const uint32_t r = istr & Regs::Istr::idn.mask;
        const uint32_t c = regs.CHEPR[r];
        regs.CHEPR[r] = UsbV4Chep::same(c) & ~(c & (Chepr::vtrx.mask | Chepr::vttx.mask));
        if (r == 5u) {
            frames.push_back(host().frame());
            Bare::pass(block().ns(800));
            const bool second = (c & Chepr::dtogrx.mask) == 0u;
            const uint32_t count = Regs::RxBd::count.in(pma[2 * 5 + (second ? 1 : 0)]);
            for (uint32_t i = 0; i < count; ++i) {
                taken.push_back(static_cast<uint8_t>(pma[(second ? 0x440u : 0x400u) / 4u + i / 4u] >> (8u * (i % 4u))));
            }
        }
    }
    CHECK(taken == run);
    REQUIRE(frames.size() == 3u);
    CHECK(frames[1] == ((frames[0] + 1u) & 0x7FFu));   // one a frame
    CHECK(frames[2] == ((frames[1] + 1u) & 0x7FFu));
    REQUIRE(read.size() == 2u);
    CHECK(read[0] == Bytes(8, 0x11));
    CHECK(read[1] == Bytes(8, 0x22));
    for (const uint8_t r : {5, 6}) {
        const uint32_t c = regs.CHEPR[r];
        regs.CHEPR[r] = UsbV4Chep::same(c) | (c & (Chepr::statrx.mask | Chepr::stattx.mask));
    }
    no_breach();
}

// =============================================================================
// The boot, the line and what the table powers
// =============================================================================

namespace {
/// A driver as a boot finds it, its statics fresh, with the calls a bare
/// device makes of it.
template <int tag>
using Fresh = UsbV4<SimUsb<tag>, SimUsbKernel::pll>;
constexpr SimClock<48'000'000> clock48{};
} // namespace

TEST_CASE("the cold line: a cold boot that finds the block's clock closed, until the pull-up rises") {
    Machine::reset(clock48.hz);
    Machine::cause = BootCause::power_on;
    using Cold = Fresh<10>;
    CHECK(Cold::boot_cause() == BootCause::power_on);
    CHECK(Cold::cold_line());
    Machine::cause = BootCause::software;   // read once
    CHECK(Cold::cold_line());
    REQUIRE(Cold::init<HostPlatform>(clock48));
    CHECK(Cold::cold_line());
    HostPlatform::ticks = 70;
    Cold::connect<HostPlatform>(true);
    CHECK_FALSE(Cold::cold_line());
    CHECK(Cold::raised_at() == 70u);
    CHECK(block().pulled_up());
    HostPlatform::ticks = 90;
    Cold::connect<HostPlatform>(false);
    CHECK(Cold::dropped_at() == 90u);
    CHECK_FALSE(block().pulled_up());
    HostPlatform::ticks = 95;
    Cold::release<HostPlatform>();
    CHECK(Cold::dropped_at() == 90u);   // it was down already
    CHECK_FALSE(Cold::cold_line());
    no_breach();

    // The first raise ends it even if nobody had asked.
    Machine::reset(clock48.hz);
    Machine::cause = BootCause::brown_out;
    using Unasked = Fresh<11>;
    REQUIRE(Unasked::init<HostPlatform>(clock48));
    Unasked::connect<HostPlatform>(true);
    CHECK_FALSE(Unasked::cold_line());
    Unasked::release<HostPlatform>();

    Machine::reset(clock48.hz);
    Machine::cause = BootCause::pin;
    CHECK_FALSE(Fresh<12>::cold_line());

    // A cold record and a block already running: a debugger's start.
    Machine::reset(clock48.hz);
    Machine::cause = BootCause::power_on;
    block().bus_clock(true);
    CHECK_FALSE(Fresh<13>::cold_line());
    no_breach();
}

TEST_CASE("the drop instant: stamped where the pull-up leaves the wire") {
    using One = Fresh<20>;
    Machine::reset(clock48.hz);
    HostPlatform::ticks = 5;
    REQUIRE(One::init<HostPlatform>(clock48));
    CHECK(One::dropped_at() == 5u);   // nothing vouched for the line before
    HostPlatform::ticks = 10;
    One::release<HostPlatform>();
    CHECK(One::dropped_at() == 5u);
    HostPlatform::ticks = 20;
    REQUIRE(One::init<HostPlatform>(clock48));
    CHECK(One::dropped_at() == 5u);
    One::connect<HostPlatform>(true);
    HostPlatform::ticks = 30;
    One::release<HostPlatform>();   // straight from attached
    CHECK(One::dropped_at() == 30u);
    CHECK_FALSE(block().pulled_up());
    no_breach();
}

TEST_CASE("the line taken down at a warm boot, whatever the last program left") {
    using Before = Fresh<30>;
    using After = Fresh<31>;
    Machine::reset(clock48.hz);
    REQUIRE(Before::init<HostPlatform>(clock48));
    Before::connect<HostPlatform>(true);
    CHECK(host().state() != Host::State::detached);
    SimBus::disable(Machine::irq);
    HostPlatform::ticks = 42;
    CHECK(After::line_down<HostPlatform>(clock48));
    CHECK(host().state() == Host::State::detached);
    CHECK(After::dropped_at() == 42u);
    CHECK_FALSE(After::clocked());
    CHECK_FALSE(SimBus::enabled(Machine::irq));
    CHECK(block().look(Regs::Bcdr::reg) == 0u);
    // init() after it finds a line already vouched for.
    HostPlatform::ticks = 50;
    REQUIRE(After::init<HostPlatform>(clock48));
    CHECK(After::dropped_at() == 42u);
    After::release<HostPlatform>();
    no_breach();
    Before::release<HostPlatform>();   // its hold on the line; the block is closed by now
    (void)SimBus::take_breaches();
}

TEST_CASE("the block brought up over one another program left on the bus: the pull-up falls, and nothing is left") {
    using Before = Fresh<32>;
    using After = Fresh<33>;
    Machine::reset(clock48.hz);
    REQUIRE(Before::init<HostPlatform>(clock48));
    REQUIRE(Before::configure_endpoint(usb_ep_out(1), UsbEndpointType::bulk, 64));
    Before::connect<HostPlatform>(true);
    REQUIRE(host().state() != Host::State::detached);
    HostPlatform::ticks = 42;
    REQUIRE(After::init<HostPlatform>(clock48));
    CHECK_FALSE(After::pulled_up());
    CHECK(host().state() == Host::State::detached);
    CHECK(After::dropped_at() == 42u);
    CHECK(After::registers_used() == 1u);
    CHECK(After::chep(1) == 0u);
    After::release<HostPlatform>();
    no_breach();
    Before::release<HostPlatform>();   // its hold on the line; the block is closed by now
    (void)SimBus::take_breaches();
}

TEST_CASE("a supply or an oscillator that never comes: false, the block left closed, and the next try good") {
    using One = Fresh<40>;
    Machine::reset(clock48.hz);
    Machine::power_fails = true;
    CHECK_FALSE(One::init<HostPlatform>(clock48));
    CHECK_FALSE(One::clocked());
    CHECK_FALSE(SimBus::enabled(Machine::irq));
    CHECK(Machine::powered_up == 1u);
    Machine::power_fails = false;
    CHECK(One::init<HostPlatform>(clock48));
    CHECK(SimBus::enabled(Machine::irq));
    One::release<HostPlatform>();
    CHECK(Machine::powered_down == 1u);
    CHECK_FALSE(block().supplied());
    CHECK_FALSE(block().padded());
    // Given back whole: in reset and in power-down, no clock.
    block().bus_clock(true);
    CHECK(uint32_t{block().block.CNTR} == (Regs::Cntr::usbrst.mask | Regs::Cntr::pdwn.mask));
    block().bus_clock(false);
    no_breach();
}

TEST_CASE("the interrupt line shared with another driver") {
    using One = Fresh<50>;
    using Line = StLine<SimChip, Machine::irq>;
    Machine::reset(clock48.hz);
    bool other = false;
    Line::take(other);
    REQUIRE(One::init<HostPlatform>(clock48));
    CHECK(SimBus::enabled(Machine::irq));
    One::release<HostPlatform>();
    CHECK(SimBus::enabled(Machine::irq));
    // The guard puts back what it found.
    {
        const One::LineGuard hold;
        CHECK_FALSE(SimBus::enabled(Machine::irq));
        {
            const One::LineGuard inner;
        }
        CHECK_FALSE(SimBus::enabled(Machine::irq));
    }
    CHECK(SimBus::enabled(Machine::irq));
    Line::give(other);
    CHECK_FALSE(SimBus::enabled(Machine::irq));

    // quiet(), from inside the vector: the line off, and the guard's end
    // does not bring it back.
    REQUIRE(One::init<HostPlatform>(clock48));
    {
        const One::LineGuard hold;
        One::quiet();
    }
    CHECK_FALSE(SimBus::enabled(Machine::irq));
    static unsigned entries;
    entries = 0;
    SimBus::handler(Machine::irq, [] { ++entries; });
    One::pend();
    CHECK(entries == 0u);
    One::release<HostPlatform>();
    SimBus::enable(Machine::irq);
    CHECK(entries == 1u);
    SimBus::disable(Machine::irq);
    no_breach();
}

// =============================================================================
// A configuration judged before the program exists
// =============================================================================
namespace fit_check {

constexpr std::array<uint8_t, 7> ep(uint8_t address, UsbEndpointType type, uint16_t max) {
    return usb_endpoint_descriptor(address, type, max, 1);
}
constexpr auto bulk = UsbEndpointType::bulk;
constexpr auto interrupt = UsbEndpointType::interrupt;

static_assert(usb_fit({}) == UsbFit::ok);
static_assert(usb_fit(usb_concat(ep(0x01, bulk, 64), ep(0x81, bulk, 64), ep(0x8F, interrupt, 1))) == UsbFit::ok);
static_assert(usb_fit(ep(0x80, bulk, 64)) == UsbFit::endpoint_zero);
static_assert(usb_fit(ep(0x81, UsbEndpointType::isochronous, 64)) == UsbFit::isochronous);
static_assert(usb_fit(ep(0x81, UsbEndpointType::control, 64)) == UsbFit::control);
static_assert(usb_fit(ep(0x81, bulk, 0)) == UsbFit::packet);
static_assert(usb_fit(ep(0x81, bulk, 65)) == UsbFit::packet);
static_assert(usb_fit(ep(0x81, bulk, 512)) == UsbFit::packet);
static_assert(usb_fit(usb_concat(ep(0x01, bulk, 64), ep(0x81, interrupt, 8))) == UsbFit::mixed_types);
static_assert(usb_fit(usb_concat(ep(0x81, interrupt, 8), ep(0x01, bulk, 64))) == UsbFit::mixed_types);
constexpr auto seven = usb_concat(ep(0x81, bulk, 64), ep(0x82, bulk, 64), ep(0x83, bulk, 64), ep(0x84, bulk, 64),
                                  ep(0x85, bulk, 64), ep(0x86, bulk, 64), ep(0x0F, bulk, 64), ep(0x8F, bulk, 64));
static_assert(usb_fit(seven) == UsbFit::ok);
static_assert(usb_fit(usb_concat(seven, ep(0x08, bulk, 64))) == UsbFit::registers);
static_assert(usb_fit(std::array<uint8_t, 2>{9, 2}) == UsbFit::malformed);
static_assert(usb_fit(std::array<uint8_t, 2>{1, 2}) == UsbFit::malformed);
static_assert(usb_fit(std::array<uint8_t, 2>{0, 5}) == UsbFit::malformed);

} // namespace fit_check

// =============================================================================
// The bytes both ends make for themselves
// =============================================================================
// test/test_usb_v4_host/host_cases.py holds the computer's script to the same.
namespace pattern_check {

template <uint32_t seed, uint32_t from, size_t n>
constexpr bool is(const std::array<uint8_t, n>& want) {
    for (uint32_t i = 0; i < n; ++i) {
        if (UsbPattern::byte(seed, from + i) != want[i]) {
            return false;
        }
    }
    return true;
}
static_assert(is<17, 0>(std::array<uint8_t, 9>{0xe0, 0xfe, 0xc2, 0x29, 0x73, 0x8d, 0x56, 0x0b, 0xfe}));
static_assert(is<4095, 1022>(std::array<uint8_t, 5>{0x94, 0x65, 0x74, 0x52, 0x53}));

} // namespace pattern_check

// =============================================================================
// The orders on a board's console
// =============================================================================
namespace {
/// A console of two strings.
struct Wire {
    static inline std::string sent{};
    static inline std::string comes{};
    static bool write_byte(uint8_t c) {
        sent += static_cast<char>(c);
        return true;
    }
    static bool read_byte(uint8_t& c) {
        if (comes.empty()) {
            return false;
        }
        c = static_cast<uint8_t>(comes.front());
        comes.erase(0, 1);
        return true;
    }
};
} // namespace

TEST_CASE("an order as a line of the console, and its answer in pieces") {
    using Link = UsbHostOnConsole<Wire>;
    Wire::sent.clear();
    Wire::comes = "= 3 77\nz";   // what an order finds on the line is not its answer
    Link::order(UsbOrder::out, 1, 4096, 17, 0);
    CHECK(Wire::sent == "host> out 1 4096 17 0\r\n");
    CHECK_FALSE(Link::answer().has_value());
    Wire::comes = "\r\n = 0 40";
    CHECK_FALSE(Link::answer().has_value());
    Wire::comes = "96\n";
    const auto a = Link::answer();
    REQUIRE(a.has_value());
    CHECK(a->ok());
    CHECK(a->value == 4096u);
    CHECK_FALSE(Link::answer().has_value());
    Link::order(UsbOrder::suspend);
    CHECK(Wire::sent == "host> out 1 4096 17 0\r\nhost> suspend 0 0 0 0\r\n");
    Wire::comes = "= 4 0\n";
    const auto b = Link::answer();
    REQUIRE(b.has_value());
    CHECK(b->status == UsbAnswer::Status::cannot);
    Link::order(UsbOrder::hello);
    Wire::comes = "= 9 0\n";
    CHECK(Link::answer().value_or(UsbAnswer{}).status == UsbAnswer::Status::failed);
}
