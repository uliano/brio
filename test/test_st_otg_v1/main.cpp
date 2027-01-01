// The suite of ST's USB OTG core, version 1 (test/st/otg_v1_suite.hpp), on
// the core's model with the simulated host at the other end of the cable
// (brio/host/sim_otg_v1.hpp): the letters a board runs, on processors from
// one that reaches a register in a cycle to one that takes two hundred, on
// both sizes of the core and both its revisions, under an AHB of 24, 48 and
// 96 MHz. A letter must pass on all of them, and neither the driver nor the
// device may break a rule on the way: the model lists each one broken
// (SimBus::breaches()).
//
// After the letters, what only a simulator can stage: a setup packet, a halt
// or a new configuration at each instant of a transfer, a wire that loses
// things, a boot of every kind, a core that does not answer.

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include <algorithm>
#include <array>
#include <functional>
#include <string>
#include <vector>

#include "../st/otg_v1_sim_desk.hpp"
#include "../st/otg_v1_suite.hpp"

using namespace brio;

namespace {

struct Core {
    const char* name;
    SimPace pace;
};
constexpr Core cores[] = {
    {"a register a cycle", {.access = 1}},
    {"a fast one", {.access = 4, .jitter = 3, .latency = 6, .seed = 11}},
    {"a Cortex-M's pace", {.access = 8, .jitter = 3, .latency = 12, .seed = 1234567}},
    {"slow", {.access = 48, .jitter = 24, .latency = 80, .seed = 5}},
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

template <typename Desk>
void every_letter(const Core& core) {
    using Suite = OtgV1Suite<Desk>;
    if (Desk::bench.letters().empty()) {
        Suite::letters();
    }
    for (const SimLetter& l : Desk::bench.letters()) {
        CAPTURE(l.key);
        CAPTURE(core.name);
        Desk::template power<Suite>(core.pace);
        const SimScore s = Desk::bench.run(l);
        INFO(s.text);
        CHECK(s.fail == 0u);
        CHECK(s.pass > 0u);
        CHECK(s.skipped == 0u);
        no_breach();
    }
}

} // namespace

TEST_CASE("the suite of the OTG core, version 1, on the model of the smallest") {
    for (const Core& core : cores) {
        every_letter<SimOtgDesk<>>(core);
    }
}

TEST_CASE("the suite on the core's other size, on its newer revision, and under other rates of the AHB") {
    every_letter<SimOtgDesk<0, sim_otg_fs_newer, 24'000'000>>(cores[1]);
    every_letter<SimOtgDesk<0, sim_otg_fs_newer, 48'000'000>>(cores[2]);
    every_letter<SimOtgDesk<0, sim_otg_hs, 48'000'000>>(cores[2]);
    every_letter<SimOtgDesk<0, sim_otg_hs_newer, 96'000'000>>(cores[3]);
}

TEST_CASE("the letters one after another on one machine, as a board runs them, in three orders") {
    using RowDesk = SimOtgDesk<1, sim_otg_fs, 48'000'000>;
    using RowSuite = OtgV1Suite<RowDesk>;
    if (RowDesk::bench.letters().empty()) {
        RowSuite::letters();
    }
    const auto& letters = RowDesk::bench.letters();
    const size_t n = letters.size();
    REQUIRE(n % 5u != 0u);   // or the shuffled order would leave letters out
    struct Order {
        const char* name;
        size_t (*at)(size_t i, size_t n);
    };
    constexpr Order orders[] = {
        {"as registered", [](size_t i, size_t) { return i; }},
        {"reversed", [](size_t i, size_t all) { return all - 1u - i; }},
        {"shuffled", [](size_t i, size_t all) { return (5u * i + 3u) % all; }},
    };
    RowDesk::power<RowSuite>({.access = 8, .jitter = 3, .latency = 12, .seed = 99});
    for (const Order& order : orders) {
        for (size_t i = 0; i < n; ++i) {
            const SimLetter& l = letters[order.at(i, n)];
            const SimScore s = RowDesk::bench.run(l);
            INFO("letter " << std::string(1, l.key) << ", " << order.name << "\n" << s.text);
            CHECK(s.fail == 0u);
            CHECK(s.pass > 0u);
            no_breach();
        }
    }
}

TEST_CASE("a core with no clock while the processor sleeps: letter u fails, and says where to look") {
    using Desk = SimOtgDesk<3, sim_otg_hs, 96'000'000>;
    using Suite = OtgV1Suite<Desk>;
    Suite::letters();
    Desk::power<Suite>(cores[1].pace);
    Desk::core_sleeps = true;
    const SimScore s = Desk::bench.run(Desk::bench.letters().back());
    Desk::core_sleeps = false;
    INFO(s.text);
    CHECK(s.fail >= 1u);
    CHECK(s.text.find("no clock while the processor sleeps") != std::string::npos);
    (void)SimBus::take_breaches();
}

// =============================================================================
// What only a simulator can stage: the instant
// =============================================================================

namespace {

using Host = SimOtgHost;
using Machine = SimOtgMachine;
using Regs = OtgV1Regs;
using Bytes = std::vector<uint8_t>;
using Stuck = SimOtgV1::Stuck;

Host& host() { return Machine::host(); }
SimOtgV1& core() { return Machine::model(); }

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

Bytes pattern(uint32_t seed, uint32_t n) { return SimOtgOrders::bytes(seed, n); }
Bytes joined(const std::vector<Bytes>& parts) {
    Bytes all;
    for (const Bytes& p : parts) {
        all.insert(all.end(), p.begin(), p.end());
    }
    return all;
}

/// The driver without the device above it: the core up, a host that only
/// does as it is told, the vector's verbs called from here with the line
/// off, and at a setup packet and at a reset what the device calls there.
/// Each packet reported is kept, in its order.
template <SimOtgKind kind>
struct BareOf {
    using Chip = SimOtg<2, kind>;
    using Usb = OtgV1<Chip>;
    static constexpr SimClock<48'000'000> clock{};

    std::vector<Bytes> out[4]{};
    unsigned in[4]{};
    uint16_t refills = 0;   ///< the OUT numbers whose every packet is answered with a new reception
    unsigned setups = 0;
    unsigned resets = 0;
    unsigned more = 0;

    explicit BareOf(const SimPace& pace = {.access = 4}) {
        Machine::reset(clock.hz, Chip::core, pace);
        host().enumerates = false;
        host().debounce_ms = host().reset_ms = 1;
        SimBus::attach(hand);
        SimBus::handler(Chip::irq, [] { SimBus::disable(Chip::irq); });   // the session's event, at once
        REQUIRE(Usb::template init<HostPlatform>(clock));
        SimBus::disable(Chip::irq);
        Usb::template connect<HostPlatform>(true);
        until([this] { return resets == 1u && host().state() == Host::State::enumerating; });
        REQUIRE(resets == 1u);
    }
    ~BareOf() { Usb::template release<HostPlatform>(); }

    void serve() {
        const UsbReport r = Usb::take_events();
        if (r.has(UsbEvent::reset)) {
            ++resets;
            Usb::withdraw_control();
            Usb::set_address(0);
            Usb::deconfigure_endpoints();
        }
        more += r.has(UsbEvent::more) ? 1u : 0u;
        for (uint8_t n = 0; n < 4u; ++n) {
            in[n] += (r.in_done >> n) & 1u;
            if (((r.out_done >> n) & 1u) != 0u) {
                const auto d = Usb::out_data(n);
                out[n].emplace_back(d.begin(), d.end());
                if (((refills >> n) & 1u) != 0u) {
                    (void)Usb::submit_out(n, 64);
                }
            }
        }
        if (r.has(UsbEvent::setup)) {
            ++setups;
            Usb::withdraw_control();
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
};
using Bare = BareOf<sim_otg_fs>;
using Usb = Bare::Usb;

/// A packet of 64 bytes on the wire, from its token to its handshake.
constexpr uint32_t packet_cycles = 4u * (35 + 2 + 35 + 512 + 7 + 19 + 2);

/// Three pipes and the host's ends of them, everything at DATA0: a bulk OUT
/// (1), a bulk IN (2), a number with both (3).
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
void arm(Bare& b, uint8_t n, unsigned credits = 8) {
    b.refills = static_cast<uint16_t>(b.refills | (1u << n));
    for (unsigned i = 0; i < credits; ++i) {
        CHECK(Usb::submit_out(n, 64) != UsbSubmit::refused);
    }
    b.serve();
}

} // namespace

TEST_CASE("a setup packet at every instant of endpoint zero's hand-over: nothing of the old request is left") {
    // The host drops a request and sends the next one while the answer to the
    // first is handed over. The second must find none of it: its first IN
    // token no bytes of the first's answer, and no stall but one stored
    // after its own token (the core clears a STALL there, and software has no
    // way to): before its data that one is not seen, in the few cycles after
    // them before the store it is told as `overtaken`.
    for (const bool at_token : {false, true}) {
        for (const uint32_t access : {1u, 4u, 12u}) {
            for (const int what : {0, 1, 2}) {
                unsigned overtaken = 0;
                unsigned offered = 0;
                unsigned wrong = 0;
                unsigned windows = 0;
                unsigned late = 0;
                Bare b({.access = access});
                core().nak_at_token = at_token;
                for (uint32_t d = 0; d < 1'400u; d += access + 2u) {
                    b.frame();
                    const unsigned before = b.setups;
                    host().control({.request_type = 0x80, .request = 6, .value = 1, .index = 0, .length = 64}, {}, nullptr);
                    b.until([&] { return b.setups != before; });
                    host().drop_control();
                    SimUsbEnd end = SimUsbEnd::pending;
                    Bytes got;
                    host().control({.request_type = 0x80, .request = 8, .value = 0, .index = 0, .length = 64}, {}, [&](SimUsbTransfer& t) {
                        end = t.end;
                        got = t.in;
                    });
                    Bare::pass(d);
                    const unsigned blind = core().blind_stalls() + core().blind_offers();
                    const UsbSubmit s = what == 0   ? Usb::submit_in(0, pattern(9, 30))
                                        : what == 1 ? Usb::submit_out(0, 64)
                                                    : Usb::stall_control();
                    const bool window = core().blind_stalls() + core().blind_offers() != blind ||
                                        (what == 2 && s == UsbSubmit::overtaken && Usb::stalled(usb_ep_in(0)));
                    windows += window ? 1u : 0u;
                    overtaken += s == UsbSubmit::overtaken ? 1u : 0u;
                    // The vector comes 20 us later: what stands on the
                    // endpoint meanwhile, the second request's token meets.
                    Bare::pass(960);
                    if (s == UsbSubmit::overtaken && what != 2) {
                        // Told, and shut again if it had been opened.
                        const uint32_t size = what == 0 ? core().look(Regs::Dieptsiz0::reg) : core().look(Regs::Doeptsiz0::reg);
                        late += (size & 0x7Fu) == (what == 0 ? 30u : 64u) ? 1u : 0u;
                        const uint32_t ctl = what == 0 ? core().look_in(0) : core().look_out(0);
                        wrong += (ctl & Regs::Diepctl::naksts.mask) == 0u ? 1u : 0u;
                    }
                    offered += s == UsbSubmit::offered ? 1u : 0u;
                    b.until([&] { return b.setups == before + 2u; });
                    wrong += b.setups != before + 2u || Usb::setup().request != 8u ? 1u : 0u;
                    if (window && what != 1) {
                        b.until([&] { return end != SimUsbEnd::pending; });
                        host().drop_control();
                        continue;
                    }
                    wrong += end != SimUsbEnd::pending ? 1u : 0u;
                    // The second request answered: its bytes, then its status.
                    wrong += Usb::submit_in(0, pattern(d, 20)) != UsbSubmit::offered ? 1u : 0u;
                    const unsigned gone = b.in[0];
                    b.until([&] { return b.in[0] != gone; });
                    (void)Usb::submit_out(0, 64);
                    b.until([&] { return end != SimUsbEnd::pending; });
                    wrong += end != SimUsbEnd::done || got != pattern(d, 20) ? 1u : 0u;
                }
                CAPTURE(at_token);
                CAPTURE(access);
                CAPTURE(what);
                CHECK(wrong == 0u);
                CHECK(overtaken > 0u);
                CHECK(offered > 0u);
                CHECK((what == 2 || late > 0u));   // one that landed between the stores and the second look
                CHECK((windows == 0u || what == 2 || at_token));
            }
        }
    }
    no_breach();
}

TEST_CASE("four setup packets with nobody serving: every one is taken, the last is answered") {
    using High = BareOf<sim_otg_hs>;   // which counts the one too many
    using Usb = High::Usb;
    High b;
    const uint32_t overruns = Usb::setup_overruns();
    for (uint8_t i = 1; i <= 4u; ++i) {
        host().control({.request_type = 0x80, .request = i, .value = i, .index = 0, .length = 10}, {}, nullptr);
        Bare::pass(48'000);
        if (i < 4u) {
            host().drop_control();
            CHECK(Usb::setup_count() == 3u - i);
        }
    }
    CHECK(Usb::setup_count() == 0u);
    CHECK(Usb::submit_in(0, {}) == UsbSubmit::overtaken);
    CHECK(Usb::submit_out(0, 64) == UsbSubmit::overtaken);
    CHECK(Usb::stall_control() == UsbSubmit::overtaken);
    CHECK_FALSE(Usb::stalled(usb_ep_in(0)));
    b.until([] { return Usb::setup().request == 4u; });
    CHECK(Usb::setup().request == 4u);
    b.until([&] { return b.setups != 0u; });
    CHECK(Usb::setup_count() == 3u);
    CHECK(Usb::setup_overruns() - overruns == 1u);
    CHECK(Usb::submit_in(0, pattern(1, 10)) == UsbSubmit::offered);
    b.until([&] { return b.in[0] == 1u; });
    CHECK(Usb::submit_out(0, 64) == UsbSubmit::offered);
    b.until([] { return host().waiting() == 0u; });
    CHECK(host().waiting() == 0u);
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
            while ((core().look(Regs::Gintsts::reg) & Regs::Gintsts::usbsusp.mask) == 0u) {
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

TEST_CASE("the clocks stopped through a suspend: after the resume neither stop stands, whoever takes it back") {
    for (const bool stand : {false, true}) {
        CAPTURE(stand);
        Bare b;
        core().gates_stand = stand;
        for (unsigned round = 0; round < 2u; ++round) {
            b.frame();
            host().suspend();
            b.until([] { return Usb::suspended(); });
            REQUIRE(Usb::suspended());
            // The program's word alone stops them, at the first suspend.
            Bare::pass(4'800);
            CHECK_FALSE(Usb::phy_suspended());
            if (round == 0u) {
                Usb::gate_clocks(true);
                Bare::pass(4'800);
                CHECK(Usb::phy_suspended());
            }
            host().resume();
            b.until([] { return !Usb::suspended(); });
            Bare::pass(30u * 48'000u);   // the host's 20 ms of signalling, and its silence
            b.serve();
            CHECK((core().look(Regs::Pcgcctl::reg) & (Regs::Pcgcctl::stppclk.mask | Regs::Pcgcctl::gatehclk.mask)) == 0u);
        }
    }
    no_breach();
}

TEST_CASE("a bus reset while the device signals its wake-up: the signalling and the suspend are over") {
    Bare b;
    b.frame();
    host().suspend();
    b.until([] { return Usb::suspended(); });
    REQUIRE(Usb::suspended());
    Usb::remote_wakeup(true);
    Bare::pass(1'000);   // 20 us, before the host has seen it
    host().reset_bus();
    b.until([&] { return b.resets == 2u; });
    CHECK(b.resets == 2u);
    CHECK_FALSE(Usb::suspended());
    CHECK((core().look(Regs::Dctl::reg) & Regs::Dctl::rwusig.mask) == 0u);
    no_breach();
}

TEST_CASE("requests dropped at every stage: the device's answer to the next one is its own") {
    using Desk = SimOtgDesk<3, sim_otg_fs, 48'000'000>;
    using Suite = OtgV1Suite<Desk>;
    Desk::power<Suite>({.access = 8, .jitter = 3, .seed = 77});
    SimBus::attach(hand);
    REQUIRE(Suite::attach());
    REQUIRE(Suite::ask(UsbOrder::open, 0, 0, 0, 0, 1'000).ok());
    REQUIRE(Suite::turn_until(&Suite::configured, 10));
    unsigned dropped = 0;
    unsigned exact = 0;
    unsigned blinded = 0;
    unsigned wrong = 0;
    unsigned rounds = 0;
    for (const int first : {0, 1, 2, 3}) {
        // Past the first request's whole length, some 20'000 cycles.
        for (uint32_t d = 0; d < 24'000u; d += 167u) {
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
            } else if (first == 2) {
                host().control({.request_type = 0xC1, .request = 99, .value = 0, .index = 0, .length = 8}, {}, end);
            } else {
                host().control({.request_type = 0x00, .request = 9, .value = 1, .index = 0, .length = 0}, {}, end);
            }
            const unsigned blind = core().blind_stalls();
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
            hand.at = SimBus::never;   // what it was to look at ends with this round
            REQUIRE(host().waiting() == 0u);
            ++rounds;
            dropped += was_dropped ? 1u : 0u;
            if (how == SimUsbEnd::done && got == pattern(n, n)) {
                ++exact;
            } else if (how == SimUsbEnd::stalled && core().blind_stalls() != blind) {
                ++blinded;   // the refusal of the first request stored inside the second's setup packet
            } else {
                ++wrong;
            }
        }
    }
    CHECK(wrong == 0u);
    CHECK(dropped > 100u);
    CHECK(exact + blinded == rounds);
    CHECK(blinded < 5u);
    CHECK(Suite::detach());
    no_breach();
}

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
                b.until([&] { return over; });
                b.until([&] { return core().rx_entries() == 0u; });
                b.serve();
                wrong += !over || !Usb::stalled(usb_ep_out(n)) ? 1u : 0u;
                sent.insert(sent.end(), run.begin(), run.begin() + static_cast<ptrdiff_t>(taken));
                wrong += joined(b.out[n]) != sent ? 1u : 0u;
                // CLEAR_FEATURE: both toggles at DATA0, the armed receptions back.
                Usb::stall(usb_ep_out(n), false);
                host().open_pipe(usb_ep_out(n), 2, 64);
                wrong += Usb::stalled(usb_ep_out(n)) || Usb::out_credits(n) != 8u || Usb::out_armed(n) == 0u ? 1u : 0u;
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
    for (const bool by_token : {false, true}) {
        for (const uint32_t access : {1u, 8u, 20u}) {
            CAPTURE(by_token);
            CAPTURE(access);
            Bare b({.access = access});
            // The NAK confirmed by an IN token alone: the host is asking, and
            // one comes.
            core().nak_needs_token = by_token;
            claim(b);
            unsigned before = 0;
            unsigned after = 0;
            unsigned wrong = 0;
            for (uint32_t d = 0; d < packet_cycles + 1'200u; d += by_token ? 23u : 13u) {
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
                b.until([&] { return end != SimUsbEnd::pending; });
                b.serve();
                wrong += !Usb::stalled(usb_ep_in(2)) ? 1u : 0u;
                const bool went = end == SimUsbEnd::done;
                (went ? before : after) += 1u;
                wrong += went != (b.in[2] == gone + 1u) || (went && got != packet) ? 1u : 0u;
                Usb::stall(usb_ep_in(2), false);
                host().open_pipe(usb_ep_in(2), 2, 64);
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
            CHECK(before > 2u);
            CHECK(after > 2u);
        }
    }
    no_breach();
}

TEST_CASE("a halt whose NAK is never confirmed: counted and recorded, and the packet goes after it") {
    Bare b;
    core().nak_needs_token = true;   // and no host is asking
    claim(b);
    b.frame();
    const uint32_t before = Usb::disable_runouts();
    const size_t released = Usb::release_runouts().size();
    REQUIRE(Usb::submit_in(2, pattern(7, 64)) == UsbSubmit::offered);
    Usb::stall(usb_ep_in(2), true);
    CHECK(Usb::stalled(usb_ep_in(2)));
    CHECK(Usb::disable_runouts() - before == 1u);
    CHECK(Usb::last_runout().wait == OtgWait::in_nak);
    CHECK(Usb::last_runout().endpoint == 2u);
    CHECK(Usb::release_runouts().size() == released);   // no release's
    Usb::stall(usb_ep_in(2), false);
    Bytes got;
    SimUsbEnd end = SimUsbEnd::pending;
    host().in(2, 64, [&](SimUsbTransfer& t) {
        end = t.end;
        got = t.in;
    });
    b.until([&] { return end != SimUsbEnd::pending; });
    CHECK(end == SimUsbEnd::done);
    CHECK(got == pattern(7, 64));
    no_breach();
}

TEST_CASE("an OUT endpoint whose packet is no whole number of words: every packet whole, its size the chapter's") {
    for (const uint16_t max : {uint16_t{1}, uint16_t{8}, uint16_t{10}, uint16_t{63}}) {
        CAPTURE(max);
        Bare b;
        REQUIRE(Usb::configure_endpoint(usb_ep_out(1), UsbEndpointType::interrupt, max));
        host().open_pipe(usb_ep_out(1), 3, max);
        arm(b, 1, 3);
        // Three whole packets in one transfer, a fourth and a short one after.
        const Bytes sent = pattern(max, 4u * max + max / 2u);
        bool over = false;
        host().out(1, sent, [&](SimUsbTransfer&) { over = true; });
        b.until([&] { return over; });
        b.until([&] { return core().rx_entries() == 0u; });
        b.serve();
        CHECK(over);
        CHECK(joined(b.out[1]) == sent);
    }
    no_breach();
}

TEST_CASE("two pipes filled with nobody serving: the receive FIFO full, the host waits, nothing lost") {
    Bare b;
    claim(b);
    arm(b, 1);
    arm(b, 3);
    const Bytes one = pattern(1, 1'500);
    const Bytes three = pattern(3, 1'500);
    host().out(1, one, nullptr);
    host().out(3, three, nullptr);
    Bare::pass(40u * packet_cycles);
    CHECK(core().full() > 0u);
    CHECK(core().rx_entries() >= 8u);
    b.until([] { return host().waiting() == 0u; });
    b.until([&] { return core().rx_entries() == 0u; });
    b.serve();
    CHECK(joined(b.out[1]) == one);
    CHECK(joined(b.out[3]) == three);
    CHECK(b.more > 0u);
    no_breach();
}

TEST_CASE("a detach over a full receive FIFO: every packet in it taken out and counted, the endpoints released") {
    const uint32_t runouts = Usb::disable_runouts();
    const uint32_t dropped = Usb::released_packets();
    Bare b;
    claim(b);
    arm(b, 1);
    arm(b, 3);
    host().out(1, pattern(1, 1'500), nullptr);
    host().out(3, pattern(3, 1'490), nullptr);
    Bare::pass(40u * packet_cycles);
    REQUIRE(core().full() > 0u);
    Usb::connect<HostPlatform>(false);
    CHECK(Usb::released_packets() - dropped >= 8u);   // what the FIFO is sized for
    CHECK(core().rx_entries() == 0u);
    CHECK((core().look_out(1) & Regs::Doepctl::epena.mask) == 0u);
    CHECK((core().look_out(3) & Regs::Doepctl::epena.mask) == 0u);
    CHECK_FALSE(core().gonak());
    CHECK(Usb::disable_runouts() == runouts);
    no_breach();
}

TEST_CASE("a transmit FIFO whose room comes late: the packet is held, and goes when it is there") {
    Bare b;
    claim(b);
    core().room_late = 3'000;
    Bytes got;
    const Bytes run = pattern(4, 200);
    host().in(2, 200, [&](SimUsbTransfer& t) { got = t.in; });
    const uint32_t waits = Usb::fifo_waits();
    unsigned gone = b.in[2];
    for (uint32_t at = 0; at < run.size(); at += 64u) {
        const uint32_t n = std::min<uint32_t>(64u, static_cast<uint32_t>(run.size()) - at);
        Bytes piece(run.begin() + at, run.begin() + at + n);
        CHECK(Usb::submit_in(2, piece) == UsbSubmit::offered);
        std::fill(piece.begin(), piece.end(), uint8_t{0});   // copied before submit_in() returned
        b.until([&] { return b.in[2] != gone; });
        gone = b.in[2];
    }
    b.until([] { return host().waiting() == 0u; });
    CHECK(got == run);
    CHECK(Usb::fifo_waits() - waits == 3u);
    CHECK((core().look(Regs::Diepempmsk::reg)) == 0u);
    // On endpoint zero the answer held is withdrawn with the rest.
    host().control({.request_type = 0x80, .request = 6, .value = 0, .index = 0, .length = 100}, {}, nullptr);
    b.until([&] { return b.setups == 1u; });
    CHECK(Usb::submit_in(0, pattern(1, 64)) == UsbSubmit::offered);
    b.until([&] { return b.in[0] == 1u; });
    CHECK(Usb::submit_in(0, pattern(2, 36)) == UsbSubmit::offered);
    CHECK(core().look(Regs::Diepempmsk::reg) == 1u);
    host().drop_control();
    Bytes fresh;
    host().control({.request_type = 0x80, .request = 7, .value = 0, .index = 0, .length = 100}, {}, [&](SimUsbTransfer& t) { fresh = t.in; });
    // Served no sooner than the setup packet is in, the held bytes still held.
    while ((core().look(Regs::Doeptsiz0::reg) >> 29) == 3u) {
        Bare::pass(16);
    }
    b.until([&] { return b.setups == 2u; });
    CHECK(core().look(Regs::Diepempmsk::reg) == 0u);
    CHECK(Usb::submit_in(0, pattern(3, 36)) == UsbSubmit::offered);
    b.until([&] { return b.in[0] == 2u; });
    (void)Usb::submit_out(0, 64);
    b.until([] { return host().waiting() == 0u; });
    CHECK(fresh == pattern(3, 36));
    no_breach();
}

namespace {

/// Traffic of one kind under way for `d` cycles, then `act`: the pipe's
/// endpoint address.
void traffic(Bare& b, uint8_t address, uint32_t d, bool served) {
    const uint8_t n = address & 15u;
    b.frame();
    if ((address & 0x80u) != 0u) {
        (void)Usb::submit_in(n, pattern(1, 64));
        host().in(n, 128, nullptr);
    } else {
        (void)Usb::submit_out(n, 64);
        (void)Usb::submit_out(n, 64);
        b.serve();
        host().out(n, pattern(1, 256), nullptr);
    }
    const uint64_t end = SimBus::now() + d;
    while (SimBus::now() < end) {
        if (served) {
            b.serve();
        }
        Bare::pass(40);
    }
}
/// Both ways over a configuration just made: the first packets, from DATA0.
void sound(Bare& b, uint32_t seed) {
    b.out[1].clear();
    b.out[3].clear();
    arm(b, 1, 2);
    arm(b, 3, 2);
    Bytes got2;
    Bytes got3;
    const Bytes run = pattern(seed, 100);
    CHECK(Usb::submit_in(2, pattern(seed, 40)) == UsbSubmit::offered);
    CHECK(Usb::submit_in(3, pattern(seed + 1u, 41)) == UsbSubmit::offered);
    host().out(1, run, nullptr);
    host().out(3, run, nullptr);
    host().in(2, 64, [&](SimUsbTransfer& t) { got2 = t.in; });
    host().in(3, 64, [&](SimUsbTransfer& t) { got3 = t.in; });
    b.until([] { return host().waiting() == 0u; });
    b.until([&] { return core().rx_entries() == 0u; });
    b.serve();
    CHECK(joined(b.out[1]) == run);
    CHECK(joined(b.out[3]) == run);
    CHECK(got2 == pattern(seed, 40));
    CHECK(got3 == pattern(seed + 1u, 41));
}

} // namespace

TEST_CASE("a configuration taken away at every instant of a transaction: the next one starts clean") {
    const uint32_t runouts = Usb::disable_runouts();
    for (const bool served : {false, true}) {
        for (const uint8_t address : {usb_ep_out(1), usb_ep_in(2), usb_ep_out(3), usb_ep_in(3)}) {
            CAPTURE(served);
            CAPTURE(int{address});
            Bare b({.access = served ? 20u : 2u});
            const uint32_t dropped = Usb::released_packets();
            for (uint32_t d = 0; d < 2u * packet_cycles; d += 97u) {
                CAPTURE(d);
                claim(b);
                traffic(b, address, d, served);
                Usb::deconfigure_endpoints();
                host().cancel(address);
                CHECK(core().rx_entries() == 0u);
                for (uint8_t n = 1; n < 4u; ++n) {
                    CHECK((core().look_in(n) & (Regs::Diepctl::epena.mask | Regs::Diepctl::usbaep.mask)) == 0u);
                    CHECK((core().look_out(n) & (Regs::Doepctl::epena.mask | Regs::Doepctl::usbaep.mask)) == 0u);
                    CHECK(core().tx_words(n) == 0u);
                }
                CHECK_FALSE(core().gonak());
                b.until([] { return host().waiting() == 0u; });
                claim(b);
                sound(b, d);
                Usb::deconfigure_endpoints();
            }
            if ((address & 0x80u) == 0u && !served) {
                CHECK(Usb::released_packets() != dropped);
            }
        }
    }
    CHECK(Usb::disable_runouts() == runouts);
    no_breach();
}

TEST_CASE("a bus reset at every instant of a transaction: the endpoints gone, the next configuration clean") {
    const uint32_t runouts = Usb::disable_runouts();
    for (const uint8_t address : {usb_ep_out(1), usb_ep_in(3), uint8_t{0}}) {
        CAPTURE(int{address});
        Bare b;
        for (uint32_t d = 0; d < 2u * packet_cycles; d += 149u) {
            CAPTURE(d);
            Usb::deconfigure_endpoints();
            claim(b);
            if (address == 0u) {
                const unsigned before = b.setups;
                b.frame();
                host().control({.request_type = 0x80, .request = 6, .value = 1, .index = 0, .length = 64}, {}, nullptr);
                b.until([&] { return b.setups != before; });
                (void)Usb::submit_in(0, pattern(1, 64));
                Bare::pass(d);
            } else {
                traffic(b, address, d, false);
            }
            const unsigned resets = b.resets;
            host().reset_bus();
            b.until([&] { return b.resets != resets; });
            CHECK(b.resets == resets + 1u);
            CHECK(core().tx_words(0) == 0u);
            CHECK((core().look_in(0) & Regs::Diepctl0::epena.mask) == 0u);
            b.until([] { return host().state() == Host::State::enumerating; });
            claim(b);
            sound(b, d);
        }
    }
    CHECK(Usb::disable_runouts() == runouts);
    no_breach();
}

TEST_CASE("the pull-up dropped at every instant of a transaction: every endpoint released first") {
    const uint32_t runouts = Usb::disable_runouts();
    for (const uint8_t address : {usb_ep_out(1), usb_ep_in(2)}) {
        CAPTURE(int{address});
        for (uint32_t d = 0; d < packet_cycles + 400u; d += 83u) {
            CAPTURE(d);
            Bare b;
            claim(b);
            traffic(b, address, d, false);
            Usb::connect<HostPlatform>(false);
            CHECK_FALSE(core().pulled_up());
            CHECK((core().look_out(1) & Regs::Doepctl::epena.mask) == 0u);
            CHECK((core().look_in(2) & Regs::Diepctl::epena.mask) == 0u);
        }
    }
    CHECK(Usb::disable_runouts() == runouts);
    no_breach();
}

TEST_CASE("endpoint zero's data popped by a release is still the vector's to report") {
    Bare b;
    unsigned kept = 0;
    for (uint32_t d = 0; d < 6'000u; d += 41u) {
        CAPTURE(d);
        claim(b);
        arm(b, 1);
        const unsigned before = b.setups;
        b.out[0].clear();
        b.frame();
        SimUsbEnd end = SimUsbEnd::pending;
        host().control({.request_type = 0x40, .request = 1, .value = 0, .index = 0, .length = 50}, pattern(d, 50),
                       [&end](SimUsbTransfer& t) { end = t.end; });
        b.until([&] { return b.setups != before; });
        CHECK(Usb::submit_out(0, 64) == UsbSubmit::offered);
        Bare::pass(d);
        SimBus::clear_pending(Bare::Chip::irq);
        const size_t stood = core().rx_entries();
        Usb::deconfigure_endpoints();
        if (stood != 0u) {
            ++kept;
            CHECK(SimBus::pending(Bare::Chip::irq));
        }
        b.until([&] { return !b.out[0].empty(); });
        REQUIRE(b.out[0].size() == 1u);
        CHECK(b.out[0][0] == pattern(d, 50));
        CHECK(Usb::submit_in(0, {}) == UsbSubmit::offered);
        b.until([&] { return end != SimUsbEnd::pending; });
        CHECK(end == SimUsbEnd::done);
        host().cancel(usb_ep_out(1));
    }
    CHECK(kept > 10u);
    no_breach();
}

// =============================================================================
// A wire that loses things
// =============================================================================

TEST_CASE("packets spoiled on the wire: sent again by the host, every byte once") {
    using Desk = SimOtgDesk<3, sim_otg_fs, 48'000'000>;
    using Suite = OtgV1Suite<Desk>;
    Desk::power<Suite>({.access = 8});
    REQUIRE(Suite::attach());
    REQUIRE(Suite::ask(UsbOrder::open, 0, 0, 0, 0, 1'000).ok());
    REQUIRE(Suite::turn_until(&Suite::configured, 10));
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
        uint32_t repeats;
    };
    // A data packet with a wrong CRC gets no answer; an ACK of the host's that
    // never comes brings the packet again with the toggle it had; the core's
    // own ACK lost, the host sends the same packet again and nobody is told.
    for (const Spoil& s : {Spoil{"OUT data", 0x01, SimUsbFault::out_crc, 0}, Spoil{"IN data", 0x82, SimUsbFault::in_crc, 0},
                           Spoil{"the host's ACK", 0x82, SimUsbFault::lost_ack, 2}, Spoil{"the core's ACK", 0x01, SimUsbFault::lost_answer, 0}}) {
        CAPTURE(s.what);
        const uint32_t silences = host().counts(s.endpoint).silences;
        const uint32_t repeats = host().counts(s.endpoint).repeats;
        host().fault(s.endpoint, s.fault, 1, 3);
        host().fault(s.endpoint, s.fault, 1, 9);
        CHECK(run(100u + s.endpoint));
        CHECK(host().counts(s.endpoint).repeats - repeats == s.repeats);
        CHECK(host().counts(s.endpoint).silences - silences == (s.repeats == 0u ? 2u : 0u));
    }
    // On endpoint zero the core reports the host's silence, each by itself.
    const uint32_t silent = Suite::Usb::timeouts();
    host().fault(0, SimUsbFault::lost_ack, 2, 0);
    CHECK(Suite::ask(UsbOrder::read, 100, 100, 100).ok());
    CHECK(Suite::Usb::timeouts() - silent == 2u);
    CHECK(Suite::detach());
    no_breach();
}

TEST_CASE("a setup packet that is not eight bytes: not taken, the next one answered") {
    Bare b;
    host().short_setup = true;
    SimUsbEnd end = SimUsbEnd::pending;
    const auto over = [&end](SimUsbTransfer& t) { end = t.end; };
    host().control({.request_type = 0x00, .request = 9, .value = 1, .index = 0, .length = 0}, {}, over);
    b.until([&] { return end != SimUsbEnd::pending; });
    CHECK(end == SimUsbEnd::failed);
    CHECK(b.setups == 0u);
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

// =============================================================================
// The boot, the line, and a core that does not answer
// =============================================================================

namespace {
/// A driver as a boot finds it, its statics fresh, with the calls a bare
/// device makes of it.
template <int tag, SimOtgKind kind = sim_otg_fs>
using Fresh = OtgV1<SimOtg<tag, kind>>;
constexpr SimClock<48'000'000> clock48{};
void boot(const SimOtgKind& kind = sim_otg_fs) {
    Machine::reset(clock48.hz, kind);
    SimBus::handler(Machine::irq, [] { SimBus::disable(Machine::irq); });
    host().enumerates = false;
}
} // namespace

TEST_CASE("the cold line: a cold boot that finds the core's clock closed, until the pull-up rises") {
    boot();
    Machine::cause = BootCause::power_on;
    using Cold = Fresh<10>;
    CHECK(Cold::boot_cause() == BootCause::power_on);
    CHECK(Cold::cold_line());
    Machine::cause = BootCause::software;   // read once
    CHECK(Cold::cold_line());
    SimBus::handler(Machine::irq, [] { (void)Cold::take_events(); });
    REQUIRE(Cold::init<HostPlatform>(clock48));
    CHECK(Cold::cold_line());
    HostPlatform::ticks = 70;
    Cold::connect<HostPlatform>(true);
    CHECK_FALSE(Cold::cold_line());
    CHECK(Cold::raised_at() == 70u);
    CHECK(core().pulled_up());
    HostPlatform::ticks = 90;
    Cold::connect<HostPlatform>(false);
    CHECK(Cold::dropped_at() == 90u);
    CHECK_FALSE(core().pulled_up());
    HostPlatform::ticks = 95;
    Cold::release<HostPlatform>();
    CHECK(Cold::dropped_at() == 90u);   // it was down already
    CHECK_FALSE(Cold::cold_line());
    no_breach();

    boot();
    Machine::cause = BootCause::pin;
    CHECK_FALSE(Fresh<12>::cold_line());

    // A cold record and a core already running: a debugger's start.
    boot();
    Machine::cause = BootCause::power_on;
    core().bus_clock(true);
    CHECK_FALSE(Fresh<13>::cold_line());
    no_breach();
}

TEST_CASE("the drop instant: stamped where the pull-up leaves the wire") {
    using One = Fresh<20>;
    boot();
    SimBus::handler(Machine::irq, [] { (void)One::take_events(); });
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
    CHECK_FALSE(core().pulled_up());
    no_breach();
}

TEST_CASE("the line taken down at a warm boot, whatever the last program left, on both revisions") {
    const auto warm = []<typename Before, typename After>(const SimOtgKind& kind) {
        boot(kind);
        SimBus::handler(Machine::irq, [] { (void)Before::take_events(); });
        REQUIRE(Before::template init<HostPlatform>(clock48));
        Before::template connect<HostPlatform>(true);
        CHECK(host().state() != Host::State::detached);
        CHECK(SimBus::enabled(Machine::irq));   // as a debugger leaves it, which starts an image without a reset
        HostPlatform::ticks = 42;
        CHECK(After::template line_down<HostPlatform>(clock48));
        CHECK(host().state() == Host::State::detached);
        CHECK(After::dropped_at() == 42u);
        CHECK_FALSE(After::clocked());
        CHECK_FALSE(SimBus::enabled(Machine::irq));
        CHECK(core().look(Regs::Gccfg::reg) == 0u);
        // init() after it finds a line already vouched for.
        SimBus::handler(Machine::irq, [] { (void)After::take_events(); });
        HostPlatform::ticks = 50;
        REQUIRE(After::template init<HostPlatform>(clock48));
        CHECK(After::dropped_at() == 42u);
        After::template release<HostPlatform>();
        no_breach();
        // And brought up straight over the last program's: the pull-up falls.
        SimBus::handler(Machine::irq, [] { (void)Before::take_events(); });
        REQUIRE(Before::template init<HostPlatform>(clock48));
        REQUIRE(Before::configure_endpoint(usb_ep_out(1), UsbEndpointType::bulk, 64));
        Before::template connect<HostPlatform>(true);
        REQUIRE(host().state() != Host::State::detached);
        After::template init<HostPlatform>(clock48);
        CHECK_FALSE(After::pulled_up());
        CHECK(host().state() == Host::State::detached);
        CHECK((core().look_out(1) & Regs::Doepctl::usbaep.mask) == 0u);
        After::template release<HostPlatform>();
        no_breach();
    };
    warm.operator()<Fresh<30>, Fresh<31>>(sim_otg_fs);
    warm.operator()<Fresh<32, sim_otg_hs_newer>, Fresh<33, sim_otg_hs_newer>>(sim_otg_hs_newer);
}

TEST_CASE("a core that never comes out of its reset or ends a flush: false, given back closed, and the next try good") {
    using One = Fresh<40>;
    for (const Stuck what : {Stuck::idle, Stuck::core, Stuck::tx, Stuck::rx}) {
        CAPTURE(static_cast<int>(what));
        boot();
        SimBus::handler(Machine::irq, [] { (void)One::take_events(); });
        core().stuck = what;
        CHECK_FALSE(One::init<HostPlatform>(clock48));
        CHECK_FALSE(One::clocked());
        CHECK_FALSE(SimBus::enabled(Machine::irq));
        core().stuck = Stuck::no;
        CHECK(One::init<HostPlatform>(clock48));
        CHECK(SimBus::enabled(Machine::irq));
        One::release<HostPlatform>();
        no_breach();
    }
}

TEST_CASE("the waits of a release at their bound: counted, recorded, and the endpoint not claimed again") {
    const uint32_t before = Usb::disable_runouts();
    {
        // The pull-up down in the middle of a packet, the endpoints not
        // released first: the global OUT NAK never holds (measured).
        Bare b;
        claim(b);
        arm(b, 1, 2);
        host().out(1, pattern(1, 128), nullptr);
        while (!core().in_flight()) {
            Bare::pass(16);
        }
        // The soft disconnect alone, the way the driver does not.
        core().block.DCTL = Regs::Dctl::sdis.mask;
        Usb::deconfigure_endpoints();
        const auto list = Usb::release_runouts();
        REQUIRE(list.size() == 2u);
        CHECK(list[0].wait == OtgWait::out_nak);
        CHECK(list[1].wait == OtgWait::out_disable);
        CHECK(list[1].endpoint == 1u);
        CHECK((list[1].ctl & Regs::Doepctl::epena.mask) != 0u);
        CHECK(Usb::last_runout().wait == OtgWait::out_disable);
        CHECK(Usb::disable_runouts() - before == 2u);
        CHECK_FALSE(Usb::configure_endpoint(usb_ep_out(1), UsbEndpointType::bulk, 64));
        CHECK(Usb::configure_endpoint(usb_ep_in(1), UsbEndpointType::bulk, 64));
        (void)SimBus::take_breaches();   // the disable outside the NAK
    }
    // The core's reset is the way back.
    {
        Bare b;
        claim(b);
        sound(b, 5);
        CHECK(Usb::disable_runouts() - before == 2u);
        // The receive FIFO's flush, in a bus reset's release.
        arm(b, 1, 2);
        core().stuck = Stuck::rx;
        host().reset_bus();
        b.until([&] { return b.resets == 2u; });
        const auto list = Usb::release_runouts();
        REQUIRE(list.size() == 1u);
        CHECK(list[0].wait == OtgWait::rx_flush);
        CHECK(Usb::disable_runouts() - before == 3u);
    }
    no_breach();
}

TEST_CASE("the interrupt line: the guard puts back what it found, and a pend waits") {
    using One = Fresh<50>;
    boot();
    static unsigned entries;
    entries = 0;
    SimBus::handler(Machine::irq, [] {
        ++entries;
        (void)One::take_events();
    });
    REQUIRE(One::init<HostPlatform>(clock48));
    CHECK(One::sessions() == 1u);   // the session init() began, heard at once
    CHECK(SimBus::enabled(Machine::irq));
    entries = 0;
    {
        const One::LineGuard hold;
        CHECK_FALSE(SimBus::enabled(Machine::irq));
        {
            const One::LineGuard inner;
        }
        CHECK_FALSE(SimBus::enabled(Machine::irq));
        One::pend();
        CHECK(entries == 0u);
    }
    CHECK(entries == 1u);
    CHECK(SimBus::enabled(Machine::irq));
    One::quiet();
    CHECK_FALSE(SimBus::enabled(Machine::irq));
    One::release<HostPlatform>();
    CHECK_FALSE(SimBus::enabled(Machine::irq));
    no_breach();
}

TEST_CASE("the events no letter judges: a session, a mode mismatch and an OTG event, counted once and acknowledged") {
    const uint32_t sessions = Usb::sessions();
    Bare b;
    CHECK(Usb::sessions() - sessions == 1u);
    const uint32_t mismatches = Usb::mode_mismatches();
    const uint32_t events = Usb::otg_events();
    core().event(Regs::Gintsts::mmis.mask, Regs::Gotgint::sedet.mask);
    b.serve();
    b.serve();
    CHECK(Usb::mode_mismatches() - mismatches == 1u);
    CHECK(Usb::otg_events() - events == 1u);
    no_breach();
}

// =============================================================================
// A configuration judged before the program exists, and the core's figures
// =============================================================================
namespace fit_check {

constexpr std::array<uint8_t, 7> ep(uint8_t address, UsbEndpointType type, uint16_t max) {
    return usb_endpoint_descriptor(address, type, max, 1);
}
constexpr auto bulk = UsbEndpointType::bulk;
constexpr auto interrupt = UsbEndpointType::interrupt;
constexpr OtgFit fit(std::span<const uint8_t> c, uint8_t endpoints = 4, uint16_t words = 320) {
    return otg_fit(c, endpoints, words);
}

static_assert(fit({}) == OtgFit::ok);
static_assert(fit(usb_concat(ep(0x01, bulk, 64), ep(0x81, interrupt, 64), ep(0x83, interrupt, 1))) == OtgFit::ok);
static_assert(fit(ep(0x80, bulk, 64)) == OtgFit::endpoint_zero);
static_assert(fit(ep(0x84, bulk, 64)) == OtgFit::number);
static_assert(fit(ep(0x04, bulk, 64)) == OtgFit::number);
static_assert(fit(ep(0x85, bulk, 64), 6) == OtgFit::ok);
static_assert(fit(ep(0x81, UsbEndpointType::isochronous, 64)) == OtgFit::isochronous);
static_assert(fit(ep(0x81, UsbEndpointType::control, 64)) == OtgFit::control);
static_assert(fit(ep(0x81, bulk, 0)) == OtgFit::packet);
static_assert(fit(ep(0x81, bulk, 65)) == OtgFit::packet);
static_assert(fit(ep(0x81, bulk, 512)) == OtgFit::packet);
static_assert(fit(usb_concat(ep(0x81, bulk, 64), ep(0x81, bulk, 64))) == OtgFit::twice);
static_assert(fit(std::array<uint8_t, 2>{9, 2}) == OtgFit::malformed);
static_assert(fit(std::array<uint8_t, 2>{1, 2}) == OtgFit::malformed);
static_assert(fit(std::array<uint8_t, 2>{0, 5}) == OtgFit::malformed);
// The RAM: 151 words for receiving and 16 for endpoint zero on four numbers,
// then 16 an IN endpoint at the least, whatever its packet.
constexpr auto three = usb_concat(ep(0x81, bulk, 64), ep(0x82, interrupt, 1), ep(0x83, bulk, 64));
static_assert(fit(three, 4, 151 + 16 + 48) == OtgFit::ok);
static_assert(fit(three, 4, 151 + 16 + 47) == OtgFit::fifo);

static_assert(otg_rx_words(4) == 151 && otg_rx_words(6) == 153 && otg_rx_words(9) == 156);
static_assert(otg_tx_words_for(1) == 16 && otg_tx_words_for(64) == 16);

// RM0383 table 132, each row's first rate and the last below it.
struct Row {
    uint32_t from;
    uint8_t code;
};
constexpr Row table_132[] = {{14'200'000, 0xF}, {15'000'000, 0xE}, {16'000'000, 0xD}, {17'200'000, 0xC}, {18'500'000, 0xB},
                             {20'000'000, 0xA}, {21'800'000, 0x9}, {24'000'000, 0x8}, {27'500'000, 0x7}, {32'000'000, 0x6}};
// RM0090 table 213, the OTG_HS's: 0x9 from 30 MHz.
constexpr uint32_t table_213_from = 30'000'000;
constexpr uint8_t table_213 = 0x9;
constexpr bool turnarounds() {
    uint8_t below = 0;
    for (const Row& r : table_132) {
        if (otg_turnaround_for(r.from) != r.code || otg_turnaround_for(r.from - 1u) != below) {
            return false;
        }
        // The OTG_HS: no less than either table asks.
        const uint8_t high = otg_turnaround_for(r.from, true);
        if (high < r.code || high > 0xFu || (r.from >= table_213_from && high != table_213) ||
            (r.code >= table_213 && high != r.code)) {
            return false;
        }
        below = r.code;
    }
    return otg_turnaround_for(180'000'000) == 0x6 && otg_turnaround_for(180'000'000, true) == table_213 &&
           otg_turnaround_for(table_213_from, true) == table_213 && otg_turnaround_for(14'199'999, true) == 0;
}
static_assert(turnarounds());

} // namespace fit_check
