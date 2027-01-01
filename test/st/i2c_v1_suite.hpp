/*
 * i2c_v1_suite.hpp
 *
 * The test suite of ST's I2C, version 1 (brio/st/i2c_v1.hpp): one set of
 * letters for every chip that carries the block, and for its model on a PC.
 * It judges the driver against the block's description, the manual's (RM0090
 * chapter 27: section numbers below are that manual's) and the registers'
 * (brio/st/regs/i2c_v1.hpp), and it judges nothing else: not the core that
 * runs it, not its compiler, not the family's other drivers.
 *
 * THE BUS is two instances of one chip on two wires, SCL and SDA, the first
 * instance the host and the second the client. On a board they are jumpers;
 * on a PC they are SimPads::join().
 *
 * A HAND is the third party every bus test needs (i2c_hand.hpp): the pads of
 * the other end used as open-drain outputs, which clock a frame, hold a line
 * or break a byte at a pace of their own. The bus has no lower bound on its
 * rate, so a hand is as slow as the core and proves the same.
 *
 * THE DESK is the type the suite is a template over, everything that is not
 * the block:
 *
 *     struct Desk {
 *         using Chip = ...;                  // the chip's table of the block (I2cV1Chip)
 *         using Clock = ...;                 // the program's clock, running, and
 *         static constexpr Clock clock{};    // one object of it
 *         static constexpr uint8_t host = 1, client = 2;    // the two instances
 *         static constexpr I2cV1PinsOf<Chip> host_pins{...}, client_pins{...};
 *                                            // `smba` where a third wire may join the two pads
 *         static constexpr bool internal_pull_up = ...;     // no resistors on the wires
 *         static constexpr I2cV1Speed fastest = ...;        // what the wires' pull-ups carry
 *         using HostTx = ..., HostRx = ...;  // DMA engines of bytes, or Chip::NoEngine
 *         static uint32_t cycles();          // a counter at Clock::hz, 32 bits, that
 *                                            // interrupts masked for long do not stop
 *         static void idle();                // one turn of a wait with no register in it
 *         // Optional, each asked of the desk by the letter that uses it:
 *         static const uint8_t* nowhere();   // an address the host's engines cannot reach
 *         static void others(bool on);       // copies on streams no letter uses, one after another
 *                                            // while on, fed by idle()
 *         static bool others_right();        // after others(false): some were made, all exact
 *         static bool foreign(uint8_t a);    // a device of the board's own answers address `a`
 *         using Console = ...;               // where print() goes
 *         static inline ... bench;           // a TestBench, or anything with its verdicts' verbs
 *     };
 *     using Suite = brio::I2cV1Suite<Desk>;
 *
 * The program binds Suite::host_isr() and Suite::host_error_isr() to the
 * host instance's two vectors, Suite::client_isr() and
 * Suite::client_error_isr() to the client's, Suite::dma_isr() to both
 * streams', calls Suite::letters() once and drives the bench's menu.
 *
 * HOW A VERDICT STAYS INDEPENDENT OF THE CORE. The block holds SCL low until
 * software has served it (27.3.2, 27.3.3), so bytes, flags and their order are
 * the same on any core. A time is judged in the bus clock the block divides,
 * as the difference of two runs that the core has the same part in, within
 * two turns of the polling loop that reads its end. What the core costs is
 * printed and fails nothing.
 *
 * WHERE THE MANUAL IS SILENT a letter prints what this silicon answers and
 * passes on either answer: a STOP told to a target that refused the last byte,
 * an address matched with ACK clear, a START that outlives a lost arbitration.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <array>
#include <optional>
#include <utility>

#include "kernel/borrowed.hpp"
#include "st/i2c_v1.hpp"
#include "util/i2c_bus.hpp"
#include "util/print.hpp"
#include "util/register.hpp"

#include "i2c_hand.hpp"
#include "suite_tools.hpp"

namespace brio {

template <typename Desk>
class I2cV1Suite : SuiteTools<Desk> {
    using Tools = SuiteTools<Desk>;
    using Tools::pause;
    using Tools::say;
    using Tools::settle;
    using Tools::us;
    using Tools::wait;

    using C = typename Desk::Chip;
    using Regs = I2cV1Regs;
    using Cr1 = Regs::Cr1;
    using Cr2 = Regs::Cr2;
    using Oar1 = Regs::Oar1;
    using Oar2 = Regs::Oar2;
    using Sr2 = Regs::Sr2;
    using Ccr = Regs::Ccr;
    using Flag = I2cV1Flag;
    using Enable = I2cV1Enable;
    using Pins = I2cV1PinsOf<C>;
    using Speed = I2cV1Speed;

    static_assert(Desk::host != Desk::client, "the suite asks for two instances on one pair of wires");
    using H = I2cV1<C, Desk::host>;
    using P = I2cV1<C, Desk::client>;
    using Host = I2cV1Host<C, Desk::host, Desk::host_pins>;
    using DmaHost = I2cV1Host<C, Desk::host, Desk::host_pins, typename Desk::HostTx, typename Desk::HostRx>;
    using Client = I2cV1Client<C, Desk::client, Desk::client_pins>;
    /// A host on the client's instance.
    using Rival = I2cV1Host<C, Desk::client, Desk::client_pins>;

    static constexpr bool engines = DmaHost::has_dma;

    static constexpr uint8_t here = 0x5A;       ///< the client's address, 1011010
    static constexpr uint8_t nobody = 0x2D;     ///< one no letter's client answers

public:
    I2cV1Suite() = delete;

    static void letters() {
        auto& b = Desk::bench;
        b.letter('a', "the registers of every instance against their description, no wire", registers);
        b.letter('b', "the resource's verbs: what each writes, what each refuses", verbs);
        b.letter('c', "the clock on the wire: CCR in its three shapes, timed", timing);
        b.letter('d', "the host task: every shape of a request, on both engines", shapes);
        b.letter('e', "the host task: every status of a refusal", statuses);
        b.letter('f', "arbitration lost at each place, and a START and a STOP inside a byte", arbitration);
        b.letter('g', "addresses: seven bits, the second one, the general call, ten bits", addresses);
        b.letter('h', "stretching: who holds SCL, and when", stretching);
        b.letter('i', "no stretching: the overrun, the underrun, a byte in time", unstretched);
        b.letter('j', "the client's events in their order, and a frame that breaks", client_events);
        b.letter('k', "a wire somebody holds: start(), recover(), unstick()", held_wire);
        b.letter('l', "a STOP the wire holds back: start(), prepare(), fail_over()", held_stop);
        b.letter('m', "two controllers on one bus", rivals);
        b.letter('n', "SMBus: the time-outs, the default addresses, the alert", smbus);
        b.letter('o', "SMBus: the checksum, sent and checked by both ends", checksum);
        b.letter('p', "the clock's verbs, a second init, and what release() leaves", lives);
        b.letter('q', "a DMA stream that fails on the bus, in a write and in a read", stream_faults);
        b.letter('r', "the engines beside other streams' copies", beside_others);
    }

    // ---- what the vectors run ------------------------------------------------------

    static void host_isr() { run(host_event_); }
    static void host_error_isr() { run(host_error_); }
    static void client_isr() { run(client_event_); }
    static void client_error_isr() { run(client_error_); }
    static void dma_isr() {
        if constexpr (engines) {
            if (DmaHost::dma_isr()) {
                ended_ = true;
            }
        }
    }

private:
    // =============================================================================
    // The instruments
    // =============================================================================

    using Vector = void (*)();
    static void run(Vector v) {
        entries_ = entries_ + 1u;
        if (v != nullptr) {
            v();
        }
    }

    /// Longer than anything on this bus takes: 255 bytes at 100 kHz are 23 ms.
    static constexpr uint32_t for_ever = us(400'000);

    /// The rate the block divides, and its periods in the counter's cycles.
    static constexpr uint32_t bus_hz = C::bus_hz(Desk::Clock::hz);
    static constexpr uint32_t in_cycles(uint32_t ticks) {
        return static_cast<uint32_t>(static_cast<uint64_t>(ticks) * Desk::Clock::hz / bus_hz);
    }
    /// Whole microseconds in bus clocks.
    static constexpr uint32_t ticks_of(uint32_t micros) { return micros * (bus_hz / 1'000'000u); }

    /// Byte `i` of what an end sends; the ends' streams differ.
    enum class End : uint8_t { host, client };
    static constexpr uint8_t byte(End from, uint32_t i) {
        return static_cast<uint8_t>(Tools::word(i + (from == End::client ? 0x0001'0000UL : 0u)) >> 3);
    }

    // ---- the blocks by hand ------------------------------------------------------------

    static constexpr typename C::PinPull pull = Desk::internal_pull_up ? C::PinPull::up : C::PinPull::none;
    static constexpr I2cV1HostConfig as_host{.internal_pull_up = Desk::internal_pull_up};
    static constexpr I2cV1ClientConfig as_client{.internal_pull_up = Desk::internal_pull_up};

    template <Pins pins>
    static void claim() {
        C::template Pad<pins.scl>::function(pins.scl.function, {.pull = pull, .open_drain = true, .speed = pins.speed});
        C::template Pad<pins.sda>::function(pins.sda.function, {.pull = pull, .open_drain = true, .speed = pins.speed});
    }

    /// An instance from its reset to PE set, with no task over it and no
    /// address of its own.
    template <typename S, Pins pins>
    static void raise(I2cV1Timing t, const I2cV1Filter& f = {}) {
        S::bus_clock(true);
        S::reset();
        claim<pins>();
        settle();
        S::software_reset();   // BUSY of the pads' rise goes with it
        S::timing(t);
        if constexpr (S::has_filter) {
            (void)S::filter(f);
        }
        S::enable();
    }
    static void raise_host(I2cV1Timing t, const I2cV1Filter& f = {}) { raise<H, Desk::host_pins>(t, f); }
    static void raise_client(const I2cV1AddressConfig& own) {
        raise<P, Desk::client_pins>(standard);
        (void)P::addresses(own);
        P::ack(true);
    }
    static constexpr I2cV1Timing standard = *i2c_v1_timing_for(bus_hz, Speed::standard_100k);
    /// Standard mode with half a bit of `half` bus clocks.
    static constexpr I2cV1Timing with_half(uint32_t half) {
        return I2cV1Timing{standard.freq_mhz, static_cast<uint16_t>(half), standard.trise};
    }
    /// The slowest clock the block makes, 4095 bus clocks low and as many high,
    /// in which any core follows it by looking at the pads.
    static constexpr I2cV1Timing slowest = with_half(i2c_v1_ccr_mask);
    /// The host task's block at another clock, between two tenures. A BUSY left
    /// by the pull-ups' rise goes first: start() would clear it by a reset and
    /// bring the task's own clock back.
    template <typename Task>
    static void retime(I2cV1Timing t) {
        (void)stop_sent();
        (void)Task::recover();
        H::timing(t);
        H::enable();
    }

    /// Flags of SR1 seen up. The read is the first half of their sequences.
    template <typename S = H>
    static bool appears(uint32_t mask) {
        return wait([mask] { return S::flag(mask); }, for_ever);
    }
    /// The STOP asked for has left the wire.
    template <typename S = H>
    static bool stop_sent() {
        return wait([] { return !S::stopping() && !S::busy(); }, for_ever);
    }

    /// Everything off, the wires left to their pull-ups.
    static void quiet() {
        host_event_ = host_error_ = client_event_ = client_error_ = nullptr;
        ended_ = false;
        Host::release();
        if constexpr (engines) {
            DmaHost::release();
        }
        Client::release();
        Rival::release();
        HostHand::let_go();
        ClientHand::let_go();
        settle();
    }

    /// Facing the host's instance, on the client's pads; and the other way.
    using HostHand = I2cHand<Tools, C, Desk::client_pins, pull>;
    using ClientHand = I2cHand<Tools, C, Desk::host_pins, pull>;

    // ---- a client that answers from its vector ------------------------------------------------

    static constexpr uint16_t most = 260;
    struct Ear {
        std::array<uint8_t, most> in{};
        uint16_t heard = 0;
        uint16_t given = 0;
        uint16_t matches = 0;
        uint16_t reads = 0;       ///< matches the host reads in
        uint16_t nacks = 0;       ///< the end of a read
        uint16_t stops = 0;       ///< the end of a write
        uint16_t errors = 0;
        uint16_t refuse = most;   ///< the byte it does not acknowledge, from 0
        bool stays_deaf = false;  ///< and nothing after it either
        uint32_t late = 0;        ///< cycles it dawdles before each answer
    };

    static void listen() {
        if (ear_.late != 0u) {
            pause(ear_.late);
        }
        // ACK speaks of the byte under way (27.3.2): cleared before the match is
        // answered for the first byte, and behind the one before for any other,
        // eight bits' time to spare.
        const uint32_t s1 = Client::flags();
        const bool first = (s1 & Flag::address) != 0u && (s1 & (Flag::stop | Flag::ack_failure)) == 0u && ear_.refuse == 0u &&
                           ear_.heard == 0u;
        const bool next = (s1 & Flag::rx_not_empty) != 0u && ear_.heard + 1u == ear_.refuse;
        if (first || next) {
            Client::acknowledge(false);
        }
        heard(Client::service());
    }
    static void listen_errors() { heard(Client::error_service()); }
    static void heard(I2cV1ClientEvent e) {
        switch (e) {
            case I2cV1ClientEvent::addressed:
                ear_.matches++;
                ear_.reads = static_cast<uint16_t>(ear_.reads + (Client::host_reads() ? 1u : 0u));
                break;
            case I2cV1ClientEvent::byte_received: {
                const uint8_t v = Client::take();
                if (ear_.heard < most) {
                    ear_.in[ear_.heard] = v;
                }
                ear_.heard++;
                if (ear_.heard == ear_.refuse + 1u && !ear_.stays_deaf) {
                    Client::acknowledge(true);
                }
                break;
            }
            case I2cV1ClientEvent::byte_wanted: Client::give(byte(End::client, ear_.given++)); break;
            case I2cV1ClientEvent::nacked:
                ear_.nacks++;
                (void)Client::flush();
                break;
            case I2cV1ClientEvent::stop: ear_.stops++; break;
            case I2cV1ClientEvent::error: ear_.errors++; break;
            default: break;
        }
    }
    static bool open_ear(const I2cV1AddressConfig& own = {.own = here}) {
        client_event_ = listen;
        client_error_ = listen_errors;
        hush();
        return Client::init(Desk::clock, own, as_client);
    }
    static void hush() {
        typename C::Guard guard;
        ear_ = {};
    }
    /// The client's last event of a tenure is its STOP, or the refusal that
    /// ends a read: `n` of them seen.
    static bool over(uint16_t n) {
        return wait([n] {
            typename C::Guard guard;
            return ear_.stops + ear_.nacks >= n;
        }, for_ever);
    }
    static bool heard_all(uint16_t n) {
        bool ok = ear_.heard == n;
        for (uint16_t i = 0; ok && i < n; ++i) {
            if (ear_.in[i] != byte(End::host, i)) {
                say("byte ", i, " of ", n, " heard ", hex(ear_.in[i]), " for ", hex(byte(End::host, i)));
                ok = false;
            }
        }
        if (ear_.heard != n) {
            say("heard ", ear_.heard, " of ", n);
        }
        return ok;
    }
    static bool read_all(uint16_t n) {
        for (uint16_t i = 0; i < n; ++i) {
            if (in_[i] != byte(End::client, i)) {
                say("byte ", i, " of ", n, " read ", hex(in_[i]), " for ", hex(byte(End::client, i)));
                return false;
            }
        }
        return in_[n] == unwritten;   // and none past the end
    }

    // ---- the host task ---------------------------------------------------------------------------

    template <typename Task>
    static void bind_host() {
        host_event_ = [] {
            if (Task::isr()) {
                ended_ = true;
            }
        };
        host_error_ = [] {
            if (Task::error_isr()) {
                ended_ = true;
            }
        };
    }
    /// The host up, its wires with it: init() turns the pads' pull-ups on, and
    /// a start() before they have raised both lines would find one low.
    template <typename Task>
    static bool open_host() {
        bind_host<Task>();
        const bool up = Task::init(Desk::clock, as_host);
        settle();
        return up;
    }

    static constexpr uint8_t unwritten = 0xA7;
    template <typename Task>
    static typename Task::Request request(uint8_t addr, uint8_t tx, uint8_t rx, I2cEngine engine = I2cEngine::interrupt,
                                          Speed speed = Speed::standard_100k) {
        for (uint16_t i = 0; i < 256u; ++i) {
            out_[i] = byte(End::host, i);
            in_[i] = unwritten;
        }
        typename Task::Request r{};
        r.addr = addr;
        r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(out_.data()));
        r.tx_len = tx;
        r.rx = lend<Lease::reply>(in_.data());
        r.rx_len = rx;
        r.speed = speed;
        r.engine = engine;
        return r;
    }
    /// How a request ended: at once, by a vector, or not at all.
    struct Outcome {
        bool at_once = false;
        bool told = false;
        uint8_t status = 0xEE;
        constexpr bool later(uint8_t s) const { return !at_once && told && status == s; }
        constexpr bool refused(uint8_t s) const { return at_once && !told && status == s; }
    };
    template <typename Task>
    static Outcome does(const typename Task::Request& r) {
        ended_ = false;
        Outcome o;
        o.at_once = Task::start(r);
        o.told = o.at_once ? ended_ : wait([] { return ended_; }, for_ever);
        o.status = o.at_once || o.told ? Task::status() : uint8_t{0xEE};
        if (!o.at_once && !o.told) {
            say("no end: SR1 ", hex(H::status1()), " CR1 ", hex(static_cast<uint32_t>(H::regs().CR1)), " CR2 ",
                hex(static_cast<uint32_t>(H::regs().CR2)));
            (void)Task::recover();
        }
        return o;
    }
    static void differs(const char* what, const Outcome& o) {
        say(what, ": at once ", o.at_once, ", told ", o.told, ", status ", o.status);
    }
    static bool only_errors_armed() { return (H::regs().CR2 & Enable::all) == Enable::error; }

    // =============================================================================
    // a - the registers
    // =============================================================================

    template <uint8_t n>
    static void registers_of() {
        using S = I2cV1<C, n>;
        static constexpr std::array<const char*, 3> name{"I2C1", "I2C2", "I2C3"};
        auto& bench = Desk::bench;
        S::bus_clock(true);
        const bool gate = S::bus_clock();
        S::reset();
        auto* const block = reinterpret_cast<typename C::Word*>(&S::regs());
        const auto there = [](const Register& r) { return S::has_filter || r.offset != Regs::Fltr::reg.offset; };
        // BUSY follows the lines with PE clear (27.6.7), and no pad is routed to
        // them here: its level is no reset value.
        const auto at_reset = [&](const char* when) {
            bool ok = true;
            for (const Register& r : Regs::registers) {
                if (!there(r)) {
                    continue;
                }
                const uint32_t apart = r.offset == Sr2::reg.offset ? uint32_t{Sr2::busy} : 0u;
                const uint32_t v = block[r.offset / 4u];
                if ((v & ~apart) != r.reset) {
                    say(r.name, " after ", when, " ", hex(v), " for ", hex(r.reset));
                    ok = false;
                }
            }
            return ok;
        };
        bool resets = at_reset("the reset");
        bool holds = true;
        const auto held = [&](const Register& r, uint32_t bits, uint32_t rest = 0u) {
            typename C::Word& w = block[r.offset / 4u];
            w = bits | rest;
            const uint32_t up = w;
            w = rest;
            const uint32_t down = w;
            if (up != (bits | rest) || down != rest) {
                say(r.name, " wrote ", hex(bits | rest), " read ", hex(up), ", then ", hex(down));
                holds = false;
            }
        };
        // With PE clear: the bits PE = 0 clears are not to be held (27.6.1),
        // nor the requests and SWRST.
        held(Cr1::reg, Cr1::smbus | Cr1::smbtype | Cr1::enarp | Cr1::enpec | Cr1::engc | Cr1::nostretch);
        // FREQ takes 2 to 50 (27.6.2), two values that move its six bits;
        // ITBUFEN is not for DMAEN's company (27.3.8).
        held(Cr2::reg, Cr2::iterren | Cr2::itevten | Cr2::itbufen, Cr2::freq.of(50));
        held(Cr2::reg, Cr2::iterren | Cr2::dmaen | Cr2::last, Cr2::freq.of(13));
        held(Oar1::reg, Oar1::reg.bits(Access::rw) & ~Oar1::bit14, Oar1::bit14);
        held(Oar2::reg, Oar2::reg.bits(Access::rw));
        held(Ccr::reg, Ccr::reg.bits(Access::rw));
        held(Regs::Trise::reg, Regs::Trise::reg.bits(Access::rw));
        if constexpr (S::has_filter) {
            held(Regs::Fltr::reg, Regs::Fltr::reg.bits(Access::rw));
        }
        S::regs().CCR = 0x123u;
        S::reset();
        resets = resets && at_reset("a second reset");
        // What SWRST does to the registers the manual does not say; init()
        // and recover() write everything again.
        S::regs().CCR = 0x123u;
        S::software_reset();
        say(name[n - 1u], ": SWRST ", S::regs().CCR == 0x123u ? "leaves the configuration" : "takes the configuration with it");
        S::reset();
        S::bus_clock(false);
        bench.verdict(name[n - 1u], ": the clock gate opens and closes", gate && !S::bus_clock());
        bench.verdict(name[n - 1u], ": every register reads its reset value after the RCC's reset", resets);
        bench.verdict(name[n - 1u], ": every configuring bit holds a one and a zero, no other bit moves", holds);
    }
    static void registers() {
        quiet();
        [&]<uint8_t... i>(std::integer_sequence<uint8_t, i...>) {
            ([&] {
                if constexpr (C::template present<i + 1u>()) {
                    registers_of<i + 1u>();
                }
            }(), ...);
        }(std::make_integer_sequence<uint8_t, 3>{});
    }

    // =============================================================================
    // b - the resource's verbs
    // =============================================================================

    static void verbs() {
        auto& bench = Desk::bench;
        quiet();
        raise_host(standard);
        auto& r = H::regs();
        const auto cr1 = [&r] { return static_cast<uint32_t>(r.CR1); };
        const auto cr2 = [&r] { return static_cast<uint32_t>(r.CR2); };

        H::control2(standard.freq_mhz, Enable::error);
        constexpr I2cV1Timing t{42, static_cast<uint16_t>(Ccr::fs | Ccr::duty | 0x123u), 0x2A};
        H::timing(t);
        bench.verdict("timing(): FREQ, CCR and TRISE, the enables kept, PE left down",
                      cr2() == (Enable::error | 42u) && r.CCR == t.ccr && r.TRISE == 0x2Au && H::timing() == t && !H::enabled());
        if constexpr (H::has_filter) {
            const bool set = H::filter({.analog = false, .digital = 9}) && r.FLTR == (Regs::Fltr::anoff | 9u) &&
                             H::filter() == I2cV1Filter{false, 9};
            const bool wide = H::filter({.digital = 16});
            const bool other = H::filter({.analog = true, .digital = 3}) && r.FLTR == 3u;
            H::enable();
            const bool locked = !H::filter({}) && r.FLTR == 3u;
            H::disable();
            bench.verdict("filter(): ANOFF and DNF; sixteen periods refused, and any filter with PE set",
                          set && !wide && other && locked);
        } else {
            bench.verdict("a block without FLTR refuses a filter", !H::filter({}) && H::filter() == I2cV1Filter{});
        }

        // The own addresses.
        const bool none = !H::holds_target();
        const bool seven = H::addresses({.own = 0x35, .second = 0x71}) && r.OAR1 == (Oar1::bit14 | (0x35u << 1)) &&
                           r.OAR2 == (Oar2::endual | (0x71u << 1)) && cr1() == 0u && H::holds_target();
        const bool ten = H::addresses({.own = 0x2A5, .ten_bit = true, .general_call = true}) &&
                         r.OAR1 == (Oar1::addmode | Oar1::bit14 | 0x2A5u) && r.OAR2 == 0u && cr1() == Cr1::engc;
        const bool refused = !H::addresses({.own = 0x80}) && !H::addresses({.own = 0x400, .ten_bit = true}) &&
                             !H::addresses({.own = 1, .second = 0x80}) &&
                             !H::addresses({.own = 1, .ten_bit = true, .second = 2}) &&
                             r.OAR1 == (Oar1::addmode | Oar1::bit14 | 0x2A5u) && cr1() == Cr1::engc;
        bench.verdict("addresses(): seven bits, ten bits, the second one, ENGC, and what does not fit refused",
                      none && seven && ten && refused);
        H::reset();
        H::general_call(true);
        const bool general = H::holds_target();
        H::general_call(false);
        const bool empty = !H::holds_target();
        r.OAR2 = Oar2::endual | (0x11u << 1);
        const bool second = H::holds_target();
        bench.verdict("holds_target() sees any of the three", general && empty && second);

        // CR1's bits. PE = 0 clears ACK and POS (27.6.1), so they need it up,
        // and the lines at rest.
        raise_host(standard);
        H::ack(true);
        H::pos(true);
        const bool both = cr1() == (Cr1::pe | Cr1::ack | Cr1::pos) && H::acknowledging();
        H::acknowledge_as(Cr1::ack);
        const bool one = cr1() == (Cr1::pe | Cr1::ack);
        H::no_stretch(true);
        H::pos(true);
        H::alert(true);   // no pad of the alert is claimed: a bit and no wire
        H::pe_cycle();
        const bool kept = cr1() == (Cr1::pe | Cr1::ack | Cr1::alert | Cr1::nostretch);
        H::alert(false);
        H::ack(false);
        H::pe_cycle();
        const bool deaf = cr1() == (Cr1::pe | Cr1::nostretch);
        H::no_stretch(false);
        bench.verdict("ack(), pos(), acknowledge_as(), no_stretch() move their bits alone", both && one && cr1() == Cr1::pe);
        bench.verdict("pe_cycle(): POS falls, ACK, ALERT and the configuration come back as they stood",
                      kept && deaf && r.CCR == standard.ccr);
        H::ack(true);
        H::disable();
        settle();   // a level the block sees
        H::enable();
        bench.verdict("PE cleared and set takes ACK down", !H::acknowledging() && H::enabled());

        // SMBus and the checksum, with PE clear.
        H::disable();
        H::smbus({.enabled = true, .host = true, .arp = true});
        const bool all = cr1() == (Cr1::smbus | Cr1::smbtype | Cr1::enarp) && H::smbus();
        H::pec(true);
        H::smbus({.enabled = true});
        const bool device = cr1() == (Cr1::smbus | Cr1::enpec) && H::pec();
        H::smbus({});
        H::pec(false);
        bench.verdict("smbus() and pec() move their bits alone", all && device && cr1() == 0u && !H::smbus() && !H::pec());

        // The interrupts and the DMA requests.
        H::control2(37, Enable::event | Enable::buffer);
        const bool whole = cr2() == (37u | Cr2::itevten | Cr2::itbufen);
        H::buffer_interrupt(false);
        H::error_interrupt(true);
        const bool two = cr2() == (37u | Cr2::itevten | Cr2::iterren);
        H::event_interrupt(false);
        H::dma(true, true);
        const bool last = cr2() == (37u | Cr2::iterren | Cr2::dmaen | Cr2::last);
        H::dma(true);
        const bool plain = cr2() == (37u | Cr2::iterren | Cr2::dmaen);
        H::dma(false);
        H::buffer_interrupt(true);
        H::error_interrupt(false);
        H::event_interrupt(true);
        bench.verdict("control2(), dma() and the three interrupt verbs move their bits alone",
                      whole && two && last && plain && cr2() == (37u | Cr2::itevten | Cr2::itbufen));
        H::control2(0, 0);
        H::reset();
        H::bus_clock(false);
        quiet();
    }

    // =============================================================================
    // c - the clock on the wire
    // =============================================================================
    // An address nobody acknowledges, from its store into DR to AF, is the block's
    // work alone: SCL has stood low since the START, longer than its low phase,
    // so the store gives SDA's set-up, nine highs and eight lows, and the ninth
    // falling edge raises AF. In periods of the bus clock that is 9 Thigh + 8
    // Tlow: 17 CCR in standard mode, 9 + 16 = 25 in fast mode at duty 2 and 81 +
    // 128 = 209 at duty 16/9 (27.6.8). Beside them are SCL's rise and the block's
    // sight of it, the same in two runs whose high phase outlasts them (TRISE
    // stops the high counter until SCL is up, 27.3.3).

    static uint32_t address_cycles(I2cV1Timing t, const I2cV1Filter& f = {}) {
        raise_host(t, f);
        H::start();
        if (!appears(Flag::start_bit)) {
            return 0;
        }
        const uint32_t low = (t.ccr & Ccr::fs) == 0u ? 1u : (t.ccr & Ccr::duty) != 0u ? 16u : 2u;
        pause(in_cycles(low * (t.ccr & i2c_v1_ccr_mask)) + us(20));
        uint32_t took = 0;
        bool refused = false;
        {
            typename C::Guard guard;
            const uint32_t t0 = Desk::cycles();
            H::data(static_cast<uint8_t>(nobody << 1));
            refused = wait([] { return H::flag(Flag::ack_failure); }, for_ever);
            took = Desk::cycles() - t0;
        }
        H::clear_errors(Flag::ack_failure);
        H::stop();
        return stop_sent() && refused ? took : 0u;
    }
    /// One turn of that loop.
    static uint32_t turn() {
        const uint32_t t0 = Desk::cycles();
        uint32_t looks = 0;
        (void)wait([&looks] { return H::flag(Flag::smb_alert) || ++looks == 64u; }, for_ever);
        return (Desk::cycles() - t0 + 63u) / 64u;
    }
    static void timing() {
        auto& bench = Desk::bench;
        quiet();
        HostHand::take();   // both ends' pull-ups on the wires, as on a bus of two
        raise_host(standard);
        const uint32_t look = turn();
        // Two looks' error on a difference, and each of the eighteen edges and
        // SDA's set-up falls anywhere in a bus clock.
        const uint32_t slack = 2u * look + in_cycles(20);
        const auto tells = [&](const char* name, uint32_t bits, uint32_t ccr, uint32_t more, uint32_t each) {
            const auto shape = [&](uint32_t c) {
                return I2cV1Timing{standard.freq_mhz, static_cast<uint16_t>(bits | c), standard.trise};
            };
            const uint32_t t0 = address_cycles(shape(ccr));
            const uint32_t t1 = address_cycles(shape(ccr + more));
            const uint32_t due = in_cycles(each * more);
            bench.verdict(name, ": both addresses refused, AF", t0 != 0u && t1 != 0u);
            (void)bench.within(name, t1 - t0, due > slack ? due - slack : 0u, due + slack, "cycles more");
        };
        // High phases of 6 us at the least, twice a slow wire's rise.
        tells("standard mode, CCR 300 higher: 17 x 300 bus clocks", 0u, ticks_of(6), 300, 17);
        tells("fast mode at duty 2, CCR 200 higher: 25 x 200", Ccr::fs, ticks_of(6), 200, 25);
        tells("fast mode at duty 16/9, CCR 20 higher: 209 x 20", Ccr::fs | Ccr::duty, ticks_of(6) / 9u + 1u, 20, 209);
        // What is left beside the counts: the store's way to SCL, and nine rises
        // where the high phase does not hold them. On two pads' pull-ups, 55
        // kOhm each at most, 0.92 RC is 2.5 us for a wire of 100 pF: 3 us each
        // with the filters.
        const uint32_t t0 = address_cycles(with_half(ticks_of(6)));
        const uint32_t counted = in_cycles(17u * ticks_of(6));
        (void)bench.within("nine highs and eight lows are their counts and the edges' delays, cycles", t0,
                           counted > look ? counted - look : 0u, counted + 9u * us(3) + in_cycles(64) + us(2) + look);
        const uint32_t trise = address_cycles({standard.freq_mhz, static_cast<uint16_t>(ticks_of(6)), i2c_v1_trise_mask});
        say("TRISE 63 for ", standard.trise, ": ", static_cast<int32_t>(trise - t0), " cycles more");
        if constexpr (H::has_filter) {
            const uint32_t filtered = address_cycles(with_half(ticks_of(6)), {.digital = 15});
            say("DNF 15: ", static_cast<int32_t>(filtered - t0), " cycles more in nine bits");
            bench.verdict("an address goes out under the longest filter", filtered != 0u);
        }
        for (const Speed s : {Speed::standard_100k, Speed::fast_400k}) {
            for (const I2cV1Duty d : {I2cV1Duty::ratio_2, I2cV1Duty::ratio_16_9}) {
                if (s > Desk::fastest || (s == Speed::standard_100k && d != I2cV1Duty::ratio_2)) {
                    continue;
                }
                const auto t = i2c_v1_timing_for(bus_hz, s, d);
                if (!t) {
                    bench.skip("a speed this bus clock does not make");
                    continue;
                }
                // At the rate asked or under it: eight whole bits and a high.
                const uint32_t took = address_cycles(*t);
                const uint32_t least = static_cast<uint32_t>(8ULL * Desk::Clock::hz / i2c_v1_speed_hz(s));
                say(i2c_v1_speed_hz(s), " Hz asked, ", i2c_v1_scl_hz(bus_hz, *t), " by the arithmetic: nine bits in ", took,
                    " cycles");
                (void)bench.at_least("a speed is a ceiling: eight bits take at least their time, cycles", took,
                                     least > look ? least - look : 0u);
            }
        }
        if (Desk::fastest == Speed::standard_100k) {
            bench.skip("400 kHz: the wires' pull-ups do not carry it");
        }
        quiet();
    }

    // =============================================================================
    // d - the shapes of a request
    // =============================================================================

    struct Shape {
        uint8_t tx;
        uint8_t rx;
    };
    /// Reads of one, two and three bytes have a procedure each (27.3.3), and a
    /// written byte before them another.
    static constexpr std::array<Shape, 21> all_shapes{
        {{0, 0}, {1, 0}, {2, 0}, {3, 0}, {17, 0}, {255, 0}, {0, 1}, {0, 2}, {0, 3}, {0, 4}, {0, 5},
         {0, 16}, {0, 255}, {1, 1}, {1, 2}, {1, 3}, {1, 4}, {2, 1}, {2, 2}, {5, 7}, {255, 255}}};

    template <typename Task>
    static void every_shape(const char* title, I2cEngine engine, Speed speed, uint8_t longest) {
        auto& bench = Desk::bench;
        if (!open_ear() || !open_host<Task>()) {
            bench.verdict(title, ": both ends come up", false);
            return;
        }
        Task::clear_spurious_bus_errors();
        bool ok = true;
        for (const Shape& s : all_shapes) {
            if (s.tx > longest || s.rx > longest) {
                continue;
            }
            hush();
            entries_ = 0;
            const Outcome o = does<Task>(request<Task>(here, s.tx, s.rx, engine, speed));
            const bool closed = over(1);
            const uint16_t matches = s.tx != 0u && s.rx != 0u ? 2 : 1;
            const uint16_t reads = s.rx != 0u ? 1 : 0;
            const bool good = o.later(i2c_ok) && closed && ear_.matches == matches && ear_.reads == reads &&
                              ear_.nacks == reads && ear_.stops == 1u - reads && ear_.errors == 0u && heard_all(s.tx) &&
                              read_all(s.rx) && Task::idle() && only_errors_armed() && stop_sent() && Task::lines_high();
            if (!good) {
                say("write ", s.tx, " read ", s.rx, ": matches ", ear_.matches, " reads ", ear_.reads, " stops ", ear_.stops,
                    " nacks ", ear_.nacks, " errors ", ear_.errors, " CR2 ", hex(static_cast<uint32_t>(H::regs().CR2)));
                differs("  the host", o);
                ok = false;
            }
            if (s.tx == 255u && s.rx == 0u) {
                say(title, ": 255 bytes written in ", entries_, " entries of both ends");
            }
        }
        bench.verdict(title, ": every length, both ways, each byte exact and one end", ok);
        // ES0206 2.10.1: a controller's BERR may rise with nothing wrong.
        say(title, ": ", Task::spurious_bus_errors(), " bus errors seen and passed over");
        Task::release();
    }
    static void shapes() {
        auto& bench = Desk::bench;
        quiet();
        const bool fast = Desk::fastest == Speed::fast_400k && i2c_v1_timing_for(bus_hz, Speed::fast_400k).has_value();
        const uint8_t at_100k = fast ? 17 : 255;
        every_shape<Host>("100 kHz, interrupt", I2cEngine::interrupt, Speed::standard_100k, at_100k);
        if (fast) {
            every_shape<Host>("400 kHz, interrupt", I2cEngine::interrupt, Speed::fast_400k, 255);
        } else {
            bench.skip("400 kHz: the wires or the bus clock do not carry it");
        }
        if constexpr (engines) {
            every_shape<DmaHost>("100 kHz, DMA", I2cEngine::dma, Speed::standard_100k, at_100k);
            if (fast) {
                every_shape<DmaHost>("400 kHz, DMA", I2cEngine::dma, Speed::fast_400k, 255);
            }
            every_shape<DmaHost>("100 kHz, the interrupt on a host with engines", I2cEngine::interrupt, Speed::standard_100k, 17);
        } else {
            bench.skip("no DMA engine on this desk");
        }
        // Requests one behind the other, the next asked for while the last
        // one's STOP is still to leave: CR1 takes no store until it has (27.6.1).
        const bool up = open_ear() && open_host<Host>();
        bool chained = up;
        for (uint8_t i = 0; chained && i < 12u; ++i) {
            const uint8_t tx = i % 4u;
            const uint8_t rx = static_cast<uint8_t>(i / 3u);
            hush();
            const auto r = request<Host>(here, tx, rx);
            const bool one = does<Host>(r).later(i2c_ok);
            const bool two = does<Host>(r).later(i2c_ok);
            const bool ends = over(2);
            if (!one || !two || !ends || ear_.stops + ear_.nacks != 2u || ear_.heard != 2u * tx) {
                say("write ", tx, " read ", rx, " twice: ", one, two, ends, " heard ", ear_.heard);
                chained = false;
            }
        }
        bench.verdict("a request right behind another: two tenures, two ends", chained);
        quiet();
    }

    // =============================================================================
    // e - the statuses
    // =============================================================================

    template <typename Task>
    static void answers(const char* title, I2cEngine engine) {
        auto& bench = Desk::bench;
        if (!open_host<Task>()) {
            bench.verdict(title, ": the host comes up", false);
            return;
        }
        bool absent = true;
        for (const Shape& s : {Shape{0, 0}, Shape{1, 0}, Shape{2, 0}, Shape{9, 0}, Shape{0, 1}, Shape{0, 2}, Shape{0, 3},
                               Shape{0, 9}, Shape{2, 3}}) {
            const Outcome o = does<Task>(request<Task>(nobody, s.tx, s.rx, engine));
            if (!o.later(i2c_nack_addr) || in_[0] != unwritten || !only_errors_armed() || !stop_sent()) {
                say("write ", s.tx, " read ", s.rx);
                differs("  nobody there", o);
                absent = false;
            }
        }
        bench.verdict(title, ": an address nobody acknowledges is i2c_nack_addr, whatever the request", absent);
        bool refused = true;
        for (const uint8_t a : {uint8_t{0x00}, uint8_t{0x07}, uint8_t{0x78}, uint8_t{0x7B}, uint8_t{0x7F}, uint8_t{0xFF}}) {
            refused = refused && does<Task>(request<Task>(a, 1, 0, engine)).refused(i2c_rejected);
        }
        refused = refused && does<Task>(request<Task>(nobody, 1, 0, static_cast<I2cEngine>(7))).refused(i2c_rejected);
        refused = refused && !H::busy() && !H::starting() && Task::idle();
        bench.verdict(title, ": a reserved address, an unknown engine: i2c_rejected at once, nothing on the wire", refused);
        bench.verdict(title, ": 0x08 and 0x77 are addresses",
                      does<Task>(request<Task>(0x08, 1, 0, engine)).later(i2c_nack_addr) &&
                          does<Task>(request<Task>(0x77, 1, 0, engine)).later(i2c_nack_addr));
        // The client refuses byte k, from the first to the last; and answers its
        // address again behind it, or stays deaf. Behind the last byte of a
        // write-then-read the repeated START is requested already: what follows
        // it is an address and a STOP, acknowledged or not.
        if (!open_ear()) {
            bench.verdict(title, ": the client comes up", false);
            return;
        }
        bool data = true;
        uint8_t told_stop = 0;
        for (const Shape& s : {Shape{6, 0}, Shape{6, 2}, Shape{1, 0}, Shape{1, 1}, Shape{2, 3}}) {
            for (uint16_t k = 0; k < s.tx; ++k) {
                for (const bool deaf : {false, true}) {
                    hush();
                    ear_.refuse = k;
                    ear_.stays_deaf = deaf;
                    const Outcome o = does<Task>(request<Task>(here, s.tx, s.rx, engine));
                    const bool sent = stop_sent();
                    settle();
                    const uint16_t most_matches = s.rx != 0u && k + 1u == s.tx ? 2 : 1;
                    told_stop = static_cast<uint8_t>(told_stop + (ear_.matches == 1u && ear_.stops != 0u ? 1u : 0u));
                    if (!o.later(i2c_nack_data) || !sent || !heard_all(static_cast<uint16_t>(k + 1u)) || ear_.matches == 0u ||
                        ear_.matches > most_matches || ear_.reads != 0u || in_[0] != unwritten || !Task::lines_high() ||
                        !only_errors_armed()) {
                        say("write ", s.tx, " read ", s.rx, ", byte ", k, " refused, deaf after it ", deaf, ": matches ",
                            ear_.matches);
                        differs("  the host", o);
                        data = false;
                    }
                    Client::acknowledge(true);
                }
            }
        }
        say(title, ": a STOP behind a refused byte is ", told_stop != 0u ? "told" : "not told", " to the target");
        bench.verdict(title, ": a data byte refused is i2c_nack_data at each place, and a STOP follows it", data);
        hush();
        const bool after = does<Task>(request<Task>(here, 4, 4, engine)).later(i2c_ok) && over(1) && heard_all(4) && read_all(4);
        bench.verdict(title, ": the next request is exact", after);
        Client::release();
        client_event_ = client_error_ = nullptr;
        Task::release();
    }
    static void statuses() {
        auto& bench = Desk::bench;
        quiet();
        answers<Host>("interrupt", I2cEngine::interrupt);
        if constexpr (engines) {
            answers<DmaHost>("DMA", I2cEngine::dma);
        }
        (void)open_host<Host>();
        bench.verdict("the engine a host was not given is i2c_rejected",
                      does<Host>(request<Host>(nobody, 2, 0, I2cEngine::dma)).refused(i2c_rejected));
        if (!Host::speed_ok(Speed::fast_400k)) {
            bench.verdict("a speed the bus clock cannot make is i2c_rejected",
                          does<Host>(request<Host>(nobody, 1, 0, I2cEngine::interrupt, Speed::fast_400k)).refused(i2c_rejected));
        }
        quiet();
    }

    // =============================================================================
    // f - arbitration, and a broken byte
    // =============================================================================
    // Another party holds SDA low while the block lets it go. At the slowest
    // clock the hand follows the bits by looking.

    /// The hand loses the host its bit `bit` of byte `at`, the address being
    /// byte 0; then ends the frame itself.
    template <typename Task>
    static bool loses(const typename Task::Request& r, uint8_t at, uint8_t bit) {
        ended_ = false;
        const bool begun = !Task::start(r);
        bool followed = HostHand::sees_start();
        for (uint8_t i = 0; i < at; ++i) {
            followed = followed && HostHand::hear(true).has_value();
        }
        for (uint8_t i = 0; i < bit; ++i) {
            followed = followed && HostHand::falls();
        }
        HostHand::sda(false);   // SCL is low: the bit is the hand's
        // The block sees it at SCL's rise and lets both lines go.
        const bool released = wait([] { return HostHand::clock_high(); }, for_ever);
        pause(in_cycles(2u * i2c_v1_ccr_mask));   // past the block's own bit
        const bool gone = HostHand::clock_high();
        HostHand::scl(false);
        HostHand::stop();
        const bool told = wait([] { return ended_; }, for_ever);
        const bool named = Task::status() == i2c_arb_lost && Task::idle();
        const bool clean = stop_sent() && only_errors_armed();
        const bool ok = begun && followed && released && gone && told && named && clean;
        if (!ok) {
            say("byte ", at, " bit ", bit, ": begun ", begun, " followed ", followed, " let go ", released, gone, " told ", told,
                " status ", Task::status(), " free ", clean);
            (void)Task::recover();
            retime<Task>(slowest);
        }
        return ok;
    }
    template <typename Task>
    static void loses_everywhere(const char* title, I2cEngine engine) {
        auto& bench = Desk::bench;
        (void)open_host<Task>();
        retime<Task>(slowest);
        HostHand::take();
        bool lost = true;
        constexpr uint8_t to = 0x55;   // 1010101
        for (uint8_t bit = 0; bit < 7u; ++bit) {
            if (((to << bit) & 0x40u) != 0u) {
                lost = loses<Task>(request<Task>(to, 1, 0, engine), 0, bit) && lost;
            }
        }
        bench.verdict(title, ": lost at each one of the address, i2c_arb_lost and both lines let go", lost);
        bool data = true;
        for (const uint8_t bit : {uint8_t{0}, uint8_t{7}}) {
            auto r = request<Task>(to, 3, 0, engine);
            out_.fill(0xFF);
            data = loses<Task>(r, 2, bit) && data;
        }
        bench.verdict(title, ": and in a data byte", data);
        // In the last written byte before a read, the repeated START is
        // requested already: standing, it goes out behind the hand's STOP.
        bool standing = true;
        for (const uint8_t bit : {uint8_t{0}, uint8_t{7}}) {
            auto r = request<Task>(to, 1, 2, engine);
            out_.fill(0xFF);
            standing = loses<Task>(r, 1, bit) && in_[0] == unwritten && standing;
        }
        bench.verdict(title, ": and with the repeated START requested, nothing read", standing);
        HostHand::let_go();
        settle();
        bench.verdict(title, ": the next request goes", does<Task>(request<Task>(nobody, 1, 0, engine)).later(i2c_nack_addr));
        Task::release();
    }
    static void arbitration() {
        auto& bench = Desk::bench;
        quiet();
        loses_everywhere<Host>("interrupt", I2cEngine::interrupt);
        if constexpr (engines) {
            loses_everywhere<DmaHost>("DMA", I2cEngine::dma);
        }
        // A bus error does not end the tenure (27.3.4): a START and a STOP
        // forced into the address leave it to its own end.
        (void)open_host<Host>();
        retime<Host>(slowest);
        HostHand::take();
        Host::clear_spurious_bus_errors();
        ended_ = false;
        const bool begun = !Host::start(request<Host>(0x55, 1, 0));
        bool followed = HostHand::sees_start() && wait([] { return HostHand::clock_high(); }, for_ever);
        for (uint8_t i = 0; i < 2u; ++i) {   // the third bit, a one
            followed = followed && HostHand::falls();
        }
        followed = followed && wait([] { return HostHand::clock_high(); }, for_ever);
        pause(in_cycles(400));   // the block has sampled its one
        HostHand::sda(false);
        pause(in_cycles(400));
        HostHand::sda(true);
        const bool told = wait([] { return ended_; }, for_ever);
        say("a START and a STOP inside a byte: ", Host::spurious_bus_errors(), " bus errors, status ", Host::status());
        bench.verdict("a START and a STOP inside the address are bus errors, counted, and the tenure still ends",
                      begun && followed && told && Host::spurious_bus_errors() != 0u && Host::idle());
        Host::clear_spurious_bus_errors();
        const bool cleared = Host::spurious_bus_errors() == 0u;
        HostHand::let_go();
        settle();
        // A misplaced STOP may leave the block without a START (ES0206 2.10.3).
        bench.verdict("after recover() the next request goes",
                      cleared && Host::recover() && does<Host>(request<Host>(nobody, 1, 0)).later(i2c_nack_addr));
        quiet();
    }

    // =============================================================================
    // g - addresses
    // =============================================================================

    /// What answered: nothing, the first own address, the second, the general
    /// call, or SMBus's.
    enum class Who : uint8_t { none, own, second, general, smb_host, smb_device, alert };

    /// The addresses of seven bits a configuration answers, asked one by one
    /// from the wire and judged against `due`.
    template <typename Due>
    static bool answers_only(Due due) {
        bool ok = true;
        for (uint16_t a = 0; a < 128u; ++a) {
            const auto seven = static_cast<uint8_t>(a);
            ClientHand::start();
            const bool told_yes = ClientHand::address(seven, false);
            const bool match = P::flag(Flag::address);
            Who who = Who::none;
            if (match) {
                const uint32_t s2 = P::clear_addr();
                who = (s2 & Sr2::dualf) != 0u         ? Who::second
                      : (s2 & Sr2::gencall) != 0u     ? Who::general
                      : (s2 & Sr2::smbhost) != 0u     ? Who::smb_host
                      : (s2 & Sr2::smbdefault) != 0u  ? Who::smb_device
                      : P::flag(Flag::smb_alert)      ? Who::alert
                                                      : Who::own;
                P::clear_errors(Flag::smb_alert);
            }
            ClientHand::stop();
            const bool ends = P::flag(Flag::stop);
            if (ends) {
                P::clear_stopf();
            }
            const Who want = due(seven);
            bool answered = told_yes;
            if constexpr (requires { Desk::foreign(seven); }) {
                answered = told_yes && !(Desk::foreign(seven) && !match);
            }
            if (answered != match || who != want || ends != match || P::flag(Flag::stop) || ClientHand::stuck) {
                say("address ", hex(seven), " acknowledged ", told_yes, ", ADDR ", match, ", as ", static_cast<uint8_t>(who),
                    " for ", static_cast<uint8_t>(want), ", STOPF ", ends);
                ok = false;
            }
        }
        return ok;
    }
    static constexpr uint8_t header(uint16_t a, bool read) {
        return static_cast<uint8_t>(0xF0u | ((a >> 7) & 6u) | (read ? 1u : 0u));
    }
    /// The block as a controller of ten bits, by the resource's verbs, up to
    /// ADDR: EV5, EV9, EV6 (figures 243 and 244).
    static bool opens_ten(uint16_t to) {
        H::start();
        bool ok = appears(Flag::start_bit);
        H::data(header(to, false));
        ok = ok && appears(Flag::header10) && !H::flag(Flag::address);
        H::data(static_cast<uint8_t>(to));
        return ok && appears(Flag::address);
    }
    static void addresses() {
        auto& bench = Desk::bench;
        quiet();
        ClientHand::take();
        raise_client({.own = 0x35});
        bench.verdict("the own address alone: 0x35 of 128",
                      answers_only([](uint8_t a) { return a == 0x35u ? Who::own : Who::none; }));
        (void)P::addresses({.own = 0x35, .second = 0x11, .general_call = true});
        bench.verdict("with a second one and the general call: three, each by its flag", answers_only([](uint8_t a) {
                          return a == 0x35u ? Who::own : a == 0x11u ? Who::second : a == 0u ? Who::general : Who::none;
                      }));
        // ACK clear answers nothing; whether ADDR rises all the same the
        // manual leaves open.
        (void)P::addresses({.own = 0x35});
        P::ack(false);
        ClientHand::start();
        const bool deaf = !ClientHand::address(0x35, false);
        const bool raised = P::flag(Flag::address);
        if (raised) {
            (void)P::clear_addr();
        }
        ClientHand::stop();
        if (P::flag(Flag::stop)) {
            P::clear_stopf();
        }
        say("an address that matches with ACK clear ", raised ? "raises" : "does not raise", " ADDR");
        P::ack(true);
        bench.verdict("with ACK clear the own address is not acknowledged, and with it set again it is",
                      deaf && ClientHand::probe(0x35) && P::flag(Flag::address));

        // Ten bits: 11110xx0, then the low byte; a read repeats the START and
        // the header alone (27.3.2).
        raise_client({.own = 0x2A5, .ten_bit = true});
        ClientHand::start();
        const bool h1 = ClientHand::send(header(0x2A5, false));
        const bool early = P::flag(Flag::address);
        const bool h2 = ClientHand::send(0xA5);
        const bool matched = P::flag(Flag::address) && (P::clear_addr() & Sr2::tra) == 0u;
        const bool acked = ClientHand::send(0xC3);
        const bool in = P::flag(Flag::rx_not_empty) && P::data() == 0xC3u;
        ClientHand::start();
        const bool h3 = ClientHand::send(header(0x2A5, true));
        const bool reads = P::flag(Flag::address) && (P::clear_addr() & Sr2::tra) != 0u;
        const bool wants = appears<P>(Flag::tx_empty);
        P::data(0x9E);
        const uint8_t out = ClientHand::receive(false);
        ClientHand::stop();
        const bool ended = P::flag(Flag::ack_failure);
        P::clear_errors(Flag::ack_failure);
        P::pe_cycle();
        bench.verdict("ten bits: header, second byte, a byte in; the header again, a byte out",
                      h1 && !early && h2 && matched && acked && in && h3 && reads && wants && out == 0x9Eu && ended);
        ClientHand::start();
        const bool other = ClientHand::send(header(0x0A5, false));
        ClientHand::stop();
        ClientHand::start();
        const bool near = ClientHand::send(header(0x2A5, false)) && ClientHand::send(0xA4);
        ClientHand::stop();
        bench.verdict("another header, another second byte: neither answered", !other && !near && !P::flag(Flag::address));
        ClientHand::let_go();
        quiet();

        // The block at both ends.
        bool ok = open_ear({.own = 0x2A5, .ten_bit = true});
        raise_host(standard);
        ok = ok && opens_ten(0x2A5);
        (void)H::clear_addr();
        for (uint8_t i = 0; i < 5u; ++i) {
            ok = ok && appears(Flag::tx_empty);
            H::data(byte(End::host, i));
        }
        ok = ok && appears(Flag::byte_finished);
        H::stop();
        ok = ok && stop_sent() && over(1) && heard_all(5) && ear_.matches == 1u && ear_.reads == 0u;
        bench.verdict("the block as a controller of ten bits: ADD10, ADDR, five bytes out", ok);
        // A read opens as a write and repeats the header: one byte, by the
        // one-byte procedure.
        hush();
        ok = opens_ten(0x2A5);
        (void)H::clear_addr();
        H::start();
        ok = ok && appears(Flag::start_bit);
        H::ack(false);
        (void)H::status1();
        H::data(header(0x2A5, true));
        ok = ok && appears(Flag::address);
        const uint32_t s2 = H::clear_addr();
        H::stop();
        ok = ok && appears(Flag::rx_not_empty) && H::data() == byte(End::client, 0) && stop_sent() && over(1);
        bench.verdict("and a byte in, behind the header alone",
                      ok && (s2 & Sr2::tra) == 0u && (s2 & Sr2::msl) != 0u && ear_.matches == 2u && ear_.reads == 1u);
        // Refused, by nobody at the header and by nobody at the second byte.
        H::start();
        bool refused = appears(Flag::start_bit);
        H::data(header(0x0A5, false));
        refused = refused && appears(Flag::ack_failure | Flag::header10) && !H::flag(Flag::header10);
        H::clear_errors(Flag::ack_failure);
        H::stop();
        refused = refused && stop_sent();
        H::start();
        refused = refused && appears(Flag::start_bit);
        H::data(header(0x2A5, false));
        refused = refused && appears(Flag::header10);
        H::data(0xA4);
        refused = refused && appears(Flag::ack_failure | Flag::address) && !H::flag(Flag::address);
        H::clear_errors(Flag::ack_failure);
        H::stop();
        bench.verdict("a header refused and a second byte refused: AF, and a STOP ends both", refused && stop_sent());
        quiet();
    }

    // =============================================================================
    // h - stretching
    // =============================================================================

    static void stretching() {
        auto& bench = Desk::bench;
        quiet();
        // The client's stretches (27.3.2), seen by a hand that has let SCL go:
        // ADDR standing, DR empty, DR full with a byte behind it.
        ClientHand::take();
        raise_client({.own = here});
        const auto low_for_long = [] {
            ClientHand::scl(true);
            pause(us(200));
            return !ClientHand::clock_high();
        };
        const auto rises = [] { return wait([] { return ClientHand::clock_high(); }, us(200)); };
        ClientHand::start();
        const bool there = ClientHand::address(here, true);
        const bool at_match = P::flag(Flag::address) && low_for_long();
        (void)P::clear_addr();
        const bool wants = wait([] { return P::flag(Flag::tx_empty); }, us(200));
        const bool at_empty = low_for_long();
        P::data(0x6B);
        const bool goes = rises();
        pause(ClientHand::half);
        ClientHand::scl(false);   // the first bit is out: seven more and the answer
        uint8_t v = 0;            // bit seven of 0x6B
        pause(ClientHand::half);
        for (uint8_t i = 0; i < 7u; ++i) {
            v = static_cast<uint8_t>((v << 1) | (ClientHand::bit(true) ? 1u : 0u));
        }
        // Acknowledged with DR empty: BTF, and SCL held again (EV3-2 to come).
        (void)ClientHand::bit(false);
        ClientHand::sda(true);
        const bool at_end = P::flag(Flag::byte_finished) && low_for_long();
        P::data(0xD2);
        const bool on = rises();
        pause(ClientHand::half);
        ClientHand::scl(false);
        uint8_t w = 1;
        pause(ClientHand::half);
        for (uint8_t i = 0; i < 7u; ++i) {
            w = static_cast<uint8_t>((w << 1) | (ClientHand::bit(true) ? 1u : 0u));
        }
        (void)ClientHand::bit(true);
        ClientHand::stop();
        bench.verdict("a client holds SCL from the match until SR2 is read, and then until DR is written",
                      there && at_match && wants && at_empty && goes && v == 0x6Bu);
        bench.verdict("and at the end of a byte with DR empty, BTF, until the next is written", at_end && on && w == 0xD2u);
        P::clear_errors(Flag::ack_failure);
        P::pe_cycle();
        ClientHand::start();
        (void)ClientHand::address(here, false);
        (void)P::clear_addr();
        const bool first = ClientHand::send(0x31);
        const bool second = ClientHand::send(0x72);
        const bool at_full = P::flag(Flag::byte_finished) && low_for_long();
        const uint8_t one = P::data();
        const bool again = rises();
        ClientHand::scl(false);
        const uint8_t two = P::data();
        pause(ClientHand::half);
        ClientHand::stop();
        bench.verdict("a second byte behind an unread one holds SCL, BTF, and both arrive",
                      first && second && at_full && again && one == 0x31u && two == 0x72u);
        ClientHand::let_go();
        quiet();

        // The host waits as long as the wire is held.
        HostHand::take();
        raise_host(slowest);
        H::start();
        bool ok = appears(Flag::start_bit);
        H::data(static_cast<uint8_t>(nobody << 1));
        HostHand::scl(false);
        pause(in_cycles(20u * i2c_v1_ccr_mask));   // longer than the nine bits
        const bool waits = !H::flag(Flag::ack_failure);
        HostHand::scl(true);
        ok = ok && appears(Flag::ack_failure);
        H::clear_errors(Flag::ack_failure);
        H::stop();
        bench.verdict("a host whose SCL another holds low waits, then goes on to its end", ok && waits && stop_sent());
        HostHand::let_go();
        quiet();

        // And the host's own: SB, ADDR, DR empty, BTF at both ends of a byte.
        ok = open_ear();
        raise_host(standard);
        const auto host_holds = [] {
            pause(us(200));
            return !C::template Pad<Desk::host_pins.scl>::read();
        };
        H::start();
        ok = ok && appears(Flag::start_bit) && host_holds();
        H::data(static_cast<uint8_t>(here << 1));
        ok = ok && appears(Flag::address) && host_holds();
        (void)H::clear_addr();
        ok = ok && appears(Flag::tx_empty) && host_holds() && ear_.heard == 0u;
        H::data(byte(End::host, 0));
        ok = ok && appears(Flag::byte_finished) && host_holds() && ear_.heard == 1u && ear_.stops == 0u;
        H::stop();
        ok = ok && stop_sent() && over(1) && heard_all(1);
        bench.verdict("a host holds SCL at SB, at ADDR, while DR is empty and while BTF stands", ok);
        quiet();
        // A client late at every step costs time and nothing else.
        ok = open_ear() && open_host<Host>();
        for (const Shape& s : {Shape{9, 9}, Shape{1, 1}, Shape{1, 2}, Shape{2, 3}}) {
            hush();
            ear_.late = us(150);
            ok = does<Host>(request<Host>(here, s.tx, s.rx)).later(i2c_ok) && over(1) && heard_all(s.tx) && read_all(s.rx) && ok;
        }
        bench.verdict("a client late by 150 us at every event: every byte exact", ok);
        quiet();
    }

    // =============================================================================
    // i - no stretching
    // =============================================================================

    static void unstretched() {
        auto& bench = Desk::bench;
        quiet();
        ClientHand::take();
        const bool up = Client::init(Desk::clock, {.own = here},
                                     I2cV1ClientConfig{.no_stretch = true, .internal_pull_up = Desk::internal_pull_up});
        P::control2(standard.freq_mhz, 0u);   // looked at, not served by a vector
        ClientHand::start();
        const bool there = ClientHand::address(here, false);
        const bool stands = Client::addressed();
        ClientHand::scl(true);
        pause(us(50));
        const bool runs = ClientHand::clock_high();   // ADDR stands, SCL goes
        ClientHand::scl(false);
        P::pe_cycle();   // that rise was the first bit of no byte
        ClientHand::stop();
        bench.verdict("NOSTRETCH: ADDR stands and SCL is free", up && there && stands && runs);

        ClientHand::start();
        (void)ClientHand::address(here, false);
        (void)Client::answer_address();
        const bool one = ClientHand::send(0x15);
        const bool clean = !Client::overrun();
        (void)ClientHand::send(0x2A);
        const bool lost = Client::overrun() && Client::data_ready() && Client::take() == 0x15u;
        ClientHand::stop();
        Client::clear_overrun();
        bench.verdict("a second byte over an unread one: OVR, and the first is the one kept (27.3.4)",
                      one && clean && lost && !Client::overrun() && Client::stop_seen());
        Client::clear_stop();

        // A read whose byte is in DR before its first clock, and one whose
        // second is not: the first goes out again (27.3.4).
        ClientHand::start();
        (void)ClientHand::address(here, true);
        const bool wants = Client::answer_address() && wait([] { return Client::data_wanted(); }, us(200));
        Client::give(0x4D);
        const uint8_t loaded = ClientHand::receive(true);
        const bool in_time = !Client::overrun();
        const uint8_t twice = ClientHand::receive(false);
        ClientHand::stop();
        bench.verdict("a byte in DR in time goes out with no overrun; with none behind it, OVR and the same byte again",
                      wants && loaded == 0x4Du && in_time && Client::overrun() && twice == 0x4Du);
        Client::clear_overrun();
        Client::clear_nack();
        (void)Client::flush();
        ClientHand::let_go();
        quiet();
    }

    // =============================================================================
    // j - the client's events
    // =============================================================================

    static void log() { record(Client::service()); }
    static void log_errors() { record(Client::error_service()); }
    static void record(I2cV1ClientEvent e) {
        if (e == I2cV1ClientEvent::byte_received) {
            in_[taken_++] = Client::take();
        } else if (e == I2cV1ClientEvent::byte_wanted) {
            Client::give(byte(End::client, given_++));
        } else if (e == I2cV1ClientEvent::nacked) {
            (void)Client::flush();
        } else if (e == I2cV1ClientEvent::none) {
            return;
        }
        if (logged_ < story_.size()) {
            story_[logged_] = e;
        }
        logged_ = static_cast<uint8_t>(logged_ + 1u);
    }
    static void forget() {
        typename C::Guard guard;
        logged_ = given_ = taken_ = 0;
    }
    template <size_t n>
    static bool told(const std::array<I2cV1ClientEvent, n>& due) {
        settle();
        const uint8_t got = logged_;
        bool ok = got == n;
        for (uint8_t i = 0; ok && i < n; ++i) {
            ok = story_[i] == due[i];
        }
        if (!ok) {
            say("events: ", got, " for ", static_cast<uint32_t>(n));
            for (uint8_t i = 0; i < got && i < story_.size(); ++i) {
                say("  ", static_cast<uint8_t>(story_[i]));
            }
        }
        forget();
        return ok;
    }
    static void client_events() {
        using E = I2cV1ClientEvent;
        auto& bench = Desk::bench;
        quiet();
        ClientHand::take();
        client_event_ = log;
        client_error_ = log_errors;
        forget();
        const bool up = Client::init(Desk::clock, {.own = here, .second = 0x31, .general_call = true}, as_client);
        ClientHand::start();
        (void)ClientHand::address(here, false);
        (void)ClientHand::send(0x11);
        (void)ClientHand::send(0x22);
        ClientHand::start();
        (void)ClientHand::address(here, true);
        const uint8_t a = ClientHand::receive(true);
        const uint8_t b = ClientHand::receive(false);
        ClientHand::stop();
        const bool bytes = in_[0] == 0x11u && in_[1] == 0x22u && a == byte(End::client, 0) && b == byte(End::client, 1);
        bench.verdict("write two, repeated START, read two: eight events in the wire's order",
                      up && bytes && !ClientHand::stuck && Client::host_reads() &&
                          told(std::array{E::addressed, E::byte_received, E::byte_received, E::addressed, E::byte_wanted,
                                          E::byte_wanted, E::byte_wanted, E::nacked}));
        // The byte asked for and never taken is gone: the next read starts anew.
        ClientHand::start();
        (void)ClientHand::address(here, true);
        const uint8_t c = ClientHand::receive(false);
        ClientHand::stop();
        bench.verdict("flush(): the byte the last read never took is not the next one's first",
                      c == byte(End::client, 0) && told(std::array{E::addressed, E::byte_wanted, E::byte_wanted, E::nacked}));
        // Another client's frame between two of its own is not its business.
        const bool other = ClientHand::probe(nobody);
        ClientHand::start();
        const bool own = ClientHand::address(0x31, false);
        const bool second = Client::second_address_matched() && !Client::general_call_matched();
        ClientHand::stop();
        ClientHand::start();
        const bool all = ClientHand::address(0x00, false);
        const bool general = Client::general_call_matched() && !Client::second_address_matched();
        ClientHand::stop();
        bench.verdict("another's address gives it no event; its second one and the general call a match and a STOP each",
                      !other && own && second && all && general && !Client::host_reads() &&
                          told(std::array{E::addressed, E::stop, E::addressed, E::stop}));
        // The end of a tenure is told before the match of the next, both found
        // standing at once: a write's STOP, then a read's refusal.
        for (const bool read : {false, true}) {
            {
                typename C::Guard guard;
                ClientHand::start();
                (void)ClientHand::address(here, read);
                (void)Client::answer_address();
                if (read) {
                    (void)wait([] { return Client::data_wanted(); }, us(200));
                    Client::give(0x00);
                    (void)ClientHand::receive(false);
                }
                ClientHand::stop();
                ClientHand::start();
                (void)ClientHand::address(here, false);
                if (read) {
                    record(Client::service());   // the event vector first: the refusal is told by it
                }
            }
            // flush() at a refusal found this late cuts the tenure that has
            // begun meanwhile, and its STOP is nobody's.
            ClientHand::stop();
            if (read) {
                settle();
                say("a refusal found beside the next match: ", logged_, " events");
                bench.verdict("a refusal and a match found together: the refusal is told first",
                              logged_ != 0u && story_[0] == E::nacked);
                forget();
                P::pe_cycle();
            } else {
                bench.verdict("a STOP and a match found together: the STOP is told first",
                              told(std::array{E::stop, E::addressed, E::stop}));
            }
        }
        {
            typename C::Guard guard;
            ClientHand::start();
            (void)ClientHand::address(here, false);
            (void)Client::answer_address();
            (void)ClientHand::send(0x3C);
            ClientHand::stop();
        }
        bench.verdict("a last byte and the STOP behind it found together: the byte is told first",
                      told(std::array{E::byte_received, E::stop}));
        // A STOP in the middle of a byte (27.3.4): a bus error, and an end.
        ClientHand::start();
        (void)ClientHand::address(here, false);
        (void)ClientHand::bit(false);
        (void)ClientHand::bit(false);
        ClientHand::stop();
        settle();
        bool broken = false;
        bool stopped = false;
        for (uint8_t i = 0; i < logged_ && i < story_.size(); ++i) {
            broken = broken || story_[i] == E::error;
            stopped = stopped || story_[i] == E::stop;
        }
        forget();
        const bool again = ClientHand::probe(here);
        bench.verdict("a STOP after two bits of a byte is a bus error and an end, and the next match is clean",
                      broken && stopped && again && told(std::array{E::addressed, E::stop}));
        // Told to acknowledge nothing, it is absent.
        Client::acknowledge(false);
        const bool deaf = !ClientHand::probe(here);
        settle();
        forget();
        Client::acknowledge(true);
        bench.verdict("acknowledge(false) takes the address off the bus, acknowledge(true) puts it back",
                      deaf && ClientHand::probe(here) && told(std::array{E::addressed, E::stop}));
        if constexpr (P::has_filter) {
            glitches();
        } else {
            bench.skip("no digital filter on this chip");
        }
        ClientHand::let_go();
        quiet();
    }
    /// The filter (27.3.5): a low of SCL shorter than DNF periods is not a clock.
    static void glitches() {
        using E = I2cV1ClientEvent;
        auto& bench = Desk::bench;
        const uint32_t deep = in_cycles(15);
        Client::release();
        auto s = as_client;
        s.filter = {.analog = false, .digital = 15};
        const bool filtered = Client::init(Desk::clock, {.own = here}, s);
        settle();
        forget();
        // The pulse lasts what its two stores are apart only if the pad makes both
        // edges: a pull-up's takes longer than the filter does. SCL is therefore
        // push-pull for the two, high before and after them.
        uint32_t widest = 0;
        const auto pulse = [&widest] {
            ClientHand::strong_clock(true);
            {
                typename C::Guard guard;
                const uint32_t t0 = Desk::cycles();
                ClientHand::scl(false);
                ClientHand::scl(true);
                const uint32_t width = Desk::cycles() - t0;
                widest = width > widest ? width : widest;
            }
            ClientHand::strong_clock(false);
        };
        // First on the free bus, where no block answers a clock: in a byte a
        // pulse the client sees would bring it to hold SCL against that pad.
        for (uint8_t i = 0; i < 8u; ++i) {
            pulse();
        }
        if (filtered && widest < deep) {
            ClientHand::start();
            (void)ClientHand::address(here, false);
            for (uint8_t i = 0; i < 8u; ++i) {
                ClientHand::sda((0x96u & (0x80u >> i)) != 0u);
                pause(ClientHand::half);
                ClientHand::raise();
                pause(ClientHand::half);
                pulse();
                pause(ClientHand::half);
                ClientHand::scl(false);
                pause(ClientHand::half);
            }
            (void)ClientHand::bit(true);
            ClientHand::stop();
            say("a low of SCL of at most ", widest, " cycles in each bit, against a filter of ", deep);
            bench.verdict("a low of SCL shorter than DNF bus clocks is no clock: the byte is whole",
                          in_[0] == 0x96u && told(std::array{E::addressed, E::byte_received, E::stop}));
        } else {
            say("two stores ", widest, " cycles apart, against a filter of ", deep);
            bench.skip("this core cannot make a pulse shorter than the filter");
        }
    }

    // =============================================================================
    // k - a wire somebody holds
    // =============================================================================

    static void held_wire() {
        auto& bench = Desk::bench;
        quiet();
        HostHand::take();
        const bool up = open_host<Host>();
        const auto ask = [] { return does<Host>(request<Host>(nobody, 1, 0)); };
        const auto goes = [&] { return ask().later(i2c_nack_addr) && stop_sent(); };
        bench.verdict("a free wire: the request goes", up && goes());

        for (const bool clock : {true, false}) {
            clock ? HostHand::scl(false) : HostHand::sda(false);
            settle();
            const bool held = ask().refused(i2c_line_held) && !H::starting() && Host::idle();
            const bool still = Host::recover() && ask().refused(i2c_line_held);   // recover() mends no wire
            clock ? HostHand::scl(true) : HostHand::sda(true);
            settle();
            bench.verdict(clock ? "SCL" : "SDA",
                          " held low: i2c_line_held at once, before and after recover(); let go, the request goes",
                          held && still && goes());
        }

        // Down and back with no STOP: BUSY stands over a wire at rest (27.6.7).
        HostHand::sda(false);
        pause(HostHand::half);
        HostHand::scl(false);
        pause(HostHand::half);
        HostHand::sda(true);
        pause(HostHand::half);
        HostHand::scl(true);
        settle();
        const uint16_t before = Host::unwedges();
        const bool stands = H::busy();
        const bool went = goes();
        const uint16_t cleared = static_cast<uint16_t>(Host::unwedges() - before);
        const bool none = goes() && Host::unwedges() == static_cast<uint16_t>(before + cleared);
        bench.verdict("BUSY over a wire at rest: start() clears it once and the request goes",
                      stands && went && cleared == 1u && none);

        // unstick(): nothing to do, the clock held, the data held for good.
        const bool nothing = Host::unstick() == 0u;
        HostHand::scl(false);
        const uint8_t clock = Host::unstick();
        HostHand::scl(true);
        HostHand::sda(false);
        const uint8_t data = Host::unstick();
        HostHand::sda(true);
        settle();
        bench.verdict("unstick(): 0 on a free wire, i2c_unstick_clock_held, i2c_unstick_short",
                      nothing && clock == i2c_unstick_clock_held && data == i2c_unstick_short);
        (void)Host::recover();
        bench.verdict("the pads are the block's again after it", only_errors_armed() && goes());

        // recover() out of a tenure the wire has frozen.
        ended_ = false;
        const bool begun = !Host::start(request<Host>(nobody, 1, 0));
        HostHand::scl(false);
        pause(us(300));
        const bool frozen = !ended_ && !Host::idle();
        const bool out = Host::recover() && Host::idle();
        HostHand::scl(true);
        settle();
        const bool silent = !ended_;
        bench.verdict("recover() drops a tenure SCL has frozen, tells nothing, and the next request goes",
                      begun && frozen && out && silent && goes());
        HostHand::let_go();

        // A client left in a zero holds SDA: the pulses are the bits up to its
        // next one, or up to the ninth. 0x05 has ones inside: the STOP comes
        // there with a zero behind it, which no clock may bring out. What the
        // client is told of a START and a STOP out of place is printed.
        bool ok = true;
        uint8_t refusals = 0;
        uint8_t errors = 0;
        uint8_t stops = 0;
        for (uint8_t round = 0; round < 16u; ++round) {
            const uint8_t v = round < 8u ? 0x00 : 0x05;
            const auto clocked = static_cast<uint8_t>(round % 8u + 1u);
            if (((v >> (8u - clocked)) & 1u) != 0u) {
                continue;   // a one: nothing is held
            }
            quiet();
            ClientHand::take();
            raise_client({.own = here});
            ClientHand::start();
            (void)ClientHand::address(here, true);
            (void)P::clear_addr();
            const bool wants = appears<P>(Flag::tx_empty);
            P::data(v);
            for (uint8_t i = 1; i < clocked; ++i) {
                (void)ClientHand::bit(true);
            }
            ClientHand::sda(true);
            ClientHand::raise();   // bit `clocked`, and the controller is gone
            pause(ClientHand::half);
            const bool low = !ClientHand::data_high();
            (void)open_host<Host>();
            const uint8_t pulses = Host::unstick();
            const bool freed = Host::lines_high();   // before recover(), which mends no wire
            const uint32_t told = P::status1();
            refusals = static_cast<uint8_t>(refusals + ((told & Flag::ack_failure) != 0u ? 1u : 0u));
            errors = static_cast<uint8_t>(errors + ((told & Flag::bus_error) != 0u ? 1u : 0u));
            stops = static_cast<uint8_t>(stops + ((told & Flag::stop) != 0u ? 1u : 0u));
            (void)Host::recover();
            if (!wants || !low || pulses != i2c_clocks_to_free(v, clocked) || !freed || !goes()) {
                say("byte ", v, " abandoned in bit ", clocked, ": low ", low, ", pulses ", pulses, ", free ", freed);
                ok = false;
            }
        }
        say("fourteen clients abandoned: ", refusals, " told a refusal, ", errors, " a bus error, ", stops, " a STOP");
        bench.verdict("a client abandoned in each zero of 0x00 and of 0x05 lets SDA go at its next one or the ninth", ok);
        quiet();
    }

    // =============================================================================
    // l - a STOP the wire holds back
    // =============================================================================
    // A tenure is over when its STOP is requested, and the STOP is on the wire
    // when SCL has risen: a target that keeps SCL low holds it back, and CR1 may
    // not be written meanwhile (27.6.1).

    /// A write of one byte to the hand, which keeps SCL low behind its last
    /// acknowledge: whether the request ended with its STOP still standing.
    static bool stop_stands() {
        ended_ = false;
        const bool begun = !Host::start(request<Host>(here, 1, 0));
        const bool followed = HostHand::sees_start() && HostHand::hear(true).has_value() && HostHand::hear(true).has_value();
        HostHand::scl(false);
        const bool told = wait([] { return ended_; }, for_ever);
        pause(us(300));
        return begun && followed && told && Host::status() == i2c_ok && Host::idle() && H::stopping();
    }
    static void held_stop() {
        auto& bench = Desk::bench;
        quiet();
        (void)open_host<Host>();
        retime<Host>(slowest);
        HostHand::take();
        const bool stands = stop_stands();
        const uint32_t hz = Desk::Clock::hz;
        const bool busy = Host::prepare(hz) == ClockReady::busy;
        const uint32_t t0 = Desk::cycles();
        const Outcome o = does<Host>(request<Host>(nobody, 1, 0));
        const uint32_t took = Desk::cycles() - t0;
        const bool untouched = H::stopping() && !H::starting();
        HostHand::scl(true);
        const bool leaves = stop_sent() && HostHand::free();
        bench.verdict("a STOP the wire holds back: prepare() busy, start() i2c_timeout with nothing written",
                      stands && busy && o.refused(i2c_timeout) && untouched);
        (void)bench.at_least("start() waited stop_drain_us for it, cycles", took, us(Host::stop_drain_us));
        say("that wait was ", took / us(1), " us");
        bench.verdict("SCL let go, the STOP goes out and the next request goes",
                      leaves && Host::prepare(hz) == ClockReady::ready &&
                          does<Host>(request<Host>(nobody, 1, 0)).later(i2c_nack_addr));
        // A crystal's fall in that state: the block is taken back, nobody is
        // owed an answer.
        const bool again = stop_stands();
        ended_ = false;
        const bool over = Host::fail_over(hz) && !Host::clock_lost() && !ended_ && !H::stopping() && Host::idle();
        HostHand::scl(true);
        settle();
        bench.verdict("fail_over() there takes the block back and tells of no transfer lost", again && over);
        bench.verdict("and the next request goes", does<Host>(request<Host>(nobody, 1, 0)).later(i2c_nack_addr));
        HostHand::let_go();
        // release() waits for a STOP that can leave.
        bool ok = open_ear() && open_host<Host>() && does<Host>(request<Host>(here, 2, 0)).later(i2c_ok);
        Host::release();
        ok = ok && over_with_stop() && heard_all(2);
        bench.verdict("release() right behind a request leaves its STOP on the wire", ok);
        quiet();
    }
    static bool over_with_stop() { return over(1) && ear_.stops == 1u; }

    // =============================================================================
    // m - two controllers
    // =============================================================================

    /// One address, sent by whichever block has the bus, one step a call.
    struct Racer {
        bool done = false;
        bool lost = false;
        bool refused = false;
    };
    template <typename S>
    static void race(Racer& r, uint8_t to) {
        if (r.done) {
            return;
        }
        const uint32_t s1 = S::status1();
        if ((s1 & Flag::arbitration_lost) != 0u) {
            S::clear_errors(Flag::arbitration_lost);
            r.done = r.lost = true;
        } else if ((s1 & Flag::ack_failure) != 0u) {
            S::clear_errors(Flag::ack_failure);
            S::stop();
            r.done = r.refused = true;
        } else if ((s1 & Flag::start_bit) != 0u) {
            S::data(static_cast<uint8_t>(to << 1));
        }
    }
    static void rivals() {
        auto& bench = Desk::bench;
        quiet();
        // Another's tenure on the wire: a clock of 40 us a half, which moves
        // within any look of bus_free_us, the seventeen halves of an address
        // longer than the look.
        const bool up = open_host<Host>();
        raise<P, Desk::client_pins>(with_half(ticks_of(40)));
        P::start();
        bool ok = up && appears<P>(Flag::start_bit);
        P::data(static_cast<uint8_t>(nobody << 1));
        const uint16_t unwedged = Host::unwedges();
        const bool busy = does<Host>(request<Host>(nobody, 1, 0)).refused(i2c_bus_busy) && !H::starting() &&
                          Host::unwedges() == unwedged;
        ok = ok && appears<P>(Flag::ack_failure);
        P::clear_errors(Flag::ack_failure);
        P::stop();
        ok = ok && stop_sent<P>() && wait([] { return !H::busy(); }, for_ever);
        bench.verdict("another's tenure on the wire: i2c_bus_busy, and after its STOP the request goes",
                      ok && busy && does<Host>(request<Host>(nobody, 1, 0)).later(i2c_nack_addr) && stop_sent());
        quiet();
        // A START set while the bus is another's waits for its STOP (27.6.1).
        HostHand::take();
        raise_host(standard);
        HostHand::start();
        settle();
        H::start();
        settle();
        const bool waits = H::starting() && !H::flag(Flag::start_bit) && !H::host();
        HostHand::stop();
        const bool then = appears(Flag::start_bit) && !H::starting() && H::host();
        H::data(static_cast<uint8_t>(nobody << 1));
        const bool ends = appears(Flag::ack_failure);
        H::clear_errors(Flag::ack_failure);
        H::stop();
        bench.verdict("a START set in another's tenure goes out after its STOP", waits && then && ends && stop_sent());
        HostHand::let_go();
        quiet();
        // Both blocks told to START one store after the other. A block sees
        // another's START through its filters, so two stores close enough both
        // reach the wire, and the address decides; further apart, the second
        // waits for the first one's STOP.
        const I2cV1Filter deep{.digital = static_cast<uint8_t>(H::has_filter ? 15u : 0u)};
        raise_host(standard, deep);
        raise<P, Desk::client_pins>(standard, deep);
        uint8_t met = 0;
        ok = true;
        for (uint8_t i = 0; i < 8u && ok; ++i) {
            const bool host_wins = (i & 1u) != 0u;
            const uint8_t mine = host_wins ? 0x12 : 0x52;
            const uint8_t its = host_wins ? 0x52 : 0x12;
            Racer h;
            Racer p;
            const uint32_t word = Cr1::pe | Cr1::start;
            {
                typename C::Guard guard;
                H::regs().CR1 = word;
                P::regs().CR1 = word;
            }
            ok = wait([&] {
                race<H>(h, mine);
                race<P>(p, its);
                return h.done && p.done;
            }, for_ever) && wait([] { return !H::busy() && !P::busy() && !H::stopping() && !P::stopping(); }, for_ever);
            const bool fought = h.lost != p.lost;
            met = static_cast<uint8_t>(met + (fought ? 1u : 0u));
            ok = ok && !H::starting() && !P::starting() && (fought ? h.refused == host_wins : h.refused && p.refused);
            if (!ok) {
                say("round ", i, ": SR1 ", hex(H::status1()), " and ", hex(P::status1()), ", lost ", h.lost, p.lost);
            }
        }
        say(met, " of 8 pairs of STARTs met on the wire");
        bench.verdict("two STARTs at once: the lower address goes to its end, the other block loses and lets go", ok);
        quiet();
    }

    // =============================================================================
    // n - SMBus
    // =============================================================================

    /// Whether the third wire is in, asked of the two pads as plain ones: the
    /// client's pulls low, the host's follows it or its own pull-up.
    static bool alert_wired() {
        using Near = typename C::template Pad<Desk::host_pins.smba>;
        using Far = typename C::template Pad<Desk::client_pins.smba>;
        Near::input(C::PinPull::up);
        Far::output(false, {.open_drain = true});
        settle();
        const bool wired = !Near::read();
        Far::release();
        Near::release();
        return wired;
    }

    static void smbus() {
        auto& bench = Desk::bench;
        quiet();
        // SCL low for 25 ms (27.6.6, TIMEOUT). SMBus itself has a device detect
        // it between 25 and 35 ms; the block may count whole milliseconds, one
        // short at the least.
        const auto in_window = [&](const char* name, uint32_t took) {
            (void)bench.within(name, took / us(1), 24'000u, 35'000u, "us");
        };
        ClientHand::take();
        raise_client({.own = here});
        P::smbus({.enabled = true});
        uint32_t t0 = Desk::cycles();
        ClientHand::scl(false);
        bool came = wait([] { return P::flag(Flag::timeout); }, us(100'000));
        in_window("SCL held low by another: TIMEOUT", Desk::cycles() - t0);
        ClientHand::stop();
        P::clear_errors(Flag::timeout);
        const bool swept = !P::flag(Flag::timeout);
        // What the client itself has stretched: it lets the line go.
        ClientHand::start();
        const bool there = ClientHand::address(here, false);
        ClientHand::scl(true);
        came = came && wait([] { return P::flag(Flag::timeout); }, us(100'000));
        const bool freed = wait([] { return ClientHand::clock_high(); }, us(200));
        bench.verdict("a client's own stretch of 25 ms: TIMEOUT, and it lets SCL go", swept && there && came && freed);
        ClientHand::scl(false);
        ClientHand::stop();
        P::clear_errors(Flag::errors);

        // The addresses its enables answer (27.3.7), beside the own one.
        const auto also = [](uint8_t which, Who as) {
            return answers_only([which, as](uint8_t a) { return a == here ? Who::own : a == which ? as : Who::none; });
        };
        raise_client({.own = here});
        P::smbus({.enabled = true, .arp = true});
        bool only = also(0x61, Who::smb_device);
        P::smbus({.enabled = true, .host = true, .arp = true});
        only = also(0x08, Who::smb_host) && only;
        P::smbus({.enabled = true});
        P::alert(true);
        only = also(0x0C, Who::alert) && only;
        P::alert(false);
        P::smbus({});
        only = answers_only([](uint8_t a) { return a == here ? Who::own : Who::none; }) && only;
        bench.verdict("ENARP answers 0x61 as a device and 0x08 as the host, ALERT 0x0C, each alone", only);
        ClientHand::let_go();
        quiet();

        // A host in SMBus mode whose target keeps SCL low past the time-out:
        // the hardware sends the STOP, the driver tells i2c_bus_error.
        HostHand::take();
        bool ok = open_host<Host>();
        H::smbus({.enabled = true});
        ended_ = false;
        ok = ok && !Host::start(request<Host>(nobody, 1, 0)) && HostHand::sees_start();
        HostHand::scl(false);
        ok = ok && wait([] { return ended_; }, us(100'000)) && Host::status() == i2c_bus_error && Host::idle();
        HostHand::scl(true);
        ok = ok && stop_sent() && HostHand::free();
        bench.verdict("a tenure held past the time-out: i2c_bus_error, and a STOP the hardware sends", ok);
        bench.verdict("after recover() the next request goes",
                      Host::recover() && does<Host>(request<Host>(nobody, 1, 0)).later(i2c_nack_addr) && stop_sent());
        HostHand::let_go();

        if constexpr (Desk::host_pins.smba.valid() && Desk::client_pins.smba.valid()) {
            if (!alert_wired()) {
                bench.skip("the jumper of the alert is not in");
                quiet();
                return;
            }
            // The device's ALERT on the wire of the host's.
            H::smbus({.enabled = true, .host = true});
            Host::claim_smba_pad(true);
            raise_client({.own = here});
            P::smbus({.enabled = true});
            C::template Pad<Desk::client_pins.smba>::function(Desk::client_pins.smba.function, {.pull = pull, .open_drain = true});
            settle();
            H::clear_errors(Flag::smb_alert);
            const bool calm = !H::flag(Flag::smb_alert);
            H::error_interrupt(false);   // looked at here, not by the host's vector
            P::alert(true);
            const bool rung = wait([] { return H::flag(Flag::smb_alert); }, us(200));
            P::alert(false);
            settle();
            H::clear_errors(Flag::smb_alert);
            const bool quiet_again = !H::flag(Flag::smb_alert);
            Host::claim_smba_pad(false);
            C::template Pad<Desk::client_pins.smba>::release();
            bench.verdict("a device's ALERT pulls SMBA low and raises SMBALERT at the host", calm && rung && quiet_again);
        } else {
            bench.skip("no wire for the alert on this desk");
        }
        quiet();
    }

    // =============================================================================
    // o - the checksum
    // =============================================================================

    static constexpr uint8_t crc(uint8_t sum, uint8_t v) {
        sum = static_cast<uint8_t>(sum ^ v);
        for (uint8_t i = 0; i < 8u; ++i) {
            sum = static_cast<uint8_t>((sum << 1) ^ ((sum & 0x80u) != 0u ? 7u : 0u));
        }
        return sum;
    }
    static_assert([] {   // the check value of x8 + x2 + x + 1 from zero, over "123456789"
        uint8_t s = 0;
        for (uint8_t c = '1'; c <= '9'; ++c) {
            s = crc(s, c);
        }
        return s == 0xF4u;
    }());

    /// The fourth byte of a frame: the hardware's checksum, the suite's own, or
    /// a wrong one.
    enum class Fourth : uint8_t { hardware, software, forged };
    struct Checked {
        std::array<uint8_t, 4> got{};
        uint8_t n = 0;
        uint8_t sent = 0;
        bool asked = false;      ///< the sender's PEC requested
        bool checking = false;   ///< and the receiver's
        bool ended = false;
        bool error = false;      ///< PECERR at the receiver
        bool refused = false;    ///< AF at the sender
        bool over = false;
    };
    static constexpr uint8_t sum_of(bool read) {
        uint8_t s = crc(0, static_cast<uint8_t>((here << 1) | (read ? 1u : 0u)));
        for (uint8_t i = 0; i < 3u; ++i) {
            s = crc(s, byte(End::host, i));
        }
        return s;
    }
    /// One step of the sender `S` on its data phase: the PEC requested behind the
    /// TXE of the last byte (27.3.9), or the fourth byte given.
    template <typename S>
    static void feed(Checked& r, uint32_t s1, bool read, Fourth fourth) {
        if ((s1 & Flag::tx_empty) == 0u || r.sent == 4u || r.asked) {
            return;
        }
        if (r.sent < 3u) {
            S::data(byte(End::host, r.sent));
        } else if (fourth == Fourth::hardware) {
            S::pec_transfer();
            r.asked = true;
            return;
        } else {
            S::data(static_cast<uint8_t>(sum_of(read) ^ (fourth == Fourth::forged ? 0x10u : 0u)));
        }
        ++r.sent;
    }
    template <typename S>
    static void collect(Checked& r) {
        const uint8_t v = S::data();
        if (r.n < 4u) {
            r.got[r.n] = v;
        }
        ++r.n;
    }
    /// Three data bytes and a checksum, both ends served by this loop, at the
    /// slowest clock: the receiver's PEC, asked for behind the third byte, has
    /// eight bits to get there.
    static Checked checked(bool read, Fourth fourth) {
        Checked r;
        H::ack(true);
        H::start();
        bool data = false;   // the controller's data phase
        r.over = wait([&] {
            const uint32_t h = H::status1();
            if ((h & Flag::start_bit) != 0u) {
                H::data(static_cast<uint8_t>((here << 1) | (read ? 1u : 0u)));
            } else if ((h & Flag::address) != 0u) {
                (void)H::status2();
                data = true;
            } else if (data && !r.ended) {
                if (read && (h & Flag::rx_not_empty) != 0u) {
                    collect<H>(r);
                    if (r.n == 3u) {
                        // The last byte refused, checked, and the STOP behind it.
                        H::regs().CR1 = Cr1::pe | Cr1::enpec | Cr1::pec | Cr1::stop;
                        r.ended = true;
                    }
                } else if (!read && (h & Flag::ack_failure) != 0u) {
                    r.refused = true;
                    H::stop();
                    r.ended = true;
                } else if (!read && (h & Flag::byte_finished) != 0u && (r.sent == 4u || (r.asked && !H::pec_pending()))) {
                    H::stop();
                    r.ended = true;
                } else if (!read) {
                    feed<H>(r, h, read, fourth);
                }
            }
            const uint32_t p = P::status1();
            if ((p & Flag::address) != 0u) {
                (void)P::status2();
            } else if (read && !P::flag(Flag::ack_failure)) {
                if (P::transmitting()) {
                    feed<P>(r, p, read, fourth);
                }
            } else if (!read && (p & Flag::rx_not_empty) != 0u) {
                collect<P>(r);
                if (r.n == 3u) {
                    P::pec_transfer();
                    r.checking = true;
                }
            }
            return r.ended && !H::stopping() && !H::busy();
        }, for_ever);
        settle();
        if (read && H::flag(Flag::rx_not_empty)) {
            collect<H>(r);
        }
        if (!read && P::flag(Flag::rx_not_empty)) {
            collect<P>(r);
        }
        r.error = read ? H::flag(Flag::pec_error) : P::flag(Flag::pec_error);
        r.refused = r.refused || (read ? P::flag(Flag::ack_failure) : H::flag(Flag::ack_failure));
        H::clear_errors(Flag::errors);
        P::clear_errors(Flag::errors);
        H::pe_cycle();
        P::pe_cycle();
        return r;
    }
    static void checksum() {
        auto& bench = Desk::bench;
        quiet();
        raise_host(slowest);
        raise_client({.own = here});
        H::pec(true);
        P::pec(true);
        for (const bool read : {false, true}) {
            const char* const way = read ? "read" : "written";
            const auto exact = [](const Checked& r) {
                return r.over && r.n >= 3u && r.got[0] == byte(End::host, 0) && r.got[1] == byte(End::host, 1) &&
                       r.got[2] == byte(End::host, 2);
            };
            const auto told = [&](const char* what, const Checked& r) {
                say(way, ", ", what, ": ", r.n, " bytes, the fourth ", hex(r.got[3]), " for ", hex(sum_of(read)), ", PECERR ",
                    r.error, ", refused ", r.refused);
            };
            const Checked own = checked(read, Fourth::hardware);
            told("the hardware's checksum", own);
            // A controller refuses its last byte whatever the check says; a
            // target refuses a checksum that is wrong (27.3.9).
            bench.verdict(way, ": the address and three bytes, the hardware's checksum behind them accepted",
                          exact(own) && !own.error && own.refused == read);
            const Checked soft = checked(read, Fourth::software);
            told("the suite's", soft);
            bench.verdict(way, ": x8 + x2 + x + 1 over the same bytes in its place, accepted too",
                          exact(soft) && !soft.error && soft.refused == read);
            const Checked wrong = checked(read, Fourth::forged);
            told("a wrong one", wrong);
            bench.verdict(way, ": one bit wrong is PECERR at the receiver, and a refusal",
                          exact(wrong) && wrong.error && wrong.refused);
        }
        quiet();
    }

    // =============================================================================
    // p - lives
    // =============================================================================

    static void lives() {
        auto& bench = Desk::bench;
        quiet();
        constexpr uint32_t hz = Desk::Clock::hz;
        constexpr uint32_t half = hz / 2u;
        const auto solved = [](uint32_t core, Speed s) { return i2c_v1_timing_for(C::bus_hz(core), s); };
        bool up = open_host<Host>();
        bool table = Host::reference_hz() == bus_hz;
        for (const Speed s : {Speed::standard_100k, Speed::fast_400k}) {
            const auto t = solved(hz, s);
            table = table && Host::speed_ok(s) == t.has_value() && (!t || *t == Host::timing_of(s));
            table = table && (!t || (Host::scl_hz(s) <= i2c_v1_speed_hz(s) && Host::scl_hz(s) == i2c_v1_scl_hz(bus_hz, *t)));
            table = table && Host::digital_filter_max(s) == i2c_v1_digital_filter_max(bus_hz, s);
            table = table && Host::repeated_start_setup_at_risk(s) == i2c_v1_repeated_start_at_risk(s, Host::scl_hz(s));
        }
        bench.verdict("init(): both speeds solved for the bus clock, 100 kHz in the registers, the errors armed",
                      up && table && H::timing() == Host::timing_of(Speed::standard_100k) && H::enabled() && only_errors_armed());
        // Its own configuration: the rise times and the other duty.
        auto cfg = as_host;
        cfg.duty = I2cV1Duty::ratio_16_9;
        cfg.standard_rise_ns = 500;
        cfg.fast_rise_ns = 200;
        const bool own = Host::init(Desk::clock, cfg) &&
                         Host::timing_of(Speed::standard_100k) ==
                             i2c_v1_timing_for(bus_hz, Speed::standard_100k, cfg.duty, 500) &&
                         (!Host::speed_ok(Speed::fast_400k) ||
                          Host::timing_of(Speed::fast_400k) == i2c_v1_timing_for(bus_hz, Speed::fast_400k, cfg.duty, 200)) &&
                         H::timing() == Host::timing_of(Speed::standard_100k);
        bench.verdict("init() takes the wire's rise times and the duty of fast mode", own);
        cfg = as_host;
        cfg.filter = {.analog = false, .digital = 4};
        const bool filtered = Host::init(Desk::clock, cfg);
        if constexpr (H::has_filter) {
            const bool there = H::filter() == cfg.filter;
            (void)Host::recover();
            bench.verdict("init() takes the filters, and recover() writes them again", filtered && there && H::filter() == cfg.filter);
        } else {
            bench.verdict("init() is false for a filter on a chip without one", !filtered);
        }
        cfg.filter.digital = 16;
        const bool too_long = Host::init(Desk::clock, cfg);
        cfg = as_host;
        cfg.standard_rise_ns = 65'000;
        bench.verdict("init() is false for a filter past fifteen, and for a rise time TRISE cannot hold",
                      !too_long && !Host::init(Desk::clock, cfg));

        // The next speed's registers are written once, and stay.
        up = open_host<Host>();
        if (Host::speed_ok(Speed::fast_400k)) {
            (void)does<Host>(request<Host>(nobody, 0, 0, I2cEngine::interrupt, Speed::fast_400k));
            const bool fast = stop_sent() && H::timing() == Host::timing_of(Speed::fast_400k);
            (void)Host::recover();
            const bool still = H::timing() == Host::timing_of(Speed::fast_400k);
            (void)does<Host>(request<Host>(nobody, 0, 0));
            bench.verdict("each request runs at its own speed's registers, recover() keeping the ones in force",
                          up && fast && still && H::timing() == Host::timing_of(Speed::standard_100k));
        }
        // The clock's verbs, with the clock standing still: what they write.
        HostHand::take();
        (void)stop_sent();
        const bool ready = Host::prepare(hz) == ClockReady::ready;
        ended_ = false;
        (void)Host::start(request<Host>(nobody, 1, 0));
        HostHand::scl(false);
        const bool busy = Host::prepare(hz) == ClockReady::busy;
        const bool cut = Host::fail_over(hz) && Host::idle() && Host::clock_lost() && !Host::clock_lost() && !ended_ &&
                         only_errors_armed();
        HostHand::scl(true);
        settle();
        const bool untouched = Host::fail_over(hz) && !Host::clock_lost();
        bench.verdict("prepare(): ready at rest and busy in a tenure; fail_over() cuts it, told once", ready && busy && cut && untouched);
        Host::commit(half);
        const auto at_half = solved(half, Speed::standard_100k);
        bench.verdict("commit(): both speeds solved for the new rate, the one in force written",
                      Host::reference_hz() == C::bus_hz(half) && Host::speed_ok(Speed::standard_100k) == at_half.has_value() &&
                          (!at_half || (H::timing() == *at_half && Host::timing_of(Speed::standard_100k) == *at_half)) &&
                          H::enabled());
        // A rate too slow for any speed: the registers keep their row.
        const I2cV1Timing before = H::timing();
        Host::commit(1'000'000);
        const bool kept = !Host::speed_ok(Speed::standard_100k) && !Host::speed_ok(Speed::fast_400k) && H::timing() == before &&
                          does<Host>(request<Host>(nobody, 1, 0)).refused(i2c_rejected);
        bench.verdict("commit() to a rate with no speed: the registers kept, a request i2c_rejected", kept);
        Host::commit(hz);
        bench.verdict("and back: the next request goes", does<Host>(request<Host>(nobody, 1, 0)).later(i2c_nack_addr));
        Host::release();
        settle();
        bench.verdict("release(): the gate closed, the wires free", !H::bus_clock() && HostHand::free());
        const uint32_t reference = Host::reference_hz();
        Host::commit(half);
        bench.verdict("a released host is ready for any clock and follows none",
                      Host::prepare(half) == ClockReady::ready && Host::fail_over(half) && !H::bus_clock() &&
                          Host::reference_hz() == reference && !Host::clock_lost());
        (void)open_host<Host>();
        bench.verdict("a second init() finds a clean block", does<Host>(request<Host>(nobody, 2, 0)).later(i2c_nack_addr));
        // Over a block that runs, with an address no host's init() writes in it.
        (void)stop_sent();
        (void)H::addresses({.own = here});
        bench.verdict("init() over a live block starts clean", open_host<Host>() && !H::holds_target());
        Host::release();
        HostHand::let_go();
        quiet();

        // The client's half of the same.
        ClientHand::take();
        const uint32_t freq = standard.freq_mhz;
        const uint32_t armed = freq | Enable::event | Enable::buffer | Enable::error;
        const bool client = Client::init(Desk::clock, {.own = here}, as_client) && P::regs().CR2 == armed &&
                            P::acknowledging() && P::enabled() && Client::serves(hz) && !Client::serves(1'000'000);
        bench.verdict("a client's init(): FREQ, the three interrupts, ACK", client);
        // The host of the same instance is not running, and touches nothing.
        Rival::commit(half);
        const bool aside = P::regs().CR2 == armed && Rival::prepare(half) == ClockReady::ready && Rival::fail_over(half) &&
                           P::regs().CR2 == armed && P::acknowledging();
        bench.verdict("the host of a client's instance leaves the block to it", aside);
        P::control2(standard.freq_mhz, 0u);
        ClientHand::start();
        (void)ClientHand::address(here, false);
        const bool held = Client::prepare(half) == ClockReady::ready;
        Client::commit(half);
        const uint32_t freq_half = at_half ? at_half->freq_mhz : freq;
        const bool written = P::regs().CR2 == freq_half && P::enabled() && Client::addressed();
        Client::commit(1'000'000);   // no rate of a client's: serves() says so
        const bool refused = P::regs().CR2 == freq_half;
        Client::commit(hz);
        (void)Client::answer_address();
        const bool byte_in = ClientHand::send(0x4B) && Client::data_ready() && Client::take() == 0x4Bu;
        ClientHand::stop();
        bench.verdict("commit() in a tenure: FREQ alone, the match and the bytes kept",
                      held && written && refused && P::regs().CR2 == freq && byte_in && Client::stop_seen());
        Client::clear_stop();
        Client::release();
        settle();   // the client's pull-ups went with it
        Client::commit(half);
        bench.verdict("release(): the gate closed, the wires free, nobody at the address, no clock followed",
                      !P::bus_clock() && ClientHand::free() && !ClientHand::probe(here));
        const bool bad_own = !Client::init(Desk::clock, {.own = 0x80}, as_client);
        auto bad = as_client;
        bad.filter.digital = 16;
        const bool bad_filter = !Client::init(Desk::clock, {.own = here}, bad);
        bench.verdict("a client's init() refuses an address of eight bits and a filter past fifteen", bad_own && bad_filter);
        const bool plain = Client::init(Desk::clock, {.own = here}, true) && (P::regs().CR1 & Cr1::nostretch) != 0u;
        bench.verdict("init() with NOSTRETCH by its short form", plain);
        ClientHand::let_go();
        quiet();
    }

    // =============================================================================
    // q - a stream that fails
    // =============================================================================
    // A transfer error of the DMA in a tenure: the host ends it on the wire and
    // tells i2c_v1_dma_fault once, and the next request needs nothing of the
    // program. The address the streams cannot reach is the desk's.

    static void stream_faults() {
        auto& bench = Desk::bench;
        quiet();
        if constexpr (!engines) {
            bench.skip("no DMA engine on this desk");
        } else if constexpr (!requires { Desk::nowhere(); }) {
            bench.skip("this desk names no address its engines cannot reach");
        } else {
            if (!open_ear() || !open_host<DmaHost>()) {
                bench.verdict("both ends come up", false);
                quiet();
                return;
            }
            for (const Shape& s : {Shape{4, 0}, Shape{0, 4}, Shape{0, 1}, Shape{2, 4}}) {
                const bool source = s.rx == 0u;
                auto r = request<DmaHost>(here, s.tx, s.rx, I2cEngine::dma);
                if (source) {
                    r.tx = lend<Lease::reply>(Desk::nowhere());
                } else {
                    r.rx = lend<Lease::reply>(const_cast<uint8_t*>(Desk::nowhere()));
                }
                hush();
                const Outcome o = does<DmaHost>(r);
                const bool closed = over(1) && stop_sent();
                settle();   // a second end would have come by now
                const bool ok = o.later(i2c_v1_dma_fault) && closed && ear_.matches == (s.tx != 0u && s.rx != 0u ? 2u : 1u) &&
                                ear_.stops + ear_.nacks == 1u && ear_.errors == 0u && DmaHost::idle() && DmaHost::lines_high() &&
                                only_errors_armed();
                say("write ", s.tx, " read ", s.rx, ": matches ", ear_.matches, ", stops ", ear_.stops, ", refusals ", ear_.nacks,
                    ", bytes heard ", ear_.heard, ", status ", o.status);
                bench.verdict(source ? "a write the stream cannot read" : "a read the stream cannot store",
                              ": i2c_dma_fault, one end, both lines high", ok);
                hush();
                const Outcome next = does<DmaHost>(request<DmaHost>(here, 4, 4, I2cEngine::dma));
                const bool exact = next.later(i2c_ok) && over(1) && heard_all(4) && read_all(4);
                if (!exact) {
                    differs("the request after it", next);
                }
                bench.verdict("the next request is exact, with no recover()", exact);
            }
        }
        quiet();
    }

    // =============================================================================
    // r - the engines beside other streams
    // =============================================================================
    // A late stream leaves BTF up and SCL low until it has served DR (27.3.3), so
    // the bytes and the ends do not depend on the load.

    static void beside_others() {
        auto& bench = Desk::bench;
        quiet();
        if constexpr (!engines) {
            bench.skip("no DMA engine on this desk");
        } else if constexpr (!requires { Desk::others(true); }) {
            bench.skip("this desk has no other copies to run");
        } else {
            const auto speed = i2c_v1_timing_for(bus_hz, Desk::fastest) ? Desk::fastest : Speed::standard_100k;
            if (!open_ear() || !open_host<DmaHost>()) {
                bench.verdict("both ends come up", false);
                quiet();
                return;
            }
            bool exact = true;
            bool once = true;
            Desk::others(true);
            for (uint8_t round = 0; round < 10u; ++round) {
                for (const Shape& s : {Shape{0, 1}, Shape{0, 2}, Shape{0, 3}, Shape{8, 0}, Shape{1, 8}}) {
                    hush();
                    const Outcome o = does<DmaHost>(request<DmaHost>(here, s.tx, s.rx, I2cEngine::dma, speed));
                    ended_ = false;
                    const bool closed = over(1);
                    settle();
                    once = once && closed && ear_.stops + ear_.nacks == 1u && !ended_;
                    if (!o.later(i2c_ok) || !read_all(s.rx) || !heard_all(s.tx)) {
                        say("round ", round, ", write ", s.tx, " read ", s.rx);
                        differs("  the host", o);
                        exact = false;
                    }
                }
            }
            Desk::others(false);
            bench.verdict("five shapes beside other copies, ten of each: every byte exact, i2c_ok", exact);
            bench.verdict("one end a request", once);
            bench.verdict("the copies are exact themselves", Desk::others_right());
            DmaHost::release();
        }
        quiet();
    }

    // ---- the state ------------------------------------------------------------------------

    static inline Vector host_event_ = nullptr;
    static inline Vector host_error_ = nullptr;
    static inline Vector client_event_ = nullptr;
    static inline Vector client_error_ = nullptr;
    static inline volatile bool ended_ = false;
    static inline volatile uint32_t entries_ = 0;
    static inline Ear ear_{};
    static inline std::array<uint8_t, 260> out_{};
    static inline std::array<uint8_t, 260> in_{};
    static inline std::array<I2cV1ClientEvent, 24> story_{};
    static inline volatile uint8_t logged_ = 0;
    static inline uint8_t given_ = 0;
    static inline uint8_t taken_ = 0;
};

} // namespace brio
