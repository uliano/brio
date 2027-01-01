/*
 * i2c_v2_suite.hpp
 *
 * The test suite of ST's I2C, versions 2 and 3 (brio/st/i2c_v2.hpp): one set
 * of letters for every chip that carries the block, and for its model on a
 * PC. It judges the driver against the block's description, the manual's
 * (RM0444 chapter 32, RM0440 chapter 39, RM0390 chapter 23, RM0481 chapter
 * 53: section numbers below are RM0444's) and the registers'
 * (brio/st/regs/i2c_v2.hpp, i2c_v3.hpp), and it judges nothing else: not the
 * core that runs it, not its compiler, not the family's other drivers.
 *
 * THE BUS is two instances of one chip on two wires, SCL and SDA, the first
 * instance the host and the second the client. On a board they are jumpers;
 * on a PC they are SimPads::join(). A chip with one instance runs the same
 * suite with two free pads on the wires in the second one's place: the
 * letters that need two blocks then say that they are skipped.
 *
 * A HAND is the third party every bus test needs: two pads of the other end
 * used as open-drain outputs, which clock a frame, hold a line or break a
 * byte at a pace of their own. The bus has no lower bound on its rate, so a
 * hand is as slow as the core and proves the same.
 *
 * THE DESK is the type the suite is a template over, everything that is not
 * the block:
 *
 *     struct Desk {
 *         using Chip = ...;                  // the chip's table of the block (I2cV2Chip)
 *         using Clock = ...;                 // the program's clock, running, and
 *         static constexpr Clock clock{};    // one object of it
 *         static constexpr uint8_t host = 1, client = 2;    // the instances, or one twice
 *         static constexpr StI2cPinsOf<Chip> host_pins{...}, client_pins{...};
 *         static constexpr StI2cPinsOf<Chip> hand{...};     // with one instance: the pads on its wires
 *         static constexpr StI2cSetup<Chip> setup{...};     // kernel clock, pull-ups, the bus's edges
 *         static constexpr StI2cSpeed fastest = ...;        // what the wires' pull-ups carry
 *         using HostTx = ..., HostRx = ...;  // DMA engines of bytes, or Chip::NoEngine
 *         static uint32_t cycles();          // a counter at Clock::hz, 32 bits, that
 *                                            // interrupts masked for long do not stop
 *         static void idle();                // one turn of a wait with no register in it
 *         // Optional, each asked of the desk by the letter that uses it:
 *         static const uint8_t* nowhere(bool source);
 *                                            // an address the host's engines cannot write or, for a
 *                                            // source, whose first byte the core reads and whose next
 *                                            // the engines cannot; null for a side that has none
 *         static void others(bool on);       // copies on channels no letter uses, one after another
 *                                            // while on, ranked above the host's engines, fed by idle()
 *         static bool others_right();        // after others(false): some were made, all exact
 *         using Console = ...;               // where print() goes
 *         static inline ... bench;           // a TestBench, or anything with its verdicts' verbs
 *     };
 *     using Suite = brio::I2cV2Suite<Desk>;
 *
 * The program binds Suite::host_isr() and Suite::host_error_isr() to the
 * host instance's vectors, Suite::client_isr() and Suite::client_error_isr()
 * to the client's (the first of each pair alone, where one line carries
 * both), Suite::dma_isr() to every channel's, calls Suite::letters() once
 * and drives the bench's menu.
 *
 * HOW A VERDICT STAYS INDEPENDENT OF THE CORE. SCL is stretched by whoever
 * is late (32.4.7), so bytes, flags and their order are the same on any
 * core. A time is judged in the kernel clock, as the difference of two runs
 * that the core has the same part in, within two turns of the polling loop
 * that reads its end. What the core costs is printed and fails nothing.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <array>
#include <optional>
#include <utility>

#include "kernel/borrowed.hpp"
#include "st/i2c_v2.hpp"
#include "util/i2c_bus.hpp"
#include "util/print.hpp"
#include "util/register.hpp"

#include "i2c_hand.hpp"
#include "partner_link.hpp"
#include "suite_tools.hpp"

namespace brio {

template <typename Desk>
class I2cV2Suite : SuiteTools<Desk> {
    using Tools = SuiteTools<Desk>;
    using Tools::pause;
    using Tools::say;
    using Tools::settle;
    using Tools::us;
    using Tools::wait;

    using C = typename Desk::Chip;
    using Regs = typename C::Regs;
    using Cr1 = typename Regs::Cr1;
    using Cr2 = typename Regs::Cr2;
    using Oar1 = typename Regs::Oar1;
    using Oar2 = typename Regs::Oar2;
    using Timeoutr = typename Regs::Timeoutr;
    using Isr = typename Regs::Isr;
    using Pins = StI2cPinsOf<C>;

    /// Two instances on the wires, or one and a hand.
    static constexpr bool pair = Desk::client != Desk::host;
    using H = I2cV2<C, Desk::host>;
    using P = I2cV2<C, Desk::client>;
    using Host = I2cV2Host<C, Desk::host, Desk::host_pins>;
    using DmaHost = I2cV2Host<C, Desk::host, Desk::host_pins, typename Desk::HostTx, typename Desk::HostRx>;
    using Client = I2cV2Client<C, Desk::client, Desk::client_pins>;
    /// A second controller, on the client's instance.
    using Rival = I2cV2Host<C, Desk::client, Desk::client_pins>;

    static constexpr bool engines = DmaHost::has_dma;

    static constexpr uint8_t here = 0x5A;       ///< the client's address, 1011010
    static constexpr uint8_t nobody = 0x2D;     ///< one no letter's client answers

public:
    I2cV2Suite() = delete;

    static void letters() {
        auto& b = Desk::bench;
        b.letter('a', "the registers of every instance against their description, no wire", registers);
        b.letter('b', "the resource's verbs: what each writes, what each refuses", verbs);
        b.letter('c', "the clock on the wire: TIMINGR's five fields and the filter, timed", timing);
        b.letter('d', "the host task: every shape of a request, on both engines", shapes);
        b.letter('e', "the host task: every status it can answer", statuses);
        b.letter('f', "past the byte counter: 255 and 256 bytes under RELOAD, and short blocks", reloads);
        b.letter('g', "addresses: ten bits, the second one and its masks, the general call", addresses);
        b.letter('h', "stretching: who holds SCL, when, and for how long", stretching);
        b.letter('i', "no stretching: the overrun, the underrun, a byte loaded in time", unstretched);
        b.letter('j', "the client's events in their order, and a frame that breaks", client_events);
        b.letter('k', "a wire somebody holds: start(), recover(), unstick()", held_wire);
        b.letter('l', "two controllers on one bus", rivals);
        b.letter('m', "SMBus: the time-outs, the default addresses, the alert", smbus);
        b.letter('n', "SMBus: the checksum, sent and checked by both ends", checksum);
        b.letter('o', "the clock's verbs, a second init, and what release() leaves", lives);
        if constexpr (H::has_auto_clear) {
            b.letter('p', "the two automatic clears of the client's flags", auto_clears);
        }
        b.letter('q', "a DMA channel that fails on the bus, in a write and in a read", channel_faults);
        b.letter('r', "the engines beside other channels' copies", beside_others);
        b.letter('s', "the harness's partner as the target: a refusal, a read, a stretched clock", partnered);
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
        const uint32_t t0 = Desk::cycles();
        entries_ = entries_ + 1u;
        if (v != nullptr) {
            v();
        }
        in_vectors_ = in_vectors_ + (Desk::cycles() - t0);
    }

    /// Longer than anything on this bus takes: 255 bytes at 100 kHz are 23 ms.
    static constexpr uint32_t for_ever = us(400'000);

    /// The kernel clock's rate, as the chip's table finds it.
    static uint32_t kernel_hz() { return C::template kernel_begin<Desk::host>(Desk::clock, Desk::setup.kernel); }
    /// Kernel clocks in the counter's cycles.
    static uint32_t in_cycles(uint32_t ticks) {
        return static_cast<uint32_t>(static_cast<uint64_t>(ticks) * Desk::Clock::hz / kernel_hz());
    }

    /// Byte `i` of what an end sends; the ends' streams differ.
    enum class End : uint8_t { host, client };
    static constexpr uint8_t byte(End from, uint32_t i) {
        return static_cast<uint8_t>(Tools::word(i + (from == End::client ? 0x0001'0000UL : 0u)) >> 3);
    }

    // ---- the blocks by hand ------------------------------------------------------------

    template <Pins pins>
    using Scl = typename C::template Pad<pins.scl>;
    template <Pins pins>
    using Sda = typename C::template Pad<pins.sda>;

    static constexpr typename C::PinPull pull = Desk::setup.internal_pull_up ? C::PinPull::up : C::PinPull::none;

    template <Pins pins>
    static void claim() {
        Scl<pins>::function(pins.scl.function, {.pull = pull, .open_drain = true, .speed = pins.speed});
        Sda<pins>::function(pins.sda.function, {.pull = pull, .open_drain = true, .speed = pins.speed});
    }

    /// An instance from its reset to PE set, with no task over it.
    template <typename S, Pins pins>
    static bool raise(const StI2cConfig& c, const StI2cAddressConfig& own = {.enable = false}) {
        S::bus_clock(true);
        S::reset();
        claim<pins>();
        settle();
        const bool ok = S::kernel_clock(Desk::setup.kernel) && S::configure(c) && S::addresses(own);
        S::enable();
        return ok;
    }
    static bool raise_host(const StI2cConfig& c) { return raise<H, Desk::host_pins>(c); }
    static bool raise_client(const StI2cConfig& c, const StI2cAddressConfig& own) {
        return raise<P, Desk::client_pins>(c, own);
    }
    static StI2cBusTiming edges(StI2cSpeed s) { return Desk::setup.bus ? *Desk::setup.bus : st_i2c_bus_timing(s); }
    /// The standard mode's own timing.
    static StI2cConfig standard() {
        StI2cConfig c{};
        const auto s = StI2cSpeed::standard_100k;
        c.timing = st_i2c_timing_for(C::analog_filter, kernel_hz(), s, {}, edges(s)).value_or(StI2cTiming{15, 255, 255, 1, 4});
        return c;
    }
    /// The slowest clock the block makes: 4096 kernel clocks low and as many
    /// high, in which any core follows it by looking at the pads.
    static constexpr StI2cTiming slowest{15, 255, 255, 1, 4};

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

    // ---- a hand ---------------------------------------------------------------------------

    template <Pins pins>
    using Hand = I2cHand<Tools, C, pins, pull>;
    static constexpr Pins far_pins = [] {
        if constexpr (pair) {
            return Desk::client_pins;
        } else {
            return Desk::hand;
        }
    }();
    static constexpr Pins near_pins = [] {
        if constexpr (pair) {
            return Desk::host_pins;
        } else {
            return Desk::hand;
        }
    }();
    /// Facing the host's instance, on the client's pads; and the other way.
    using HostHand = Hand<far_pins>;
    using ClientHand = Hand<near_pins>;

    // ---- a client whose program only looks ------------------------------------------------------
    // The match stands BEFORE the ninth bit: ADDR rises at the address's last
    // one, SCL is held there and SDA is still free, and the acknowledge goes out
    // once ADDR is cleared. A hand that clocks an address through therefore
    // needs somebody to clear it: the client's vector, or meet().

    struct Met {
        bool match = false;    ///< ADDR up after the eighth bit
        bool held = false;     ///< SCL low with the hand's let go, SDA not yet pulled
        bool reads = false;
        uint8_t code = 0;
    };
    static void eight(uint8_t v) {
        for (uint8_t i = 0; i < 8u; ++i) {
            (void)ClientHand::bit((v & (0x80u >> i)) != 0u);
        }
    }
    /// SCL let go by the hand and still low 200 us after, a hundred times what
    /// the pull-ups take.
    static bool low_for_long() {
        ClientHand::sda(true);
        ClientHand::scl(true);
        pause(us(200));
        return !ClientHand::clock_high();
    }
    /// An address byte from the hand; `then` runs while its match stands. Whether
    /// it was acknowledged, and in met_ what stood before.
    template <typename Then>
    static bool meet(uint8_t v, Then then) {
        eight(v);
        met_ = {.match = P::flag(StI2cFlag::addr)};
        if (met_.match) {
            met_.held = low_for_long() && ClientHand::data_high();
            met_.reads = P::host_reads();
            met_.code = P::matched_address();
            then();
            P::clear(StI2cClear::addr);
        }
        return !ClientHand::bit(true);
    }
    static bool meet(uint8_t v) { return meet(v, [] {}); }
    static constexpr uint8_t to_write(uint8_t seven) { return static_cast<uint8_t>(seven << 1); }
    static constexpr uint8_t to_read(uint8_t seven) { return static_cast<uint8_t>(seven << 1 | 1u); }

    // ---- a client that answers from its vector ------------------------------------------------

    static constexpr uint16_t most = 260;
    struct Ear {
        std::array<uint8_t, most> in{};
        uint16_t heard = 0;
        uint16_t given = 0;
        uint16_t matches = 0;
        uint16_t reads = 0;       ///< matches the host reads in
        uint16_t nacks = 0;
        uint16_t stops = 0;
        uint16_t errors = 0;
        bool sending = false;     ///< a read half is open
        uint16_t refuse = most;   ///< the byte it does not acknowledge, from 0
        uint32_t late = 0;        ///< cycles it dawdles before each answer
    };
    static inline volatile bool ear_on_ = false;

    static void listen() {
        if (ear_.late != 0u) {
            pause(ear_.late);
        }
        // The byte after the one that waits in RXDR is refused before that
        // one is taken: SCL is held at its ninth bit until then.
        const uint32_t p = Client::isr();
        const bool first = (p & StI2cFlag::addr) != 0u && (p & StI2cFlag::stop) == 0u && ear_.refuse == 0u;
        const bool next = (p & StI2cFlag::rxne) != 0u && ear_.heard + 1u == ear_.refuse;
        if (first || next) {
            P::nack_next(true);
        }
        heard(Client::service());
    }
    static void listen_errors() { heard(Client::error_service()); }
    static void heard(StI2cClientEvent e) {
        switch (e) {
            case StI2cClientEvent::addressed:
                ear_.matches++;
                ear_.sending = Client::host_reads_last();
                ear_.reads = static_cast<uint16_t>(ear_.reads + (ear_.sending ? 1u : 0u));
                break;
            case StI2cClientEvent::byte_received: {
                const uint8_t v = Client::take();
                if (ear_.heard < most) {
                    ear_.in[ear_.heard] = v;
                }
                ear_.heard++;
                break;
            }
            case StI2cClientEvent::byte_wanted:
                // TXIS rises with the byte before, so a late client finds it
                // after the NACK or the STOP: only a store in TXDR takes it
                // down, and that byte is nobody's.
                Client::give(byte(End::client, ear_.given));
                if (!ear_.sending) {
                    Client::flush();
                }
                ear_.given++;
                break;
            case StI2cClientEvent::nacked:
                ear_.nacks++;
                ear_.sending = false;
                Client::flush();
                break;
            case StI2cClientEvent::stop:
                ear_.stops++;
                ear_.sending = false;
                Client::flush();
                break;
            case StI2cClientEvent::error: ear_.errors++; break;
            default: break;
        }
    }
    static constexpr uint32_t ear_enables = StI2cInterrupt::rx | StI2cInterrupt::tx | StI2cInterrupt::addr |
                                            StI2cInterrupt::nack | StI2cInterrupt::stop | StI2cInterrupt::error;
    static bool open_ear(const StI2cAddressConfig& own = {.own = here}, StI2cSpeed speed = StI2cSpeed::standard_100k) {
        client_event_ = listen;
        client_error_ = listen_errors;
        hush();
        if (!Client::init(Desk::clock, own, speed, Desk::setup)) {
            return false;
        }
        Client::interrupt(ear_enables, true);
        return true;
    }
    static void hush() {
        typename C::Guard guard;
        ear_ = {};
    }
    /// The client's last event of a tenure is its STOP: `n` of them seen.
    static bool stops(uint16_t n) {
        return wait([n] { return stops_now() >= n; }, for_ever);
    }
    static uint16_t stops_now() {
        typename C::Guard guard;
        return ear_.stops;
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
        const bool up = Task::init(Desk::clock, Desk::setup);
        settle();
        return up;
    }

    static constexpr uint8_t unwritten = 0xA7;
    template <typename Task>
    static typename Task::Request request(uint8_t addr, uint8_t tx, uint8_t rx, I2cEngine engine = I2cEngine::interrupt,
                                          StI2cSpeed speed = StI2cSpeed::standard_100k) {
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
            say("no end: ISR ", hex(H::flags()), " CR2 ", hex(H::cr2()));
            (void)Task::recover();
        }
        return o;
    }
    static void differs(const char* what, const Outcome& o) {
        say(what, ": at once ", o.at_once, ", told ", o.told, ", status ", o.status);
    }

    // =============================================================================
    // a - the registers
    // =============================================================================

    template <uint8_t n>
    static void registers_of() {
        using S = I2cV2<C, n>;
        static constexpr std::array<const char*, 4> name{"I2C1", "I2C2", "I2C3", "I2C4"};
        auto& bench = Desk::bench;
        S::bus_clock(true);
        const bool gate = S::bus_clock();
        S::reset();
        auto* const block = reinterpret_cast<typename C::Word*>(&S::regs());
        bool resets = true;
        for (const Register& r : Regs::registers) {
            const uint32_t v = block[r.offset / 4u];
            if (v != r.reset) {
                say(r.name, " after reset ", hex(v), " for ", hex(r.reset));
                resets = false;
            }
        }
        // The bits written: not PE, which starts the block; NOSTRETCH and DNF
        // apart from SBC and WUPEN, which exclude them (32.4.8, 32.9.1); not
        // the halves this instance is without.
        const uint32_t missing = (S::has_smbus ? 0u : Cr1::smbhen | Cr1::smbden | Cr1::alerten | Cr1::pecen) |
                                 (S::wakes_from_stop ? 0u : uint32_t{Cr1::wupen});
        const uint32_t apart = Cr1::nostretch | Cr1::dnf;
        bool holds = true;
        const auto held = [&](const Register& r, uint32_t bits, uint32_t enables) {
            typename C::Word& w = block[r.offset / 4u];
            w = bits;
            const uint32_t up = w;
            w = bits & ~enables;   // what an enable locks moves once it is down
            const uint32_t half = w;
            w = 0u;
            const uint32_t down = w;
            if (up != bits || half != (bits & ~enables) || down != 0u) {
                say(r.name, " wrote ", hex(bits), " read ", hex(up), ", then ", hex(half), ", then ", hex(down));
                holds = false;
            }
        };
        const uint32_t cr1 = Cr1::reg.bits(Access::rw) & ~(Cr1::pe | missing);
        held(Cr1::reg, cr1 & ~apart, 0u);
        held(Cr1::reg, cr1 & ~(Cr1::sbc | Cr1::wupen), 0u);
        held(Cr2::reg, Cr2::reg.bits(Access::rw), 0u);
        held(Oar1::reg, Oar1::reg.bits(Access::rw), Oar1::oa1en);
        held(Oar2::reg, Oar2::reg.bits(Access::rw), Oar2::oa2en);
        held(Regs::Timingr::reg, Regs::Timingr::reg.bits(Access::rw), 0u);
        if (S::has_smbus) {
            held(Timeoutr::reg, Timeoutr::reg.bits(Access::rw), Timeoutr::timouten | Timeoutr::texten);
        }
        S::regs().TIMINGR = 0x1034'5678u;
        S::regs().OAR2 = Oar2::oa2en;
        S::reset();
        const bool pulsed = S::regs().TIMINGR == 0u && S::regs().OAR2 == 0u;
        const bool kernel = S::kernel_clock(Desk::setup.kernel) && S::kernel_clock() == Desk::setup.kernel;
        const bool refused = refuses_what_is_missing<S>();
        S::bus_clock(false);
        bench.verdict(name[n - 1u], ": the clock gate opens and closes", gate && !S::bus_clock());
        bench.verdict(name[n - 1u], ": every register reads its reset value after the RCC's reset", resets && pulsed);
        bench.verdict(name[n - 1u], ": every writable bit holds a one and a zero, no other bit moves", holds);
        bench.verdict(name[n - 1u], ": the kernel clock's selector reads back", kernel);
        if constexpr (!S::has_smbus || !S::wakes_from_stop) {
            bench.verdict(name[n - 1u], ": configure() refuses each half the instance is without, nothing written", refused);
        }
    }
    /// The bits an instance without the SMBus half, or without the wake from
    /// Stop, keeps at zero (32.9.1), each asked of configure() alone.
    template <typename S>
    static bool refuses_what_is_missing() {
        bool all = S::timing({1, 2, 3, 4, 5});
        const uint32_t before = S::timing_reg();
        const auto refused = [&](bool StI2cConfig::* half) {
            StI2cConfig c{};
            c.*half = true;
            return !S::configure(c) && S::regs().CR1 == 0u && S::timing_reg() == before;
        };
        if constexpr (!S::has_smbus) {
            all = refused(&StI2cConfig::smbus_host) && refused(&StI2cConfig::smbus_device) &&
                  refused(&StI2cConfig::smbus_alert) && refused(&StI2cConfig::pec) && all;
        }
        if constexpr (!S::wakes_from_stop) {
            all = refused(&StI2cConfig::wake_from_stop) && all;
        }
        return all && S::configure({});
    }
    static void registers() {
        quiet();
        [&]<uint8_t... i>(std::integer_sequence<uint8_t, i...>) {
            ([&] {
                if constexpr (C::template present<i + 1u>()) {
                    registers_of<i + 1u>();
                }
            }(), ...);
        }(std::make_integer_sequence<uint8_t, 4>{});
    }

    // =============================================================================
    // b - the resource's verbs
    // =============================================================================

    static void verbs() {
        auto& bench = Desk::bench;
        quiet();
        claim<Desk::host_pins>();
        settle();
        H::bus_clock(true);
        H::reset();
        auto& r = H::regs();

        StI2cConfig c{};
        c.timing = {3, 0x13, 0x0F, 2, 4};   // table 173, 100 kHz: 0x30420F13
        c.filters = {false, 5};
        c.no_stretch = true;
        c.general_call = true;
        bench.verdict("configure(): TIMINGR and CR1, PE left down",
                      H::configure(c) && r.TIMINGR == 0x3042'0F13u &&
                          r.CR1 == (Cr1::anfoff | Cr1::dnf.of(5) | Cr1::nostretch | Cr1::gcen));
        const StI2cTiming t = H::timing();
        const StI2cFilters f = H::filters();
        bench.verdict("timing() and filters() read back what was written",
                      t.presc == 3u && t.scll == 0x13u && t.sclh == 0x0Fu && t.sdadel == 2u && t.scldel == 4u &&
                          !f.analog && f.digital == 5u && H::timing_reg() == 0x3042'0F13u && H::no_stretch() &&
                          H::general_call() && !H::byte_control());
        bench.verdict("byte control is refused beside NOSTRETCH, and NOSTRETCH's configuration with it", [&] {
            StI2cConfig both = c;
            both.byte_control = true;
            StI2cConfig wakes{};
            wakes.wake_from_stop = true;
            wakes.filters.digital = 1;
            StI2cConfig wide{};
            wide.timing.presc = 16;
            return !H::byte_control(true) && !H::byte_control() && !H::configure(both) && !H::configure(wakes) &&
                   !H::configure(wide) && r.TIMINGR == 0x3042'0F13u;
        }());
        if constexpr (!H::has_auto_clear) {
            StI2cConfig newer{};
            newer.stop_auto_clear = true;
            StI2cConfig newer2{};
            newer2.addr_auto_clear = true;
            StI2cConfig newer3{};
            newer3.fast_plus = true;
            bench.verdict("the bits of version 3 are refused on a version 2",
                          !H::configure(newer) && !H::configure(newer2) && !H::configure(newer3));
        } else {
            StI2cConfig newer{};
            newer.stop_auto_clear = newer.addr_auto_clear = newer.fast_plus = true;
            const bool all = H::configure(newer) && r.CR1 == (Cr1::stopfaclr | Cr1::addraclr | Cr1::fmp);
            H::auto_clear(false, true);
            const bool stop_only = !H::addr_auto_clear() && H::stop_auto_clear();
            H::auto_clear(true, false);
            const bool addr_only = H::addr_auto_clear() && !H::stop_auto_clear();
            H::fast_plus(false);
            const bool weak = !H::fast_plus();
            H::fast_plus(true);
            const bool strong = H::fast_plus();
            bench.verdict("version 3's bits: ADDRACLR, STOPFACLR and FMP, each alone",
                          all && stop_only && addr_only && weak && strong);
        }
        // Every configuring bit of its own.
        StI2cConfig one{};
        one.byte_control = true;
        bool each = H::configure(one) && r.CR1 == Cr1::sbc;
        if constexpr (H::has_smbus) {
            StI2cConfig m{};
            m.smbus_host = true;
            each = each && H::configure(m) && r.CR1 == Cr1::smbhen;
            m = {};
            m.smbus_device = true;
            each = each && H::configure(m) && r.CR1 == Cr1::smbden;
            m = {};
            m.smbus_alert = true;
            each = each && H::configure(m) && r.CR1 == Cr1::alerten;
            m = {};
            m.pec = true;
            each = each && H::configure(m) && r.CR1 == Cr1::pecen;
        }
        bench.verdict("configure(): SBC and the SMBus bits, each its own", each);

        // With PE set the configuration is locked.
        (void)H::configure(c);
        H::enable();
        const bool locked = H::enabled() && !H::configure({}) && !H::timing(StI2cTiming{}) && !H::filters({}) &&
                            !H::no_stretch(false) && r.TIMINGR == 0x3042'0F13u;
        bench.verdict("with PE set: configure(), timing(), filters(), no_stretch() answer false, nothing written",
                      locked && r.CR1 == (Cr1::pe | Cr1::anfoff | Cr1::dnf.of(5) | Cr1::nostretch | Cr1::gcen));
        if constexpr (StI2cOwnFmPlus<Regs>) {
            const bool up_late = H::fast_plus(true) || H::fast_plus();
            const bool raised = H::disable() && H::fast_plus(true);
            H::enable();
            const bool down_late = H::fast_plus(false) || !H::fast_plus();
            const bool lowered = H::disable() && H::fast_plus(false) && !H::fast_plus();
            H::enable();
            bench.verdict("fast_plus() is refused with PE set, up and down, and moves FMP with it clear",
                          !up_late && raised && !down_late && lowered);
        }
        bench.verdict("cycle() ends with PE set, disable() with it clear, the configuration kept",
                      H::cycle() && H::enabled() && H::disable() && !H::enabled() && r.TIMINGR == 0x3042'0F13u);
        const bool filtered = H::filters({true, 9}) && r.CR1 == (Cr1::dnf.of(9) | Cr1::nostretch | Cr1::gcen) &&
                              !H::filters({true, 16});
        const bool stretched = H::no_stretch(false) && H::byte_control(true) && H::byte_control() &&
                               H::byte_control(false) && H::timing({0, 1, 2, 3, 4}) && r.TIMINGR == 0x0043'0201u;
        H::general_call(false);
        bench.verdict("with PE clear each of them writes its own bits alone",
                      filtered && stretched && r.CR1 == Cr1::dnf.of(9));

        // The interrupts and the DMA requests.
        H::interrupt(StI2cInterrupt::rx | StI2cInterrupt::stop, true);
        const bool two = H::interrupts() == (Cr1::rxie | Cr1::stopie);
        H::interrupt(StI2cInterrupt::rx, false);
        const bool left = H::interrupts() == Cr1::stopie;
        H::dma_transmit(true);
        const bool tx = H::dma_transmit() && !H::dma_receive();
        H::dma_receive(true);
        H::dma_transmit(false);
        const bool rx = !H::dma_transmit() && H::dma_receive();
        H::enables(StI2cInterrupt::error | StI2cDmaEnable::tx);
        const bool whole = r.CR1 == (Cr1::dnf.of(9) | Cr1::errie | Cr1::txdmaen);
        H::enables(0u);
        bench.verdict("interrupt(), dma_transmit(), dma_receive() and enables() move their bits alone",
                      two && left && tx && rx && whole && r.CR1 == Cr1::dnf.of(9));

        // The own addresses.
        const bool none = !H::holds_target();
        const bool seven = H::addresses({.own = 0x35, .second = 0x71, .second_mask = StI2cOa2Mask::low_3,
                                         .second_enable = true}) &&
                           r.OAR1 == (Oar1::oa1en | (0x35u << 1)) && H::own_address() == 0x35u &&
                           r.OAR2 == (Oar2::oa2en | Oar2::oa2msk.of(3) | Oar2::oa2.of(0x71)) && H::holds_target();
        const bool ten = H::addresses({.own = 0x2A5, .mode = StI2cAddressMode::ten_bit}) &&
                         r.OAR1 == (Oar1::oa1en | Oar1::oa1mode | 0x2A5u) && H::own_address10() == 0x2A5u &&
                         r.OAR2 == 0u && H::oar1() == r.OAR1 && H::oar2() == 0u;
        const bool refused = !H::addresses({.own = 0x80}) &&
                             !H::addresses({.own = 0x400, .mode = StI2cAddressMode::ten_bit}) &&
                             !H::addresses({.own = 1, .second = 0x80}) && H::own_address10() == 0x2A5u;
        (void)H::addresses({.enable = false, .second = 0x11, .second_enable = true});
        const bool second = H::holds_target();
        (void)H::addresses({.enable = false});
        H::general_call(true);
        const bool general = H::holds_target();
        H::general_call(false);
        bench.verdict("addresses(): seven bits, ten bits, the second with its mask, and what does not fit refused",
                      none && seven && ten && refused);
        bench.verdict("holds_target() sees either address and the general call", second && general && !H::holds_target());

        // The RCC's reset under a running block: every setting comes back.
        const uint32_t control = r.CR1;
        bool kept = H::addresses({.own = 0x35, .second = 0x71, .second_mask = StI2cOa2Mask::low_3, .second_enable = true});
        if constexpr (H::has_smbus) {
            kept = kept && H::timeouts(0x123, true, true, 0x456, true);
        }
        H::interrupt(StI2cInterrupt::error, true);
        H::enable();
        const std::array<uint32_t, 5> was{r.CR1, r.OAR1, r.OAR2, r.TIMINGR, r.TIMEOUTR};
        H::restart();
        kept = kept && was == std::array<uint32_t, 5>{r.CR1, r.OAR1, r.OAR2, r.TIMINGR, r.TIMEOUTR} && H::enabled();
        kept = kept && H::disable();
        H::restart();
        bench.verdict("restart(): the block reset, its settings and its enables as they were, PE too",
                      kept && !H::enabled() && r.OAR2 == was[2]);
        if constexpr (H::has_smbus) {
            (void)H::timeouts(0, false, false, 0, false);
        }
        (void)H::addresses({.enable = false});
        r.CR1 = control;

        // CR2's words, with no START: PE is clear.
        const bool w7 = H::transfer(0x35, true, 200, false, true) &&
                        r.CR2 == (Cr2::sadd.of(0x35u << 1) | Cr2::rd_wrn | Cr2::nbytes.of(200) | Cr2::reload) &&
                        H::nbytes() == 200u && H::cr2() == r.CR2;
        const bool w10 = H::transfer(0x2A5, true, 3, true, false, StI2cAddressMode::ten_bit, true) &&
                         r.CR2 == (Cr2::sadd.of(0x2A5) | Cr2::rd_wrn | Cr2::add10 | Cr2::head10r | Cr2::nbytes.of(3) |
                                   Cr2::autoend);
        const bool no = !H::transfer(0x80, false, 1, true) && !H::transfer(0x35, false, 1, true, true) &&
                        !H::transfer(0x400, false, 1, true, false, StI2cAddressMode::ten_bit);
        bench.verdict("transfer(): SADD, RD_WRN, ADD10, HEAD10R, NBYTES, AUTOEND, RELOAD, and what is refused",
                      w7 && w10 && no);
        const bool again = !H::reload(0, true, false) && !H::reload(1, true, true) && H::reload(77, false, true) &&
                           H::nbytes() == 77u && (r.CR2 & (Cr2::autoend | Cr2::reload)) == Cr2::autoend &&
                           H::reload(5, true, false) && (r.CR2 & (Cr2::autoend | Cr2::reload)) == Cr2::reload;
        bench.verdict("reload(): NBYTES with RELOAD or AUTOEND, zero and both refused", again);
        if constexpr (H::has_smbus) {
            const bool under = !H::pec_byte(true);   // RELOAD stands
            const bool codes = !H::timeouts(0x1000, false, true, 0, false) && !H::timeouts(0, false, false, 0x1000, true) &&
                               r.TIMEOUTR == 0u;
            const bool set = H::timeouts(0x123, true, true, 0x456, true) &&
                             r.TIMEOUTR == (Timeoutr::timeouta.of(0x123) | Timeoutr::tidle | Timeoutr::timouten |
                                            Timeoutr::timeoutb.of(0x456) | Timeoutr::texten);
            const bool half = H::timeouts(0x321, false, false, 0x654, true) &&
                              H::timeouts() == (Timeoutr::timeouta.of(0x321) | Timeoutr::timeoutb.of(0x654) | Timeoutr::texten);
            bench.verdict("timeouts() writes a running pair again, and refuses thirteen bits; PECBYTE is refused under RELOAD",
                          under && codes && set && half);
        }
        [&]<uint8_t... i>(std::integer_sequence<uint8_t, i...>) {
            ([&] {
                if constexpr (C::template present<i + 1u>()) {
                    using S = I2cV2<C, i + 1u>;
                    if constexpr (!S::has_smbus) {
                        S::bus_clock(true);
                        S::reset();
                        bench.verdict("an instance without SMBus refuses the time-outs and PECBYTE",
                                      !S::timeouts(1, false, true, 0, false) && !S::pec_byte(true) && S::timeouts() == 0u);
                        S::bus_clock(false);
                    }
                    if constexpr (!S::wakes_from_stop) {
                        bench.verdict("an instance that does not wake refuses to",
                                      !S::wake_from_stop(true) && !S::wake_from_stop() && S::exti_line == 0xFFu);
                    }
                }
            }(), ...);
        }(std::make_integer_sequence<uint8_t, 4>{});
        if constexpr (H::wakes_from_stop) {
            H::reset();
            (void)H::kernel_clock(Desk::setup.kernel);
            const bool may = C::kernel_wakes(Desk::setup.kernel);
            (void)H::filters({true, 1});
            const bool with_filter = H::wake_from_stop(true);
            (void)H::filters({});
            (void)H::no_stretch(true);
            const bool unstretched_too = H::wake_from_stop(true);
            (void)H::no_stretch(false);
            const bool clean = H::wake_from_stop(true);
            const bool up = H::wake_from_stop() && (r.CR1 & Cr1::wupen) != 0u;
            const bool off = H::wake_from_stop(false) && !H::wake_from_stop();
            bench.verdict("wake_from_stop() is refused with DNF, with NOSTRETCH and on a kernel clock that stops",
                          !with_filter && !unstretched_too && clean == may && up == may && off);
        }
        H::reset();
        H::bus_clock(false);
    }

    // =============================================================================
    // c - the clock on the wire
    // =============================================================================
    // A probe, an address nobody acknowledges, is work of the block alone: a
    // START, nine bits and the STOP it sends by itself (32.4.9). On the wire
    // that is ten periods of SCL low and nine high, a START's hold and a
    // STOP's setup, and the last two last SCLH's time (32.9.5): 10 lows and 11
    // highs. Every one of them is counted from an edge as the block sees it
    // through its filters: a low from SCL's fall, a high from its rise, the
    // START's hold from SDA's fall. With the STOP, which STOPF waits for, they
    // are 22. SDA falls SDADEL after the START is launched as it does after
    // each of the ten falls of SCL: eleven times. And a block just enabled
    // leaves the bus free for SCLL's time before its first START, tBUF: the
    // START is asked for after it.

    static constexpr uint32_t lows = 10;
    static constexpr uint32_t highs = 11;
    static constexpr uint32_t moves = 11;
    static constexpr uint32_t edges_seen = 22;

    /// tBUF, twice: SCLL + 1 prescaled clocks (32.9.5), from PE.
    static void bus_free_time(const StI2cTiming& t) { pause(2u * in_cycles((t.scll + 1u) * (t.presc + 1u))); }

    /// A probe's cycles from its START's store to STOPF, on `timing`.
    static uint32_t probe_cycles(const StI2cConfig& c) {
        if (!raise_host(c)) {
            return 0;
        }
        bus_free_time(c.timing);
        typename C::Guard guard;
        const uint32_t t0 = Desk::cycles();
        (void)H::transfer_now(nobody, false, 0, true);
        const bool over = wait([] { return H::flag(StI2cFlag::stop); }, for_ever);
        const uint32_t t = Desk::cycles() - t0;
        return over && H::flag(StI2cFlag::nack) ? t : 0u;
    }
    /// One turn of that loop.
    static uint32_t turn() {
        const uint32_t t0 = Desk::cycles();
        uint32_t looks = 0;
        (void)wait([&looks] { return H::flag(StI2cFlag::alert) || ++looks == 64u; }, for_ever);
        return (Desk::cycles() - t0 + 63u) / 64u;
    }
    static void timing() {
        auto& bench = Desk::bench;
        quiet();
        HostHand::take();   // both ends' pull-ups on the wires, as on a bus of two
        StI2cConfig base{};
        base.timing = {15, 100, 100, 0, 0};
        const uint32_t t0 = probe_cycles(base);
        const uint32_t look = turn();
        // Two looks' error on a difference; an edge falls anywhere in a kernel
        // clock; and 2 % where the kernel clock has an oscillator of its own.
        const auto tells = [&](const char* name, const StI2cConfig& c, uint32_t ticks) {
            const uint32_t t = probe_cycles(c);
            const uint32_t due = in_cycles(ticks);
            const uint32_t slack = 2u * look + in_cycles(edges_seen) + (C::kernel_moves(Desk::setup.kernel) ? 0u : due / 50u);
            (void)bench.within(name, t - t0, due > slack ? due - slack : 0u, due + slack, "cycles more");
        };
        bench.verdict("a probe of an absent address ends with NACKF and STOPF", t0 != 0u);
        StI2cConfig c = base;
        c.timing.scll = 200;
        tells("SCLL 100 higher at PRESC 15: ten lows, 16000 kernel clocks", c, lows * 100u * 16u);
        c = base;
        c.timing.sclh = 200;
        tells("SCLH 100 higher: eleven highs, 17600", c, highs * 100u * 16u);
        // At PRESC 7 every count halves; the sum tells PRESC's own +1.
        c = base;
        c.timing.scll = c.timing.sclh = 201;
        c.timing.presc = 7;
        const uint32_t halved = probe_cycles(c);
        const uint32_t slack = 2u * look + in_cycles(edges_seen) + (C::kernel_moves(Desk::setup.kernel) ? 0u : t0 / 50u);
        (void)bench.within("SCLL and SCLH 201 at PRESC 7 last as 101 at PRESC 15 do, cycles more",
                           static_cast<int32_t>(halved - t0), -static_cast<int32_t>(slack),
                           static_cast<int32_t>(slack));
        // The stretch after every falling edge, [(SDADEL + SCLDEL + 1) x (PRESC +
        // 1) + 1] (32.4.5's note), where it is longer than SCLL's time. The least
        // of them, 129 kernel clocks and SCL's rise, is what SDA has to rise in.
        StI2cConfig tight = base;
        tight.timing = {15, 0, 100, 0, 7};
        const uint32_t short_low = probe_cycles(tight);
        const auto longer = [&](const char* name, const StI2cTiming& t, uint32_t ticks) {
            StI2cConfig d = tight;
            d.timing = t;
            const uint32_t got = probe_cycles(d) - short_low;
            const uint32_t want = in_cycles(ticks);
            const uint32_t room = 2u * look + in_cycles(edges_seen) + (C::kernel_moves(Desk::setup.kernel) ? 0u : want / 50u);
            (void)bench.within(name, got, want > room ? want - room : 0u, want + room, "cycles more");
        };
        longer("SCLDEL 8 higher holds each low 128 kernel clocks longer", {15, 0, 100, 0, 15}, lows * 8u * 16u);
        longer("SDADEL 15 higher, 240, and the START's fall too", {15, 0, 100, 15, 7}, moves * 15u * 16u);
        // The digital filter delays every edge the block waits for (32.4.5).
        c = base;
        c.filters.digital = 15;
        const uint32_t filtered = probe_cycles(c) - t0;
        const uint32_t deeper = in_cycles(edges_seen * 15u);
        const uint32_t blur = 2u * look + in_cycles(edges_seen) + (C::kernel_moves(Desk::setup.kernel) ? 0u : deeper / 50u);
        (void)bench.within("DNF 15 delays each of the 22 edges by 15 kernel clocks", filtered,
                           deeper > blur ? deeper - blur : 0u, deeper + blur, "cycles more");
        // What is left of a period beside the two counts is tSYNC1 + tSYNC2
        // (32.4.9): the filters, two to three kernel clocks and the wire's
        // rise. Up to six tenths of the supply that is 0.92 RC: on the pull-ups
        // of two pads, 55 kOhm each at most, 2.5 us for a wire of 100 pF. The
        // bound gives each period 3 us for its rise and the filters.
        const uint32_t counted = in_cycles((lows + highs) * 101u * 16u);
        const uint32_t sync = t0 > counted ? t0 - counted : 0u;
        const uint32_t floor = in_cycles(lows * 4u);
        const uint32_t error = look + (C::kernel_moves(Desk::setup.kernel) ? 0u : counted / 50u);
        say("the edges take ", sync, " cycles in ten periods, SCL's rise and the filters in them");
        (void)bench.within("ten periods are the two counts and the edges' delays, cycles", t0,
                           counted + floor > error ? counted + floor - error : 0u,
                           counted + error +
                               lows * (us(3) + in_cycles(6u)) + us(2));
        for (uint8_t i = 0; i < 3u; ++i) {
            const auto s = static_cast<StI2cSpeed>(i);
            if (s > Desk::fastest) {
                bench.skip("a speed the wires' pull-ups do not carry");
                continue;
            }
            const auto t = st_i2c_timing_for(C::analog_filter, kernel_hz(), s, {}, edges(s));
            if (!t) {
                bench.skip("a speed this kernel clock does not make");
                continue;
            }
            // Asked for a rate, the block is at it or under it: nine whole bits.
            c = {};
            c.timing = *t;
            const uint32_t took = probe_cycles(c);
            const uint32_t least = static_cast<uint32_t>(9ULL * Desk::Clock::hz / st_i2c_speed_hz(s));
            say(st_i2c_speed_hz(s), " Hz asked: a probe in ", took, " cycles");
            (void)bench.at_least("a speed is a ceiling: nine bits take at least their time, cycles", took,
                                 least - least / 50u);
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
    static constexpr std::array<Shape, 17> all_shapes{{{0, 0}, {1, 0}, {2, 0}, {3, 0}, {17, 0}, {254, 0}, {255, 0},
                                                       {0, 1}, {0, 2}, {0, 3}, {0, 16}, {0, 255},
                                                       {1, 1}, {2, 1}, {1, 2}, {5, 7}, {255, 255}}};

    /// `longest`: the most bytes of a half, so that the long ones are sent
    /// once for each engine.
    template <typename Task>
    static void every_shape(const char* title, I2cEngine engine, StI2cSpeed speed, uint8_t longest) {
        auto& bench = Desk::bench;
        if (!open_ear({.own = here}, speed) || !open_host<Task>()) {
            bench.verdict(title, ": both ends come up", false);
            return;
        }
        bool ok = true;
        for (const Shape& s : all_shapes) {
            if (s.tx > longest || s.rx > longest) {
                continue;
            }
            hush();
            entries_ = 0;
            const Outcome o = does<Task>(request<Task>(here, s.tx, s.rx, engine, speed));
            const bool closed = stops(1);
            const uint16_t matches = s.tx != 0u && s.rx != 0u ? 2 : 1;
            // Of the bytes it was asked for the client has the one more it
            // was told to load.
            const bool good = o.later(i2c_ok) && closed && ear_.matches == matches && ear_.stops == 1u &&
                              ear_.errors == 0u && ear_.reads == (s.rx != 0u ? 1u : 0u) &&
                              ear_.nacks == (s.rx != 0u ? 1u : 0u) && heard_all(s.tx) && read_all(s.rx);
            if (!good) {
                say("write ", s.tx, " read ", s.rx, ": matches ", ear_.matches, " reads ", ear_.reads, " stops ",
                    ear_.stops, " nacks ", ear_.nacks, " errors ", ear_.errors);
                differs("  the host", o);
                ok = false;
            }
            if (s.tx == 255u && s.rx == 0u) {
                say(title, ": 255 bytes written in ", entries_, " entries of both ends");
            }
            ok = ok && Task::idle() && Task::lines_high();
        }
        bench.verdict(title, ": every length, both ways, each byte exact and one STOP", ok);
        bench.verdict(title, ": no bus error, no late read", Task::spurious_bus_errors() == 0u && Task::late_reads() == 0u);
        Task::release();
    }
    static void shapes() {
        auto& bench = Desk::bench;
        quiet();
        if constexpr (!pair) {
            bench.skip("one instance: no client to answer");
        } else {
            static constexpr std::array<const char*, 3> by_interrupt{"100 kHz, interrupt", "400 kHz, interrupt",
                                                                     "1 MHz, interrupt"};
            static constexpr std::array<const char*, 3> by_dma{"100 kHz, DMA", "400 kHz, DMA", "1 MHz, DMA"};
            const auto runs = [](StI2cSpeed s) {
                return s <= Desk::fastest && st_i2c_timing_for(C::analog_filter, kernel_hz(), s, {}, edges(s)).has_value();
            };
            for (uint8_t i = 0; i < 3u; ++i) {
                const auto s = static_cast<StI2cSpeed>(i);
                const bool last = i == 2u || !runs(static_cast<StI2cSpeed>(i + 1u));
                const uint8_t longest = last ? 255 : 17;
                if (!runs(s)) {
                    bench.skip("a speed the wires or the kernel clock do not carry");
                    continue;
                }
                every_shape<Host>(by_interrupt[i], I2cEngine::interrupt, s, longest);
                if constexpr (engines) {
                    every_shape<DmaHost>(by_dma[i], I2cEngine::dma, s, longest);
                }
            }
            if constexpr (engines) {
                every_shape<DmaHost>("100 kHz, the interrupt on a host with engines", I2cEngine::interrupt,
                                     StI2cSpeed::standard_100k, 17);
            } else {
                bench.skip("no DMA engine on this desk");
            }
            // A buffer left out: the bytes still go, 0xFF, and those read are
            // dropped.
            (void)open_ear();
            (void)open_host<Host>();
            auto r = request<Host>(here, 3, 4);
            r.tx = {};
            r.rx = {};
            const Outcome o = does<Host>(r);
            bench.verdict("with no buffers a write sends 0xFF and a read drops its bytes",
                          o.later(i2c_ok) && stops(1) && ear_.heard == 3u && ear_.in[0] == 0xFFu && ear_.in[1] == 0xFFu &&
                              ear_.in[2] == 0xFFu && in_[0] == unwritten);
        }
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
        // Nobody at the address: a probe, writes, a read, both.
        bool absent = true;
        for (const Shape& s : {Shape{0, 0}, Shape{1, 0}, Shape{2, 0}, Shape{9, 0}, Shape{0, 3}, Shape{2, 3}}) {
            const Outcome o = does<Task>(request<Task>(nobody, s.tx, s.rx, engine));
            if (!o.later(i2c_nack_addr) || in_[0] != unwritten) {
                say("write ", s.tx, " read ", s.rx);
                differs("  nobody there", o);
                absent = false;
            }
        }
        bench.verdict(title, ": an address nobody acknowledges is i2c_nack_addr, whatever the request", absent);
        bool refused = true;
        for (const uint8_t a : {uint8_t{0x00}, uint8_t{0x07}, uint8_t{0x78}, uint8_t{0x7F}, uint8_t{0xFF}}) {
            refused = refused && does<Task>(request<Task>(a, 1, 0, engine)).refused(i2c_rejected);
        }
        auto fast = request<Task>(nobody, 1, 0, engine);
        fast.speed = static_cast<StI2cSpeed>(2);
        if (!Task::speed_ok(fast.speed)) {
            refused = refused && does<Task>(fast).refused(i2c_rejected);
        }
        auto odd = request<Task>(nobody, 1, 0, static_cast<I2cEngine>(7));
        refused = refused && does<Task>(odd).refused(i2c_rejected);
        refused = refused && !H::busy() && Task::idle();
        bench.verdict(title, ": a reserved address, an impossible speed, an unknown engine: i2c_rejected at once", refused);
        bench.verdict(title, ": 0x08 and 0x77 are addresses",
                      does<Task>(request<Task>(0x08, 1, 0, engine)).later(i2c_nack_addr) &&
                          does<Task>(request<Task>(0x77, 1, 0, engine)).later(i2c_nack_addr));
        if constexpr (pair) {
            // The client refuses byte k, from the first to the last.
            if (!open_ear()) {
                bench.verdict(title, ": the client comes up", false);
                return;
            }
            bool data = true;
            for (const uint8_t rx : {uint8_t{0}, uint8_t{2}}) {
                for (uint16_t k = 0; k < 6u; ++k) {
                    hush();
                    ear_.refuse = k;
                    const Outcome o = does<Task>(request<Task>(here, 6, rx, engine));
                    const bool closed = stops(1);
                    if (!o.later(i2c_nack_data) || !closed || !heard_all(static_cast<uint16_t>(k + 1u)) ||
                        ear_.matches != 1u || in_[0] != unwritten) {
                        say("byte ", k, " refused, read half ", rx);
                        differs("  the host", o);
                        data = false;
                    }
                }
            }
            bench.verdict(title, ": a data byte refused is i2c_nack_data at each place, and the STOP follows it", data);
            hush();
            ear_.refuse = 0;
            const bool one = does<Task>(request<Task>(here, 1, 0, engine)).later(i2c_nack_data) && stops(1);
            hush();
            const bool after = does<Task>(request<Task>(here, 4, 4, engine)).later(i2c_ok) && stops(1) && heard_all(4) &&
                               read_all(4);
            bench.verdict(title, ": the only byte refused too, and the next request is exact", one && after);
        }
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
        if constexpr (!pair) {
            bench.skip("one instance: no client to refuse a byte");
        }
        (void)open_host<Host>();
        bench.verdict("the engine a host was not given is i2c_rejected",
                      does<Host>(request<Host>(nobody, 2, 0, I2cEngine::dma)).refused(i2c_rejected));
        Host::release();

        // Lost arbitration, at each bit where the address has a one: another
        // party holds SDA low while the block lets it go. At the slowest
        // clock the hand follows the bits by looking.
        (void)open_host<Host>();
        (void)H::disable();
        (void)H::timing(slowest);
        H::enable();
        HostHand::take();
        bool lost = true;
        for (uint8_t bit = 0; bit < 7u; ++bit) {
            constexpr uint8_t to = 0x55;   // 1010101
            if (((to << bit) & 0x40u) == 0u) {
                continue;
            }
            ended_ = false;
            const bool begun = !Host::start(request<Host>(to, 1, 0));
            bool followed = HostHand::sees_start();
            for (uint8_t i = 0; i < bit; ++i) {
                followed = followed && HostHand::falls();
            }
            HostHand::sda(false);   // SCL is low: the bit is the hand's
            const bool told = wait([] { return ended_; }, for_ever);
            const bool named = Host::status() == i2c_arb_lost && Host::idle();
            // The block has let both lines go; the hand ends the frame.
            const bool released = wait([] { return HostHand::clock_high(); }, for_ever);
            HostHand::scl(false);
            HostHand::stop();
            const bool clean = wait([] { return !H::busy(); }, for_ever);
            if (!(begun && followed && told && named && released && clean)) {
                say("bit ", bit, ": begun ", begun, " followed ", followed, " told ", told, " status ", Host::status(),
                    " released ", released, " free ", clean);
                lost = false;
                (void)Host::recover();
            }
        }
        bench.verdict("arbitration lost in the address, at each of its ones: i2c_arb_lost, both lines let go", lost);
        // A bus error does not end the tenure: a STOP and a START forced into
        // the address leave it to its own end.
        ended_ = false;
        const bool begun = !Host::start(request<Host>(0x7F & 0x55, 1, 0));
        bool followed = HostHand::sees_start() && wait([] { return HostHand::clock_high(); }, for_ever);
        for (uint8_t i = 0; i < 2u; ++i) {   // the third bit, a one with SCL high
            followed = followed && HostHand::falls();
        }
        followed = followed && wait([] { return HostHand::clock_high(); }, for_ever);
        pause(in_cycles(64));   // the block has sampled its one
        HostHand::sda(false);
        pause(in_cycles(64));
        HostHand::sda(true);
        const bool told = wait([] { return ended_; }, for_ever);
        say("a START and a STOP inside a byte: ", Host::spurious_bus_errors(), " bus errors, status ", Host::status());
        bench.verdict("a START and a STOP inside the address are bus errors, counted, and the tenure still ends",
                      begun && followed && told && Host::spurious_bus_errors() != 0u && Host::idle());
        HostHand::let_go();
        quiet();
    }

    // =============================================================================
    // f - past the byte counter
    // =============================================================================

    struct Run {
        uint16_t done = 0;
        uint16_t reloads = 0;
        uint32_t flags = 0;
        bool over = false;
    };
    static bool appears(uint32_t mask) {
        return wait([mask] { return H::flag(mask); }, for_ever);
    }
    /// A controller's transfer of `n` bytes by the resource's verbs, NBYTES
    /// written again at each TCR.
    static Run carry(uint16_t addr, bool read, uint16_t n, StI2cAddressMode mode = StI2cAddressMode::seven_bit,
                     uint16_t block = 255) {
        Run r;
        uint16_t left = n;
        uint16_t chunk = left < block ? left : block;
        bool more = left > chunk;
        H::clear(StI2cClear::all);
        if (!H::transfer_now(addr, read, static_cast<uint8_t>(chunk), !more, more, mode)) {
            return r;
        }
        while (left != 0u) {
            for (; chunk != 0u; --chunk, --left, ++r.done) {
                if (!appears(StI2cFlag::stop | (read ? StI2cFlag::rxne : StI2cFlag::txis))) {
                    r.flags = H::flags();
                    return r;
                }
                if (read) {
                    if (!H::flag(StI2cFlag::rxne)) {
                        r.flags = H::flags();
                        return r;
                    }
                    in_[r.done % in_.size()] = H::data();
                    if (in_[r.done % in_.size()] != byte(End::client, r.done)) {
                        say("byte ", r.done, " read ", hex(in_[r.done % in_.size()]));
                        return r;
                    }
                } else {
                    if (!H::flag(StI2cFlag::txis)) {
                        r.flags = H::flags();
                        r.over = H::flag(StI2cFlag::stop);
                        return r;
                    }
                    H::data(byte(End::host, r.done));
                }
            }
            if (more) {
                if (!appears(StI2cFlag::transfer_reload | StI2cFlag::stop) || !H::flag(StI2cFlag::transfer_reload)) {
                    r.flags = H::flags();
                    return r;
                }
                ++r.reloads;
                chunk = left < block ? left : block;
                more = left > chunk;
                (void)H::reload(static_cast<uint8_t>(chunk), more, !more);
            }
        }
        r.over = appears(StI2cFlag::stop);
        r.flags = H::flags();
        H::clear(StI2cClear::all);
        return r;
    }
    static void reloads() {
        auto& bench = Desk::bench;
        quiet();
        if constexpr (!pair) {
            bench.skip("one instance: no client to answer");
        } else {
            bool ok = open_ear() && raise_host(standard());
            for (const auto& [n, block] : {std::array<uint16_t, 2>{255, 255}, {256, 255}, {4, 1}, {40, 13}}) {
                for (const bool read : {false, true}) {
                    hush();
                    const Run r = carry(here, read, n, StI2cAddressMode::seven_bit, block);
                    const bool closed = stops(1);
                    const bool good = r.over && r.done == n && r.reloads == (n - 1u) / block && closed &&
                                      (r.flags & (StI2cFlag::nack | StI2cFlag::errors)) == 0u && ear_.matches == 1u &&
                                      (read ? ear_.nacks == 1u : heard_all(n));
                    if (!good) {
                        say(n, read ? " read, " : " written, ", r.done, " done, ", r.reloads, " reloads, ISR ", hex(r.flags));
                        ok = false;
                    }
                }
            }
            bench.verdict("255 and 256 bytes in one tenure, and blocks of one and of thirteen: TCR at each block's end", ok);

            // TCIE stands for both ends of the counter (32.7). The line is not
            // enabled: what is asked is the mask of what stands.
            hush();
            const auto ends_as = [](uint32_t flag, uint8_t v) {
                if (!appears(StI2cFlag::txis)) {
                    return false;
                }
                H::data(v);
                H::interrupt(StI2cInterrupt::transfer_complete, true);
                const bool so = wait([] { return H::pending_events() != 0u; }, for_ever) && H::pending_events() == flag;
                H::interrupt(StI2cInterrupt::transfer_complete, false);
                return so && H::pending_events() == 0u;
            };
            const bool block_end = H::transfer_now(here, false, 1, false, true) && ends_as(StI2cFlag::transfer_reload, 0x2C);
            const bool last_end = H::reload(1, false, false) && ends_as(StI2cFlag::transfer_complete, 0x3D);
            H::stop();
            bench.verdict("TCIE: pending at TCR and at TC, each by its own flag", block_end && last_end && stops(1));
        }
        quiet();
    }

    // =============================================================================
    // g - addresses
    // =============================================================================

    /// The addresses of seven bits an own configuration answers, asked one by
    /// one from the wire and judged against `due`.
    template <typename Due>
    static bool answers_only(Due due) {
        bool ok = true;
        for (uint16_t a = 0; a < 128u; ++a) {
            P::clear(StI2cClear::all);
            const auto seven = static_cast<uint8_t>(a);
            ClientHand::start();
            const bool told_yes = meet(to_write(seven));
            ClientHand::stop();
            if (told_yes != due(seven) || met_.match != told_yes || (met_.match && (met_.code != seven || !met_.held))) {
                say("address ", hex(seven), " acknowledged ", told_yes, ", ADDR ", met_.match, ", SCL held ", met_.held,
                    ", ADDCODE ", hex(met_.code));
                ok = false;
            }
        }
        return ok;
    }
    static void addresses() {
        auto& bench = Desk::bench;
        quiet();
        ClientHand::take();
        StI2cConfig c = standard();
        (void)raise_client(c, {.own = 0x35});
        bench.verdict("OA1 alone: 0x35 of 128 addresses, and ADDCODE says it",
                      answers_only([](uint8_t a) { return a == 0x35u; }));
        // OA2's masks: the compare of the bits above, and the reserved
        // addresses left alone under any mask (32.9.4).
        bool masks = true;
        for (uint8_t m = 0; m < 8u; ++m) {
            (void)P::addresses({.enable = false, .second = 0x56, .second_mask = static_cast<StI2cOa2Mask>(m),
                                .second_enable = true});
            const bool ok = answers_only([m](uint8_t a) {
                const bool reserved = (a & 0x78u) == 0u || (a & 0x78u) == 0x78u;
                return m == 0u ? a == 0x56u : static_cast<uint8_t>(a >> m) == static_cast<uint8_t>(0x56u >> m) && !reserved;
            });
            if (!ok) {
                say("  under the mask ", m);
                masks = false;
            }
        }
        bench.verdict("OA2 under its eight masks, reserved addresses never", masks);
        c.general_call = true;
        (void)P::disable();
        (void)P::configure(c);
        (void)P::addresses({.own = 0x35, .second = 0x11, .second_enable = true});
        P::enable();
        bench.verdict("both own addresses and the general call together",
                      answers_only([](uint8_t a) { return a == 0x35u || a == 0x11u || a == 0u; }));

        // Ten bits: 11110xx0, then the low byte; a read repeats the START and
        // the header alone (32.4.8).
        (void)raise_client(standard(), {.own = 0x2A5, .mode = StI2cAddressMode::ten_bit});
        const auto header = [](uint16_t a, bool read) {
            return static_cast<uint8_t>(0xF0u | ((a >> 7) & 6u) | (read ? 1u : 0u));
        };
        ClientHand::start();
        // The header is half an address: acknowledged, with no ADDR and no stretch.
        const bool h1 = ClientHand::send(header(0x2A5, false)) && !P::flag(StI2cFlag::addr);
        const bool h2 = meet(0xA5);
        const bool matched = met_.match && met_.held && !met_.reads;
        (void)ClientHand::send(0xC3);
        const bool in = P::flag(StI2cFlag::rxne) && P::data() == 0xC3u;
        ClientHand::start();
        const bool h3 = meet(header(0x2A5, true));
        const bool reads = met_.match && met_.held && met_.reads;
        P::data(0x9E);
        const uint8_t out = ClientHand::receive(false);
        ClientHand::stop();
        bench.verdict("ten bits: header, second byte, a byte in; the header again, a byte out",
                      h1 && h2 && matched && in && h3 && reads && out == 0x9Eu);
        (void)P::cycle();
        ClientHand::start();
        const bool other = ClientHand::send(header(0x0A5, false));
        ClientHand::stop();
        ClientHand::start();
        const bool near = ClientHand::send(header(0x2A5, false)) && ClientHand::send(0xA4);
        ClientHand::stop();
        ClientHand::start();
        const bool cold = ClientHand::send(header(0x2A5, true));
        ClientHand::stop();
        bench.verdict("another header, another second byte, a read header with no write before it: none answered",
                      !other && !near && !cold && !P::flag(StI2cFlag::addr));
        ClientHand::let_go();
        quiet();

        if constexpr (pair) {
            bool ok = open_ear({.own = 0x2A5, .mode = StI2cAddressMode::ten_bit}) && raise_host(standard());
            hush();
            const Run w = carry(0x2A5, false, 5, StI2cAddressMode::ten_bit);
            ok = ok && w.over && w.done == 5u && stops(1) && heard_all(5) && ear_.matches == 1u;
            hush();
            const Run r = carry(0x2A5, true, 5, StI2cAddressMode::ten_bit);
            ok = ok && r.over && r.done == 5u && stops(1) && ear_.reads == 1u;
            bench.verdict("the block as a controller of ten bits: five bytes out, five in", ok);
            // A read after a write in one tenure sends the header alone.
            hush();
            H::clear(StI2cClear::all);
            (void)H::transfer_now(0x2A5, false, 1, false, false, StI2cAddressMode::ten_bit);
            bool both = appears(StI2cFlag::txis);
            H::data(byte(End::host, 0));
            both = both && appears(StI2cFlag::transfer_complete);
            (void)H::transfer_now(0x2A5, true, 1, true, false, StI2cAddressMode::ten_bit, true);
            both = both && appears(StI2cFlag::stop) && H::data() == byte(End::client, 0) && stops(1) && heard_all(1);
            bench.verdict("HEAD10R: the read half repeats the header alone", both && ear_.matches == 2u && ear_.reads == 1u);
            H::clear(StI2cClear::all);
            // The second byte refused ends the transfer.
            (void)H::transfer_now(0x2A4, false, 1, true, false, StI2cAddressMode::ten_bit);
            const bool ended = appears(StI2cFlag::stop);
            bench.verdict("a second byte nobody acknowledges: NACKF, STOPF, START clear",
                          ended && H::flag(StI2cFlag::nack) && !H::starting() && !H::ten_bit_nack_stuck());
        } else {
            bench.skip("one instance: no controller of ten bits against a client");
        }
        // The header refused leaves START standing (ES0298 2.12.1), and the
        // PE cycle is the way out.
        quiet();
        (void)raise_host(standard());
        (void)H::transfer_now(0x2A5, false, 1, true, false, StI2cAddressMode::ten_bit);
        const bool ended = appears(StI2cFlag::stop);
        say("a header nobody acknowledges: START ", H::starting() ? "stands" : "is clear");
        const bool busy_word = !H::starting() || !H::transfer(nobody, false, 0, true);
        const bool named = H::ten_bit_nack_stuck() == H::starting();
        bench.verdict("a header refused: NACKF and STOPF; nothing is written over a START that stands; PE clears it",
                      ended && H::flag(StI2cFlag::nack) && busy_word && named && H::cycle() && !H::starting() &&
                          H::transfer(nobody, false, 0, true));
        quiet();
    }

    // =============================================================================
    // h - stretching
    // =============================================================================

    static void stretching() {
        auto& bench = Desk::bench;
        quiet();
        // The client's three stretches (32.4.8), seen by a hand that has let
        // SCL go: ADDR standing, its acknowledge not yet given, TXDR empty, RXDR
        // full with a byte behind it.
        ClientHand::take();
        (void)raise_client(standard(), {.own = here});
        const auto rises = [] { return wait([] { return ClientHand::clock_high(); }, us(200)); };
        ClientHand::start();
        const bool there = meet(to_read(here));
        const bool at_match = met_.held;
        const bool wants = wait([] { return P::flag(StI2cFlag::txis); }, us(200));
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
        (void)ClientHand::bit(true);
        ClientHand::stop();
        bench.verdict("a client holds SCL from the match until ADDRCF, acknowledges, and holds it again until TXDR is written",
                      there && at_match && wants && at_empty && goes && v == 0x6Bu);
        P::clear(StI2cClear::all);
        P::flush_tx();
        ClientHand::start();
        (void)meet(to_write(here));
        const bool first = ClientHand::send(0x31);
        eight(0x72);
        const bool at_full = low_for_long() && P::flag(StI2cFlag::rxne);
        const uint8_t one = P::data();
        const bool again = rises();
        pause(ClientHand::half);
        const bool acked = !ClientHand::data_high();
        ClientHand::scl(false);
        pause(ClientHand::half);
        ClientHand::stop();
        const uint8_t two = P::data();
        bench.verdict("RXDR full holds the ninth bit of the byte behind it, and both bytes arrive",
                      first && at_full && again && acked && one == 0x31u && two == 0x72u);
        P::clear(StI2cClear::all);

        // Byte control: SCL held between the eighth bit and the ninth of every
        // byte, the answer the program's (32.4.8).
        (void)P::disable();
        (void)P::byte_control(true);
        P::enable();
        ClientHand::start();
        (void)meet(to_write(here), [] { (void)P::reload(1, true, false); });
        bool controlled = true;
        for (const bool yes : {true, true, false}) {
            eight(0xB4);
            controlled = controlled && low_for_long() && P::flag(StI2cFlag::transfer_reload) && P::data() == 0xB4u;
            (void)Client::answer_byte(yes);
            controlled = controlled && rises();
            pause(ClientHand::half);
            controlled = controlled && ClientHand::data_high() == !yes;
            ClientHand::scl(false);
            pause(ClientHand::half);
        }
        ClientHand::stop();
        bench.verdict("byte control: TCR holds each byte's ninth bit, answer_byte() acknowledges or refuses", controlled);
        ClientHand::let_go();
        quiet();

        // The host waits as long as the wire is held.
        HostHand::take();
        (void)raise_host(standard());
        H::clear(StI2cClear::all);
        HostHand::scl(false);
        settle();
        HostHand::scl(true);
        settle();
        (void)H::disable();
        (void)H::timing(slowest);
        H::enable();
        (void)H::transfer_now(nobody, false, 0, true);
        const bool seen = HostHand::sees_start();
        HostHand::scl(false);
        const uint32_t t0 = Desk::cycles();
        pause(in_cycles(40'000));   // ten of the block's lows
        const bool waits = !H::flag(StI2cFlag::stop | StI2cFlag::nack);
        HostHand::scl(true);
        const bool ends = appears(StI2cFlag::stop) && H::flag(StI2cFlag::nack);
        bench.verdict("a host whose SCL another holds low waits, then goes on to its end",
                      seen && waits && ends && Desk::cycles() - t0 > in_cycles(40'000));
        HostHand::let_go();
        quiet();
        if constexpr (pair) {
            // And the host's own: TC, and an empty TXDR.
            bool ok = open_ear() && raise_host(standard());
            (void)H::transfer_now(here, false, 1, false);
            ok = ok && appears(StI2cFlag::txis);
            pause(us(200));
            const bool empty = !Scl<Desk::host_pins>::read() && ear_.heard == 0u;
            H::data(byte(End::host, 0));
            ok = ok && appears(StI2cFlag::transfer_complete);
            pause(us(200));
            const bool complete = !Scl<Desk::host_pins>::read() && H::flag(StI2cFlag::busy) && ear_.stops == 0u;
            H::stop();
            ok = ok && appears(StI2cFlag::stop) && stops(1) && heard_all(1);
            bench.verdict("a host holds SCL while TXDR is empty and while TC stands, and STOP lets it go",
                          ok && empty && complete);
            quiet();
            // A client late at every step costs time and nothing else.
            ok = open_ear() && open_host<Host>();
            ear_.late = us(150);
            ok = ok && does<Host>(request<Host>(here, 9, 9)).later(i2c_ok) && stops(1) && heard_all(9) && read_all(9);
            bench.verdict("a client late by 150 us at every event: every byte exact", ok);
        } else {
            bench.skip("one instance: no client to be late");
        }
        quiet();
    }

    // =============================================================================
    // i - no stretching
    // =============================================================================

    static void unstretched() {
        auto& bench = Desk::bench;
        quiet();
        ClientHand::take();
        bool up = Client::init(Desk::clock, {.own = here}, StI2cSpeed::standard_100k, Desk::setup, true);
        ClientHand::start();
        up = up && ClientHand::address(here, false);
        ClientHand::scl(true);
        pause(us(50));
        const bool runs = ClientHand::clock_high() && Client::addressed();   // ADDR stands, SCL goes
        ClientHand::scl(false);
        (void)P::cycle();   // that rise was the first bit of no byte
        ClientHand::stop();
        bench.verdict("NOSTRETCH: ADDR stands and SCL is free", up && runs);

        Client::clear(StI2cClear::all);
        ClientHand::start();
        (void)ClientHand::address(here, false);
        const bool one = ClientHand::send(0x15);
        const bool clean = !Client::overrun();
        const bool two = ClientHand::send(0x2A);
        const bool lost = Client::overrun() && Client::data_ready() && Client::take() == 0x15u && !Client::data_ready();
        ClientHand::stop();
        bench.verdict("a second byte over an unread one: OVR, a NACK, the first byte kept", one && clean && !two && lost);
        Client::clear(StI2cClear::all);

        // A read with TXDR empty.
        ClientHand::start();
        (void)ClientHand::address(here, true);
        const uint8_t none = ClientHand::receive(false);
        ClientHand::stop();
        bench.verdict("a read with TXDR empty: 0xFF and OVR", none == 0xFFu && Client::overrun());
        Client::clear_overrun();
        const bool cleared = !Client::overrun();
        Client::clear(StI2cClear::all);

        // A byte loaded before its tenure, by the event raise_txis() makes; the
        // one that stood in TXDR is flushed by it (32.9.7, TXE).
        Client::flush();
        Client::give(0x71);
        P::raise_txis();
        const bool wanted = Client::data_wanted() && P::flag(StI2cFlag::txe);
        Client::give(0x4D);
        const bool given = !Client::data_wanted() && !P::flag(StI2cFlag::txe);
        ClientHand::start();
        (void)ClientHand::address(here, true);
        const uint8_t loaded = ClientHand::receive(false);
        ClientHand::stop();
        bench.verdict("raise_txis() asks for the first byte of the next tenure, and it goes out with no overrun",
                      cleared && wanted && given && loaded == 0x4Du && !Client::overrun());
        // STOPF still standing at the first byte: OVR, and the byte goes.
        const bool stop_stands = Client::stop_seen();
        Client::flush();
        Client::give(0x5E);
        ClientHand::start();
        (void)ClientHand::address(here, true);
        const uint8_t late = ClientHand::receive(false);
        ClientHand::stop();
        bench.verdict("STOPF of the tenure before still standing: OVR, and the loaded byte goes out",
                      stop_stands && late == 0x5Eu && Client::overrun());
        ClientHand::let_go();
        quiet();
    }

    // =============================================================================
    // j - the client's events
    // =============================================================================

    static void log() { record(Client::service()); }
    static void log_errors() { record(Client::error_service()); }
    static void record(StI2cClientEvent e) {
        if (e == StI2cClientEvent::byte_received) {
            in_[(*taken_)++] = Client::take();
        } else if (e == StI2cClientEvent::byte_wanted) {
            Client::give(byte(End::client, given_));
            given_ = static_cast<uint8_t>(given_ + 1u);
        } else if (e == StI2cClientEvent::none) {
            return;
        }
        if (logged_ < story_.size()) {
            story_[logged_] = e;
        }
        logged_ = static_cast<uint8_t>(logged_ + 1u);
    }
    template <size_t n>
    static bool told(const std::array<StI2cClientEvent, n>& due) {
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
        logged_ = 0;
        given_ = 0;
        taken_count_ = 0;
        return ok;
    }
    static void client_events() {
        using E = StI2cClientEvent;
        auto& bench = Desk::bench;
        quiet();
        ClientHand::take();
        if constexpr (pair) {
            client_event_ = log;
            client_error_ = log_errors;
        } else {
            host_event_ = log;
            host_error_ = log_errors;
        }
        logged_ = 0;
        given_ = 0;
        taken_count_ = 0;
        const bool up = Client::init(Desk::clock, {.own = here}, StI2cSpeed::standard_100k, Desk::setup);
        Client::interrupt(ear_enables, true);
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
        bench.verdict("write two, repeated START, read two: ten events in the wire's order",
                      up && bytes && !ClientHand::stuck &&
                          told(std::array{E::addressed, E::byte_received, E::byte_received, E::addressed, E::byte_wanted,
                                          E::byte_wanted, E::byte_wanted, E::nacked, E::stop}));
        Client::flush();
        // Another client's frame between two of its own is not its business.
        const bool other = ClientHand::probe(nobody);
        const bool own = ClientHand::probe(here);
        bench.verdict("another's address gives it no event, its own alone a match and a STOP",
                      !other && own && told(std::array{E::addressed, E::stop}));
        // The end of a tenure is told before the match of the next, both found
        // standing at once.
        {
            typename C::Guard guard;
            ClientHand::start();
            Client::interrupt(ear_enables, false);
            (void)meet(to_write(here));
            ClientHand::stop();
            ClientHand::start();
            eight(to_write(here));
            Client::interrupt(ear_enables, true);
        }
        (void)ClientHand::bit(true);   // the vector has answered: the acknowledge
        ClientHand::stop();
        bench.verdict("a STOP and a match found together: the STOP is told first",
                      told(std::array{E::stop, E::addressed, E::stop}));
        // A STOP in the middle of a byte (32.4.17): a bus error, and an end.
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
        logged_ = 0;
        const bool again = ClientHand::probe(here);
        bench.verdict("a STOP after two bits of a byte is a bus error and an end, and the next match is clean",
                      broken && stopped && again && told(std::array{E::addressed, E::stop}));
        // The filter: a low of SCL shorter than DNF is not a clock.
        const uint32_t deep = in_cycles(15);
        Client::release();
        auto s = Desk::setup;
        s.filters = {false, 15};
        const bool filtered = Client::init(Desk::clock, {.own = here}, StI2cSpeed::standard_100k, s);
        Client::interrupt(ear_enables, true);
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
            bench.verdict("a low of SCL shorter than DNF kernel clocks is no clock: the byte is whole",
                          in_[0] == 0x96u && told(std::array{E::addressed, E::byte_received, E::stop}));
        } else {
            say("two stores ", widest, " cycles apart, against a filter of ", deep);
            bench.skip("this core cannot make a pulse shorter than the filter");
        }
        ClientHand::let_go();
        quiet();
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
        const auto goes = [&] { return ask().later(i2c_nack_addr); };
        bench.verdict("a free wire: the request goes", up && goes());

        HostHand::scl(false);
        settle();
        const bool clock_held = ask().refused(i2c_line_held) && !H::starting() && Host::idle();
        HostHand::scl(true);
        settle();
        bench.verdict("SCL held low: i2c_line_held at once, nothing started, and the next request goes",
                      clock_held && goes());

        // A START asked for while SCL is low may never be made (32.4.9): it
        // stands. Over a bus that reads free, the ADDRCF written ahead of a
        // request takes it (32.9.8), or, on a chip where it does not, nothing
        // is written over it. Or the block has seized the bus: BUSY, and both
        // lines held low by nobody else, which a request finds busy. recover()
        // takes it in every case. Made after all, it is a probe of ten bits,
        // 100 us.
        HostHand::scl(false);
        settle();
        (void)H::transfer_now(nobody, false, 0, true);
        HostHand::scl(true);
        pause(us(300));
        const bool stood = H::starting();
        const bool seized = stood && H::busy() && !HostHand::clock_high() && !HostHand::data_high();
        const Outcome over = ask();
        say("a START asked for under a low clock: ", stood ? "stands, " : "went out, ",
            seized ? "both lines held low, " : "", over.at_once ? "and is not written over" : "and the request goes");
        const bool freed = Host::recover() && !H::starting();
        settle();   // the lines rise
        bench.verdict("a START that stands: the request takes its place or is refused, and after recover() the next goes",
                      (over.later(i2c_nack_addr) || (seized ? over.refused(i2c_bus_busy) : stood && over.refused(i2c_bus_error))) &&
                          Host::idle() && freed && Host::lines_high() && goes());

        // SDA pulled low is a START to the block: BUSY, and the wire does not
        // rest high, so another's tenure.
        HostHand::sda(false);
        settle();
        const bool taken = H::busy() && ask().refused(i2c_bus_busy) && !H::starting();
        // recover() clears BUSY with PE and the line stays low.
        const bool cycled = Host::recover() && !H::busy();
        const bool held = ask().refused(i2c_line_held);
        bench.verdict("SDA held low: i2c_bus_busy while BUSY stands, i2c_line_held after recover()", taken && cycled && held);
        HostHand::sda(true);
        settle();
        bench.verdict("SDA let go: the request goes", goes());

        // Down and back with no STOP: BUSY stands over a wire at rest.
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
        bench.verdict("BUSY over a wire at rest: start() clears it once and the request goes",
                      stands && goes() && Host::unwedges() == before + 1u);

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
        bench.verdict("the pads are the block's again after it", goes());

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

        if constexpr (pair) {
            // A client left in a zero holds SDA: the pulses are the bits up to
            // its next one, or up to the ninth. 0x05 has ones inside: the STOP
            // comes there with a zero behind it, which no clock may bring out.
            // What the client is told of a START and a STOP out of place is
            // printed.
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
                (void)raise_client(standard(), {.own = here});
                ClientHand::start();
                (void)meet(to_read(here));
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
                refusals = static_cast<uint8_t>(refusals + (P::flag(StI2cFlag::nack) ? 1u : 0u));
                errors = static_cast<uint8_t>(errors + (P::flag(StI2cFlag::bus_error) ? 1u : 0u));
                stops = static_cast<uint8_t>(stops + (P::flag(StI2cFlag::stop) ? 1u : 0u));
                (void)Host::recover();
                if (!low || pulses != i2c_clocks_to_free(v, clocked) || !freed || !goes()) {
                    say("byte ", v, " abandoned in bit ", clocked, ": low ", low, ", pulses ", pulses, ", free ", freed);
                    ok = false;
                }
            }
            say("fourteen clients abandoned: ", refusals, " told a refusal, ", errors, " a bus error, ", stops, " a STOP");
            bench.verdict("a client abandoned in each zero of 0x00 and of 0x05 lets SDA go at its next one or the ninth", ok);
        } else {
            bench.skip("one instance: no client to leave in the middle of a byte");
        }
        quiet();
    }

    // =============================================================================
    // l - two controllers
    // =============================================================================

    static void rivals() {
        auto& bench = Desk::bench;
        quiet();
        // A foreign tenure in progress: START, SCL held.
        HostHand::take();
        (void)open_host<Host>();
        HostHand::start();
        settle();
        const bool busy = does<Host>(request<Host>(nobody, 1, 0)).refused(i2c_bus_busy);
        HostHand::stop();
        settle();
        bench.verdict("another's tenure on the wire: i2c_bus_busy, and after its STOP the request goes",
                      busy && does<Host>(request<Host>(nobody, 1, 0)).later(i2c_nack_addr));
        // A START set while the bus is another's waits for its STOP (32.9.2).
        HostHand::start();
        H::clear(StI2cClear::all);
        (void)H::transfer_now(nobody, false, 0, true);
        settle();
        const bool waits = H::starting() && !H::flag(StI2cFlag::stop);
        HostHand::stop();
        const bool then = appears(StI2cFlag::stop) && H::flag(StI2cFlag::nack);
        bench.verdict("a START set in another's tenure goes out after its STOP", waits && then);
        HostHand::let_go();
        quiet();
        if constexpr (!pair) {
            bench.skip("one instance: no second controller");
        } else {
            // Both blocks told to START one store after the other. A block sees
            // another's START through its digital filter, so two stores closer
            // than fifteen kernel clocks both reach the wire, and the address
            // decides; further apart, the second waits for the first one's STOP.
            // Each counts tBUF from its own PE first: both are let come to its
            // end, or the two STARTs leave as far apart as the two enables were.
            StI2cConfig c = standard();
            c.filters.digital = 15;
            bool ok = raise_host(c) && raise_client(c, {.enable = false});
            bus_free_time(c.timing);
            uint8_t met = 0;
            for (uint8_t i = 0; i < 8u && ok; ++i) {
                const bool host_wins = (i & 1u) != 0u;
                H::clear(StI2cClear::all);
                P::clear(StI2cClear::all);
                ok = H::transfer(host_wins ? 0x12 : 0x52, false, 0, true) && P::transfer(host_wins ? 0x52 : 0x12, false, 0, true);
                uint32_t apart = 0;
                {
                    typename C::Guard guard;
                    const uint32_t t0 = Desk::cycles();
                    H::start();
                    P::start();
                    apart = Desk::cycles() - t0;
                }
                constexpr uint32_t ends = StI2cFlag::stop | StI2cFlag::nack | StI2cFlag::arb_lost;
                constexpr uint32_t done = StI2cFlag::stop | StI2cFlag::nack;
                ok = ok && wait([] { return H::flag(StI2cFlag::stop | StI2cFlag::arb_lost) &&
                                            P::flag(StI2cFlag::stop | StI2cFlag::arb_lost); }, for_ever) &&
                     wait([] { return !H::busy() && !P::busy(); }, for_ever);
                const uint32_t mine = H::flags() & ends;
                const uint32_t its = P::flags() & ends;
                const bool fought = mine == (host_wins ? done : StI2cFlag::arb_lost) &&
                                    its == (host_wins ? StI2cFlag::arb_lost : done);
                met = static_cast<uint8_t>(met + (fought ? 1u : 0u));
                ok = ok && !H::starting() && !P::starting() &&
                     (fought || (apart >= in_cycles(15) && mine == done && its == done));
                if (!ok) {
                    say("round ", i, ", ", apart, " cycles apart: ISR ", hex(H::flags()), " and ", hex(P::flags()));
                }
            }
            say(met, " of 8 pairs of STARTs met on the wire");
            bench.verdict("two STARTs at once: the lower address goes to its end, the other block loses and lets go", ok);
        }
        quiet();
    }

    // =============================================================================
    // m - SMBus
    // =============================================================================

    static bool judged_time(const char* name, uint32_t took, uint32_t ticks, uint32_t look) {
        // From the instant the hand pulls to the look that finds the flag: the
        // time of the count, the edge's way in (three clocks and the filter,
        // 1 us) and two looks.
        const uint32_t due = in_cycles(ticks);
        const uint32_t drift = C::kernel_moves(Desk::setup.kernel) ? 0u : due / 50u;
        return Desk::bench.within(name, took, due - drift - (look < due / 2u ? look : due / 2u), due + drift + 3u * look + in_cycles(4) + us(2),
                                  "cycles");
    }
    static void smbus() {
        auto& bench = Desk::bench;
        quiet();
        if constexpr (!P::has_smbus) {
            bench.skip("the client's instance is without SMBus");
            return;
        } else {
            (void)raise_host(standard());
            const uint32_t look = turn();
            quiet();
            // tTIMEOUT: SCL low for (TIMEOUTA + 1) x 2048 kernel clocks.
            ClientHand::take();
            (void)raise_client(standard(), {.own = here});
            (void)P::timeouts(9, false, true, 0, false);
            uint32_t t0 = Desk::cycles();
            ClientHand::scl(false);
            bool came = wait([] { return P::flag(StI2cFlag::timeout); }, for_ever);
            uint32_t took = Desk::cycles() - t0;
            (void)judged_time("SCL held low: TIMEOUT after 10 x 2048 kernel clocks", took, 20'480, look);
            ClientHand::scl(true);
            settle();
            P::clear(StI2cClear::all);
            const bool swept = !P::flag(StI2cFlag::timeout);
            // tIDLE: both lines high for (TIMEOUTA + 1) x 4.
            ClientHand::scl(false);
            settle();
            (void)P::timeouts(0xFFF, true, true, 0, false);
            t0 = Desk::cycles();
            ClientHand::scl(true);
            const bool idle_came = wait([] { return P::flag(StI2cFlag::timeout); }, for_ever);
            took = Desk::cycles() - t0;
            (void)judged_time("both lines high: TIMEOUT after 4096 x 4", took, 16'384, look);
            bench.verdict("both flags came, and TIMOUTCF clears it", came && idle_came && swept);
            // tLOW:SEXT: what the client itself has stretched.
            (void)P::timeouts(0, false, false, 9, true);
            (void)P::cycle();
            ClientHand::start();
            eight(to_write(here));
            const bool there = P::flag(StI2cFlag::addr);
            ClientHand::sda(true);
            ClientHand::scl(true);
            came = wait([] { return P::flag(StI2cFlag::timeout); }, for_ever);
            const bool freed = wait([] { return ClientHand::clock_high(); }, us(200));
            say("let go by the time-out with the match unanswered, it ", ClientHand::data_high() ? "does not acknowledge" : "acknowledges");
            bench.verdict("a client's own stretch past TIMEOUTB: TIMEOUT, and it lets SCL go", there && came && freed);
            (void)P::timeouts(0, false, false, 0, false);
            ClientHand::scl(false);
            ClientHand::stop();
            // The PE cycle, told by the refusal it takes away (32.4.6); and a
            // frame that ended by its STOP needs none, which would take STOPF.
            P::clear(StI2cClear::all);
            P::nack_next(true);
            const bool cycled = Client::smbus_timeout_release() && (P::cr2() & Cr2::nack) == 0u && P::enabled();
            ClientHand::start();
            const bool again = meet(to_write(here));
            ClientHand::stop();
            bench.verdict("smbus_timeout_release(): a PE cycle where no STOP came, nothing where one did",
                          cycled && again && !Client::smbus_timeout_release() && Client::stop_seen());
            P::clear(StI2cClear::all);

            // The addresses its enables answer (32.4.12).
            (void)P::disable();
            StI2cConfig c = standard();
            c.smbus_device = true;
            (void)P::configure(c);
            (void)P::addresses({.enable = false});
            P::enable();
            bool only = answers_only([](uint8_t a) { return a == st_i2c_smbus_device_default; });
            c = standard();
            c.smbus_host = true;
            (void)P::disable();
            (void)P::configure(c);
            P::enable();
            only = only && answers_only([](uint8_t a) { return a == st_i2c_smbus_host_address; });
            c = standard();
            c.smbus_alert = true;
            (void)P::disable();
            (void)P::configure(c);
            P::enable();
            only = only && answers_only([](uint8_t a) { return a == st_i2c_smbus_alert_response; });
            bench.verdict("SMBDEN answers 0x61, SMBHEN 0x08, ALERTEN 0x0C, each alone", only);
            ClientHand::let_go();
            quiet();
            if constexpr (pair && H::has_smbus) {
                // tLOW:MEXT: a controller's own stretch, and its automatic STOP.
                bool ok = open_ear() && raise_host(standard()) && H::timeouts(0, false, false, 9, true);
                (void)H::transfer_now(here, false, 1, false);
                ok = ok && appears(StI2cFlag::txis);
                H::data(1);
                ok = ok && appears(StI2cFlag::timeout) && appears(StI2cFlag::stop) && stops(1);
                bench.verdict("a controller's own stretch past TIMEOUTB: TIMEOUT and a STOP by itself", ok);
                quiet();
                if constexpr (Desk::host_pins.has_alert() && Desk::client_pins.has_alert()) {
                    StI2cConfig host = standard();
                    host.smbus_host = host.smbus_alert = true;
                    (void)raise_host(host);
                    Host::claim_smba_pad(true);
                    settle();
                    H::clear(StI2cClear::all);
                    const bool calm = !H::flag(StI2cFlag::alert);
                    using Smba = typename C::template Pad<Desk::client_pins.smba>;
                    Smba::output(true, {.pull = pull, .open_drain = true});
                    Smba::clear();
                    const bool rung = wait([] { return H::flag(StI2cFlag::alert); }, us(200));
                    Smba::release();
                    Host::claim_smba_pad(false);
                    H::clear(StI2cClear::all);
                    bench.verdict("SMBA pulled low raises ALERT at the host", calm && rung && !H::flag(StI2cFlag::alert));
                } else {
                    bench.skip("no wire for the alert on this desk");
                }
            } else {
                bench.skip("one instance with SMBus: no controller's time-out");
            }
        }
        quiet();
    }

    // =============================================================================
    // n - the checksum
    // =============================================================================

    static constexpr uint8_t crc(uint8_t sum, uint8_t v) {
        sum = static_cast<uint8_t>(sum ^ v);
        for (uint8_t i = 0; i < 8u; ++i) {
            sum = static_cast<uint8_t>((sum << 1) ^ ((sum & 0x80u) != 0u ? 7u : 0u));
        }
        return sum;
    }
    static_assert(crc(crc(0, 0x31), 0x32) == [] {   // x8 + x2 + x + 1 over "12"
        uint16_t w = 0x3132;
        uint32_t v = static_cast<uint32_t>(w) << 8;
        for (int i = 23; i >= 8; --i) {
            v ^= (v >> i & 1u) != 0u ? 0x107UL << (i - 8) : 0u;
        }
        return static_cast<uint8_t>(v);
    }());

    struct Checked {
        std::array<uint8_t, 4> got{};
        uint8_t n = 0;
        uint32_t host_flags = 0;
        uint32_t client_flags = 0;
        uint8_t host_pec = 0;
        uint8_t client_pec = 0;
        bool over = false;
    };
    /// Three data bytes and a checksum, both ends served by this loop. The
    /// sender's own fourth byte in place of the checksum when `forged`.
    static Checked checked(bool read, bool forged) {
        Checked r;
        uint8_t sent = 0;
        (void)H::transfer(here, read, 4, false);
        // AUTOEND off: TC holds the checksum of the tenure to be read.
        if (read || !forged) {
            (void)H::pec_byte(true);
        }
        H::start();
        r.over = wait([&] {
            if (P::flag(StI2cFlag::addr)) {
                (void)P::reload(4, false, false);
                if (!read || !forged) {
                    (void)P::pec_byte(true);
                }
                P::clear(StI2cClear::addr);
            }
            const auto feed = [&]<typename S>() {
                if (S::flag(StI2cFlag::txis)) {
                    S::data(sent < 3u ? byte(End::host, sent) : uint8_t{0xA9});
                    ++sent;
                }
            };
            const auto take = [&]<typename S>() {
                if (S::flag(StI2cFlag::rxne)) {
                    const uint8_t v = S::data();
                    if (r.n < 4u) {
                        r.got[r.n] = v;
                    }
                    ++r.n;
                }
            };
            if (read) {
                feed.template operator()<P>();
                take.template operator()<H>();
            } else {
                feed.template operator()<H>();
                take.template operator()<P>();
            }
            if (H::flag(StI2cFlag::transfer_complete)) {
                r.host_pec = H::pec();
                r.client_pec = P::pec();
                H::stop();
            }
            return H::flag(StI2cFlag::stop);
        }, for_ever);
        settle();
        r.host_flags = H::flags();
        r.client_flags = P::flags();
        if (P::flag(StI2cFlag::rxne)) {
            r.got[3] = P::data();
            ++r.n;
        }
        H::clear(StI2cClear::all);
        P::clear(StI2cClear::all);
        P::flush_tx();
        H::flush_tx();
        return r;
    }
    static void checksum() {
        auto& bench = Desk::bench;
        quiet();
        if constexpr (!pair) {
            bench.skip("one instance: no second end to check a checksum");
        } else if constexpr (!H::has_smbus || !P::has_smbus) {
            bench.skip("an instance without SMBus");
        } else {
            StI2cConfig c = standard();
            c.pec = true;
            bool up = raise_host(c);
            c.byte_control = true;
            up = up && raise_client(c, {.own = here});
            const auto sum = [](bool read) {
                uint8_t s = crc(0, static_cast<uint8_t>((here << 1) | (read ? 1u : 0u)));
                for (uint8_t i = 0; i < 3u; ++i) {
                    s = crc(s, byte(End::host, i));
                }
                return s;
            };
            for (const bool read : {false, true}) {
                const char* const way = read ? "read" : "written";
                Checked r = checked(read, false);
                const bool data = r.n == 4u && r.got[0] == byte(End::host, 0) && r.got[1] == byte(End::host, 1) &&
                                  r.got[2] == byte(End::host, 2) && r.got[3] == sum(read);
                if (!data || r.host_flags != 0u) {
                    say(r.n, " bytes, the last ", hex(r.got[3]), " for ", hex(sum(read)), ", ISR ", hex(r.host_flags), " and ",
                        hex(r.client_flags));
                }
                bench.verdict(way, ": the address and three bytes under x8 + x2 + x + 1, the checksum the fourth byte",
                              up && r.over && data && ((r.host_flags | r.client_flags) & StI2cFlag::errors) == 0u);
                // Run on over the checksum's own byte it would be zero.
                bench.verdict(way, ": PECR keeps the checksum at both ends, its own byte not taken in",
                              r.host_pec == sum(read) && r.client_pec == sum(read));
                r = checked(read, true);
                const uint32_t judge = read ? r.host_flags : r.client_flags;
                const uint32_t teller = read ? r.client_flags : r.host_flags;
                bench.verdict(way, ": a wrong one raises PECERR at its receiver, and a NACK",
                              r.over && (judge & StI2cFlag::errors) == StI2cFlag::pec_error && (teller & StI2cFlag::nack) != 0u);
            }
        }
        quiet();
    }

    // =============================================================================
    // o - lives
    // =============================================================================

    static bool same(const StI2cTiming& a, const StI2cTiming& b) { return st_i2c_timingr(a) == st_i2c_timingr(b); }
    static void lives() {
        auto& bench = Desk::bench;
        quiet();
        const uint32_t hz = kernel_hz();
        const auto solved = [](uint32_t at, StI2cSpeed s) {
            return st_i2c_timing_for(C::analog_filter, at, s, Desk::setup.filters, edges(s));
        };
        bool up = open_host<Host>();
        bool table = Host::kernel_hz() == hz;
        for (uint8_t i = 0; i < 3u; ++i) {
            const auto s = static_cast<StI2cSpeed>(i);
            const auto t = solved(hz, s);
            table = table && Host::speed_ok(s) == t.has_value() && (!t || same(*t, Host::timing_of(s)));
            table = table && (!t || Host::scl_hz(s) <= st_i2c_speed_hz(s));
        }
        bench.verdict("init(): the three speeds solved for the kernel clock, 100 kHz in TIMINGR",
                      up && table && same(H::timing(), Host::timing_of(StI2cSpeed::standard_100k)) &&
                          H::interrupts() == Cr1::errie);
        auto bad = Desk::setup;
        bad.filters.digital = 16;
        bench.verdict("init() refuses a filter past fifteen", !Host::init(Desk::clock, bad));
        // The next speed's timing is written once, and stays.
        up = open_host<Host>();
        if (Host::speed_ok(StI2cSpeed::fast_400k)) {
            (void)does<Host>(request<Host>(nobody, 0, 0, I2cEngine::interrupt, StI2cSpeed::fast_400k));
            const bool fast = same(H::timing(), Host::timing_of(StI2cSpeed::fast_400k));
            (void)does<Host>(request<Host>(nobody, 0, 0));
            bench.verdict("each request runs at its own speed's timing",
                          fast && same(H::timing(), Host::timing_of(StI2cSpeed::standard_100k)));
        }
        // The clock's verbs, with the clock standing still: what they write.
        HostHand::take();
        const bool ready = Host::prepare(hz) == ClockReady::ready;
        ended_ = false;
        (void)Host::start(request<Host>(nobody, 1, 0));
        HostHand::scl(false);
        const bool busy = Host::prepare(hz) == ClockReady::busy;
        if constexpr (StI2cOwnFmPlus<Regs>) {
            Host::fast_plus_drive(true);
            bench.verdict("fast_plus_drive() leaves a tenure in flight alone", !Host::fast_plus_drive() && !Host::idle());
        }
        const bool cut = Host::fail_over(Desk::Clock::hz) && Host::idle() && Host::clock_lost() && !Host::clock_lost() &&
                         !ended_ && !H::busy() && H::interrupts() == Cr1::errie;
        HostHand::scl(true);
        settle();
        const bool untouched = Host::fail_over(Desk::Clock::hz) && !Host::clock_lost();
        bench.verdict("prepare(): ready at rest and busy in a tenure; fail_over() cuts it, told once", ready && busy && cut && untouched);
        const uint32_t half = Desk::Clock::hz / 2u;
        Host::commit(half);
        if constexpr (C::kernel_moves(Desk::setup.kernel)) {
            const uint32_t at = C::kernel_hz_at(Desk::setup.kernel, half);
            const auto t = solved(at, StI2cSpeed::standard_100k);
            bench.verdict("commit(): every speed solved for the new rate, the one in force written",
                          Host::kernel_hz() == at && t && same(H::timing(), *t) && H::enabled());
        } else {
            bench.verdict("commit() leaves a kernel clock of its own alone",
                          Host::kernel_hz() == hz && same(H::timing(), *solved(hz, StI2cSpeed::standard_100k)));
        }
        Host::commit(Desk::Clock::hz);
        const bool back = does<Host>(request<Host>(nobody, 1, 0)).later(i2c_nack_addr);
        bench.verdict("and back: the next request goes", back);
        if constexpr (Host::fast_plus_drive_offered) {
            Host::fast_plus_drive(true);
            const bool strong = Host::fast_plus_drive();
            Host::fast_plus_drive(false);
            bench.verdict("fast_plus_drive() up and down", strong && !Host::fast_plus_drive());
            Host::fast_plus_drive(true);
        }
        Host::release();
        bench.verdict("release(): the gate closed, the wires free", !H::bus_clock() && HostHand::free());
        bench.verdict("a released host is ready for any clock and follows none",
                      Host::prepare(half) == ClockReady::ready && Host::fail_over(half) && !H::bus_clock());
        (void)open_host<Host>();
        if constexpr (Host::fast_plus_drive_offered) {
            bench.verdict("release() lowered the drive, and a second init() finds a clean block",
                          !Host::fast_plus_drive() && does<Host>(request<Host>(nobody, 2, 0)).later(i2c_nack_addr));
        } else {
            bench.verdict("a second init() finds a clean block", does<Host>(request<Host>(nobody, 2, 0)).later(i2c_nack_addr));
        }
        // Over a block that runs, with a register no init() writes filled in.
        (void)H::addresses({.own = here});
        const bool twice = open_host<Host>();
        bench.verdict("init() over a live block starts clean", twice && H::own_address() != here);
        Host::release();
        // Edges of 60 us are longer than the setup delay's field at any kernel
        // clock above 4.3 MHz: 16 x 16 periods.
        auto slow = Desk::setup;
        slow.bus = StI2cBusTiming{60'000, 300, 250, 0};
        bench.verdict("init() is false where 100 kHz cannot be made, the block left disabled",
                      !Host::init(Desk::clock, slow) && !H::enabled());
        Host::release();
        HostHand::let_go();
        quiet();

        // The client's half of the same.
        ClientHand::take();
        const bool client = Client::init(Desk::clock, {.own = here}, StI2cSpeed::standard_100k, Desk::setup) &&
                            Client::kernel_hz() == hz && same(P::timing(), *solved(hz, StI2cSpeed::standard_100k)) &&
                            P::interrupts() == 0u && !P::no_stretch() && !Client::wake_from_stop();
        bench.verdict("a client's init(): its row solved, nothing armed", client && Client::prepare(half) == ClockReady::ready);
        ClientHand::start();
        ClockReady held = ClockReady::cannot;
        (void)meet(to_write(here), [&held] { held = Client::prepare(half); });
        bench.verdict("prepare() is busy while an event stands",
                      held == (C::kernel_moves(Desk::setup.kernel) ? ClockReady::busy : ClockReady::ready));
        ClientHand::stop();
        P::clear(StI2cClear::all);
        P::nack_next(true);
        Client::commit(half);
        if constexpr (C::kernel_moves(Desk::setup.kernel)) {
            const uint32_t at = C::kernel_hz_at(Desk::setup.kernel, half);
            bench.verdict("commit(): its delays solved again, the own address and a refusal ordered kept",
                          Client::kernel_hz() == at && same(P::timing(), *solved(at, StI2cSpeed::standard_100k)) &&
                              (P::cr2() & Cr2::nack) != 0u && P::own_address() == here && P::enabled());
        }
        bench.verdict("fail_over() answers whether the row stands at the rate",
                      Client::fail_over(Desk::Clock::hz) &&
                          Client::fail_over(1'000'000u) != C::kernel_moves(Desk::setup.kernel) &&
                          Client::fail_over(Desk::Clock::hz));
        ClientHand::start();
        const bool answers = meet(to_write(here));
        ClientHand::stop();
        bench.verdict("it answers its address after them", answers);
        Client::release();
        settle();   // the client's pull-ups went with it
        bench.verdict("release(): the gate closed, the wires free, nobody at the address",
                      !P::bus_clock() && ClientHand::free() && !ClientHand::probe(here));
        const bool bad_own = !Client::init(Desk::clock, {.own = 0x80}, StI2cSpeed::standard_100k, Desk::setup);
        const bool bad_filter = !Client::init(Desk::clock, {.own = here}, StI2cSpeed::standard_100k, bad);
        bench.verdict("a client's init() refuses an address of eight bits and a filter past fifteen", bad_own && bad_filter);
        // Without stretching a byte is loaded before its tenure, and the PE
        // cycle of a commit() would lose it.
        const bool loads = Client::init(Desk::clock, {.own = here}, StI2cSpeed::standard_100k, Desk::setup, true);
        Client::flush();
        Client::give(0x66);
        const ClockReady waiting = Client::prepare(half);
        Client::flush();
        bench.verdict("NOSTRETCH: prepare() is busy while a byte waits in TXDR, and ready once it is flushed",
                      loads && waiting == (C::kernel_moves(Desk::setup.kernel) ? ClockReady::busy : ClockReady::ready) &&
                          Client::prepare(half) == ClockReady::ready);
        ClientHand::let_go();
        quiet();
    }

    // =============================================================================
    // p - version 3's automatic clears
    // =============================================================================

    static void auto_clears() {
        if constexpr (H::has_auto_clear) {
            auto& bench = Desk::bench;
            quiet();
            ClientHand::take();
            (void)Client::init(Desk::clock, {.own = here}, StI2cSpeed::standard_100k, Desk::setup);
            Client::auto_clear(true, false);
            ClientHand::start();
            const bool there = ClientHand::address(here, false);
            ClientHand::scl(true);
            const bool free = wait([] { return ClientHand::clock_high(); }, us(200)) && !Client::addressed();
            ClientHand::scl(false);
            (void)P::cycle();
            ClientHand::stop();
            Client::clear(StI2cClear::all);
            ClientHand::start();
            (void)ClientHand::address(here, false);
            const bool in = ClientHand::send(0x3C) && Client::data_ready() && Client::take() == 0x3Cu;
            ClientHand::stop();
            const bool stop = Client::stop_seen();
            bench.verdict("ADDRACLR: no ADDR, no stretch at the match, the byte arrives and STOPF is told",
                          there && free && in && stop);
            Client::clear(StI2cClear::all);
            Client::auto_clear(false, true);
            ClientHand::start();
            const bool acked = meet(to_write(here));
            ClientHand::stop();
            bench.verdict("STOPFACLR: ADDR is told and STOPF is not", met_.match && acked && !Client::stop_seen());
            // What it is for: the first byte of a NOSTRETCH client with the
            // tenure before unread.
            Client::release();
            (void)Client::init(Desk::clock, {.own = here}, StI2cSpeed::standard_100k, Desk::setup, true);
            Client::auto_clear(false, true);
            (void)ClientHand::probe(here);
            Client::clear(StI2cClear::addr);
            Client::give(0x5E);
            ClientHand::start();
            (void)ClientHand::address(here, true);
            const uint8_t v = ClientHand::receive(false);
            ClientHand::stop();
            bench.verdict("STOPFACLR with NOSTRETCH: the loaded byte goes out and OVR stays down",
                          v == 0x5Eu && !Client::overrun());
            ClientHand::let_go();
            quiet();
        }
    }

    // =============================================================================
    // q - a channel that fails
    // =============================================================================
    // A transfer error of the DMA in the middle of a tenure: the host ends it on
    // the wire and tells i2c_dma_fault once, at its STOP, and the next request
    // needs nothing of the program. The address the engines cannot reach is the
    // desk's.

    /// The next request of a host whose channel failed, with no recover().
    static void after_fault() {
        hush();
        const Outcome o = does<DmaHost>(request<DmaHost>(here, 4, 4, I2cEngine::dma));
        const bool ok = o.later(i2c_ok) && stops(1) && heard_all(4) && read_all(4);
        if (!ok) {
            differs("the request after it", o);
        }
        Desk::bench.verdict("the next request is exact, with no recover()", ok);
    }
    /// The hand as the target of one tenure at the slowest clock: what it saw.
    struct Served {
        std::optional<uint8_t> address{};
        std::optional<uint8_t> heard{};
        uint8_t given = 0;       ///< bytes, the last of them refused
        bool closed = false;     ///< a STOP: both lines let go
    };
    static Served serve_by_hand(bool reads, uint8_t written) {
        Served s;
        if (!HostHand::sees_start()) {
            return s;
        }
        s.address = HostHand::hear(true);
        if (reads) {
            for (bool more = s.address.has_value(); more && s.given < 8u;) {
                more = HostHand::serve(byte(End::client, s.given)).value_or(false);
                ++s.given;
            }
        } else {
            for (uint8_t i = 0; i < written; ++i) {
                s.heard = HostHand::hear(true);
            }
        }
        s.closed = wait([] { return HostHand::free(); }, for_ever);
        return s;
    }
    static void channel_faults() {
        auto& bench = Desk::bench;
        quiet();
        if constexpr (!engines) {
            bench.skip("no DMA engine on this desk");
        } else if constexpr (!requires { Desk::nowhere(true); }) {
            bench.skip("this desk names no address its engines cannot reach");
        } else {
            bool up = !pair || open_ear();
            up = open_host<DmaHost>() && up;
            if (!up) {
                bench.verdict("both ends come up", false);
                quiet();
                return;
            }
            if constexpr (!pair) {
                (void)H::disable();
                (void)H::timing(slowest);
                H::enable();
                HostHand::take();
            }
            for (const bool source : {true, false}) {
                const uint8_t* const p = Desk::nowhere(source);
                if (p == nullptr) {
                    bench.skip("a source: what the core reads for the first byte, this chip's engines read too");
                    continue;
                }
                auto r = request<DmaHost>(here, source ? 4 : 0, source ? 0 : 4, I2cEngine::dma);
                if (source) {
                    r.tx = lend<Lease::reply>(p);
                } else {
                    r.rx = lend<Lease::reply>(const_cast<uint8_t*>(p));
                }
                const uint8_t first = source ? *const_cast<const volatile uint8_t*>(p) : uint8_t{0};
                hush();
                bool ok = false;
                Outcome o;
                if constexpr (pair) {
                    o = does<DmaHost>(r);
                    ok = stops(1);
                    settle();   // a second match or STOP would have come by now
                    ok = ok && ear_.matches == 1u && ear_.stops == 1u && ear_.errors == 0u &&
                         (!source || (ear_.heard == 1u && ear_.in[0] == first));
                    say("matches ", ear_.matches, ", stops ", ear_.stops, ", bytes heard ", ear_.heard, ", status ", o.status);
                } else {
                    ended_ = false;
                    o.at_once = DmaHost::start(r);
                    const Served s = serve_by_hand(!source, 1);
                    o.told = wait([] { return ended_; }, for_ever);
                    o.status = DmaHost::status();
                    ok = s.address == static_cast<uint8_t>((here << 1) | (source ? 0u : 1u)) && s.closed &&
                         (source ? s.heard == first : s.given == 2u);
                    say("bytes given ", s.given, ", both lines let go ", s.closed, ", status ", o.status);
                }
                bench.verdict(source ? "a write whose second byte the channel cannot read"
                                     : "a read whose bytes the channel cannot store",
                              ": i2c_dma_fault, one STOP, both lines high",
                              ok && o.later(st_i2c_dma_fault) && DmaHost::idle() && DmaHost::lines_high() && !H::busy());
                if constexpr (pair) {
                    after_fault();
                } else {
                    ended_ = false;
                    const bool begun = !DmaHost::start(request<DmaHost>(here, 0, 3, I2cEngine::dma));
                    const Served s = serve_by_hand(true, 0);
                    bench.verdict("the next request is exact, with no recover()",
                                  begun && s.given == 3u && s.closed && wait([] { return ended_; }, for_ever) &&
                                      DmaHost::status() == i2c_ok && read_all(3));
                }
            }
            DmaHost::release();
        }
        quiet();
    }

    // =============================================================================
    // r - the engines beside other channels
    // =============================================================================
    // Copies from memory to memory ranked above the host's channels. A write is
    // held by SCL until its byte comes; nothing holds SCL for a read's last byte,
    // so the STOP can find it still in RXDR: the host reads it by hand and counts
    // a late read. Whether one was late is the bus matrix's affair and is
    // printed; the bytes and the ends are judged.

    static void beside_others() {
        auto& bench = Desk::bench;
        quiet();
        if constexpr (!engines) {
            bench.skip("no DMA engine on this desk");
        } else if constexpr (!pair) {
            bench.skip("one instance: no client to answer");
        } else if constexpr (!requires { Desk::others(true); }) {
            bench.skip("this desk has no other copies to run");
        } else {
            const auto fast = st_i2c_timing_for(C::analog_filter, kernel_hz(), Desk::fastest, {}, edges(Desk::fastest));
            const auto speed = fast ? Desk::fastest : StI2cSpeed::standard_100k;
            if (!open_ear({.own = here}, speed) || !open_host<DmaHost>()) {
                bench.verdict("both ends come up", false);
                quiet();
                return;
            }
            bool exact = true;
            bool once = true;
            Desk::others(true);
            for (uint8_t round = 0; round < 10u; ++round) {
                for (const uint8_t n : {uint8_t{1}, uint8_t{2}, uint8_t{8}}) {
                    hush();
                    const Outcome o = does<DmaHost>(request<DmaHost>(here, 0, n, I2cEngine::dma, speed));
                    ended_ = false;
                    const bool closed = stops(1);
                    settle();
                    once = once && closed && ear_.matches == 1u && ear_.stops == 1u && !ended_;
                    if (!o.later(i2c_ok) || !read_all(n)) {
                        say("round ", round, ", a read of ", n);
                        differs("  the host", o);
                        exact = false;
                    }
                }
            }
            const uint16_t late = DmaHost::late_reads();
            Desk::others(false);
            bench.verdict("reads of 1, 2 and 8 beside other copies, ten of each: every byte exact, i2c_ok", exact);
            bench.verdict("one end and one STOP a request", once);
            bench.verdict("the copies are exact themselves", Desk::others_right());
            say("last bytes read by hand: ", late, late == 0u ? ", so no read here was late" : "");
            DmaHost::release();
        }
        quiet();
    }

    // =============================================================================
    // s - the harness's partner
    // =============================================================================

    /// What the partner's ear must have heard of a tenure, in its report's
    /// words.
    static void expect_byte(partner::Answer& a, uint8_t v, bool acked) { a.put(",").put(v, 16, 2).put(acked ? "+" : "-"); }
    static bool heard_by_partner(const partner::Answer& want) {
        const bool ok = PartnerLink<Desk>::ask("report role=i2c-ear") && PartnerLink<Desk>::text("story") == want.text();
        if (!ok) {
            say("the ear: ", PartnerLink<Desk>::answer(), " for ", want.text());
        }
        return ok;
    }
    static void partnered() {
        using Link = PartnerLink<Desk>;
        auto& bench = Desk::bench;
        quiet();
        if (!Link::there(bench)) {
            return;
        }
        static constexpr uint8_t seed = 9;
        constexpr uint8_t write_here = here << 1;
        const bool up = open_host<Host>();
        const auto target = [](uint32_t take) {
            return Link::ask("i2c-ear") && Link::ask("i2c-target address=", here, " take=", take, " pattern=", seed, " n=4");
        };
        if (!up || !target(3)) {
            say(Link::answer());
            bench.verdict("the host comes up and the partner arms its target", false);
            (void)Link::ask("release");
            quiet();
            return;
        }
        partner::Answer want{};

        const Outcome five = does<Host>(request<Host>(here, 5, 0));
        bench.verdict("five bytes to a target that takes three: i2c_nack_data", five.later(i2c_nack_data));
        want.put("S");
        expect_byte(want, write_here, true);
        for (uint8_t i = 0; i < 4u; ++i) {
            expect_byte(want, byte(End::host, i), i < 3u);
        }
        want.put(",P");
        settle();
        bench.verdict("on the wires four bytes, the last refused, and a STOP", heard_by_partner(want));

        bool armed = target(100);
        const Outcome both = does<Host>(request<Host>(here, 2, 4));
        bool exact = both.later(i2c_ok);
        for (uint8_t i = 0; i < 4u; ++i) {
            exact = exact && in_[i] == partner::pattern(seed, i, 8);
        }
        bench.verdict("two bytes written and four read after a repeated START: every byte exact", armed && exact);
        want.clear();
        want.put("S");
        expect_byte(want, write_here, true);
        expect_byte(want, byte(End::host, 0), true);
        expect_byte(want, byte(End::host, 1), true);
        want.put(",S");
        expect_byte(want, write_here | 1u, true);
        for (uint8_t i = 0; i < 4u; ++i) {
            expect_byte(want, static_cast<uint8_t>(partner::pattern(seed, i, 8)), i < 3u);
        }
        want.put(",P");
        settle();
        bench.verdict("the wires say the same", heard_by_partner(want));

        // The same write twice, the second with SCL held for a millisecond from
        // the fifth bit of its first byte on. The hold begins with a low half
        // and takes its place: it adds the millisecond less that half, at most
        // the 10 us of a bit, and SCL's rise once more, 3 us at most: 990 to
        // 1003 us. The millisecond is a crystal's, the counter that reads it may
        // run from the chip's own oscillator: an HSI16 is within 15.88 and
        // 16.08 MHz at 30 C and drifts by 1 % at most from 0 to 85 C (DS13560
        // 5.3.8), so near room temperature 1 % of the millisecond, 10 us, goes
        // on each side.
        const auto timed = [] {
            const uint32_t begun = Desk::cycles();
            const Outcome o = does<Host>(request<Host>(here, 2, 0));
            return std::pair{o.later(i2c_ok), Desk::cycles() - begun};
        };
        armed = target(100);
        const auto plain = timed();
        armed = armed && Link::ask("stretch frame=1 bit=4 time=1000000");
        const auto held = timed();
        bench.verdict("a write with SCL held in the middle of a byte ends i2c_ok", armed && plain.first && held.first);
        bench.within("the time the hold adds", (held.second - plain.second) / us(1), 990 - 10, 1003 + 10, "us");

        bench.verdict("the partner lets go of everything", Link::ask("release"));
        quiet();
    }

    // ---- the state ------------------------------------------------------------------------

    static inline Vector host_event_ = nullptr;
    static inline Vector host_error_ = nullptr;
    static inline Vector client_event_ = nullptr;
    static inline Vector client_error_ = nullptr;
    static inline volatile bool ended_ = false;
    static inline volatile uint32_t entries_ = 0;
    static inline volatile uint32_t in_vectors_ = 0;
    static inline Ear ear_{};
    static inline std::array<uint8_t, 260> out_{};
    static inline std::array<uint8_t, 260> in_{};
    static inline std::array<StI2cClientEvent, 24> story_{};
    static inline volatile uint8_t logged_ = 0;
    static inline volatile uint8_t given_ = 0;
    static inline Met met_{};
    static inline uint8_t taken_count_ = 0;
    static inline uint8_t* const taken_ = &taken_count_;
};

} // namespace brio
