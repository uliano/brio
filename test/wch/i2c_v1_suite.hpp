/*
 * i2c_v1_suite.hpp (wch)
 *
 * The test suite of the I2C of WCH's CH32 (brio/wch/i2c_v1.hpp): one set of
 * letters for every part that carries the block, and for its model on a PC. It
 * judges the driver against the block's description, the manuals' (section
 * numbers below are the CH32V203's and CH32V303's, chapter 19) and the
 * registers' (brio/wch/regs/i2c_v1.hpp), and it judges nothing else: not the core
 * that runs it, not its compiler, not the family's other drivers.
 *
 * THE WIRES are two, for most of these parts have one I2C: the instance's SCL
 * and SDA, each joined to a free pad of the same chip. On those two pads works A
 * HAND (test/st/i2c_hand.hpp), the program clocking a frame, answering one,
 * holding a line or breaking a byte at a pace of its own. The bus has no lower
 * bound on its rate, so where the block is the controller it runs at the slowest
 * clock it has, 4095 bus clocks a half, and the hand follows it by looking.
 *
 * Where the hand's two pads are a second instance's, the desk names it, and the
 * letters s, t and u have the block at both ends at 100 and 400 kHz. Elsewhere
 * no letter carries a byte faster than that slowest clock.
 *
 * THE DESK is the type the suite is a template over, everything that is not the
 * block:
 *
 *     struct Desk {
 *         using Chip = ...;                  // the part's table of the block (WchI2cV1Chip)
 *         using Clock = ...;                 // the program's clock, running, and
 *         static constexpr Clock clock{};    // one object of it
 *         using Pull = ...;                  // the pads' pulls: none and up
 *         static constexpr uint8_t bus = 1;  // the instance
 *         static constexpr I2cPins pins{...};            // its pads
 *         static constexpr ... hand_scl, hand_sda;       // the two joined to them
 *         using Tx = ..., Rx = ...;          // DMA engines of bytes, or Chip::NoEngine
 *         static uint32_t cycles();          // a counter at Clock::hz, 32 bits, that
 *                                            // interrupts masked for under a millisecond do not stop
 *         static void idle();                // one turn of a wait with no register in it
 *         // Optional, each asked of the desk by the letter that uses it:
 *         static constexpr uint8_t other = 2;            // the instance on the hand's pads
 *         static constexpr I2cPins other_pins{...};
 *         static const uint8_t* nowhere();   // an address the engines cannot reach
 *         static const uint8_t* across();    // a readable run's first 64 KB boundary, on
 *                                            // a part whose engines refuse to cross one
 *         using Console = ...;               // where print() goes
 *         static inline ... bench;           // a TestBench, or anything with its verdicts' verbs
 *     };
 *     using Suite = brio::WchI2cV1Suite<Desk>;
 *
 * The program binds Suite::event_isr() and Suite::error_isr() to the instance's
 * two vectors, Suite::other_event_isr() and Suite::other_error_isr() to the
 * second one's, Suite::dma_isr() to both channels', calls Suite::letters() once
 * and drives the bench's menu.
 *
 * Which body an event or an error vector runs is a pointer's to say, and what it
 * reaches cannot be read in the image: on the CH32V303 those vectors are bound
 * with BRIO_CH32_VECTOR_FLOAT, which saves the float registers.
 *
 * HOW A VERDICT STAYS INDEPENDENT OF THE CORE. The block holds SCL low until
 * software has served it, so bytes, flags and their order are the same on any
 * core. A time is judged in the bus clock the block divides, as the difference of
 * two runs that the core has the same part in, within two turns of the polling
 * loop that reads its end. What the core costs is printed and fails nothing.
 *
 * WHERE THE MANUALS ARE SILENT a letter prints what this silicon answers and
 * passes on either answer.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <array>
#include <optional>
#include <span>
#include <utility>

#include "kernel/borrowed.hpp"
#include "util/i2c_bus.hpp"
#include "util/print.hpp"
#include "util/register.hpp"
#include "wch/i2c_v1.hpp"

#include "../st/i2c_hand.hpp"
#include "../st/suite_tools.hpp"

namespace brio {

template <typename Desk>
class WchI2cV1Suite : SuiteTools<Desk> {
    using Tools = SuiteTools<Desk>;
    using Tools::pause;
    using Tools::say;
    using Tools::settle;
    using Tools::us;
    using Tools::wait;

    using C = typename Desk::Chip;
    using Regs = WchI2cV1Regs;
    using Ctlr1 = Regs::Ctlr1;
    using Ctlr2 = Regs::Ctlr2;
    using Oaddr1 = Regs::Oaddr1;
    using Oaddr2 = Regs::Oaddr2;
    using Star2 = Regs::Star2;
    using Ckcfgr = Regs::Ckcfgr;
    using Flag = WchI2cV1Flag;
    using Enable = WchI2cV1Enable;
    using Speed = WchI2cV1Speed;
    using Timing = WchI2cV1Timing;

    using S = WchI2cV1<C, Desk::bus>;
    using Host = WchI2cV1Host<C, Desk::bus, Desk::pins>;
    using DmaHost = WchI2cV1Host<C, Desk::bus, Desk::pins, typename Desk::Tx, typename Desk::Rx>;
    using Client = WchI2cV1Client<C, Desk::bus, Desk::pins>;

    static constexpr bool engines = DmaHost::has_dma;
    static constexpr bool pair = requires { Desk::other; };

    static constexpr uint8_t here = 0x5A;       ///< the target's address, 1011010
    static constexpr uint8_t nobody = 0x2D;     ///< one no letter's target answers

public:
    WchI2cV1Suite() = delete;

    static void letters() {
        auto& b = Desk::bench;
        b.letter('a', "the registers of every instance against their description, no wire", registers);
        b.letter('b', "the resource's verbs: what each writes, what each refuses", verbs);
        b.letter('c', "the clock on the wire: CKCFGR in its three shapes, timed", timing);
        b.letter('d', "the host task: every shape of a request, by its event vector", shapes);
        b.letter('e', "the host task: every status of a refusal, by its event vector", statuses);
        b.letter('f', "arbitration lost at each place, and a START and a STOP inside a byte", arbitration);
        b.letter('g', "addresses: seven bits, the second one, the general call, ten bits", addresses);
        b.letter('h', "stretching: who holds SCL, and when", stretching);
        b.letter('i', "no stretching: the overrun, the underrun, a byte in time", unstretched);
        b.letter('j', "the client's events in their order, from its vectors and polled", client_events);
        b.letter('k', "a wire somebody holds: start(), recover(), unstick()", held_wire);
        b.letter('l', "a STOP the wire holds back: start(), prepare(), fail_over()", held_stop);
        b.letter('n', "SMBus: the time-out and the default addresses", smbus);
        b.letter('o', "the checksum, sent and checked", checksum);
        b.letter('p', "the host's lives: init(), the clock's verbs, release()", host_lives);
        b.letter('q', "the client's lives, and what the two tasks leave each other", client_lives);
        b.letter('r', "a DMA channel that fails on the bus, and one that refuses a run", channels);
        if constexpr (engines) {
            b.letter('m', "letter d's shapes on the DMA engines", engined_shapes);
            b.letter('v', "letter e's refusals on the DMA engines", engined_statuses);
            b.letter('w', "letter f's arbitration on the DMA engines", engined_arbitration);
        }
        if constexpr (pair) {
            b.letter('s', "two instances: every shape at 100 and 400 kHz, on both engines", pair_shapes);
            b.letter('t', "two instances: another's tenure, two STARTs, a target left in a byte", rivals);
            b.letter('u', "two instances: a repeated START asked for after the last byte's end", late_restart);
        }
    }

    // ---- what the vectors run ------------------------------------------------------

    static void event_isr() { run(event_); }
    static void error_isr() { run(error_); }
    static void other_event_isr() { run(other_event_); }
    static void other_error_isr() { run(other_error_); }
    static void dma_isr() {
        if constexpr (engines) {
            if (DmaHost::dma_isr()) {
                end();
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
    static void end() { ends_ = static_cast<uint8_t>(ends_ + 1u); }

    /// Longer than any tenure here takes: 25 bytes at the slowest clock are 40 ms.
    static constexpr uint32_t for_ever = us(400'000);

    /// The rate the block divides, and its periods in the counter's cycles.
    static constexpr uint32_t bus_hz = C::template bus_hz_at<Desk::bus>(Desk::Clock::hz);
    static constexpr uint32_t in_cycles(uint32_t ticks) {
        return static_cast<uint32_t>(static_cast<uint64_t>(ticks) * Desk::Clock::hz / bus_hz);
    }
    static constexpr uint32_t ticks_of(uint32_t micros) { return micros * (bus_hz / 1'000'000u); }

    static constexpr uint32_t ccr_mask = Ckcfgr::ccr.mask;
    static constexpr Timing standard = *wch_i2c_v1_timing_for(C::limits, bus_hz, Speed::standard_100k);
    /// Standard mode with half a bit of `half` bus clocks.
    static constexpr Timing with_half(uint32_t half) {
        return Timing{standard.freq_mhz, standard.trise, static_cast<uint16_t>(half)};
    }
    static constexpr Timing slowest = with_half(ccr_mask);
    static_assert(us(1) != 0u && 2u * uint64_t{ccr_mask} * 1'000'000u / bus_hz >= 100u,
                  "the slowest clock's bit leaves the hand 100 us at the least");

    /// Byte `i` of what an end sends; the two streams differ.
    enum class End : uint8_t { host, target };
    static constexpr uint8_t byte(End from, uint32_t i) {
        return static_cast<uint8_t>(Tools::word(i + (from == End::target ? 0x0001'0000UL : 0u)) >> 3);
    }
    static constexpr uint8_t address_byte(uint8_t seven, bool read) {
        return static_cast<uint8_t>((seven << 1) | (read ? 1u : 0u));
    }

    // ---- the hand ------------------------------------------------------------------------

    /// The hand's pads for i2c_hand.hpp. A line is let go by making its pad an
    /// input under its pull-up, floating first: the pull's direction is the output's
    /// level, which a pad still driving would put on the wire.
    struct FarPads {
        using PinPull = typename Desk::Pull;
        struct Drive {
            PinPull pull;
            bool open_drain;
            uint8_t speed;
        };
        template <auto sel>
        struct Pad {
            using Real = typename C::template Pad<sel>;
            static void output(bool level, const Drive&) { level ? set() : clear(); }
            static void set() {
                Real::input(PinPull::none);
                Real::input(PinPull::up);
            }
            static void clear() { Real::output(false); }
            static bool read() { return Real::read(); }
            static void release() { Real::release(); }
        };
    };
    struct FarPins {
        decltype(Desk::hand_scl) scl;
        decltype(Desk::hand_sda) sda;
        uint8_t speed;
    };
    static constexpr FarPins far_pins{Desk::hand_scl, Desk::hand_sda, 0};
    using Hand = I2cHand<Tools, FarPads, far_pins, Desk::Pull::up>;

    // ---- the block by hand ---------------------------------------------------------------------

    /// The instance from its reset to PE set, with no task over it and no address
    /// of its own.
    template <typename I, auto pins>
    static void raise_of(Timing t) {
        I::bus_clock(true);
        I::reset();
        (void)I::remap(pins.remap);
        C::template drive<pins.scl>();
        C::template drive<pins.sda>();
        settle();
        I::software_reset();   // a BUSY of the pads' change goes with it
        I::timing(t);
        I::enable();
    }
    static void raise(Timing t) { raise_of<S, Desk::pins>(t); }
    static void raise_target(const WchI2cV1AddressConfig& own) {
        raise(standard);
        (void)S::addresses(own);
        S::ack(true);
    }
    /// The host task's block at the slowest clock, between two tenures.
    static void retime(Timing t = slowest) {
        (void)stop_sent();
        S::timing(t);
        S::enable();
    }

    /// Flags of STAR1 seen up. The read is the first half of their sequences.
    static bool appears(uint32_t mask) {
        return wait([mask] { return S::flag(mask); }, for_ever);
    }
    /// The STOP asked for has left the wire.
    static bool stop_sent() {
        return wait([] { return !S::stopping() && !S::busy(); }, for_ever);
    }

    /// Everything off but the hand, which holds nothing and pulls both lines up.
    static void quiet() {
        event_ = error_ = other_event_ = other_error_ = nullptr;
        if constexpr (engines) {
            if (engined_) {
                DmaHost::release();   // its channels with it
            }
        }
        engined_ = false;
        Host::release();
        Client::release();
        if constexpr (pair) {
            Pair<>::Far::release();
            Pair<>::Rival::release();
        }
        Hand::take();
        settle();
        ends_ = 0;
    }

    // ---- the host task ---------------------------------------------------------------------------

    template <typename Task>
    static bool open_host() {
        event_ = [] {
            if (Task::isr()) {
                end();
            }
        };
        error_ = [] {
            if (Task::error_isr()) {
                end();
            }
        };
        engined_ = engined_ || Task::has_dma;
        return Task::init(Desk::clock);
    }
    template <typename Task>
    static bool open_slow_host() {
        const bool up = open_host<Task>();
        retime();
        return up;
    }

    static constexpr uint8_t room = 48;
    static constexpr uint8_t unwritten = 0xA7;
    template <typename Task>
    static typename Task::Request request(uint8_t addr, uint8_t tx, uint8_t rx, I2cEngine engine = I2cEngine::interrupt,
                                          Speed speed = Speed::standard_100k) {
        for (uint8_t i = 0; i < room; ++i) {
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
    static bool read_all(uint8_t n) {
        for (uint8_t i = 0; i < n; ++i) {
            if (in_[i] != byte(End::target, i)) {
                say("byte ", i, " of ", n, " read ", hex(in_[i]), " for ", hex(byte(End::target, i)));
                return false;
            }
        }
        return in_[n] == unwritten;   // and none past the end
    }

    /// How a request ended: at once, by a vector, or not at all; and how often.
    struct Outcome {
        bool at_once = false;
        uint8_t told = 0;
        uint8_t status = 0xEE;
        constexpr bool later(uint8_t s) const { return !at_once && told == 1u && status == s; }
        constexpr bool refused(uint8_t s) const { return at_once && told == 0u && status == s; }
    };
    template <typename Task>
    static Outcome outcome(bool at_once) {
        Outcome o{.at_once = at_once};
        if (!at_once) {
            (void)wait([] { return ends_ != 0u; }, for_ever);
        }
        o.told = ends_;
        o.status = at_once || o.told != 0u ? Task::status() : uint8_t{0xEE};
        if (!at_once && o.told == 0u) {
            say("no end: STAR1 ", hex(S::status1()), " CTLR1 ", hex(static_cast<uint32_t>(S::regs().CTLR1)), " CTLR2 ",
                hex(static_cast<uint32_t>(S::regs().CTLR2)));
            (void)Task::recover();
            retime();
        }
        return o;
    }
    /// A request nobody plays a target for.
    template <typename Task>
    static Outcome does(const typename Task::Request& r) {
        ends_ = 0;
        return outcome<Task>(Task::start(r));
    }
    static void differs(const char* what, const Outcome& o) {
        say(what, ": at once ", o.at_once, ", told ", o.told, ", status ", o.status);
    }
    static bool only_errors_armed() {
        return (S::regs().CTLR2 & (Enable::event | Enable::buffer | Enable::error | Enable::dma | Enable::dma_last)) ==
               Enable::error;
    }
    /// The block at rest behind a tenure: its STOP out, both lines high, the error
    /// interrupt alone armed, and no vector entered any more.
    static bool rests() {
        const bool sent = stop_sent();
        settle();
        const uint32_t before = entries_;
        settle();
        return sent && entries_ == before && only_errors_armed() && Hand::free() && !S::starting() &&
               !S::flag(Flag::started | Flag::header);
    }

    // ---- the hand as the target of a tenure --------------------------------------------------------

    /// What comes behind an acknowledge: a STOP, a repeated START or a bit.
    enum class Next : uint8_t { stop, restart, bit, nothing };
    static Next next() {
        if (!wait([] { return Hand::clock_high(); }, for_ever)) {
            return Next::nothing;
        }
        const bool first = Hand::data_high();
        bool clock = true;
        // SDA moves behind SCL's fall too, so SCL is looked at again after it.
        const bool moved = wait([&] {
            clock = Hand::clock_high();
            if (clock && Hand::data_high() != first) {
                clock = Hand::clock_high();
                return true;
            }
            return !clock;
        }, for_ever);
        return !moved ? Next::nothing : !clock ? Next::bit : first ? Next::restart : Next::stop;
    }

    static constexpr uint8_t never = 0xFF;
    struct Frame {
        uint8_t opened = 0;       ///< the first address byte
        uint8_t again = 0;        ///< the one behind a repeated START
        uint8_t heard = 0;        ///< bytes written to the hand
        uint8_t given = 0;        ///< bytes the host asked of it
        uint8_t beyond = 0;       ///< clocks between the byte it refused and its STOP
        bool restart = false;
        bool stop = false;        ///< it ended where it should, with a STOP
        std::array<uint8_t, 12> in{};
    };
    /// The hand plays the target of one tenure of `tx` bytes written and `rx` read,
    /// refusing its `refuse`-th byte, the address being 0, and taking a second
    /// address behind that or not.
    static Frame plays(uint8_t tx, uint8_t rx, uint8_t refuse = never, bool second = true) {
        Frame f;
        if (!Hand::sees_start()) {
            return f;
        }
        f.opened = Hand::hear(refuse != 0u).value_or(0xFF);
        if (refuse == 0u) {
            f.stop = next() == Next::stop;
            return f;
        }
        bool reads = (f.opened & 1u) != 0u;
        if (!reads) {
            for (uint8_t i = 0; i < tx; ++i) {
                const auto v = Hand::hear(refuse != i + 1u);
                if (!v) {
                    return f;
                }
                f.in[f.heard % f.in.size()] = *v;
                ++f.heard;
                if (refuse == i + 1u) {
                    break;
                }
            }
            const Next n = next();
            f.restart = n == Next::restart;
            if (!f.restart) {
                f.stop = n == Next::stop;
                return f;
            }
            (void)wait([] { return !Hand::clock_high(); }, for_ever);
            f.again = Hand::hear(second).value_or(0xFF);
            reads = (f.again & 1u) != 0u && second;
        }
        if (reads) {
            bool more = true;
            while (more && f.given <= rx) {
                more = Hand::serve(byte(End::target, f.given)).value_or(false);
                ++f.given;
            }
        }
        Next n = next();
        while (reads && n == Next::bit && f.beyond < 9u) {
            ++f.beyond;
            n = next();
        }
        f.stop = n == Next::stop;
        return f;
    }
    static bool heard_all(const Frame& f, uint8_t n) {
        bool ok = f.heard == n;
        for (uint8_t i = 0; ok && i < n; ++i) {
            ok = f.in[i] == byte(End::host, i);
        }
        return ok;
    }
    /// A request with the hand at its other end.
    struct Tenure {
        Outcome o;
        Frame f;
    };
    template <typename Task>
    static Tenure meets(const typename Task::Request& r, uint8_t refuse = never, bool second = true) {
        ends_ = 0;
        const bool at_once = Task::start(r);
        Tenure t;
        if (!at_once) {
            t.f = plays(r.tx_len, r.rx_len, refuse, second);
        }
        t.o = outcome<Task>(at_once);
        return t;
    }
    /// One that goes through, every byte exact. Behind a read of two on a channel the
    /// STOP is asked for when the channel has moved the refused byte, and the manuals
    /// do not say whether the block holds SCL until then or clocks one byte more, at
    /// which a target that was refused is silent: that is printed.
    template <typename Task>
    static bool exact(uint8_t tx, uint8_t rx, I2cEngine engine) {
        const Tenure t = meets<Task>(request<Task>(here, tx, rx, engine));
        const bool writes = tx != 0u || rx == 0u;
        const bool turns = tx != 0u && rx != 0u;
        const bool ok = t.o.later(i2c_ok) && t.f.opened == address_byte(here, !writes) && t.f.restart == turns &&
                        (!turns || t.f.again == address_byte(here, true)) && heard_all(t.f, tx) && t.f.given == rx &&
                        t.f.stop && (t.f.beyond == 0u || (rx == 2u && engine == I2cEngine::dma)) && read_all(rx) && rests() &&
                        ends_ == 1u;
        if (t.f.beyond != 0u) {
            say("write ", tx, " read ", rx, ": ", t.f.beyond, " clocks between the refused byte and the STOP");
        }
        if (!ok) {
            say("write ", tx, " read ", rx, ": heard ", t.f.heard, " gave ", t.f.given, " addresses ", hex(t.f.opened), " ",
                hex(t.f.again), " restart ", t.f.restart, " stop ", t.f.stop);
            differs("  the host", t.o);
        }
        return ok;
    }
    /// The next request goes: an address nobody answers, asked for and refused.
    template <typename Task = Host>
    static bool goes() {
        return does<Task>(request<Task>(nobody, 1, 0)).later(i2c_nack_addr) && stop_sent();
    }

    // =============================================================================
    // a - the registers
    // =============================================================================

    static constexpr const RegisterBlock& map = C::has_smbus ? Regs::block : C::has_arp ? Regs::arp_block : Regs::small_block;

    template <uint8_t n>
    static void registers_of() {
        using I = WchI2cV1<C, n>;
        static constexpr std::array<const char*, 2> name{"I2C1", "I2C2"};
        auto& bench = Desk::bench;
        I::bus_clock(true);
        const bool gate = I::bus_clock();
        I::reset();
        auto* const block = reinterpret_cast<typename C::Word*>(&I::regs());
        // BUSY follows the lines with PE clear, and an instance no pad is routed to
        // may see them low: its level is no reset value.
        const auto at_reset = [&](const char* when) {
            bool ok = true;
            for (const Register& r : std::span(map.registers, map.register_count)) {
                const uint32_t apart = r.offset == Star2::reg.offset ? uint32_t{Star2::busy} : 0u;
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
        const auto has = [](const Register& r) -> const Register& {
            for (const Register& m : std::span(map.registers, map.register_count)) {
                if (m.offset == r.offset) {
                    return m;
                }
            }
            return r;
        };
        // With PE clear: the bits PE = 0 clears are not to be held (19.12.1), nor
        // the requests and SWRST.
        held(Ctlr1::reg, has(Ctlr1::reg).bits(Access::rw) &
                             (Ctlr1::smbus | Ctlr1::smbtype | Ctlr1::enarp | Ctlr1::enpec | Ctlr1::engc | Ctlr1::nostretch));
        // FREQ at two values of the window that move its bits; ITBUFEN is not for
        // DMAEN's company.
        held(Ctlr2::reg, Ctlr2::iterren | Ctlr2::itevten | Ctlr2::itbufen, Ctlr2::freq.of(C::limits.max_hz / 1'000'000u));
        held(Ctlr2::reg, Ctlr2::iterren | Ctlr2::dmaen | Ctlr2::last, Ctlr2::freq.of(C::limits.min_hz / 1'000'000u));
        held(Oaddr1::reg, has(Oaddr1::reg).bits(Access::rw));
        held(Oaddr2::reg, has(Oaddr2::reg).bits(Access::rw));
        held(Ckcfgr::reg, has(Ckcfgr::reg).bits(Access::rw));
        if constexpr (C::limits.rise_time) {
            held(Regs::Rtr::reg, Regs::Rtr::reg.bits(Access::rw));
        }
        I::regs().CKCFGR = 0x123u;
        I::reset();
        resets = resets && at_reset("a second reset");
        // What SWRST does to the registers the manuals do not say; init() and
        // recover() write everything again.
        I::regs().CKCFGR = 0x123u;
        I::software_reset();
        say(name[n - 1u], ": SWRST ",
            I::regs().CKCFGR == 0x123u ? "leaves the configuration" : "takes the configuration with it");
        I::reset();
        I::bus_clock(false);
        bench.verdict(name[n - 1u], ": the clock gate opens and closes", gate && !I::bus_clock());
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
        }(std::make_integer_sequence<uint8_t, 2>{});
        if constexpr (C::may_be_absent) {
            Desk::bench.verdict("present(): this lot of the chip has its I2C", S::present());
            S::bus_clock(false);
        }
    }

    // =============================================================================
    // b - the resource's verbs
    // =============================================================================

    static void verbs() {
        auto& bench = Desk::bench;
        quiet();
        raise(standard);
        auto& r = S::regs();
        const auto c1 = [&r] { return static_cast<uint32_t>(r.CTLR1); };
        const auto c2 = [&r] { return static_cast<uint32_t>(r.CTLR2); };

        S::control2(standard.freq_mhz, Enable::error);
        constexpr Timing t{42, 0x2A, static_cast<uint16_t>(Ckcfgr::fs | Ckcfgr::duty | 0x123u)};
        S::timing(t);
        bool set = c2() == (Enable::error | 42u) && r.CKCFGR == t.ckcfgr && !S::enabled();
        if constexpr (C::limits.rise_time) {
            set = set && r.RTR == 0x2Au;
        }
        bench.verdict("timing(): FREQ, CKCFGR and the rise time, the enables kept, PE left down", set);
        S::reset();

        // The own addresses.
        const bool none = !S::holds_target();
        const bool seven = S::addresses({.own = 0x35, .second = 0x71}) && r.OADDR1 == (0x35u << 1) &&
                           r.OADDR2 == (Oaddr2::endual | (0x71u << 1)) && c1() == 0u && S::holds_target();
        const bool ten = S::addresses({.own = 0x2A5, .ten_bit = true, .general_call = true}) &&
                         r.OADDR1 == (Oaddr1::addmode | 0x2A5u) && r.OADDR2 == 0u && c1() == Ctlr1::engc;
        const bool refused = !S::addresses({.own = 0x80}) && !S::addresses({.own = 0x400, .ten_bit = true}) &&
                             !S::addresses({.own = 1, .second = 0x80}) &&
                             !S::addresses({.own = 1, .ten_bit = true, .second = 2}) &&
                             r.OADDR1 == (Oaddr1::addmode | 0x2A5u) && c1() == Ctlr1::engc;
        bench.verdict("addresses(): seven bits, ten bits, the second one, ENGC, and what does not fit refused",
                      none && seven && ten && refused);
        S::reset();
        S::general_call(true);
        const bool general = S::holds_target();
        S::general_call(false);
        const bool empty = !S::holds_target();
        r.OADDR2 = Oaddr2::endual | (0x11u << 1);
        const bool second = S::holds_target();
        bench.verdict("holds_target() sees any of the three", general && empty && second);

        // CTLR1's bits. PE = 0 clears ACK and POS, so they need it up.
        raise(standard);
        S::ack(true);
        S::pos(true);
        const bool both = c1() == (Ctlr1::pe | Ctlr1::ack | Ctlr1::pos);
        S::no_stretch(true);
        S::pe_cycle();
        const bool kept = c1() == (Ctlr1::pe | Ctlr1::ack | Ctlr1::nostretch);
        S::ack(false);
        S::pe_cycle();
        const bool deaf = c1() == (Ctlr1::pe | Ctlr1::nostretch);
        S::no_stretch(false);
        bench.verdict("ack(), pos(), no_stretch() move their bits alone", both && c1() == Ctlr1::pe);
        bench.verdict("pe_cycle(): POS falls, ACK and the configuration come back as they stood",
                      kept && deaf && r.CKCFGR == standard.ckcfgr);
        S::disable();
        S::pec(true);
        const bool sum = c1() == Ctlr1::enpec;
        S::pec(false);
        bench.verdict("pec(), disable() move their bits alone", sum && c1() == 0u);
        if constexpr (C::has_smbus) {
            S::smbus(true, true);
            const bool host = c1() == (Ctlr1::smbus | Ctlr1::smbtype);
            S::smbus(true);
            const bool device = c1() == Ctlr1::smbus;
            S::smbus(false);
            S::enable();
            S::alert(true);
            S::pe_cycle();
            const bool alert = c1() == (Ctlr1::pe | Ctlr1::alert);
            S::alert(false);
            S::disable();
            bench.verdict("smbus(), alert() move their bits alone, and ALERT outlives pe_cycle()",
                          host && device && alert && c1() == 0u);
        }
        if constexpr (C::has_arp) {
            S::arp(true);
            const bool on = c1() == Ctlr1::enarp;
            S::arp(false);
            bench.verdict("arp() moves its bit alone", on && c1() == 0u);
        }

        // The interrupts and the DMA requests.
        S::control2(37, Enable::event | Enable::buffer);
        const bool whole = c2() == (37u | Ctlr2::itevten | Ctlr2::itbufen);
        S::buffer_interrupt(false);
        S::error_interrupt(true);
        const bool two = c2() == (37u | Ctlr2::itevten | Ctlr2::iterren);
        S::event_interrupt(false);
        S::dma(true, true);
        const bool last = c2() == (37u | Ctlr2::iterren | Ctlr2::dmaen | Ctlr2::last);
        S::dma(true);
        const bool plain = c2() == (37u | Ctlr2::iterren | Ctlr2::dmaen);
        S::dma(false);
        S::interrupts(Enable::buffer | Enable::event, Enable::error);
        bench.verdict("control2(), dma(), interrupts() and its three short forms move their bits alone",
                      whole && two && last && plain && c2() == (37u | Ctlr2::itevten | Ctlr2::itbufen));
        S::control2(0, 0);
        const bool there = S::remap(Desk::pins.remap);
        bench.verdict("remap(): a column the instance has, and one no instance has refused", there && !S::remap(31));
        quiet();
    }

    // =============================================================================
    // c - the clock on the wire
    // =============================================================================
    // An address nobody acknowledges, from its store into DATAR to AF, is the block's
    // work alone: SCL has stood low since the START, longer than its low phase, so
    // the store gives SDA's set-up, nine highs and eight lows, and the ninth falling
    // edge raises AF. In periods of the bus clock that is 17 CCR in standard mode, 9 +
    // 16 = 25 CCR in fast mode at 2 and 81 + 128 = 209 at 16 to 9 (19.12.8). Beside
    // them are SCL's rise and the block's sight of it, the same in two runs.

    static uint32_t address_cycles(Timing t) {
        raise(t);
        S::start();
        if (!appears(Flag::started)) {
            return 0;
        }
        const uint32_t low = (t.ckcfgr & Ckcfgr::fs) == 0u ? 1u : (t.ckcfgr & Ckcfgr::duty) != 0u ? 16u : 2u;
        pause(in_cycles(low * (t.ckcfgr & ccr_mask)) + us(20));
        uint32_t took = 0;
        bool refused = false;
        {
            typename C::Guard guard;
            const uint32_t t0 = Desk::cycles();
            S::data(address_byte(nobody, false));
            refused = wait([] { return S::flag(Flag::nacked); }, for_ever);
            took = Desk::cycles() - t0;
        }
        S::clear_errors(Flag::nacked);
        S::stop();
        return stop_sent() && refused ? took : 0u;
    }
    /// One turn of that loop.
    static uint32_t turn() {
        const uint32_t t0 = Desk::cycles();
        uint32_t looks = 0;
        (void)wait([&looks] { return S::flag(Flag::overrun) || ++looks == 64u; }, for_ever);
        return (Desk::cycles() - t0 + 63u) / 64u;
    }
    static void timing() {
        auto& bench = Desk::bench;
        quiet();
        raise(standard);
        const uint32_t look = turn();
        // Two looks' error on a difference, and each of the eighteen edges and SDA's
        // set-up falls anywhere in a bus clock.
        const uint32_t slack = 2u * look + in_cycles(20);
        const auto tells = [&](const char* name, uint32_t bits, uint32_t ccr, uint32_t more, uint32_t each) {
            const auto shape = [&](uint32_t c) {
                return Timing{standard.freq_mhz, standard.trise, static_cast<uint16_t>(bits | c)};
            };
            const uint32_t t0 = address_cycles(shape(ccr));
            const uint32_t t1 = address_cycles(shape(ccr + more));
            const uint32_t due = in_cycles(each * more);
            bench.verdict(name, ": both addresses refused, AF", t0 != 0u && t1 != 0u);
            (void)bench.within(name, t1 - t0, due > slack ? due - slack : 0u, due + slack, "cycles more");
        };
        // High phases of 6 us at the least, twice a slow wire's rise.
        tells("standard mode, CCR 300 higher: 17 x 300 bus clocks", 0u, ticks_of(6), 300, 17);
        tells("fast mode at 2, CCR 200 higher: 25 x 200", Ckcfgr::fs, ticks_of(6), 200, 25);
        tells("fast mode at 16 to 9, CCR 20 higher: 209 x 20", Ckcfgr::fs | Ckcfgr::duty, ticks_of(6) / 9u + 1u, 20, 209);
        for (const Speed s : {Speed::standard_100k, Speed::fast_400k}) {
            for (const WchI2cV1Duty d : {WchI2cV1Duty::ratio_2, WchI2cV1Duty::ratio_16_9}) {
                const auto t = S::solve(bus_hz, s, d);
                if (!t || (s == Speed::standard_100k && d != WchI2cV1Duty::ratio_2)) {
                    continue;
                }
                // At the rate asked or under it: eight whole bits and a high.
                const uint32_t took = address_cycles(*t);
                const auto least = static_cast<uint32_t>(8ULL * Desk::Clock::hz / wch_i2c_v1_speed_hz(s));
                say(wch_i2c_v1_speed_hz(s), " Hz asked, ", wch_i2c_v1_scl_hz(bus_hz, *t), " by the arithmetic: nine bits in ",
                    took, " cycles");
                (void)bench.at_least("a speed is a ceiling: eight bits take at least their time, cycles", took,
                                     least > look ? least - look : 0u);
            }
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
    /// A read of one, of two and of three or more bytes has a procedure each, a
    /// written byte before it another, and a write's first two go in at ADDR.
    static constexpr std::array<Shape, 17> hand_shapes{{{0, 0}, {1, 0}, {2, 0}, {3, 0}, {7, 0}, {0, 1}, {0, 2}, {0, 3}, {0, 4},
                                                        {0, 5}, {0, 9}, {1, 1}, {1, 2}, {1, 3}, {2, 4}, {3, 1}, {4, 5}}};

    template <typename Task>
    static void every_shape(const char* title, I2cEngine engine) {
        auto& bench = Desk::bench;
        bool ok = open_slow_host<Task>();
        for (const Shape& s : hand_shapes) {
            entries_ = 0;
            ok = exact<Task>(s.tx, s.rx, engine) && ok;
            if (s.tx == 7u || s.rx == 9u) {
                say(title, ", write ", s.tx, " read ", s.rx, ": ", entries_, " entries of the vectors");
            }
        }
        bench.verdict(title, ": every length, both ways, each byte exact and one end", ok);
        // The START of the read is asked for while the last written byte is on the
        // wire, and not after its end (the driver's opening comment).
        bool early = true;
        for (const uint8_t tx : {uint8_t{1}, uint8_t{3}}) {
            ends_ = 0;
            bool followed = !Task::start(request<Task>(here, tx, 1, engine)) && Hand::sees_start();
            for (uint8_t i = 0; i < tx; ++i) {   // the address and all but the last
                followed = followed && Hand::hear(true).has_value();
            }
            for (uint8_t i = 0; i < 6u; ++i) {
                followed = followed && Hand::falls();
            }
            early = early && followed && S::starting() && !S::flag(Flag::byte_done);
            followed = followed && Hand::falls() && Hand::falls();
            Hand::sda(false);
            followed = followed && Hand::falls();
            Hand::sda(true);
            followed = followed && next() == Next::restart && wait([] { return !Hand::clock_high(); }, for_ever) &&
                       Hand::hear(true).has_value() && Hand::serve(0x3C) == std::optional<bool>{false} &&
                       next() == Next::stop;
            early = early && followed && outcome<Task>(false).later(i2c_ok) && in_[0] == 0x3Cu && rests();
        }
        bench.verdict(title, ": the repeated START is asked for inside the last written byte", early);
        Task::release();
    }
    static void shapes() {
        auto& bench = Desk::bench;
        quiet();
        every_shape<Host>("interrupt", I2cEngine::interrupt);
        // A request asked for while the last one's STOP is still to leave: CTLR1
        // takes no store until it has.
        bool chained = open_slow_host<Host>();
        for (uint8_t i = 0; i < 6u; ++i) {
            const auto r = request<Host>(here, i % 3u, static_cast<uint8_t>(i / 2u));
            const Tenure one = meets<Host>(r);
            const Tenure two = meets<Host>(r);
            if (!one.o.later(i2c_ok) || !two.o.later(i2c_ok) || !one.f.stop || !two.f.stop || !heard_all(two.f, i % 3u)) {
                differs("the first", one.o);
                differs("the second", two.o);
                chained = false;
            }
        }
        bench.verdict("a request right behind another: two tenures, two ends", chained && rests());
        quiet();
    }

    // =============================================================================
    // e - the statuses
    // =============================================================================

    template <typename Task>
    static void answers(const char* title, I2cEngine engine) {
        auto& bench = Desk::bench;
        (void)open_slow_host<Task>();
        bool absent = true;
        for (const Shape& s : {Shape{0, 0}, Shape{1, 0}, Shape{3, 0}, Shape{0, 1}, Shape{0, 2}, Shape{0, 3}, Shape{2, 3}}) {
            const Tenure t = meets<Task>(request<Task>(nobody, s.tx, s.rx, engine), 0);
            if (!t.o.later(i2c_nack_addr) || in_[0] != unwritten || !t.f.stop || !rests()) {
                say("write ", s.tx, " read ", s.rx);
                differs("  nobody there", t.o);
                absent = false;
            }
        }
        bench.verdict(title, ": an address nobody acknowledges is i2c_nack_addr, whatever the request", absent);
        // The target refuses byte k, from the first to the last. Behind the last
        // byte of a write-then-read the repeated START is asked for already: what
        // follows it is the address with the write bit and a STOP, acknowledged or
        // not, and nothing is read.
        bool data = true;
        for (const Shape& s : {Shape{4, 0}, Shape{4, 2}, Shape{1, 0}, Shape{1, 1}, Shape{2, 3}}) {
            for (uint8_t k = 1; k <= s.tx; ++k) {
                const bool turns = s.rx != 0u && k == s.tx;
                for (const bool second : {true, false}) {
                    if (!second && !turns) {
                        continue;
                    }
                    const Tenure t = meets<Task>(request<Task>(here, s.tx, s.rx, engine), k, second);
                    if (!t.o.later(i2c_nack_data) || !heard_all(t.f, k) || t.f.restart != turns ||
                        (turns && t.f.again != address_byte(here, false)) || t.f.given != 0u || !t.f.stop ||
                        in_[0] != unwritten || !rests() || ends_ != 1u) {
                        say("write ", s.tx, " read ", s.rx, ", byte ", k, " refused, ", hex(t.f.again), " behind it: heard ",
                            t.f.heard, ", stop ", t.f.stop);
                        differs("  the host", t.o);
                        data = false;
                    }
                }
            }
        }
        bench.verdict(title, ": a data byte refused is i2c_nack_data at each place, nothing read, and a STOP ends it", data);
        bench.verdict(title, ": the next request is exact", exact<Task>(4, 4, engine));
        Task::release();
    }
    static void statuses() {
        auto& bench = Desk::bench;
        quiet();
        answers<Host>("interrupt", I2cEngine::interrupt);
        (void)open_host<Host>();
        bool refused = true;
        for (const uint8_t a : {uint8_t{0x00}, uint8_t{0x07}, uint8_t{0x78}, uint8_t{0x7A}, uint8_t{0x7F}, uint8_t{0xFF}}) {
            refused = refused && does<Host>(request<Host>(a, 1, 0)).refused(i2c_rejected);
        }
        settle();
        bench.verdict("a reserved address: i2c_rejected at once, nothing on the wire",
                      refused && !S::busy() && !S::starting() && !Host::busy());
        bench.verdict("0x08 and 0x77 are addresses", does<Host>(request<Host>(0x08, 1, 0)).later(i2c_nack_addr) &&
                                                         does<Host>(request<Host>(0x77, 1, 0)).later(i2c_nack_addr));
        bench.verdict("the engine a host was not given is i2c_rejected",
                      does<Host>(request<Host>(nobody, 2, 0, I2cEngine::dma)).refused(i2c_rejected));
        quiet();
    }

    // =============================================================================
    // f - arbitration, and a broken byte
    // =============================================================================
    // Another party holds SDA low while the block lets it go.

    /// The hand loses the host its bit `bit` of byte `at`, the address being byte 0;
    /// then ends the frame itself.
    template <typename Task>
    static bool loses(const typename Task::Request& r, uint8_t at, uint8_t bit) {
        ends_ = 0;
        const bool begun = !Task::start(r);
        bool followed = Hand::sees_start();
        for (uint8_t i = 0; i < at; ++i) {
            followed = followed && Hand::hear(true).has_value();
        }
        for (uint8_t i = 0; i < bit; ++i) {
            followed = followed && Hand::falls();
        }
        Hand::sda(false);   // SCL is low: the bit is the hand's
        // The block sees it at SCL's rise and lets both lines go (19.5.3).
        const bool released = wait([] { return Hand::clock_high(); }, for_ever);
        pause(in_cycles(2u * ccr_mask));   // past the block's own bit
        const bool gone = Hand::clock_high();
        Hand::scl(false);
        Hand::stop();
        const Outcome o = outcome<Task>(!begun);
        const bool ok = followed && released && gone && o.later(i2c_arb_lost) && !Task::busy() && rests() && ends_ == 1u;
        if (!ok) {
            say("byte ", at, " bit ", bit, ": followed ", followed, " let go ", released, gone);
            differs("  the host", o);
        }
        return ok;
    }
    template <typename Task>
    static void loses_everywhere(const char* title, I2cEngine engine) {
        auto& bench = Desk::bench;
        (void)open_slow_host<Task>();
        bool lost = true;
        constexpr uint8_t to = 0x55;   // 1010101
        for (uint8_t bit = 0; bit < 7u; bit += 2u) {
            lost = loses<Task>(request<Task>(to, 1, 0, engine), 0, bit) && lost;
        }
        bench.verdict(title, ": lost at each one of the address, i2c_arb_lost and both lines let go", lost);
        bool data = true;
        for (const uint8_t bit : {uint8_t{0}, uint8_t{7}}) {
            const auto r = request<Task>(to, 3, 0, engine);
            out_.fill(0xFF);
            data = loses<Task>(r, 2, bit) && data;
        }
        bench.verdict(title, ": and in a data byte", data);
        // In the last written byte before a read the repeated START is asked for
        // already: standing, it goes out behind the hand's STOP.
        bool standing = true;
        for (const uint8_t bit : {uint8_t{0}, uint8_t{7}}) {
            const auto r = request<Task>(to, 1, 2, engine);
            out_.fill(0xFF);
            standing = loses<Task>(r, 1, bit) && in_[0] == unwritten && standing;
        }
        bench.verdict(title, ": and with the repeated START asked for, nothing read", standing);
        bench.verdict(title, ": the next request is exact", exact<Task>(2, 2, engine));
        Task::release();
    }
    static void arbitration() {
        auto& bench = Desk::bench;
        quiet();
        loses_everywhere<Host>("interrupt", I2cEngine::interrupt);
        // A START and a STOP forced into the address, inside its third bit, a one. In
        // controller mode the block releases nothing (19.5.1): the driver ends it.
        (void)open_slow_host<Host>();
        ends_ = 0;
        const bool begun = !Host::start(request<Host>(0x55, 1, 0));
        bool followed = Hand::sees_start() && wait([] { return Hand::clock_high(); }, for_ever);
        for (uint8_t i = 0; i < 2u; ++i) {
            followed = followed && Hand::falls();
        }
        followed = followed && wait([] { return Hand::clock_high(); }, for_ever);
        pause(in_cycles(ccr_mask / 8u));   // the block has sampled its one
        Hand::sda(false);
        pause(in_cycles(ccr_mask / 8u));
        Hand::sda(true);
        const Outcome o = outcome<Host>(!begun);
        bench.verdict("a START and a STOP inside the address: i2c_bus_error, and a STOP of the host's behind it",
                      followed && o.later(i2c_bus_error) && rests() && ends_ == 1u);
        (void)Host::recover();
        retime();
        bench.verdict("the next request goes", goes());
        quiet();
    }

    // =============================================================================
    // m, v, w - the same three on the engines
    // =============================================================================

    static void engined_shapes() {
        quiet();
        every_shape<DmaHost>("DMA", I2cEngine::dma);
        every_shape<DmaHost>("the interrupt on a host with engines", I2cEngine::interrupt);
        quiet();
    }
    static void engined_statuses() {
        quiet();
        answers<DmaHost>("DMA", I2cEngine::dma);
        quiet();
    }
    static void engined_arbitration() {
        quiet();
        loses_everywhere<DmaHost>("DMA", I2cEngine::dma);
        quiet();
    }

    // =============================================================================
    // g - addresses
    // =============================================================================

    /// What answered: nothing, the first own address, the second, the general call,
    /// or SMBus's.
    enum class Who : uint8_t { none, own, second, general, smb_host, smb_device };

    /// The addresses of seven bits a configuration answers, asked one by one from
    /// the wire and judged against `due`.
    template <typename Due>
    static bool answers_only(Due due) {
        bool ok = true;
        for (uint16_t a = 0; a < 128u; ++a) {
            const auto seven = static_cast<uint8_t>(a);
            Hand::start();
            const bool told_yes = Hand::address(seven, false);
            const bool match = S::flag(Flag::addressed);
            Who who = Who::none;
            if (match) {
                const uint32_t s2 = S::clear_addr();
                who = (s2 & Star2::dualf) != 0u     ? Who::second
                      : (s2 & Star2::gencall) != 0u ? Who::general
                                                    : Who::own;
                if constexpr (C::has_smbus) {
                    who = (s2 & Star2::smbhost) != 0u      ? Who::smb_host
                          : (s2 & Star2::smbdefault) != 0u ? Who::smb_device
                                                           : who;
                }
            }
            Hand::stop();
            const bool ends = S::flag(Flag::stopped);
            if (ends) {
                S::clear_stopf();
            }
            const Who want = due(seven);
            if (told_yes != match || who != want || ends != match || S::flag(Flag::stopped) || Hand::stuck) {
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
    static void addresses() {
        auto& bench = Desk::bench;
        quiet();
        raise_target({.own = 0x35});
        bench.verdict("the own address alone: 0x35 of 128",
                      answers_only([](uint8_t a) { return a == 0x35u ? Who::own : Who::none; }));
        (void)S::addresses({.own = 0x35, .second = 0x11, .general_call = true});
        bench.verdict("with a second one and the general call: three, each by its flag", answers_only([](uint8_t a) {
                          return a == 0x35u ? Who::own : a == 0x11u ? Who::second : a == 0u ? Who::general : Who::none;
                      }));
        // ACK clear answers nothing; whether ADDR rises all the same the manuals
        // leave open.
        (void)S::addresses({.own = 0x35});
        S::ack(false);
        Hand::start();
        const bool deaf = !Hand::address(0x35, false);
        const bool raised = S::flag(Flag::addressed);
        if (raised) {
            (void)S::clear_addr();
        }
        Hand::stop();
        if (S::flag(Flag::stopped)) {
            S::clear_stopf();
        }
        say("an address that matches with ACK clear ", raised ? "raises" : "does not raise", " ADDR");
        S::ack(true);
        bench.verdict("with ACK clear the own address is not acknowledged, and with it set again it is",
                      deaf && Hand::probe(0x35) && S::flag(Flag::addressed));

        // Ten bits: 11110xx0, then the low byte; a read repeats the START and the
        // header alone.
        raise_target({.own = 0x2A5, .ten_bit = true});
        Hand::start();
        const bool h1 = Hand::send(header(0x2A5, false));
        const bool early = S::flag(Flag::addressed);
        const bool h2 = Hand::send(0xA5);
        const bool matched = S::flag(Flag::addressed) && (S::clear_addr() & Star2::tra) == 0u;
        const bool acked = Hand::send(0xC3);
        const bool in = S::flag(Flag::received) && S::data() == 0xC3u;
        Hand::start();
        const bool h3 = Hand::send(header(0x2A5, true));
        const bool reads = S::flag(Flag::addressed) && (S::clear_addr() & Star2::tra) != 0u;
        const bool wants = appears(Flag::tx_empty);
        S::data(0x9E);
        const uint8_t out = Hand::receive(false);
        Hand::stop();
        const bool ended = S::flag(Flag::nacked);
        S::clear_errors(Flag::nacked);
        S::pe_cycle();
        bench.verdict("ten bits: header, second byte, a byte in; the header again, a byte out",
                      h1 && !early && h2 && matched && acked && in && h3 && reads && wants && out == 0x9Eu && ended);
        Hand::start();
        const bool other = Hand::send(header(0x0A5, false));
        Hand::stop();
        Hand::start();
        const bool near = Hand::send(header(0x2A5, false)) && Hand::send(0xA4);
        Hand::stop();
        bench.verdict("another header, another second byte: neither answered", !other && !near && !S::flag(Flag::addressed));
        quiet();
    }

    // =============================================================================
    // h - stretching
    // =============================================================================

    static bool low_for_long() {
        Hand::scl(true);
        pause(us(200));
        return !Hand::clock_high();
    }
    static bool rises() {
        return wait([] { return Hand::clock_high(); }, us(200));
    }
    static void stretching() {
        auto& bench = Desk::bench;
        quiet();
        // The target's stretches, seen by a hand that has let SCL go: ADDR standing,
        // DATAR empty, DATAR full with a byte behind it.
        raise_target({.own = here});
        Hand::start();
        const bool there = Hand::address(here, true);
        const bool at_match = S::flag(Flag::addressed) && low_for_long();
        (void)S::clear_addr();
        const bool wants = wait([] { return S::flag(Flag::tx_empty); }, us(200));
        const bool at_empty = low_for_long();
        S::data(0x6B);
        const bool goes_on = rises();
        pause(Hand::half);
        Hand::scl(false);   // the first bit is out: seven more and the answer
        uint8_t v = 0;      // bit seven of 0x6B
        pause(Hand::half);
        for (uint8_t i = 0; i < 7u; ++i) {
            v = static_cast<uint8_t>((v << 1) | (Hand::bit(true) ? 1u : 0u));
        }
        // Acknowledged with DATAR empty: BTF, and SCL held again (EVT3-2 to come).
        (void)Hand::bit(false);
        Hand::sda(true);
        const bool at_end = S::flag(Flag::byte_done) && low_for_long();
        S::data(0xD2);
        const bool on = rises();
        pause(Hand::half);
        Hand::scl(false);
        uint8_t w = 1;
        pause(Hand::half);
        for (uint8_t i = 0; i < 7u; ++i) {
            w = static_cast<uint8_t>((w << 1) | (Hand::bit(true) ? 1u : 0u));
        }
        (void)Hand::bit(true);
        Hand::stop();
        bench.verdict("a target holds SCL from the match until STAR2 is read, and then until DATAR is written",
                      there && at_match && wants && at_empty && goes_on && v == 0x6Bu);
        bench.verdict("and at the end of a byte with DATAR empty, BTF, until the next is written", at_end && on && w == 0xD2u);
        S::clear_errors(Flag::nacked);
        S::pe_cycle();
        Hand::start();
        (void)Hand::address(here, false);
        (void)S::clear_addr();
        const bool first = Hand::send(0x31);
        const bool second = Hand::send(0x72);
        const bool at_full = S::flag(Flag::byte_done) && low_for_long();
        const uint8_t one = S::data();
        const bool again = rises();
        Hand::scl(false);
        const uint8_t two = S::data();
        pause(Hand::half);
        Hand::stop();
        bench.verdict("a second byte behind an unread one holds SCL, BTF, and both arrive",
                      first && second && at_full && again && one == 0x31u && two == 0x72u);
        quiet();

        // The host waits as long as the wire is held, and holds it itself at SB, at
        // ADDR, while DATAR is empty and while BTF stands.
        raise(slowest);
        S::start();
        bool ok = appears(Flag::started) && low_for_long();
        S::data(address_byte(here, false));
        Hand::scl(false);
        pause(in_cycles(20u * ccr_mask));   // longer than the nine bits
        const bool waits = !S::flag(Flag::nacked | Flag::addressed);
        Hand::scl(true);
        const bool heard = Hand::hear(true) == std::optional<uint8_t>{address_byte(here, false)};
        bench.verdict("a host whose SCL another holds low waits, then goes on", ok && waits && heard);
        ok = appears(Flag::addressed) && low_for_long();
        (void)S::clear_addr();
        ok = ok && appears(Flag::tx_empty) && low_for_long();
        S::data(0x4E);
        ok = ok && Hand::hear(true) == std::optional<uint8_t>{0x4E} && appears(Flag::byte_done) && low_for_long();
        S::stop();
        bench.verdict("a host holds SCL at SB, at ADDR, while DATAR is empty and while BTF stands",
                      ok && next() == Next::stop && stop_sent());
        quiet();
    }

    // =============================================================================
    // i - no stretching
    // =============================================================================

    static void unstretched() {
        auto& bench = Desk::bench;
        quiet();
        const bool up = Client::init(Desk::clock, {.own = here}, {.no_stretch = true, .interrupts = false});
        Hand::start();
        const bool there = Hand::address(here, false);
        const bool stands = Client::addressed();
        Hand::scl(true);
        pause(us(50));
        const bool runs = Hand::clock_high();   // ADDR stands, SCL goes
        Hand::scl(false);
        S::pe_cycle();   // that rise was the first bit of no byte
        Hand::stop();
        bench.verdict("NOSTRETCH: ADDR stands and SCL is free", up && there && stands && runs);

        Hand::start();
        (void)Hand::address(here, false);
        (void)Client::answer_address();
        const bool one = Hand::send(0x15);
        const bool clean = !Client::overrun();
        (void)Hand::send(0x2A);
        const bool lost = Client::overrun() && Client::data_ready() && Client::take() == 0x15u;
        Hand::stop();
        Client::clear_overrun();
        bench.verdict("a second byte over an unread one: OVR, and the first is the one kept (19.5.4)",
                      one && clean && lost && !Client::overrun() && Client::stop_seen());
        Client::clear_stop();

        // A read whose byte is in DATAR before its first clock, and one whose second
        // is not: the first goes out again.
        Hand::start();
        (void)Hand::address(here, true);
        const bool wants = Client::answer_address() && wait([] { return Client::data_wanted(); }, us(200));
        Client::give(0x4D);
        const uint8_t loaded = Hand::receive(true);
        const bool in_time = !Client::overrun();
        const uint8_t twice = Hand::receive(false);
        Hand::stop();
        bench.verdict("a byte in DATAR in time goes out with no overrun; with none behind it, OVR and the same byte again",
                      wants && loaded == 0x4Du && in_time && Client::overrun() && twice == 0x4Du);
        quiet();
    }

    // =============================================================================
    // j - the client's events
    // =============================================================================

    using Event = WchI2cV1ClientEvent;
    static void log() { record(Client::service()); }
    static void log_errors() { record(Client::error_service()); }
    static void record(Event e) {
        if (e == Event::byte_received) {
            in_[taken_++ % room] = Client::take();
        } else if (e == Event::byte_wanted) {
            Client::give(byte(End::target, given_++));
        } else if (e == Event::nacked) {
            (void)Client::flush();
        } else if (e == Event::none) {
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
    static bool told(const std::array<Event, n>& due) {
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
        using E = Event;
        auto& bench = Desk::bench;
        quiet();
        event_ = log;
        error_ = log_errors;
        forget();
        const bool up = Client::init(Desk::clock, {.own = here, .second = 0x31, .general_call = true});
        Hand::start();
        (void)Hand::address(here, false);
        (void)Hand::send(0x11);
        (void)Hand::send(0x22);
        Hand::start();
        (void)Hand::address(here, true);
        const uint8_t a = Hand::receive(true);
        const uint8_t b = Hand::receive(false);
        Hand::stop();
        const bool bytes = in_[0] == 0x11u && in_[1] == 0x22u && a == byte(End::target, 0) && b == byte(End::target, 1);
        bench.verdict("write two, repeated START, read two: eight events in the wire's order",
                      up && bytes && !Hand::stuck && Client::host_reads() &&
                          told(std::array{E::addressed, E::byte_received, E::byte_received, E::addressed, E::byte_wanted,
                                          E::byte_wanted, E::byte_wanted, E::nacked}));
        // The byte asked for and never taken is gone: the next read starts anew.
        Hand::start();
        (void)Hand::address(here, true);
        const uint8_t c = Hand::receive(false);
        Hand::stop();
        bench.verdict("flush(): the byte the last read never took is not the next one's first",
                      c == byte(End::target, 0) && told(std::array{E::addressed, E::byte_wanted, E::byte_wanted, E::nacked}));
        const bool other = Hand::probe(nobody);
        Hand::start();
        const bool own = Hand::address(0x31, false);
        const bool second = Client::second_address_matched() && !Client::general_call_matched();
        Hand::stop();
        Hand::start();
        const bool all = Hand::address(0x00, false);
        const bool general = Client::general_call_matched() && !Client::second_address_matched();
        Hand::stop();
        bench.verdict("another's address gives it no event; its second one and the general call a match and a STOP each",
                      !other && own && second && all && general && !Client::host_reads() &&
                          told(std::array{E::addressed, E::stop, E::addressed, E::stop}));
        // The end of a write is told before the match of the next, and its last byte
        // before both, all found standing at once.
        {
            typename C::Guard guard;
            Hand::start();
            (void)Hand::address(here, false);
            (void)Client::answer_address();
            Hand::stop();
            Hand::start();
            (void)Hand::address(here, false);
        }
        Hand::stop();
        bench.verdict("a STOP and a match found together: the STOP is told first",
                      told(std::array{E::stop, E::addressed, E::stop}));
        {
            typename C::Guard guard;
            Hand::start();
            (void)Hand::address(here, false);
            (void)Client::answer_address();
            (void)Hand::send(0x3C);
            Hand::stop();
        }
        bench.verdict("a last byte and the STOP behind it found together: the byte is told first",
                      told(std::array{E::byte_received, E::stop}) && in_[0] == 0x3Cu);
        // A STOP in the middle of a byte: a bus error, and in target mode the block
        // lets the lines go (19.5.1).
        Hand::start();
        (void)Hand::address(here, false);
        (void)Hand::bit(false);
        (void)Hand::bit(false);
        Hand::stop();
        settle();
        bool broken = false;
        for (uint8_t i = 0; i < logged_ && i < story_.size(); ++i) {
            broken = broken || story_[i] == E::error;
        }
        forget();
        const bool again = Hand::probe(here);
        bench.verdict("a STOP after two bits of a byte is an error told, and the next match is clean",
                      broken && again && told(std::array{E::addressed, E::stop}));
        // Told to acknowledge nothing, it is absent.
        Client::acknowledge(false);
        const bool deaf = !Hand::probe(here);
        settle();
        forget();
        Client::acknowledge(true);
        bench.verdict("acknowledge(false) takes the address off the bus, acknowledge(true) puts it back",
                      deaf && Hand::probe(here) && told(std::array{E::addressed, E::stop}));
        polled_client();
        quiet();
    }
    /// The same target with its vectors down, by the verbs one by one.
    static void polled_client() {
        auto& bench = Desk::bench;
        quiet();
        entries_ = 0;
        const bool up = Client::init(Desk::clock, {.own = here}, {.interrupts = false});
        Hand::start();
        bool ok = up && Hand::address(here, false) && Client::addressed() && !Client::answer_address() && !Client::addressed();
        ok = ok && Hand::send(0x5C) && Client::data_ready() && Client::take() == 0x5Cu && !Client::data_ready();
        // ACK speaks of the next byte whole: this one is refused.
        Client::acknowledge(false);
        ok = ok && !Hand::send(0x5D) && Client::data_ready() && Client::take() == 0x5Du;
        Hand::stop();
        if (Client::stop_seen()) {
            Client::clear_stop();
        }
        Client::acknowledge(true);
        bench.verdict("polled: a match, a byte taken, a byte refused", ok);
        (void)Client::flush();
        Hand::start();
        ok = Hand::address(here, true) && Client::addressed() && Client::answer_address() &&
             wait([] { return Client::data_wanted(); }, us(200));
        Client::give(0x93);
        ok = ok && Hand::receive(true) == 0x93u && wait([] { return Client::data_wanted(); }, us(200));
        Client::give(0x47);
        ok = ok && Hand::receive(false) == 0x47u && Client::host_nacked();
        Hand::stop();
        Client::clear_nack();
        if (Client::stop_seen()) {
            Client::clear_stop();
        }
        (void)Client::flush();
        ok = ok && !Client::host_nacked() && (Client::flags() & ~Flag::tx_empty) == 0u;
        Hand::start();
        ok = ok && Hand::address(here, false);
        (void)Client::answer_address();
        Hand::stop();
        ok = ok && Client::stop_seen();
        Client::clear_stop();
        bench.verdict("polled: two bytes given, the refusal, a STOP, and no vector entered",
                      ok && !Client::stop_seen() && entries_ == 0u);
    }

    // =============================================================================
    // k - a wire somebody holds
    // =============================================================================

    /// The hand as a target left inside a byte: it holds SDA and lets it go in the low
    /// half of SCL's pulse `to_go_`. It looks from inside the half bits that free_wire()
    /// asks for, this being the wait it is given.
    static bool hand_waits(uint32_t micros, bool) {
        pause(us(micros));
        if (to_go_ != 0u && !Hand::clock_high()) {
            to_go_ = static_cast<uint8_t>(to_go_ - 1u);
            if (to_go_ == 0u) {
                Hand::sda(true);
            }
        }
        return true;
    }
    static bool pulses_counted() {
        using Wire = WchI2cV1Wire<C, Desk::bus, Desk::pins>;
        bool ok = true;
        for (uint8_t n = 1; n <= 9u; ++n) {
            Hand::sda(false);
            settle();
            to_go_ = n;
            C::template let_go<Desk::pins.scl>();
            C::template let_go<Desk::pins.sda>();
            const uint8_t pulses = Wire::free_wire(hand_waits);
            C::template drive<Desk::pins.scl>();
            C::template drive<Desk::pins.sda>();
            if (pulses != n || to_go_ != 0u || !Hand::free()) {
                say("let go in pulse ", n, ": ", pulses, " pulses");
                ok = false;
            }
            to_go_ = 0;
            Hand::sda(true);
            settle();
        }
        (void)Host::unstick();   // the flags of what the block saw
        return ok;
    }

    static void held_wire() {
        auto& bench = Desk::bench;
        quiet();
        const bool up = open_host<Host>();
        const auto ask = [] { return does<Host>(request<Host>(nobody, 1, 0)); };
        bench.verdict("a free wire: the request goes", up && goes());

        for (const bool clock : {true, false}) {
            clock ? Hand::scl(false) : Hand::sda(false);
            settle();
            const bool held = ask().refused(i2c_line_held) && !S::starting() && !Host::busy();
            const bool still = Host::recover() && ask().refused(i2c_line_held);   // recover() mends no wire
            clock ? Hand::scl(true) : Hand::sda(true);
            settle();
            (void)Host::recover();
            bench.verdict(clock ? "SCL" : "SDA",
                          " held low: i2c_line_held at once, before and after recover(); let go, the request goes",
                          held && still && goes());
        }

        // Down and back with no STOP: BUSY stands over a wire at rest (19.12.1).
        Hand::start();
        Hand::sda(true);
        pause(Hand::half);
        Hand::scl(true);
        settle();
        const uint16_t before = Host::unwedges();
        const bool stands = S::busy();
        const bool went = goes();
        const auto cleared = static_cast<uint16_t>(Host::unwedges() - before);
        const bool none = goes() && Host::unwedges() == static_cast<uint16_t>(before + cleared);
        bench.verdict("BUSY over a wire at rest: start() clears it once and the request goes",
                      stands && went && cleared == 1u && none);
        // A START and a STOP of another's: the target's half of the block, which no
        // address of its own has, tells nothing that stays.
        (void)Hand::probe(nobody);
        settle();
        bench.verdict("another's tenure, over: no flag of it holds the event vector", goes() && rests());

        // unstick(): nothing to do, the clock held, the data held for good.
        const bool nothing = Host::unstick() == 0u;
        Hand::scl(false);
        const uint8_t clock = Host::unstick();
        Hand::scl(true);
        Hand::sda(false);
        const uint8_t data = Host::unstick();
        Hand::sda(true);
        settle();
        bench.verdict("unstick(): 0 on a free wire, i2c_unstick_clock_held, i2c_unstick_short",
                      nothing && clock == i2c_unstick_clock_held && data == i2c_unstick_short);
        bench.verdict("a target that lets go in pulse 1 to 9: so many pulses, a STOP, and the wire free", pulses_counted());
        bench.verdict("no flag of what it did stands, the errors armed", !S::flag(Flag::stopped | S::errors) && only_errors_armed());
        (void)Host::recover();
        bench.verdict("the pads are the block's again after it", goes());

        // recover() out of a tenure the wire has frozen.
        ends_ = 0;
        const bool begun = !Host::start(request<Host>(nobody, 1, 0));
        Hand::scl(false);
        pause(us(300));
        const bool frozen = ends_ == 0u && Host::busy();
        const bool out = Host::recover() && !Host::busy();
        Hand::scl(true);
        settle();
        const bool silent = ends_ == 0u;
        bench.verdict("recover() drops a tenure SCL has frozen, tells nothing, and the next request goes",
                      begun && frozen && out && silent && goes());
        quiet();
    }

    // =============================================================================
    // l - a STOP the wire holds back
    // =============================================================================
    // A tenure is over when its STOP is asked for, and the STOP is on the wire when
    // SCL has risen: a target that keeps SCL low holds it back, and CTLR1 may not be
    // written meanwhile (19.12.1).

    /// A write of one byte to the hand, which keeps SCL low behind its last
    /// acknowledge: whether the request ended with its STOP still standing.
    static bool stop_stands() {
        ends_ = 0;
        const bool begun = !Host::start(request<Host>(here, 1, 0));
        const bool followed = Hand::sees_start() && Hand::hear(true).has_value() && Hand::hear(true).has_value();
        Hand::scl(false);
        const Outcome o = outcome<Host>(!begun);
        pause(us(300));
        return followed && o.later(i2c_ok) && !Host::busy() && S::stopping();
    }
    static void held_stop() {
        auto& bench = Desk::bench;
        quiet();
        (void)open_slow_host<Host>();
        const bool stands = stop_stands();
        const uint32_t hz = Desk::Clock::hz;
        const bool busy = Host::prepare(hz) == ClockReady::busy;
        const uint32_t t0 = Desk::cycles();
        const Outcome o = does<Host>(request<Host>(nobody, 1, 0));
        const uint32_t took = Desk::cycles() - t0;
        const bool untouched = S::stopping() && !S::starting();
        Hand::scl(true);
        const bool leaves = stop_sent() && Hand::free();
        bench.verdict("a STOP the wire holds back: prepare() busy, start() i2c_timeout with nothing written",
                      stands && busy && o.refused(i2c_timeout) && untouched);
        (void)bench.at_least("start() waited its 5 ms for it, us", took / us(1), 5'000u);
        bench.verdict("SCL let go, the STOP goes out and the next request goes",
                      leaves && Host::prepare(hz) == ClockReady::ready && goes());
        // A crystal's fall in that state: the block is taken back, nobody is owed an
        // answer.
        const bool again = stop_stands();
        ends_ = 0;
        const bool over = Host::fail_over(hz) && !Host::clock_lost() && ends_ == 0u && !S::stopping() && !Host::busy();
        Hand::scl(true);
        settle();
        bench.verdict("fail_over() there takes the block back and tells of no transfer lost", again && over);
        bench.verdict("and the next request goes", goes());
        quiet();
    }

    // =============================================================================
    // n - SMBus
    // =============================================================================

    static void smbus() {
        auto& bench = Desk::bench;
        quiet();
        if constexpr (!C::has_smbus) {
            bench.skip("no SMBus in this part's block");
        } else {
            // SCL low for 25 ms (19.12.6, TIMEOUT). The block may count whole
            // milliseconds, one short at the least; SMBus itself has a device detect it
            // by 35.
            raise_target({.own = here});
            S::smbus(true);
            const uint32_t t0 = Desk::cycles();
            Hand::scl(false);
            const bool came = wait([] { return S::flag(Regs::Star1::timeout); }, us(100'000));
            const uint32_t took = Desk::cycles() - t0;
            (void)bench.within("SCL held low by another: TIMEOUT", took / us(1), 24'000u, 35'000u, "us");
            Hand::stop();
            S::clear_errors(S::errors);
            bench.verdict("clear_errors() takes it down", came && !S::flag(Regs::Star1::timeout));

            // The addresses its enables answer beside the own one.
            const auto also = [](uint8_t which, Who as) {
                return answers_only([which, as](uint8_t a) { return a == here ? Who::own : a == which ? as : Who::none; });
            };
            raise_target({.own = here});
            S::smbus(true);
            S::arp(true);
            const bool device = also(0x61, Who::smb_device);
            S::smbus(true, true);
            const bool host = also(0x08, Who::smb_host);
            bench.verdict("ENARP answers 0x61 as a device and 0x08 as the host, each alone", device && host);
            quiet();

            // A host in SMBus mode whose target keeps SCL low past the time-out: the
            // hardware sends the STOP.
            bool ok = open_host<Host>();
            S::smbus(true);
            ends_ = 0;
            ok = ok && !Host::start(request<Host>(nobody, 1, 0)) && Hand::sees_start();
            Hand::scl(false);
            const Outcome o = outcome<Host>(!ok);
            Hand::scl(true);
            bench.verdict("a tenure held past the time-out: i2c_bus_error, and a STOP the hardware sends",
                          o.later(i2c_bus_error) && !Host::busy() && rests());
            (void)Host::recover();
            bench.verdict("after recover() the next request goes", goes());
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

    /// The target written three bytes and a fourth, `off` away from the checksum of
    /// the address and the three: whether PECERR said so.
    static bool checked(uint8_t off, bool& refused) {
        uint8_t sum = crc(0, address_byte(here, false));
        Hand::start();
        bool ok = Hand::address(here, false);
        (void)S::clear_addr();
        for (uint8_t i = 0; i < 3u; ++i) {
            const uint8_t v = byte(End::host, i);
            sum = crc(sum, v);
            ok = ok && Hand::send(v) && appears(Flag::received) && S::data() == v;
        }
        const bool same = S::pec_value() == sum;
        S::pec_next(true);
        refused = !Hand::send(static_cast<uint8_t>(sum ^ off));
        const bool error = S::flag(Flag::pec_error);
        Hand::stop();
        S::clear_errors(S::errors);
        S::pe_cycle();
        ok_ = ok_ && ok && same && !Hand::stuck;
        return error;
    }
    static void checksum() {
        auto& bench = Desk::bench;
        quiet();
        raise_target({.own = here});
        S::pec(true);
        bool refused = false;
        ok_ = true;
        const bool good = !checked(0x00, refused) && !refused;
        bench.verdict("written: the block's sum is x8 + x2 + x + 1 of the address and three bytes, and its byte is accepted",
                      ok_ && good);
        const bool bad = checked(0x10, refused) && refused;
        bench.verdict("written: one bit wrong is PECERR, and a refusal", ok_ && bad);
        // The target as the transmitter: PEC asked for behind the third byte.
        uint8_t sum = crc(0, address_byte(here, true));
        Hand::start();
        bool ok = Hand::address(here, true);
        (void)S::clear_addr();
        for (uint8_t i = 0; i < 3u; ++i) {
            const uint8_t v = byte(End::target, i);
            sum = crc(sum, v);
            ok = ok && appears(Flag::tx_empty);
            S::data(v);
            if (i == 2u) {
                ok = ok && appears(Flag::tx_empty);
                S::pec_next(true);
            }
            ok = ok && Hand::receive(true) == v;
        }
        const uint8_t fourth = Hand::receive(false);
        Hand::stop();
        say("the fourth byte read ", hex(fourth), " for ", hex(sum));
        bench.verdict("read: behind the last byte the block sends the sum", ok && fourth == sum);
        quiet();
    }

    // =============================================================================
    // p - the host's lives
    // =============================================================================

    static bool holds(const Timing& t) {
        auto& r = S::regs();
        bool ok = (r.CTLR2 & Ctlr2::freq) == t.freq_mhz && r.CKCFGR == t.ckcfgr;
        if constexpr (C::limits.rise_time) {
            ok = ok && r.RTR == t.trise;
        }
        return ok;
    }
    static bool same(const Timing& a, const Timing& b) {
        return a.freq_mhz == b.freq_mhz && a.trise == b.trise && a.ckcfgr == b.ckcfgr;
    }
    static constexpr std::optional<Timing> solved(uint32_t core, Speed s, WchI2cV1Duty d = WchI2cV1Duty::ratio_2,
                                                  uint16_t rise = 0) {
        return S::solve(C::template bus_hz_at<Desk::bus>(core), s, d, rise);
    }
    static constexpr uint32_t too_slow = C::limits.min_hz / 2u;   ///< a core rate with no speed on any part
    static_assert(!solved(too_slow, Speed::standard_100k));

    static void host_lives() {
        auto& bench = Desk::bench;
        quiet();
        constexpr uint32_t hz = Desk::Clock::hz;
        constexpr uint32_t half = hz / 2u;
        bool up = open_host<Host>();
        bool table = Host::reference_hz() == bus_hz;
        for (const Speed s : {Speed::standard_100k, Speed::fast_400k}) {
            const auto t = solved(hz, s);
            table = table && Host::speed_ok(s) == t.has_value() &&
                    (!t || (same(*t, Host::timing_of(s)) && Host::scl_hz(s) <= wch_i2c_v1_speed_hz(s) &&
                            Host::scl_hz(s) == wch_i2c_v1_scl_hz(bus_hz, *t)));
        }
        bench.verdict("init(): both speeds solved for the bus clock, 100 kHz in the registers, the errors armed",
                      up && table && holds(Host::timing_of(Speed::standard_100k)) && S::enabled() && only_errors_armed());
        bool own = Host::init(Desk::clock, WchI2cV1Duty::ratio_16_9) &&
                   same(Host::timing_of(Speed::fast_400k), *solved(hz, Speed::fast_400k, WchI2cV1Duty::ratio_16_9));
        if constexpr (C::limits.rise_time) {
            own = own && Host::init(Desk::clock, WchI2cV1Duty::ratio_2, 500) &&
                  same(Host::timing_of(Speed::standard_100k), *solved(hz, Speed::standard_100k, WchI2cV1Duty::ratio_2, 500)) &&
                  holds(Host::timing_of(Speed::standard_100k)) && !Host::init(Desk::clock, WchI2cV1Duty::ratio_2, 65'000) &&
                  !S::bus_clock();
        }
        bench.verdict("init() takes the shape of fast mode, and the wire's rise where the part has its register", own);

        // The next speed's registers are written once, and stay.
        up = open_host<Host>();
        (void)does<Host>(request<Host>(nobody, 0, 0, I2cEngine::interrupt, Speed::fast_400k));
        const bool fast = stop_sent() && holds(Host::timing_of(Speed::fast_400k));
        (void)Host::recover();
        const bool still = holds(Host::timing_of(Speed::fast_400k)) && S::enabled() && only_errors_armed();
        (void)does<Host>(request<Host>(nobody, 0, 0));
        bench.verdict("each request runs at its own speed's registers, recover() keeping the ones in force",
                      up && fast && still && holds(Host::timing_of(Speed::standard_100k)));
        // The clock's verbs, with the clock standing still: what they write.
        (void)stop_sent();
        const bool ready = Host::prepare(hz) == ClockReady::ready;
        ends_ = 0;
        (void)Host::start(request<Host>(nobody, 1, 0));
        Hand::scl(false);
        const bool busy = Host::prepare(hz) == ClockReady::busy;
        const bool cut = Host::fail_over(hz) && !Host::busy() && Host::clock_lost() && !Host::clock_lost() && ends_ == 0u &&
                         only_errors_armed();
        Hand::scl(true);
        settle();
        const bool untouched = Host::fail_over(hz) && !Host::clock_lost();
        bench.verdict("prepare(): ready at rest and busy in a tenure; fail_over() cuts it, told once",
                      ready && busy && cut && untouched);
        Host::commit(half);
        const auto at_half = solved(half, Speed::standard_100k);
        bench.verdict("commit(): both speeds solved for the new rate, the one in force written",
                      Host::reference_hz() == C::template bus_hz_at<Desk::bus>(half) &&
                          Host::speed_ok(Speed::standard_100k) == at_half.has_value() &&
                          (!at_half || (holds(*at_half) && same(Host::timing_of(Speed::standard_100k), *at_half))) &&
                          S::enabled() && Host::serves(half));
        // A rate too slow for any speed: the registers keep their row.
        const uint32_t row = S::regs().CKCFGR;
        Host::commit(too_slow);
        const bool kept = !Host::speed_ok(Speed::standard_100k) && !Host::speed_ok(Speed::fast_400k) &&
                          S::regs().CKCFGR == row && does<Host>(request<Host>(nobody, 1, 0)).refused(i2c_rejected) &&
                          Host::serves(too_slow) == !C::refuses_rate;
        bench.verdict("commit() to a rate with no speed: the registers kept, a request i2c_rejected", kept);
        Host::commit(hz);
        bench.verdict("and back: the next request goes", goes());
        Host::release();
        settle();
        bench.verdict("release(): the gate closed, the wires free", !S::bus_clock() && Hand::free());
        const uint32_t reference = Host::reference_hz();
        Host::commit(half);
        bench.verdict("a released host is ready for any clock and follows none",
                      Host::prepare(half) == ClockReady::ready && Host::fail_over(half) && !S::bus_clock() &&
                          Host::reference_hz() == reference && !Host::clock_lost());
        (void)open_host<Host>();
        bench.verdict("a second init() finds a clean block", goes());
        quiet();
    }

    // =============================================================================
    // q - the client's lives
    // =============================================================================

    static void client_lives() {
        auto& bench = Desk::bench;
        quiet();
        constexpr uint32_t hz = Desk::Clock::hz;
        constexpr uint32_t half = hz / 2u;
        const uint32_t freq = standard.freq_mhz;
        const uint32_t armed = freq | Enable::event | Enable::buffer | Enable::error;
        const auto c2 = [] { return static_cast<uint32_t>(S::regs().CTLR2); };
        const auto acks = [] { return (S::regs().CTLR1 & Ctlr1::ack) != 0u; };
        bool up = open_host<Host>() && goes();   // a host the block was, never released
        up = Client::init(Desk::clock, {.own = here}) && up;
        bench.verdict("a client's init(): FREQ, the three interrupts, ACK",
                      up && c2() == armed && acks() && S::enabled() && Client::serves(hz) &&
                          Client::serves(too_slow) == !C::refuses_rate);
        // The host of the same instance is not running, and touches nothing.
        const uint32_t reference = Host::reference_hz();
        Host::commit(half);
        bench.verdict("the host of a client's instance leaves the block to it",
                      Host::prepare(half) == ClockReady::ready && Host::fail_over(half) && c2() == armed && acks() &&
                          Host::reference_hz() == reference && !Host::clock_lost());
        S::control2(standard.freq_mhz, 0u);
        Hand::start();
        (void)Hand::address(here, false);
        const bool held = Client::prepare(half) == ClockReady::ready;
        Client::commit(half);
        const auto at_half = solved(half, Speed::standard_100k);
        const uint32_t freq_half = at_half ? at_half->freq_mhz : freq;
        const bool written = c2() == freq_half && S::enabled() && Client::addressed();
        Client::commit(too_slow);
        const bool refused = c2() == freq_half;
        Client::commit(hz);
        (void)Client::answer_address();
        const bool byte_in = Hand::send(0x4B) && Client::data_ready() && Client::take() == 0x4Bu;
        Hand::stop();
        bench.verdict("commit() in a tenure: FREQ alone, the match and the bytes kept",
                      held && written && refused && c2() == freq && byte_in && Client::stop_seen());
        Client::clear_stop();
        S::pe_cycle();
        bench.verdict("a PE cycle leaves the address answered", Hand::probe(here));
        Client::release();
        settle();
        Client::commit(half);
        bench.verdict("release(): the gate closed, the wires free, nobody at the address, no clock followed",
                      !S::bus_clock() && Hand::free() && !Hand::probe(here));
        bench.verdict("a client's init() refuses an address of eight bits, its gate closed",
                      !Client::init(Desk::clock, {.own = 0x80}) && !S::bus_clock());
        // The host behind a client that was never released.
        up = Client::init(Desk::clock, {.own = here}) && open_host<Host>();
        bench.verdict("a host's init() over a client's block starts clean", up && !S::holds_target() && !acks() && goes());
        quiet();
    }

    // =============================================================================
    // r - the channels
    // =============================================================================

    static void channels() {
        auto& bench = Desk::bench;
        quiet();
        if constexpr (!engines) {
            bench.skip("no DMA engine on this desk");
        } else {
            if constexpr (requires { Desk::nowhere(); }) {
                // A transfer error of the DMA in a tenure: one answer, a STOP, and the wire
                // free with no help, whichever way the bytes went. A read's byte under way
                // is refused, so its target has SDA no more.
                for (const bool source : {true, false}) {
                    (void)open_slow_host<DmaHost>();
                    auto r = request<DmaHost>(here, source ? 4 : 0, source ? 0 : 4, I2cEngine::dma);
                    if (source) {
                        r.tx = lend<Lease::reply>(Desk::nowhere());
                    } else {
                        r.rx = lend<Lease::reply>(const_cast<uint8_t*>(Desk::nowhere()));
                    }
                    ends_ = 0;
                    const bool at_once = DmaHost::start(r);
                    Tenure t;
                    t.f = plays(0, r.rx_len);   // the first byte written never comes
                    t.o = outcome<DmaHost>(at_once);
                    say(source ? "a write" : "a read", ": heard ", t.f.heard, ", gave ", t.f.given, ", a STOP ", t.f.stop,
                        ", the wire ", Hand::free() ? "free" : "held");
                    bench.verdict(source ? "a write the channel cannot read" : "a read the channel cannot store",
                                  ": i2c_dma_fault, told once",
                                  t.o.later(wch_i2c_v1_dma_fault) && !DmaHost::busy() && t.f.stop && rests());
                    bench.verdict("the next request is exact", exact<DmaHost>(4, 4, I2cEngine::dma));
                    quiet();
                }
            } else {
                bench.skip("this desk names no address its engines cannot reach");
            }
            if constexpr (requires { Desk::across(); }) {
                (void)open_slow_host<DmaHost>();
                auto r = request<DmaHost>(here, 5, 0, I2cEngine::dma);
                const uint8_t* const run = Desk::across() - 2;
                r.tx = lend<Lease::reply>(run);
                const Tenure t = meets<DmaHost>(r);
                bool ok = t.o.later(i2c_ok) && t.f.heard == 5u && t.f.stop && rests();
                for (uint8_t i = 0; i < 5u; ++i) {
                    ok = ok && t.f.in[i] == run[i];
                }
                bench.verdict("a run across 64 KB, which the engine refuses: the event vector carries it", ok);
            } else {
                bench.skip("no run its engines refuse on this desk");
            }
        }
        quiet();
    }

    // =============================================================================
    // Two instances
    // =============================================================================

    /// The second instance's types; asked for only where the desk names one.
    template <typename D = Desk>
    struct Pair {
        using I = WchI2cV1<C, D::other>;
        using Far = WchI2cV1Client<C, D::other, D::other_pins>;
        using Rival = WchI2cV1Host<C, D::other, D::other_pins>;
    };

    static constexpr uint8_t most = 255;
    struct Ear {
        std::array<uint8_t, most> in{};
        uint8_t heard = 0;
        uint8_t given = 0;
        uint8_t matches = 0;
        uint8_t reads = 0;
        uint8_t nacks = 0;   ///< the end of a read
        uint8_t stops = 0;   ///< the end of a write
        uint8_t errors = 0;
    };
    static Ear& ear() {
        static Ear e;
        return e;
    }
    static void hush() {
        typename C::Guard guard;
        ear() = {};
    }
    static void heard(Event e) {
        using Far = typename Pair<>::Far;
        Ear& h = ear();
        switch (e) {
            case Event::addressed:
                ++h.matches;
                h.reads = static_cast<uint8_t>(h.reads + (Far::host_reads() ? 1u : 0u));
                break;
            case Event::byte_received: h.in[h.heard++ % most] = Far::take(); break;
            case Event::byte_wanted: Far::give(byte(End::target, h.given++)); break;
            case Event::nacked:
                ++h.nacks;
                (void)Far::flush();
                break;
            case Event::stop: ++h.stops; break;
            case Event::error: ++h.errors; break;
            default: break;
        }
    }
    static bool open_ear() {
        using Far = typename Pair<>::Far;
        other_event_ = [] { heard(Far::service()); };
        other_error_ = [] { heard(Far::error_service()); };
        hush();
        return Far::init(Desk::clock, {.own = here});
    }
    static bool over() {
        return wait([] {
            typename C::Guard guard;
            return ear().stops + ear().nacks != 0u;
        }, for_ever);
    }

    template <typename Task>
    static void pair_run(const char* title, I2cEngine engine, Speed speed) {
        static constexpr std::array<Shape, 14> of_two{{{0, 0}, {1, 0}, {2, 0}, {3, 0}, {17, 0}, {40, 0}, {0, 1}, {0, 2}, {0, 3},
                                                       {0, 16}, {1, 1}, {1, 2}, {2, 3}, {40, 40}}};
        bool ok = open_ear() && open_host<Task>();
        for (const Shape& s : of_two) {
            hush();
            entries_ = 0;
            const Outcome o = does<Task>(request<Task>(here, s.tx, s.rx, engine, speed));
            const bool closed = over() && stop_sent();
            const Ear& e = ear();
            bool bytes = e.heard == s.tx && read_all(s.rx);
            for (uint8_t i = 0; bytes && i < s.tx; ++i) {
                bytes = e.in[i] == byte(End::host, i);
            }
            const bool turns = s.tx != 0u && s.rx != 0u;
            if (!o.later(i2c_ok) || !closed || !bytes || e.matches != (turns ? 2u : 1u) || e.reads != (s.rx != 0u ? 1u : 0u) ||
                e.nacks != e.reads || e.stops != 1u - e.reads || e.errors != 0u || !only_errors_armed() || !Task::lines_high()) {
                say("write ", s.tx, " read ", s.rx, ": heard ", e.heard, " matches ", e.matches, " reads ", e.reads, " stops ",
                    e.stops, " nacks ", e.nacks, " errors ", e.errors);
                differs("  the host", o);
                ok = false;
            }
            if (s.tx == 40u) {
                say(title, ", write ", s.tx, " read ", s.rx, ": ", entries_, " entries of both ends");
            }
        }
        Desk::bench.verdict(title, ": every length, both ways, each byte exact and one end", ok);
        // release() waits for the STOP it finds on its way.
        hush();
        ok = does<Task>(request<Task>(here, 2, 0, engine, speed)).later(i2c_ok);
        Task::release();
        Desk::bench.verdict(title, ": release() right behind a request leaves its STOP on the wire",
                            ok && over() && ear().stops == 1u);
    }
    static void pair_shapes() {
        quiet();
        Hand::let_go();
        pair_run<Host>("100 kHz, interrupt", I2cEngine::interrupt, Speed::standard_100k);
        pair_run<Host>("400 kHz, interrupt", I2cEngine::interrupt, Speed::fast_400k);
        if constexpr (engines) {
            pair_run<DmaHost>("100 kHz, DMA", I2cEngine::dma, Speed::standard_100k);
            pair_run<DmaHost>("400 kHz, DMA", I2cEngine::dma, Speed::fast_400k);
        } else {
            Desk::bench.skip("no DMA engine on this desk");
        }
        quiet();
    }

    /// One address, sent by whichever block has the bus, one step a call.
    struct Racer {
        bool done = false;
        bool lost = false;
        bool refused = false;
    };
    template <typename I>
    static void race(Racer& r, uint8_t to) {
        if (r.done) {
            return;
        }
        const uint32_t s1 = I::status1();
        if ((s1 & Flag::arb_lost) != 0u) {
            I::clear_errors(Flag::arb_lost);
            r.done = r.lost = true;
        } else if ((s1 & Flag::nacked) != 0u) {
            I::clear_errors(Flag::nacked);
            I::stop();
            r.done = r.refused = true;
        } else if ((s1 & Flag::started) != 0u) {
            I::data(address_byte(to, false));
        }
    }
    static void rivals() {
        using I = typename Pair<>::I;
        auto& bench = Desk::bench;
        quiet();
        Hand::let_go();
        // Another's tenure on the wire: a clock of 25 us a half, which moves within
        // any look of a hundred, the seventeen halves of an address longer than it.
        const bool up = open_host<Host>();
        raise_of<I, Desk::other_pins>(with_half(ticks_of(25)));
        I::start();
        bool ok = up && wait([] { return I::flag(Flag::started); }, for_ever);
        I::data(address_byte(nobody, false));
        const uint16_t unwedged = Host::unwedges();
        const Outcome o = does<Host>(request<Host>(nobody, 1, 0));
        const bool untouched = !S::starting() && Host::unwedges() == unwedged;
        ok = ok && wait([] { return I::flag(Flag::nacked); }, for_ever);
        I::clear_errors(Flag::nacked);
        I::stop();
        ok = ok && wait([] { return !I::stopping() && !I::busy() && !S::busy(); }, for_ever);
        bench.verdict("another's tenure on the wire: i2c_bus_busy with nothing written, and after its STOP the request goes",
                      ok && o.refused(i2c_bus_busy) && untouched && goes());
        // Both blocks told to START one store after the other. Two stores close
        // enough both reach the wire, and the address decides; further apart, the
        // second waits for the first one's STOP.
        quiet();
        Hand::let_go();
        raise(standard);
        raise_of<I, Desk::other_pins>(standard);
        uint8_t met = 0;
        ok = true;
        for (uint8_t i = 0; i < 8u && ok; ++i) {
            const bool first_wins = (i & 1u) != 0u;
            const uint8_t mine = first_wins ? 0x12 : 0x52;
            const uint8_t its = first_wins ? 0x52 : 0x12;
            Racer h;
            Racer p;
            const uint32_t word = Ctlr1::pe | Ctlr1::start;
            {
                typename C::Guard guard;
                S::regs().CTLR1 = word;
                I::regs().CTLR1 = word;
            }
            ok = wait([&] {
                race<S>(h, mine);
                race<I>(p, its);
                return h.done && p.done;
            }, for_ever) && wait([] { return !S::busy() && !I::busy() && !S::stopping() && !I::stopping(); }, for_ever);
            const bool fought = h.lost != p.lost;
            met = static_cast<uint8_t>(met + (fought ? 1u : 0u));
            ok = ok && !S::starting() && !I::starting() && (fought ? h.refused == first_wins : h.refused && p.refused);
        }
        say(met, " of 8 pairs of STARTs met on the wire");
        bench.verdict("two STARTs at once: the lower address goes to its end, the other block loses and lets go", ok);

        // A target left in a zero holds SDA: the pulses are the bits up to its next
        // one, or up to the ninth. 0x05 has ones inside: the STOP comes there with a
        // zero behind it, which no clock may bring out.
        bool freed = true;
        for (uint8_t round = 0; round < 16u; ++round) {
            const uint8_t v = round < 8u ? 0x00 : 0x05;
            const auto clocked = static_cast<uint8_t>(round % 8u + 1u);
            if (((v >> (8u - clocked)) & 1u) != 0u) {
                continue;   // a one: nothing is held
            }
            quiet();
            Hand::let_go();
            raise_of<I, Desk::other_pins>(standard);
            (void)I::addresses({.own = here});
            I::ack(true);
            // The controller is the first instance's pads by hand: a frame up to bit
            // `clocked`, and it is gone.
            abandons(v, clocked);
            (void)open_host<Host>();
            const bool low = !Host::lines_high();
            const uint8_t pulses = Host::unstick();
            const bool high = Host::lines_high();   // before recover(), which mends no wire
            (void)Host::recover();
            if (!low || pulses != i2c_clocks_to_free(v, clocked) || !high || !goes()) {
                say("byte ", v, " left in bit ", clocked, ": held ", low, ", pulses ", pulses, ", free ", high);
                freed = false;
            }
        }
        bench.verdict("a target left in each zero of 0x00 and of 0x05 lets SDA go at its next one or the ninth", freed);
        quiet();
    }
    static constexpr FarPins near_pins{Desk::pins.scl, Desk::pins.sda, 0};
    static void abandons(uint8_t v, uint8_t clocked) {
        using I = typename Pair<>::I;
        using Near = I2cHand<Tools, FarPads, near_pins, Desk::Pull::up>;
        Near::take();
        Near::start();
        (void)Near::address(here, true);
        (void)I::clear_addr();
        (void)wait([] { return I::flag(Flag::tx_empty); }, for_ever);
        I::data(v);
        for (uint8_t i = 1; i < clocked; ++i) {
            (void)Near::bit(true);
        }
        Near::sda(true);
        Near::raise();
        pause(Near::half);
        Near::let_go();
    }

    /// The manual's own order, the repeated START behind BTF, by the resource's
    /// verbs: on some parts the target loses its last byte (the driver's opening
    /// comment). It is printed, and what the driver does instead is judged by s.
    static void late_restart() {
        auto& bench = Desk::bench;
        quiet();
        Hand::let_go();
        bool ends_all = open_ear();
        raise(standard);
        uint8_t lost = 0;
        uint8_t rounds = 0;
        for (uint8_t tx = 1; tx <= 4u; ++tx) {
            for (uint8_t round = 0; round < 4u; ++round) {
                hush();
                S::start();
                bool ok = appears(Flag::started);
                S::data(address_byte(here, false));
                ok = ok && appears(Flag::addressed);
                (void)S::clear_addr();
                for (uint8_t i = 0; ok && i < tx; ++i) {
                    ok = appears(Flag::tx_empty);
                    S::data(byte(End::host, i));
                }
                ok = ok && appears(Flag::byte_done);
                S::start();
                ok = ok && appears(Flag::started);
                S::ack(false);
                (void)S::status1();
                S::data(address_byte(here, true));
                ok = ok && appears(Flag::addressed);
                (void)S::clear_addr();
                S::stop();
                ok = ok && appears(Flag::received);
                (void)S::data();
                ends_all = ends_all && ok && stop_sent() && over();
                ++rounds;
                lost = static_cast<uint8_t>(lost + (ear().heard < tx ? 1u : 0u));
            }
        }
        say("a START asked for behind BTF: the target lost its last byte in ", lost, " of ", rounds, " tenures");
        bench.verdict("each of those tenures reached its STOP", ends_all);
        quiet();
    }

    // ---- the state ------------------------------------------------------------------------

    static inline Vector event_ = nullptr;
    static inline Vector error_ = nullptr;
    static inline Vector other_event_ = nullptr;
    static inline Vector other_error_ = nullptr;
    static inline volatile uint8_t ends_ = 0;
    static inline uint8_t to_go_ = 0;
    static inline volatile uint32_t entries_ = 0;
    static inline std::array<uint8_t, room> out_{};
    static inline std::array<uint8_t, room> in_{};
    static inline std::array<Event, 12> story_{};
    static inline volatile uint8_t logged_ = 0;
    static inline uint8_t given_ = 0;
    static inline uint8_t taken_ = 0;
    static inline bool ok_ = false;
    static inline bool engined_ = false;   ///< a host with engines has been up since quiet()
};

} // namespace brio
