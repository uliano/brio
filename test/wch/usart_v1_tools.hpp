/*
 * usart_v1_tools.hpp
 *
 * The instruments of the suite of WCH's USART, version 1
 * (test/wch/usart_v1_suite.hpp): the instance brought up by its registers'
 * verbs, a frame sent round the loop with the flags it came with, a frame made
 * on a pad by the program's own hand and one read off a pad by it, the instant
 * a flag rose, and a stream through the transport. The suite takes them as a
 * private base, over the same desk.
 *
 * Everything here runs in a letter, in the main context.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <array>
#include <span>

#include "../st/suite_tools.hpp"
#include "wch/usart_v1.hpp"

namespace brio {

/// How the instance is brought up by hand: the frame, the length of a bit, and
/// which pads it has.
struct WchUsartV1Line {
    WchUsartV1Format format{};
    uint32_t bit = 512;         ///< a bit time, in cycles of the desk's counter
    bool one_wire = false;      ///< the TX pad both ways, the RX pad the far end's
    bool listens = true;        ///< RE
};

template <typename Desk>
struct WchUsartV1Tools : SuiteTools<Desk> {
    using Tools = SuiteTools<Desk>;
    using Tools::pause;
    using Tools::say;
    using Tools::settle;
    using Tools::us;
    using Tools::wait;
    using Tools::word;

    using C = typename Desk::Chip;
    using R = WchUsartV1<C, Desk::port>;
    using Flag = WchUsartV1Flag;
    using Pull = typename Desk::Pull;

    static constexpr auto column = C::template column<Desk::port>(Desk::code);
    static constexpr auto tx_sel = column.tx;
    static constexpr auto rx_sel = column.rx;
    using Tx = typename C::template Pad<tx_sel>;
    using Rx = typename C::template Pad<rx_sel>;

    static constexpr uint32_t hz = Desk::Clock::hz;
    static constexpr uint32_t errors = Flag::receive_errors;

    static uint8_t byte(uint32_t i) { return static_cast<uint8_t>(word(i) >> 11); }

    // ---- the block's clock against the desk's --------------------------------------------

    /// The cycles of the desk's counter in one of the instance's bus clock, which
    /// is what its divisor counts (18.3). The bus dividers are powers of two, so
    /// it is a whole number.
    static constexpr uint32_t bus = hz / C::template bus_hz_at<Desk::port>(hz);
    static_assert(hz % C::template bus_hz_at<Desk::port>(hz) == 0u);
    static constexpr uint32_t divisor(uint32_t cycles) { return cycles / bus; }
    /// How far a time between two edges of the block may lie from the manual's
    /// figure as the desk counts it: a period of the bus clock at each end, and
    /// four cycles of the core's for the two steps in which a pad's level reaches
    /// the port's register.
    static constexpr uint32_t grain = 2u * bus + 4u;

    // ---- the instance, by the resource's verbs -----------------------------------------

    /// Registers from their reset, the frame, the divisor and `more`, then the
    /// pads, then TE, RE and UE. False when a verb refused.
    template <typename More>
    static bool open(const WchUsartV1Line& line, More more) {
        R::bus_clock(true);
        R::reset();
        (void)R::remap(Desk::code);
        bool ok = R::configure(line.format, divisor(line.bit));
        ok = more() && ok;
        C::template tx_pad<tx_sel>(line.one_wire);
        if (line.one_wire) {
            Rx::input(Pull::up);             // the wire's far end, and its pull-up
        } else {
            C::template rx_pad<rx_sel>();
        }
        R::transmitter(true);
        R::receiver(line.listens);
        R::enable(true);
        return ok;
    }
    static bool open(const WchUsartV1Line& line) {
        return open(line, [] { return true; });
    }
    /// Off again, once the last frame is out: a letter that holds the transmitter
    /// empties it first.
    static void close() {
        (void)wait([] { return (R::status() & (Flag::tc | Flag::txe)) == (Flag::tc | Flag::txe); }, us(20'000));
        Tx::release();
        Rx::release();
        R::enable(false);
        R::reset();
        R::bus_clock(false);
    }
    /// What the bring-up put on the wire, forgotten: the idle frame over, the
    /// receiver empty, no flag of it standing.
    static void quiet(uint32_t bit) {
        pause(30u * bit);
        R::clear_by_read();
        R::clear_flags(Flag::lbd | Flag::cts);
    }
    template <typename More>
    static bool open_quiet(const WchUsartV1Line& line, More more) {
        const bool ok = open(line, more);
        quiet(line.bit);
        return ok;
    }
    static bool open_quiet(const WchUsartV1Line& line) {
        return open_quiet(line, [] { return true; });
    }

    // ---- frames, one by one -----------------------------------------------------------

    /// One word out, when there is room for it. The look at TXE is the read of
    /// STATR that, with this write, clears TC (18.10.1).
    static bool put(uint16_t v, uint32_t limit) {
        const bool room = wait([] { return R::flag(Flag::txe); }, limit);
        if (room) {
            R::write_word(v);
        }
        return room;
    }
    struct Got {
        uint16_t word = 0xFFFF;
        uint32_t flags = 0;
        bool came = false;
        bool operator==(const Got&) const = default;
    };
    /// One word in, with the flags that stood beside it: the read of STATR and the
    /// read of DATAR that clear them.
    static Got get(uint32_t limit) {
        if (!wait([] { return R::flag(Flag::rxne); }, limit)) {
            return {};
        }
        const uint32_t flags = R::status() & errors;
        return {R::read_word(), flags, true};
    }

    // ---- the program's own hand ---------------------------------------------------------

    /// The hand on the TX pad, which it takes from the block: the wire's one
    /// driver. give_back() hands the pad over again.
    struct Sender {
        static void take() { Tx::output(true); }
        static void set() { Tx::set(); }
        static void clear() { Tx::clear(); }
        static void give_back() { C::template tx_pad<tx_sel>(false); }
    };
    /// The hand on the RX pad, which in the one-wire modes is not the block's: the
    /// other end of a wire with a pull-up. It pulls low and lets go.
    struct FarEnd {
        static void set() { Rx::input(Pull::up); }
        static void clear() { Rx::output(false); }
    };

    /// `frames` frames of `count` bits each, end to end, the least significant bit
    /// first: `what(i)` is the i-th. A sender whose edges are late by a look at the
    /// counter, or by an interrupt's body, and no later at the last than at the
    /// first. The line is left high.
    template <typename Hand, typename What>
    static void by_hand(uint32_t frames, uint32_t count, uint32_t bit, What what) {
        const uint32_t t0 = Desk::cycles();
        uint32_t at = 0;
        for (uint32_t f = 0; f < frames; ++f) {
            const uint32_t bits = what(f);
            for (uint32_t i = 0; i < count; ++i) {
                if (((bits >> i) & 1u) != 0u) {
                    Hand::set();
                } else {
                    Hand::clear();
                }
                until(t0, ++at * bit);
            }
        }
        Hand::set();
    }
    /// A frame as by_hand() takes one: the start bit, `width` bits of a word, the
    /// stop bit.
    static constexpr uint32_t framed(uint32_t w, uint32_t width = 8, bool stop = true) {
        return (w << 1) | (stop ? 1u << (width + 1u) : 0u);
    }
    /// Wait for `cycles` counted from `t0`.
    static void until(uint32_t t0, uint32_t cycles) {
        while (Desk::cycles() - t0 < cycles) {
            Desk::idle();
        }
    }
    /// What `act` makes the block send, read off the RX pad: `count` levels at the
    /// middles of as many bits from the fall of the first, or none in time.
    template <typename Act>
    static uint32_t off_the_wire(uint32_t count, uint32_t bit, Act act) {
        Instant fall{};
        if (!brings(act, [] { return !Rx::read(); }, fall, 4u * bit)) {
            return ~0u;
        }
        const uint32_t from = fall.before + (fall.after - fall.before) / 2u;
        uint32_t levels = 0;
        for (uint32_t i = 0; i < count; ++i) {
            until(from, i * bit + bit / 2u);
            levels |= (Rx::read() ? 1u : 0u) << i;
        }
        return levels;
    }

    // ---- when a flag rose -------------------------------------------------------------

    /// An instant known between two readings of the desk's counter: the look
    /// before found the thing down, the look after found it up.
    struct Instant {
        uint32_t before = 0;
        uint32_t after = 0;
    };
    /// The rise of `cond` behind `act`, which may have brought it by the first
    /// look.
    template <typename Act, typename Cond>
    static bool brings(Act act, Cond cond, Instant& at, uint32_t limit) {
        const uint32_t t0 = Desk::cycles();
        uint32_t before = t0;
        act();
        for (;;) {
            const uint32_t look = Desk::cycles();
            if (cond()) {
                at = {before, Desk::cycles()};
                return true;
            }
            before = look;
            if (look - t0 > limit) {
                return false;
            }
        }
    }
    /// The rise of `cond`. False when it was up at the first look, or never came.
    template <typename Cond>
    static bool rise(Cond cond, Instant& at, uint32_t limit) {
        return !cond() && brings([] {}, cond, at, limit);
    }
    static bool rise(uint32_t flag, Instant& at, uint32_t limit) {
        return rise([flag] { return R::flag(flag); }, at, limit);
    }
    /// The time from `a` to `b`: no less than the first, no more than the second.
    struct Lapse {
        uint32_t least = 0;
        uint32_t most = 0;
    };
    static Lapse lapse(const Instant& a, const Instant& b) {
        return {b.before - a.after > 0x8000'0000UL ? 0u : b.before - a.after, b.after - a.before};
    }
    /// The verdict on a time: it lies in [lo, hi], as far as the core could see. A
    /// core whose looks are too far apart to tell it from one an eighth off says
    /// so, and judges nothing.
    static void timed(const char* name, const Lapse& t, uint32_t lo, uint32_t hi) {
        if (t.most - t.least > hi / 8u) {
            say(name, ": seen between ", t.least, " and ", t.most, " cycles, too coarse to judge");
            return;
        }
        Desk::bench.verdict(name, t.least <= hi && t.most >= lo);
        if (t.least > hi || t.most < lo) {
            say("seen between ", t.least, " and ", t.most, " cycles, expected ", lo, " to ", hi);
        }
    }

    // ---- a stream through the transport -----------------------------------------------------

    /// A stream round the loop: what was handed over, what came, and how much of it
    /// was not what was sent.
    struct Flow {
        uint32_t total = 0;
        uint32_t salt = 0;
        uint32_t sent = 0;
        uint32_t got = 0;
        uint32_t wrong = 0;
        bool whole() const { return sent == total && got == total && wrong == 0u; }
    };
    /// Hand over the next piece, in runs whose length changes, so that they cross
    /// the ring's end at every place.
    template <typename T>
    static void feed(Flow& f) {
        if (f.sent == f.total) {
            return;
        }
        std::array<uint8_t, 24> run;
        uint32_t n = 1u + f.sent % run.size();
        n = n < f.total - f.sent ? n : f.total - f.sent;
        for (uint32_t i = 0; i < n; ++i) {
            run[i] = byte(f.salt + f.sent + i);
        }
        if (n == 1u) {
            f.sent += T::write_byte(run[0]) ? 1u : 0u;
        } else {
            f.sent += T::write_bulk({run.data(), n});
        }
    }
    static void judge(Flow& f, uint8_t b, uint8_t mask) {
        f.wrong += b != (byte(f.salt + f.got) & mask);
        ++f.got;
    }
    /// Take what waits, by the run and by the byte in turn.
    template <typename T>
    static void drink(Flow& f, uint8_t mask = 0xFF) {
        if ((f.got & 1u) == 0u) {
            const std::span<const uint8_t> run = T::read_span();
            for (const uint8_t b : run) {
                judge(f, b, mask);
            }
            (void)T::consume(static_cast<uint32_t>(run.size()));
        } else {
            uint8_t b = 0;
            if (T::read_byte(b)) {
                judge(f, b, mask);
            }
        }
    }
    /// The end of a wait for `n` frames of `bit` cycles a bit: ten times the wire's
    /// own time, and room for a core that takes 100000 cycles over each frame.
    static constexpr uint32_t patience(uint32_t n, uint32_t bit) { return n * (120u * bit + 100'000u) + us(200); }

    template <typename T>
    static bool clean() {
        return T::rx_overruns() == 0u && T::hw_overruns() == 0u && T::frame_errors() == 0u && T::parity_errors() == 0u &&
               T::noise_errors() == 0u && T::dma_faults() == 0u;
    }
    template <typename T>
    static void explain(const Flow& f) {
        say(f.sent, " sent, ", f.got, " came, ", f.wrong, " wrong; ring ", T::rx_overruns(), ", overrun ", T::hw_overruns(),
            ", framing ", T::frame_errors(), ", parity ", T::parity_errors(), ", noise ", T::noise_errors(), ", dma ",
            T::dma_faults());
    }
};

} // namespace brio
