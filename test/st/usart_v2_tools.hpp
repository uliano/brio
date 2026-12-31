/*
 * usart_v2_tools.hpp
 *
 * The instruments of the suite of ST's USART, version 2
 * (test/st/usart_v2_suite.hpp): an instance brought up by its registers'
 * verbs, a frame sent and one received with their flags, a frame made on a
 * pad by the program's own hand, the instant a flag rose, and a stream
 * through a transport. The suite takes them as a private base, over the same
 * desk.
 *
 * Everything here runs in a letter, in the main context, but for what its
 * comment says a vector runs.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <array>
#include <optional>
#include <span>

#include "st/usart_v2.hpp"

#include "suite_tools.hpp"

namespace brio {

/// How an instance is brought up by hand: the frame, the length of a bit, and
/// what a letter adds to them.
struct UsartV2Line {
    UsartV2Format format{};
    uint32_t bit = 512;         ///< a bit time, in cycles of the desk's counter
    bool over8 = false;
    bool one_pad = false;       ///< TX alone, open drain on a pull-up
};

template <typename Desk>
struct UsartV2Tools : SuiteTools<Desk> {
    using Tools = SuiteTools<Desk>;
    using Tools::pause;
    using Tools::say;
    using Tools::settle;
    using Tools::us;
    using Tools::wait;
    using Tools::word;

    static constexpr uint32_t hz = Desk::Clock::hz;
    static constexpr uint32_t errors = UsartV2Flag::receive_errors;

    static uint8_t byte(uint32_t i) { return static_cast<uint8_t>(word(i) >> 11); }

    // ---- the block's clock against the desk's --------------------------------------------

    /// The cycles of the desk's counter in one of the instance's bus clock,
    /// which is what its divisor counts (25.4.4). The bus dividers are powers
    /// of two, so it is a whole number.
    template <typename R>
    static constexpr uint32_t bus_cycles() {
        constexpr uint32_t bus = R::Chip::template bus_hz<R::number, typename Desk::Clock>();
        static_assert(hz % bus == 0u);
        return hz / bus;
    }
    /// BRR for a bit of `cycles` of the desk's counter.
    template <typename R>
    static constexpr uint16_t divisor(uint32_t cycles, bool over8 = false) {
        const uint32_t ticks = cycles / bus_cycles<R>();
        return static_cast<uint16_t>(over8 ? ((ticks >> 3) << 4) | (ticks & 7u) : ticks);
    }
    /// How far a time between two edges of the block may lie from the manual's
    /// figure as the desk counts it: a period of the bus clock at each end, and
    /// four cycles of the core's for the two steps in which a pad's level
    /// reaches the port's register.
    template <typename R>
    static constexpr uint32_t grain() { return 2u * bus_cycles<R>() + 4u; }

    // ---- an instance, by the resource's verbs -----------------------------------------

    /// Registers from their reset, the frame, the divisor and `more`, then the
    /// pads, then TE, RE and UE. False when a verb refused.
    template <typename R, auto pins, typename More>
    static bool open(const UsartV2Line& line, More more) {
        using Chip = typename R::Chip;
        using Tx = typename Chip::template Pad<pins.tx>;
        R::bus_clock(true);
        R::reset();
        bool ok = true;
        if constexpr (R::has.over8) {
            ok = !line.over8 || R::oversampling8(true);
        }
        ok = R::configure(line.format, divisor<R>(line.bit, line.over8)) && ok;
        ok = more() && ok;
        Tx::function(pins.tx.function,
                     {.pull = Chip::PinPull::up, .open_drain = line.one_pad, .speed = Desk::speed});
        if (!line.one_pad) {
            Chip::template Pad<pins.rx>::function(pins.rx.function, {.pull = Chip::PinPull::up, .speed = Desk::speed});
        }
        R::transmitter(true);
        R::receiver(true);
        R::enable(true);
        return ok;
    }
    template <typename R, auto pins>
    static bool open(const UsartV2Line& line) {
        return open<R, pins>(line, [] { return true; });
    }
    /// Off again, once the last frame is out (25.4.2): a letter that holds the
    /// transmitter empties it first.
    template <typename R, auto pins>
    static void close() {
        using Chip = typename R::Chip;
        (void)wait([] { return (R::status() & (UsartV2Flag::tc | UsartV2Flag::txe)) == (UsartV2Flag::tc | UsartV2Flag::txe); },
                   us(20'000));
        Chip::template Pad<pins.tx>::release();
        Chip::template Pad<pins.rx>::release();
        R::enable(false);
        R::reset();
        R::bus_clock(false);
    }
    /// What the far end's bring-up put on the wire, forgotten: the idle frames
    /// of both ends over, the receiver empty, no flag of it standing.
    template <typename R>
    static void quiet(uint32_t bit) {
        pause(30u * bit);
        R::clear_by_read();
        R::clear_flags(UsartV2Flag::lbd | UsartV2Flag::cts);
    }

    // ---- frames, one by one -----------------------------------------------------------

    /// One word out, when there is room for it. The look at TXE is the read of
    /// SR that, with this write, clears TC (25.6.1).
    template <typename R>
    static bool put(uint16_t v, uint32_t limit) {
        const bool room = wait([] { return R::flag(UsartV2Flag::txe); }, limit);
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
    /// One word in, with the flags that stood beside it: the read of SR and
    /// the read of DR that clear them.
    template <typename R>
    static Got get(uint32_t limit) {
        if (!wait([] { return R::flag(UsartV2Flag::rxne); }, limit)) {
            return {};
        }
        const uint32_t flags = R::status() & errors;
        return {R::read_word(), flags, true};
    }
    /// `count` bits on a pad from the program's own hand, the least significant
    /// first, each `bit` cycles long: a sender whose edges are late by a look
    /// at the counter, and no later at the last than at the first. The pad is
    /// an output already.
    template <typename Pad>
    static void by_hand(uint32_t bits, uint32_t count, uint32_t bit) {
        const uint32_t t0 = Desk::cycles();
        for (uint32_t i = 0; i < count; ++i) {
            if (((bits >> i) & 1u) != 0u) {
                Pad::set();
            } else {
                Pad::clear();
            }
            until(t0, (i + 1u) * bit);
        }
    }
    /// Wait for `cycles` counted from `t0`.
    static void until(uint32_t t0, uint32_t cycles) {
        while (Desk::cycles() - t0 < cycles) {
            Desk::idle();
        }
    }

    // ---- when a flag rose -------------------------------------------------------------

    /// An instant known between two readings of the desk's counter: the look
    /// before found the thing down, the look after found it up.
    struct Instant {
        uint32_t before = 0;
        uint32_t after = 0;
    };
    /// The rise of `cond`. False when it was up at the first look, or never
    /// came.
    template <typename Cond>
    static bool rise(Cond cond, Instant& at, uint32_t limit) {
        const uint32_t t0 = Desk::cycles();
        uint32_t before = t0;
        if (cond()) {
            return false;
        }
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
    /// The same for what `act` brings about, which may be there at the first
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
    template <typename R>
    static bool rise(uint32_t flag, Instant& at, uint32_t limit) {
        return rise([flag] { return R::flag(flag); }, at, limit);
    }
    /// The time from `a` to `b`: no less than the first, no more than the
    /// second.
    struct Lapse {
        uint32_t least = 0;
        uint32_t most = 0;
    };
    static Lapse lapse(const Instant& a, const Instant& b) {
        return {b.before - a.after > 0x8000'0000UL ? 0u : b.before - a.after, b.after - a.before};
    }
    /// The verdict on a time: it lies in [lo, hi], as far as the core could
    /// see. A core whose looks are too far apart to tell it from one an eighth
    /// off says so, and judges nothing.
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

    // ---- a stream through a transport -----------------------------------------------------

    /// One direction of a stream: what was handed over, what came, and how
    /// much of it was not what was sent.
    struct Flow {
        uint32_t total = 0;
        uint32_t salt = 0;
        uint32_t sent = 0;
        uint32_t got = 0;
        uint32_t wrong = 0;
        bool whole() const { return sent == total && got == total && wrong == 0u; }
    };
    /// Hand over the next piece, in runs whose length changes, so that they
    /// cross the ring's end at every place.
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
    /// Take what waits, by each of the three verbs in turn.
    template <typename T>
    static void drink(Flow& f, uint8_t mask = 0xFF) {
        switch (f.got % 3u) {
            case 0: {
                const std::span<const uint8_t> run = T::read_span();
                for (const uint8_t b : run) {
                    judge(f, b, mask);
                }
                (void)T::consume(static_cast<uint32_t>(run.size()));
                break;
            }
            case 1: {
                std::array<uint8_t, 7> to;
                const uint32_t n = T::read_bulk(to);
                for (uint32_t i = 0; i < n; ++i) {
                    judge(f, to[i], mask);
                }
                break;
            }
            default: {
                uint8_t b = 0;
                if (T::read_byte(b)) {
                    judge(f, b, mask);
                }
                break;
            }
        }
    }
    /// The end of a wait for `n` frames of `bit` cycles a bit: ten times the
    /// wire's own time, and room for a core that takes 100000 cycles over each
    /// frame.
    static constexpr uint32_t patience(uint32_t n, uint32_t bit) { return n * (120u * bit + 100'000u) + us(200); }

    template <typename T>
    static bool clean() {
        return T::rx_overruns() == 0u && T::hw_overruns() == 0u && T::frame_errors() == 0u && T::parity_errors() == 0u &&
               T::noise_errors() == 0u && T::dma_faults() == 0u;
    }
    template <typename T>
    static void tell(const char* who) {
        if (!clean<T>()) {
            say(who, ": ring ", T::rx_overruns(), ", overrun ", T::hw_overruns(), ", framing ", T::frame_errors(),
                ", parity ", T::parity_errors(), ", noise ", T::noise_errors(), ", dma ", T::dma_faults());
        }
    }
};

} // namespace brio
