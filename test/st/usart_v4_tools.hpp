/*
 * usart_v4_tools.hpp
 *
 * The instruments that the suites of ST's USART, version 4, and of its
 * low-power sibling share (test/st/usart_v4_suite.hpp, lpuart_v4_suite.hpp):
 * an instance brought up by its registers' verbs, a frame sent and one
 * received with their flags, the instant a flag rose, and a stream through a
 * transport. A suite takes them as a private base, over the same desk.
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

#include "st/lpuart_v4.hpp"
#include "st/usart_v4.hpp"

#include "suite_tools.hpp"

namespace brio {

/// How an instance is brought up by hand: the frame, the divisor, and what a
/// letter adds to them.
struct UsartV4Line {
    UartFormat format{};
    uint32_t brr = 512;
    bool over8 = false;
    bool fifo = true;
    bool invert = false;        ///< the line, at both of the instance's pads
    bool swap = false;
    UsartPrescaler prescaler = UsartPrescaler::div1;
};

template <typename Desk>
struct UsartV4Tools : SuiteTools<Desk> {
    using Tools = SuiteTools<Desk>;
    using Tools::pause;
    using Tools::say;
    using Tools::settle;
    using Tools::us;
    using Tools::wait;
    using Tools::word;

    static constexpr uint32_t hz = Desk::Clock::hz;
    static constexpr uint32_t errors = UsartFlag::receive_errors;

    static uint8_t byte(uint32_t i) { return static_cast<uint8_t>(word(i) >> 11); }

    // ---- an instance, by the resource's verbs -----------------------------------------

    /// Registers from their reset, the frame, the divisor and `more`, then the
    /// pads, then the enable. False when a verb refused.
    template <typename R, auto pins, typename More>
    static bool open(const UsartV4Line& line, More more) {
        using Chip = typename R::Chip;
        using Tx = typename Chip::template Pad<pins.tx>;
        R::bus_clock(true);
        R::reset();
        bool ok = R::kernel_clock(Chip::KernelClock::pclk);
        ok = R::configure(line.format, static_cast<decltype(R::brr())>(line.brr)) && ok;
        if constexpr (R::has_oversampling8) {
            ok = (!line.over8 || R::oversampling(true)) && ok;
        }
        ok = (!line.fifo || R::fifo(true)) && ok;
        ok = (!line.swap || R::swap(true)) && ok;
        ok = (!line.invert || R::invert(true, true, false)) && ok;
        ok = (line.prescaler == UsartPrescaler::div1 || R::prescaler(line.prescaler)) && ok;
        ok = more() && ok;
        const auto rest = line.invert ? Chip::PinPull::down : Chip::PinPull::up;
        Tx::function(pins.tx.function, {.pull = rest, .speed = Desk::speed});
        if constexpr (pins.rx.valid()) {
            Chip::template Pad<pins.rx>::function(pins.rx.function, {.pull = rest, .speed = Desk::speed});
        }
        R::enable(true);
        return ok;
    }
    template <typename R, auto pins>
    static bool open(const UsartV4Line& line) {
        return open<R, pins>(line, [] { return true; });
    }
    /// Off again, once the last frame is out (33.5.5): a letter that holds the
    /// transmitter empties it first.
    template <typename R, auto pins>
    static void close() {
        using Chip = typename R::Chip;
        (void)wait([] { return R::flag(UsartFlag::tc); }, us(20'000));
        R::enable(false);
        // The pads before the reset: it takes SWAP away, and TX would come back
        // on the pad the other end drives.
        Chip::template Pad<pins.tx>::release();
        if constexpr (pins.rx.valid()) {
            Chip::template Pad<pins.rx>::release();
        }
        R::reset();
        R::bus_clock(false);
    }
    /// What the far end's bring-up put on the wire, forgotten: the preamble of
    /// both ends over, the receiver empty, no flag standing.
    template <typename R>
    static void quiet(uint32_t bit) {
        (void)wait([] { return R::flag(UsartFlag::teack) && R::flag(UsartFlag::reack); }, 64u * bit + us(50));
        pause(30u * bit);
        R::request(UsartRequest::flush_receive);
        // The LPUART has fewer: the bits of the others are reserved in its ICR.
        R::clear_flags(errors | UsartClear::idle | UsartClear::ctsif | UsartClear::cmf | UsartClear::wuf |
                       (R::is_full ? UsartClear::rtof | UsartClear::eobf | UsartClear::lbdf : 0u));
    }

    // ---- frames, one by one -----------------------------------------------------------

    /// One word out, when there is room for it.
    template <typename R>
    static bool put(uint16_t v, uint32_t limit) {
        const bool room = wait([] { return R::flag(UsartFlag::txe); }, limit);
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
    /// One word in, with the flags that stood beside it, which are cleared
    /// before the read that would show the next word's.
    template <typename R>
    static Got get(uint32_t limit) {
        if (!wait([] { return R::flag(UsartFlag::rxne); }, limit)) {
            return {};
        }
        const uint32_t flags = R::status() & errors;
        R::clear_flags(flags);
        return {R::read_word(), flags, true};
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
