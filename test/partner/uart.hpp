// The two ends of a UART line: a transmitter that sends what it is told to
// the half bit, right or wrong, and a receiver that says what stood on the
// wire at the middle of every bit.
//
//     T::arm({.line = Net::rx_tx, .baud = 115'200, .off_ppm = 20'000}, words);     // 2 % fast
//     R::arm({.line = Net::tx_rx, .baud = 115'200, .parity = Parity::even}, 16);
//     while (!R::done()) {}
//     const partner::UartFrame f = R::frame(0);
//
// WHAT THEY TAKE. Three instructions and the net for the transmitter, six
// for the receiver; each one machine and one DMA channel.
//
// THE TRANSMITTER'S CYCLES. A frame is a word of half bits put together before
// it is sent, start and stop bits and all, and the program is one OUT: one
// half bit per execution, the next frame's first straight after this one's
// last. The machine is divided so that an OUT with its delay lasts half a
// bit, 32 cycles of the machine or as many as fit. After an edge it waited for,
// the start bit begins 3 to 4 cycles of the machine later; at arm() without
// one, at once. That edge is looked for once a cycle of the machine, so the
// net must stay a whole one at each of the two levels, or the edge may pass
// unseen and the transmitter waits on: 1/32 of half a bit rounded up, 21
// cycles of clk_sys (140 ns) at 115200 baud, one from 2.4 Mbaud up.
//
// THE RECEIVER'S CYCLES. The WAIT that sees the start bit, a SET, then one IN
// each bit: the first half a bit after the edge, so the start bit itself is
// sampled, and the parity and stop bits after the data. The machine is
// divided so that a bit is 32 of its cycles or as many as fit, at least six,
// always an even number. The synchronizer delays the edge and the samples
// alike and leaves no error; the edge is found within one cycle of the
// machine, so a sample stands up to 1/32 of a bit late (a sixth at six
// cycles a bit). After the last sample the machine looks for the idle level
// two of its cycles later, and then for the next start bit.
//
// THEIR RATES. The transmitter: a half bit of one cycle at least, 75 Mbaud at
// 150 MHz, every edge within a cycle (6.67 ns) of its place, but for the
// divider's own rounding, which over a frame adds up to 1/16 of a cycle each
// half bit. The receiver: 15 Mbaud, ten cycles a bit, at any rate and with the
// two clocks 0.3 % apart; the idle level is looked for two cycles of the
// machine after the last sample, itself up to one late, and must still be
// there. Above, the machine has eight or six cycles a bit and what a fractional
// divider or a faster sender takes off is no longer spare: a next frame that
// follows at once may be missed. With a whole divider and the clocks in step
// it still hears 18.75 and 25 Mbaud. The slowest of both is 36 and 72 baud, a
// divider of 65536.
//
// THE RATE A RECEIVER FORGIVES, for a start, eight data bits and a stop sent
// frame on frame: 4 % faster, the stop bit still there 3/32 of a bit after its
// middle (10 / 9.6), and 5 % slower, the stop bit already there at its middle
// (9 / 9.5).
//
// Armed on an idle line, the receiver is ready two cycles of its machine
// later, 1/16 of a bit: a frame that begins sooner is not seen.
//
// WHAT THE RECEIVER DOES NOT SEE. Half a stop bit is over where its middle
// would be sampled, so with `stop` at half none is checked, and one and a
// half counts as one. The line must go idle after the last sample before the
// next start bit is looked for: a break is one frame of zeroes, however long.
// With half a stop bit a break looks like a zero.

#pragma once

#include <stdint.h>

#include <array>
#include <optional>
#include <span>

#include "nets.hpp"

namespace partner {

enum class Parity : uint8_t { none, even, odd };
/// Stop bits, counted in halves.
enum class Stop : uint8_t { half = 1, one = 2, one_and_half = 3, two = 4 };

struct UartSettings {
    Net line = Net::tx_rx;
    uint32_t baud = 115'200;
    int32_t off_ppm = 0;            ///< the rate off by this, parts per million, + faster
    uint8_t bits = 8;               ///< of data, 5..9
    Parity parity = Parity::none;
    Stop stop = Stop::one;
    bool inverted = false;          ///< idle low, start high, the data's levels swapped
    std::optional<Edge> after{};    ///< the transmitter's: the edge that starts it; none: at arm()
};

constexpr bool uart_valid(const UartSettings& s) {
    return s.bits >= 5u && s.bits <= 9u && s.baud != 0u && s.off_ppm > -1'000'000 && s.off_ppm < 1'000'000;
}
constexpr bool parity_bit(uint32_t value, Parity p) {
    return ((static_cast<uint32_t>(__builtin_popcount(value)) & 1u) != 0u) != (p == Parity::odd);
}
/// Half bits from a start bit to the end of its stop bits.
constexpr uint8_t uart_halves(const UartSettings& s) {
    return static_cast<uint8_t>(2u + 2u * s.bits + (s.parity != Parity::none ? 2u : 0u) + static_cast<uint8_t>(s.stop));
}
/// A frame's half bits, the first in bit 0, inverted lines not yet turned.
/// `spoiled` sends the other parity.
constexpr uint32_t uart_word(const UartSettings& s, uint16_t value, bool spoiled = false) {
    const uint32_t data = value & ((1u << s.bits) - 1u);
    uint32_t frame = data << 1;                                       // the start bit is bit 0
    uint8_t n = static_cast<uint8_t>(1u + s.bits);
    if (s.parity != Parity::none) {
        frame |= static_cast<uint32_t>(parity_bit(data, s.parity) != spoiled) << n;
        ++n;
    }
    uint32_t halves = 0;
    for (uint8_t i = 0; i < n; ++i) {
        halves |= ((frame >> i) & 1u) * 3u << (2u * i);
    }
    return halves | (((1u << static_cast<uint8_t>(s.stop)) - 1u) << (2u * n));
}

constexpr brio::PioProgram<3> uart_tx_program(const std::optional<Edge>& after, uint8_t cycles) {
    Listing<3> l{};
    const Edge e = after.value_or(Edge{});
    l.add(wait_for(e.net, !e.rising));
    l.add(wait_for(e.net, e.rising));
    const uint8_t half = l.add(brio::pio_delay(brio::pio_out(brio::PioOut::pins, 1), static_cast<uint8_t>(cycles - 1u)));
    l.wrap_to(half);
    return l.program;
}

template <Chip C, uint8_t block, uint8_t sm, uint8_t dma, uint16_t frames = 256>
struct UartTx {
    UartTx() = delete;
    using Place = Seat<C, block, sm>;
    using Sm = typename Place::Sm;
    using Dma = typename C::template Dma<dma>;

    /// `values` sent back to back, copied before it returns. Refused for
    /// settings no frame has, a rate past the divider, no value or more than
    /// `frames`, and for a net another role drives.
    static bool arm(const UartSettings& s, std::span<const uint16_t> values) {
        release();
        if (!uart_valid(s) || values.empty() || values.size() > frames) {
            return false;
        }
        for (size_t i = 0; i < values.size(); ++i) {
            words_[i] = uart_word(s, values[i]);
        }
        return send(s, static_cast<uint32_t>(values.size()));
    }
    /// One frame with the wrong parity.
    static bool arm_wrong_parity(const UartSettings& s, uint16_t value) {
        release();
        if (!uart_valid(s) || s.parity == Parity::none) {
            return false;
        }
        words_[0] = uart_word(s, value, true);
        return send(s, 1);
    }
    /// The line at the start bit's level for `length` bits, then idle.
    static bool arm_break(const UartSettings& s, uint32_t length) {
        release();
        if (!uart_valid(s) || length == 0u || length > 1'000'000u) {
            return false;
        }
        const uint8_t halves = uart_halves(s);
        const uint32_t used = (2u * length + halves) / halves;        // the idle after it included
        if (used > frames) {
            return false;
        }
        const uint32_t whole = (1u << halves) - 1u;
        for (uint32_t i = 0; i < used; ++i) {
            words_[i] = 0;
        }
        words_[used - 1u] = whole & ~((1u << (2u * length % halves)) - 1u);
        return send(s, used);
    }
    /// How long, in cycles, a level of `after`'s net must stand to be seen;
    /// nothing for a rate arm() refuses.
    static constexpr std::optional<uint32_t> stays(const UartSettings& s) {
        const auto pace = pace_of(cycles_x256(C::sys_hz, s.baud, s.off_ppm, 1));
        return pace ? std::optional<uint32_t>{seen_after(*pace)} : std::nullopt;
    }
    /// The last stop bit is over.
    static bool done() { return Place::taken() && Dma::left() == 0u && Sm::tx_stalled(); }
    static void release() {
        if (Place::taken()) {
            Dma::stop();
            Place::release();
        }
    }

private:
    static bool send(const UartSettings& s, uint32_t count) {
        const auto pace = pace_of(cycles_x256(C::sys_hz, s.baud, s.off_ppm, 1));
        if (!pace) {
            return false;
        }
        if (s.inverted) {
            for (uint32_t i = 0; i < count; ++i) {
                words_[i] = ~words_[i];
            }
        }
        brio::PioSmConfig c{};
        c.clock = pace->divider;
        c.out_base = pad_of(s.line);
        c.out_count = 1;
        c.autopull = true;
        c.pull_threshold = uart_halves(s);
        c.fifo_join = brio::PioFifoJoin::tx;
        const uint16_t line = bit_of(s.line);
        if (!Place::take(uart_tx_program(s.after, pace->cycles), c, line)) {
            return false;
        }
        if (!s.after) {
            Place::jump(2);
        }
        Place::hold(s.inverted ? uint16_t{0} : line, line);
        Dma::template feed<Sm>(words_.data(), count);
        if (!Place::primed()) {
            release();
            return false;
        }
        Place::start();
        return true;
    }

    static inline std::array<uint32_t, frames> words_{};
};

// ---- the receiver -----------------------------------------------------------

/// A frame as the receiver saw it.
struct UartFrame {
    uint16_t value = 0;
    bool started = false;           ///< the start bit still there at its middle
    bool parity_right = false;      ///< true too when there is none
    bool stopped = false;           ///< every stop bit sampled at the idle level
    bool broken = false;            ///< no bit at the idle level at all, a whole stop bit among them

    constexpr bool good() const { return started && parity_right && stopped; }
    constexpr bool operator==(const UartFrame&) const = default;
};

/// Bits the receiver samples: the start, the data, the parity, the whole stops.
constexpr uint8_t uart_samples(const UartSettings& s) {
    return static_cast<uint8_t>(1u + s.bits + (s.parity != Parity::none ? 1u : 0u) + static_cast<uint8_t>(s.stop) / 2u);
}
/// What `samples` bits of a word say, the start bit in bit 0.
constexpr UartFrame uart_frame(const UartSettings& s, uint32_t sampled) {
    const uint8_t n = uart_samples(s);
    const uint32_t mask = (1u << n) - 1u;
    const uint32_t seen = (s.inverted ? ~sampled : sampled) & mask;
    const uint8_t stops = static_cast<uint8_t>(s.stop) / 2u;
    const uint32_t stop_mask = ((1u << stops) - 1u) << (n - stops);
    UartFrame f{};
    f.value = static_cast<uint16_t>((seen >> 1) & ((1u << s.bits) - 1u));
    f.started = (seen & 1u) == 0u;
    f.parity_right = s.parity == Parity::none || (((seen >> (1u + s.bits)) & 1u) != 0u) == parity_bit(f.value, s.parity);
    f.stopped = (seen & stop_mask) == stop_mask;
    f.broken = stops != 0u && seen == 0u;
    return f;
}

constexpr brio::PioProgram<6> uart_rx_program(const UartSettings& s, uint8_t cycles) {
    using namespace brio;
    Listing<6> l{};
    const bool idle = !s.inverted;
    l.add(wait_for(s.line, idle));
    l.add(wait_for(s.line, !idle));
    // The first IN half a bit after that WAIT, the others a bit apart.
    l.add(pio_delay(pio_set(PioSetTo::x, static_cast<uint8_t>(uart_samples(s) - 1u)), static_cast<uint8_t>(cycles / 2u - 2u)));
    const uint8_t bit = l.add(pio_in(PioIn::pins, 1));
    // The last sample falls through to the wrap at once, half a bit before the
    // next start bit may begin; the others go through the rest of their bit.
    l.add(pio_jmp(PioJmp::x_dec, static_cast<uint8_t>(bit + 2u)));
    l.wrap_to(0);
    l.add(pio_delay(pio_jmp(PioJmp::always, bit), static_cast<uint8_t>(cycles - 3u)));
    return l.program;
}

template <Chip C, uint8_t block, uint8_t sm, uint8_t dma, uint16_t frames = 256>
struct UartRx {
    UartRx() = delete;
    using Place = Seat<C, block, sm>;
    using Sm = typename Place::Sm;
    using Dma = typename C::template Dma<dma>;

    /// Waiting for `wanted` frames. The line is only read: another role, or
    /// the board, drives it.
    static bool arm(const UartSettings& s, uint32_t wanted) {
        release();
        if (!uart_valid(s) || wanted == 0u || wanted > frames) {
            return false;
        }
        auto pace = pace_of(cycles_x256(C::sys_hz, s.baud, s.off_ppm), 6);
        if (pace && pace->cycles % 2u != 0u) {
            pace = pace_of(cycles_x256(C::sys_hz, s.baud, s.off_ppm), 6, static_cast<uint8_t>(pace->cycles - 1u));
        }
        if (!pace) {
            return false;
        }
        brio::PioSmConfig c{};
        c.clock = pace->divider;
        c.in_base = pad_of(s.line);
        c.autopush = true;
        c.push_threshold = uart_samples(s);
        c.fifo_join = brio::PioFifoJoin::rx;
        if (!Place::take(uart_rx_program(s, pace->cycles), c)) {
            return false;
        }
        settings_ = s;
        wanted_ = wanted;
        Dma::template collect<Sm>(words_.data(), wanted);
        Place::start();
        return true;
    }
    static uint32_t received() { return wanted_ - (Place::taken() ? Dma::left() : 0u); }
    static bool done() { return Place::taken() && Dma::left() == 0u; }
    /// Frame `i` of those received; it stays readable until the next arm().
    static UartFrame frame(uint32_t i) {
        return uart_frame(settings_, words_[i] >> (32u - uart_samples(settings_)));
    }
    static void release() {
        if (Place::taken()) {
            wanted_ = received();
            Dma::stop();
            Place::release();
        }
    }

private:
    static inline std::array<uint32_t, frames> words_{};
    static inline UartSettings settings_{};
    static inline uint32_t wanted_ = 0;
};

} // namespace partner
