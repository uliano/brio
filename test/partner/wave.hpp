// The WAVE: a net clocked by the partner. Two programs, one machine each.
//
// Wave: exactly n pulses of a width and a pause given in cycles, or pulses
// without end, or one pulse after each edge of another net.
//
//     // ten pulses of 1 MHz at 30 % from the moment rdy rises
//     W::arm({.out = Net::sck, .low = 105, .high = 45, .pulses = 10, .after = Edge{Net::rdy, true}});
//
// Quadrature: n steps of an encoder's two lines, either way round, from any
// of the four phases, and it stays at the last.
//
// WHAT THEY TAKE: the wave eight instructions and one net; the quadrature
// three instructions, two nets that are neighbours in the order of Net, and a
// DMA channel for its sequence. Both drive their nets from arm() on, the wave
// at its idle level, the quadrature at the phase it starts from.
//
// THEIR CYCLES. The wave: the first pulse begins `low` + 3 to 4 cycles after
// the edge it waited for (two of the synchronizer, one for the WAIT, one for
// the instruction after it), and from there on every `low` and every `high`
// lasts what it says to the cycle. The quadrature: the first step 3 to 4
// cycles of its machine after the edge, then one every `step` cycles.
//
// THE EDGE a role waits for is looked for once a cycle of its machine: the net
// must stay a whole one at each of the two levels, or the edge may pass unseen
// and the role waits on. The wave's machine is never divided, so one cycle of
// clk_sys is enough. The quadrature's is above 32 cycles a step, and there it
// is step / 32 rounded up: 5 cycles (33 ns) at a step of 1 us, 4688 (31 us) at
// a step of 1 ms.
//
// THEIR RATE. The wave's shortest pause is 2 cycles and its shortest pulse 3,
// the loops that count them: 30 MHz at most, 25 MHz with even sides, in steps
// of one cycle (6.67 ns). One pulse after EVERY edge takes `low` + `high` + 4
// cycles, and an edge that comes sooner is not answered. The quadrature: a
// step a cycle at most; above 32 cycles a step the machine is divided, and
// where the divider is no whole number an edge stands up to a cycle off.

#pragma once

#include <stdint.h>

#include <array>
#include <optional>

#include "nets.hpp"

namespace partner {

struct WaveSettings {
    Net out = Net::sck;
    uint32_t low = 2;               ///< cycles at the idle level before each pulse, from 2
    uint32_t high = 3;              ///< cycles of each pulse, from 3
    uint32_t pulses = 1;            ///< 0: without end
    bool inverted = false;          ///< idle high, the pulses low
    std::optional<Edge> after{};    ///< the edge that starts it; none: at arm()
    bool again = false;             ///< one pulse after every such edge, not after the first alone
};

/// A clock of `hz` with `duty` per cent high, as the wave's two lengths: the
/// nearest whole numbers of cycles, nothing when the wave cannot make it.
constexpr std::optional<WaveSettings> wave_of(uint32_t sys_hz, Net out, uint32_t hz, uint8_t duty, uint32_t pulses) {
    if (hz == 0u || duty >= 100u) {
        return {};
    }
    const uint32_t period = (sys_hz + hz / 2u) / hz;
    const uint32_t high = static_cast<uint32_t>((static_cast<uint64_t>(period) * duty + 50u) / 100u);
    if (high < 3u || period - high < 2u) {
        return {};
    }
    return WaveSettings{.out = out, .low = period - high, .high = high, .pulses = pulses};
}

struct WaveProgram {
    Listing<8> code{};
    uint8_t halt = 0xFF;            ///< none for a wave without end
    uint32_t x = 0;
    uint32_t osr = 0;
    uint32_t isr = 0;
};

constexpr WaveProgram wave_program(const WaveSettings& s) {
    using namespace brio;
    WaveProgram p{};
    Listing<8>& l = p.code;
    l.program.side = {.count = 1};
    const uint8_t idle = s.inverted ? 1u : 0u;
    const uint8_t pulse = s.inverted ? 0u : 1u;
    if (s.after) {
        l.add(wait_for(s.after->net, !s.after->rising), idle);
        l.add(wait_for(s.after->net, s.after->rising), idle);
    }
    const uint8_t loop = l.add(pio_mov(PioMovTo::y, PioMovFrom::osr), idle);
    l.add(pio_jmp(PioJmp::y_dec, l.here()), idle);                    // MOV, Y + 1 times this: `low` cycles
    l.add(pio_mov(PioMovTo::y, PioMovFrom::isr), pulse);
    l.add(pio_jmp(PioJmp::y_dec, l.here()), pulse);
    const bool endless = s.pulses == 0u;
    l.add(pio_jmp(s.again || endless ? PioJmp::always : PioJmp::x_dec, s.again ? uint8_t{0} : loop), pulse);
    if (!s.again && !endless) {
        p.halt = l.add(pio_jmp(PioJmp::always, l.here()), idle);
    }
    l.wrap_to(0);
    p.osr = s.low - 2u;
    p.isr = s.high - 3u;                                              // MOV, the loop, the last JMP
    p.x = s.pulses - 1u;
    return p;
}

template <Chip C, uint8_t block, uint8_t sm>
struct Wave {
    Wave() = delete;
    using Place = Seat<C, block, sm>;

    /// Refused for a pause under 2 cycles or a pulse under 3, for `again`
    /// without an edge or with more than one pulse, for an edge of its own
    /// net, and for a net another role drives.
    static bool arm(const WaveSettings& s) {
        release();
        if (s.low < 2u || s.high < 3u || (s.again && (!s.after || s.pulses != 1u)) || (s.after && s.after->net == s.out)) {
            return false;
        }
        const WaveProgram p = wave_program(s);
        brio::PioSmConfig c{};
        c.sideset_base = pad_of(s.out);
        const uint16_t out = bit_of(s.out);
        if (!Place::take(p.code.program, c, out)) {
            return false;
        }
        halt_ = p.halt;
        Place::load(brio::PioOut::isr, p.isr);
        Place::load(brio::PioOut::x, p.x);
        Place::load_osr(p.osr);
        Place::hold(s.inverted ? out : uint16_t{0}, out);
        Place::start();
        return true;
    }
    /// The last pulse over; never for a wave without end or one that answers
    /// every edge.
    static bool done() { return Place::taken() && Place::at() == halt_; }
    static void release() { Place::release(); }

private:
    static inline uint8_t halt_ = 0;
};

// ---- the encoder's two lines ------------------------------------------------

struct QuadratureSettings {
    Net a = Net::miso;
    Net b = Net::mosi;              ///< a's neighbour, on either side
    uint32_t steps = 4;
    bool forward = true;            ///< a leads b: 00, 10, 11, 01 as (a, b)
    uint8_t from = 0;               ///< the phase it starts at, 0..3 of that list
    uint32_t step = 150;            ///< cycles from one step to the next
    std::optional<Edge> after{};    ///< the edge that starts it; none: at arm()
};

/// The two lines at phase `phase`, a in bit 0 and b in bit 1.
constexpr uint8_t quadrature_lines(uint8_t phase) {
    constexpr std::array<uint8_t, 4> lines{0b00, 0b01, 0b11, 0b10};
    return lines[phase & 3u];
}

constexpr brio::PioProgram<3> quadrature_program(const std::optional<Edge>& after, uint8_t cycles) {
    Listing<3> l{};
    const Edge e = after.value_or(Edge{});
    l.add(wait_for(e.net, !e.rising));
    l.add(wait_for(e.net, e.rising));
    const uint8_t step = l.add(brio::pio_delay(brio::pio_out(brio::PioOut::pins, 2), static_cast<uint8_t>(cycles - 1u)));
    l.wrap_to(step);
    return l.program;
}

template <Chip C, uint8_t block, uint8_t sm, uint8_t dma, uint16_t words = 64>
struct Quadrature {
    Quadrature() = delete;
    using Place = Seat<C, block, sm>;
    using Sm = typename Place::Sm;
    using Dma = typename C::template Dma<dma>;
    static constexpr uint32_t most_steps = 16u * words;

    /// Refused for nets that are not neighbours (one OUT writes both, and
    /// its pins are a run), for no step or more than most_steps, and for a
    /// step longer than a divided machine counts: 2^21 cycles, 14 ms.
    static bool arm(const QuadratureSettings& s) {
        release();
        const uint8_t a = number(s.a);
        const uint8_t b = number(s.b);
        const auto pace = pace_of(static_cast<uint64_t>(s.step) * 256u);
        if ((a + 1u != b && b + 1u != a) || s.steps == 0u || s.steps > most_steps || !pace) {
            return false;
        }
        const bool swapped = b < a;
        const auto pins = [&](uint32_t steps_done) {
            const uint32_t turned = s.forward ? s.from + steps_done : s.from + 4u - (steps_done & 3u);
            const uint8_t lines = quadrature_lines(static_cast<uint8_t>(turned & 3u));
            return static_cast<uint32_t>(swapped ? ((lines & 1u) << 1) | (lines >> 1) : lines);
        };
        const uint32_t used = (s.steps + 15u) / 16u;
        for (uint32_t w = 0; w < used; ++w) {
            sequence_[w] = 0;
            for (uint32_t k = 0; k < 16u; ++k) {
                const uint32_t step = w * 16u + k + 1u;
                // Past the last step the lines stay: the word is filled with
                // steps that move nothing.
                sequence_[w] |= pins(step < s.steps ? step : s.steps) << (2u * k);
            }
        }
        brio::PioSmConfig c{};
        c.clock = pace->divider;
        c.out_base = pad_of(swapped ? s.b : s.a);
        c.out_count = 2;
        c.autopull = true;
        c.fifo_join = brio::PioFifoJoin::tx;
        const uint16_t both = static_cast<uint16_t>(bit_of(s.a) | bit_of(s.b));
        const uint16_t levels = static_cast<uint16_t>(pins(0) << number(swapped ? s.b : s.a));
        if (!Place::take(quadrature_program(s.after, pace->cycles), c, both)) {
            return false;
        }
        phase_ = static_cast<uint8_t>((s.forward ? s.from + s.steps : s.from + 4u - (s.steps & 3u)) & 3u);
        if (!s.after) {
            Place::jump(2);
        }
        Place::hold(levels, both);
        Dma::template feed<Sm>(sequence_.data(), used);
        if (!Place::primed()) {
            release();
            return false;
        }
        Place::start();
        return true;
    }
    /// How long, in cycles, a level of `after`'s net must stand to be seen;
    /// nothing for settings arm() refuses.
    static constexpr std::optional<uint32_t> stays(const QuadratureSettings& s) {
        const auto pace = pace_of(static_cast<uint64_t>(s.step) * 256u);
        return pace ? std::optional<uint32_t>{seen_after(*pace)} : std::nullopt;
    }
    /// Every step made and its time over. The steps go out sixteen to a word
    /// and the last word is played whole, so it says so up to fifteen steps'
    /// time after the last of them.
    static bool done() { return Place::taken() && Dma::left() == 0u && Sm::tx_stalled(); }
    /// The phase it stops at: what the next one starts `from`.
    static uint8_t phase() { return phase_; }
    static void release() {
        if (Place::taken()) {
            Dma::stop();
            Place::release();
        }
    }

private:
    static inline std::array<uint32_t, words> sequence_{};
    static inline uint8_t phase_ = 0;
};

} // namespace partner
