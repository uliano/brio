// The RECORDER: the ten nets sampled into memory from a trigger on, and
// what can be read off the samples. It knows no protocol and drives
// nothing, so it stands beside any loop and any other role.
//
//     static uint32_t memory[4000];
//     using R = partner::Recorder<Board, 0, 0, 0>;
//     R::arm({.trigger = partner::Edge{partner::Net::nss, false}}, memory);
//     ...                                                  // the transfer to look at
//     const partner::Samples s = R::samples();
//     const partner::Spread p = partner::periods(s, partner::Net::sck);
//
// WHAT IT TAKES: three instructions, one machine with its receive FIFO of
// eight words, one DMA channel, no net.
//
// ITS CYCLES. Two WAITs find the trigger's edge, then one IN of ten pins a
// machine cycle, for ever, three samples to a word. A machine cycle is
// `every` cycles of clk_sys, and the first sample shows the nets as they stood
// 1 to 2 TIMES `every` cycles after the trigger's edge: the WAIT sees the edge
// up to one machine cycle after the synchronizer gave it, and the IN comes one
// machine cycle after that WAIT. So the edge that triggers is never in the
// samples; everything from 2 times `every` cycles after it is, and at `every`
// = 100 up to the first 200 cycles, 1.3 us, are not. Sample 0's time after the
// trigger is known to `every` cycles and no better.
//
// ITS RATE. One sample every `every` cycles of clk_sys, from 1: at 150 MHz a
// sample each 6.67 ns, so an edge is placed to one sample and the shortest
// level surely seen lasts one sample's time. A word leaves every three
// cycles at full speed; the DMA moves one a cycle and the FIFO forgives it
// 21 cycles of delay, so no sample is lost while the channel is not starved
// that long. It does not say so if one is: the machine would only wait, and
// what follows would stand closer to what came before; a wave of a known
// period on a free net is the proof. Four kilobytes hold 3072 samples, 20
// microseconds at full speed.
//
// The trigger's own edge is looked for once a machine cycle: with `every`
// above 1, a pulse shorter than that may pass unseen.

#pragma once

#include <stdint.h>

#include <optional>
#include <span>

#include "nets.hpp"

namespace partner {

struct RecorderSettings {
    /// The edge that starts it, or with `level` true the level itself,
    /// already there or yet to come (`rising` = high). None: at arm().
    std::optional<Edge> trigger{};
    bool level = false;
    uint16_t every = 1;             ///< clk_sys cycles from one sample to the next, 1..65535
};

inline constexpr uint8_t samples_per_word = 3;

/// What a recording holds, for the plain functions below.
struct Samples {
    std::span<const uint32_t> words{};
    uint32_t every = 1;             ///< clk_sys cycles between two samples

    constexpr uint32_t size() const { return static_cast<uint32_t>(words.size()) * samples_per_word; }
    /// The ten nets at sample `i`, net n in bit n.
    constexpr uint16_t at(uint32_t i) const {
        // IN shifts right: the first of three lands lowest, above the two
        // bits thirty leave empty.
        return static_cast<uint16_t>((words[i / samples_per_word] >> (2u + net_count * (i % samples_per_word))) &
                                     ((1u << net_count) - 1u));
    }
    constexpr bool level(Net net, uint32_t i) const { return (at(i) & bit_of(net)) != 0u; }
};

constexpr brio::PioProgram<3> recorder_program(const RecorderSettings& s) {
    Listing<3> l{};
    const Edge e = s.trigger.value_or(Edge{});
    l.add(wait_for(e.net, !e.rising));
    l.add(wait_for(e.net, e.rising));
    const uint8_t sample = l.add(brio::pio_in(brio::PioIn::pins, net_count));
    l.wrap_to(sample);
    return l.program;
}

template <Chip C, uint8_t block, uint8_t sm, uint8_t dma>
struct Recorder {
    Recorder() = delete;
    using Place = Seat<C, block, sm>;
    using Sm = typename Place::Sm;
    using Dma = typename C::template Dma<dma>;

    /// Waiting for the trigger, to fill `memory` whole; it stays the
    /// recorder's until done() or release(). Refused for no memory, or for
    /// an `every` of zero.
    static bool arm(const RecorderSettings& s, std::span<uint32_t> memory) {
        release();
        if (memory.empty() || s.every == 0u) {
            return false;
        }
        brio::PioSmConfig c{};
        c.clock = {s.every, 0};
        c.in_base = first_pad;
        c.in_shift_right = true;
        c.autopush = true;
        c.push_threshold = net_count * samples_per_word;
        c.fifo_join = brio::PioFifoJoin::rx;
        // The entry is where the trigger puts it: past both WAITs, or past
        // the one that would ask for the edge's other side first.
        const uint8_t entry = !s.trigger ? 2u : s.level ? 1u : 0u;
        if (!Place::take(recorder_program(s), c)) {
            return false;
        }
        Place::jump(entry);
        memory_ = memory;
        every_ = s.every;
        Dma::template collect<Sm>(memory.data(), static_cast<uint32_t>(memory.size()));
        Place::start();
        return true;
    }
    /// The memory is full.
    static bool done() { return !memory_.empty() && Dma::left() == 0u; }
    /// What was recorded so far: the whole memory once done().
    static Samples samples() {
        const uint32_t have = memory_.empty() ? 0u : static_cast<uint32_t>(memory_.size()) - Dma::left();
        return {memory_.first(have), every_};
    }
    /// Stopped; the samples stay in the caller's memory.
    static void release() {
        if (Place::taken()) {
            Dma::stop();
            Place::release();
        }
        memory_ = {};
    }

private:
    static inline std::span<uint32_t> memory_{};
    static inline uint32_t every_ = 1;
};

// ---- readings ---------------------------------------------------------------
//
// Every one counts in samples; `every` turns them into cycles of clk_sys. The
// plain functions each go over the samples anew, with a division a sample:
// for short recordings and for a PC. figures() has all of it from one pass and
// is what a loop with a watch to keep asks for.

/// The least, the greatest and the sum of `count` lengths.
struct Spread {
    uint32_t least = 0;
    uint32_t greatest = 0;
    uint64_t sum = 0;
    uint32_t count = 0;

    constexpr void add(uint32_t v) {
        least = count == 0u || v < least ? v : least;
        greatest = v > greatest ? v : greatest;
        sum += v;
        ++count;
    }
    /// The mean in 1/1000 of a sample.
    constexpr uint64_t mean_milli() const { return count == 0u ? 0u : (sum * 1000u + count / 2u) / count; }
};

/// The first sample at or after `from` that shows the net's edge: the new
/// level, the sample before it the old. Sample 0 shows none.
constexpr std::optional<uint32_t> next_edge(const Samples& s, Edge e, uint32_t from = 0) {
    for (uint32_t i = from == 0u ? 1u : from; i < s.size(); ++i) {
        if (s.level(e.net, i) == e.rising && s.level(e.net, i - 1u) != e.rising) {
            return i;
        }
    }
    return {};
}
/// How many such edges, in samples [from, to).
constexpr uint32_t edges(const Samples& s, Edge e, uint32_t from = 0, uint32_t to = ~0u) {
    uint32_t n = 0;
    for (auto at = next_edge(s, e, from); at && *at < to; at = next_edge(s, e, *at + 1u)) {
        ++n;
    }
    return n;
}
/// From each rising edge to the next.
constexpr Spread periods(const Samples& s, Net net) {
    Spread p{};
    auto last = next_edge(s, {net, true});
    while (last) {
        const auto next = next_edge(s, {net, true}, *last + 1u);
        if (next) {
            p.add(*next - *last);
        }
        last = next;
    }
    return p;
}
/// The time at `level` of every pulse whose two edges are in the samples.
constexpr Spread widths(const Samples& s, Net net, bool level) {
    Spread p{};
    for (auto up = next_edge(s, {net, level}); up;) {
        const auto down = next_edge(s, {net, !level}, *up + 1u);
        if (!down) {
            break;
        }
        p.add(*down - *up);
        up = next_edge(s, {net, level}, *down + 1u);
    }
    return p;
}
/// From each edge `from` to the first edge `to` that is not before it. An
/// edge `from` with another of its kind before the answer counts from the
/// later one.
constexpr Spread delays(const Samples& s, Edge from, Edge to) {
    Spread p{};
    auto a = next_edge(s, from);
    while (a) {
        const auto b = next_edge(s, to, *a);
        if (!b) {
            break;
        }
        auto again = next_edge(s, from, *a + 1u);
        while (again && *again <= *b) {
            a = again;
            again = next_edge(s, from, *a + 1u);
        }
        p.add(*b - *a);
        a = again;
    }
    return p;
}

/// What figures() is asked for: one net's edges, and the way from one edge to
/// another. Either may be left out; `from` and `to` go together.
struct Asked {
    std::optional<Net> net{};
    std::optional<Edge> from{};
    std::optional<Edge> to{};
};
/// The same numbers as edges(), periods(), widths(net, true) and delays().
struct Figures {
    uint32_t rises = 0;
    uint32_t falls = 0;
    Spread periods{};
    Spread highs{};
    Spread delays{};
};

/// All that is asked, from one pass over the recording's words: each word is
/// read once and compared with itself one sample earlier, so three samples
/// without an edge of the nets asked for cost one test, and nothing divides.
/// `words` is anything that yields the words in order.
template <typename Words>
constexpr Figures figures(const Words& words, const Asked& asked) {
    constexpr uint32_t thrice = 1u | (1u << net_count) | (1u << (2u * net_count));
    const uint32_t net = asked.net ? bit_of(*asked.net) : 0u;
    const bool both = asked.from && asked.to;
    const uint32_t from = both ? bit_of(asked.from->net) : 0u;
    const uint32_t to = both ? bit_of(asked.to->net) : 0u;
    const uint32_t from_level = both && asked.from->rising ? from : 0u;
    const uint32_t to_level = both && asked.to->rising ? to : 0u;
    const uint32_t looked = (net | from | to) * thrice;

    Figures f{};
    uint32_t rose = 0;             // the net's last rise, when f.rises says there was one
    uint32_t left = 0;             // the last edge `from` still without its `to`
    bool under_way = false;
    uint32_t at = 0;
    uint32_t last = 0;             // the ten nets one sample before the word's first
    bool first = true;
    for (const uint32_t word : words) {
        uint32_t now = word >> 2u;                 // three times ten nets, the earliest lowest
        if (first) {
            last = now & ((1u << net_count) - 1u);
            first = false;
        }
        uint32_t moved = (now ^ ((now << net_count) | last)) & looked;
        last = now >> (2u * net_count);
        for (uint32_t i = at; moved != 0u; ++i, moved >>= net_count, now >>= net_count) {
            if ((moved & net) != 0u) {
                if ((now & net) != 0u) {
                    if (f.rises != 0u) {
                        f.periods.add(i - rose);
                    }
                    ++f.rises;
                    rose = i;
                } else {
                    if (f.rises != 0u) {
                        f.highs.add(i - rose);
                    }
                    ++f.falls;
                }
            }
            if ((moved & from) != 0u && (now & from) == from_level) {
                left = i;
                under_way = true;
            }
            if (under_way && (moved & to) != 0u && (now & to) == to_level) {
                f.delays.add(i - left);
                under_way = false;
            }
        }
        at += samples_per_word;
    }
    return f;
}

} // namespace partner
