// The two ends of an SPI link: a client that answers a host, and a host that
// clocks a client, four to thirty-two bits a frame.
//
//     Client::arm({.mode = 3, .bits = 16}, answers);             // then the board's host clocks
//     while (!Client::done()) {}
//     const uint32_t heard = Client::frame(0);
//
//     Host::arm({.format = {.mode = 0}, .hz = 5'000'000, .after = Edge{Net::rdy, true}}, frames);
//
// WHAT THEY TAKE. The client seven instructions and the miso net; the host
// fourteen, and sck, mosi and nss. Each one machine and two DMA channels. One
// frame of memory is one word each way, right-aligned, whatever its length.
//
// THE CLIENT'S CYCLES. MISO is let go of until the select, and driven 3 to 4
// cycles after it, with the first bit when CPHA is 0. Then, for every bit, one
// WAIT and one more instruction on each edge of the clock: the answer's next
// bit leaves 3 to 4 cycles after the edge that shifts it, 20 to 27 ns at 150
// MHz, and MOSI is taken as it stood 1 to 2 cycles after the edge that samples
// it.
//
// THE CEILINGS BELOW ARE THE MODEL'S. They count this program's cycles, which
// are exact, and 14 ns for the pads and the wires, there and back: no
// document's figure but the one with which the model (brio/host/sim_pio.hpp)
// agrees with two PIO clients measured over bare wires against a Raspberry Pi
// chip's own SPI (docs/rp2040/spi.md, docs/rp2350/spi.md). The harness has an
// ST part at the other end, longer wires and a series resistor: its own
// ceilings are to be measured on it, and until then a loop runs a rate below
// these.
//
// THE CLIENT'S CEILING is its answer: it must cross the pads and the wire,
// there and back, and stand at the host before the next edge, so half a period
// of the clock must last four cycles and the pads' time: 12 MHz at 150 MHz.
// Listening alone, half a period of two cycles is enough whatever the pads
// take: 37 MHz.
//
// THE CLIENT COUNTS CLOCKS, not selects. It waits for the first select and
// from there on takes frames of `bits` clocks as they come, the select held
// between them or not; one cut short in the middle of a frame leaves it
// that many bits out of step until it is armed again.
//
// THE HOST'S CYCLES. A half period is 2 to 16 cycles of its machine (3 to 16
// when CPHA is 1), as many as fit, times a whole divider, so its edges have no
// jitter; the rate is at or under the one asked for, not always the nearest,
// and hz() says which. After an edge it waited for, the select falls 5 to 6
// cycles later (the synchronizer's two, then the PULL, the SET of the bit count
// and the SET of the select, each a cycle after the one before, times the
// divider); the clock starts at least half a period after it.
//
// THAT EDGE IS LOOKED FOR ONCE A CYCLE OF THE MACHINE, so the net must stay a
// whole one at each of the two levels, or the edge may pass unseen and the host
// waits on: one cycle of clk_sys from 4.7 MHz up, 47 cycles (313 ns) at 100
// kHz, half a period over 16 rounded up at any rate.
//
// MISO is taken as it stood three cycles before the end of the half period that
// follows its sampling edge, four when CPHA is 1.
//
// THE HOST'S CEILING, the model's too. By the program 37.5 MHz, 25 with CPHA 1.
// By the answer, which leaves at one edge and must stand three cycles (four)
// before the same edge a period later: a period lasts those cycles, the pads'
// 14 ns and what the client takes from its clock to its output, so for one that
// takes nothing 25 MHz, 18.75 with CPHA 1.
//
// WHAT THE HOST CANNOT DO: frames that touch. Between two of them, the select
// held, the clock rests half a period and two machine cycles longer than
// between two bits; the gap asked for comes on top.

#pragma once

#include <stdint.h>

#include <array>
#include <optional>
#include <span>

#include "nets.hpp"

namespace partner {

struct SpiFormat {
    uint8_t mode = 0;               ///< CPOL in bit 1, CPHA in bit 0
    uint8_t bits = 8;               ///< a frame, 4..32
    bool lsb_first = false;
    bool select_high = false;       ///< the select's active level

    constexpr bool cpol() const { return (mode & 2u) != 0u; }
    constexpr bool cpha() const { return (mode & 1u) != 0u; }
    constexpr bool valid() const { return mode < 4u && bits >= 4u && bits <= 32u; }
    /// A frame as the shift registers want it, and back.
    constexpr uint32_t out(uint32_t frame) const { return lsb_first ? frame : frame << (32u - bits); }
    constexpr uint32_t in(uint32_t word) const { return lsb_first ? word >> (32u - bits) : word; }
};

/// The shift registers and pins both ends share.
constexpr brio::PioSmConfig spi_config(const SpiFormat& f, Net out, Net in) {
    brio::PioSmConfig c{};
    c.out_shift_right = c.in_shift_right = f.lsb_first;
    c.autopush = true;
    c.push_threshold = c.pull_threshold = f.bits;
    c.out_base = pad_of(out);
    c.out_count = 1;
    c.in_base = pad_of(in);
    return c;
}

constexpr brio::PioProgram<7> spi_client_program(const SpiFormat& f) {
    using namespace brio;
    Listing<7> l{};
    const bool leading = !f.cpol();
    if (!f.cpha()) {
        l.add(pio_out(PioOut::pins, 1));                              // the first bit, before the select shows it
    }
    l.add(wait_for(Net::nss, f.select_high));
    l.add(pio_set(PioSetTo::pindirs, 1));
    const uint8_t bit = l.add(wait_for(Net::sck, leading));
    if (f.cpha()) {
        l.add(pio_out(PioOut::pins, 1));
        l.add(wait_for(Net::sck, !leading));
        l.add(pio_in(PioIn::pins, 1));
    } else {
        l.add(pio_in(PioIn::pins, 1));
        l.add(wait_for(Net::sck, !leading));
        l.add(pio_out(PioOut::pins, 1));
    }
    l.wrap_to(bit);
    return l.program;
}

template <Chip C, uint8_t block, uint8_t sm, uint8_t dma_out, uint8_t dma_in, uint16_t frames = 256>
struct SpiClient {
    SpiClient() = delete;
    using Place = Seat<C, block, sm>;
    using Sm = typename Place::Sm;
    using DmaOut = typename C::template Dma<dma_out>;
    using DmaIn = typename C::template Dma<dma_in>;

    /// Waiting for the select, to answer `answers` and hear as many frames.
    static bool arm(const SpiFormat& f, std::span<const uint32_t> answers) {
        release();
        if (!f.valid() || answers.empty() || answers.size() > frames) {
            return false;
        }
        for (size_t i = 0; i < answers.size(); ++i) {
            out_[i] = f.out(answers[i]);
        }
        brio::PioSmConfig c = spi_config(f, Net::miso, Net::mosi);
        c.autopull = true;
        c.set_base = pad_of(Net::miso);
        c.set_count = 1;
        if (!Place::take(spi_client_program(f), c, bit_of(Net::miso))) {
            return false;
        }
        Place::hold(0, 0);
        format_ = f;
        wanted_ = static_cast<uint32_t>(answers.size());
        DmaIn::template collect<Sm>(in_.data(), wanted_);
        DmaOut::template feed<Sm>(out_.data(), wanted_);
        Place::start();
        return true;
    }
    static uint32_t received() { return wanted_ - (Place::taken() ? DmaIn::left() : 0u); }
    /// As many frames heard as answers were given.
    static bool done() { return Place::taken() && DmaIn::left() == 0u; }
    static uint32_t frame(uint32_t i) { return format_.in(in_[i]); }
    static void release() {
        if (Place::taken()) {
            wanted_ = received();
            DmaOut::stop();
            DmaIn::stop();
            Place::release();
        }
    }

private:
    static inline std::array<uint32_t, frames> out_{};
    static inline std::array<uint32_t, frames> in_{};
    static inline SpiFormat format_{};
    static inline uint32_t wanted_ = 0;
};

// ---- the host ---------------------------------------------------------------

struct SpiHostSettings {
    SpiFormat format{};
    uint32_t hz = 1'000'000;        ///< the clock is at or under it: hz()
    bool pulsed = false;            ///< the select let go of between frames; else held to the end
    uint8_t gap = 0;                ///< half periods of rest after each frame, 0..32
    std::optional<Edge> after{};    ///< the edge that starts it; none: at arm()
};

/// Half a period: `cycles` of a machine divided by `divider`.
struct SpiHalf {
    uint8_t cycles = 0;
    uint16_t divider = 1;
    constexpr uint32_t whole() const { return static_cast<uint32_t>(cycles) * divider; }
};
constexpr std::optional<SpiHalf> spi_half(uint32_t sys_hz, uint32_t hz, bool cpha) {
    if (hz == 0u) {
        return {};
    }
    const uint32_t half = (sys_hz + 2u * hz - 1u) / (2u * hz);        // rounded up: never faster than asked
    const uint32_t divider = (half + 15u) / 16u;
    const uint32_t cycles = (half + divider - 1u) / divider;
    if (cycles < (cpha ? 3u : 2u) || divider > 65535u) {
        return {};
    }
    return SpiHalf{static_cast<uint8_t>(cycles), static_cast<uint16_t>(divider)};
}

constexpr brio::PioProgram<14> spi_host_program(const SpiHostSettings& s, uint8_t half) {
    using namespace brio;
    Listing<14> l{};
    const SpiFormat& f = s.format;
    l.program.side = {.count = 1};
    const uint8_t idle = f.cpol() ? 1u : 0u;
    const uint8_t active = f.cpol() ? 0u : 1u;
    const uint8_t rest = static_cast<uint8_t>(half - 1u);
    if (s.after) {
        l.add(wait_for(s.after->net, !s.after->rising), idle);
        l.add(wait_for(s.after->net, s.after->rising), idle);
    }
    const uint8_t frame = l.add(pio_pull(false, true), idle);         // it waits here for a frame, the clock at rest
    l.add(pio_set(PioSetTo::x, static_cast<uint8_t>(f.bits - 1u)), idle);
    l.add(pio_set(PioSetTo::pins, f.select_high ? 1 : 0), idle, rest);
    // A bit. MISO is taken on the last cycle of the half period after its
    // sampling edge, not on the edge: the answer has that much longer.
    uint8_t bit = 0;
    if (f.cpha()) {
        bit = l.add(pio_out(PioOut::pins, 1), active, rest);
        l.add(pio_nop(), idle, static_cast<uint8_t>(half - 3u));
        l.add(pio_in(PioIn::pins, 1), idle);
    } else {
        bit = l.add(pio_out(PioOut::pins, 1), idle, static_cast<uint8_t>(half - 2u));
        l.add(pio_nop(), active, static_cast<uint8_t>(half - 2u));
        l.add(pio_in(PioIn::pins, 1), active);
    }
    l.add(pio_jmp(PioJmp::x_dec, bit), idle);
    if (s.pulsed) {
        l.add(pio_nop(), idle, rest);
        l.add(pio_set(PioSetTo::pins, f.select_high ? 0 : 1), idle);
    }
    if (s.gap != 0u) {
        l.add(pio_set(PioSetTo::y, static_cast<uint8_t>(s.gap - 1u)), idle);
        l.add(pio_jmp(PioJmp::y_dec, l.here()), idle, rest);
    }
    l.wrap_to(frame);
    return l.program;
}

template <Chip C, uint8_t block, uint8_t sm, uint8_t dma_out, uint8_t dma_in, uint16_t frames = 256>
struct SpiHost {
    SpiHost() = delete;
    using Place = Seat<C, block, sm>;
    using Sm = typename Place::Sm;
    using DmaOut = typename C::template Dma<dma_out>;
    using DmaIn = typename C::template Dma<dma_in>;

    /// Clock, data and select driven, at rest, and `values` to send. Refused
    /// for a rate whose half period is shorter than the program's two cycles
    /// (three with CPHA 1), 75 and 37.5 MHz, or under 72 Hz, and for a gap
    /// above 32; hz() says the rate the others came to.
    static bool arm(const SpiHostSettings& s, std::span<const uint32_t> values) {
        release();
        const auto half = spi_half(C::sys_hz, s.hz, s.format.cpha());
        if (!s.format.valid() || !half || s.gap > 32u || values.empty() || values.size() > frames) {
            return false;
        }
        for (size_t i = 0; i < values.size(); ++i) {
            out_[i] = s.format.out(values[i]);
        }
        brio::PioSmConfig c = spi_config(s.format, Net::mosi, Net::miso);
        c.clock = {half->divider, 0};
        c.sideset_base = pad_of(Net::sck);
        c.set_base = pad_of(Net::nss);
        c.set_count = 1;
        const uint16_t drives = static_cast<uint16_t>(bit_of(Net::sck) | bit_of(Net::mosi) | bit_of(Net::nss));
        const uint16_t levels = static_cast<uint16_t>((s.format.cpol() ? bit_of(Net::sck) : 0u) |
                                                      (s.format.select_high ? 0u : bit_of(Net::nss)));
        if (!Place::take(spi_host_program(s, half->cycles), c, drives)) {
            return false;
        }
        Place::hold(levels, drives);
        format_ = s.format;
        half_ = *half;
        wanted_ = static_cast<uint32_t>(values.size());
        DmaIn::template collect<Sm>(in_.data(), wanted_);
        DmaOut::template feed<Sm>(out_.data(), wanted_);
        if (!Place::primed()) {
            release();
            return false;
        }
        Place::start();
        return true;
    }
    /// Every frame sent and heard. A held select is let go of here, and with
    /// CPHA 0 that may be a few cycles after the clock's last edge.
    static bool done() {
        if (!Place::taken() || DmaIn::left() != 0u || !Sm::tx_stalled()) {
            return false;
        }
        Sm::pin_levels(pad_of(Net::nss), 1, !format_.select_high);
        return true;
    }
    static uint32_t received() { return wanted_ - (Place::taken() ? DmaIn::left() : 0u); }
    static uint32_t frame(uint32_t i) { return format_.in(in_[i]); }
    /// How long, in cycles, a level of `after`'s net must stand to be seen;
    /// nothing for a rate arm() refuses.
    static constexpr std::optional<uint32_t> stays(const SpiHostSettings& s) {
        const auto half = spi_half(C::sys_hz, s.hz, s.format.cpha());
        return half ? std::optional<uint32_t>{half->divider} : std::nullopt;
    }
    /// The clock it makes, in hertz.
    static uint32_t hz() { return C::sys_hz / (2u * half_.whole()); }
    static void release() {
        if (Place::taken()) {
            wanted_ = received();
            DmaOut::stop();
            DmaIn::stop();
            Place::release();
        }
    }

private:
    static inline std::array<uint32_t, frames> out_{};
    static inline std::array<uint32_t, frames> in_{};
    static inline SpiFormat format_{};
    static inline SpiHalf half_{};
    static inline uint32_t wanted_ = 0;
};

} // namespace partner
