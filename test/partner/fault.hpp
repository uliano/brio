// The FAULT: at the n-th edge of one net, after a time, ANOTHER net held at a
// level for a time or for so many edges, then let go. A stretched clock, a
// stuck data line, a glitch on a start bit, a select cut in the middle of a
// frame are all this one with other numbers:
//
//     // the select high for 2 us from the fourth clock of a frame on
//     F::arm({.watch = {Net::sck, true}, .count = 4, .hold = Net::nss, .level = true, .length = 300});
//
// WHAT IT TAKES: fifteen instructions, one machine, the net it holds. That
// net is the fault's from arm() on, and high impedance but while it is held.
//
// ITS CYCLES. The hold begins 3 to 4 cycles after the edge that is the n-th,
// plus `wait`: two of the synchronizer, one for the WAIT that sees it, one for
// the SET that turns the pad. For a time, it lasts `length` cycles to the
// cycle, from 1. For edges, it ends 3 to 4 cycles after the `length`-th edge
// of the watched net that follows, the same way round as those counted.
//
// ITS RATE. A counted period costs three instructions, WAIT for the side the
// count does not want, WAIT for the edge, JMP. So a period must last three
// cycles, and each of its sides one, for the synchronizer to show it: an even
// clock is counted up to 50 MHz at 150 MHz. A hold by edges with a `length`
// above 1 stands lower: between the edge that begins it and the search for the
// first that follows are the SET that holds and a MOV, so that period needs
// four cycles, 37.5 MHz; faster, the net is let go of an edge late.
//
// WHAT IT CANNOT DO. Against an output that drives the other way it is one
// output against another. A resistor in series with the output of the board
// under test makes the partner win and keeps both within their currents; with
// a bare wire only an open-drain line, a pulled one, or the level the driver
// already has can be held safely.

#pragma once

#include <stdint.h>

#include "nets.hpp"

namespace partner {

struct FaultSettings {
    Edge watch{};
    uint32_t count = 1;          ///< the edge that starts it, 1 the first after arm()
    uint32_t wait = 0;           ///< cycles more before the hold
    Net hold = Net::nss;
    bool level = false;
    bool by_edges = false;       ///< `length` counts edges of `watch`, not cycles
    uint32_t length = 1;
};

/// The program with the addresses its state is read from, and the values it
/// wants in X, Y and the OSR before the start.
struct FaultProgram {
    Listing<15> code{};
    uint8_t held = 0;            ///< the first instruction after the hold began
    uint8_t halt = 0;
    uint32_t x = 0;
    uint32_t y = 0;
    uint32_t osr = 0;
};

constexpr FaultProgram fault_program(const FaultSettings& s) {
    using namespace brio;
    FaultProgram p{};
    Listing<15>& l = p.code;
    const auto edge = [&](uint8_t delay) {
        l.add(wait_for(s.watch.net, !s.watch.rising));
        l.add(pio_delay(wait_for(s.watch.net, s.watch.rising), delay));
    };
    // `n` edges, the last without the JMP of the others so that what follows
    // comes at the same distance whatever n is.
    const auto edges = [&](uint32_t n, uint8_t delay) {
        if (n > 1u) {
            const uint8_t again = l.here();
            edge(0);
            l.add(pio_jmp(PioJmp::x_dec, again));
        }
        edge(delay);
    };
    p.x = s.count - 2u;
    const bool loops = s.wait > 31u;
    edges(s.count, loops ? uint8_t{0} : static_cast<uint8_t>(s.wait));
    if (loops) {
        l.add(pio_jmp(PioJmp::y_dec, l.here()));
        p.y = s.wait - 1u;
    }
    const bool short_one = !s.by_edges && s.length <= 32u;
    l.add(pio_delay(pio_set(PioSetTo::pindirs, 1), short_one ? static_cast<uint8_t>(s.length - 1u) : uint8_t{0}));
    p.held = l.here();
    if (s.by_edges) {
        if (s.length > 1u) {
            l.add(pio_mov(PioMovTo::x, PioMovFrom::osr));
            p.osr = s.length - 2u;
        }
        edges(s.length, 0);
    } else if (!short_one) {
        // SET, MOV, X + 1 times the JMP: the next instruction `length` later.
        l.add(pio_mov(PioMovTo::x, PioMovFrom::osr));
        l.add(pio_jmp(PioJmp::x_dec, l.here()));
        p.osr = s.length - 3u;
    }
    l.add(pio_set(PioSetTo::pindirs, 0));
    p.halt = l.add(pio_jmp(PioJmp::always, l.here()));
    l.wrap_to(0);
    return p;
}

template <Chip C, uint8_t block, uint8_t sm>
struct Fault {
    Fault() = delete;
    using Place = Seat<C, block, sm>;

    /// Waiting for the first edge. Refused for a count or a length of zero,
    /// for a hold that would end on edges of the net it holds, and for a net
    /// another role drives.
    static bool arm(const FaultSettings& s) {
        release();
        if (s.count == 0u || s.length == 0u || (s.by_edges && s.hold == s.watch.net)) {
            return false;
        }
        const FaultProgram p = fault_program(s);
        brio::PioSmConfig c{};
        c.set_base = pad_of(s.hold);
        c.set_count = 1;
        if (!Place::take(p.code.program, c, bit_of(s.hold))) {
            return false;
        }
        held_ = p.held;
        halt_ = p.halt;
        Place::load(brio::PioOut::x, p.x);
        Place::load(brio::PioOut::y, p.y);
        Place::load_osr(p.osr);
        Place::hold(s.level ? bit_of(s.hold) : uint16_t{0}, 0);
        Place::start();
        return true;
    }
    /// The hold began, and may be over.
    static bool struck() { return Place::taken() && Place::at() >= held_; }
    /// The net held and let go of again.
    static bool done() { return Place::taken() && Place::at() == halt_; }
    static void release() { Place::release(); }

private:
    static inline uint8_t held_ = 0;
    static inline uint8_t halt_ = 0;
};

} // namespace partner
