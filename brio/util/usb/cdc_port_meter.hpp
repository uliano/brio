/*
 * usb/cdc_port_meter.hpp
 *
 * The instruments the USB bench suites (the `test_<target>_usb` apps)
 * share over the CDC port of util/usb/cdc_port.hpp: what a write to the
 * port costs - its own cycles, the vector's pass its pend raises, apart,
 * and the guards it takes, which are none (the port's program side never
 * masks interrupts) -, the vector's cost a packet, and the device's half
 * of the halt letter. It is for a test suite, not for a program: the
 * suite types the port on a MeteredGuard (below) over its platform, so
 * every guard the port takes is counted, meters the controller's vector
 * with an IsrMeter (util/bench.hpp), and calls these from its letters
 * with a pump - the
 * function that turns its kernel (the device is an active object, and a
 * letter that waits turns it, or the device answers nothing).
 *
 *     using CdcPlatform = brio::MeteredGuard<P, Ruler>;
 *     using Port = brio::UsbCdcPort<brio::Usb, CdcPlatform>;
 *     const auto w = brio::cdc_port_write_costs<Port, CdcPlatform, Ruler, brio::Usb::LineGuard>(next, usb_meter, pump);
 *
 * Main context, interrupts enabled; each write waits for the port to be
 * idle, a tenth of a second at most, turning the kernel meanwhile, so the
 * measure ends with no host: `all_taken` is false then, and the figures
 * are not to be used.
 */

#pragma once

#include <stdint.h>

#include <span>

#include "util/bench.hpp"
#include "util/print.hpp"
#include "util/stream.hpp"
#include "util/test_wait.hpp"
#include "util/usb/cdc_port.hpp"

namespace brio {

/// Platform P with its critical section timed on ruler R while `on` is
/// set: how many guards were taken and the longest, from the ruler read
/// just after the mask to the one just before its restore, so the figure
/// leaves out the guard's own few instructions and the load and branch at
/// each end, and includes one read of the ruler. The counters are written with interrupts masked and read by
/// main context.
template <Platform P, CycleRuler R>
struct MeteredGuard : P {
    static inline volatile bool on = false;
    static inline volatile uint32_t entries = 0;
    static inline volatile uint32_t longest = 0;

    class CriticalSection {
    public:
        /// A guard type for kernel/shared.hpp: it masks interrupts for its lifetime.
        static constexpr bool masks_interrupts = true;

        [[gnu::always_inline]] CriticalSection() : t0_(on ? R::now() : 0u) {}
        [[gnu::always_inline]] ~CriticalSection() {
            if (on) {
                const uint32_t d = R::now() - t0_;
                entries = entries + 1u;
                if (d > longest) {
                    longest = d;
                }
            }
        }
        CriticalSection(const CriticalSection&) = delete;
        CriticalSection& operator=(const CriticalSection&) = delete;

    private:
        typename P::CriticalSection guard_{};   // constructed before t0_ is read, destroyed after the body above
        uint32_t t0_;
    };
};

/// The vector's cost over a phase that moved `bytes`: interrupts a packet
/// of 64, and the cycles of one interrupt and of one packet, from an
/// IsrMeter's count and cycles (util/bench.hpp: the core's own entry and
/// exit are outside them). Main context, after the phase.
template <ByteSink S>
void print_vector_cost(S s, uint32_t bytes, uint32_t entries, uint32_t cycles) {
    const uint32_t packets = (bytes + 63u) / 64u;
    print(s, "  ", packets, " packets, ", entries, " interrupts, ", entries != 0u ? cycles / entries : 0u,
          " cycles an interrupt, ", packets != 0u ? cycles / packets : 0u, " a packet", crlf);
}


/// Thirty-two writes of one full packet from idle: the guards they took
/// (counted by the port's MeteredGuard platform, the pass each pend
/// raised included), the write_bulk() call alone at its least and its
/// most, and the vector's pass its pend raised at its least and its most,
/// each in the ruler's cycles, over the writes whose window saw exactly
/// one entry. `passes` the vector's entries in the thirty-two windows -
/// one a write when nothing else wanted the vector - `unpassed` the
/// windows that saw none (the pend's pass had not run when the window
/// closed: a guard whose end does not take the vector at once, or a pend
/// lost) and `crowded` the windows that saw more than one.
struct CdcPortWrites {
    uint8_t writes = 0;
    uint32_t guards = 0;
    uint32_t call_least = 0xFFFF'FFFFu;
    uint32_t call_most = 0;
    uint32_t pass_least = 0xFFFF'FFFFu;
    uint32_t pass_most = 0;
    uint32_t passes = 0;
    uint8_t unpassed = 0;
    uint8_t crowded = 0;
    bool all_taken = true;   ///< every write was taken whole, the port idle before it
};

/// The write's own work and its pend's pass, timed apart: the write runs
/// inside the controller's LineGuard (`Line`: its line disabled at the
/// core's interrupt controller, or every interrupt masked on the QingKe
/// cores - no guard of the port's either way), so its pend leaves the
/// vector pending and
/// the call's interval holds the write alone - the copy into the ring,
/// the look at the packet in flight, the epoch's step and the pend's store.
/// The guard's end takes the vector before the next instruction (each
/// controller's LineGuard: the barrier its core asks after the enable),
/// so the meter's reads that follow it see the pass, and `meter`, the
/// suite's IsrMeter around the vector's body, gives that pass: the bytes
/// handed to the controller and the device's pass around them.
/// The core's exception entry and exit, and the meter's own stamps, are in
/// neither figure. Without the line held, the pend takes the vector inside
/// the call and the interval holds both, with the exception between.
/// `next` is a counting stream's next byte (each byte its predecessor plus
/// one): the packets carry it on, and it advances by what each write took,
/// so a host that judges the stream finds no hole a short write made.
template <typename Port, typename Guarded, CycleRuler R, typename Line, typename Meter, typename Pump>
CdcPortWrites cdc_port_write_costs(uint8_t& next, const Meter& meter, Pump pump) {
    CdcPortWrites w;
    uint8_t bytes[Port::packet];
    for (uint8_t k = 0; k < 32u; ++k) {
        for (uint32_t i = 0; i < Port::packet; ++i) {
            bytes[i] = static_cast<uint8_t>(next + i);
        }
        const bool idle = wait_until<R>(
            [&pump] {
                pump();
                return Port::tx_idle();
            },
            100'000u);
        Guarded::entries = 0;
        Guarded::on = true;
        uint32_t call = 0;
        uint32_t entries0 = 0;
        uint32_t cycles0 = 0;
        Taken taken{};
        {
            Line line;
            entries0 = meter.count();
            cycles0 = meter.cycles();
            const uint32_t t0 = R::now();
            taken = Port::write_bulk(std::span<const uint8_t>(bytes, Port::packet));
            call = R::now() - t0;
        }   // the line enabled: the pend's pass runs here
        const uint32_t pass = meter.cycles() - cycles0;
        const uint32_t entries = meter.count() - entries0;
        Guarded::on = false;
        next = static_cast<uint8_t>(next + taken.n);   // the stream goes on from what the port took
        w.all_taken = w.all_taken && idle && taken.n == Port::packet;
        w.guards += Guarded::entries;
        w.writes = static_cast<uint8_t>(w.writes + 1u);
        w.passes += entries;
        if (entries == 0u) {
            w.unpassed = static_cast<uint8_t>(w.unpassed + 1u);
        } else if (entries > 1u) {
            w.crowded = static_cast<uint8_t>(w.crowded + 1u);
        }
        w.call_least = call < w.call_least ? call : w.call_least;
        w.call_most = call > w.call_most ? call : w.call_most;
        if (entries == 1u) {
            w.pass_least = pass < w.pass_least ? pass : w.pass_least;
            w.pass_most = pass > w.pass_most ? pass : w.pass_most;
        }
    }
    (void)wait_until<R>(
        [&pump] {
            pump();
            return Port::tx_idle();
        },
        100'000u);
    return w;
}

template <ByteSink S>
void print_port_writes(S s, const CdcPortWrites& w) {
    print(s, "  ", w.writes, " writes of a 64-byte packet from idle: ", w.guards, " guards taken, the write alone ",
          w.writes != 0u ? w.call_least : 0u, "..", w.call_most, " cycles, the pass its pend raised ",
          w.pass_most != 0u ? w.pass_least : 0u, "..", w.pass_most, " (", w.passes, " passes; ", w.unpassed,
          " windows with none, ", w.crowded, " with more than one); all taken=", w.all_taken, crlf);
}

/// What the device saw while a host halted and cleared its bulk pair over a
/// running echo: the bytes each way, the halts its looks caught (a lower
/// bound: a halt shorter than a turn of the loop is not seen), and the
/// requests the device counted and stalled.
struct CdcPortHaltEcho {
    uint32_t received = 0;
    uint32_t sent = 0;
    uint32_t echoed = 0;
    uint32_t halts_in = 0;
    uint32_t halts_out = 0;
    uint32_t setups = 0;
    uint32_t stalled = 0;
    bool flushed = false;   ///< the last of the echo left within a second of the window's end

    /// Every byte that came went back, both directions were seen halted, and
    /// the device stalled no request (the letter's host end asks for nothing
    /// the device refuses; a quiet host is the letter's condition).
    bool whole() const {
        return flushed && echoed != 0u && received == echoed && sent == echoed && halts_in != 0u && halts_out != 0u &&
               stalled == 0u;
    }
};

/// The device's half of the halt letter: for `seconds` every byte that
/// arrives goes back, while the host's end halts and clears the two bulk
/// endpoints by control requests. The halts are looked at through the
/// device's halted(), one load of the word the vector writes when it
/// applies a halt or its clear - no controller verb is called from here.
/// Main context, interrupts enabled, the kernel turned by `pump` on every
/// turn of the loop.
template <typename Port, typename Device, uint8_t out_number, uint8_t in_number, CycleRuler R, typename Pump>
CdcPortHaltEcho cdc_port_halt_echo(uint32_t seconds, Pump pump) {
    CdcPortHaltEcho seen;
    const UsbDeviceTallies d0 = Device::tallies();
    const UsbCdcTallies p0 = Port::tallies();
    bool in_was = false;
    bool out_was = false;
    uint8_t buf[64];
    uint32_t n = 0;
    uint32_t written = 0;
    uint32_t t0 = R::now();
    while (seconds != 0u) {
        pump();
        if (R::now() - t0 >= us_cycles<R>(1'000'000u)) {
            t0 += us_cycles<R>(1'000'000u);
            --seconds;
        }
        if (written == n) {
            n = 0;
            written = 0;
            while (n < sizeof buf) {
                const std::optional<uint8_t> b = Port::read_byte();
                if (!b) {
                    break;
                }
                buf[n++] = *b;
            }
        }
        if (written != n) {
            const Taken took = Port::write_bulk(std::span<const uint8_t>(buf + written, n - written));
            written += took.n;
            seen.echoed += took.n;
        }
        const bool in_now = Device::halted(usb_ep_in(in_number));
        const bool out_now = Device::halted(usb_ep_out(out_number));
        seen.halts_in += in_now && !in_was ? 1u : 0u;
        seen.halts_out += out_now && !out_was ? 1u : 0u;
        in_was = in_now;
        out_was = out_now;
    }
    seen.flushed = wait_until<R>(
        [&pump] {
            pump();
            return Port::tx_idle();
        },
        1'000'000u);
    const UsbDeviceTallies d1 = Device::tallies();
    const UsbCdcTallies p1 = Port::tallies();
    seen.received = p1.rx_bytes - p0.rx_bytes;
    seen.sent = p1.tx_bytes - p0.tx_bytes;
    seen.setups = since(d1.setups, d0.setups);
    seen.stalled = since(d1.stalls, d0.stalls);
    return seen;
}

template <ByteSink S>
void print_port_halt_echo(S s, const CdcPortHaltEcho& e) {
    print(s, "  echoed ", e.echoed, " bytes (received ", e.received, ", sent ", e.sent, "), halts seen: IN ", e.halts_in,
          ", OUT ", e.halts_out, "; requests ", e.setups, ", stalled ", e.stalled,
          e.flushed ? "" : "; the host left the last of the echo untaken", crlf);
}

} // namespace brio
