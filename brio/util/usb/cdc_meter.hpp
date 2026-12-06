/*
 * usb/cdc_meter.hpp
 *
 * The instrument the USB bench suites (the `test_<target>_usb` apps) share
 * to measure what the CDC class's program side masks: how long interrupts
 * stay off when a write_bulk() finds nothing in flight and hands the
 * controller its packet - a launch, below (usb/cdc.hpp, "What is masked").
 * The half of the halt letter that runs on the device is here too
 * (cdc_halt_echo()). It is for a test suite, not for a program: a suite gives the class a
 * MeteredGuard in place of its platform and calls cdc_launch_costs() from
 * one of its tests while a program on the host reads the port;
 * docs/design/usb.md ("Runs, and what the program's side masks") says
 * where the figures are.
 *
 *     using CdcPlatform = brio::MeteredGuard<P, Ruler>;   // Ruler: a cycle counter (util/bench.hpp's CycleRuler)
 *     using Port = brio::UsbCdcAcm<brio::Usb, CdcPlatform>;
 *     constexpr brio::Usart2 console;                     // where the figures are printed: never Port itself
 *     ...
 *     uint8_t next = 0;
 *     const auto costs = brio::cdc_launch_costs<Port, CdcPlatform, Ruler>(next);
 *     brio::print_launch_costs(console, costs);
 *
 * Under the cooperative kernel, or no kernel, alone: a write is told from
 * another by how many guards it took, and under a preemptive kernel the
 * ring's producer verbs take guards of their own (util/ring.hpp), so every
 * write would count as one that wrapped. Asserted.
 *
 * What it costs the suite: a load and a branch at each end of every guard
 * the class takes, and the two reads of the ruler while a launch is
 * measured. Main context, interrupts enabled; each write waits for the
 * port to be idle, a tenth of a second at most, so the whole measure ends
 * even with no host: `all_taken` is false then, and the figures are not to
 * be used.
 */

#pragma once

#include <stdint.h>

#include <span>

#include "kernel/platform.hpp"
#include "util/bench.hpp"
#include "util/print.hpp"
#include "util/stream.hpp"
#include "util/test_wait.hpp"
#include "util/usb/device.hpp"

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

/// One kind of launch over the writes measured, in the ruler's cycles: the
/// longest guard of a write, least and most over them, and the whole
/// write_bulk() call at its least.
struct CdcLaunchCost {
    uint8_t writes = 0;
    uint32_t masked_least = 0xFFFF'FFFFu;
    uint32_t masked_most = 0;
    uint32_t call_least = 0xFFFF'FFFFu;
};

/// `in_run`: the writes that took one guard, the packet in one run of the
/// transmit ring; `wrapped`: those that took more, the packet wrapping
/// around the end of the ring's storage with its gather between two guards.
struct CdcLaunchCosts {
    CdcLaunchCost in_run;
    CdcLaunchCost wrapped;
    uint8_t must_wrap = 0;   ///< writes that the ring's byte position says wrap, asked before each
    bool as_placed = true;   ///< every write took one guard where its packet fits one run and two where it wraps
    bool all_taken = true;   ///< every write was taken whole, the port idle before it
};

/// Thirty-two writes of one full packet, each from idle, with a half packet
/// between the first sixteen and the rest. A ring's storage is a multiple
/// of 64 bytes, so packets that start on a multiple of 64 never wrap and
/// packets that start anywhere else wrap once in each lap of the storage;
/// the half packet moves the start by 32, so at least one of the two halves
/// is of the second kind, and sixteen packets are a lap of a ring of 1024
/// bytes at most: both kinds are met, whatever the position. Each write's
/// kind is foretold from the ring's position (tx_contiguous()) and held
/// against the guards it took. The bytes count on from `next`, which the
/// host checks.
template <typename Port, typename Guarded, CycleRuler R>
CdcLaunchCosts cdc_launch_costs(uint8_t& next) {
    static_assert(Port::tx_capacity() < 1024u, "brio cdc_launch_costs: sixteen packets must be a lap of the ring");
    static_assert(Port::tx_capacity() >= Port::packet,
                  "brio cdc_launch_costs: the transmit ring must hold a whole packet (128 bytes of storage or more)");
    static_assert(!Preemptive<Guarded>,
                  "brio cdc_launch_costs: the cooperative kernel only (a preemptive one's ring verbs take guards too)");
    CdcLaunchCosts costs;
    uint8_t bytes[Port::packet];
    for (uint8_t k = 0; k < 33u; ++k) {
        const uint32_t size = k == 16u ? Port::packet / 2u : Port::packet;
        for (uint32_t i = 0; i < size; ++i) {
            bytes[i] = next++;
        }
        const bool idle = wait_until<R>([] { return Port::tx_idle(); }, 100'000u);
        const bool wraps = Port::tx_contiguous() < size;
        Guarded::entries = 0;
        Guarded::longest = 0;
        Guarded::on = true;
        const uint32_t t0 = R::now();
        const uint32_t taken = Port::write_bulk(std::span<const uint8_t>(bytes, size));
        const uint32_t call = R::now() - t0;
        Guarded::on = false;
        costs.all_taken = costs.all_taken && idle && taken == size;
        if (k == 16u) {
            continue;
        }
        costs.must_wrap = static_cast<uint8_t>(costs.must_wrap + (wraps ? 1u : 0u));
        costs.as_placed = costs.as_placed && Guarded::entries == (wraps ? 2u : 1u);
        CdcLaunchCost& kind = Guarded::entries > 1u ? costs.wrapped : costs.in_run;
        const uint32_t masked = Guarded::longest;
        kind.writes = static_cast<uint8_t>(kind.writes + 1u);
        kind.masked_least = masked < kind.masked_least ? masked : kind.masked_least;
        kind.masked_most = masked > kind.masked_most ? masked : kind.masked_most;
        kind.call_least = call < kind.call_least ? call : kind.call_least;
    }
    // The last packet (and the empty one after it) off before the caller
    // goes on; the next write would wait for it all the same.
    (void)wait_until<R>([] { return Port::tx_idle(); }, 100'000u);
    return costs;
}

/// What the device saw while a host halted and cleared its bulk pair over a
/// running echo: the bytes each way, the halts its own looks at the
/// endpoints caught (a lower bound: a halt shorter than a turn of the loop
/// is not seen), and the control requests the stack saw and stalled.
struct CdcHaltEcho {
    uint32_t received = 0;
    uint32_t sent = 0;
    uint32_t echoed = 0;
    uint32_t halts_in = 0;
    uint32_t halts_out = 0;
    uint32_t setups = 0;
    uint32_t stalled = 0;
    bool flushed = false;   ///< the last of the echo left within a second of the window's end

    /// Every byte that came went back, both directions were seen halted, and
    /// the stack stalled no request. The last is exact: the letter's host end
    /// asks for nothing the stack refuses, so a STALL the host reports with
    /// none counted here did not come from this device. (A program that lists
    /// the host's devices during the window may ask for a descriptor the
    /// stack stalls: a quiet host is the letter's condition.)
    bool whole() const {
        return flushed && echoed != 0u && received == echoed && sent == echoed && halts_in != 0u && halts_out != 0u &&
               stalled == 0u;
    }
};

/// The device's half of the halt letter: for `seconds` every byte that
/// arrives goes back, while the host's end (a program of the bench, over the
/// host's raw USB access) halts and clears the two bulk endpoints by control
/// requests with a packet in flight, with a queue behind it, with the device
/// writing into the halt and with it reading into one. The class is told
/// nothing of any of it; the host compares the bytes, and this end counts
/// them. Main context, interrupts enabled; the window is counted in seconds,
/// each inside half the ruler's wrap.
template <typename Port, typename Controller, typename Device, uint8_t out_number, uint8_t in_number, CycleRuler R>
CdcHaltEcho cdc_halt_echo(uint32_t seconds) {
    CdcHaltEcho seen;
    const uint32_t setups0 = Device::setups();
    const uint32_t stalls0 = Device::stalls();
    const uint32_t rx0 = Port::rx_bytes();
    const uint32_t tx0 = Port::tx_bytes();
    bool in_was = false;
    bool out_was = false;
    uint8_t buf[64];
    uint32_t n = 0;         // in the buffer
    uint32_t written = 0;   // of them, queued for the host
    uint32_t t0 = R::now();
    while (seconds != 0u) {
        if (R::now() - t0 >= us_cycles<R>(1'000'000u)) {
            t0 += us_cycles<R>(1'000'000u);
            --seconds;
        }
        if (written == n) {
            n = 0;
            written = 0;
            while (n < sizeof buf && Port::read_byte(buf[n])) {
                ++n;
            }
        }
        if (written != n) {
            const uint32_t took = Port::write_bulk(std::span<const uint8_t>(buf + written, n - written));
            written += took;
            seen.echoed += took;
        }
        const bool in_now = Controller::stalled(usb_ep_in(in_number));
        const bool out_now = Controller::stalled(usb_ep_out(out_number));
        seen.halts_in += in_now && !in_was ? 1u : 0u;
        seen.halts_out += out_now && !out_was ? 1u : 0u;
        in_was = in_now;
        out_was = out_now;
    }
    seen.flushed = wait_until<R>([] { return Port::tx_idle(); }, 1'000'000u);
    seen.received = Port::rx_bytes() - rx0;
    seen.sent = Port::tx_bytes() - tx0;
    seen.setups = Device::setups() - setups0;
    seen.stalled = Device::stalls() - stalls0;
    return seen;
}

template <ByteSink S>
void print_halt_echo(S s, const CdcHaltEcho& e) {
    print(s, "  echoed ", e.echoed, " bytes (received ", e.received, ", sent ", e.sent, "), halts seen: IN ", e.halts_in,
          ", OUT ", e.halts_out, "; requests ", e.setups, ", stalled ", e.stalled, e.flushed ? "" : "; the host left the last of the echo untaken", crlf);
}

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

/// The two kinds on one line each.
template <ByteSink S>
void print_launch_costs(S s, const CdcLaunchCosts& c) {
    print(s, "  a 64-byte write_bulk() from idle, its packet in one run of the ring: ", c.in_run.writes,
          " writes, masked ", c.in_run.writes != 0u ? c.in_run.masked_least : 0u, "..", c.in_run.masked_most,
          " cycles, the call ", c.in_run.writes != 0u ? c.in_run.call_least : 0u, " at least", crlf);
    print(s, "  its packet wrapped: ", c.wrapped.writes, " writes (", c.must_wrap, " by the ring's position), the longer of the two guards ",
          c.wrapped.writes != 0u ? c.wrapped.masked_least : 0u, "..", c.wrapped.masked_most, " cycles, the call ",
          c.wrapped.writes != 0u ? c.wrapped.call_least : 0u, " at least; all taken=", c.all_taken, crlf);
}

} // namespace brio
