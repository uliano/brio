/*
 * usb/cdc_meter.hpp
 *
 * The instrument the USB bench suites (the `test_<target>_usb` apps) share
 * to measure what the CDC class's program side masks: how long interrupts
 * stay off when a write_bulk() finds nothing in flight and hands the
 * controller its packet (usb/cdc.hpp, "What is masked"). It is for a test
 * suite, not for a program: a suite gives the class a MeteredGuard in
 * place of its platform and calls cdc_launch_costs() from a letter whose
 * host reads the port; docs/design/usb.md says where the figures are.
 *
 *     using CdcPlatform = brio::MeteredGuard<P, Ruler>;   // Ruler: a CycleRuler (util/bench.hpp)
 *     using Port = brio::UsbCdcAcm<brio::Usb, CdcPlatform>;
 *     ...
 *     uint8_t next = 0;
 *     const auto costs = brio::cdc_launch_costs<Port, CdcPlatform, Ruler>(next);
 *     brio::print_launch_costs(serial, costs);
 *
 * What it costs the suite: a load and a branch at each end of every guard
 * the class takes, and the two reads of the ruler while a launch is
 * measured. Main context, interrupts enabled; each write waits for the
 * port to be idle, a tenth of a second at most, so the whole measure ends
 * even with no host (all_taken then says so).
 */

#pragma once

#include <stdint.h>

#include <span>

#include "kernel/platform.hpp"
#include "util/bench.hpp"
#include "util/print.hpp"
#include "util/stream.hpp"
#include "util/test_wait.hpp"

namespace brio {

/// Platform P with its critical section timed on ruler R while `on` is
/// set: how many guards were taken and the longest, from the ruler read
/// just after the mask to the one just before its restore, so the figure
/// leaves out the guard's own few instructions and includes one read of
/// the ruler. The counters are written with interrupts masked and read by
/// main context.
template <Platform P, CycleRuler R>
struct MeteredGuard : P {
    static inline volatile bool on = false;
    static inline volatile uint32_t entries = 0;
    static inline volatile uint32_t longest = 0;

    class CriticalSection {
    public:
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

/// `in_run`: the packet lay in one run of the transmit ring (one guard);
/// `wrapped`: it wrapped around the end of the ring's storage (two guards,
/// the gather between them).
struct CdcLaunchCosts {
    CdcLaunchCost in_run;
    CdcLaunchCost wrapped;
    bool all_taken = true;   ///< every write was taken whole, the port idle before it
};

/// Thirty-two writes of one full packet, each from idle, with a half packet
/// between the first sixteen and the rest: whatever the ring's position,
/// one of the halves is off the packet's alignment, so a lap of the
/// ring holds a packet that wraps (a ring of 1024 bytes at most: sixteen
/// packets are a lap). The bytes count on from `next`, which the host
/// checks.
template <typename Port, typename Guarded, CycleRuler R>
CdcLaunchCosts cdc_launch_costs(uint8_t& next) {
    static_assert(Port::tx_capacity() < 1024u, "brio cdc_launch_costs: sixteen packets must be a lap of the ring");
    CdcLaunchCosts costs;
    uint8_t bytes[Port::packet];
    for (uint8_t k = 0; k < 33u; ++k) {
        const uint32_t size = k == 16u ? Port::packet / 2u : Port::packet;
        for (uint32_t i = 0; i < size; ++i) {
            bytes[i] = next++;
        }
        const bool idle = wait_until<R>([] { return Port::tx_idle(); }, 100'000u);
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
    print(s, "  its packet wrapped: ", c.wrapped.writes, " writes, the longer of the two guards ",
          c.wrapped.writes != 0u ? c.wrapped.masked_least : 0u, "..", c.wrapped.masked_most, " cycles, the call ",
          c.wrapped.writes != 0u ? c.wrapped.call_least : 0u, " at least; all taken=", c.all_taken, crlf);
}

} // namespace brio
