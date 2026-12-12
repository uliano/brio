/*
 * trace.hpp (util)
 *
 * Trace: a ring of timestamped marks, written from anywhere and read
 * back afterwards - a bench technique as a service. A program declares
 * a trace, stamps marks into it where something happens (an interrupt
 * handler included), and dumps it to the console later, from a console
 * command say. The smallest use, a CH32V203 program watching its USB
 * controller's vector:
 *
 *     brio::Trace<75, P> usb_trace;
 *     BRIO_CH32_VECTOR(usb_lp_can1_rx0_handler) {
 *         Device::isr();   // the stack's body (util/usb/device.hpp)
 *         usb_trace.stamp('i', static_cast<uint16_t>(Device::setups()));
 *     }
 *     static void cmd_trace(const Cmd&, Serial s) { usb_trace.dump(s); }
 *
 * Who calls what. stamp() may be called from an interrupt handler and
 * from main context alike, by any number of writers: it reads P::now()
 * and then takes the platform's critical section (interrupts masked)
 * for the slot's store and the three counters, and never waits. at(),
 * held() and count() may be called from any context: each copies what
 * it returns under the same critical section, so a record comes back
 * whole - never the time of one stamp beside the tag of the next - and
 * the 32-bit count is one value even on the AVR, which loads it a byte
 * at a time. dump() is main context's: it prints through util/print.hpp
 * and so waits as print waits (print.hpp, "Delivery policy"). It copies
 * the ring's position and count once, then each record under the guard
 * as it prints it, so a dump taken while marks are still arriving shows
 * whole records: one overwritten while the dump printed shows its newer
 * stamp, out of order by its own timestamp, and a closing line counts
 * the stamps that arrived during the dump. clear() takes the same
 * critical section, so it is safe beside a stamp.
 *
 * What it is for. On a machine with one console and no debugger
 * attached, the two things a program cannot do while something
 * interesting happens are print and stop. Printing from inside an
 * interrupt changes the timing it was meant to observe (a 460800-baud
 * byte is thousands of cycles); a breakpoint destroys the timing
 * altogether. What survives contact with a live system is a mark: a
 * timestamp, a small label, one number - stored in a few cycles into
 * RAM, and printed later at leisure. That is the whole of this file.
 *
 * What it is not. Not a log: the ring keeps the last N marks and
 * overwrites the oldest, because the interesting end of a run is the
 * end. count() says how many were ever stamped, so a dump that shows N
 * records out of thousands says so instead of pretending it is
 * complete. Not a profiler either: what a mark costs is a critical
 * section and a handful of stores, which is small but not nothing, and
 * a mark inside the hot path of a measurement is part of the
 * measurement.
 *
 * The disabled specialization is the point. `Trace<N, P, false>` has no
 * storage and no code: every verb is an empty inline and the object is
 * empty (std::is_empty_v, asserted by test/test_trace), so
 * instrumentation can be left in the source and compiled out of the
 * image by one bool - which is what makes it worth writing marks in the
 * first place. A tracing build and a shipping build then differ in one
 * template argument, not in a patch.
 *
 * The object is the trace. Unlike a driver resource, a trace has state
 * worth several hundred bytes and a program may want more than one
 * (one per subsystem, at different sizes). So it is an ordinary object,
 * usually a file-scope one, and the handler that stamps into it names
 * it, as above.
 *
 * Tags are the app's. A tag is a byte, and what it means is written
 * where the marks are - an enum in the app, or a character as above,
 * printed as a number here. Nothing in a service can name an
 * application's events, and a table of strings would cost more flash
 * than the ring costs RAM.
 *
 * Nothing here is target-specific beyond the platform's clock and
 * critical section.
 */

#pragma once

#include <stdint.h>

#include "kernel/platform.hpp"
#include "util/print.hpp"
#include "util/stream.hpp"

namespace brio {

/// One mark: when (P::now(), the kernel's tick count), what, and one
/// number of the app's choosing.
struct TraceRecord {
    uint32_t t;      ///< P::now() at the stamp
    uint16_t arg;    ///< the app's number (0 when not given)
    uint8_t tag;     ///< the app's label
};

/**
 * The ring. `N` is how many marks it keeps; `enabled` false compiles the
 * whole thing away (see the file header).
 *
 * stamp() is safe from an interrupt and from the loop: the index update
 * runs under the platform's critical section, so two writers cannot
 * claim the same slot. The readers copy under the same section (the
 * file header): at(), held() and count() from any context, dump() from
 * main context, which says how many stamps arrived while it printed.
 */
template <uint8_t N, Platform P, bool enabled = true>
class Trace {
    static_assert(N > 0, "Trace: a ring of nothing keeps nothing");

public:
    static constexpr uint8_t capacity = N;

    /// A mark with no number: stamp(tag, 0).
    void stamp(uint8_t tag) { stamp(tag, 0); }

    /// A mark with the app's number, from any context. Overwrites the
    /// oldest mark once the ring holds N; never waits.
    void stamp(uint8_t tag, uint16_t arg) {
        const uint32_t t = P::now();
        typename P::CriticalSection cs;
        records_[next_] = TraceRecord{t, arg, tag};
        if (++next_ == N) {
            next_ = 0;
        }
        if (held_ < N) {
            ++held_;
        }
        if (count_ != UINT32_MAX) {
            ++count_;
        }
    }

    /// Forget the marks - and the count, which is a count of what this
    /// ring has seen since it was last cleared.
    void clear() {
        typename P::CriticalSection cs;
        next_ = 0;
        held_ = 0;
        count_ = 0;
    }

    /// How many marks were ever stamped since the last clear()
    /// (saturating at UINT32_MAX): the ring holds at most N of them, and
    /// this is how one knows the difference. Any context; copied under
    /// the critical section.
    uint32_t count() const {
        typename P::CriticalSection cs;
        return count_;
    }

    /// How many the ring is holding right now: N once it has wrapped.
    /// Any context; copied under the critical section.
    uint8_t held() const {
        typename P::CriticalSection cs;
        return held_;
    }

    /// The i-th mark held, oldest first. i >= held() is a zero record.
    /// Any context: the record and the two indices that find it are read
    /// under the critical section, so the record is one stamp's.
    TraceRecord at(uint8_t i) const {
        typename P::CriticalSection cs;
        if (i >= held_) {
            return TraceRecord{};
        }
        return records_[slot_of(next_, held_, i)];
    }

    /// One line per mark, oldest first, closing with what was dropped
    /// ("-- <held> of <count> stamps") and, when marks arrived while it
    /// printed, a second line saying how many ("-- <k> stamped during
    /// the dump"; none when a clear() came during it). Main context: it
    /// prints, so it waits as print() waits; it masks interrupts only to
    /// copy the position, each record and the count, never across a
    /// print. The sink is any ByteSink, so a host
    /// test reads the same bytes a console would.
    template <ByteSink S>
    void dump(S sink) const {
        uint8_t next;
        uint8_t n;
        uint32_t before;
        {
            typename P::CriticalSection cs;
            next = next_;
            n = held_;
            before = count_;
        }
        for (uint8_t i = 0; i < n; ++i) {
            TraceRecord r;
            {
                typename P::CriticalSection cs;
                r = records_[slot_of(next, n, i)];
            }
            print(sink, "t ", r.t, " tag ", r.tag, " arg ", r.arg, crlf);
        }
        print(sink, "-- ", n, " of ", before, " stamps", crlf);
        const uint32_t after = count();
        if (after > before) {   // a clear() during the dump says nothing here
            print(sink, "-- ", after - before, " stamped during the dump", crlf);
        }
    }

private:
    /// The slot of the i-th mark held, oldest first, for a ring whose next
    /// slot is `next` and which holds `held`. Widened on purpose: the sum
    /// reaches 2N - 2, which a uint8_t would wrap for a ring bigger than
    /// 128.
    static uint16_t slot_of(uint8_t next, uint8_t held, uint8_t i) {
        uint16_t slot = static_cast<uint16_t>(next + N - held + i);
        if (slot >= N) {
            slot = static_cast<uint16_t>(slot - N);
        }
        return slot;
    }

    TraceRecord records_[N]{};
    uint32_t count_ = 0;
    uint8_t next_ = 0;
    uint8_t held_ = 0;
};

/**
 * The compiled-out trace: same surface, no storage, no code. Every verb
 * is an empty inline the optimizer removes together with whatever the
 * caller computed only to pass in - so `trace.stamp(tag, expensive())`
 * costs nothing but the call to expensive(), which is the app's to
 * guard if it is not free.
 */
template <uint8_t N, Platform P>
class Trace<N, P, false> {
public:
    static constexpr uint8_t capacity = N;

    void stamp(uint8_t) {}
    void stamp(uint8_t, uint16_t) {}
    void clear() {}
    uint32_t count() const { return 0; }
    uint8_t held() const { return 0; }
    TraceRecord at(uint8_t) const { return TraceRecord{}; }

    template <ByteSink S>
    void dump(S) const {}
};

} // namespace brio
