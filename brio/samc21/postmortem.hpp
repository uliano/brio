/*
 * postmortem.hpp
 *
 * Where the program died, not just what killed it: the last branches
 * before a fault or a panic, kept across the reset and read at the next
 * boot, with no debugger attached. The smallest use is the two entry
 * paths below plus the boot side (docs/samc21/mtb.md, "How to use it"):
 * `Trace::arm()` once in main(), the HardFault body bound to
 * hard_fault_trace_reset<P, Trace>(), and at boot take_panic_record<P>()
 * and Trace::take() read side by side.
 *
 * Who calls what. arm() and disarm() are setup verbs in main(), with no
 * guard of their own. capture() is the fault path's and the panic
 * reporter's: bounded by `keep_packets`, no allocation, nothing touched
 * but the MTB's registers and the store's own memory, legal with
 * interrupts dead. pending(), packets(), take(), clear() and raw() are
 * the boot side's, plain reads and stores in main context. Nothing here
 * waits or masks. The span take() hands back points into the .noinit
 * record and stays readable until the next capture().
 *
 * The breadcrumb this stratum already has answers what: kernel/panic.hpp
 * writes a PanicRecord - a code and a context byte - into the .noinit
 * storage samc21/platform.hpp hosts, samc21/reset.hpp's `ResetReporter`
 * and `hard_fault_reset<P>()` end the program with a reset, and the next
 * boot reads the record back. What it cannot say is where from: which
 * calls led into the wreck.
 *
 * The Cortex-M0+ answers that in hardware and for free. samc21/mtb.hpp's
 * Micro Trace Buffer records every non-sequential change of the program
 * counter into ordinary SRAM with no CPU cycles spent, so at the moment
 * of the disaster the last N branches are in memory - they simply do not
 * survive, because the buffer is not checksummed, the trace keeps
 * running while the handler reads it, and nobody validates a word of it
 * at the next boot. This file is the glue that closes those three gaps:
 *
 *   1. Freeze first. `capture()` stops the trace before it does anything
 *      else - before the validity test, before the copy. The MTB traces
 *      the processor reading it, so a handler that decides, tests and
 *      prints first reads back its own branches and nothing else
 *      (measured).
 *   2. Copy, checksum, and keep. The last `keep_packets` packets are
 *      copied out of the rolling buffer into a separate .noinit record
 *      with a magic word and a CRC-16 (util/crc.hpp) - so what survives
 *      the reset is a bounded, validated object, not a buffer somebody
 *      hopes was not touched. Table 18-1 promises nothing about SRAM
 *      through any reset, which is the same reason the PanicRecord
 *      carries a magic word.
 *   3. Read and invalidate. `take()` hands the packets over once and
 *      clears the record, so one crash is reported once.
 *
 * It is a sibling of the panic record, not an extension of it. The
 * kernel's PanicRecord is the kernel's; a trace is silicon this stratum
 * happens to have and another target may answer differently or not at
 * all. So the record lives here, in a samc21 type, and the two are read
 * side by side at boot.
 *
 * The same rule as the fault handler's: an existing record is not
 * overwritten. samc21/reset.hpp's hard_fault_reset() refuses to clobber a
 * PanicRecord because a fault after a panic is a consequence of
 * something already diagnosed; a second trace would bury the first for
 * exactly the same reason, and `capture()` returns false instead.
 *
 * The two entry paths, and which one really runs.
 *
 *     // orderly panic: capture, then whatever the next reporter does
 *     using Trace = brio::MtbPostMortem<256, 16>;
 *     using Reporter = brio::TracingReporter<Trace>;   // then ResetReporter
 *     brio::panic<brio::SamPlatform, Reporter>(code, context);
 *
 *     // a fault, which is also where an "orderly" panic ends up here
 *     extern "C" void HardFault_Handler() {
 *         brio::hard_fault_trace_reset<brio::SamPlatform, Trace>();
 *     }
 *
 * On a board with DHCSR.C_DEBUGEN cleared - which is what
 * `bin/brio` leaves after every SAM flash - the second path is the
 * one that runs even for an orderly panic: panic() calls
 * P::break_here() before any reporter, break_here() is a BKPT, and a
 * BKPT with nothing halted on it escalates to HardFault. The
 * PanicRecord is already written by then (panic() writes it first), so
 * nothing is lost - but the `source` byte of the trace record says which
 * body wrote it, because on this core that is a property of the debug
 * state and not of the program. Bind both.
 *
 * Costs nothing it is not asked for. The trace buffer is ordinary .bss,
 * the record a volatile object in .noinit (written on a path that never
 * returns, where a plain object's stores may be deleted; kernel/
 * platform.hpp, panic_record()) and the boot side's copy of its packets
 * ordinary .bss again; a program that never names the type pays none of
 * them. `arm()` is a line of the app's own, so a program that
 * wants the trace only around one suspect region arms it there.
 */

#pragma once

#include <stdint.h>
#include <optional>
#include <span>

#include "kernel/panic.hpp"
#include "kernel/platform.hpp"
#include "samc21/mtb.hpp"
#include "samc21/reset.hpp"
#include "util/crc.hpp"

namespace brio {

/// Marks a trace record as valid - the MTB's own initials, and as
/// unlikely in cold RAM as the panic record's magic word.
inline constexpr uint32_t mtb_trace_magic = 0x4D544231UL;   // "MTB1"

/// The two `source` bytes this stratum uses. Any other value is the
/// caller's own: the field says WHO captured, and only the app knows
/// what bodies it bound.
inline constexpr uint8_t trace_from_fault = 1;   ///< the HardFault body
inline constexpr uint8_t trace_from_panic = 2;   ///< a panic Reporter

/// What `take()` hands over: the packets OLDEST FIRST, and who captured
/// them.
struct MtbTrace {
    std::span<const MtbPacket> packets;
    uint8_t source;
};

/**
 * The post-mortem trace store: a rolling MTB buffer, and a validated
 * copy of its tail that survives a reset.
 *
 * `trace_bytes` is the rolling buffer - a power of two of at least 16
 * bytes, aligned to its own size, which this type arranges. Bigger only
 * buys a longer window before the packets of interest are overwritten by
 * the program itself; it does not change WHICH packets are kept, since
 * the ones kept are always the last `keep_packets`.
 *
 * `keep_packets` is what crosses the reset, and it is the one number
 * worth thinking about: too few and the chain is cut off above the
 * fault, too many and .noinit grows for packets nobody reads. The bench
 * measures what a real chain costs - see docs/samc21/mtb.md.
 */
template <uint32_t trace_bytes = 256, uint32_t keep_packets = 16>
struct MtbPostMortem {
    static_assert(keep_packets >= 1,
                  "a post-mortem that keeps no packets is not one");
    static_assert(Mtb::geometry_valid(trace_bytes),
                  "the MTB's trace buffer is a power of two of at least 16 "
                  "bytes (MASTER.MASK is log2(bytes) - 4)");
    static_assert(keep_packets <= Mtb::packets_for(trace_bytes),
                  "keeping more packets than the trace buffer holds: the "
                  "extra ones could never be filled");

    MtbPostMortem() = delete;

    static constexpr uint32_t buffer_bytes = trace_bytes;
    static constexpr uint32_t kept = keep_packets;

    /// The record as it sits in .noinit, as a volatile object (the reason
    /// is the store's: its reader is the next boot, which the compiler
    /// does not see). Public because a boot-side report may want the raw
    /// count before deciding to take it; every field is meaningless
    /// unless `pending()`.
    struct Record {
        uint32_t magic;
        uint16_t crc;
        uint8_t count;    ///< packets actually copied, <= keep_packets
        uint8_t source;
        MtbPacket packets[keep_packets];
    };

    // ---- arming --------------------------------------------------------------

    /// Point the MTB at this store's buffer and start tracing. False
    /// only if the buffer could not be a trace buffer, which the
    /// static_asserts above have already made impossible - so a false
    /// here means the block refused, not that the geometry was wrong.
    static bool arm() {
        if (!Mtb::configure(buffer_, trace_bytes)) {
            return false;
        }
        Mtb::enable(true);
        return true;
    }

    /// Stop tracing and hand the block back. The record, if one has been
    /// captured, is untouched.
    static void disarm() { Mtb::release(); }

    static void* buffer() { return buffer_; }

    // ---- the capture ---------------------------------------------------------

    /**
     * FREEZE, COPY, CHECKSUM - in that order, and the order is the whole
     * point. Callable from a fault handler with interrupts dead: no
     * loop that is not bounded by `keep_packets`, no allocation, no
     * peripheral but the MTB's own registers.
     *
     * False, and NOTHING WRITTEN, when a valid record already stands:
     * the first diagnosis is the one worth keeping, the same rule
     * hard_fault_reset() applies to the PanicRecord. The trace is still
     * frozen, because stopping it is not the part that could be wrong.
     *
     * A record with a count of ZERO is a real answer and not a failure:
     * it says the capture ran and the buffer had nothing in it - the MTB
     * was never armed, or was stopped before the disaster.
     */
    static bool capture(uint8_t source) {
        (void)Mtb::freeze();
        if (pending()) {
            return false;
        }
        volatile Record& r = record_;
        const uint32_t n = Mtb::snapshot(buffer_, trace_bytes, r.packets, keep_packets);
        r.count = static_cast<uint8_t>(n);
        r.source = source;
        r.crc = checksum(r);
        r.magic = mtb_trace_magic;   // last: a half-written record is not valid
        return true;
    }

    // ---- the boot side -------------------------------------------------------

    /// Whether a trace of a previous run is waiting: the magic word, a
    /// count the record could hold, and the checksum over both.
    static bool pending() {
        const volatile Record& r = record_;
        return r.magic == mtb_trace_magic && r.count <= keep_packets &&
               r.crc == checksum(r);
    }

    /// A non-destructive view of the packets, oldest first, copied out of
    /// the record into the store's own .bss (copied() below). Empty
    /// unless pending(). Main context, the boot side's: it rewrites that
    /// one shared copy, so a second caller - another context, or a later
    /// call of this or take() - replaces what an earlier span shows.
    static std::span<const MtbPacket> packets() {
        if (!pending()) {
            return {};
        }
        return copied();
    }

    /**
     * Read and invalidate: the packets and the source byte, once. The
     * span points into the store's copy of the packets (copied() below),
     * which nothing writes again until the next take() or packets(), so
     * it stays readable for as long as it takes to print. Main context,
     * as packets(): one copy, one reader at a time.
     */
    static std::optional<MtbTrace> take() {
        if (!pending()) {
            return std::nullopt;
        }
        const MtbTrace t{copied(), record_.source};
        record_.magic = 0;
        return t;
    }

    /// Throw away whatever is there without reading it.
    static void clear() { record_.magic = 0; }

    /// The record as it stands, valid or not - for a boot-side report
    /// that wants to say WHY it refused one.
    static const volatile Record& raw() { return record_; }

    /// CRC-16/CCITT-FALSE over the count, the source and exactly the
    /// packets the count claims. Deliberately not over the unused tail:
    /// a shorter trace must not be judged by bytes nobody wrote. Reads
    /// the record it is given byte by byte, the stored one through its
    /// volatile object.
    static uint16_t checksum(const volatile Record& r) {
        const uint8_t count = r.count;
        if (count > keep_packets) {
            return 0;
        }
        const volatile uint8_t* p = reinterpret_cast<const volatile uint8_t*>(&r.count);
        const uint16_t len = static_cast<uint16_t>(
            2u + count * static_cast<uint16_t>(sizeof(MtbPacket)));
        uint16_t crc = 0xFFFF;
        for (uint16_t i = 0; i < len; ++i) {
            crc = crc16_byte(crc, p[i]);
        }
        return crc;
    }

private:
    /// The record's packets copied into view_, the count's worth, and
    /// the span over them: the boot side's packets as plain values, read
    /// once through the volatile record, which a span cannot view (a
    /// span of a volatile class type is no range the library accepts).
    static std::span<const MtbPacket> copied() {
        const uint8_t stored = record_.count;   // pending() has bounded it; kept bounded here
        const uint8_t count = stored <= keep_packets ? stored : static_cast<uint8_t>(keep_packets);
        for (uint8_t i = 0; i < count; ++i) {
            view_[i].source_word = record_.packets[i].source_word;
            view_[i].destination_word = record_.packets[i].destination_word;
        }
        return std::span<const MtbPacket>(view_, count);
    }

    // Ordinary .bss: the rolling buffer does not have to survive
    // anything - the record does, and it is a checked copy. Aligned to
    // its own size because the write pointer wraps within a naturally
    // aligned region (samc21/mtb.hpp).
    alignas(trace_bytes) static inline uint32_t buffer_[trace_bytes / 4]{};

    // Ordinary .bss too: the packets as packets() and take() hand them
    // out, keep_packets of them, 8 bytes each.
    static inline MtbPacket view_[keep_packets]{};

    // NOTE: the same gcc 16 COMDAT-section quirk samc21/platform.hpp
    // records for its own .noinit variable - harmless, and the section
    // is right. Volatile, as every object in reset-surviving storage is:
    // capture() runs on a path that never returns, and a plain object's
    // stores there have no reader the compiler can see
    // (kernel/platform.hpp, panic_record()).
    [[gnu::section(".noinit")]] static inline volatile Record record_;
};

/**
 * A panic Reporter that captures the trace and then does whatever the
 * next reporter does - by default samc21/reset.hpp's `ResetReporter`, so
 * the pair is "freeze, keep the last branches, reset, report at the next
 * boot".
 *
 * Composition, not modification: reset.hpp's reporter is unchanged and
 * unaware, and any other reporter (an LED, a journal, a halt) can be the
 * `Next`. kernel/panic.hpp writes the PanicRecord BEFORE any reporter
 * runs, which is what makes chaining safe at all.
 */
template <typename Store, uint8_t source = trace_from_panic,
          typename Next = ResetReporter>
struct TracingReporter {
    /// Before the breakpoint (kernel/panic.hpp): the trace, then the
    /// next reporter's persisting half.
    static void persist(PanicCode code, uint8_t context) {
        (void)Store::capture(source);
        panic_persist<Next>(code, context);
    }
    static void report(PanicCode code, uint8_t context) { Next::report(code, context); }
};

/**
 * The HardFault body with the trace taken first:
 *
 *     extern "C" void HardFault_Handler() {
 *         brio::hard_fault_trace_reset<brio::SamPlatform, Trace>();
 *     }
 *
 * The capture runs BEFORE hard_fault_reset<P>() - which writes the
 * PanicRecord if none stands and then resets - because the reset ends
 * the program and because every instruction spent before the freeze is
 * another packet over the evidence. Both halves keep an existing record:
 * a fault after a panic is a consequence of something already diagnosed.
 */
template <Platform P, typename Store>
[[noreturn]] void hard_fault_trace_reset(uint8_t context = 0) {
    (void)Store::capture(trace_from_fault);
    hard_fault_reset<P>(context);
}

} // namespace brio
