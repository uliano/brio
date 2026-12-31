/*
 * dma_circular_source.hpp
 *
 * The block source of WCH's DMA over ONE CIRCULAR CHANNEL: two caller-owned
 * buffers filled in turn, the half-transfer mark and the full mark the two
 * blocks' ends (util/block_stream.hpp's BlockSource). The register work is
 * st/bdma_v1.hpp's; the driver's own source, BdmaV1PingPongEngine, starts a
 * plain transfer at every completion and stops when the caller holds both
 * buffers, and the class comment says why the converters of the CH32V203
 * and the CH32V303 cannot take that. The family that has it names it
 * DmaPingPongEngine (ch32vx03/dma.hpp).
 *
 * What a chip answers beside the driver's table (BdmaV1Chip): dma_pause(),
 * one turn of a wait that reads no peripheral register.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <utility>

#include "kernel/shared.hpp"
#include "st/bdma_v1.hpp"
#include "util/vector_need.hpp"

namespace brio {

/**
 * WchDmaCircularSource<C, n, ch, Elem> - "fill one caller-owned buffer
 * while the caller drains the other": util/block_stream.hpp's BlockSource.
 *
 * ONE CIRCULAR CHANNEL OVER BOTH BUFFERS, its half-transfer and its
 * transfer-complete flags the two blocks' ends (CIRC reloads the count
 * and both addresses at a lap's end; HTIF rises at the half). The
 * channel never stops and nothing re-arms it, so the peripheral and the
 * channel never part. That is what a scanned converter of these parts
 * needs: it free-runs through a stream - CONT starts the sequence again
 * by itself - and has no overrun flag (ch32vx03/adc.hpp), so a conversion
 * no channel took is gone uncounted and every later block begins on
 * another channel of the sequence. Measured on the CH32V203C8T6 with an
 * engine of plain transfers re-armed by the completion's handler: a
 * channel stopped while both buffers were held came back rotated (108 of 160 blocks across eight stalls), and
 * the re-arm itself had a deadline - one conversion, 112 core cycles at the
 * shortest sampling time at 96 MHz, against a completion path of 57
 * instructions to the enabling store in the release listing - which any
 * other handler running at a block's end could take. The circular channel
 * has neither: a block's end is a flag, and the handler only counts.
 * A block length that is a whole number of the converter's sequences keeps
 * every block's first element the sequence's first channel; that multiple
 * is the program's to choose, which nothing here checks.
 *
 * THE PRICE IS THE TEAR, AND IT IS COUNTED. A circular channel cannot be
 * told to skip a buffer: one block's time after the caller is handed a
 * block, the channel comes round to it again. A caller that still holds
 * it then (its release not yet made) has it written under it - the
 * engine sees that at the mark that sends the channel into the held
 * buffer, counts an overrun, and the block's release() answers false: the
 * one place a consumer learns that what it read was overwritten, as a
 * HardwareRing's consume() is (util/ring.hpp). So a block is valid for one
 * block's time after the next block began, and a program sizes `length`
 * so that its consumer's dispatch fits in it. A block completed while the
 * caller holds both is not handed over, counted as an overrun too.
 *
 * MARKS, NOT ENTRIES. A flag latches: a handler held off past a block's
 * time finds both marks up and cannot tell two block ends from four
 * (util/ring.hpp's half-and-full rule). The handler reads the count for
 * where the channel IS, hands over the half it is not in - complete - and with
 * both marks up counts an overrun beside it, a block or more having gone
 * by unseen: the lap is never handed out as the stream.
 *
 * A STREAM STARTS ON THE PERIPHERAL'S FIRST DATUM: start() first lets the
 * channel take a request that already stands on it - one a peripheral
 * raised with no channel enabled, latched until a channel serves it or the
 * peripheral's reset line withdraws it (docs/ch32vx03/dma.md, "A released
 * requester") - into a discard cell, so that it does not land as the first
 * element of the first block. Measured: a converter that had converted
 * with its DMA request enabled before the stream put that old conversion
 * first in every block, all 1024 blocks rotated by one. So the peripheral
 * starts AFTER start(), which is every stream's order here.
 *
 * The two buffers are one caller-owned run of 2 x `length` elements - the
 * second buffer right after the first, which the two-pointer start()
 * checks - outliving the stream. They are `volatile` because the
 * controller writes them and the compiler sees nothing.
 */
/// How WchDmaCircularSource::start() ended: started, or why not - nothing
/// started either way it failed.
enum class DmaStreamStart : uint8_t {
    started,
    run_refused,          ///< the run: null, the two buffers not one run, a length the count cannot hold, misaligned, across a page
    request_undecided,    ///< a channel that could outrank this one was enabled and nothing was taken: whether a request stood is unknown
};

template <typename C, uint8_t n, uint8_t ch, typename Elem = uint16_t>
class WchDmaCircularSource {
    static_assert(dma_width_bytes(dma_width_of<Elem>()) == sizeof(Elem));
    using Channel = BdmaV1Channel<C, n, ch>;
    using Ccr = BdmaV1Regs::Ccr;

public:
    WchDmaCircularSource() = delete;

    static constexpr bool present = true;
    static constexpr uint8_t controller = n;
    static constexpr uint8_t channel = ch;
    static constexpr typename C::Irq irq_line = Channel::irq();
    static constexpr DmaWidth width = dma_width_of<Elem>();
    using element = Elem;

    static constexpr uint8_t flag_complete = DmaFlag::complete;
    static constexpr uint8_t flag_half = DmaFlag::half;
    static constexpr uint8_t flag_error = DmaFlag::error;
    /// A block held past one block's time is written under its holder
    /// (the class comment): util/block_stream.hpp's BlockRelay then tells
    /// its subscribers with BlockTorn, and refuses a subscriber that cannot
    /// receive one.
    static constexpr bool can_tear = true;
    /// Either block end: what the glue hands complete().
    static constexpr uint8_t flag_marks = DmaFlag::complete | DmaFlag::half;

    /// The ISR body's read: the marks and the error that are up, cleared.
    [[gnu::always_inline]] static uint8_t service() {
        return bdma_v1_detail::service<C, n, ch>(Channel::flags_word(), marks_and_error);
    }

    /// Bind the channel; `data` is the peripheral's data register. False,
    /// and nothing armed, when it is not aligned to Elem. `very_high` by
    /// default: a source's peripheral overwrites a sample its starved
    /// channel has not taken (DmaPriority's rule).
    static bool arm(volatile void* data, typename C::DmaPriority priority = C::dma_level_loses) {
        running_ = false;
        bdma_v1_detail::bind<C, n, ch>(data, dma_request_none);
        if (!C::beat_aligned(data, sizeof(Elem))) {
            return false;
        }
        ccr_ = bdma_v1_ccr<typename C::DmaPriority>({.direction = DmaDirection::peripheral_to_memory,
                                                     .circular = true,
                                                     .memory_increment = true,
                                                     .peripheral_width = width,
                                                     .memory_width = width,
                                                     .priority = priority}) |
               marks_and_error;
        [[maybe_unused]] static constexpr NeedsVector<static_cast<uint32_t>(Channel::irq())>
            vector_need{};   // util/vector_need.hpp
        C::Interrupts::enable(Channel::irq());
        return true;
    }

    /// Begin streaming into `first`, then `second`, then `first` again for
    /// ever; `second` must be `first + length` - the two are one run the
    /// circular channel walks - and the run is checked here, once: its
    /// alignment, its length (the count is sixteen bits), and on a controller
    /// whose addresses wrap that it stays inside a page (BdmaV1Book). A
    /// request standing on the channel from before is taken first (the class
    /// comment). THE PERIPHERAL MUST BE QUIET - no
    /// conversion running, no trigger armed - and is started after this
    /// call: a converter's start_stream() (ch32vx03/adc.hpp) is the verb that
    /// keeps that order. Setup context, the channel stopped (arm() and stop()
    /// leave it so). The answer says how it ended (DmaStreamStart).
    ///
    /// A NEW STREAM VOIDS EVERY LOAN OF THE LAST ONE, and never waits for
    /// them: the epoch() moves, the blocks handed over are forgotten, and a
    /// relay holding a loan of the older epoch recognizes it at its next
    /// dispatch - it releases nothing into the new stream and tells the
    /// subscriber the block it read is void (util/block_stream.hpp's
    /// BlockTorn, `voided`), because the new stream may already have written
    /// it; the relay's BlockReady reads nothing across a start (its read()
    /// answers null for a loan of an older stream); and release() pops only a
    /// block ready() handed out in this stream, so a polled consumer's
    /// release of a block taken before the start pops nothing. So a restart
    /// works from anywhere - inside a subscriber's dispatch, before the relay
    /// has run - and no stale block is read as the new stream's or released
    /// into it.
    static DmaStreamStart start(volatile Elem* first, volatile Elem* second, uint16_t length) {
        // run_ok() refuses no address, no length and more than the count holds.
        if (!bdma_v1_detail::run_ok<C, n, true>(first, 2u * static_cast<size_t>(length)) || second != first + length) {
            return DmaStreamStart::run_refused;
        }
        stop();
        epoch_ = static_cast<uint8_t>(epoch_ + 1u);
        buffer_[0] = first;
        buffer_[1] = second;
        length_ = length;
        pending_ = 0;
        torn_ = 0;
        taken_ = false;
        laps_ = 0;
        overruns_ = 0;
        if (!absorb()) {
            return DmaStreamStart::request_undecided;
        }
        running_ = true;
        Channel::restart(ccr_, first, static_cast<uint16_t>(2u * length));
        return DmaStreamStart::started;
    }

    /// The stream's number, moved by every start() that gets as far as
    /// voiding the last stream's loans: what a relay stores beside a loan to
    /// tell, at its return, whether the loan is still this stream's.
    static uint8_t epoch() { return epoch_; }

    /// The same over one array, its two halves the two buffers.
    template <size_t N>
    static DmaStreamStart start(volatile Elem (&run)[N]) {
        static_assert(N >= 2u && N % 2u == 0u && N / 2u <= 0x7FFFu,
                      "brio DmaPingPongEngine: the run is the two buffers, an even length of "
                      "2..65534 elements");
        return start(&run[0], &run[N / 2u], static_cast<uint16_t>(N / 2u));
    }

    /**
     * A block ended - called from the channel's handler with service()'s
     * answer when a mark is up. The half the channel is NOT writing now
     * (the count says which) is the block just completed: handed to the caller
     * unless the caller holds both, counted as an overrun then. The half
     * the channel has just entered, if the caller holds it, is being written
     * under the caller: torn, counted, its release() false. Both marks at
     * one entry: a block or more went by unseen, one overrun beside it.
     * Never re-arms anything. Returns the elements handed over: `length`,
     * or zero.
     */
    static uint16_t complete(uint8_t up) {
        if (!running_) {
            return 0;
        }
        const bool both = (up & flag_marks) == flag_marks;
        const uint8_t writing = Channel::count() > length_ ? uint8_t{0} : uint8_t{1};
        const uint8_t done = static_cast<uint8_t>(writing ^ 1u);
        laps_ = laps_ + (both ? 2u : 1u);
        if (both) {
            overruns_ = overruns_ + 1u;
        }
        if (holds(writing) && (torn_ & (1u << writing)) == 0u) {
            torn_ = static_cast<uint8_t>(torn_ | (1u << writing));
            overruns_ = overruns_ + 1u;
        }
        if (holds(done)) {
            // Still the caller's: the channel wrote it whole again while it was
            // lent - entered at a mark of its own, when it was marked torn
            // then, or, with both marks at this one entry, entered and filled
            // unseen (a handler held a block's time) and marked torn now. The
            // fresh block in it is not handed over a second time.
            if ((torn_ & (1u << done)) == 0u) {
                torn_ = static_cast<uint8_t>(torn_ | (1u << done));
            }
            overruns_ = overruns_ + 1u;
            return 0;
        }
        if (pending_ == 0u) {
            drain_ = done;
        }
        pending_ = static_cast<uint8_t>(pending_ + 1u);
        return length_;
    }

    /// A transfer error - called from the handler on the error flag; the
    /// hardware has dropped EN.
    static void fail() {
        faults_ = faults_ + 1u;
        running_ = false;
        Channel::retire(ccr_);
    }

    /// The oldest block the caller has not released, or nullptr. Valid
    /// until release() is called for it, if the caller releases it within
    /// one block's time after the next block began (the class comment).
    /// Taking it is what makes its release() legal: the block is marked
    /// taken in this stream, and a start() after it voids the mark.
    static volatile Elem* ready() {
        if (pending_ == 0u) {
            return nullptr;
        }
        taken_ = true;
        return buffer_[drain_];
    }
    /// How many elements it holds - always the whole block.
    static uint16_t ready_length() { return pending_ != 0u ? length_ : uint16_t{0}; }

    /**
     * Hand the ready block back. False when there was none, false - nothing
     * popped - when the oldest block was not taken by a ready() in THIS
     * stream (a block taken before a start() after it is void, and its
     * release must not pop the new stream's first block unread), and false
     * for a block the channel came round to while the caller held it -
     * written under the caller, counted as an overrun when it happened. The
     * guard covers the counters complete() also touches, from the DMA
     * handler.
     */
    static bool release() {
        typename C::Guard guard;
        if (pending_ == 0u || !taken_) {
            return false;
        }
        taken_ = false;
        const uint8_t b = drain_;
        pending_ = static_cast<uint8_t>(pending_ - 1u);
        drain_ = static_cast<uint8_t>(drain_ ^ 1u);
        if ((torn_ & (1u << b)) != 0u) {
            torn_ = static_cast<uint8_t>(torn_ & ~(1u << b));
            return false;
        }
        return true;
    }

    /// Blocks ended since start(), the both-marks entries counted as two.
    static uint32_t laps() { return laps_; }
    /// Blocks not handed over (the caller held both), blocks written under
    /// the caller, and entries that found both marks up.
    static uint32_t overruns() { return overruns_; }
    /// The caller holds both buffers now: the next block's end tears one.
    static bool stalled() { return pending_ >= 2u; }
    static bool running() { return running_; }
    static uint16_t length() { return length_; }
    /// Blocks handed over and not yet released: 0, 1 or 2.
    static uint8_t pending() { return pending_; }

    /// How far into the block being written the controller has got.
    static DmaProgress progress() {
        const uint16_t left = Channel::count();
        const uint16_t in_block =
            left > length_ ? static_cast<uint16_t>(left - length_) : left;
        return DmaProgress{in_block, static_cast<uint16_t>(length_ - in_block)};
    }

    /**
     * Throw the stream away after the silicon stopped it (a transfer
     * error): the channel stopped, the fault counted. NOT a restart: a
     * channel started again where a free-running peripheral stands would
     * begin its blocks mid-sequence, so the owner starts the stream again
     * whole - a converter's start_stream() (ch32vx03/adc.hpp), which makes
     * the converter quiet, starts this engine and then the converter. False
     * when nothing was running.
     */
    static bool abandon() {
        if (!running_) {
            return false;
        }
        increment_masked<typename C::Guard>(faults_);   // a handler counts here too
        stop();
        return true;
    }

    static uint32_t faults() { return faults_; }
    static void clear_faults() { faults_ = 0; }

    /// The stream stopped: the engine's state first, so that a completion
    /// entered behind the halt finds nothing running, then the channel. The
    /// blocks still handed over stay readable and releasable until the next
    /// start(), which voids them (above).
    static void stop() {
        running_ = false;
        Channel::halt();
    }

private:
    static constexpr uint8_t marks_and_error = DmaFlag::complete | DmaFlag::half | DmaFlag::error;

    /// Whether the caller holds buffer `b`: handed over and not released.
    [[gnu::always_inline]] static bool holds(uint8_t b) {
        return pending_ >= 2u || (pending_ == 1u && drain_ == b);
    }

    /// The wait a standing request is given: it is served at the
    /// controller's next arbitration, which no channel wins against it
    /// while none of a higher level and none of its level on a lower number
    /// is enabled (absorb() looks), a few bus cycles; 128 turns of the wait,
    /// two instructions each at the least and so 256 core cycles, cover that
    /// many times over. The wait reads no peripheral register: a core reading
    /// one back to back holds the bus against the channel it waits for
    /// (docs/ch32vx03/dma.md).
    static constexpr uint32_t absorb_turns = 128;

    /// Another channel of this controller that could win every arbitration
    /// against this one: enabled, at a higher level, or at its level on a
    /// lower number.
    static bool outranked() {
        return [&]<size_t... i>(std::index_sequence<i...>) {
            return (outranks<static_cast<uint8_t>(i + 1u)>() || ...);
        }(std::make_index_sequence<C::template dma_channels<n>()>{});
    }
    template <uint8_t other>
    static bool outranks() {
        if constexpr (other == ch) {
            return false;
        } else {
            const uint32_t v = BdmaV1Channel<C, n, other>::control();
            const uint32_t level = v & Ccr::pl.mask;
            const uint32_t mine = ccr_ & Ccr::pl.mask;
            return (v & Ccr::en) != 0u && (level > mine || (level == mine && other < ch));
        }
    }

    /// A request already standing on the channel, taken into the discard
    /// cell with the interrupts off, and the channel stopped again. True
    /// when one was taken, or when none can have stood: the wait ran out
    /// with no channel enabled that could have kept this one from the bus.
    /// False when the wait ran out beside such a channel - whether a request
    /// stood is then unknown, and the stream is not started on a guess.
    static bool absorb() {
        Channel::restart(ccr_ & ~(Ccr::minc | Ccr::circ | Ccr::tcie | Ccr::htie | Ccr::teie), &sink_, 1u);
        for (uint32_t i = 0; i < absorb_turns; ++i) {
            C::dma_pause();
        }
        const bool taken = Channel::count() == 0u;
        const bool sure = taken || !outranked();
        Channel::halt();
        return sure;
    }

    static inline uint32_t ccr_ = 0;
    static inline volatile Elem* buffer_[2] = {nullptr, nullptr};
    static inline uint16_t length_ = 0;
    // Handler-written and loop-read: volatile for the ticker's reason.
    static inline volatile uint32_t laps_ = 0;
    static inline volatile uint32_t overruns_ = 0;
    static inline volatile uint32_t faults_ = 0;
    static inline volatile uint8_t drain_ = 0;
    static inline volatile uint8_t pending_ = 0;
    /// Bit b: buffer b was written under the caller; its release() answers
    /// false.
    static inline volatile uint8_t torn_ = 0;
    static inline volatile bool running_ = false;
    /// The stream's number (epoch()).
    static inline uint8_t epoch_ = 0;
    /// The oldest pending block was handed out by ready() in this stream.
    static inline volatile bool taken_ = false;
    // The discard cell: a standing request lands here and is never read.
    static inline volatile Elem sink_ = 0;
};

} // namespace brio
