/*
 * block_stream.hpp (util)
 *
 * The vocabulary of block streams - data that moves in caller-owned
 * buffers at a rate the CPU never touches per sample - and BlockRelay,
 * the active object (an object with its own event queue, dispatched by
 * the kernel loop) that hands filled blocks to subscribers as loans. A
 * program that captures samples into a pair of buffers (a family's
 * DMA ping-pong engine over a converter, say) lists a BlockRelay over
 * the source after its subscribers, posts BlockDone from the source's
 * completion handler, and each subscriber reads every filled block in
 * place, once. The smallest use, over the ping-pong
 * engine of the STM32G0's and the STM32G4's DMA:
 *
 *     using Pong = brio::DmaPingPongEngine<1, 4, uint32_t>;   // the source
 *     class Relay : public brio::BlockRelay<P, brio::Subscribers<Consumer>, Pong> {};
 *     brio::Tenuto<P, Consumer, Relay>::run();               // subscribers first
 *
 *     // in the program's handler for the engine's vector, after its complete():
 *     brio::post<Relay>(brio::BlockDone{});
 *
 *     // in Consumer, handling BlockReady<uint32_t> b:
 *     const volatile uint32_t* p = b.read();   // b.length elements, this dispatch only
 *     if (p == nullptr) { ... }                 // a loan of a stream restarted since: nothing to read
 *
 * The page this vocabulary belongs to is docs/design/block-stream.md,
 * "Block streams".
 *
 * Who calls what, and from where, and who owns a block until when:
 *  - the source fills its buffers (a DMA controller, or an interrupt
 *    handler on a machine with none); its completion handler posts
 *    BlockDone, legal from any context (kernel/post.hpp), never waiting;
 *  - the relay runs in the kernel loop, in main context: each dispatch
 *    first gives back to their sources the blocks it lent in its
 *    previous dispatch (release()), then lends at most one ready block
 *    per source to the subscribers (publish() of BlockReady) and, if it
 *    lent any, posts BlockDone to itself;
 *  - a subscriber may read the block only while handling that
 *    BlockReady, and must not keep the pointer: the buffer goes back to
 *    the source at the relay's next dispatch, which its self-post
 *    guarantees. The buffers themselves are the application's (or the
 *    source's), never the relay's. Nothing here waits, and nothing
 *    masks interrupts beyond what each post() and publish() does for
 *    the copy of its event (kernel/post.hpp).
 *
 * The contract is about blocks, not about DMA (docs/design/block-stream.md,
 * "The two concepts"). What the concepts below name is a shape: a
 * source that fills one caller-owned buffer while the caller drains
 * another and accounts for what it could not keep, and a player that
 * feeds one caller-owned table to a peripheral for ever. Where the
 * silicon has DMA both are DMA engines; on a machine with no DMA the
 * same concepts are satisfiable by an interrupt handler filling the
 * buffers - nothing here asks how a block gets full. The concepts are
 * the fixed point against which a platform's stream machinery is
 * measured, so that friction shows up as "this concept does not fit"
 * rather than as silent divergence (docs/design/block-stream.md, "Why a
 * fixed point").
 *
 * Why an active object at all, and why it is not a sampler
 * (docs/design/block-stream.md, "BlockRelay"). MeterSampler exists to
 * discard: a meter's latest value is the only one worth publishing, so
 * it paces publication below the capture rate and stale readings die in
 * the latch. A block stream is the opposite economy - every block must
 * reach its consumer exactly once, because the samples inside it exist
 * nowhere else. So BlockRelay is event-driven, not paced: the source's
 * own completion is the wakeup (the interrupt glue posts BlockDone),
 * the source's two buffers are the slack that absorbs dispatch latency,
 * and a consumer that falls behind shows up in the source's overrun
 * count - a source skips a lap rather than tear a block, or, riding a
 * circular channel that cannot skip (the CH32V203's and CH32V303's),
 * counts the block it wrote under its holder and answers false at that
 * block's release, which the relay passes on to the subscribers as a
 * BlockTorn naming the block - and the relay invents no second truth
 * beside the source's counts.
 *
 * The loan discipline, which is the whole design. A block is too big to
 * copy through a queue, so BlockReady carries a Lease::dispatch loan
 * (kernel/borrowed.hpp): valid during the receiving dispatch only. The
 * relay declares `LendsTo = Subs` and Tenuto refuses, when the program
 * is compiled, a list where a borrower does not precede it - which is
 * what makes the release timing correct: when a BlockRelay dispatch
 * starts, the kernel has already served every borrower's queue, so
 * every block lent in the previous dispatch has been consumed, and
 * releasing it back to the source is the first thing the new dispatch
 * does (LineReader's two-line-buffer contract, generalized,
 * util/line_reader.hpp). Between the lend and that release the source's
 * other buffer is the one being filled, so the consumer reads memory
 * nothing is writing. What the order guarantees is the timing; that a
 * subscriber keeps no copy of the pointer is the subscriber's duty,
 * which nothing checks.
 *
 * What is deliberately absent (docs/design/block-stream.md, "What is
 * deliberately absent"). A playback active object: a player needs no
 * pacing (the peripheral's own request paces it) and nothing to publish
 * per lap; its laps()/faults() are a readback, and an owner that wants
 * them as events arms its own TimeEvent. One-shot burst vocabulary: a
 * finite capture is a source started and stopped - or, below util, a
 * bare engine block - and earns a concept only when a second user
 * shapes it. What a stall costs and how a stream resumes is the source's
 * contract (release() restarts a source that stopped; a circular one never
 * stopped); whether the gap warrants an app-level response is the
 * subscriber's business, told by the overrun count it can read.
 *
 * (Host suite: test/test_block_stream.)
 */

#pragma once

#include <stdint.h>
#include <concepts>

#include "kernel/borrowed.hpp"
#include "kernel/event_queue.hpp"
#include "kernel/fsm.hpp"
#include "kernel/platform.hpp"
#include "kernel/post.hpp"

namespace brio {

/**
 * What BlockRelay needs of a source: caller-owned filled blocks handed
 * over whole, given back with release() - false for a block the source
 * could not keep intact while it was held - and the honest accounting:
 * laps filled, laps lost because the caller held both buffers, and
 * whether it is stalled right now. `element` is the sample type; ready()
 * hands the block back as pointer-to-volatile because the thing that
 * filled it is invisible to the compiler (a DMA controller today, an
 * interrupt tomorrow), and a plain implementation converts in for free.
 */
template <typename S>
concept BlockSource = requires {
    typename S::element;
    { S::ready() } -> std::convertible_to<const volatile typename S::element*>;
    { S::ready_length() } -> std::convertible_to<uint16_t>;
    { S::release() } -> std::convertible_to<bool>;
    { S::laps() } -> std::convertible_to<uint32_t>;
    { S::overruns() } -> std::convertible_to<uint32_t>;
    { S::stalled() } -> std::convertible_to<bool>;
};

/**
 * The playback half of the vocabulary: one caller-owned table fed to a
 * peripheral for ever. No active object consumes it - the readbacks are the
 * surface, and laps() moving is the one fact that says the stream is
 * alive. Named here so a platform's playback machinery has a contract
 * to meet, exactly as BlockSource does for capture.
 */
template <typename Pl>
concept BlockPlayer = requires {
    typename Pl::element;
    { Pl::laps() } -> std::convertible_to<uint32_t>;
    { Pl::faults() } -> std::convertible_to<uint32_t>;
    { Pl::running() } -> std::convertible_to<bool>;
    Pl::stop();
};

/// Posted to BlockRelay - by the completion glue (a block just filled)
/// or by the relay to itself (loans to return, blocks still waiting).
/// Carrying no source index is deliberate: a dispatch scans every
/// source, so a coalesced or dropped wakeup delays work and never loses
/// it.
struct BlockDone {};

/// Published per filled block: which source (its position in the
/// relay's list), the block as a Lease::dispatch loan, and how many
/// elements it holds. Read it during the receiving dispatch through read()
/// and keep no pointer to it; the relay hands the buffer back to the source
/// at its next dispatch (the one its self-post guarantees), after every
/// subscriber has handled this event.
///
/// THE LOAN IS READ THROUGH read(), WHICH ANSWERS NULL FOR A LOAN OF A
/// STREAM THE SOURCE HAS RESTARTED SINCE: a source that numbers its streams
/// (epoch()) voids every loan of the last stream at a new start, and a
/// BlockReady still queued when that happens points into a buffer the new
/// stream may already have written. The check is the loan's own - one call
/// to the source's epoch() - so no subscriber has to remember it; for a
/// source without epochs read() is the loan.
template <typename T>
class BlockReady {
public:
    BlockReady(uint8_t source_, Borrowed<const volatile T, Lease::dispatch> data, uint16_t length_,
               uint16_t sequence_ = 0, uint8_t stream_ = 0, uint8_t (*epoch_now)() = nullptr)
        : source(source_), length(length_), sequence(sequence_), stream(stream_), data_(data),
          epoch_now_(epoch_now) {}

    /// The block, this dispatch only: null when it was lent by a stream the
    /// source has restarted since (nothing of it is the old stream's any
    /// more), and for an empty loan.
    const volatile T* read() const {
        if (epoch_now_ != nullptr && epoch_now_() != stream) {
            return nullptr;
        }
        return data_.get();
    }

    uint8_t source;
    uint16_t length;
    /// The block's number among this source's blocks lent since the
    /// relay's init(), from zero, wrapping at 2^16: what a BlockTorn names.
    uint16_t sequence;
    /// The source's stream the block belongs to (its epoch(), for a source
    /// that has one; 0 otherwise).
    uint8_t stream;

private:
    Borrowed<const volatile T, Lease::dispatch> data_;
    uint8_t (*epoch_now_)();
};

/// Published AFTER THE FACT, when a source answers false at the release of
/// a block the relay lent, or when the loan was of a stream the source has
/// since restarted (its epoch() moved: the relay releases nothing into the
/// new stream, whose data the buffer may already hold): the block was
/// written under its holder while it was lent - the source rides a circular channel that cannot skip a
/// buffer (a source whose `can_tear` is true, the CH32V203's and CH32V303's
/// DmaPingPongEngine) and the subscriber held the block past the source's
/// one block's time. `source` and `sequence` name the BlockReady it came
/// as; what a subscriber made of that block is suspect, and the subscriber
/// decides what to do with it. The release - and so this event - comes at
/// the relay's dispatch after the subscribers', the first moment the relay
/// can ask. A source that never tears never causes one.
struct BlockTorn {
    uint8_t source;
    uint16_t sequence;
    /// The stream the block was lent from.
    uint8_t stream;
    /// True when the loan was VOIDED by a restart of its source (the stream
    /// moved on; the block may hold the new stream's data, and was never
    /// released into it), false when the block was written under its holder
    /// in its own stream - a void is no tear, and a policy that restarts on
    /// a tear does not restart again on it.
    bool voided;
};

/// Whether a source can write a block under its holder (it declares
/// `static constexpr bool can_tear = true`): the relay then publishes
/// BlockTorn, and every subscriber must accept it, which the relay checks
/// at compile time.
template <typename S>
inline constexpr bool block_source_can_tear = requires { requires S::can_tear; };

/// Whether a source numbers its streams (`static uint8_t epoch()`, moved by
/// every start() that voids the last stream's loans): the relay then stores
/// the number beside each loan and never releases a loan of an older stream
/// into the new one.
template <typename S>
inline constexpr bool block_source_has_epoch = requires {
    { S::epoch() } -> std::convertible_to<uint8_t>;
};

/// Whether every subscriber of a list accepts event Ev.
template <typename Ev, typename Subs>
inline constexpr bool block_subscribers_accept = false;
template <typename Ev, typename... Aos>
inline constexpr bool block_subscribers_accept<Ev, Subscribers<Aos...>> =
    (std::constructible_from<typename Aos::Event, Ev> && ...);

/**
 * The active object: woken by completions, it returns the loans of its
 * previous dispatch to their sources, then lends one ready block per
 * source to the subscribers - and re-posts itself whenever it lent
 * anything, so the returning dispatch is guaranteed even when the
 * stream has gone quiet (a stalled source may emit no further
 * completions; the self-post is what returns its loans).
 *
 * The relay configures no hardware and starts no stream - it does not
 * know any. The application arms its engines, binds the completion
 * glue (`post<Relay>(BlockDone{})` after the engine's complete()), and
 * lists the relay after its subscribers in Tenuto's list of active
 * objects; Tenuto's compile-time check on LendsTo holds it to that. At
 * most eight sources (the relay keeps one bit per source of what it
 * lent).
 */
template <Platform P, typename Subs, BlockSource... Sources>
    requires (sizeof...(Sources) > 0 && sizeof...(Sources) <= 8)
class BlockRelay : public Fsm<BlockRelay<P, Subs, Sources...>, BlockDone> {
    using Self = BlockRelay<P, Subs, Sources...>;
    using Base = Fsm<Self, BlockDone>;
    static constexpr bool any_can_tear = (block_source_can_tear<Sources> || ...);
    static_assert(!any_can_tear || block_subscribers_accept<BlockTorn, Subs>,
                  "brio BlockRelay: a source of this relay can write a lent block under its "
                  "holder (can_tear), so the relay publishes BlockTorn when it does - every "
                  "subscriber must accept BlockTorn in its Event list and decide what a torn "
                  "block it already read means");

public:
    using Event = typename Base::Event;
    using Status = typename Base::Status;

    static constexpr uint8_t source_count = sizeof...(Sources);

    /// Depth: one completion per source can land before the relay runs,
    /// plus its own self-post. An overflow is harmless by construction -
    /// any queued BlockDone triggers a full scan, so a dropped one delays
    /// work and loses none - and the queue's saturating counter still
    /// reports it.
    static inline EventQueue<Event, source_count + 2, P> queue;

    /// BlockReady is a Lease::dispatch loan: every subscriber must
    /// precede this active object in Tenuto's list (kernel/tenuto.hpp
    /// refuses otherwise, at compile time).
    using LendsTo = Subs;

    /// Forgets any loan and zeroes published(); configures no hardware
    /// and starts no stream. Called by Tenuto, in main context, before
    /// the first event.
    static void init() {
        lent_ = 0;
        published_ = 0;
        for (uint8_t i = 0; i < source_count; ++i) {
            next_sequence_[i] = 0;
            lent_sequence_[i] = 0;
            lent_stream_[i] = 0;
        }
        Base::start(&running);
    }

    static void dispatch(const Event& e) { Base::dispatch(e); }

    /// Blocks published since init(), all sources together. Saturating.
    static uint16_t published() { return published_; }

    /// A source's own accounting, passed through by list position - the
    /// relay keeps no second truth beside the source's. An index past the
    /// list answers 0.
    static uint32_t laps(uint8_t index) {
        uint32_t out = 0;
        uint8_t k = 0;
        (pick_laps<Sources>(k, index, out), ...);
        return out;
    }
    static uint32_t overruns(uint8_t index) {
        uint32_t out = 0;
        uint8_t k = 0;
        (pick_overruns<Sources>(k, index, out), ...);
        return out;
    }
    /// A source's stream number now (its epoch(); 0 for a source with none):
    /// what a subscriber compares with BlockReady::stream.
    static uint8_t stream(uint8_t index) {
        uint8_t out = 0;
        uint8_t k = 0;
        (pick_stream<Sources>(k, index, out), ...);
        return out;
    }

private:
    static Status running(const Event& e) {
        return match(e,
            [](Entry) { return Base::handled(); },
            [](Exit) { return Base::handled(); },
            [](BlockDone) {
                // 1. Every block lent in the previous dispatch has been
                //    consumed (the pack order guarantees the borrowers
                //    ran first): give the buffers back. For a stalled
                //    source this release is also what lets it fill a
                //    block again.
                uint8_t i = 0;
                told_ = false;
                (return_one<Sources>(i), ...);
                lent_ = 0;
                // A dispatch that told a tear or a void lends nothing: the
                // subscribers handle the BlockTorn first - and may restart
                // the stream on it - before any block is lent, so no lend
                // queued behind the BlockTorn can outlive a restart there.
                // The self-post comes back to lend.
                if (told_) {
                    post<Self>(BlockDone{});
                    return Base::handled();
                }
                // 2. Lend one ready block per source. One, not both a
                //    stall can hold: the second needs this dispatch's
                //    loan returned first, and the self-post below is
                //    what comes back for it.
                i = 0;
                (lend_one<Sources>(i), ...);
                if (lent_ != 0) {
                    post<Self>(BlockDone{});
                }
                return Base::handled();
            });
    }

    /// A lent block given back. A source that can tear answers false for a
    /// block written under its holder, and the subscribers are told
    /// (BlockTorn); a source that cannot answers true for every block the
    /// relay lent, there being one pending, and its answer carries nothing.
    template <typename S>
    static void return_one(uint8_t& i) {
        if (lent_ & static_cast<uint8_t>(1u << i)) {
            bool intact = true;
            bool voided = false;
            if constexpr (block_source_has_epoch<S>) {
                if (static_cast<uint8_t>(S::epoch()) != lent_stream_[i]) {
                    // A loan of a stream the source has since restarted: the
                    // new start() voided it, so nothing is released into the
                    // new stream - and the buffer it pointed into may already
                    // hold the new stream's data.
                    intact = false;
                    voided = true;
                } else {
                    intact = S::release();
                }
            } else {
                intact = S::release();
            }
            if constexpr (block_source_can_tear<S>) {
                if (!intact) {
                    (void)publish(Subs{}, BlockTorn{i, lent_sequence_[i], lent_stream_[i], voided});
                    told_ = true;
                }
            } else {
                (void)intact;
                (void)voided;
            }
        }
        ++i;
    }

    template <typename S>
    static void lend_one(uint8_t& i) {
        const volatile typename S::element* p = S::ready();
        if (p != nullptr) {
            lent_sequence_[i] = next_sequence_[i];
            next_sequence_[i] = static_cast<uint16_t>(next_sequence_[i] + 1u);
            if constexpr (block_source_has_epoch<S>) {
                lent_stream_[i] = static_cast<uint8_t>(S::epoch());
            }
            uint8_t (*epoch_now)() = nullptr;
            if constexpr (block_source_has_epoch<S>) {
                epoch_now = &S::epoch;
            }
            publish(Subs{}, BlockReady<typename S::element>{i, lend<Lease::dispatch>(p), S::ready_length(),
                                                            lent_sequence_[i], lent_stream_[i], epoch_now});
            lent_ |= static_cast<uint8_t>(1u << i);
            if (published_ != UINT16_MAX) {
                ++published_;
            }
        }
        ++i;
    }

    /// The pack unrolled into a chain of compares - the MeterSampler
    /// shape (the sources are monostates whose constructors are deleted,
    /// so the pick is by type, never by value).
    template <typename S>
    static void pick_laps(uint8_t& k, uint8_t index, uint32_t& out) {
        if (k++ == index) {
            out = S::laps();
        }
    }

    template <typename S>
    static void pick_overruns(uint8_t& k, uint8_t index, uint32_t& out) {
        if (k++ == index) {
            out = S::overruns();
        }
    }

    template <typename S>
    static void pick_stream(uint8_t& k, uint8_t index, uint8_t& out) {
        if (k++ == index) {
            if constexpr (block_source_has_epoch<S>) {
                out = static_cast<uint8_t>(S::epoch());
            }
        }
    }

    static inline uint8_t lent_ = 0;
    static inline uint16_t published_ = 0;
    /// This dispatch told a BlockTorn (no lend in it).
    static inline bool told_ = false;
    /// Per source: the next block's number, and the number of the block on
    /// loan (BlockReady::sequence, BlockTorn::sequence).
    static inline uint16_t next_sequence_[source_count] = {};
    static inline uint16_t lent_sequence_[source_count] = {};
    /// Per source: the stream of the block on loan (BlockReady::stream).
    static inline uint8_t lent_stream_[source_count] = {};
};

} // namespace brio
