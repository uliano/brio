/*
 * bdma_v1.hpp
 *
 * ST's basic DMA controller, version 1: up to eight channels, each moving
 * one block of data items between two addresses with no CPU in the path,
 * one bus read and one bus write an item. The STM32G0 (RM0444 chapter 10)
 * and the STM32G4 (RM0440 chapter 12) carry it; the two chapters agree
 * word for word, so section numbers below are RM0444's, and RM0440's 12.n
 * is 10.n. WCH's CH32V00x, CH32V203, CH32V303 and CH32X035 carry the same
 * registers, and what is different there is a member of the chip's table
 * (BdmaV1Book below). The registers are brio/st/regs/bdma_v1.hpp, the
 * document docs/st/bdma_v1.md.
 *
 * What a program does with it: a serial port's or a bus's blocks, a
 * waveform played into a converter for ever, a stream captured into two
 * buffers in turn, a memory copy. Most programs meet it only by naming an
 * engine in a transport's template (the Uart, the SpiHost and the I2cHost
 * take a transmit and a receive engine as optional slots). A program never
 * names the types below: its family's dma.hpp (brio/stm32g0/dma.hpp and its
 * siblings) binds them to the chip and calls them
 *
 *   Dma<n>                  the block: its bus clock, its reset, the two
 *                           flag registers every channel reports into,
 *                           and how many channels it has;
 *   DmaChannel<n, ch>       the resource: one channel's four registers,
 *                           the enable discipline the chapter states, the
 *                           flags and one ISR body;
 *   DmaTxEngine / DmaRxEngine
 *                           the two tasks a byte transport wants (a task
 *                           is the driver class a util service drives):
 *                           drain a run into a peripheral, fill a run from
 *                           one - or, the receive engine's second shape,
 *                           fill a ring from one for ever (util/ring.hpp's
 *                           HardwareRing reads it);
 *   DmaLoopEngine           the task a waveform wants: one caller-owned
 *                           table played for ever (util/block_stream.hpp's
 *                           BlockPlayer);
 *   DmaPingPongEngine       the task a sampled stream wants: fill one
 *                           caller-owned buffer while the caller drains the
 *                           other (util/block_stream.hpp's BlockSource);
 *   DmaCopyEngine           the task a framebuffer wants: copy a run of
 *                           memory, or fill one from a cell, in the
 *                           controller's memory-to-memory mode.
 *
 * and those names are used from here on. On a CH32 they stand for
 * wch/dma_engines.hpp's classes: these, with the verbs its programs call.
 * The smallest use, a copy with no peripheral and no request:
 *
 *     using Copy = brio::DmaCopyEngine<1, 1>;       // DMA1, channel 1
 *     Copy::arm();                                  // the clock, the channel, its word
 *     (void)Copy::copy(dst_words, src_words, 512);  // 512 words, word beats
 *     extern "C" void DMA1_Channel1_IRQHandler() {
 *         const uint8_t f = Copy::service();
 *         if ((f & Copy::flag_error) != 0u) { (void)Copy::abandon(); }
 *         else if ((f & Copy::flag_complete) != 0u) { (void)Copy::complete(); }
 *     }
 *
 * HOW A REQUEST REACHES A CHANNEL IS THE CHIP'S. An engine is armed with
 * the number its peripheral publishes for a request, and hands it to the
 * chip's table (route() of BdmaV1Chip below) without knowing what the
 * number means: a multiplexer's input on the STM32G0 and the STM32G4
 * (brio/st/dmamux_v1.hpp), nothing at all on a chip whose requests are
 * wired to their channels. 0 is no request.
 *
 * A channel has one owner for the whole image, checked when the program
 * compiles (util/dma_owner.hpp, docs/design/dma.md "The ownership rule"):
 * a transport claims the engines in its slots for its request and a copy
 * engine its channel for its own tag; the other engines learn their request
 * at arm(), so a program that arms one by hand, or programs a DmaChannel
 * itself, makes the claim beside it.
 *
 * Who calls what. An engine's arm() is called once, from main() or from
 * the owning driver's init(), before the first block: it opens the
 * controller's clock, so the controller needs no init() of its own. A
 * block is started (start(), copy(), fill(), the ring's start()) from an
 * active object's handler - an active object being an object the kernel
 * serves one event at a time, its handler the dispatch of one event
 * (kernel/active_object.hpp) - or from the owner's completion handler;
 * an owner that starts blocks from both contexts takes the claim under
 * its own guard and launches outside it (DmaTxEngine's claim() and
 * launch() say how). service() is the channel's interrupt body, called
 * from the vector the program binds, on a shared vector once per engine
 * the handler owns; complete(), abandon() and fail() are called from
 * that handler on the flags service() reports, and only they decide
 * what a flag means. The readings - remaining(), laps(), progress(),
 * busy(), ready() - are one register or one word read from any context;
 * take() is none of them, it stores what it has counted, and belongs to the
 * one context that starts the runs. Nothing in this file waits, spins or
 * blocks. Interrupts are masked for a few instructions at a time: in
 * DmaChannel::arm()'s
 * read-modify-write of CCR, where an engine's abandon() or DmaTxEngine's
 * stop() takes a block's end, and in DmaPingPongEngine::release(), whose
 * counters the handler shares. The memory an engine is handed stays the
 * caller's and must stay put: a run or a cell until complete() (or
 * abandon()) ends the block, a ring or a table until stop(), the
 * ping-pong's two buffers for the stream's life, the buffer ready() names
 * until release() hands it back; nothing is copied. What the program stored
 * there before a start is in memory when the channel runs: every start has a
 * compiler fence (std::atomic_signal_fence, no instruction) before the store
 * of EN. The other way is the program's: it reads what a channel wrote
 * through a volatile access, or after a fence of its own.
 *
 * Every engine has two moments: arm() writes everything constant for a
 * binding once - the clock, the request, CPAR, and the CCR word, which the
 * engine keeps because the register cannot (its fields are read-only while
 * EN is set) - and a block's start is DmaChannel::restart(): five stores,
 * no read, the beat's width from the caller's element type. The section
 * "the engines: what they share", above the engines, says it at length.
 *
 * The level an engine arms at is its peripheral's (docs/design/dma.md).
 * The arbiter grants one single transfer at a time to the highest level
 * asking, the lower channel number between equals, and alternates a
 * memory-to-memory channel with any other requester (10.4.4) - so one copy
 * starves nothing, but two copies alternate with each other and a receive
 * ring ranked below them waits for the pair. So the defaults are the
 * rule's, by direction: the receive engine and the ping-pong source at
 * very_high (their peripheral overruns), the transmit engine and the player
 * at high (theirs waits or holds its last value), the copy at low (no
 * request paces it); a transport names its own level at the call.
 *
 * Two facts of this controller shape the engines:
 *
 *  - A request is a level served on enable, not an edge latched on the
 *    rise. 10.4.3 spells the handshake out: the peripheral drives its
 *    request, the controller acknowledges, the peripheral releases. A
 *    channel enabled while its peripheral's request already stands
 *    therefore serves it at once, and no verb kicks a first beat.
 *
 *  - There is a hardware circular mode (CCR.CIRC). At the end of a block
 *    CNDTR and both current addresses reload themselves and the channel
 *    keeps serving requests, with no CPU in the path at all. That is what
 *    DmaLoopEngine is built on, and why its player has no window at a lap's
 *    end: the interrupt at the wrap counts laps, it does not create them.
 *    The receive engine's ring is the same mode in the other direction: the
 *    channel writes a ring's storage lap after lap and its count register
 *    is the ring's producer index.
 *
 * Why DmaPingPongEngine is not circular is said on the class: a circular
 * channel never stops, so it cannot keep the promise that a buffer handed
 * over is whole.
 *
 * What software never does here: write CGIFx, the clear of a channel's
 * four flags at once. ST's errata for the STM32G0 (ES0548 2.4.1, DMA
 * disable failure and error flag omission upon simultaneous transfer error
 * and global flag clear) say that such a write landing in the cycle of a
 * transfer error loses the automatic disable and the TEIFx flag, and that
 * the workaround is to clear the three specific flags. clear() masks the
 * global bit out, so no caller can write it, on any chip.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <atomic>
#include <concepts>
#include <span>
#include <type_traits>

#include "kernel/shared.hpp"
#include "st/chip.hpp"
#include "st/regs/bdma_v1.hpp"
#include "util/dma_owner.hpp"
#include "util/ring.hpp"

namespace brio {

/**
 * The answers of a chip whose controller is the chapter's, no more
 * and no less: its table derives from this. Each costs such a chip nothing,
 * for the driver asks it while it compiles. A chip that answers otherwise
 * hides the member with its own:
 *
 *   dma_apart<n, ch>()    true for a channel whose registers and flags do
 *                         not stand in the block at their number's place.
 *                         The table then has a type `DmaApart<n, ch>` that
 *                         says where they do: regs(), status(), clear() and
 *                         `shift`, as BdmaV1Place below spells them;
 *   dma_page_bytes<n>()   a power of two when the address counters of
 *                         controller n wrap inside a page of that size,
 *                         instead of carrying into the next: every verb
 *                         then refuses a block that crosses a page's end;
 *   dma_tells_running     true when somebody has to know which channels
 *                         run (a core whose sleep stops the bus): the
 *                         table's `dma_running<n, ch>(bool)` is told before
 *                         EN rises and after it falls, once or more for
 *                         one change, and an engine whose block is over
 *                         lowers EN, which the chapter leaves standing.
 *
 * Four more are of no use to the driver, whose verbs are the same either way;
 * they are the block's behaviour on the chip, which its suite judges
 * (test/st/bdma_v1_suite.hpp) and a program that mixes copies and transports
 * has to know:
 *
 *   dma_copies_give_way   a memory-to-memory channel that was served gives
 *                         way to any other that asks (10.4.4). False where
 *                         the order of level and number is all, so that a
 *                         channel a copy outranks waits for the copy's end;
 *   dma_error_holds       EN cannot be set again while the error's flag
 *                         stands (10.4.7). False where the manual does not
 *                         say it;
 *   dma_held_fields       the fields of CCR a write leaves as they were while
 *                         EN is set (10.6.3 says "read-only" of each): a mask
 *                         of what the chip's own manual names;
 *   dma_holds_addresses   the same of CPAR and CMAR. 10.6.5 and 10.6.6 only
 *                         forbid the write.
 */
struct BdmaV1Book {
    template <uint8_t n, uint8_t ch>
    static constexpr bool dma_apart() {
        return false;
    }
    template <uint8_t n>
    static constexpr uint32_t dma_page_bytes() {
        return 0;
    }
    static constexpr bool dma_tells_running = false;
    static constexpr bool dma_copies_give_way = true;
    static constexpr bool dma_error_holds = true;
    static constexpr uint32_t dma_held_fields = BdmaV1Regs::Ccr::dir | BdmaV1Regs::Ccr::pinc | BdmaV1Regs::Ccr::minc |
                                                BdmaV1Regs::Ccr::psize | BdmaV1Regs::Ccr::msize | BdmaV1Regs::Ccr::pl |
                                                BdmaV1Regs::Ccr::mem2mem;
    static constexpr bool dma_holds_addresses = false;
};

/**
 * What the driver asks of a chip beyond StChip (st/chip.hpp): the
 * controllers it has, numbered from 1 as the manual numbers them, their
 * channels, and how a peripheral's request reaches one. A controller the
 * part has not answers 0 channels and is asked nothing else.
 */
template <typename C>
concept BdmaV1Chip = StChip<C> && requires(bool on, uint8_t request, const volatile void* at) {
    /// How many channels controller n has, 0 for no such controller.
    { C::template dma_channels<1>() } -> std::same_as<uint8_t>;
    { C::template dma_regs<1>() } -> std::same_as<BdmaV1Regs::Block<typename C::Word>&>;
    /// The controller's clock gate - and with it, where the chip has a
    /// multiplexer in front of the controller, that one's.
    C::template dma_clock<1>(on);
    { C::template dma_clock<1>() } -> std::same_as<bool>;
    /// Every register of the controller back to its reset value. What else
    /// the bit resets is the chip's to say.
    C::template dma_reset<1>();
    /// The interrupt line channel ch reports on. Several share one on some
    /// chips.
    { C::template dma_irq<1>(uint8_t{1}) } -> std::same_as<typename C::Irq>;
    /// Let request `request` reach channel ch of controller n, 0 for none.
    C::template dma_route<1, 1>(request);
    /// An address as CPAR and CMAR hold it.
    { C::dma_address(at) } -> std::same_as<uint32_t>;
    /// What a maker adds to the chapter or takes from it. BdmaV1Book
    /// answers for a controller that is the chapter's and no more.
    { C::template dma_apart<1, 1>() } -> std::same_as<bool>;
    { C::template dma_page_bytes<1>() } -> std::same_as<uint32_t>;
    { C::dma_tells_running } -> std::convertible_to<bool>;
    { C::dma_copies_give_way } -> std::convertible_to<bool>;
    { C::dma_error_holds } -> std::convertible_to<bool>;
    { C::dma_held_fields } -> std::convertible_to<uint32_t>;
    { C::dma_holds_addresses } -> std::convertible_to<bool>;
} && static_cast<uint8_t>(C::dma_level_copy) == 0u && static_cast<uint8_t>(C::dma_level_waits) == 2u &&
    static_cast<uint8_t>(C::dma_level_loses) == 3u;   // DmaPriority's codes are CCR.PL's

// ---- vocabulary ---------------------------------------------------------------

/// CCR.PSIZE / CCR.MSIZE (10.6.3): the width of one bus access. The code
/// is not the width - `dma_width_bytes()` is.
enum class DmaWidth : uint8_t {
    byte = 0,
    half = 1,
    word = 2,
};

constexpr uint8_t dma_width_bytes(DmaWidth w) {
    switch (w) {
        case DmaWidth::byte: return 1;
        case DmaWidth::half: return 2;
        default: return 4;
    }
}

/**
 * THE ELEMENT TYPE IS THE ACCESS WIDTH. One `sizeof` decides PSIZE,
 * MSIZE and the address arithmetic together, so they cannot disagree.
 *
 * Only the three widths the silicon has are element types: anything else
 * is a compile error at the engine that named it, which is where a
 * programmer can read it.
 */
template <typename Elem>
constexpr DmaWidth dma_width_of() {
    static_assert(sizeof(Elem) == 1 || sizeof(Elem) == 2 || sizeof(Elem) == 4,
                  "a DMA element is one bus access wide: 1, 2 or 4 bytes "
                  "(CCR.PSIZE/MSIZE have no other code)");
    return sizeof(Elem) == 1   ? DmaWidth::byte
           : sizeof(Elem) == 2 ? DmaWidth::half
                               : DmaWidth::word;
}

/**
 * CCR.DIR (10.6.3), and the register naming trap it carries. DIR does not
 * say "peripheral" or "memory": it says WHICH SIDE IS THE SOURCE. With
 * DIR = 0 the CPAR side is read and the CMAR side written; with DIR = 1 it
 * is the other way round. In memory-to-memory mode both sides are memory
 * and the names mean nothing at all - which is why the enumerators here
 * are spelled from the SOURCE, and the transfer struct calls its two ends
 * `peripheral` and `memory` only because that is what the registers are
 * called.
 */
enum class DmaDirection : uint8_t {
    peripheral_to_memory = 0,   ///< DIR = 0: CPAR is read, CMAR is written
    memory_to_peripheral = 1,   ///< DIR = 1: CMAR is read, CPAR is written
};

/// The four bits one channel owns in ISR and IFCR (10.6.1, 10.6.2),
/// brought down to channel 1's place.
struct DmaFlag {
    static constexpr uint32_t global = BdmaV1Regs::Isr::gif;      ///< read only here (`all` says why)
    static constexpr uint32_t complete = BdmaV1Regs::Isr::tcif;
    static constexpr uint32_t half = BdmaV1Regs::Isr::htif;
    static constexpr uint32_t error = BdmaV1Regs::Isr::teif;
    /// Everything a caller may clear. The global bit is not in it: the
    /// file header's last paragraph.
    static constexpr uint32_t all = complete | half | error;
};

/// Everything about a channel that is not an address or a length. A
/// running channel keeps the configuration it was enabled with (10.6.3),
/// so configure() refuses while it is enabled.
template <typename Priority>
struct BdmaV1Config {
    DmaDirection direction = DmaDirection::peripheral_to_memory;
    bool circular = false;              ///< CIRC: reload and keep going
    bool memory_to_memory = false;      ///< MEM2MEM: no request, run on enable
    bool peripheral_increment = false;  ///< PINC
    bool memory_increment = true;       ///< MINC
    DmaWidth peripheral_width = DmaWidth::byte;   ///< PSIZE
    DmaWidth memory_width = DmaWidth::byte;       ///< MSIZE
    Priority priority = static_cast<Priority>(0);  ///< PL, the lowest level
};

/// "The states of MEM2MEM and CIRC bits must not be both high at the same
/// time" (10.6.3), as a predicate the driver refuses by.
template <typename Priority>
constexpr bool bdma_v1_config_valid(const BdmaV1Config<Priority>& c) {
    return !(c.circular && c.memory_to_memory);
}

/// PSIZE and MSIZE set to one width: the two halves of a beat, which on
/// every engine of this file are the same width (the packing between two
/// widths, 10.4.6, is the channel verbs').
constexpr uint32_t dma_ccr_width(DmaWidth w) {
    return BdmaV1Regs::Ccr::psize.of(static_cast<uint32_t>(w)) | BdmaV1Regs::Ccr::msize.of(static_cast<uint32_t>(w));
}

/// CCR's configuration fields OR-ed onto `v` (the interrupt enables a
/// caller keeps, or nothing), EN left out: what configure() stores, and
/// the value an engine composes ONCE, at arm().
template <typename Priority>
constexpr uint32_t bdma_v1_ccr(const BdmaV1Config<Priority>& c, uint32_t v = 0) {
    using Ccr = BdmaV1Regs::Ccr;
    if (c.direction == DmaDirection::memory_to_peripheral) {
        v |= Ccr::dir;
    }
    if (c.circular) {
        v |= Ccr::circ;
    }
    if (c.memory_to_memory) {
        v |= Ccr::mem2mem;
    }
    if (c.peripheral_increment) {
        v |= Ccr::pinc;
    }
    if (c.memory_increment) {
        v |= Ccr::minc;
    }
    v |= Ccr::psize.of(static_cast<uint32_t>(c.peripheral_width));
    v |= Ccr::msize.of(static_cast<uint32_t>(c.memory_width));
    v |= Ccr::pl.of(static_cast<uint32_t>(c.priority));
    return v;
}

/// One block transfer: both ends and how many data items. The names are
/// the registers' (CPAR, CMAR); which one is the source is `direction`'s
/// to say.
template <typename Priority>
struct BdmaV1Transfer {
    volatile void* peripheral = nullptr;   ///< CPAR
    volatile void* memory = nullptr;       ///< CMAR
    uint16_t count = 0;                    ///< CNDTR, in data items
    BdmaV1Config<Priority> config{};
};

template <typename Priority>
constexpr bool bdma_v1_transfer_valid(const BdmaV1Transfer<Priority>& t) {
    return t.peripheral != nullptr && t.memory != nullptr && t.count != 0u && bdma_v1_config_valid(t.config);
}

/// How far a running channel has got. The reading costs nothing and is
/// never refused: CNDTR is a live register the controller decrements,
/// readable at any time (10.6.4), so nothing has to be suspended and no
/// write-back has to be judged.
struct DmaProgress {
    uint16_t remaining = 0;   ///< data items still to move
    uint16_t done = 0;        ///< data items moved in the current block
};

/// The null request: a channel routed to it moves nothing unless MEM2MEM
/// runs it.
constexpr uint8_t dma_request_none = 0;

// ---- the block ----------------------------------------------------------------

/**
 * Dma<n>: one controller. Two registers of its own (ISR and IFCR) and a
 * clock; everything else belongs to a channel.
 *
 * reset() is for bring-up: it takes every channel of the controller with
 * it, whoever owns them, and on some chips the request multiplexer too (the
 * family's document says). A program with a live channel uses the channel's
 * stop() instead.
 */
template <BdmaV1Chip C, uint8_t n>
struct BdmaV1 {
    static_assert(C::template dma_channels<n>() != 0u,
                  "brio Dma: this device has no such DMA controller (they are "
                  "numbered from ONE, and the smaller parts have one alone)");

    BdmaV1() = delete;

    static constexpr uint8_t instance = n;
    static constexpr uint8_t channels = C::template dma_channels<n>();

    [[gnu::always_inline]] static BdmaV1Regs::Block<typename C::Word>& regs() { return C::template dma_regs<n>(); }

    /// The controller's clock gate, and the multiplexer's in front of it.
    static void bus_clock(bool on) { C::template dma_clock<n>(on); }
    static bool bus_clock() { return C::template dma_clock<n>(); }

    /// Every register of the controller back to its reset value.
    static void reset() { C::template dma_reset<n>(); }

    /// The whole interrupt status register: four bits per channel, the
    /// group of channel `ch` at 4 * (ch - 1).
    static uint32_t flags() { return regs().ISR; }

    static constexpr uint32_t flag_shift(uint8_t ch) {
        return static_cast<uint32_t>(BdmaV1Regs::flags_each) * (ch - 1u);
    }

    /// The interrupt line channel `ch` reports on. Where several channels
    /// share one, a handler answers for a set.
    static constexpr typename C::Irq irq(uint8_t ch) { return C::template dma_irq<n>(ch); }
};

/// Where channel ch of controller n has its registers and its four flags: in
/// the controller's block at its number's place (10.6), or where the chip's
/// table says.
template <typename C, uint8_t n, uint8_t ch, bool apart = C::template dma_apart<n, ch>()>
struct BdmaV1Place {
    /// The channel's four registers.
    [[gnu::always_inline]] static auto& regs() { return C::template dma_regs<n>().channel[ch - 1u]; }
    /// The status register its flags are in, read, and the one that clears
    /// them, written.
    [[gnu::always_inline]] static uint32_t status() { return C::template dma_regs<n>().ISR; }
    [[gnu::always_inline]] static void clear(uint32_t word) { C::template dma_regs<n>().IFCR = word; }
    /// How far its group of four stands from the lowest bit of both.
    static constexpr uint32_t shift = BdmaV1<C, n>::flag_shift(ch);
};
template <typename C, uint8_t n, uint8_t ch>
struct BdmaV1Place<C, n, ch, true> : C::template DmaApart<n, ch> {};

namespace bdma_v1_detail {

/// Whether `items` of `bytes` each from `at` on stay inside one page of
/// controller n; always, on a controller whose addresses carry.
template <typename C, uint8_t n>
[[gnu::always_inline]] inline bool in_page(const volatile void* at, uint32_t items, uint32_t bytes) {
    if constexpr (C::template dma_page_bytes<n>() != 0u) {
        constexpr uint32_t page = C::template dma_page_bytes<n>();
        static_assert((page & (page - 1u)) == 0u, "a page of the address counters is a power of two");
        return (C::dma_address(at) & (page - 1u)) + items * bytes <= page;
    } else {
        return true;
    }
}

}  // namespace bdma_v1_detail

// ---- the channel --------------------------------------------------------------

/**
 * DmaChannel<n, ch>: one channel of controller n, numbered as the
 * silicon numbers it (1-based; there is no channel 0).
 *
 * THE ENABLE DISCIPLINE IS THE CHAPTER'S.
 * 10.4.5's "channel state and disabling a channel" says plainly that
 * suspend-and-resume is NOT SUPPORTED: a channel disabled mid-block and
 * re-enabled without reprogramming is not guaranteed to finish correctly.
 * The supported sequence is abort-and-restart - disable, reconfigure,
 * enable, in SEPARATE writes to CCR - and load() is exactly that
 * sequence. What this driver never offers is the unsupported one.
 *
 * A TRANSFER ERROR DISABLES THE CHANNEL IN HARDWARE (10.4.7) and EN
 * cannot be set again until TEIFx is cleared. enable(true) therefore
 * fails, visibly, on a channel whose error flag still stands - which is
 * the one place this driver's `false` means "the silicon refused", not
 * "the driver refused".
 */
template <BdmaV1Chip C, uint8_t n, uint8_t ch>
class BdmaV1Channel {
    static_assert(C::template dma_channels<n>() != 0u, "brio DmaChannel: this device has no such DMA controller");
    static_assert(ch >= 1u && ch <= C::template dma_channels<n>(),
                  "brio DmaChannel: this controller has no such channel - they are "
                  "numbered from ONE, and how many there are is the part's "
                  "(Dma<n>::channels)");

    using Place = BdmaV1Place<C, n, ch>;
    using Ccr = BdmaV1Regs::Ccr;

    /// Tell the chip that the channel runs, or no longer does, where the
    /// chip asks for it (BdmaV1Book).
    [[gnu::always_inline]] static void tell(bool on) {
        if constexpr (C::dma_tells_running) {
            C::template dma_running<n, ch>(on);
        }
    }

public:
    BdmaV1Channel() = delete;

    using Priority = typename C::DmaPriority;
    using Config = BdmaV1Config<Priority>;
    using Transfer = BdmaV1Transfer<Priority>;

    static constexpr uint8_t controller = n;
    static constexpr uint8_t index = ch;

    /// The channel's four registers.
    [[gnu::always_inline]] static auto& regs() { return Place::regs(); }

    static constexpr typename C::Irq irq() { return C::template dma_irq<n>(ch); }

    // -- enable ------------------------------------------------------------

    static bool enabled() { return (regs().CCR & Ccr::en) != 0u; }

    /**
     * Set or clear CCR.EN in a write of its own (10.4.5: the disable and
     * the reconfiguration must be separate accesses).
     *
     * For `true`, returns whether the channel really came up: the
     * silicon refuses the bit while TEIFx stands (10.4.7). For `false`,
     * always true - a disable cannot fail, though what a mid-block one
     * leaves in CNDTR is not to be trusted.
     */
    static bool enable(bool on) {
        if (!on) {
            regs().CCR = regs().CCR & ~Ccr::en;
            tell(false);
            return true;
        }
        tell(true);
        std::atomic_signal_fence(std::memory_order_seq_cst);   // restart() says why
        regs().CCR = regs().CCR | Ccr::en;
        const bool up = enabled();
        if (!up) {
            tell(false);
        }
        return up;
    }

    // -- configuration -----------------------------------------------------

    /// Write CCR's configuration fields. REFUSED while the channel is
    /// enabled: they are read-only then, or not to be written (10.6.3). The
    /// interrupt enables are NOT touched here - arm() owns them, so a
    /// re-configuration cannot disarm a handler by omission.
    static bool configure(const Config& c) {
        if (enabled() || !bdma_v1_config_valid(c)) {
            return false;
        }
        const uint32_t armed = regs().CCR & (Ccr::tcie | Ccr::htie | Ccr::teie);
        regs().CCR = bdma_v1_ccr(c, armed);
        return true;
    }

    static uint32_t control() { return regs().CCR; }

    /// Read back the two mode bits a caller may want to ASK about rather
    /// than remember.
    static bool circular() { return (regs().CCR & Ccr::circ) != 0u; }
    static bool memory_to_memory() { return (regs().CCR & Ccr::mem2mem) != 0u; }

    /// CNDTR. Writable only with the channel disabled (10.6.4), and a
    /// zero here serves nothing whatever the enable says.
    static bool set_count(uint16_t count) {
        if (enabled()) {
            return false;
        }
        regs().CNDTR = count;
        return true;
    }
    static uint16_t count() { return static_cast<uint16_t>(regs().CNDTR); }

    /// CPAR and CMAR, the two ends. Written with the channel disabled
    /// (10.6.5, 10.6.6) - the order load() and prepare() keep, and a caller
    /// programming the registers one by one keeps it too.
    static void set_peripheral(volatile void* address) { regs().CPAR = C::dma_address(address); }
    static void set_memory(volatile void* address) { regs().CMAR = C::dma_address(address); }

    /**
     * The whole abort-and-restart sequence of 10.4.5, in the order that
     * chapter gives: disable, program, enable. Leaves the channel RUNNING.
     *
     * A standing transfer error is cleared first - not to hide it, but
     * because EN cannot be set while TEIFx stands and the caller has
     * already decided to start a new block. Whoever wants to know a block
     * died reads flags() before calling this, or counts faults() on an
     * engine.
     */
    static bool load(const Transfer& t) { return prepare(t) && enable(true); }

    /// Program a block without starting it: a multiplexer in front of the
    /// controller asks for the channel completely set up and NOT enabled
    /// before its own channel is written (11.4.3).
    static bool prepare(const Transfer& t) {
        if (!bdma_v1_transfer_valid(t) || !in_page(t)) {
            return false;
        }
        (void)enable(false);
        clear(DmaFlag::all);
        if (!configure(t.config)) {
            return false;
        }
        set_peripheral(t.peripheral);
        set_memory(t.memory);
        return set_count(t.count);
    }

    /// Whether both ends of a block stay inside one page of a controller
    /// whose address counters wrap (BdmaV1Book); always, on any other.
    static bool in_page(const Transfer& t) {
        const auto end_ok = [&t](const volatile void* at, bool moves, DmaWidth w) {
            return !moves || bdma_v1_detail::in_page<C, n>(at, t.count, dma_width_bytes(w));
        };
        return end_ok(t.peripheral, t.config.peripheral_increment, t.config.peripheral_width) &&
               end_ok(t.memory, t.config.memory_increment, t.config.memory_width);
    }

    /// The IFCR word that clears this channel's three flags - never CGIFx.
    static constexpr uint32_t clear_word = DmaFlag::all << Place::shift;

    /**
     * THE PER-BLOCK RESTART of a channel whose configuration word its
     * owner keeps: 10.4.5's abort-and-restart sequence reduced to the
     * registers that change, FIVE STORES AND NO READ -
     *
     *   CCR   = ccr, EN clear: the first of 10.4.5's separate writes, and
     *           the configuration rewritten whole as EN falls, so nothing a
     *           previous binding left can ride along;
     *   IFCR  = this channel's three flags: a previous block's TC, the HT
     *           the hardware sets whether or not HTIE is armed, a TE -
     *           EN would be refused while TEIF stands (10.4.7), so after
     *           this store the enable below cannot fail and is not read
     *           back;
     *   CMAR, CNDTR = the block (CNDTR takes a write only with EN down,
     *           10.6.4);
     *   CCR   = ccr | EN: steps 4 and 5 of the configuration procedure in
     *           one access, which 10.4.5's note allows.
     *
     * CPAR is not here: it is constant for a binding and written once, at
     * an engine's arm(). The caller guarantees what 10.4.5 asks of an
     * abort - no transfer in flight on the channel: the previous block
     * complete, a channel never started, or one stopped by an error.
     *
     * Before the last store, a compiler fence. CMAR takes an address as a
     * number and the stores here are volatile, which orders them among
     * themselves and not after the program's plain ones: with this function
     * inlined, GCC drops what the program stored into the block when it
     * stores there again after the block's end.
     */
    [[gnu::always_inline]] static void restart(uint32_t ccr, const volatile void* memory, uint16_t count) {
        auto& c = regs();
        c.CCR = ccr;
        Place::clear(clear_word);
        c.CMAR = C::dma_address(memory);
        c.CNDTR = count;
        tell(true);
        std::atomic_signal_fence(std::memory_order_seq_cst);
        c.CCR = ccr | Ccr::en;
    }

    /// The same with the CPAR side moved too - memory to memory, where
    /// both ends are the block's: six stores.
    [[gnu::always_inline]] static void restart(uint32_t ccr, const volatile void* peripheral,
                                               const volatile void* memory, uint16_t count) {
        auto& c = regs();
        c.CCR = ccr;
        Place::clear(clear_word);
        c.CPAR = C::dma_address(peripheral);
        c.CMAR = C::dma_address(memory);
        c.CNDTR = count;
        tell(true);
        std::atomic_signal_fence(std::memory_order_seq_cst);
        c.CCR = ccr | Ccr::en;
    }

    /// The block is over, its flag taken: on a chip that has to know which
    /// channels run (BdmaV1Book), EN lowered by the word its owner keeps and
    /// the chip told. Nothing at all on any other: a channel whose count is
    /// zero serves no request, EN set or not (10.6.4).
    [[gnu::always_inline]] static void retire(uint32_t ccr) {
        if constexpr (C::dma_tells_running) {
            regs().CCR = ccr;
            tell(false);
        } else {
            (void)ccr;
        }
    }

    // -- flags and interrupts ----------------------------------------------

    /// This channel's four bits in a word read from its status register,
    /// shifted down to DmaFlag's positions.
    static constexpr uint32_t flags_in(uint32_t word) { return (word >> Place::shift) & 0xFu; }
    /// The status register's word: every flag of the channels that share it.
    [[gnu::always_inline]] static uint32_t flags_word() { return Place::status(); }
    /// This channel's four bits, now.
    static uint32_t flags() { return flags_in(flags_word()); }
    static bool flag(uint32_t mask) { return (flags() & mask) != 0u; }

    /// Clear this channel's flags. The global bit is masked out and there
    /// is no way to ask for it (the file header's last paragraph); clearing
    /// all three specific bits clears GIFx anyway (10.6.2).
    static void clear(uint32_t mask) { Place::clear((mask & DmaFlag::all) << Place::shift); }

    /// CCR's three interrupt enables, with the channel disabled (10.6.3).
    /// Read-modify-write under a guard: the handler touches the same
    /// register.
    static void arm(uint32_t mask, bool on) {
        uint32_t bits = 0;
        if ((mask & DmaFlag::complete) != 0u) {
            bits |= Ccr::tcie;
        }
        if ((mask & DmaFlag::half) != 0u) {
            bits |= Ccr::htie;
        }
        if ((mask & DmaFlag::error) != 0u) {
            bits |= Ccr::teie;
        }
        typename C::Guard guard;
        regs().CCR = on ? (regs().CCR | bits) : (regs().CCR & ~bits);
    }

    static uint32_t armed() {
        const uint32_t c = regs().CCR;
        uint32_t mask = 0;
        if ((c & Ccr::tcie) != 0u) {
            mask |= DmaFlag::complete;
        }
        if ((c & Ccr::htie) != 0u) {
            mask |= DmaFlag::half;
        }
        if ((c & Ccr::teie) != 0u) {
            mask |= DmaFlag::error;
        }
        return mask;
    }

    /**
     * The channel's ISR BODY: read this channel's flags, clear exactly
     * those, hand them back. The app's handler for a shared vector calls
     * one of these per channel it owns - there is no "which channel
     * interrupted" register on this controller, only the flag word, so
     * asking each owner IS the dispatch.
     *
     * Only ARMED flags are reported and cleared: HT is set by hardware
     * whether or not HTIE is on, and a body that swallowed it would
     * consume a flag its owner is polling for.
     */
    [[gnu::always_inline]] static uint32_t isr() {
        const uint32_t pending = flags() & armed();
        if (pending != 0u) {
            clear(pending);
        }
        return pending;
    }

    // -- progress ----------------------------------------------------------

    /// Where the current block has got to. `done` is meaningful only
    /// against the length the caller programmed, which is why the engines
    /// keep it and this returns both numbers.
    static DmaProgress progress(uint16_t programmed) {
        const uint16_t remaining = count();
        return DmaProgress{remaining, static_cast<uint16_t>(remaining > programmed ? 0u : programmed - remaining)};
    }

    /// Stop the channel and put its flags and interrupt enables back.
    /// What a mid-block disable leaves in CNDTR is not to be trusted
    /// (10.4.5) - which is why nothing here reports it. Disabled and
    /// disarmed by ONE store: 10.4.5's "stop and abort a channel" names no
    /// flag (TCIF rises when the count reaches zero) - a reading, not
    /// measured; were one raised, no enable is left to interrupt on it, and
    /// the engine's stop() and the hosts have dropped their block first, so
    /// it would complete nothing. The store writes EN only as zero, so a
    /// stale read written back enables nothing.
    static void stop() {
        regs().CCR = regs().CCR & ~(Ccr::en | Ccr::tcie | Ccr::htie | Ccr::teie);
        tell(false);
        clear(DmaFlag::all);
    }

    /// The engines' stop(): the same with nothing loaded and the
    /// configuration put down with the rest. An engine writes its channel's
    /// whole word at every block, so nothing of it is worth reading back.
    [[gnu::always_inline]] static void halt() {
        regs().CCR = 0;
        tell(false);
        Place::clear(clear_word);
    }
};

// ---- the engines: what they share ------------------------------------------------

/**
 * EVERY ENGINE BELOW HAS TWO MOMENTS, and the line between them is this
 * controller's register file.
 *
 *   arm()    configures ONCE: the controller's clock (opened here and
 *            never per block), the channel taken from whatever state it is
 *            in, the peripheral's request routed to it by the chip, CPAR -
 *            the peripheral's register, constant for a binding - and the
 *            CCR WORD composed and KEPT IN THE ENGINE: direction,
 *            priority, the interrupt enables, the circular bit. The
 *            controller cannot keep it for us: every field of CCR but the
 *            enables is read-only while EN is set (10.6.3), and a block
 *            can only be restarted with EN down.
 *   start()  writes what changes: DmaChannel::restart()'s five stores -
 *            CCR (the kept word, EN clear), IFCR, CMAR, CNDTR, CCR | EN -
 *            and reads nothing back. The beat's width and the memory
 *            increment are the only bits OR-ed in per block, and both are
 *            constants of the verb called.
 *
 * THE BEAT IS THE CALLER'S TYPE. start() is overloaded on spans of
 * uint8_t, uint16_t and uint32_t and the width follows the element
 * (PSIZE = MSIZE, so the register and the memory move one item a beat);
 * an engine's `Elem` is the WIDEST beat its binding allows - the
 * peripheral register's width - and a wider span is a compile error at
 * the call. A buffer misaligned for its beat (10.4.3's note) is refused
 * at run time, false; a driver that can ask first does (the family's
 * dma_engine.hpp, dma_beat_aligned).
 */
namespace bdma_v1_detail {

/// arm()'s common part: the clock, the channel stopped, the request, CPAR.
template <typename C, uint8_t n, uint8_t ch>
void bind(volatile void* peripheral, uint8_t request) {
    BdmaV1<C, n>::bus_clock(true);
    BdmaV1Channel<C, n, ch>::halt();
    C::template dma_route<n, ch>(request);
    BdmaV1Channel<C, n, ch>::set_peripheral(peripheral);
}

/// An interrupt enable of CCR sits at the place of its flag in ISR's group
/// (10.6.1, 10.6.3), so one mask names the events an engine arms, the bits
/// it writes and the flags service() reports.
static_assert(DmaFlag::complete == BdmaV1Regs::Ccr::tcie && DmaFlag::half == BdmaV1Regs::Ccr::htie &&
              DmaFlag::error == BdmaV1Regs::Ccr::teie);
/// The events an engine's choice stands for: the error always, the end of a
/// block unless the owner proves it otherwise.
template <typename C>
constexpr uint8_t armed(typename C::DmaIrq irq) {
    return static_cast<uint8_t>(irq == C::dma_irq_error ? DmaFlag::error : (DmaFlag::complete | DmaFlag::error));
}

/// The ISR body every engine folds in: this channel's flags masked by
/// what the ENGINE armed (its own record, not a read of CCR), cleared,
/// handed back. `word` is the status register's, one load - of the engine's
/// own, or one its owner made for two engines whose flags share it - and,
/// when something is pending, one IFCR store follows.
template <typename C, uint8_t n, uint8_t ch>
[[gnu::always_inline]] inline uint8_t service(uint32_t word, uint8_t armed) {
    const uint32_t pending = BdmaV1Channel<C, n, ch>::flags_in(word) & armed;
    if (pending != 0u) {
        BdmaV1Channel<C, n, ch>::clear(pending);
    }
    return static_cast<uint8_t>(pending);
}

/// A run the counter can carry, from memory aligned for its beat and, where
/// the controller's addresses wrap in a page, inside one. One cell
/// (`increment` false) crosses nothing.
template <typename C, uint8_t n, bool increment, typename T>
[[gnu::always_inline]] inline bool run_ok(const volatile T* memory, size_t length) {
    return memory != nullptr && length != 0u && length <= 0xFFFFu && C::beat_aligned(memory, sizeof(T)) &&
           (!increment || in_page<C, n>(memory, static_cast<uint32_t>(length), sizeof(T)));
}

/// The CCR bits of one beat type and one increment, both constants.
template <typename T, bool increment, uint32_t increment_bit>
constexpr uint32_t beat_bits() {
    return dma_ccr_width(dma_width_of<T>()) | (increment ? increment_bit : 0u);
}

}  // namespace bdma_v1_detail

// ---- the byte-transport engines ------------------------------------------------

/**
 * DmaTxEngine<n, ch, Elem> - "drain a run of memory into a peripheral's
 * data register".
 *
 * The engine owns a channel and nothing else: the peripheral's data
 * address and its request number are handed in at arm() time by
 * whoever owns the peripheral, so this type knows nothing about USARTs
 * and would serve an SPI or a DAC unchanged.
 *
 * `Elem` IS THE WIDEST BEAT: a USART's byte engine is the default; an
 * SPI's data register takes a half-word as well as a byte, so its engine
 * is uint16_t and serves frames of either width, the beat chosen per
 * start() by the span's type.
 *
 * THERE IS NO VERB TO KICK A STALLED FIRST BEAT, and the absence is a
 * fact, not an omission. A controller that latched a trigger on the
 * RISE of a request level would leave a channel armed behind an ALREADY
 * STANDING request waiting for an edge that had been and gone. Here
 * 10.4.3's handshake is level-driven: the controller looks at the
 * request line, not at its edge, so enabling the channel with TXE
 * already set moves the first byte immediately. The suite of the version
 * judges it, because it is exactly the kind of claim that costs a dead
 * transmitter when it is wrong.
 *
 * THE CLAIM IS ITS OWN VERB. start() is a test-and-set of busy() and the
 * programming; an owner that starts blocks from TWO contexts (a
 * transport's thread and its completion handler) masks the claim alone
 * - claim() under its guard, then launch() unmasked, since a claimed
 * channel has no block in flight and so no completion that could run
 * under the programming - and unclaim() gives back a claim that found
 * nothing to send. Nor is there a block for abandon() between the two: it is
 * for what a launch() has started, and a handler that calls it on its
 * peripheral's word alone is kept out from the claim to the launch's return. mark_busy() is the set without the test, for an owner
 * whose own state already says no block of its is in flight.
 */
template <typename C, uint8_t n, uint8_t ch, typename Elem = uint8_t>
class BdmaV1TxEngine {
    using Channel = BdmaV1Channel<C, n, ch>;
    using Ccr = BdmaV1Regs::Ccr;

public:
    BdmaV1TxEngine() = delete;

    static constexpr bool present = true;
    static constexpr uint8_t controller = n;
    static constexpr uint8_t channel = ch;
    /// The widest beat the binding allows.
    static constexpr DmaWidth width = dma_width_of<Elem>();
    using element = Elem;

    /// The bits service() reports, published BY THE ENGINE so a driver
    /// that owns one never has to name DmaFlag - or include this file's
    /// channel types - to read the answer.
    static constexpr uint8_t flag_complete = DmaFlag::complete;
    static constexpr uint8_t flag_half = DmaFlag::half;
    static constexpr uint8_t flag_error = DmaFlag::error;

    /**
     * The channel's ISR BODY folded into the engine: read this channel's
     * own armed flags, clear exactly those, hand them back. Call it from
     * whichever vector the channel reports on - it answers for its own channel and returns 0
     * otherwise, so it is safe on a shared line.
     *
     * IT ACTS ON NOTHING. What a completion or an error MEANS is the
     * owner's to decide - complete(), abandon() are the verbs - because
     * only the owner can see its peripheral's state.
     */
    [[gnu::always_inline]] static uint8_t service() {
        return bdma_v1_detail::service<C, n, ch>(Channel::flags_word(), armed_);
    }

    /// Bind the channel to a peripheral: `data` is the register the runs
    /// are poured into, `request` the peripheral's own request number,
    /// `irq` which events interrupt (the family's dma_engine.hpp).
    /// Everything constant for the binding is written here and nowhere
    /// else; the channel comes out stopped, nothing in flight. `high` by default: a
    /// peripheral a transmit channel feeds waits for it and loses nothing
    /// (DmaPriority's rule).
    static void arm(volatile void* data, uint8_t request,
                    typename C::DmaPriority priority = C::dma_level_waits,
                    typename C::DmaIrq irq = C::dma_irq_end) {
        arm_events(data, request, priority, bdma_v1_detail::armed<C>(irq));
        C::Interrupts::enable(Channel::irq());
    }

    /// Start moving a run. The memory is the CALLER'S and must stay put
    /// until complete() reports the block. False when the engine is busy
    /// or the run is empty, longer than CNDTR counts, or misaligned for
    /// its beat.
    static bool start(std::span<const uint8_t> run) { return begin<uint8_t, true>(run.data(), run.size()); }
    static bool start(std::span<const uint16_t> run) { return begin<uint16_t, true>(run.data(), run.size()); }
    static bool start(std::span<const uint32_t> run) { return begin<uint32_t, true>(run.data(), run.size()); }

    /**
     * The same block from ONE CELL, sent `length` times: the memory
     * pointer does not increment. What a full-duplex bus needs for the
     * transmit side of a READ - the clock has to run, so something must
     * be shifted out, and the dummy is one cell of the caller's that
     * stays put for the whole block.
     */
    static bool start_fixed(const uint8_t* cell, uint16_t length) { return begin<uint8_t, false>(cell, length); }
    static bool start_fixed(const uint16_t* cell, uint16_t length) { return begin<uint16_t, false>(cell, length); }
    static bool start_fixed(const uint32_t* cell, uint16_t length) { return begin<uint32_t, false>(cell, length); }

    /// THE CLAIM ALONE: true and the engine is the caller's, or false and
    /// a block is in flight. Not masked here - the owner that has two
    /// starting contexts holds its guard around this call and nothing
    /// else.
    static bool claim() {
        if (busy_) {
            return false;
        }
        busy_ = true;
        return true;
    }
    /// Give back a claim that started nothing.
    static void unclaim() {
        busy_ = false;
        in_flight_ = 0;
    }
    /// claim()'s second half, the flag set with no test: for an owner that
    /// knows no block of its is in flight (an I2C host, whose tenures end
    /// their blocks). A launch() must follow. From the engine's owner, in
    /// the one context that starts its blocks; it waits for nothing and
    /// masks nothing.
    static void mark_busy() { busy_ = true; }
    /// Program and enable a block on an engine claimed or marked busy -
    /// start() less the claim. False, the flag kept, for a run start() would
    /// refuse.
    static bool launch(std::span<const uint8_t> run) { return go<uint8_t, true>(run.data(), run.size()); }
    static bool launch(std::span<const uint16_t> run) { return go<uint16_t, true>(run.data(), run.size()); }
    static bool launch(std::span<const uint32_t> run) { return go<uint32_t, true>(run.data(), run.size()); }

    /// The block ended - called from the channel's handler when its
    /// completion flag is up, or by an owner that holds another proof of
    /// it in a context no handler of this engine preempts. Returns the
    /// elements the block carried, so the owner can release exactly that
    /// much of its ring; 0 when no block runs or abandon() has already
    /// taken its end (abandon()).
    static uint16_t complete() {
        if (!busy_ || ending_) {
            return 0;
        }
        Channel::retire(ccr_);
        busy_ = false;
        const uint16_t moved = in_flight_;
        in_flight_ = 0;
        return moved;
    }

    static bool busy() { return busy_; }
    static uint16_t in_flight() { return busy_ ? in_flight_ : 0u; }
    static DmaProgress progress() { return Channel::progress(in_flight_); }

    /**
     * Throw away a block the silicon has stopped running and free the
     * channel. THE CALLER DECIDES, because only the peripheral's owner
     * can read the flags that make "dead" a fact rather than a timeout.
     * What is lost is the untransmitted tail, and it is counted rather
     * than papered over. The binding (request, CPAR, the kept word)
     * stands: the next start() needs nothing re-armed. COLD AND OUT OF
     * LINE: the error path, never flattened into the vector of a driver
     * that runs its body through a placement (util/placement.hpp) - nor,
     * under InRam, into SRAM.
     *
     * Exactly one of complete() and abandon() ends a block. The decision -
     * a block running and its end not taken, the end taken, the fault
     * counted - is made with interrupts masked, because abandon() runs in
     * the program (a host's recover()) beside a handler's complete() and
     * in handlers beside the program; the channel's stop, the work, runs
     * unmasked, the engine still busy so nothing claims it, and a
     * complete() meanwhile reports nothing. False, and nothing done, when
     * no block runs or complete() took its end first.
     */
    [[gnu::noinline, gnu::cold]] static bool abandon() {
        {
            typename C::Guard guard;
            if (!busy_ || ending_) {
                return false;
            }
            ending_ = true;
            faults_ = faults_ + 1u;
        }
        Channel::halt();
        in_flight_ = 0;
        ending_ = false;
        busy_ = false;
        return true;
    }

    static uint32_t faults() { return faults_; }
    static void clear_faults() { faults_ = 0; }

    /// Stop the channel and forget the block, counted as nothing: flags
    /// and enables put back, the binding (request, CPAR, the kept word)
    /// standing for the next start(). The owner's verb when it puts its
    /// peripheral away (10.4.5: the peripheral's requests stopped
    /// first). The block in flight is dropped before the channel stops,
    /// as abandon() takes its end: its end taken, then the engine marked
    /// busy, so a completion pended before the disarm reports nothing
    /// through complete() and no claim starts a block under the stop; both
    /// come down once the channel has stopped. In that order no mask is
    /// needed: a claim that comes between the two stores is one that came
    /// before them, and its block is stopped with the rest.
    static void stop() {
        ending_ = true;
        busy_ = true;
        Channel::halt();
        in_flight_ = 0;
        ending_ = false;
        busy_ = false;
    }

protected:
    /// arm() by the events themselves, a mask of DmaFlag's bits: the binding
    /// and no interrupt line, which is the caller's to enable.
    static void arm_events(volatile void* data, uint8_t request, typename C::DmaPriority priority, uint8_t events) {
        bdma_v1_detail::bind<C, n, ch>(data, request);
        ccr_ = bdma_v1_ccr<typename C::DmaPriority>({.direction = DmaDirection::memory_to_peripheral,
                               .memory_increment = false,
                               .priority = priority}) |
               events;
        armed_ = events;
        busy_ = false;
        in_flight_ = 0;
    }

    template <typename T, bool increment>
    static bool begin(const T* memory, size_t length) {
        static_assert(sizeof(T) <= sizeof(Elem),
                      "brio DmaTxEngine: a beat wider than the engine's element - the "
                      "binding's register does not take it (name the engine with the "
                      "wider element if the register does)");
        if (busy_ || !bdma_v1_detail::run_ok<C, n, increment>(memory, length)) {
            return false;
        }
        busy_ = true;
        program<T, increment>(memory, static_cast<uint16_t>(length));
        return true;
    }

    template <typename T, bool increment>
    static bool go(const T* memory, size_t length) {
        static_assert(sizeof(T) <= sizeof(Elem),
                      "brio DmaTxEngine: a beat wider than the engine's element");
        if (!bdma_v1_detail::run_ok<C, n, increment>(memory, length)) {
            return false;
        }
        program<T, increment>(memory, static_cast<uint16_t>(length));
        return true;
    }

    template <typename T, bool increment>
    [[gnu::always_inline]] static void program(const T* memory, uint16_t length) {
        in_flight_ = length;
        Channel::restart(ccr_ | bdma_v1_detail::beat_bits<T, increment, Ccr::minc>(), memory,
                         length);
    }

    static inline uint32_t ccr_ = 0;
    static inline uint8_t armed_ = 0;
    static inline uint16_t in_flight_ = 0;
    static inline volatile uint32_t faults_ = 0;   // abandon() runs in handlers too
    static inline volatile bool busy_ = false;
    /// abandon() has taken the running block's end: complete() reports
    /// nothing until the channel is stopped and the engine freed.
    static inline volatile bool ending_ = false;
};

/**
 * DmaRxEngine<n, ch, Elem> - "fill memory from a peripheral's data
 * register", in TWO SHAPES on one binding: which one runs is decided by
 * the arm() that made the binding and the start() that runs it.
 *
 * THE ONE-SHOT SHAPE fills a run and stops - a bounded block, the
 * receive half of a bus transaction (an SPI host's data phase, an I2C
 * read). A receive block completes only when the run FILLS, which on an
 * idle line may be never, so its owner may also ASK, with take(), what
 * has arrived since the last question. On this silicon asking is free:
 * CNDTR is a live counter the controller decrements and software may
 * read at any time (10.6.4), so take() is one register read and a
 * subtraction - nothing suspended, no write-back to judge.
 *
 * THE CIRCULAR SHAPE fills a RING for ever. arm() is handed the ring's
 * whole storage and binds it for good - CIRC set, CMAR the storage, the
 * count its length - and from start() on the controller writes the
 * storage lap after lap with no CPU in the path, reloading CNDTR and its
 * internal address at every wrap (10.4.5, 10.6.4). Nothing re-arms it,
 * so nothing is lost between runs: there are no runs. The producer index
 * of that ring is not a variable anybody stores - it is the channel's
 * own count - and this engine IS util/ring.hpp's RingCounter for it:
 *
 *   remaining()  CNDTR, one load: the elements still to be written in
 *                the current lap. 10.6.4 decrements it after each "read
 *                followed by write", so it never counts an element whose
 *                write has not landed;
 *   laps()       the laps completed since start(): the transfer-complete
 *                flag, raised at every wrap, turned into a count by
 *                complete() in the channel's handler - so it lags the
 *                counter by a handler's latency and leads it only by
 *                the lap a transport counts for both marks found at one
 *                entry (util/ring.hpp's ring_laps_of_marks()), which the
 *                view reads as an overrun.
 *
 * util/ring.hpp's HardwareRing<storage, DmaRxEngine<n, ch, Elem>> is the
 * consumer half. What the consumer did not keep up with - a lap written
 * over it - is that view's accounting (its overruns()), because only the
 * consumer knows where its tail is; this engine counts laps and faults.
 * The half-transfer flag is armed beside the wrap's: the transport's
 * receive edge on a stream with no silence, and the second mark that tells
 * a handler held past half a lap from one served in time - a flag latches
 * any number of wraps, and the transport counts the marks of one entry
 * with util/ring.hpp's ring_laps_of_marks().
 *
 * STOPPING A CIRCULAR CHANNEL HAS AN ORDER, and it is the owner's:
 * 10.4.5 asks for the peripheral's requests to be stopped FIRST and the
 * channel disabled after, a channel that never ends having no idle moment
 * of its own (the USART task's release(), st/usart_v4.hpp, disables the
 * USART first).
 *
 * The two moments and the beat are DmaTxEngine's: arm() once, a start the
 * five stores of DmaChannel::restart(), the width from the element type
 * and `Elem` the widest the binding allows.
 */
template <typename C, uint8_t n, uint8_t ch, typename Elem = uint8_t>
class BdmaV1RxEngine {
    using Channel = BdmaV1Channel<C, n, ch>;
    using Ccr = BdmaV1Regs::Ccr;

public:
    BdmaV1RxEngine() = delete;

    static constexpr bool present = true;
    static constexpr uint8_t controller = n;
    static constexpr uint8_t channel = ch;
    /// The widest beat the binding allows.
    static constexpr DmaWidth width = dma_width_of<Elem>();
    using element = Elem;

    /// The bits service() reports, published BY THE ENGINE so a driver
    /// that owns one never has to name DmaFlag - or include this file's
    /// channel types - to read the answer.
    static constexpr uint8_t flag_complete = DmaFlag::complete;
    static constexpr uint8_t flag_half = DmaFlag::half;
    static constexpr uint8_t flag_error = DmaFlag::error;

    /// The channel's ISR BODY folded into the engine (DmaTxEngine's).
    [[gnu::always_inline]] static uint8_t service() {
        return bdma_v1_detail::service<C, n, ch>(Channel::flags_word(), armed_);
    }

    /// Bind the channel to a peripheral, ONE-SHOT (DmaTxEngine::arm()'s
    /// contract). It leaves the ring a circular arm() bound where it was,
    /// so start() with no run still runs that ring. `very_high` by
    /// default: a peripheral a receive channel empties overruns when the
    /// channel is starved (DmaPriority's rule).
    static void arm(volatile void* data, uint8_t request,
                    typename C::DmaPriority priority = C::dma_level_loses,
                    typename C::DmaIrq irq = C::dma_irq_end) {
        arm_events(data, request, priority, bdma_v1_detail::armed<C>(irq));
        C::Interrupts::enable(Channel::irq());
    }

    /**
     * Bind the channel to a peripheral AND to a ring's whole storage, for
     * good: the CIRCULAR shape. `storage` is the caller's array - the
     * consumer view's own storage, named in its type - and its element
     * is the beat; its length, the count every lap reloads, is a compile-
     * time fact and so is checked here (CNDTR holds 65535 at most).
     *
     * The word kept for the ring carries CIRC, MINC, the beat on both
     * sides, the priority, TCIE (the lap), HTIE (the half lap) and TEIE
     * (the error). THE TWO MARKS ARE THE RING'S RECEIVE EDGE on a stream
     * with no silence in it: 10.4.6 raises HTIF at half the count and
     * TCIF at the reload, so a consumer the marks wake is never more than
     * half a lap behind the channel - the transport's line edge (an idle
     * line, a time-out) needs a pause the stream may never make. The
     * storage and its length are kept beside the word, and the channel
     * comes out stopped: start() runs the ring and reports the half mark
     * through service(); a start(run) is a one-shot run on the same
     * binding that replaces the ring until the next start(), with the
     * one-shot's own flags. `very_high` by default, the one-shot shape's
     * level. A storage that is not aligned for its beat, or that crosses a
     * page of a controller whose addresses wrap (BdmaV1Book), is no ring:
     * start() then answers false.
     */
    template <typename T, size_t N>
    static void arm(volatile void* data, uint8_t request, T (&storage)[N],
                    typename C::DmaPriority priority = C::dma_level_loses) {
        static_assert(sizeof(T) <= sizeof(Elem),
                      "brio DmaRxEngine: a ring wider than the engine's element - the "
                      "binding's register does not give it");
        static_assert(!std::is_const_v<T> && !std::is_volatile_v<T>,
                      "brio DmaRxEngine: the ring is plain storage the channel writes");
        static_assert(N >= 2u && N <= 0xFFFFu,
                      "brio DmaRxEngine: a ring of 2..65535 elements - CNDTR is the "
                      "count every lap reloads, and it is sixteen bits (10.6.4)");
        arm(data, request, priority, C::dma_irq_end);
        (void)bind_ring(&storage[0], static_cast<uint16_t>(N));
    }

    /// True while the channel is not running a block at all - it was
    /// stopped by an error, or never started. A FILLED one-shot block
    /// leaves EN set with nothing left to count (10.6.4), and full() is
    /// that state; a ring never fills and never stops on its own, so for
    /// it idle() means a transfer error (10.4.7) or no start() yet.
    static bool idle() { return !Channel::enabled(); }

    /// Point the channel at a run of free memory and start filling it,
    /// ONE-SHOT. False for an empty run, one longer than CNDTR counts, or
    /// one misaligned for its beat.
    static bool start(std::span<uint8_t> run) { return begin<uint8_t, true>(run.data(), run.size()); }
    static bool start(std::span<uint16_t> run) { return begin<uint16_t, true>(run.data(), run.size()); }
    static bool start(std::span<uint32_t> run) { return begin<uint32_t, true>(run.data(), run.size()); }

    /**
     * (Re)start the RING at its storage's first element with the lap
     * count at zero - DmaChannel::restart()'s five stores. Once, after
     * the circular arm(); again only after the channel has stopped (a
     * transfer error, or stop()), and then the consumer's view is cleared
     * with it, its positions being counted from this element and this lap.
     * False on a binding that has no ring.
     */
    static bool start() {
        if (ring_ == nullptr) {
            return false;
        }
        laps_ = 0;
        armed_ = static_cast<uint8_t>(DmaFlag::complete | DmaFlag::half | DmaFlag::error);
        Channel::restart(ring_ccr_, ring_, ring_length_);
        return true;
    }

    /**
     * `length` elements into ONE CELL, thrown away: the memory pointer
     * does not increment. What a full-duplex bus needs for the receive
     * side of a WRITE - every frame clocked out brings one back, and a
     * receiver left unread would overrun. The cell is the caller's and
     * ends up holding the last frame; nothing else of the block survives.
     */
    static bool start_discard(uint8_t* cell, uint16_t length) { return begin<uint8_t, false>(cell, length); }
    static bool start_discard(uint16_t* cell, uint16_t length) { return begin<uint16_t, false>(cell, length); }
    static bool start_discard(uint32_t* cell, uint16_t length) { return begin<uint32_t, false>(cell, length); }

    /**
     * How many elements have arrived since the last take() - the
     * one-shot run's question. One CNDTR read; nothing is suspended and
     * nothing can be refused, so the return is a plain number and not an
     * optional. Asked in one context, the one that starts the runs, or with
     * the handler that does either masked: what was counted is read and then
     * stored, and an end served in between would be counted twice.
     */
    static uint16_t take() {
        if (capacity_ == 0u) {
            return 0;
        }
        const uint16_t remaining = Channel::count();
        const uint16_t filled = remaining > capacity_
                                    ? capacity_
                                    : static_cast<uint16_t>(capacity_ - remaining);
        if (filled <= taken_) {
            return 0;
        }
        const uint16_t fresh = static_cast<uint16_t>(filled - taken_);
        taken_ = filled;
        return fresh;
    }

    /// True once the one-shot run is full: the owner must hand over a new
    /// one or the peripheral piles its own losses up.
    static bool full() { return capacity_ != 0u && taken_ >= capacity_; }
    static uint16_t capacity() { return capacity_; }
    static uint16_t taken() { return taken_; }

    // -- the ring's counter (util/ring.hpp's RingCounter) ---------------------

    /// The elements still to be written in the current lap: CNDTR, ONE
    /// load, never refused (10.6.4: live while the channel runs).
    static uint32_t remaining() { return Channel::count(); }

    /// The laps completed since start(): complete()'s count. A volatile
    /// word, so a consumer polling it sees the handler's store.
    static uint32_t laps() { return laps_; }

    /// The completion flag's verb - called from the channel's handler when
    /// service() reports it. On the ring it is a LAP, counted here; the
    /// controller has already reloaded itself, and nothing is re-armed.
    /// Returns the elements a lap carries.
    static uint16_t complete() {
        laps_ = laps_ + 1u;
        return ring_length_;
    }

    /// The ring's verb in the channel's handler, in place of complete(): the
    /// marks service() handed back for one entry (`f`) counted as laps - the
    /// full mark alone one, the half mark alone none, both two, one more than
    /// they prove, so a lap a held handler missed reads to the view as an
    /// overrun (util/ring.hpp's ring_laps_of_marks()). Always inline: a
    /// handler calls it.
    [[gnu::always_inline]] static void count_marks(uint8_t f) {
        laps_ = laps_ + ring_laps_of_marks((f & flag_half) != 0u, (f & flag_complete) != 0u);
    }

    /// Give up the block or ring in flight - counted - and leave the
    /// channel stopped with its binding standing. Masked whole, seven stores:
    /// the end of a run served in between would let its handler start the
    /// next one under this; one that waited finds its flag cleared. Cold and
    /// out of line, DmaTxEngine::abandon()'s reason.
    [[gnu::noinline, gnu::cold]] static bool abandon() {
        typename C::Guard guard;
        faults_ = faults_ + 1u;
        Channel::halt();
        capacity_ = 0;
        taken_ = 0;
        return true;
    }

    static uint32_t faults() { return faults_; }
    static void clear_faults() { faults_ = 0; }

    /// Stop the channel - the one-shot run or the ring - and forget it,
    /// counted as nothing; the binding stands, a ring included, for the
    /// next start(). The owner's verb when it puts its peripheral away,
    /// after the peripheral's requests are stopped (10.4.5's order for a
    /// circular channel); called where no completion of this engine can
    /// run under it.
    static void stop() {
        Channel::halt();
        capacity_ = 0;
        taken_ = 0;
    }

protected:
    /// arm() by the events themselves (DmaTxEngine's).
    static void arm_events(volatile void* data, uint8_t request, typename C::DmaPriority priority, uint8_t events) {
        bdma_v1_detail::bind<C, n, ch>(data, request);
        ccr_ = bdma_v1_ccr<typename C::DmaPriority>({.direction = DmaDirection::peripheral_to_memory,
                               .memory_increment = false,
                               .priority = priority}) |
               events;
        armed_ = events;
        oneshot_armed_ = events;
        capacity_ = 0;
        taken_ = 0;
    }

    /// The ring's half of a binding arm_events() made. False, and no ring
    /// bound, for a storage the channel cannot run.
    template <typename T>
    static bool bind_ring(T* storage, uint16_t length) {
        const bool good = bdma_v1_detail::run_ok<C, n, true>(storage, length);
        ring_ccr_ = ccr_ | Ccr::circ | Ccr::htie |
                    bdma_v1_detail::beat_bits<T, true, Ccr::minc>();
        ring_ = good ? storage : nullptr;
        ring_length_ = length;
        laps_ = 0;
        return good;
    }

    template <typename T, bool increment>
    static bool begin(T* memory, size_t length) {
        static_assert(sizeof(T) <= sizeof(Elem),
                      "brio DmaRxEngine: a beat wider than the engine's element - the "
                      "binding's register does not give it (name the engine with the "
                      "wider element if the register does)");
        if (!bdma_v1_detail::run_ok<C, n, increment>(memory, length)) {
            return false;
        }
        capacity_ = static_cast<uint16_t>(length);
        taken_ = 0;
        armed_ = oneshot_armed_;
        Channel::restart(ccr_ | bdma_v1_detail::beat_bits<T, increment, Ccr::minc>(), memory,
                         static_cast<uint16_t>(length));
        return true;
    }

    static inline uint32_t ccr_ = 0;
    static inline uint8_t armed_ = 0;
    static inline uint8_t oneshot_armed_ = 0;   // the one-shot runs' flags, arm()'s DmaIrq
    static inline uint16_t capacity_ = 0;
    static inline uint16_t taken_ = 0;
    static inline volatile uint32_t faults_ = 0;   // abandon() runs in handlers too
    // The ring's binding: the word with CIRC, the storage, its length.
    static inline uint32_t ring_ccr_ = 0;
    static inline volatile void* ring_ = nullptr;
    static inline uint16_t ring_length_ = 0;
    // Written by complete() in the handler and read from the consumer's
    // context, which may poll it - the ticker's lesson, a volatile load.
    static inline volatile uint32_t laps_ = 0;
};

// ---- memory to memory ----------------------------------------------------------

/**
 * DmaCopyEngine<n, ch> - "copy a run of memory, or fill one from a cell",
 * the controller's own MEMORY-TO-MEMORY MODE (10.4.5): with CCR.MEM2MEM
 * set an enabled channel runs its block with no request at all, re-
 * arbitrated after every single transfer (10.4.4), and stops when CNDTR
 * reaches zero. The channel is routed to request 0, none, so no peripheral
 * reaches it.
 *
 *   copy(dst, src, count)   count elements, both pointers incrementing;
 *   fill(dst, cell, count)  count elements, the source pointer held on one
 *                           cell of the caller's memory.
 *
 * The element type T of the two pointers is the beat (uint8_t, uint16_t
 * or uint32_t) and the count is in elements - the surface every family's
 * copy engine shares.
 *
 * DIR = 0 in this mode, so 10.6.3's "peripheral" side is the SOURCE
 * (CPAR, PINC) and the "memory" side the destination (CMAR, MINC); both
 * ends move per block, so a start here is DmaChannel::restart()'s six
 * stores. Every beat width is legal for memory, so the element is the
 * pointer's type and there is no `Elem`. A single transfer is a read and
 * a write over the one AHB master (10.4.3), so one item takes at least
 * two bus cycles: a word copy is bounded by the core's own memcpy floor,
 * a fill cannot reach the core's store-only memset floor - the reason to
 * use this engine is the CPU it gives back.
 *
 * Completion: TC's interrupt (complete() from the handler), or, armed
 * with DmaIrq::error_only, poll().
 */
template <uint8_t n, uint8_t ch>
struct DmaCopyOwner {};   // the tag a copy owns its channel by (util/dma_owner.hpp)

template <typename C, uint8_t n, uint8_t ch>
class BdmaV1CopyEngine {
    using Channel = BdmaV1Channel<C, n, ch>;
    using Ccr = BdmaV1Regs::Ccr;

    // No request paces a copy, so the engine is its channel's owner: the
    // tag DmaCopyOwner<n, ch> claims it for the whole image
    // (util/dma_owner.hpp), and a transport or a claimed channel on the same
    // number does not compile. A bare DmaTxEngine there claims nothing, so
    // only the program's own claim beside it would be refused.
    static_assert(dma_claim<DmaSlotId<n, ch>, DmaCopyOwner<n, ch>>);

public:
    BdmaV1CopyEngine() = delete;

    static constexpr bool present = true;
    static constexpr uint8_t controller = n;
    static constexpr uint8_t channel = ch;

    static constexpr uint8_t flag_complete = DmaFlag::complete;
    static constexpr uint8_t flag_half = DmaFlag::half;
    static constexpr uint8_t flag_error = DmaFlag::error;

    /// The channel's ISR BODY folded into the engine (DmaTxEngine's).
    [[gnu::always_inline]] static uint8_t service() {
        return bdma_v1_detail::service<C, n, ch>(Channel::flags_word(), armed_);
    }

    /// Bind the channel, MEM2MEM. `low` by default: no request paces a
    /// copy, it asks for the bus on every single transfer of its block,
    /// and a channel it outranked would wait for the whole block - the
    /// arbiter's alternation (10.4.4) serves one other requester between
    /// two of its transfers, not a ring ranked below a second copy
    /// (DmaPriority's rule).
    static void arm(typename C::DmaPriority priority = C::dma_level_copy,
                    typename C::DmaIrq irq = C::dma_irq_end) {
        arm_events(priority, bdma_v1_detail::armed<C>(irq));
        C::Interrupts::enable(Channel::irq());
    }

    /// Copy `count` elements from `src` to `dst`; the element type T is
    /// the beat (uint8_t, uint16_t or uint32_t). Both runs are the
    /// caller's and must stay put until the block completes. False when
    /// busy, for a count of zero or beyond what CNDTR counts (65535), or
    /// for a pointer misaligned for its beat.
    template <typename T>
    static bool copy(T* dst, const T* src, uint32_t count) {
        return begin<T, true>(dst, src, count);
    }

    /// Fill `count` elements of `dst` with the value in `*cell`. The cell
    /// is MEMORY the caller owns - the channel reads an address, once a
    /// beat, so it must stay put and hold the value until completion.
    template <typename T>
    static bool fill(T* dst, const T* cell, uint32_t count) {
        return begin<T, false>(dst, cell, count);
    }

    static bool busy() { return busy_; }

    /// The block ended - from the handler on the completion flag. Returns
    /// the items it carried.
    static uint16_t complete() {
        if (!busy_) {
            return 0;
        }
        Channel::retire(ccr_);
        busy_ = false;
        return items_;
    }

    /// The completion ASKED rather than interrupted: true once the
    /// engine is free (its block's TC seen and cleared here, or nothing
    /// was running).
    static bool poll() {
        if (busy_ && Channel::flag(DmaFlag::complete)) {
            Channel::clear(DmaFlag::complete);
            Channel::retire(ccr_);
            busy_ = false;
        }
        return !busy_;
    }

    static DmaProgress progress() { return Channel::progress(items_); }

    /// A transfer error (10.4.7: the channel already disabled by the
    /// hardware) or a block given up: counted, the engine freed. Masked from
    /// the test to the free engine, so that a completion in between neither
    /// ends the block a second time nor starts a copy this would stop.
    static bool abandon() {
        typename C::Guard guard;
        if (!busy_) {
            return false;
        }
        faults_ = faults_ + 1u;
        Channel::halt();
        busy_ = false;
        return true;
    }

    static uint32_t faults() { return faults_; }
    static void clear_faults() { faults_ = 0; }

    /// Stop a copy in flight and free the engine, counted as nothing; what
    /// the block had moved is in place, the rest is not. Called where no
    /// completion of this engine can run under it.
    static void stop() {
        Channel::halt();
        busy_ = false;
    }

protected:
    /// arm() by the events themselves (DmaTxEngine's).
    static void arm_events(typename C::DmaPriority priority, uint8_t events) {
        bdma_v1_detail::bind<C, n, ch>(nullptr, dma_request_none);
        ccr_ = bdma_v1_ccr<typename C::DmaPriority>({.direction = DmaDirection::peripheral_to_memory,
                               .memory_to_memory = true,
                               .memory_increment = false,
                               .priority = priority}) |
               events;
        armed_ = events;
        busy_ = false;
        items_ = 0;
    }

    template <typename T, bool increment>
    static bool begin(T* dst, const T* src, uint32_t count) {
        static_assert(std::is_same_v<T, uint8_t> || std::is_same_v<T, uint16_t> ||
                          std::is_same_v<T, uint32_t>,
                      "brio DmaCopyEngine: the element is the beat - uint8_t, uint16_t or "
                      "uint32_t (CCR.PSIZE/MSIZE have no other code)");
        if (busy_ || dst == nullptr || !bdma_v1_detail::run_ok<C, n, increment>(src, count) ||
            !C::beat_aligned(dst, sizeof(T)) || !bdma_v1_detail::in_page<C, n>(dst, count, sizeof(T))) {
            return false;
        }
        busy_ = true;
        items_ = static_cast<uint16_t>(count);
        Channel::restart(ccr_ | bdma_v1_detail::beat_bits<T, increment, Ccr::pinc>() |
                             Ccr::minc,
                         src, dst, static_cast<uint16_t>(count));
        return true;
    }

    static inline uint32_t ccr_ = 0;
    static inline uint8_t armed_ = 0;
    static inline uint16_t items_ = 0;
    static inline volatile uint32_t faults_ = 0;   // abandon() runs in handlers too
    static inline volatile bool busy_ = false;
};

// ---- the block-stream engines --------------------------------------------------

/**
 * DmaLoopEngine<n, ch, Elem> - "play one table into a peripheral, for
 * ever". util/block_stream.hpp's BlockPlayer on this silicon.
 *
 * THIS IS WHERE THE HARDWARE CIRCULAR MODE BELONGS. CCR.CIRC makes the
 * controller reload CNDTR and both current address registers at the end of
 * every block (10.4.5), so the table repeats with NO CPU in the path at
 * all - no re-arm from a completion interrupt, and no window at a lap
 * boundary in which the peripheral goes unserved. The interrupt at the
 * wrap only COUNTS the lap, and a program that never enables it still
 * plays the table for ever.
 *
 * So an interrupt that is late (or masked) never delays the stream. It
 * delays the COUNT, and held for more than a lap it leaves the count short
 * for good: the flag is one bit, and two wraps before it is served are one
 * lap of laps(). `faults()` counts transfer errors and the
 * abandons that follow them, and on this controller a transfer error also
 * disables the channel in hardware (10.4.7) - so a fault really is the end
 * of the stream, which running() then reports honestly.
 *
 * THE FIRST BEAT NEEDS NO KICK: 10.4.3's request is a level, so a table
 * armed while the peripheral is already asking is served at once.
 */
template <typename C, uint8_t n, uint8_t ch, typename Elem = uint8_t>
class BdmaV1LoopEngine {
    using Channel = BdmaV1Channel<C, n, ch>;
    using Ccr = BdmaV1Regs::Ccr;

public:
    BdmaV1LoopEngine() = delete;

    static constexpr bool present = true;
    static constexpr uint8_t controller = n;
    static constexpr uint8_t channel = ch;
    static constexpr DmaWidth width = dma_width_of<Elem>();
    using element = Elem;

    /// The bits service() reports, published BY THE ENGINE so a driver
    /// that owns one never has to name DmaFlag - or include this file's
    /// channel types - to read the answer.
    static constexpr uint8_t flag_complete = DmaFlag::complete;
    static constexpr uint8_t flag_half = DmaFlag::half;
    static constexpr uint8_t flag_error = DmaFlag::error;

    /**
     * The channel's ISR BODY folded into the engine: read this channel's
     * own armed flags, clear exactly those, hand them back. Call it from
     * whichever vector the channel reports on - it answers for its own channel and returns 0
     * otherwise, so it is safe on a shared line.
     *
     * IT ACTS ON NOTHING. What a completion or an error MEANS is the
     * owner's to decide - complete(), abandon(), fail() are the verbs -
     * because only the owner can see its peripheral's state.
     */
    [[gnu::always_inline]] static uint8_t service() {
        return bdma_v1_detail::service<C, n, ch>(Channel::flags_word(), DmaFlag::complete | DmaFlag::error);
    }

    /// Bind the channel: `data` is the register the table is played
    /// into, `request` the peripheral's own request number. The CCR
    /// word - circular, memory to peripheral, the element's width, the
    /// two interrupt enables - is composed here once (the engines' two
    /// moments, the section "the engines: what they share"). `high` by
    /// default, the rule's level for a paced
    /// output (DmaPriority's): a late item leaves a timer's compare
    /// register at its last value a period. A DAC IS THE
    /// EXCEPTION: a trigger that finds its request not yet acknowledged
    /// converts the old data, raises an underrun, and the stream must be
    /// restarted (RM0444 16.4.8) - a program that plays one beside copies on
    /// higher channels ranks it at the call.
    static void arm(volatile void* data, uint8_t request,
                    typename C::DmaPriority priority = C::dma_level_waits) {
        bdma_v1_detail::bind<C, n, ch>(data, request);
        ccr_ = bdma_v1_ccr<typename C::DmaPriority>({.direction = DmaDirection::memory_to_peripheral,
                               .circular = true,
                               .memory_increment = true,
                               .peripheral_width = width,
                               .memory_width = width,
                               .priority = priority}) |
               DmaFlag::complete | DmaFlag::error;
        C::Interrupts::enable(Channel::irq());
    }

    /**
     * Begin playing `table`, and keep playing it until stop().
     *
     * The table is the CALLER'S and must outlive the stream; nothing is
     * copied. THE POINTER IS `const volatile` ON PURPOSE - the controller
     * reads this memory and the compiler cannot see it happen - and a
     * table may be changed while it plays, by stores that have to be made
     * through such a pointer too. A plain array converts for free, and what
     * the program stored into it before the call is in memory when the
     * channel starts (DmaChannel::restart()'s fence).
     */
    static bool start(const volatile Elem* table, uint16_t length) {
        if (table == nullptr || length == 0u || !bdma_v1_detail::in_page<C, n>(table, length, sizeof(Elem))) {
            return false;
        }
        table_ = table;
        length_ = length;
        laps_ = 0;
        return launch();
    }

    /**
     * The table wrapped - called from the channel's handler on the
     * completion flag. Counts the lap. IT DOES NOT RE-ARM ANYTHING: the
     * controller already reloaded itself, and that is the whole point of
     * this engine.
     *
     * Returns the elements the finished lap carried, so an owner that
     * wants to know the stream is alive has a number rather than a
     * promise.
     */
    static uint16_t complete() {
        if (!running_) {
            return 0;
        }
        laps_ = laps_ + 1u;
        return length_;
    }

    /// A transfer error - called from the handler on the error flag. The
    /// silicon has already disabled the channel (10.4.7); this records it
    /// and tells the truth about running().
    static void fail() {
        faults_ = faults_ + 1u;
        running_ = false;
        Channel::retire(ccr_);
    }

    static uint32_t laps() { return laps_; }
    static uint32_t faults() { return faults_; }
    static void clear_faults() { faults_ = 0; }
    static bool running() { return running_ && Channel::enabled(); }
    static uint16_t length() { return length_; }

    /// How far into the CURRENT lap the controller has got - one register
    /// read, never refused.
    static DmaProgress progress() { return Channel::progress(length_); }

    /// Throw away a lap the silicon has stopped running and start a fresh
    /// one from the table's beginning, so the stream restarts IN PHASE and
    /// the loss shows as a gap rather than a permanent offset. Masked with
    /// the restart: an error's fail() in between would leave the channel
    /// playing and running() false.
    static bool abandon() {
        typename C::Guard guard;
        if (table_ == nullptr) {
            return false;
        }
        faults_ = faults_ + 1u;
        return launch();
    }

    /// Stop at the end of nothing - immediately. What the current lap had
    /// already moved is in the peripheral; the rest is not sent.
    static void stop() {
        Channel::halt();
        running_ = false;
    }

protected:
    /// The table from its start: DmaChannel::restart()'s five stores, the
    /// restart disabling whatever the channel was doing first (an
    /// abandon()'s case) - CIRC's own reload does the rest for ever.
    static bool launch() {
        if (table_ == nullptr || length_ == 0u) {
            return false;
        }
        // The flag before the channel runs: a lap that ends before the
        // next instruction - a table of one element, its request standing -
        // finds the stream running and is counted (complete()).
        running_ = true;
        Channel::restart(ccr_, table_, length_);
        return true;
    }

    static inline uint32_t ccr_ = 0;
    static inline const volatile Elem* table_ = nullptr;
    static inline uint16_t length_ = 0;
    // laps_ is written in the handler and READ FROM THREAD CONTEXT,
    // typically in a polling loop - the ticker's lesson (gcc -Os deleted a
    // bare polling loop once), so the load must be a volatile one.
    // faults_ is thread-written wherever abandon() is the owner's verb,
    // and handler-written on fail(); it is volatile for the same reason.
    static inline volatile uint32_t laps_ = 0;
    static inline volatile uint32_t faults_ = 0;
    static inline volatile bool running_ = false;
};

/**
 * DmaPingPongEngine<n, ch, Elem> - "fill one caller-owned buffer while
 * the caller drains the other". util/block_stream.hpp's BlockSource on
 * this silicon.
 *
 * THE ACCOUNTING IS THE API, and it is the contract's, unchanged:
 *
 *   laps()      buffers filled and handed over, since start()
 *   overruns()  times the engine had NO free buffer to start the next
 *               block in, i.e. the caller still held both
 *   stalled()   whether it is in that state right now
 *
 * ON AN OVERRUN THE ENGINE SKIPS THE LAP - it starts no block at all -
 * rather than write into the buffer the caller is reading. That trades
 * SAMPLES for INTEGRITY: everything handed over is a complete, untorn
 * block. release() restarts it. What is NOT counted, said plainly, is HOW
 * MANY samples the stall cost: a stopped channel moves nothing, and the
 * arrivals that went unserved are the PERIPHERAL's to report (a USART's
 * ORE, a converter's overrun), never this engine's to invent.
 *
 * WHY THIS ENGINE IS NOT CIRCULAR, which is this file's one real
 * position about the contract. Circular mode with the half-transfer flag
 * looks like a free ping-pong: one buffer, two halves, HT and TC as the
 * two edges, no re-arm at all. It cannot honour the paragraph above. A
 * circular channel never stops, so when the caller still holds the half
 * the controller is about to write, the only moment software could
 * intervene is the interrupt AFTER the edge - and by then the controller
 * has already begun writing that half. The tear happens while the
 * software is deciding not to allow it, and it is invisible: nothing in
 * the block says which of its elements are this lap's and which are the
 * next one's. So this class uses a NON-circular
 * channel: it stops itself at the end of every block, so the swap into the
 * other buffer happens with the channel idle and the guarantee is
 * structural rather than a hope about interrupt latency.
 *
 * WHAT THE NON-CIRCULAR CHOICE COSTS is the re-arm window - between the
 * completion and the handler's next start(), the peripheral is unserved.
 * On this controller that is much softer than it sounds: 10.4.3's request
 * is a LEVEL the peripheral holds until it is acknowledged, so a request
 * raised in the window is served late rather than lost. What can still be
 * lost is a SECOND arrival inside one window, and that loss is the
 * peripheral's own overrun flag to report - which is exactly where the
 * contract says it belongs.
 *
 * BUFFER OWNERSHIP is strictly alternating: three counters (which buffer
 * the engine fills next, which the caller drains next, how many are
 * pending) make "the buffer the engine needs is the one the caller holds"
 * a fact of the arithmetic rather than a comparison of pointers.
 */
template <typename C, uint8_t n, uint8_t ch, typename Elem = uint8_t>
class BdmaV1PingPongEngine {
    using Channel = BdmaV1Channel<C, n, ch>;
    using Ccr = BdmaV1Regs::Ccr;

public:
    BdmaV1PingPongEngine() = delete;

    static constexpr bool present = true;
    static constexpr uint8_t controller = n;
    static constexpr uint8_t channel = ch;
    static constexpr DmaWidth width = dma_width_of<Elem>();
    using element = Elem;

    /// The bits service() reports, published BY THE ENGINE so a driver
    /// that owns one never has to name DmaFlag - or include this file's
    /// channel types - to read the answer.
    static constexpr uint8_t flag_complete = DmaFlag::complete;
    static constexpr uint8_t flag_half = DmaFlag::half;
    static constexpr uint8_t flag_error = DmaFlag::error;

    /**
     * The channel's ISR BODY folded into the engine: read this channel's
     * own armed flags, clear exactly those, hand them back. Call it from
     * whichever vector the channel reports on - it answers for its own channel and returns 0
     * otherwise, so it is safe on a shared line.
     *
     * IT ACTS ON NOTHING. What a completion or an error MEANS is the
     * owner's to decide - complete(), abandon(), fail() are the verbs -
     * because only the owner can see its peripheral's state.
     */
    [[gnu::always_inline]] static uint8_t service() {
        return bdma_v1_detail::service<C, n, ch>(Channel::flags_word(), DmaFlag::complete | DmaFlag::error);
    }

    /// Bind the channel: `data` is the peripheral's data register,
    /// `request` its own request number. The CCR word - NOT circular,
    /// peripheral to memory, the element's width, the two interrupt
    /// enables - is composed here once, so the swap in the handler is the
    /// five stores of DmaChannel::restart(). `very_high` by default: a
    /// source's peripheral overruns when its channel is starved - the
    /// ADC's OVR, a capture's CCxOF (DmaPriority's rule).
    static void arm(volatile void* data, uint8_t request,
                    typename C::DmaPriority priority = C::dma_level_loses) {
        bdma_v1_detail::bind<C, n, ch>(data, request);
        ccr_ = bdma_v1_ccr<typename C::DmaPriority>({.direction = DmaDirection::peripheral_to_memory,
                               .circular = false,
                               .memory_increment = true,
                               .peripheral_width = width,
                               .memory_width = width,
                               .priority = priority}) |
               DmaFlag::complete | DmaFlag::error;
        C::Interrupts::enable(Channel::irq());
    }

    /**
     * Begin streaming into `first`, with `second` as the buffer the next
     * block will use. Both are the CALLER'S, both must hold `length`
     * elements, and both must outlive the stream.
     *
     * `volatile` because the controller WRITES these buffers and the
     * compiler sees nothing: a caller reading a drained buffer through a
     * plain pointer would be reading what gcc thinks is there. ready()
     * hands back a volatile pointer for the same reason.
     */
    static bool start(volatile Elem* first, volatile Elem* second, uint16_t length) {
        if (first == nullptr || second == nullptr || first == second || length == 0u ||
            !bdma_v1_detail::in_page<C, n>(first, length, sizeof(Elem)) ||
            !bdma_v1_detail::in_page<C, n>(second, length, sizeof(Elem))) {
            return false;
        }
        buffer_[0] = first;
        buffer_[1] = second;
        length_ = length;
        fill_ = 0;
        drain_ = 0;
        pending_ = 0;
        laps_ = 0;
        overruns_ = 0;
        stalled_ = false;
        return launch();
    }

    /**
     * The block filled - called from the channel's handler on the
     * completion flag. Hands the buffer to the caller and starts the next
     * block in the other one, or counts an overrun and stalls.
     *
     * Returns the elements the finished block carried, or zero when
     * nothing was running.
     */
    static uint16_t complete() {
        if (!running_) {
            return 0;
        }
        laps_ = laps_ + 1u;
        pending_ = static_cast<uint8_t>(pending_ + 1u);
        fill_ = static_cast<uint8_t>(fill_ ^ 1u);
        if (pending_ >= 2u) {
            // The buffer the engine needs next is the one the caller has
            // not released. Skip the lap rather than write into it.
            overruns_ = overruns_ + 1u;
            stalled_ = true;
            running_ = false;
            Channel::retire(ccr_);
            return length_;
        }
        if (!launch()) {
            running_ = false;
            Channel::retire(ccr_);
        }
        return length_;
    }

    /// A transfer error - called from the handler on the error flag.
    static void fail() {
        faults_ = faults_ + 1u;
        running_ = false;
        Channel::retire(ccr_);
    }

    /// The buffer that is full and waiting for the caller, or nullptr.
    /// Valid until release() is called for it and not one element longer.
    static volatile Elem* ready() {
        return pending_ != 0u ? buffer_[drain_] : nullptr;
    }
    /// How many elements the ready buffer holds - always the whole block,
    /// because a buffer is handed over only when it is full.
    static uint16_t ready_length() { return pending_ != 0u ? length_ : 0u; }

    /**
     * Hand the ready buffer back. Restarts a stalled stream, which is the
     * one place this verb does more than bookkeeping - and why it holds a
     * critical section: complete() runs in the DMA handler and touches the
     * same three counters.
     */
    static bool release() {
        typename C::Guard guard;
        if (pending_ == 0u) {
            return false;
        }
        pending_ = static_cast<uint8_t>(pending_ - 1u);
        drain_ = static_cast<uint8_t>(drain_ ^ 1u);
        if (stalled_) {
            stalled_ = false;
            if (!launch()) {
                return false;
            }
        }
        return true;
    }

    static uint32_t laps() { return laps_; }
    /// Times the engine found both buffers held by the caller. See the
    /// class comment on what this does and does NOT count.
    static uint32_t overruns() { return overruns_; }
    static bool stalled() { return stalled_; }
    static bool running() { return running_; }
    static uint16_t length() { return length_; }
    /// Buffers filled and not yet released: 0, 1, or 2 (2 = stalled).
    static uint8_t pending() { return pending_; }

    /// How far into the CURRENT block the controller has got - one
    /// register read, never refused.
    static DmaProgress progress() { return Channel::progress(length_); }

    /**
     * Throw away a block the silicon has stopped running and start a
     * fresh one in the same buffer. The partly filled buffer is NOT handed
     * over: a torn block is what this engine exists not to produce, so the
     * whole thing is discarded and counted.
     *
     * A STALLED STREAM IS NOT A DEAD ONE and this refuses it without
     * counting anything: while the engine waits for a release there is no
     * block in flight, so a fault counted there would be one that never
     * happened. release() is the verb for that state.
     *
     * Masked from the test to the restart, as release() is: a completion
     * between them could fill the caller's last free buffer and stall the
     * engine, and the restart would then write into a buffer the caller
     * holds. One that waited behind the mask finds its flag cleared.
     */
    static bool abandon() {
        typename C::Guard guard;
        if (stalled_ || !running_) {
            return false;
        }
        faults_ = faults_ + 1u;
        return launch();
    }

    static uint32_t faults() { return faults_; }
    static void clear_faults() { faults_ = 0; }

    /// Stop the channel and take both buffers back, counted as nothing. The
    /// stream is put down before the channel: a completion that comes while
    /// it stops finds nothing running and starts no block (complete()).
    static void stop() {
        running_ = false;
        stalled_ = false;
        Channel::halt();
        pending_ = 0;
        length_ = 0;
    }

private:
    /// The next block into the buffer the engine fills: five stores, the
    /// channel's previous block complete (it stopped itself) or abandoned.
    static bool launch() {
        if (buffer_[fill_] == nullptr || length_ == 0u) {
            return false;
        }
        // The flag before the channel runs: a block that ends before the
        // next instruction finds the stream running and is handed over
        // (complete()).
        running_ = true;
        Channel::restart(ccr_, buffer_[fill_], length_);
        return true;
    }

    static inline uint32_t ccr_ = 0;
    static inline volatile Elem* buffer_[2] = {nullptr, nullptr};
    static inline uint16_t length_ = 0;
    // laps_ and overruns_ are handler-written and thread-read, typically
    // in a polling loop: volatile for the ticker's reason.
    static inline volatile uint32_t laps_ = 0;
    static inline volatile uint32_t overruns_ = 0;
    static inline volatile uint32_t faults_ = 0;
    static inline volatile uint8_t fill_ = 0;
    static inline volatile uint8_t drain_ = 0;
    static inline volatile uint8_t pending_ = 0;
    static inline volatile bool stalled_ = false;
    static inline volatile bool running_ = false;
};

} // namespace brio
