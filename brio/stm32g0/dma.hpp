/*
 * dma.hpp
 *
 * The STM32G0's DMA controller (RM0444 ch. 10) and the request
 * multiplexer that feeds it (ch. 11): what a program uses to move data
 * with no CPU in the path - a serial port's or a bus's blocks, a waveform
 * played into a converter for ever, a stream captured into two buffers in
 * turn, a memory copy. Most programs meet it only by naming an engine in
 * a transport's template (the Uart, SpiHost and I2cHost of this stratum
 * take DmaTxEngine and DmaRxEngine as optional slots); the engines, the
 * channel and the multiplexer are here for the rest, in the two layers
 * every brio driver has:
 *
 *   Dma<n>                  the block: its bus clock, its reset, the two
 *                           flag registers every channel reports into,
 *                           and how many channels it has;
 *   DmaChannel<n, ch>       the resource: one channel's four registers
 *                           (CCR/CNDTR/CPAR/CMAR), the enable discipline
 *                           the chapter states, the flag surface and one
 *                           ISR body;
 *   DmaMux / DmaMuxGenerator<x>
 *                           the fabric that decides which peripheral's
 *                           request reaches which channel, with the
 *                           synchronization block and the request
 *                           generator;
 *   DmaTxEngine / DmaRxEngine
 *                           the two tasks (a task is the driver class a
 *                           util service drives) a byte transport wants:
 *                           drain a run into a peripheral, fill a run
 *                           from one - or, the receive engine's second
 *                           shape, fill a ring from one for ever
 *                           (util/ring.hpp's HardwareRing reads it);
 *   DmaLoopEngine           the task a waveform wants - one caller-owned
 *                           table played for ever (util/block_stream.hpp's
 *                           BlockPlayer on this silicon);
 *   DmaPingPongEngine       the task a sampled stream wants - fill one
 *                           caller-owned buffer while the caller drains
 *                           the other (util/block_stream.hpp's
 *                           BlockSource on this silicon);
 *   DmaCopyEngine           the task a framebuffer wants - copy a run of
 *                           memory, or fill one from a cell, in the
 *                           controller's memory-to-memory mode.
 *
 * A channel has one owner for the whole image, checked when the program
 * compiles (util/dma_owner.hpp, docs/stm32g0/dma.md "One owner a channel"):
 * a transport claims the engines in its slots for its request and a copy
 * engine its channel for its own tag; the other engines learn their request
 * at arm(), so a program that arms one by hand, or programs a DmaChannel
 * itself, makes the claim beside it.
 *
 * The smallest use, a copy with no peripheral and no request
 * (docs/stm32g0/dma.md opens with it and says what decides correctness):
 *
 *     using Copy = brio::DmaCopyEngine<1, 1>;
 *     Copy::arm();                                  // the gate, request 0, the word
 *     (void)Copy::copy(dst_words, src_words, 512);  // 512 words, word beats
 *     extern "C" void DMA1_Channel1_IRQHandler() {
 *         const uint8_t f = Copy::service();
 *         if ((f & Copy::flag_error) != 0u) { (void)Copy::abandon(); }
 *         else if ((f & Copy::flag_complete) != 0u) { (void)Copy::complete(); }
 *     }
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
 * what a flag means. The readings - take(), remaining(), laps(),
 * progress(), busy(), ready() - are one register or one word read from
 * any context. Nothing in this file waits, spins or blocks; interrupts
 * are masked in two places, DmaChannel::arm()'s read-modify-write of
 * CCR's enables and DmaPingPongEngine::release(), whose counters the
 * handler shares. The memory an engine is handed stays the caller's and
 * must stay put: a run or a cell until complete() (or abandon()) ends
 * the block, a ring or a table until stop(), the ping-pong's two
 * buffers for the stream's life, the buffer ready() names until
 * release() hands it back; nothing is copied.
 *
 * Every engine has two moments: arm() writes everything constant for a
 * binding once - the gate, the request, CPAR, and the CCR word, which the
 * engine keeps because the register cannot (its fields are read-only while
 * EN is set) - and a block's start is DmaChannel::restart(): five stores,
 * no read, the beat's width from the caller's element type. The section
 * "the engines: what they share", above the engines, says it at length.
 *
 * The level an engine arms at is its peripheral's (stm32g0/dma_engine.hpp's
 * DmaPriority, docs/design/dma.md). The arbiter grants one single transfer
 * at a time to the highest level asking, the lower channel number between
 * equals (10.4.4), and alternates a memory-to-memory channel with any other
 * requester - so one copy starves nothing, but two copies alternate with
 * each other and a receive ring ranked below them waits for the pair. So
 * the defaults are the rule's, by direction: the receive engine and the
 * ping-pong source at very_high (their peripheral overruns), the transmit
 * engine and the player at high (theirs waits or holds its last value), the
 * copy at low (no request paces it); a transport names its own level at
 * the call.
 *
 * The driver owns the fabric and not the request vocabulary. Table 55
 * numbers 77 request lines by peripheral, and no device header of this
 * pack declares one of those numbers (the DMAMUX_REQ_* spellings live in
 * ST's HAL/LL, which this project does not vendor). Reproducing the table
 * here would be a list somebody has to keep, so a peripheral publishes
 * its own request codes
 * (Usart<n>::dma_rx_request(), Tim<n>::dma_update_request() and their
 * kin) and this file takes a plain `uint8_t` request id. `dma_request_none`
 * is the null the chapter gives DMAREQ_ID = 0.
 *
 * Two facts of this controller shape the engines:
 *
 *  - A request is a level served on enable, not an edge latched on the
 *    rise. 10.4.3 spells the handshake out: the peripheral drives its
 *    request, the controller acknowledges, the peripheral releases. A
 *    channel enabled while its peripheral's request is already standing
 *    therefore serves it at once - there is no software-trigger register
 *    on this controller because there is nothing for one to do, and a
 *    driver here needs no verb to kick a stalled first beat. Measured,
 *    not assumed (docs/stm32g0/dma.md).
 *
 *  - There is a hardware circular mode (CCR.CIRC). At the end of a block
 *    CNDTR and both current address registers reload themselves and the
 *    channel keeps serving requests, with no CPU in the path at all. That
 *    is what DmaLoopEngine is built on, and it is why this target's
 *    player has no per-lap re-arm window: the interrupt at the wrap
 *    counts laps, it does not create them. The receive engine's ring is
 *    the same mode in the other direction: the channel writes a ring's
 *    storage lap after lap and its count register is the ring's producer
 *    index.
 *
 * Why DmaPingPongEngine is not circular, which is this file's one real
 * design position. Circular mode plus the half-transfer flag looks like a
 * ping-pong for free: two halves of one buffer, HT and TC as the two
 * edges. It is not one, because a circular channel never stops. The
 * BlockSource contract (docs/design/block-stream.md) is that a source
 * which has no free buffer skips the lap rather than write into the block
 * the caller is reading - integrity traded for samples, so that everything
 * handed over is untorn. Under CIRC that decision can only be taken after
 * the edge, in the handler, and by then the controller is already writing
 * the next half: the tear happens while the software is deciding not to
 * allow it. That race is measured (docs/stm32g0/dma.md), and the answer
 * is the non-circular channel this engine uses: it stops itself at the
 * end of every block, and the swap into the other buffer happens in the
 * handler with the channel idle.
 *
 * Errata (ES0548 rev 3, silicon revision Z - all five DMA/DMAMUX items
 * apply to this part):
 *  - 2.4.1, DMA disable failure and error flag omission upon simultaneous
 *    transfer error and global flag clear: a CGIFx write landing in the
 *    same cycle as a transfer error loses the automatic disable and the
 *    TEIFx flag. This file never writes CGIFx at all - clear() masks the
 *    global bit out and clears only CTCIFx/CHTIFx/CTEIFx, which is the
 *    erratum's own workaround made structural (there is no state to get
 *    wrong, and a caller cannot opt into the bug).
 *  - 2.5.4, wrong input DMA request routed upon a DMAMUX_CxCR write
 *    coinciding with a synchronization event: the workaround is that SPOL
 *    must be 00 whenever SE is 0, and must be set non-zero in the same
 *    write that sets SE. DmaMux::request_synchronized() writes one word
 *    and enforces both halves, and DmaMux::request() leaves SPOL at zero;
 *    there is no verb that can leave the illegal combination behind.
 *  - 2.5.1 and 2.5.3, SOFx/OFx not asserted when the software writes the
 *    matching clear register: no workaround exists. Stated as an
 *    obligation on the two clear verbs - do not run two synchronized
 *    channels, or two request generators, that can both overrun.
 *  - 2.5.2, OFx not asserted for a trigger event coinciding with the last
 *    generated request (and the next trigger then generating one request
 *    instead of GNBREQ + 1), for GNBREQ > 1: an obligation on the caller
 *    of DmaMuxGenerator::configure(), since only the application knows its
 *    trigger period.
 */

#pragma once

#include <stdint.h>
#include <optional>
#include <span>
#include <type_traits>

#include "stm32g0xx.h"

#include "kernel/shared.hpp"
#include "stm32g0/clock.hpp"
#include "stm32g0/device_tables.hpp"
#include "stm32g0/dma_engine.hpp"
#include "stm32g0/nvic.hpp"
#include "stm32g0/platform.hpp"
#include "util/ring.hpp"

namespace brio {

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

// CCR.PL's vocabulary, DmaPriority, is stm32g0/dma_engine.hpp's: a
// transport names its engines' levels without this file.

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

/// The four bits one channel owns in DMA_ISR and DMA_IFCR (10.6.1,
/// 10.6.2). A channel's group sits at 4 * (ch - 1).
struct DmaFlag {
    static constexpr uint32_t global = 1u << 0;     ///< GIFx - read only here (`all` says why)
    static constexpr uint32_t complete = 1u << 1;   ///< TCIFx
    static constexpr uint32_t half = 1u << 2;       ///< HTIFx
    static constexpr uint32_t error = 1u << 3;      ///< TEIFx
    /// Everything a caller may clear. GIFx is deliberately NOT in it:
    /// ES0548 2.4.1 makes a CGIFx write that coincides with a transfer
    /// error lose both the error flag and the automatic channel disable,
    /// and the erratum's workaround is simply never to use the bit.
    static constexpr uint32_t all = complete | half | error;
};

/// Everything about a channel that is not an address or a length. Every
/// field here is read-only while the channel is enabled (10.6.3), so
/// configure() refuses rather than storing into a register the silicon
/// ignores.
struct DmaChannelConfig {
    DmaDirection direction = DmaDirection::peripheral_to_memory;
    bool circular = false;              ///< CIRC: reload and keep going
    bool memory_to_memory = false;      ///< MEM2MEM: no request, run on enable
    bool peripheral_increment = false;  ///< PINC
    bool memory_increment = true;       ///< MINC
    DmaWidth peripheral_width = DmaWidth::byte;   ///< PSIZE
    DmaWidth memory_width = DmaWidth::byte;       ///< MSIZE
    DmaPriority priority = DmaPriority::low;      ///< PL
};

/// 10.4.5's own rule, as a predicate: "The states of MEM2MEM and CIRC
/// bits must not be both high at the same time" - said twice more in the
/// circular and memory-to-memory paragraphs, and enforced here so it
/// cannot be got wrong at run time either.
constexpr bool dma_channel_config_valid(const DmaChannelConfig& c) {
    return !(c.circular && c.memory_to_memory);
}

/// PSIZE and MSIZE set to one width: the two halves of a beat, which on
/// every engine of this file are the same width (table 51's packing is
/// the channel verbs' and the bench's, not an engine's).
constexpr uint32_t dma_ccr_width(DmaWidth w) {
    return (static_cast<uint32_t>(w) << DMA_CCR_PSIZE_Pos) |
           (static_cast<uint32_t>(w) << DMA_CCR_MSIZE_Pos);
}

/// CCR's configuration fields OR-ed onto `v` (the interrupt enables a
/// caller keeps, or nothing), EN left out: what configure() stores, and
/// the value an engine composes ONCE, at arm().
constexpr uint32_t dma_ccr_config(const DmaChannelConfig& c, uint32_t v = 0) {
    if (c.direction == DmaDirection::memory_to_peripheral) {
        v |= DMA_CCR_DIR;
    }
    if (c.circular) {
        v |= DMA_CCR_CIRC;
    }
    if (c.memory_to_memory) {
        v |= DMA_CCR_MEM2MEM;
    }
    if (c.peripheral_increment) {
        v |= DMA_CCR_PINC;
    }
    if (c.memory_increment) {
        v |= DMA_CCR_MINC;
    }
    v |= static_cast<uint32_t>(c.peripheral_width) << DMA_CCR_PSIZE_Pos;
    v |= static_cast<uint32_t>(c.memory_width) << DMA_CCR_MSIZE_Pos;
    v |= static_cast<uint32_t>(c.priority) << DMA_CCR_PL_Pos;
    return v;
}

/// The interrupt enables an engine's DmaIrq stands for (dma_engine.hpp):
/// TEIE always, TCIE unless the owner proves the completion otherwise.
constexpr uint32_t dma_ccr_irq(DmaIrq irq) {
    return irq == DmaIrq::error_only ? DMA_CCR_TEIE : (DMA_CCR_TCIE | DMA_CCR_TEIE);
}

/// The same choice as the flag bits service() reports.
constexpr uint8_t dma_irq_flags(DmaIrq irq) {
    return irq == DmaIrq::error_only ? DmaFlag::error
                                     : static_cast<uint8_t>(DmaFlag::complete | DmaFlag::error);
}

/// One block transfer: both ends and how many data items. The names are
/// the registers' (CPAR, CMAR); which one is the source is `direction`'s
/// to say.
struct DmaTransfer {
    volatile void* peripheral = nullptr;   ///< CPAR
    volatile void* memory = nullptr;       ///< CMAR
    uint16_t count = 0;                    ///< CNDTR, in data items
    DmaChannelConfig config{};
};

constexpr bool dma_transfer_valid(const DmaTransfer& t) {
    return t.peripheral != nullptr && t.memory != nullptr && t.count != 0u &&
           dma_channel_config_valid(t.config);
}

/// How far a running channel has got. The reading costs nothing and is
/// never refused: CNDTR is a live register the controller decrements,
/// readable at any time (10.6.4), so nothing has to be suspended and no
/// write-back has to be judged.
struct DmaProgress {
    uint16_t remaining = 0;   ///< data items still to move
    uint16_t done = 0;        ///< data items moved in the current block
};

/// DMAREQ_ID = 0 (11.4.4): "no DMA request line selected". A channel left
/// on it moves nothing unless MEM2MEM runs it.
constexpr uint8_t dma_request_none = 0;

// ---- the block ----------------------------------------------------------------

/**
 * Dma<n>: one controller. Two registers of its own (ISR and IFCR) and a
 * clock; everything else belongs to a channel.
 *
 * THE RESET IS SHARED WITH THE DMAMUX and, on a part with two
 * controllers, resetting either one resets the multiplexer for BOTH
 * (RCC_AHBRSTR's own bit descriptions). reset() therefore says so and
 * exists for the bring-up case; a program with two live controllers uses
 * per-channel reset() instead.
 */
template <uint8_t n>
struct Dma {
    static_assert(dma_present(n),
                  "brio Dma: this device has no such DMA controller (the device "
                  "header declares no DMAn_BASE for it - DMA2 exists on the G0B1 "
                  "class alone)");

    Dma() = delete;

    static constexpr uint8_t instance = n;
    static constexpr uint8_t channels = dma_channels(n);

    static DMA_TypeDef& regs() { return *reinterpret_cast<DMA_TypeDef*>(dma_base(n)); }

    /// The AHB clock of the controller - and of the DMAMUX, which 17.4.2
    /// keeps alive as long as at least one DMA is clocked.
    static void bus_clock(bool on) { Rcc::ahb_clock(dma_clock_mask(n), on); }
    static bool bus_clock() { return (RCC->AHBENR & dma_clock_mask(n)) != 0u; }

    /// Every register back to its reset value - THE DMAMUX WITH IT.
    static void reset() {
        RCC->AHBRSTR = RCC->AHBRSTR | dma_reset_mask(n);
        RCC->AHBRSTR = RCC->AHBRSTR & ~dma_reset_mask(n);
    }

    /// The whole interrupt status register: four bits per channel, the
    /// group of channel `ch` at 4 * (ch - 1).
    static uint32_t flags() { return regs().ISR; }

    static constexpr uint32_t flag_shift(uint8_t ch) {
        return static_cast<uint32_t>(4u * (ch - 1u));
    }

    /// The NVIC line channel `ch` reports on. Three vectors serve twelve
    /// channels here, so a handler answers for a SET (device_tables.hpp).
    static constexpr IRQn_Type irq(uint8_t ch) { return dma_channel_irq(n, ch); }
};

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
template <uint8_t n, uint8_t ch>
class DmaChannel {
    static_assert(dma_present(n),
                  "brio DmaChannel: this device has no such DMA controller");
    static_assert(dma_channel_present(n, ch),
                  "brio DmaChannel: this controller has no such channel - they are "
                  "numbered from ONE (seven on DMA1 of the G0B1/G071 class, five on "
                  "DMA1 of the G031 class, five on DMA2)");

public:
    DmaChannel() = delete;

    static constexpr uint8_t controller = n;
    static constexpr uint8_t index = ch;
    /// The DMAMUX channel wired to this DMA channel (11.3.2).
    static constexpr uint8_t mux_channel = dmamux_channel_of(n, ch);

    static DMA_Channel_TypeDef& regs() {
        return *reinterpret_cast<DMA_Channel_TypeDef*>(dma_channel_base(n, ch));
    }

    static constexpr IRQn_Type irq() { return dma_channel_irq(n, ch); }

    // -- enable ------------------------------------------------------------

    static bool enabled() { return (regs().CCR & DMA_CCR_EN) != 0u; }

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
            regs().CCR = regs().CCR & ~DMA_CCR_EN;
            return true;
        }
        regs().CCR = regs().CCR | DMA_CCR_EN;
        return enabled();
    }

    // -- configuration -----------------------------------------------------

    /// Write CCR's configuration fields. REFUSED while the channel is
    /// enabled: those fields are read-only then (10.6.3), so a store
    /// would be silently dropped. The interrupt enables are NOT touched
    /// here - arm() owns them, so a re-configuration cannot disarm a
    /// handler by omission.
    static bool configure(const DmaChannelConfig& c) {
        if (enabled() || !dma_channel_config_valid(c)) {
            return false;
        }
        const uint32_t armed = regs().CCR & (DMA_CCR_TCIE | DMA_CCR_HTIE | DMA_CCR_TEIE);
        regs().CCR = dma_ccr_config(c, armed);
        return true;
    }

    static uint32_t control() { return regs().CCR; }

    /// Read back the two mode bits a caller may want to ASK about rather
    /// than remember - which is also how a test says "this stream really
    /// is not circular" without spelling a register bit.
    static bool circular() { return (regs().CCR & DMA_CCR_CIRC) != 0u; }
    static bool memory_to_memory() { return (regs().CCR & DMA_CCR_MEM2MEM) != 0u; }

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

    /// CPAR and CMAR, the two ends. Written with the channel disabled -
    /// the order load() and prepare() keep, and a caller programming the
    /// registers one by one keeps it too, since a running block reads
    /// them.
    static void set_peripheral(volatile void* address) {
        regs().CPAR = reinterpret_cast<uint32_t>(address);
    }
    static void set_memory(volatile void* address) {
        regs().CMAR = reinterpret_cast<uint32_t>(address);
    }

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
    static bool load(const DmaTransfer& t) {
        if (!dma_transfer_valid(t)) {
            return false;
        }
        (void)enable(false);
        clear(DmaFlag::all);
        if (!configure(t.config)) {
            return false;
        }
        set_peripheral(t.peripheral);
        set_memory(t.memory);
        if (!set_count(t.count)) {
            return false;
        }
        return enable(true);
    }

    /// Program a block without starting it - the DMAMUX's own channel
    /// configuration procedure (11.4.3) wants the DMA channel completely
    /// set up and NOT enabled before the multiplexer is written.
    static bool prepare(const DmaTransfer& t) {
        if (!dma_transfer_valid(t)) {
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

    /// The IFCR word that clears this channel's three flags - never CGIFx
    /// (ES0548 2.4.1, clear() below).
    static constexpr uint32_t clear_word = DmaFlag::all << Dma<n>::flag_shift(ch);

    /**
     * THE PER-BLOCK RESTART of a channel whose configuration word its
     * owner keeps: 10.4.5's abort-and-restart sequence reduced to the
     * registers that change, FIVE STORES AND NO READ -
     *
     *   CCR   = ccr, EN clear: the first of 10.4.5's separate writes, and
     *           the configuration rewritten whole while EN is down (the
     *           only state in which its fields take a write, 10.6.3), so
     *           nothing a previous binding left can ride along;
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
     */
    [[gnu::always_inline]] static void restart(uint32_t ccr, const volatile void* memory,
                                               uint16_t count) {
        DMA_Channel_TypeDef& c = regs();
        c.CCR = ccr;
        Dma<n>::regs().IFCR = clear_word;
        c.CMAR = reinterpret_cast<uint32_t>(memory);
        c.CNDTR = count;
        c.CCR = ccr | DMA_CCR_EN;
    }

    /// The same with the CPAR side moved too - memory to memory, where
    /// both ends are the block's: six stores.
    [[gnu::always_inline]] static void restart(uint32_t ccr, const volatile void* peripheral,
                                               const volatile void* memory, uint16_t count) {
        DMA_Channel_TypeDef& c = regs();
        c.CCR = ccr;
        Dma<n>::regs().IFCR = clear_word;
        c.CPAR = reinterpret_cast<uint32_t>(peripheral);
        c.CMAR = reinterpret_cast<uint32_t>(memory);
        c.CNDTR = count;
        c.CCR = ccr | DMA_CCR_EN;
    }

    // -- flags and interrupts ----------------------------------------------

    /// This channel's four bits, shifted down to DmaFlag's positions.
    static uint32_t flags() {
        return (Dma<n>::flags() >> Dma<n>::flag_shift(ch)) & 0xFu;
    }
    static bool flag(uint32_t mask) { return (flags() & mask) != 0u; }

    /**
     * Clear this channel's flags. THE GLOBAL BIT IS MASKED OUT and there
     * is no way to ask for it: ES0548 2.4.1 loses both a transfer error
     * and the automatic disable when a CGIFx write coincides with the
     * error, and the erratum's workaround is to clear the specific flags
     * instead - which this makes structural rather than advisory. Clearing
     * all three specific bits clears GIFx anyway (10.6.2).
     */
    static void clear(uint32_t mask) {
        Dma<n>::regs().IFCR = (mask & DmaFlag::all) << Dma<n>::flag_shift(ch);
    }

    /// CCR's three interrupt enables. Read-modify-write under a guard:
    /// the handler touches the same register.
    static void arm(uint32_t mask, bool on) {
        uint32_t bits = 0;
        if ((mask & DmaFlag::complete) != 0u) {
            bits |= DMA_CCR_TCIE;
        }
        if ((mask & DmaFlag::half) != 0u) {
            bits |= DMA_CCR_HTIE;
        }
        if ((mask & DmaFlag::error) != 0u) {
            bits |= DMA_CCR_TEIE;
        }
        InterruptGuard guard;
        regs().CCR = on ? (regs().CCR | bits) : (regs().CCR & ~bits);
    }

    static uint32_t armed() {
        const uint32_t c = regs().CCR;
        uint32_t mask = 0;
        if ((c & DMA_CCR_TCIE) != 0u) {
            mask |= DmaFlag::complete;
        }
        if ((c & DMA_CCR_HTIE) != 0u) {
            mask |= DmaFlag::half;
        }
        if ((c & DMA_CCR_TEIE) != 0u) {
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
        return DmaProgress{remaining,
                           static_cast<uint16_t>(remaining > programmed
                                                     ? 0u
                                                     : programmed - remaining)};
    }

    /// Stop the channel and put its flags and interrupt enables back.
    /// What a mid-block disable leaves in CNDTR is not to be trusted
    /// (10.4.5) - which is why nothing here reports it. Disabled before it
    /// is disarmed: 10.4.5's "stop and abort a channel" names no flag
    /// (TCIF rises when the count reaches zero) - a reading, not measured;
    /// were one raised, the engine's stop() and the hosts have dropped
    /// their block first, so it would complete nothing. Neither store can
    /// enable the channel again: the disable's read-modify-write writes EN
    /// only as zero, and the hardware clears EN on a transfer error alone
    /// (10.6.3), after which software cannot set it before TEIF is
    /// cleared - so a stale read written back re-enables nothing.
    static void stop() {
        (void)enable(false);
        arm(DmaFlag::all, false);
        clear(DmaFlag::all);
    }
};

// ---- the multiplexer ----------------------------------------------------------

/// DMAMUX_CxCR.SPOL and RGxCR.GPOL (11.6.1, 11.6.4) - one enum, because
/// the two fields are the same three bits with the same meanings. `none`
/// is the reset value and detects nothing.
enum class DmaMuxEdge : uint8_t {
    none = 0,
    rising = 1,
    falling = 2,
    both = 3,
};

/// A synchronized multiplexer channel: hold the peripheral's request back
/// until an edge arrives on `input`, then let `requests` of them through
/// (11.4.4 - the register field is the count MINUS ONE, and this struct
/// is the count itself so nobody has to remember which).
struct DmaMuxSync {
    uint8_t input = 0;                     ///< SYNC_ID, table 57
    DmaMuxEdge edge = DmaMuxEdge::rising;  ///< SPOL
    uint8_t requests = 1;                  ///< NBREQ + 1
    bool generate_event = false;           ///< EGE
    bool overrun_interrupt = false;        ///< SOIE
};

constexpr bool dmamux_sync_valid(const DmaMuxSync& s) {
    // NBREQ is five bits, so the count runs 1..32; and a synchronization
    // that detects no edge would hold the request line for ever, which is
    // a configuration error and not a way to switch the feature off
    // (leaving `sync` unset is).
    return s.requests >= 1u && s.requests <= 32u && s.edge != DmaMuxEdge::none &&
           s.input < 24u;
}

/**
 * DmaMux: the request multiplexer, addressed by DMAMUX channel (0-based
 * as 11.6.1 numbers them; DmaChannel<n, ch>::mux_channel is the map).
 *
 * There is no enable and no clock of its own: 17.4.2 clocks the DMAMUX
 * with the DMA controllers, and a channel is "off" when its DMAREQ_ID is
 * zero.
 */
struct DmaMux {
    DmaMux() = delete;

    static constexpr uint8_t channels = dmamux_channels();
    static constexpr uint8_t generators = dmamux_generators();

    static volatile uint32_t& ccr(uint8_t x) {
        return reinterpret_cast<DMAMUX_Channel_TypeDef*>(dmamux_channel_base(x))->CCR;
    }

    static DMAMUX_ChannelStatus_TypeDef& status() {
        return *reinterpret_cast<DMAMUX_ChannelStatus_TypeDef*>(
            dmamux_channel_status_base());
    }

    /**
     * Point multiplexer channel `x` at request line `id` (table 55, as
     * the peripheral publishes it), with no synchronization at all.
     *
     * ONE WRITE, AND SPOL LEFT AT ZERO: ES0548 2.5.4 is about a CxCR
     * write that turns synchronization on while SPOL already holds an
     * edge, and its workaround is the invariant "SPOL is 00 whenever SE
     * is 0". This verb is what maintains that half of it.
     *
     * 11.4.4's caution is the caller's: the same non-null request id must
     * not be live on two channels at once.
     */
    static bool request(uint8_t x, uint8_t id) {
        if (x >= channels || id > 0x7Fu) {
            return false;
        }
        ccr(x) = static_cast<uint32_t>(id);
        return true;
    }

    /// Point channel `x` at `id` AND synchronize it. The whole word is
    /// written once, with SE and a non-zero SPOL together - ES0548
    /// 2.5.4's workaround, and the reason this is not a `synchronize()`
    /// that could be called after a `request()`.
    static bool request_synchronized(uint8_t x, uint8_t id, const DmaMuxSync& s) {
        if (x >= channels || id > 0x7Fu || !dmamux_sync_valid(s)) {
            return false;
        }
        uint32_t v = static_cast<uint32_t>(id);
        v |= static_cast<uint32_t>(s.input) << DMAMUX_CxCR_SYNC_ID_Pos;
        v |= static_cast<uint32_t>(s.requests - 1u) << DMAMUX_CxCR_NBREQ_Pos;
        v |= static_cast<uint32_t>(s.edge) << DMAMUX_CxCR_SPOL_Pos;
        v |= DMAMUX_CxCR_SE;
        if (s.generate_event) {
            v |= DMAMUX_CxCR_EGE;
        }
        if (s.overrun_interrupt) {
            v |= DMAMUX_CxCR_SOIE;
        }
        ccr(x) = v;
        return true;
    }

    /**
     * Count requests and emit a channel event every `requests` of them,
     * WITHOUT synchronization (11.4.4's second figure: EGE with SE clear).
     * The event is a one-AHB-cycle pulse on dmamux_evtx, which table 56
     * offers back as trigger inputs 16..19 - so this is how one channel
     * paces another with no peripheral in between.
     */
    static bool request_counted(uint8_t x, uint8_t id, uint8_t requests,
                                bool overrun_interrupt = false) {
        if (x >= channels || id > 0x7Fu || requests < 1u || requests > 32u) {
            return false;
        }
        uint32_t v = static_cast<uint32_t>(id);
        v |= static_cast<uint32_t>(requests - 1u) << DMAMUX_CxCR_NBREQ_Pos;
        v |= DMAMUX_CxCR_EGE;
        if (overrun_interrupt) {
            v |= DMAMUX_CxCR_SOIE;
        }
        ccr(x) = v;
        return true;
    }

    static uint8_t request(uint8_t x) {
        return x < channels ? static_cast<uint8_t>(ccr(x) & DMAMUX_CxCR_DMAREQ_ID_Msk)
                            : dma_request_none;
    }

    /// Put a channel back: no request, no synchronization, SPOL at zero.
    static bool release(uint8_t x) {
        if (x >= channels) {
            return false;
        }
        ccr(x) = 0;
        return true;
    }

    /// SOFx, one bit per multiplexer channel (11.6.2): a synchronization
    /// event arrived while the previous one's requests were still being
    /// served.
    static uint32_t overruns() { return status().CSR; }
    static bool overrun(uint8_t x) {
        return x < channels && (status().CSR & (1u << x)) != 0u;
    }
    /// ES0548 2.5.1: a SOFx raised by ANOTHER channel during this very
    /// write is lost, with no workaround. Two synchronized channels that
    /// can both overrun are therefore a configuration to avoid, not a
    /// case this verb can make safe.
    static void clear_overrun(uint32_t mask) { status().CFR = mask; }
};

/**
 * DmaMuxGenerator<x>: one of the four request-generator channels
 * (11.4.5). It turns an EDGE on a trigger input - table 56: EXTI lines
 * 0..15, the four DMAMUX events, the low-power timers' outputs, TIM14's
 * output compare - into `requests` DMA requests, which a multiplexer
 * channel then routes like any peripheral's.
 *
 * Its output is request line x + 1 (table 55's first four rows), which is
 * what `request_id` is for: `DmaMux::request(mux, Gen::request_id)`.
 */
template <uint8_t x>
struct DmaMuxGenerator {
    static_assert(x < dmamux_generators(),
                  "brio DmaMuxGenerator: this device has four request-generator "
                  "channels, numbered 0..3");

    DmaMuxGenerator() = delete;

    static constexpr uint8_t index = x;
    /// Table 55: multiplexer inputs 1..4 are dmamux_req_gen0..3.
    static constexpr uint8_t request_id = static_cast<uint8_t>(x + 1u);

    static volatile uint32_t& rgcr() {
        return reinterpret_cast<DMAMUX_RequestGen_TypeDef*>(dmamux_generator_base(x))
            ->RGCR;
    }

    static DMAMUX_RequestGenStatus_TypeDef& status() {
        return *reinterpret_cast<DMAMUX_RequestGenStatus_TypeDef*>(
            dmamux_generator_status_base());
    }

    /**
     * Select the trigger and how many requests one edge is worth.
     * REFUSED while the generator is enabled: 11.4.5 says GNBREQ may be
     * written only with GE clear, and warns in the same breath that there
     * is NO HARDWARE WRITE PROTECTION - so the refusal has to be the
     * driver's, or the field takes a value the silicon then half-uses.
     *
     * ES0548 2.5.2 is the caller's obligation here: with more than two
     * requests per trigger, a trigger arriving at the very end of the
     * previous batch loses its overrun flag AND makes the next batch one
     * single request. Only the application knows its trigger period.
     */
    static bool configure(uint8_t trigger, DmaMuxEdge edge, uint8_t requests = 1) {
        if (enabled() || trigger >= 24u || requests < 1u || requests > 32u ||
            edge == DmaMuxEdge::none) {
            return false;
        }
        uint32_t v = static_cast<uint32_t>(trigger);
        v |= static_cast<uint32_t>(requests - 1u) << DMAMUX_RGxCR_GNBREQ_Pos;
        v |= static_cast<uint32_t>(edge) << DMAMUX_RGxCR_GPOL_Pos;
        rgcr() = v;
        return true;
    }

    /// GE: start or stop generating requests from the configured trigger.
    /// configure() comes first, with GE clear; a read-modify-write with
    /// no guard, so one context owns a generator.
    static void enable(bool on) {
        rgcr() = on ? (rgcr() | DMAMUX_RGxCR_GE) : (rgcr() & ~DMAMUX_RGxCR_GE);
    }
    static bool enabled() { return (rgcr() & DMAMUX_RGxCR_GE) != 0u; }

    /// OIE: whether an overrun (OFx) raises the DMAMUX's own interrupt.
    static void overrun_interrupt(bool on) {
        rgcr() = on ? (rgcr() | DMAMUX_RGxCR_OIE) : (rgcr() & ~DMAMUX_RGxCR_OIE);
    }

    /// OFx (11.6.5): a trigger arrived before the previous batch was
    /// served.
    static bool overrun() { return (status().RGSR & (1u << x)) != 0u; }
    /// ES0548 2.5.3, the twin of 2.5.1 on this side: an OFx raised by
    /// another generator during this write is lost. No workaround.
    static void clear_overrun() { status().RGCFR = 1u << x; }

    /// The generator off and its register back at zero: no trigger, no
    /// count, no interrupt.
    static void release() {
        enable(false);
        rgcr() = 0;
    }
};

/// Table 56: the DMAMUX's trigger inputs 0..15 ARE the EXTI's lines 0..15,
/// one for one. Spelled as a verb rather than left to arithmetic because
/// the identity is a table's and not a law's - and because the EXTI's own
/// SWIER makes trigger input `line` reachable from software, which is what
/// lets a request generator be exercised with no wire.
constexpr uint8_t dmamux_trigger_exti(uint8_t line) { return line; }

/// Table 56 again: trigger inputs 16..19 are the four multiplexer channel
/// events (dmamux_evt0..3), i.e. what DmaMux::request_counted() emits.
constexpr uint8_t dmamux_trigger_event(uint8_t event) {
    return static_cast<uint8_t>(16u + event);
}

// ---- the engines: what they share ------------------------------------------------

/**
 * EVERY ENGINE BELOW HAS TWO MOMENTS, and the line between them is this
 * controller's register file.
 *
 *   arm()    configures ONCE: the AHB gate (opened here and never per
 *            block), the channel taken from whatever state it is in, the
 *            DMAMUX pointed at the peripheral's request (11.4.3), CPAR -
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
 * at run time, false; a driver that can ask first does (dma_engine.hpp's
 * dma_beat_aligned), and the SPI host answers such a request spi_rejected.
 */
namespace dma_detail {

/// arm()'s common part: the gate, the channel stopped, the request, CPAR.
template <uint8_t n, uint8_t ch>
void bind(volatile void* peripheral, uint8_t request) {
    Dma<n>::bus_clock(true);
    DmaChannel<n, ch>::stop();
    (void)DmaMux::request(DmaChannel<n, ch>::mux_channel, request);
    DmaChannel<n, ch>::set_peripheral(peripheral);
}

/// The ISR body every engine folds in: this channel's flags masked by
/// what the ENGINE armed (its own record, not a read of CCR), cleared,
/// handed back. One ISR load and, when something is pending, one IFCR
/// store.
template <uint8_t n, uint8_t ch>
[[gnu::always_inline]] inline uint8_t service(uint8_t armed) {
    const uint32_t pending = DmaChannel<n, ch>::flags() & armed;
    if (pending != 0u) {
        DmaChannel<n, ch>::clear(pending);
    }
    return static_cast<uint8_t>(pending);
}

/// A run the counter can carry, from memory aligned for its beat.
template <typename T>
[[gnu::always_inline]] inline bool run_ok(const volatile T* memory, size_t length) {
    return memory != nullptr && length != 0u && length <= 0xFFFFu &&
           dma_beat_aligned(memory, sizeof(T));
}

/// The CCR bits of one beat type and one increment, both constants.
template <typename T, bool increment, uint32_t increment_bit>
constexpr uint32_t beat_bits() {
    return dma_ccr_width(dma_width_of<T>()) | (increment ? increment_bit : 0u);
}

}  // namespace dma_detail

// ---- the byte-transport engines ------------------------------------------------

/**
 * DmaTxEngine<n, ch, Elem> - "drain a run of memory into a peripheral's
 * data register".
 *
 * The engine owns a channel and nothing else: the peripheral's data
 * address and its DMAMUX request id are handed in at arm() time by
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
 * already set moves the first byte immediately. Measured, because it is
 * exactly the kind of claim that costs a dead transmitter when it is
 * wrong.
 *
 * THE CLAIM IS ITS OWN VERB. start() is a test-and-set of busy() and the
 * programming; an owner that starts blocks from TWO contexts (a
 * transport's thread and its completion handler) masks the claim alone
 * - claim() under its guard, then launch() unmasked, since a claimed
 * channel has no block in flight and so no completion that could run
 * under the programming - and unclaim() gives back a claim that found
 * nothing to send. mark_busy() is the set without the test, for an owner
 * whose own state already says no block of its is in flight.
 */
template <uint8_t n, uint8_t ch, typename Elem = uint8_t>
class DmaTxEngine {
    using Channel = DmaChannel<n, ch>;

public:
    DmaTxEngine() = delete;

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
     * whichever vector the channel reports on (three vectors serve twelve
     * channels here) - it answers for its own channel and returns 0
     * otherwise, so it is safe on a shared line.
     *
     * IT ACTS ON NOTHING. What a completion or an error MEANS is the
     * owner's to decide - complete(), abandon() are the verbs - because
     * only the owner can see its peripheral's state.
     */
    [[gnu::always_inline]] static uint8_t service() {
        return dma_detail::service<n, ch>(armed_);
    }

    /// Bind the channel to a peripheral: `data` is the register the runs
    /// are poured into, `request` the peripheral's own DMAMUX request id,
    /// `irq` which events interrupt (dma_engine.hpp). Everything constant
    /// for the binding is written here and nowhere else; the channel
    /// comes out stopped, nothing in flight. `high` by default: a
    /// peripheral a transmit channel feeds waits for it and loses nothing
    /// (DmaPriority's rule).
    static void arm(volatile void* data, uint8_t request,
                    DmaPriority priority = DmaPriority::high,
                    DmaIrq irq = DmaIrq::complete_and_error) {
        dma_detail::bind<n, ch>(data, request);
        ccr_ = dma_ccr_config({.direction = DmaDirection::memory_to_peripheral,
                               .memory_increment = false,
                               .priority = priority}) |
               dma_ccr_irq(irq);
        armed_ = dma_irq_flags(irq);
        busy_ = false;
        in_flight_ = 0;
        Nvic::enable(Channel::irq());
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
            InterruptGuard guard;
            if (!busy_ || ending_) {
                return false;
            }
            ending_ = true;
            faults_ = faults_ + 1u;
        }
        Channel::stop();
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
    /// as abandon() takes its end: masked for the two stores, the engine
    /// marked busy and its end taken, so a completion pended before the
    /// disarm reports nothing through complete() and no claim starts a
    /// block under the stop; both come down once the channel has stopped.
    static void stop() {
        {
            InterruptGuard guard;
            busy_ = true;
            ending_ = true;
        }
        Channel::stop();
        in_flight_ = 0;
        ending_ = false;
        busy_ = false;
    }

private:
    template <typename T, bool increment>
    static bool begin(const T* memory, size_t length) {
        static_assert(sizeof(T) <= sizeof(Elem),
                      "brio DmaTxEngine: a beat wider than the engine's element - the "
                      "binding's register does not take it (name the engine with the "
                      "wider element if the register does)");
        if (busy_ || !dma_detail::run_ok(memory, length)) {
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
        if (!dma_detail::run_ok(memory, length)) {
            return false;
        }
        program<T, increment>(memory, static_cast<uint16_t>(length));
        return true;
    }

    template <typename T, bool increment>
    [[gnu::always_inline]] static void program(const T* memory, uint16_t length) {
        in_flight_ = length;
        Channel::restart(ccr_ | dma_detail::beat_bits<T, increment, DMA_CCR_MINC>(), memory,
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
 * of its own (the USART task's release(), st_usart/usart.hpp, disables the
 * USART first).
 *
 * The two moments and the beat are DmaTxEngine's: arm() once, a start the
 * five stores of DmaChannel::restart(), the width from the element type
 * and `Elem` the widest the binding allows.
 */
template <uint8_t n, uint8_t ch, typename Elem = uint8_t>
class DmaRxEngine {
    using Channel = DmaChannel<n, ch>;

public:
    DmaRxEngine() = delete;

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
        return dma_detail::service<n, ch>(armed_);
    }

    /// Bind the channel to a peripheral, ONE-SHOT (DmaTxEngine::arm()'s
    /// contract). It leaves the ring a circular arm() bound where it was,
    /// so start() with no run still runs that ring. `very_high` by
    /// default: a peripheral a receive channel empties overruns when the
    /// channel is starved (DmaPriority's rule).
    static void arm(volatile void* data, uint8_t request,
                    DmaPriority priority = DmaPriority::very_high,
                    DmaIrq irq = DmaIrq::complete_and_error) {
        dma_detail::bind<n, ch>(data, request);
        ccr_ = dma_ccr_config({.direction = DmaDirection::peripheral_to_memory,
                               .memory_increment = false,
                               .priority = priority}) |
               dma_ccr_irq(irq);
        armed_ = dma_irq_flags(irq);
        oneshot_armed_ = armed_;
        capacity_ = 0;
        taken_ = 0;
        Nvic::enable(Channel::irq());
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
     * level.
     */
    template <typename T, size_t N>
    static void arm(volatile void* data, uint8_t request, T (&storage)[N],
                    DmaPriority priority = DmaPriority::very_high) {
        static_assert(sizeof(T) <= sizeof(Elem),
                      "brio DmaRxEngine: a ring wider than the engine's element - the "
                      "binding's register does not give it");
        static_assert(!std::is_const_v<T> && !std::is_volatile_v<T>,
                      "brio DmaRxEngine: the ring is plain storage the channel writes");
        static_assert(N >= 2u && N <= 0xFFFFu,
                      "brio DmaRxEngine: a ring of 2..65535 elements - CNDTR is the "
                      "count every lap reloads, and it is sixteen bits (10.6.4)");
        arm(data, request, priority, DmaIrq::complete_and_error);
        ring_ccr_ = ccr_ | DMA_CCR_CIRC | DMA_CCR_HTIE |
                    dma_detail::beat_bits<T, true, DMA_CCR_MINC>();
        ring_ = &storage[0];
        ring_length_ = static_cast<uint16_t>(N);
        laps_ = 0;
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
     * optional.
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
    /// channel stopped with its binding standing. Cold and out of line,
    /// DmaTxEngine::abandon()'s reason.
    [[gnu::noinline, gnu::cold]] static bool abandon() {
        increment_masked<InterruptGuard>(faults_);   // a handler counts here too
        Channel::stop();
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
        Channel::stop();
        capacity_ = 0;
        taken_ = 0;
    }

private:
    template <typename T, bool increment>
    static bool begin(T* memory, size_t length) {
        static_assert(sizeof(T) <= sizeof(Elem),
                      "brio DmaRxEngine: a beat wider than the engine's element - the "
                      "binding's register does not give it (name the engine with the "
                      "wider element if the register does)");
        if (!dma_detail::run_ok(memory, length)) {
            return false;
        }
        capacity_ = static_cast<uint16_t>(length);
        taken_ = 0;
        armed_ = oneshot_armed_;
        Channel::restart(ccr_ | dma_detail::beat_bits<T, increment, DMA_CCR_MINC>(), memory,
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
 * reaches zero. The multiplexer is left on request 0, "no DMA request
 * line selected" (11.4.4), so no peripheral can reach the channel.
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
 * use this engine is the CPU it gives back, which letter d of the bench
 * app measures (a letter is one command key of a test suite's console
 * and the group of verdicts it runs).
 *
 * Completion: TC's interrupt (complete() from the handler), or, armed
 * with DmaIrq::error_only, poll().
 */
template <uint8_t n, uint8_t ch>
struct DmaCopyOwner {};   // the tag a copy owns its channel by (util/dma_owner.hpp)

template <uint8_t n, uint8_t ch>
class DmaCopyEngine {
    using Channel = DmaChannel<n, ch>;

    // No request paces a copy, so the engine is its channel's owner: the
    // tag DmaCopyOwner<n, ch> claims it for the whole image
    // (util/dma_owner.hpp), and a transport or a claimed channel on the same
    // number does not compile. A bare DmaTxEngine there claims nothing, so
    // only the program's own claim beside it would be refused.
    static_assert(dma_claim<DmaSlotId<n, ch>, DmaCopyOwner<n, ch>>);

public:
    DmaCopyEngine() = delete;

    static constexpr bool present = true;
    static constexpr uint8_t controller = n;
    static constexpr uint8_t channel = ch;

    static constexpr uint8_t flag_complete = DmaFlag::complete;
    static constexpr uint8_t flag_half = DmaFlag::half;
    static constexpr uint8_t flag_error = DmaFlag::error;

    /// The channel's ISR BODY folded into the engine (DmaTxEngine's).
    [[gnu::always_inline]] static uint8_t service() {
        return dma_detail::service<n, ch>(armed_);
    }

    /// Bind the channel, MEM2MEM. `low` by default: no request paces a
    /// copy, it asks for the bus on every single transfer of its block,
    /// and a channel it outranked would wait for the whole block - the
    /// arbiter's alternation (10.4.4) serves one other requester between
    /// two of its transfers, not a ring ranked below a second copy
    /// (DmaPriority's rule).
    static void arm(DmaPriority priority = DmaPriority::low,
                    DmaIrq irq = DmaIrq::complete_and_error) {
        dma_detail::bind<n, ch>(nullptr, dma_request_none);
        ccr_ = dma_ccr_config({.direction = DmaDirection::peripheral_to_memory,
                               .memory_to_memory = true,
                               .memory_increment = false,
                               .priority = priority}) |
               dma_ccr_irq(irq);
        armed_ = dma_irq_flags(irq);
        busy_ = false;
        items_ = 0;
        Nvic::enable(Channel::irq());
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
        busy_ = false;
        return items_;
    }

    /// The completion ASKED rather than interrupted: true once the
    /// engine is free (its block's TC seen and cleared here, or nothing
    /// was running).
    static bool poll() {
        if (busy_ && Channel::flag(DmaFlag::complete)) {
            Channel::clear(DmaFlag::complete);
            busy_ = false;
        }
        return !busy_;
    }

    static DmaProgress progress() { return Channel::progress(items_); }

    /// A transfer error (10.4.7: the channel already disabled by the
    /// hardware) or a block given up: counted, the engine freed.
    static bool abandon() {
        if (!busy_) {
            return false;
        }
        increment_masked<InterruptGuard>(faults_);   // a handler counts here too
        Channel::stop();
        busy_ = false;
        return true;
    }

    static uint32_t faults() { return faults_; }
    static void clear_faults() { faults_ = 0; }

    /// Stop a copy in flight and free the engine, counted as nothing; what
    /// the block had moved is in place, the rest is not. Called where no
    /// completion of this engine can run under it.
    static void stop() {
        Channel::stop();
        busy_ = false;
    }

private:
    template <typename T, bool increment>
    static bool begin(T* dst, const T* src, uint32_t count) {
        static_assert(std::is_same_v<T, uint8_t> || std::is_same_v<T, uint16_t> ||
                          std::is_same_v<T, uint32_t>,
                      "brio DmaCopyEngine: the element is the beat - uint8_t, uint16_t or "
                      "uint32_t (CCR.PSIZE/MSIZE have no other code)");
        if (busy_ || dst == nullptr || !dma_detail::run_ok(src, count) ||
            !dma_beat_aligned(dst, sizeof(T))) {
            return false;
        }
        busy_ = true;
        items_ = static_cast<uint16_t>(count);
        Channel::restart(ccr_ | dma_detail::beat_bits<T, increment, DMA_CCR_PINC>() |
                             DMA_CCR_MINC,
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
 * Which is also why nothing about a lap can be lost: laps() is a count
 * kept by software and an interrupt that is late (or masked) delays the
 * COUNT, never the stream. `faults()` counts transfer errors and the
 * abandons that follow them, and on this controller a transfer error also
 * disables the channel in hardware (10.4.7) - so a fault really is the end
 * of the stream, which running() then reports honestly.
 *
 * THE FIRST BEAT NEEDS NO KICK: 10.4.3's request is a level, so a table
 * armed while the peripheral is already asking is served at once.
 */
template <uint8_t n, uint8_t ch, typename Elem = uint8_t>
class DmaLoopEngine {
    using Channel = DmaChannel<n, ch>;

public:
    DmaLoopEngine() = delete;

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
     * whichever vector the channel reports on (three vectors serve twelve
     * channels here) - it answers for its own channel and returns 0
     * otherwise, so it is safe on a shared line.
     *
     * IT ACTS ON NOTHING. What a completion or an error MEANS is the
     * owner's to decide - complete(), abandon(), fail() are the verbs -
     * because only the owner can see its peripheral's state.
     */
    [[gnu::always_inline]] static uint8_t service() {
        return dma_detail::service<n, ch>(DmaFlag::complete | DmaFlag::error);
    }

    /// Bind the channel: `data` is the register the table is played
    /// into, `request` the peripheral's own DMAMUX request id. The CCR
    /// word - circular, memory to peripheral, the element's width, the
    /// two interrupt enables - is composed here once (the engines' two
    /// moments, the section "the engines: what they share"). `high` by
    /// default, the rule's level for a paced
    /// output (DmaPriority's): a late item leaves a timer's compare
    /// register at its last value a period. THE DAC IS THIS DIE'S
    /// EXCEPTION to "only slows": a trigger that finds its request not
    /// yet acknowledged converts the old data and raises DMAUDR, and the
    /// stream must be restarted (16.4.8) - a program that plays one
    /// beside copies on higher channels ranks it at the call.
    static void arm(volatile void* data, uint8_t request,
                    DmaPriority priority = DmaPriority::high) {
        dma_detail::bind<n, ch>(data, request);
        ccr_ = dma_ccr_config({.direction = DmaDirection::memory_to_peripheral,
                               .circular = true,
                               .memory_increment = true,
                               .peripheral_width = width,
                               .memory_width = width,
                               .priority = priority}) |
               dma_ccr_irq(DmaIrq::complete_and_error);
        Nvic::enable(Channel::irq());
    }

    /**
     * Begin playing `table`, and keep playing it until stop().
     *
     * The table is the CALLER'S and must outlive the stream; nothing is
     * copied. THE POINTER IS `const volatile` ON PURPOSE - the controller
     * reads this memory and the compiler cannot see it happen, so a table
     * the program fills and then hands over is exactly the shape gcc has
     * been caught optimizing (a zeroing store sunk past a transfer).
     * A plain array converts for free.
     */
    static bool start(const volatile Elem* table, uint16_t length) {
        if (table == nullptr || length == 0u) {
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
    /// the loss shows as a gap rather than a permanent offset.
    static bool abandon() {
        if (table_ == nullptr) {
            return false;
        }
        increment_masked<InterruptGuard>(faults_);   // a handler counts here too
        return launch();
    }

    /// Stop at the end of nothing - immediately. What the current lap had
    /// already moved is in the peripheral; the rest is not sent.
    static void stop() {
        Channel::stop();
        running_ = false;
    }

private:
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
 * next one's. That race is measured (how many elements land in the held
 * half before a handler can disable the channel), and it is the
 * evidence behind this class using a NON-circular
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
template <uint8_t n, uint8_t ch, typename Elem = uint8_t>
class DmaPingPongEngine {
    using Channel = DmaChannel<n, ch>;

public:
    DmaPingPongEngine() = delete;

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
     * whichever vector the channel reports on (three vectors serve twelve
     * channels here) - it answers for its own channel and returns 0
     * otherwise, so it is safe on a shared line.
     *
     * IT ACTS ON NOTHING. What a completion or an error MEANS is the
     * owner's to decide - complete(), abandon(), fail() are the verbs -
     * because only the owner can see its peripheral's state.
     */
    [[gnu::always_inline]] static uint8_t service() {
        return dma_detail::service<n, ch>(DmaFlag::complete | DmaFlag::error);
    }

    /// Bind the channel: `data` is the peripheral's data register,
    /// `request` its own DMAMUX request id. The CCR word - NOT circular,
    /// peripheral to memory, the element's width, the two interrupt
    /// enables - is composed here once, so the swap in the handler is the
    /// five stores of DmaChannel::restart(). `very_high` by default: a
    /// source's peripheral overruns when its channel is starved - the
    /// ADC's OVR, a capture's CCxOF (DmaPriority's rule).
    static void arm(volatile void* data, uint8_t request,
                    DmaPriority priority = DmaPriority::very_high) {
        dma_detail::bind<n, ch>(data, request);
        ccr_ = dma_ccr_config({.direction = DmaDirection::peripheral_to_memory,
                               .circular = false,
                               .memory_increment = true,
                               .peripheral_width = width,
                               .memory_width = width,
                               .priority = priority}) |
               dma_ccr_irq(DmaIrq::complete_and_error);
        Nvic::enable(Channel::irq());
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
        if (first == nullptr || second == nullptr || first == second || length == 0u) {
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
            return length_;
        }
        if (!launch()) {
            running_ = false;
        }
        return length_;
    }

    /// A transfer error - called from the handler on the error flag.
    static void fail() {
        faults_ = faults_ + 1u;
        running_ = false;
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
        typename Stm32g0Platform<>::CriticalSection cs;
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
     */
    static bool abandon() {
        if (stalled_ || !running_) {
            return false;
        }
        increment_masked<InterruptGuard>(faults_);   // a handler counts here too
        return launch();
    }

    static uint32_t faults() { return faults_; }
    static void clear_faults() { faults_ = 0; }

    static void stop() {
        Channel::stop();
        running_ = false;
        stalled_ = false;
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
