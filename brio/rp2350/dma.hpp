/*
 * dma.hpp
 *
 * The RP2350's DMA controller for a program: data moved without the
 * processor - a block copied or filled in memory, a table poured into a
 * peripheral register at a timer's pace, or a transport (a driver such
 * as the UART's Uart, which moves bytes for print and the serial
 * services) moving its bytes through channels named in its two engine
 * slots. The same source on the Cortex-M33 half and the Hazard3 half.
 * The smallest use, a copy polled to its end (docs/rp2350/dma.md reads it
 * line by line):
 *
 *     brio::Dma::init();                      // once, before any channel
 *     using C = brio::DmaChannel<4>;
 *     C::load({.read = src, .write = dst, .count = 1024,
 *              .config = {.size = brio::DmaSize::word}});
 *     while (C::busy()) {}
 *
 * and an engine in a transport's slot:
 *
 *     using Link = brio::Uart<1, pins, 1024, 1024,
 *                             brio::DmaTxEngine<2>, brio::DmaRxEngine<3>>;
 *     extern "C" void isr_dma_0() { (void)Link::dma_isr(); }
 *
 * Who calls what. Dma::init() is a setup verb, called once before any
 * channel: it cycles the block's reset (a bounded wait for RESET_DONE,
 * false if the block never came ready), so a second call stops every
 * channel at work. The channel verbs and the engines' arm() belong to
 * main() or to an active object's handler (an active object is a
 * component of a brio program with its own event queue, served one event
 * at a time by the kernel); one channel has one owner for the whole image,
 * one request one channel, which the compiler checks for what claims them
 * (docs/rp2350/dma.md, "One owner a channel"); a programming verb refuses a BUSY channel
 * rather than waiting for it, bar DmaRxEngine's start() and
 * start_discard(), which abort a running receive and bind the channel
 * again. The waits are bounded spins: Dma::abort() polls CHAN_ABORT for
 * at most 100 000 reads, and every verb that aborts (DmaChannel::abort()
 * and stop(), an engine's arm(), abandon() and stop(), a receive engine's
 * start() on a busy channel) spends that bound at worst. Nothing in this
 * file masks interrupts: a transmit engine's claim() is the one step its
 * owner takes under the owner's own mask, when it starts blocks from two
 * contexts. An engine's service() is the body of the line's interrupt
 * handler, bound by the program under the crt's name (isr_dma_0 ..
 * isr_dma_3), the same names on both architectures, and a line is enabled
 * in the calling core's interrupt controller. Storage: a run handed to a
 * transmit engine is the engine's from launch() until complete() reports
 * the block or abandon() throws it away; a run handed to a receive engine
 * is written until the run ends, the owner counting what arrived with
 * take(); a copy's or a fill's source, cell and destination belong to the
 * block until busy() reads down; a DmaChannel transfer's two ends until
 * BUSY reads down. Nothing checks any of these.
 *
 * The controller (datasheet 12.6): sixteen channels over one
 * read master and one write master, each channel four live registers -
 * READ_ADDR, WRITE_ADDR, TRANS_COUNT, CTRL - aliased four times so that
 * any one of them can be the TRIGGER (12.6.3.1), a credit-based data
 * request per channel that keeps as many transfers in flight as the
 * peripheral has room for (12.6.4.2), four system interrupt lines each
 * with its own enable, force and status bank (12.6.5), chaining, address
 * wrapping, four pacing timers, a passive checksum sniffer, an abort
 * register, and - new on this chip - a security level per channel, per
 * line, per timer and for the sniffer, plus a memory protection unit of
 * eight regions in front of both masters.
 *
 *  Dma            the block: out of the reset controller once, the raw
 *                 interrupt status, the channel count, a trigger or an
 *                 abort over several channels, the debug FIFO levels,
 *                 and the security assignment read back
 *  DmaChannel<ch> one channel, 0..15: a transfer prepared or loaded
 *                 (loaded = triggered), the live count and its mode, the
 *                 bus errors, the route to any of the four lines, the
 *                 abort with erratum RP2350-E5's workaround, the debug
 *                 registers
 *  DmaLine<n>     one of the four interrupt lines: its interrupt number,
 *                 the masked status, the force bits - a line belongs to
 *                 the core whose kernel serves it (rule 2 of the
 *                 two-kernel model)
 *  DmaTimer<n>    a pacing timer (12.6.8.1): X/Y of clk_sys as a request
 *  DmaSniffer     the checksum sniffer (12.6.8.2) over one channel's data
 *  DmaMpu         the memory protection unit (12.6.6.3), read-only here
 *  DmaTxEngine<ch, Elem, line> / DmaRxEngine<ch, Elem, line>
 *                 the two engines a transport names in its slots (an
 *                 engine is one channel bound once to its peripheral and
 *                 fed a block at a time), the surface the IP strata's
 *                 transports are written against: a transmit engine
 *                 pours a caller-owned run into one peripheral register
 *                 and reports what the block carried when it completes;
 *                 a receive engine fills a caller-owned run and answers
 *                 how many beats have arrived since it was last asked.
 *                 Bound once at arm(), two stores a block, the beat the
 *                 run's own element (the engines' section says how)
 *  DmaCopyEngine<ch, line>
 *                 copy and fill, memory to memory on one channel
 *
 * What differs from the other families' controllers, stated once:
 *  - the request is a field, not a channel: any channel takes any DREQ
 *    (12.6.4.1), so an engine is named by a free channel and told its
 *    peripheral's request in arm();
 *  - the trigger is a write: a channel starts when its trigger alias is
 *    written non-zero with EN set, or when another channel chains to it,
 *    or through MULTI_CHAN_TRIGGER; a trigger at a running channel is
 *    ignored, and a zero written to a trigger register (a null trigger)
 *    starts nothing and, with IRQ_QUIET, is the one thing that raises
 *    the interrupt;
 *  - a completed channel stays enabled and goes not-BUSY: load() refuses
 *    a BUSY channel, never an enabled one, and clearing EN merely pauses
 *    a channel - the way out of a stalled one is the abort;
 *  - a bus error halts the channel, marks CTRL (AHB_ERROR with READ_ERROR
 *    or WRITE_ERROR, cleared by writing one) and raises the channel's
 *    interrupt; the channel refuses to restart until the flags are
 *    cleared, and 12.6.7.2 wants BUSY read down first;
 *  - one FIFO served by a channel must not be touched by the processor
 *    (12.6.4.2): a transport with an engine on a direction leaves that
 *    direction's data register to the engine.
 *
 * What differs from the RP2040's same block (12.6.1), which is the
 * reason the two chips do not share one file:
 *  - sixteen channels against twelve, and four interrupt lines against
 *    two - so CHAIN_TO is four bits wide and every bit map here is
 *    sixteen bits;
 *  - the top four bits of TRANS_COUNT are a mode. 0x0 counts down and
 *    halts (the RP2040's only behaviour), 0x1 re-triggers the channel at
 *    zero (TRIGGER_SELF: the count reloads and the addresses carry on -
 *    the interrupt and the CHAIN_TO still happen), 0xf never decrements
 *    at all (ENDLESS: the register description is explicit that such a
 *    channel triggers no other channel and raises no interrupt, and only
 *    an abort ends it). A count is therefore 28 bits, and a READ of
 *    TRANS_COUNT carries the mode in its top nibble - every verb here
 *    that reads progress masks it off;
 *  - an address has four steps, not two. INCR_READ/INCR_WRITE gained a
 *    REV partner, and the four combinations are: the same address every
 *    time, forward by the transfer size, backward by it, or forward by
 *    twice it (skipping alternate cells). `DmaStep` is that field pair
 *    as one enumeration, so the illegal reading of two bools cannot be
 *    written;
 *  - the CTRL fields above INCR_READ have all moved to make room for
 *    them (BUSY is bit 26 here, 24 there): every constant below is the
 *    device header's own name, and not one is retyped;
 *  - RP2040-E12 is gone: the read-back adjustment that made READ_ADDR and
 *    WRITE_ADDR lie during a wrapping or non-incrementing sequence is
 *    disabled for exactly those transfers now. Progress is still read
 *    from TRANS_COUNT here, because a count is what a run's accounting is
 *    in - one read, and no arithmetic against a base address;
 *  - RP2040-E13 is gone too, and replaced: the ABORT register may now be
 *    polled to completion (12.6.8.3), which is what abort() below does
 *    instead of waiting on BUSY alone. But RP2350-E5 arrives with it -
 *    see the abort verb;
 *  - the DREQ table has not one row in the RP2040's place (rp2350/
 *    dma_engine.hpp holds it).
 *
 * The two errata of this chapter, both live on stepping A2:
 *  - RP2350-E5, aborting against CHAIN_TO: an aborted channel may fire
 *    its CHAIN_TO, and may itself be re-triggered on the last cycle of
 *    the abort and then complete immediately - raising its interrupt and
 *    its chain again. The datasheet's own sequence is the workaround and
 *    it is what Dma::abort() does: EN cleared and CHAIN_TO pointed at the
 *    channel itself (which is how this chapter spells "chain to nobody")
 *    on every channel of the abort, then the CHAN_ABORT write, then the
 *    poll. DmaChannel<ch>::abort() adds what a single channel knows: its
 *    routes come off all four lines first and go back afterwards, so
 *    nothing the abort raises reaches a handler.
 *  - RP2350-E8, CHAIN_TO against a zero-length transfer: a channel
 *    triggered with a count of zero completes with no bus access, and its
 *    CHAIN_TO then fires only by accident. There is no way to reach it
 *    from this file: a zero count is refused by dma_transfer_valid, by
 *    set_count and by every verb that starts a channel, so no sequence
 *    this driver can start has length zero.
 *
 * Security, and why there is no write verb for it (12.6.6). Channels,
 * lines, the timers and the sniffer each carry a security level, and the
 * MPU filters both masters' addresses against eight regions. At reset
 * every channel, line, timer and the sniffer are SP - secure and
 * privileged - and the MPU's global level is the lowest, so a program
 * that runs entirely Secure and Privileged (which is what brio runs on
 * this chip: the bootrom hands over in that state and no stratum leaves
 * it) is never refused by any of it. What this file offers is therefore
 * the read side alone - what the levels are, and whether a channel's
 * assignment has locked - because a level written low cannot be written
 * back except through the block's reset, and because nothing here has a
 * second security domain to hand a channel to. Note one automatic
 * effect a program should know about: a successful write to a channel's
 * control registers locks that channel's SECCFG register (12.6.6.1), so
 * after the first prepare() or load() the assignment is read-only until
 * Dma::init() cycles the block.
 *
 * Two cores. The controller is one; a channel belongs to the core whose
 * kernel hosts the transport that armed it, and it reports on the line
 * that core enabled. The convention of this stratum, with four lines to
 * spend: line 0 is core 0's and line 1 is core 1's, as on the RP2040,
 * and lines 2 and 3 are spare - a second line a core may take for a
 * channel whose completion it wants served apart from the rest. Which is
 * why every engine and every channel verb that routes takes the line as
 * a parameter and enables it in the calling core's interrupt controller.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <atomic>
#include <optional>
#include <span>

#include "kernel/shared.hpp"
#include "rp2350/device.hpp"

#include "rp2350/core.hpp"
#include "rp2350/dma_engine.hpp"
#include "rp2350/resets.hpp"
#include "util/dma_owner.hpp"
#include "util/vector_need.hpp"

namespace brio {

// ---- the vocabulary ------------------------------------------------------------

inline constexpr uint8_t dma_channel_count = 16;

/// The four system interrupt lines (12.6.5).
inline constexpr uint8_t dma_line_count = 4;

/// The four pacing timers (12.6.8.1).
inline constexpr uint8_t dma_timer_count = 4;

/// CTRL.DATA_SIZE: reads and writes are the same width.
enum class DmaSize : uint8_t { byte = 0, half = 1, word = 2 };

template <typename Elem>
constexpr DmaSize dma_size_of() {
    static_assert(sizeof(Elem) == 1 || sizeof(Elem) == 2 || sizeof(Elem) == 4,
                  "a DMA element is one bus access wide: 1, 2 or 4 bytes");
    return sizeof(Elem) == 1 ? DmaSize::byte : sizeof(Elem) == 2 ? DmaSize::half : DmaSize::word;
}

constexpr uint8_t dma_size_bytes(DmaSize s) { return static_cast<uint8_t>(1u << static_cast<uint8_t>(s)); }

/**
 * How an address moves after each transfer: the INCR and INCR_REV pair of
 * one side as ONE value, because the four combinations are four distinct
 * behaviours and none of them is "both bits happen to be set".
 */
enum class DmaStep : uint8_t {
    fixed = 0,           ///< INCR 0, REV 0: every access at the same address (a peripheral FIFO)
    forward = 1,         ///< INCR 1, REV 0: + the transfer size
    backward = 2,        ///< INCR 1, REV 1: - the transfer size
    forward_by_two = 3,  ///< INCR 0, REV 1: + twice the transfer size, skipping alternate cells
};

constexpr bool dma_step_increments(DmaStep s) {
    return s == DmaStep::forward || s == DmaStep::backward;
}
constexpr bool dma_step_reversed(DmaStep s) {
    return s == DmaStep::backward || s == DmaStep::forward_by_two;
}

/// TRANS_COUNT.MODE, the top four bits of the count register (12.6.2.2.1).
/// Every other value of the field is reserved.
enum class DmaCountMode : uint8_t {
    normal = DMA_CH0_TRANS_COUNT_MODE_VALUE_NORMAL,
    /// The channel re-triggers itself at zero: the count reloads and the
    /// addresses carry on. The completion interrupt and the CHAIN_TO still
    /// happen, which is what makes a ring buffer with periodic interrupts.
    trigger_self = DMA_CH0_TRANS_COUNT_MODE_VALUE_TRIGGER_SELF,
    /// The count never decrements: an endless sequence that triggers no
    /// other channel and raises no interrupt, ended by an abort alone.
    endless = DMA_CH0_TRANS_COUNT_MODE_VALUE_ENDLESS,
};

constexpr bool dma_count_mode_valid(DmaCountMode m) {
    return m == DmaCountMode::normal || m == DmaCountMode::trigger_self ||
           m == DmaCountMode::endless;
}

/// The longest sequence this chip counts: 2^28 - 1, the four most
/// significant bits of TRANS_COUNT being the mode.
inline constexpr uint32_t dma_count_max = DMA_CH0_TRANS_COUNT_COUNT_BITS;

/// "Chain to nobody": CHAIN_TO set to the channel's own index (12.6.3.2).
inline constexpr uint8_t dma_no_chain = 0xFFu;

/// Everything of CTRL but EN and the status bits.
struct DmaChannelConfig {
    DmaSize size = DmaSize::byte;
    DmaStep read_step = DmaStep::forward;   ///< the source is a buffer by default
    DmaStep write_step = DmaStep::forward;
    uint8_t ring_bits = 0;           ///< RING_SIZE: 0 = no wrap, n = wrap at 2^n bytes (1..15)
    bool ring_on_write = false;      ///< RING_SEL: the wrap applies to the write side
    Dreq treq = Dreq::permanent;
    uint8_t chain_to = dma_no_chain; ///< another channel to trigger at completion
    bool high_priority = false;      ///< HIGH_PRIORITY: served before normal channels
    bool byte_swap = false;          ///< BSWAP: reverse the bytes of each half-word or word
    bool sniff = false;              ///< SNIFF_EN: the sniffer sees this channel's data
    bool irq_quiet = false;          ///< IRQ_QUIET: an interrupt on a null trigger only
};

constexpr bool dma_channel_config_valid(const DmaChannelConfig& c, uint8_t ch) {
    if (c.ring_bits > 15u) {
        return false;
    }
    if (c.chain_to != dma_no_chain && (c.chain_to >= dma_channel_count || c.chain_to == ch)) {
        return false;
    }
    return true;
}

/// CTRL's word for a channel, EN as asked.
constexpr uint32_t dma_ctrl_word(const DmaChannelConfig& c, uint8_t ch, bool enable) {
    const uint8_t chain = c.chain_to == dma_no_chain ? ch : c.chain_to;
    uint32_t v = static_cast<uint32_t>(c.size) << DMA_CH0_CTRL_TRIG_DATA_SIZE_LSB;
    if (dma_step_increments(c.read_step)) { v |= DMA_CH0_CTRL_TRIG_INCR_READ_BITS; }
    if (dma_step_reversed(c.read_step)) { v |= DMA_CH0_CTRL_TRIG_INCR_READ_REV_BITS; }
    if (dma_step_increments(c.write_step)) { v |= DMA_CH0_CTRL_TRIG_INCR_WRITE_BITS; }
    if (dma_step_reversed(c.write_step)) { v |= DMA_CH0_CTRL_TRIG_INCR_WRITE_REV_BITS; }
    v |= static_cast<uint32_t>(c.ring_bits) << DMA_CH0_CTRL_TRIG_RING_SIZE_LSB;
    if (c.ring_on_write) { v |= DMA_CH0_CTRL_TRIG_RING_SEL_BITS; }
    v |= static_cast<uint32_t>(chain) << DMA_CH0_CTRL_TRIG_CHAIN_TO_LSB;
    v |= static_cast<uint32_t>(c.treq) << DMA_CH0_CTRL_TRIG_TREQ_SEL_LSB;
    if (c.high_priority) { v |= DMA_CH0_CTRL_TRIG_HIGH_PRIORITY_BITS; }
    if (c.byte_swap) { v |= DMA_CH0_CTRL_TRIG_BSWAP_BITS; }
    if (c.sniff) { v |= DMA_CH0_CTRL_TRIG_SNIFF_EN_BITS; }
    if (c.irq_quiet) { v |= DMA_CH0_CTRL_TRIG_IRQ_QUIET_BITS; }
    if (enable) { v |= DMA_CH0_CTRL_TRIG_EN_BITS; }
    return v;
}

/// TRANS_COUNT's word: the mode in the top nibble, the count below it.
constexpr uint32_t dma_count_word(uint32_t count, DmaCountMode mode) {
    return (static_cast<uint32_t>(mode) << DMA_CH0_TRANS_COUNT_MODE_LSB) |
           (count & DMA_CH0_TRANS_COUNT_COUNT_BITS);
}

/// One transfer sequence: both ends, the count in ITEMS, the count mode,
/// the config.
struct DmaTransfer {
    const volatile void* read = nullptr;
    volatile void* write = nullptr;
    uint32_t count = 0;
    DmaCountMode mode = DmaCountMode::normal;
    DmaChannelConfig config{};
};

constexpr bool dma_aligned(const volatile void* p, DmaSize s) {
    return (reinterpret_cast<uintptr_t>(p) & (dma_size_bytes(s) - 1u)) == 0u;
}

/**
 * Both ends present and aligned to the size (12.6.2.1.1: the DMA does not
 * enforce alignment and the result of an unaligned access is
 * unspecified), a count within the 28 bits the mode leaves and NOT ZERO -
 * which is also erratum RP2350-E8 answered, since a zero-length sequence
 * is the one case whose CHAIN_TO the silicon gets wrong - and a legal
 * config and mode.
 */
constexpr bool dma_transfer_valid(const DmaTransfer& t, uint8_t ch) {
    return t.read != nullptr && t.write != nullptr && t.count != 0u && t.count <= dma_count_max &&
           dma_count_mode_valid(t.mode) && dma_aligned(t.read, t.config.size) &&
           dma_aligned(t.write, t.config.size) && dma_channel_config_valid(t.config, ch);
}

/// CTRL's error bits.
struct DmaError {
    static constexpr uint32_t ahb = DMA_CH0_CTRL_TRIG_AHB_ERROR_BITS;
    static constexpr uint32_t read = DMA_CH0_CTRL_TRIG_READ_ERROR_BITS;
    static constexpr uint32_t write = DMA_CH0_CTRL_TRIG_WRITE_ERROR_BITS;
    static constexpr uint32_t all = ahb | read | write;
};

struct DmaProgress {
    uint32_t remaining = 0;
    uint32_t done = 0;
};

/// The four security levels of 12.6.6, ordered sp > su > nsp > nsu, as
/// the S and P bits spell them.
enum class DmaSecurity : uint8_t {
    nsu = 0,  ///< non-secure, unprivileged
    nsp = 1,  ///< non-secure, privileged
    su = 2,   ///< secure, unprivileged
    sp = 3,   ///< secure and privileged - what every resource is at reset
};

/// The three debug fill levels of 12.6.8.4.
struct DmaFifoLevels {
    uint8_t read_address = 0;
    uint8_t write_address = 0;
    uint8_t transfer_data = 0;
};

// ---- the block -------------------------------------------------------------------

static_assert(offsetof(DMA_Type, CH1_READ_ADDR) == offsetof(DMA_Type, CH0_READ_ADDR) + 0x40u,
              "a channel's four registers and their aliases are sixteen words");
static_assert(offsetof(DMA_Type, CH0_AL1_CTRL) == offsetof(DMA_Type, CH0_READ_ADDR) + 0x10u);
static_assert(DMA_INTE1_OFFSET - DMA_INTE0_OFFSET == 0x10u &&
                  DMA_INTE3_OFFSET - DMA_INTE0_OFFSET == 0x30u,
              "the four interrupt banks are four words apart with one reserved between them");

struct Dma {
    Dma() = delete;

    /// The block out of the reset controller: every channel at its reset
    /// state, every enable clear, every security assignment back at SP
    /// with its lock dropped. Once per program, before any channel - a
    /// channel at work when it is called stops. A setup verb; false when
    /// the block did not report ready within the reset controller's
    /// bounded wait.
    static bool init() { return Resets::cycle(ResetBlock::dma); }
    static bool released() { return Resets::released(ResetBlock::dma); }

    /// How many channels the silicon says it has (N_CHANNELS).
    static uint8_t channels() {
        return static_cast<uint8_t>(DMA->N_CHANNELS & DMA_N_CHANNELS_BITS);
    }

    /// The raw interrupt status, one bit per channel: set at every
    /// completion (or null trigger under IRQ_QUIET, or bus error),
    /// whatever the lines' enables; cleared by writing one.
    static uint32_t raw() { return DMA->INTR; }
    static void clear_raw(uint32_t mask) { DMA->INTR = mask; }

    /// Start several channels at once (MULTI_CHAN_TRIGGER): the ones
    /// prepared, enabled and not running.
    static void trigger(uint32_t mask) { DMA->MULTI_CHAN_TRIGGER = mask; }

    /// The raw abort of several channels (CHAN_ABORT), WITHOUT erratum
    /// RP2350-E5's preparation: abort() is the verb with it.
    static void abort_raw(uint32_t mask) { DMA->CHAN_ABORT = mask; }

    /// The channels whose abort has not yet flushed its in-flight
    /// transfers: 12.6.8.3's poll, which the RP2040 did not have.
    static uint32_t abort_pending() { return DMA->CHAN_ABORT; }

    /**
     * End several channels early, 12.6.8.3's sequence with erratum
     * RP2350-E5 in it: on every channel of `mask` the EN bit is cleared
     * and CHAIN_TO is pointed at the channel itself (the erratum's
     * workaround - an abort may otherwise fire a chain, and a chained
     * channel may re-trigger the one being aborted), then CHAN_ABORT is
     * written and polled to zero, then the raw status and the four
     * lines' pending bits of those channels are cleared.
     *
     * The whole chain at once is what this verb is for: 12.6.8.3's
     * closing advice is to abort every channel involved in a chain
     * together, and a mask is how that is said. False when the abort did
     * not flush within the bounded wait (100 000 polls).
     *
     * The error flags are deliberately left standing: the read-modify-
     * write below masks them out of the value it stores, so a bus error
     * a caller has not read yet survives its own abort.
     */
    static bool abort(uint32_t mask) {
        for (uint8_t ch = 0; ch < dma_channel_count; ++ch) {
            if ((mask & (1u << ch)) == 0u) {
                continue;
            }
            volatile uint32_t& ctrl = channel_ctrl(ch);
            uint32_t v = ctrl;
            v &= ~(DMA_CH0_CTRL_TRIG_EN_BITS | DMA_CH0_CTRL_TRIG_CHAIN_TO_BITS | DmaError::all);
            v |= static_cast<uint32_t>(ch) << DMA_CH0_CTRL_TRIG_CHAIN_TO_LSB;
            ctrl = v;
        }
        abort_raw(mask);
        bool settled = false;
        for (uint32_t spins = 100'000u; spins != 0u; --spins) {
            if ((abort_pending() & mask) == 0u) {
                settled = true;
                break;
            }
        }
        clear_raw(mask);
        for (uint8_t line = 0; line < dma_line_count; ++line) {
            status(line) = mask;
        }
        return settled;
    }

    /// The debug fill levels of the three internal FIFOs (12.6.8.4).
    static DmaFifoLevels fifo_levels() {
        const uint32_t v = DMA->FIFO_LEVELS;
        return DmaFifoLevels{
            static_cast<uint8_t>((v & DMA_FIFO_LEVELS_RAF_LVL_BITS) >> DMA_FIFO_LEVELS_RAF_LVL_LSB),
            static_cast<uint8_t>((v & DMA_FIFO_LEVELS_WAF_LVL_BITS) >> DMA_FIFO_LEVELS_WAF_LVL_LSB),
            static_cast<uint8_t>((v & DMA_FIFO_LEVELS_TDF_LVL_BITS) >> DMA_FIFO_LEVELS_TDF_LVL_LSB)};
    }

    // ---- the security assignment, read back (12.6.6) ---------------------

    /// What level a channel's bus accesses carry, and the minimum level
    /// needed to touch its registers.
    static DmaSecurity channel_security(uint8_t ch) {
        return static_cast<DmaSecurity>(seccfg_channel(ch) &
                                        (DMA_SECCFG_CH0_S_BITS | DMA_SECCFG_CH0_P_BITS));
    }
    /// Whether that assignment is frozen until the block's next reset -
    /// which a successful write to the channel's control registers does
    /// by itself (12.6.6.1).
    static bool channel_security_locked(uint8_t ch) {
        return (seccfg_channel(ch) & DMA_SECCFG_CH0_LOCK_BITS) != 0u;
    }
    /// The level of one interrupt line (12.6.6.2): a channel above it is
    /// invisible in that line's registers and cannot assert it.
    static DmaSecurity line_security(uint8_t line) {
        return static_cast<DmaSecurity>(seccfg_line(line) &
                                        (DMA_SECCFG_IRQ0_S_BITS | DMA_SECCFG_IRQ0_P_BITS));
    }
    /// The sniffer's level: the highest channel level it can observe.
    static DmaSecurity sniffer_security() {
        const uint32_t v = DMA->SECCFG_MISC;
        return level_of((v & DMA_SECCFG_MISC_SNIFF_S_BITS) != 0u,
                        (v & DMA_SECCFG_MISC_SNIFF_P_BITS) != 0u);
    }
    /// A pacing timer's level: the minimum a channel needs to observe its
    /// request, and the minimum a bus access needs to configure it.
    static DmaSecurity timer_security(uint8_t timer) {
        const uint32_t v = DMA->SECCFG_MISC;
        const uint8_t shift = static_cast<uint8_t>(2u * timer);
        return level_of((v & (DMA_SECCFG_MISC_TIMER0_S_BITS << shift)) != 0u,
                        (v & (DMA_SECCFG_MISC_TIMER0_P_BITS << shift)) != 0u);
    }

    /// One channel's CTRL through the NON-trigger alias, by index: what a
    /// verb over a mask needs and a template parameter cannot give.
    static volatile uint32_t& channel_ctrl(uint8_t ch) {
        return reg_at(DMA_BASE, DMA_CH0_AL1_CTRL_OFFSET + 0x40u * ch);
    }
    /// INTEn / INTFn / INTSn by line: the four banks are 0x10 apart.
    static volatile uint32_t& enables(uint8_t line) {
        return reg_at(DMA_BASE, DMA_INTE0_OFFSET + 0x10u * line);
    }
    static volatile uint32_t& force_bits(uint8_t line) {
        return reg_at(DMA_BASE, DMA_INTF0_OFFSET + 0x10u * line);
    }
    static volatile uint32_t& status(uint8_t line) {
        return reg_at(DMA_BASE, DMA_INTS0_OFFSET + 0x10u * line);
    }

private:
    static constexpr DmaSecurity level_of(bool s, bool p) {
        return static_cast<DmaSecurity>((s ? 2u : 0u) | (p ? 1u : 0u));
    }
    static uint32_t seccfg_channel(uint8_t ch) {
        return reg_at(DMA_BASE, DMA_SECCFG_CH0_OFFSET + 4u * ch);
    }
    static uint32_t seccfg_line(uint8_t line) {
        return reg_at(DMA_BASE, DMA_SECCFG_IRQ0_OFFSET + 4u * line);
    }
};

/// One of the four system interrupt lines.
template <uint8_t line>
struct DmaLine {
    static_assert(line < dma_line_count, "the RP2350 DMA has four interrupt lines, 0 to 3");
    DmaLine() = delete;

    static constexpr IRQn_Type irq() {
        return static_cast<IRQn_Type>(static_cast<int>(DMA_IRQ_0_IRQn) + line);
    }

    /// The channels routed to this line (INTEn).
    static uint32_t routed() { return Dma::enables(line); }
    /// The masked status (INTSn): routed AND raised; cleared by writing one.
    static uint32_t pending() { return Dma::status(line); }
    static void clear(uint32_t mask) { Dma::status(line) = mask; }
    /// The force bits (INTFn): a channel's interrupt asserted by software.
    static void force(uint32_t mask, bool on) {
        if (on) { hw_set(Dma::force_bits(line), mask); } else { hw_clear(Dma::force_bits(line), mask); }
    }

    /// The line in the calling core's interrupt controller.
    static void enable() {
        [[maybe_unused]] static constexpr NeedsVector<static_cast<uint32_t>(irq())>
            vector_need{};   // util/vector_need.hpp
        Irq::enable(irq());
    }
    static void disable() { Irq::disable(irq()); }
};

/// One channel, 0..15.
template <uint8_t ch>
class DmaChannel {
    static_assert(ch < dma_channel_count, "the RP2350 DMA has channels 0..15");

public:
    DmaChannel() = delete;

    static constexpr uint8_t number = ch;
    static constexpr uint32_t bit = 1u << ch;

    // The sixteen words: alias 0 at +0 (READ, WRITE, COUNT, CTRL_TRIG),
    // alias 1 at +0x10 (CTRL, READ, WRITE, COUNT_TRIG), alias 2 at +0x20
    // (CTRL, COUNT, READ, WRITE_TRIG), alias 3 at +0x30 (CTRL, WRITE,
    // COUNT, READ_TRIG).
    static volatile uint32_t& read_addr() { return word(0); }
    static volatile uint32_t& write_addr() { return word(1); }
    static volatile uint32_t& trans_count() { return word(2); }
    static volatile uint32_t& ctrl_trig() { return word(3); }
    static volatile uint32_t& ctrl() { return word(4); }              ///< alias 1: no trigger
    static volatile uint32_t& trans_count_trig() { return word(7); }
    static volatile uint32_t& write_addr_trig() { return word(11); }
    static volatile uint32_t& read_addr_trig() { return word(15); }

    static bool enabled() { return (ctrl() & DMA_CH0_CTRL_TRIG_EN_BITS) != 0u; }
    /// Transfers in progress or in flight (CTRL.BUSY).
    static bool busy() { return (ctrl() & DMA_CH0_CTRL_TRIG_BUSY_BITS) != 0u; }

    /// EN on or off through the non-trigger alias: off pauses a running
    /// channel (12.6.8.3), it does not end it - and BUSY stays up while
    /// it is paused.
    static void enable(bool on) {
        if (on) { hw_set(ctrl(), DMA_CH0_CTRL_TRIG_EN_BITS); }
        else { hw_clear(ctrl(), DMA_CH0_CTRL_TRIG_EN_BITS); }
    }

    /// CTRL's fields but EN, which is kept as it stands. Refused while
    /// busy, and for a config the chapter forbids.
    static bool configure(const DmaChannelConfig& c) {
        if (busy() || !dma_channel_config_valid(c, ch)) {
            return false;
        }
        ctrl() = dma_ctrl_word(c, ch, enabled());
        return true;
    }

    static bool set_read(const volatile void* address) {
        if (busy()) { return false; }
        read_addr() = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(address));
        return true;
    }
    static bool set_write(volatile void* address) {
        if (busy()) { return false; }
        write_addr() = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(address));
        return true;
    }
    /// The count and the mode of the NEXT sequence (12.6.2.2).
    static bool set_count(uint32_t count, DmaCountMode mode = DmaCountMode::normal) {
        if (busy() || count == 0u || count > dma_count_max || !dma_count_mode_valid(mode)) {
            return false;
        }
        trans_count() = dma_count_word(count, mode);
        return true;
    }

    /// Program the whole transfer without starting it: the four
    /// registers through non-trigger aliases, EN set, the errors and
    /// the raw status cleared. trigger() or a chain starts it.
    static bool prepare(const DmaTransfer& t) {
        if (busy() || !dma_transfer_valid(t, ch)) {
            return false;
        }
        clear_errors();
        Dma::clear_raw(bit);
        read_addr() = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(t.read));
        write_addr() = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(t.write));
        trans_count() = dma_count_word(t.count, t.mode);
        ctrl() = dma_ctrl_word(t.config, ch, true);
        return true;
    }

    /// Program the whole transfer and start it: the three registers,
    /// then CTRL through its trigger alias. False, and nothing written,
    /// for a BUSY channel or a transfer dma_transfer_valid refuses (an
    /// end missing or misaligned, a count of zero or past 28 bits, an
    /// illegal mode or config). The two ends belong to the transfer until
    /// busy() reads false.
    static bool load(const DmaTransfer& t) {
        if (busy() || !dma_transfer_valid(t, ch)) {
            return false;
        }
        clear_errors();
        Dma::clear_raw(bit);
        read_addr() = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(t.read));
        write_addr() = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(t.write));
        trans_count() = dma_count_word(t.count, t.mode);
        ctrl_trig() = dma_ctrl_word(t.config, ch, true);
        return true;
    }

    /// Start a prepared channel (MULTI_CHAN_TRIGGER's bit).
    static void trigger() { Dma::trigger(bit); }

    /// A null trigger: zero into the trigger alias starts nothing and,
    /// under IRQ_QUIET, is what raises the channel's interrupt - the end
    /// of a control-block chain (12.6.3.3).
    static void null_trigger() { ctrl_trig() = 0; }

    /// Transfers remaining in the current sequence, live - without the
    /// mode, which shares the register's top nibble here.
    static uint32_t count() { return trans_count() & DMA_CH0_TRANS_COUNT_COUNT_BITS; }

    /// What the count register does when it reaches zero (12.6.2.2.1).
    static DmaCountMode mode() {
        return static_cast<DmaCountMode>((trans_count() & DMA_CH0_TRANS_COUNT_MODE_BITS) >>
                                         DMA_CH0_TRANS_COUNT_MODE_LSB);
    }

    static DmaProgress progress(uint32_t programmed) {
        const uint32_t remaining = count();
        return DmaProgress{remaining, remaining > programmed ? 0u : programmed - remaining};
    }

    /// CTRL's error bits: AHB_ERROR (the read-only OR of the two) with
    /// READ_ERROR and WRITE_ERROR; a bus error halts the channel and
    /// raises its interrupt, and the channel refuses to restart until
    /// they are cleared (12.6.7.2).
    static uint32_t errors() { return ctrl() & DmaError::all; }
    static void clear_errors() { hw_set(ctrl(), DmaError::read | DmaError::write); }

    /// The raw status bit (INTR) and its clear.
    static bool raised() { return (Dma::raw() & bit) != 0u; }
    static void clear_raised() { Dma::clear_raw(bit); }

    /// Route the channel's interrupt to `line`, or take it off it.
    static void route(uint8_t line, bool on) {
        if (on) { hw_set(Dma::enables(line), bit); } else { hw_clear(Dma::enables(line), bit); }
    }
    static bool routed(uint8_t line) { return (Dma::enables(line) & bit) != 0u; }
    /// Pending on `line`: routed there and raised; cleared by writing one
    /// (which clears the raw bit too).
    static bool pending(uint8_t line) { return (Dma::status(line) & bit) != 0u; }
    static void clear_pending(uint8_t line) { Dma::status(line) = bit; }

    /**
     * End the sequence early, erratum RP2350-E5's way: the routes to all
     * four lines lifted so nothing the abort raises reaches a handler,
     * Dma::abort() (EN and the chain cleared, CHAN_ABORT written and
     * polled to zero - 12.6.8.3's own recovery, which the RP2040 could
     * not do), the routes restored. False when the abort did not flush
     * or BUSY is still up.
     *
     * A channel in a chain wants Dma::abort() over the whole chain's mask
     * instead: this verb knows one channel, and the erratum's other half
     * is the chainee re-triggering it.
     *
     * Out of line and cold, with stop(): a fault's or a bring-up's
     * path, never a block's, which a flattened hot body
     * (util/placement.hpp) would otherwise carry inline. A transport's path
     * that placed itself in SRAM takes the *_inline form of this verb and
     * of those above it, the same stores inline in the caller, because an
     * out-of-line one would be a fetch from the flash. Each pair is one body
     * written twice on purpose: a body the out-of-line verb called would move
     * where the compiler emits this file's other verbs in every image, placed
     * or not (the gate's census).
     */
    [[gnu::noinline, gnu::cold]] static bool abort() {
        uint32_t was_routed = 0;
        for (uint8_t line = 0; line < dma_line_count; ++line) {
            if (routed(line)) {
                was_routed |= 1u << line;
                route(line, false);
            }
        }
        const bool settled = Dma::abort(bit);
        for (uint8_t line = 0; line < dma_line_count; ++line) {
            if ((was_routed & (1u << line)) != 0u) {
                route(line, true);
            }
        }
        return settled && !busy();
    }

    [[gnu::always_inline]] static bool abort_inline() {
        uint32_t was_routed = 0;
        for (uint8_t line = 0; line < dma_line_count; ++line) {
            if (routed(line)) {
                was_routed |= 1u << line;
                route(line, false);
            }
        }
        const bool settled = Dma::abort(bit);
        for (uint8_t line = 0; line < dma_line_count; ++line) {
            if ((was_routed & (1u << line)) != 0u) {
                route(line, true);
            }
        }
        return settled && !busy();
    }

    /// Everything of the channel's back to nothing: aborted, disabled,
    /// off every line, the errors and the status cleared.
    [[gnu::noinline, gnu::cold]] static void stop() {
        (void)abort();
        for (uint8_t line = 0; line < dma_line_count; ++line) {
            route(line, false);
        }
        ctrl() = 0;
        clear_errors();
        Dma::clear_raw(bit);
    }

    [[gnu::always_inline]] static void stop_inline() {
        (void)abort_inline();
        for (uint8_t line = 0; line < dma_line_count; ++line) {
            route(line, false);
        }
        ctrl() = 0;
        clear_errors();
        Dma::clear_raw(bit);
    }

    /// The request credits the channel holds (DBG_CTDREQ), and their
    /// clear: the credits outlive a sequence. A peripheral keeps pulsing
    /// while the channel sits completed, and a full FIFO that overflowed
    /// meanwhile has pulsed more than it holds - the next sequence would
    /// spend those credits reading an empty FIFO. A level request like
    /// the PL011's re-pulses for every byte still waiting, so clearing
    /// the count before a new sequence loses nothing.
    static uint32_t debug_credits() {
        return reg_at(DMA_BASE, DMA_CH0_DBG_CTDREQ_OFFSET + 0x40u * ch) &
               DMA_CH0_DBG_CTDREQ_BITS;
    }
    static void clear_credits() { reg_at(DMA_BASE, DMA_CH0_DBG_CTDREQ_OFFSET + 0x40u * ch) = 0; }
    /// The value TRANS_COUNT reloads from at every trigger (DBG_TCR).
    static uint32_t debug_reload() { return reg_at(DMA_BASE, DMA_CH0_DBG_TCR_OFFSET + 0x40u * ch); }

    /// This channel's security assignment, read back (12.6.6.1). A write
    /// to the registers above locks it until the block's next reset.
    static DmaSecurity security() { return Dma::channel_security(ch); }
    static bool security_locked() { return Dma::channel_security_locked(ch); }

private:
    static volatile uint32_t& word(uint8_t i) { return *(&DMA->CH0_READ_ADDR + 16u * ch + i); }
};

// ---- the pacing timers (12.6.8.1) --------------------------------------------------

/// A request every Y / X cycles of clk_sys, at most one a cycle; X = 0
/// requests nothing.
template <uint8_t n>
struct DmaTimer {
    static_assert(n < dma_timer_count, "the RP2350 DMA has four pacing timers, 0 to 3");
    DmaTimer() = delete;

    static constexpr Dreq dreq() {
        return n == 0 ? Dreq::timer0 : n == 1 ? Dreq::timer1 : n == 2 ? Dreq::timer2 : Dreq::timer3;
    }
    static void set(uint16_t x, uint16_t y) {
        reg() = (static_cast<uint32_t>(x) << DMA_TIMER0_X_LSB) | y;
    }
    static void stop() { reg() = 0; }

    static uint16_t numerator() {
        return static_cast<uint16_t>((reg() & DMA_TIMER0_X_BITS) >> DMA_TIMER0_X_LSB);
    }
    static uint16_t denominator() { return static_cast<uint16_t>(reg() & DMA_TIMER0_Y_BITS); }

    /// The minimum channel level that may observe this timer's request,
    /// and the minimum bus level that may write it (SECCFG_MISC).
    static DmaSecurity security() { return Dma::timer_security(n); }

private:
    /// Reached by address and not as `DMA->TIMER0 + n`, because on this
    /// chip TIMER0 is also the device header's macro for the first system
    /// timer's instance pointer, and a member named after a macro is not
    /// a member at all.
    static volatile uint32_t& reg() { return reg_at(DMA_BASE, DMA_TIMER0_OFFSET + 4u * n); }
};

// ---- the sniffer (12.6.8.2) ----------------------------------------------------------

/// What the sniffer computes over the data of one channel.
enum class DmaSniffCalc : uint8_t {
    crc32 = DMA_SNIFF_CTRL_CALC_VALUE_CRC32,               ///< 0x04C11DB7, most significant bit first
    crc32_reversed = DMA_SNIFF_CTRL_CALC_VALUE_CRC32R,     ///< the same, bit-reversed data
    crc16 = DMA_SNIFF_CTRL_CALC_VALUE_CRC16,               ///< CRC-16-CCITT (0x1021), MSB first
    crc16_reversed = DMA_SNIFF_CTRL_CALC_VALUE_CRC16R,
    even_parity = DMA_SNIFF_CTRL_CALC_VALUE_EVEN,
    sum = DMA_SNIFF_CTRL_CALC_VALUE_SUM,                   ///< a 32-bit accumulator
};

struct DmaSniffConfig {
    DmaSniffCalc calc = DmaSniffCalc::sum;
    bool byte_swap = false;      ///< BSWAP: each sniffed DATA word's bytes reversed before the checksum (memory order without it)
    bool out_reverse = false;    ///< OUT_REV: the result bit-reversed
    bool out_invert = false;     ///< OUT_INV: the result inverted
};

/// The passive checksum over one channel's data: the channel's config
/// must say `sniff`, and only one channel is sniffed at a time.
struct DmaSniffer {
    DmaSniffer() = delete;

    static void start(uint8_t channel, const DmaSniffConfig& c, uint32_t seed = 0) {
        uint32_t v = DMA_SNIFF_CTRL_EN_BITS |
                     (static_cast<uint32_t>(channel) << DMA_SNIFF_CTRL_DMACH_LSB) |
                     (static_cast<uint32_t>(c.calc) << DMA_SNIFF_CTRL_CALC_LSB);
        if (c.byte_swap) { v |= DMA_SNIFF_CTRL_BSWAP_BITS; }
        if (c.out_reverse) { v |= DMA_SNIFF_CTRL_OUT_REV_BITS; }
        if (c.out_invert) { v |= DMA_SNIFF_CTRL_OUT_INV_BITS; }
        DMA->SNIFF_DATA = seed;
        DMA->SNIFF_CTRL = v;
    }
    static uint32_t result() { return DMA->SNIFF_DATA; }
    static void stop() { DMA->SNIFF_CTRL = 0; }

    /// The highest channel level the sniffer may observe (SECCFG_MISC).
    static DmaSecurity security() { return Dma::sniffer_security(); }
};

// ---- the memory protection unit (12.6.6.3), read-only ---------------------------------

/// One region's setting as the two registers hold it: the bounds are
/// 32-byte granular (the 27 most significant bits of each address), and a
/// region matches an address between them inclusive.
struct DmaMpuRegion {
    uint32_t base = 0;
    uint32_t limit = 0;
    DmaSecurity level = DmaSecurity::nsu;
    bool enabled = false;
};

/**
 * The eight-region filter in front of both masters. Read-only here, and
 * the reason is in this file's opening: every brio program on this chip
 * runs Secure and Privileged, and the reset state - a global level of NSU
 * with every region disabled - refuses it nothing. The write side is born
 * with the first program that gives a channel to another security domain.
 */
struct DmaMpu {
    DmaMpu() = delete;

    static constexpr uint8_t regions = 8;

    /// The level required where no region matches (MPU_CTRL).
    static DmaSecurity global_level() {
        const uint32_t v = DMA->MPU_CTRL;
        return static_cast<DmaSecurity>(((v & DMA_MPU_CTRL_S_BITS) != 0u ? 2u : 0u) |
                                        ((v & DMA_MPU_CTRL_P_BITS) != 0u ? 1u : 0u));
    }
    /// Whether a non-secure read of the region addresses is hidden.
    static bool hides_addresses() { return (DMA->MPU_CTRL & DMA_MPU_CTRL_NS_HIDE_ADDR_BITS) != 0u; }

    static DmaMpuRegion region(uint8_t n) {
        const uint32_t bar = reg_at(DMA_BASE, DMA_MPU_BAR0_OFFSET + 8u * n);
        const uint32_t lar = reg_at(DMA_BASE, DMA_MPU_LAR0_OFFSET + 8u * n);
        return DmaMpuRegion{bar & DMA_MPU_BAR0_ADDR_BITS, lar & DMA_MPU_LAR0_ADDR_BITS,
                            static_cast<DmaSecurity>(((lar & DMA_MPU_LAR0_S_BITS) != 0u ? 2u : 0u) |
                                                     ((lar & DMA_MPU_LAR0_P_BITS) != 0u ? 1u : 0u)),
                            (lar & DMA_MPU_LAR0_EN_BITS) != 0u};
    }
};

// ---- the engines ---------------------------------------------------------------------
//
// Two moments, written from this controller's own offer (12.6.2, 12.6.3.1).
//
// arm() is the binding. The channel is put away (the abort with E5's
// preparation, the routes off, CTRL zero), the peripheral side's address
// written - a FIFO's address never moves, and 12.6.2.1 says an address
// that is not reprogrammed is the next sequence's start, so it is written
// once - CTRL written through its non-trigger alias with everything that
// is constant for the binding (the request, the priority, CHAIN_TO at the
// channel itself, what the channel reports, EN), the route to the line set
// and the line enabled.
//
// A block writes what changes: the count and the memory side's address,
// in the tuple 12.6.3.1 names for that direction - (TRANS_COUNT,
// READ_ADDR_TRIG) to gather a run into a peripheral, (WRITE_ADDR,
// TRANS_COUNT_TRIG) to scatter a peripheral into a run - so the second
// store is the trigger. Two stores a block. CTRL is a third only when the
// block's beat or step differs from the word the channel holds, and the
// engine keeps that word (DmaBinding), so the question is a compare
// against RAM and not a read of the bus: a completed channel keeps its
// CTRL, EN included, and only a trigger starts it (12.6.3). The count is
// checked against the 28 bits the MODE nibble leaves (12.6.2.2.1): a
// larger one written whole would set a mode - 0x1 is TRIGGER_SELF - and
// refusing it is one compare.
//
// No flag is cleared per block. A completion is acted on by the engine's
// service() through the line's INTS, which clears the raw status with it;
// a bus error is cleared where it is seen, in service(), abandon() and
// stop() - and a channel still holding one ignores its trigger (12.6.7.1),
// so a block started over one is a block that never begins, not a
// corrupted one.
//
// The beat is the type (a beat is one transfer, one bus access).
// DATA_SIZE is one field of CTRL, read and write
// the same width (12.6.2.3), so one channel carries 8-, 16- and 32-bit
// blocks, the width following the element of the run start() is handed.
// `Elem`, the template parameter, is the widest beat the binding allows -
// a PL022's data register is sixteen bits, a PL011's eight - and a wider
// run does not compile. A run wider than a byte whose address is not
// aligned to its beat is refused at run time (12.6.2.1.1: the DMA does not
// enforce alignment and an unaligned access is unspecified), and the
// caller falls back to whatever it has that moves bytes. Narrow writes are
// byte-lane replicated (12.6's opening), so a byte beat into a half-word
// register lands where the peripheral reads it.
//
// The claim. A transmit engine's `busy_` is its claim on the channel, and
// the claim is the one step a completion on the line can race: claim() is
// that test-and-set, for a transport to take under its mask; launch()
// programs a claimed channel with the mask down, because a channel that
// has not started cannot complete under its loader; unclaim() gives back a
// claim with nothing to send. start() is claim() then launch(), for an
// owner with one context.
//
// The level is the peripheral's (docs/design/dma.md), and this controller
// has one bit of it, CTRL.HIGH_PRIORITY (12.6.10): "in each scheduling
// round, all high priority channels are considered first, and then only a
// single low priority channel" - and 12.6.1 removes the idle cycle the
// RP2040 inserted after a round of high ones. Counted in that round, a
// normal channel takes its one turn beside the high ones (letter w of
// test_rp2350_dma, docs/rp2350/dma.md); and yet here the level decides
// correctness: a receive ring at normal beside two HIGH_PRIORITY copies
// always ready is starved and loses bytes as overruns, on both
// architectures (letter p, same page), a cause the page lists as
// unexplained. So the defaults are the rule's, one bit wide: a receive
// engine arms HIGH, its peripheral being the one that overruns when
// starved; a transmit engine and the copy engine normal; and a transport
// names its engines' levels at the call, no transport offering the level
// as an option. The UART's and the SPI host's receive engines arm HIGH
// (brio/pl011/uart.hpp, brio/pl022/spi.hpp); the I2C host arms its
// receive engine at normal on purpose (brio/dw_apb_i2c/i2c.hpp): a
// starved channel leaves the receive FIFO full, the peripheral holds SCL, and
// the bus slows with nothing lost; over a read's tail, which the STOP ends, the
// host's entry settles the channel instead.
//
// The same surface as the RP2040's engines (brio/rp2040/dma.hpp) -
// DmaReport, the binding, the claim, the typed runs - because the IP
// strata (brio/pl011/, brio/pl022/, brio/dw_apb_i2c/) drive both chips'
// engines through one set of names. What is this chip's below is the count
// with its mode nibble, the four address steps the engines leave at
// forward and fixed, and the tuples.

/// What an engine's channel reports on its line, chosen at arm(): every
/// block (`blocks`), or a bus error alone (`errors`). `errors` is
/// IRQ_QUIET: no interrupt at the end of a block - only a null trigger
/// raises one, and no engine writes a null trigger - while a bus error
/// still does (12.6.5 lists it as its own circumstance; 12.6.7.1: "bus
/// errors always cause the channel's interrupt request to be asserted").
/// It is how two channels whose second completion proves the first's -
/// an SPI host's transmit beside its receive - cost one interrupt a
/// transaction.
enum class DmaReport : uint8_t { blocks, errors };

/// The part of CTRL constant for a binding: EN, the request, the
/// priority, CHAIN_TO at the channel itself (no chain), the report.
constexpr uint32_t dma_binding_word(uint8_t ch, Dreq treq, bool high_priority, DmaReport report) {
    uint32_t v = DMA_CH0_CTRL_TRIG_EN_BITS;
    v |= static_cast<uint32_t>(ch) << DMA_CH0_CTRL_TRIG_CHAIN_TO_LSB;
    v |= static_cast<uint32_t>(treq) << DMA_CH0_CTRL_TRIG_TREQ_SEL_LSB;
    if (high_priority) { v |= DMA_CH0_CTRL_TRIG_HIGH_PRIORITY_BITS; }
    if (report == DmaReport::errors) { v |= DMA_CH0_CTRL_TRIG_IRQ_QUIET_BITS; }
    return v;
}

/// CTRL's DATA_SIZE field for a beat of T.
template <typename T>
constexpr uint32_t dma_beat_bits() {
    return static_cast<uint32_t>(dma_size_of<T>()) << DMA_CH0_CTRL_TRIG_DATA_SIZE_LSB;
}

/// A run's address aligned to its beat (12.6.2.1.1); a byte always is.
template <typename T>
[[gnu::always_inline]] inline bool dma_beat_aligned(const volatile void* p) {
    if constexpr (sizeof(T) == 1u) {
        return true;
    } else {
        return (reinterpret_cast<uintptr_t>(p) & (sizeof(T) - 1u)) == 0u;
    }
}

/// The checks a block's arguments can fail: a run, a count the 28 bits
/// hold, an address aligned to its beat.
template <typename T>
[[gnu::always_inline]] inline bool dma_run_valid(const volatile void* p, uint32_t count) {
    return p != nullptr && count != 0u && count <= dma_count_max && dma_beat_aligned<T>(p);
}

[[gnu::always_inline]] inline uint32_t dma_address(const volatile void* p) {
    return static_cast<uint32_t>(reinterpret_cast<uintptr_t>(p));
}

/// A fence the compiler may not move a memory access across, emitted as
/// nothing: a block's bookkeeping and its data are stored BEFORE the
/// trigger store that hands them to the controller and to the completion
/// handler. Both cores issue their bus accesses in program order, so no
/// barrier instruction is owed.
[[gnu::always_inline]] inline void dma_handoff_fence() { std::atomic_signal_fence(std::memory_order_seq_cst); }

/**
 * What every engine keeps of the channel it binds - one per channel, so
 * that two engine types naming one channel (a byte engine and a word
 * engine on one FIFO, armed in turn) agree on what CTRL holds. The channel
 * is the engine's from arm() to stop(): a channel verb that rewrites CTRL
 * behind it (DmaChannel::stop, configure, load, prepare) breaks the
 * binding until the next arm().
 */
template <uint8_t ch>
struct DmaBinding {
    DmaBinding() = delete;
    using Channel = DmaChannel<ch>;

    /// The CTRL word the channel holds, as an engine last wrote it.
    static inline uint32_t ctrl = 0;

    /// The block's CTRL, written only when it differs from the held word.
    [[gnu::always_inline]] static void steer(uint32_t want) {
        if (want != ctrl) {
            ctrl = want;
            Channel::ctrl() = want;
        }
    }

    /// The channel stopped and bound: CTRL with EN through the non-trigger
    /// alias, and the route to `line` when the engine's completions or
    /// errors are served there.
    /// Out of line and cold with release(): an arm()'s or a fault's
    /// path (util/placement.hpp's flatten would carry it inline).
    [[gnu::noinline, gnu::cold]] static void bind(uint32_t word, uint8_t line, bool routed) {
        Channel::stop();
        ctrl = word;
        Channel::ctrl() = word;
        if (routed) {
            Channel::route(line, true);
        }
    }

    /// bind() inline in the caller, for a path placed in SRAM (DmaChannel::abort()).
    [[gnu::always_inline]] static void bind_inline(uint32_t word, uint8_t line, bool routed) {
        Channel::stop_inline();
        ctrl = word;
        Channel::ctrl() = word;
        if (routed) {
            Channel::route(line, true);
        }
    }

    /// Back to nothing, the held word with it.
    [[gnu::noinline, gnu::cold]] static void release() {
        Channel::stop();
        ctrl = 0;
    }

    /// The ISR body every engine folds in: this channel's status on its
    /// line, cleared and handed back as flags - the error read first,
    /// since a bus error raises the completion's flag too.
    template <uint8_t line>
    [[gnu::always_inline]] static uint8_t service() {
        uint8_t f = 0;
        if (Channel::pending(line)) {
            Channel::clear_pending(line);
            f |= 1u << 0;
            if (Channel::errors() != 0u) {
                Channel::clear_errors();
                f |= 1u << 1;
            }
        }
        return f;
    }
};

/**
 * A transmit engine: one caller-owned run poured into one peripheral
 * register, paced by that peripheral's request - or by a DmaTimer's,
 * which is the paced shape (a table into one cell at a known rate).
 * `Elem` is the widest beat the register takes; `line` is the system
 * interrupt line the completion reports on - the owner core's.
 */
template <uint8_t ch, typename Elem = uint8_t, uint8_t line = 0>
class DmaTxEngine {
    static_assert(ch < dma_channel_count, "no such DMA channel for this engine");
    static_assert(line < dma_line_count, "the RP2350 DMA has four interrupt lines, 0 to 3");
    using Channel = DmaChannel<ch>;
    using Binding = DmaBinding<ch>;

public:
    DmaTxEngine() = delete;

    static constexpr bool present = true;
    static constexpr uint8_t channel = ch;
    static constexpr uint8_t irq_line = line;
    /// The WIDEST beat the binding allows; a run may be narrower.
    static constexpr DmaSize size = dma_size_of<Elem>();
    using element = Elem;
    /// DmaReport by a name the IP strata reach through the engine type.
    using Report = DmaReport;
    /// The slot the ownership rule keys (util/dma_owner.hpp), which a
    /// transport claims for its request: the request is handed at arm(), so
    /// the engine alone cannot name its owner.
    using dma_slot = DmaSlotId<0, ch>;

    static constexpr uint8_t flag_complete = 1u << 0;
    static constexpr uint8_t flag_half = 0;   ///< this controller has no half-transfer event
    static constexpr uint8_t flag_error = 1u << 1;

    /// The ISR body folded into the engine (DmaBinding::service): for the
    /// handler of the engine's line, or a transport's dma_isr() over it;
    /// this channel's flags, flag_complete and flag_error.
    [[gnu::always_inline]] static uint8_t service() { return Binding::template service<line>(); }

    /// Bind the channel: `data` is the register the runs are poured into,
    /// `dreq` the request that paces them, `report` what reaches the line
    /// (DmaReport). The line is enabled in the calling core's interrupt
    /// controller. Normal priority by default, the rule's level for a
    /// transmit or a paced output (the engines' section): a starved
    /// transmit leaves the line idle a while, a paced output holds its
    /// last value a period.
    static void arm(volatile void* data, Dreq dreq, bool high_priority = false,
                    DmaReport report = DmaReport::blocks) {
        data_ = dma_address(data);
        base_ = dma_binding_word(ch, dreq, high_priority, report);
        busy_ = false;
        in_flight_ = 0;
        bind();
        DmaLine<line>::enable();
    }

    /// The claim: busy_ tested and set, the one step to take under the
    /// caller's mask. True = the channel is the caller's until
    /// complete(), abandon() or unclaim().
    [[gnu::always_inline]] static bool claim() {
        if (busy_) {
            return false;
        }
        busy_ = true;
        return true;
    }
    /// A claim given back with nothing started.
    [[gnu::always_inline]] static void unclaim() { busy_ = false; }

    /// Program a claimed channel and start it: `length` beats from
    /// `buffer` (the caller's, and it stays put until complete() reports
    /// the block). False, and the claim given back, for an empty run, one
    /// past the 28-bit count, or a misaligned one.
    template <typename T>
    static bool launch(const T* buffer, uint32_t length) {
        return program(buffer, length, DMA_CH0_CTRL_TRIG_INCR_READ_BITS);
    }
    template <typename T>
    static bool launch(std::span<T> run) {
        return launch(run.data(), static_cast<uint32_t>(run.size()));
    }
    /// `length` copies of one cell on a claimed channel: the read address
    /// does not move. What a full-duplex bus needs to clock a read; the
    /// beat is the cell's.
    template <typename T>
    static bool launch_fixed(const T* cell, uint32_t length) {
        return program(cell, length, 0u);
    }

    /// claim() and launch(), for an owner with one context. False when
    /// the channel is already claimed, or as launch().
    template <typename T>
    static bool start(const T* buffer, uint32_t length) {
        return claim() && launch(buffer, length);
    }
    template <typename T>
    static bool start(std::span<T> run) {
        return claim() && launch(run);
    }
    template <typename T>
    static bool start_fixed(const T* cell, uint32_t length) {
        return claim() && launch_fixed(cell, length);
    }

    /// The block ended: how many beats it carried, so the owner can
    /// release exactly that much of its ring.
    static uint32_t complete() {
        const uint32_t n = in_flight_;
        busy_ = false;
        in_flight_ = 0;
        return n;
    }

    /// Claimed or running.
    static bool busy() { return busy_; }
    static uint32_t in_flight() { return busy_ ? in_flight_ : 0u; }
    static DmaProgress progress() { return Channel::progress(in_flight_); }

    /// Throw the running block away (the abort with E5's preparation) and
    /// hand the channel back bound and ready.
    static bool abandon() {
        increment_masked<InterruptGuard>(faults_);   // a handler counts here too
        busy_ = false;
        in_flight_ = 0;
        bind();
        return true;
    }
    /// abandon() inline in the caller, for a path placed in SRAM (DmaChannel::abort()).
    [[gnu::always_inline]] static bool abandon_inline() {
        increment_masked<InterruptGuard>(faults_);   // a handler counts here too
        busy_ = false;
        in_flight_ = 0;
        Binding::bind_inline(base_ | dma_beat_bits<Elem>() | DMA_CH0_CTRL_TRIG_INCR_READ_BITS, line, true);
        Channel::write_addr() = data_;
        return true;
    }
    static uint32_t faults() { return faults_; }
    static void clear_faults() { faults_ = 0; }

    static void stop() {
        Binding::release();
        busy_ = false;
        in_flight_ = 0;
    }

private:
    template <typename T>
    static bool program(const T* p, uint32_t length, uint32_t step) {
        static_assert(sizeof(T) == 1u || sizeof(T) == 2u || sizeof(T) == 4u,
                      "a DMA beat is one bus access wide: 1, 2 or 4 bytes");
        static_assert(sizeof(T) <= sizeof(Elem),
                      "a run's beat is at most the engine's Elem - the widest the binding allows");
        if (!dma_run_valid<T>(p, length)) {
            busy_ = false;
            return false;
        }
        in_flight_ = length;
        Binding::steer(base_ | dma_beat_bits<T>() | step);
        Channel::trans_count() = length;   // the MODE nibble 0: count down and halt
        dma_handoff_fence();
        Channel::read_addr_trig() = dma_address(p);
        return true;
    }
    /// Bound: the data register written ONCE, here - the write side does
    /// not move, so 12.6.2.1 lets every block find it in place.
    static void bind() {
        Binding::bind(base_ | dma_beat_bits<Elem>() | DMA_CH0_CTRL_TRIG_INCR_READ_BITS, line, true);
        Channel::write_addr() = data_;
    }

    static inline uint32_t data_ = 0;
    static inline uint32_t base_ = 0;   ///< CTRL's binding part (dma_binding_word)
    // Written by the line's handler (complete(), abandon()) and read by
    // the program (busy(), in_flight(), faults(), a transport's
    // tx_idle()): volatile, so a loop polling them reads the cell.
    static inline volatile uint32_t in_flight_ = 0;
    static inline volatile uint32_t faults_ = 0;
    static inline volatile bool busy_ = false;
};

/**
 * A receive engine: one caller-owned run filled from one peripheral
 * register, and asked how much has arrived - from TRANS_COUNT, one read,
 * nothing suspended, the MODE nibble masked off. (The RP2040 read the
 * count because its addresses lied during a non-incrementing sequence;
 * here they no longer do, and the count is still the right reading,
 * because a run's accounting is in BEATS and not in bytes past a base.)
 */
template <uint8_t ch, typename Elem = uint8_t, uint8_t line = 0>
class DmaRxEngine {
    static_assert(ch < dma_channel_count, "no such DMA channel for this engine");
    static_assert(line < dma_line_count, "the RP2350 DMA has four interrupt lines, 0 to 3");
    using Channel = DmaChannel<ch>;
    using Binding = DmaBinding<ch>;

public:
    DmaRxEngine() = delete;

    static constexpr bool present = true;
    static constexpr uint8_t channel = ch;
    static constexpr uint8_t irq_line = line;
    /// The WIDEST beat the binding allows; a run may be narrower.
    static constexpr DmaSize size = dma_size_of<Elem>();
    using element = Elem;
    using Report = DmaReport;
    using dma_slot = DmaSlotId<0, ch>;   ///< as DmaTxEngine's

    static constexpr uint8_t flag_complete = 1u << 0;
    static constexpr uint8_t flag_half = 0;
    static constexpr uint8_t flag_error = 1u << 1;

    [[gnu::always_inline]] static uint8_t service() { return Binding::template service<line>(); }

    /// Bind the channel: `data` is the register the runs are filled from,
    /// `dreq` the request that paces them. HIGH_PRIORITY by default, the
    /// rule's level for a receive (the engines' section): a peripheral a
    /// receive channel empties overruns when the channel is starved.
    static void arm(volatile void* data, Dreq dreq, bool high_priority = true,
                    DmaReport report = DmaReport::blocks) {
        data_ = dma_address(data);
        base_ = dma_binding_word(ch, dreq, high_priority, report);
        capacity_ = 0;
        taken_ = 0;
        bind();
        DmaLine<line>::enable();
    }

    /// Nothing in progress: the run filled, or none started.
    static bool idle() { return !Channel::busy(); }

    /// Fill `length` beats of `buffer`, which the channel writes until the
    /// run ends (idle()). False for an empty run, one past the 28-bit
    /// count, or a misaligned one. The request's banked credits are
    /// cleared first.
    template <typename T>
    static bool start(T* buffer, uint32_t length) {
        return begin(buffer, length, DMA_CH0_CTRL_TRIG_INCR_WRITE_BITS);
    }
    template <typename T>
    static bool start(std::span<T> room) {
        return start(room.data(), static_cast<uint32_t>(room.size()));
    }
    /// `length` beats into one cell, thrown away (the receive side of a
    /// bus write); the beat is the cell's.
    template <typename T>
    static bool start_discard(T* cell, uint32_t length) {
        return begin(cell, length, 0u);
    }

    /// How many beats have arrived since the last take().
    static uint32_t take() {
        const uint32_t capacity = capacity_;
        if (capacity == 0u) {
            return 0;
        }
        const uint32_t remaining = Channel::count();
        const uint32_t filled = remaining > capacity ? capacity : capacity - remaining;
        const uint32_t taken = taken_;
        if (filled <= taken) {
            return 0;
        }
        taken_ = filled;
        return filled - taken;
    }
    static bool full() { return capacity_ != 0u && taken_ >= capacity_; }
    static uint32_t capacity() { return capacity_; }
    static uint32_t taken() { return taken_; }

    static bool abandon() {
        increment_masked<InterruptGuard>(faults_);   // a handler counts here too
        capacity_ = 0;
        taken_ = 0;
        bind();
        return true;
    }
    static uint32_t faults() { return faults_; }
    static void clear_faults() { faults_ = 0; }

    /// The run in progress ended now, however far it got, for a transport whose
    /// peripheral has said the data is over: the abort with E5's preparation and its
    /// poll of ABORT (at most 100 000, Dma::abort(); 12.6.8.3: the transfers in flight
    /// "cannot be revoked", and BUSY stays up until they land), the channel bound again and
    /// its request credits left for the next start to clear. The beats in memory at `run`,
    /// where the run started: WRITE_ADDR's own count, since CHAN_ABORT "clears the transfer
    /// counter" and that counter falls only as a write completes. A run thrown away
    /// (start_discard(): `run` null, the address fixed) answers 0. Empty when BUSY did not
    /// fall. From main or from a handler; it masks nothing.
    template <typename T>
    [[gnu::noinline, gnu::cold]] static std::optional<uint32_t> settle(const T* run) {
        const bool settled = Channel::abort();
        const uint32_t next = Channel::write_addr();
        capacity_ = 0;
        taken_ = 0;
        bind();
        if (!settled) {
            return std::nullopt;
        }
        return run != nullptr ? (next - dma_address(run)) / sizeof(T) : 0u;
    }
    /// settle() inline in the caller, for a path placed in SRAM (DmaChannel::abort()).
    template <typename T>
    [[gnu::always_inline]] static std::optional<uint32_t> settle_inline(const T* run) {
        const bool settled = Channel::abort_inline();
        const uint32_t next = Channel::write_addr();
        rebind_inline();
        if (!settled) {
            return std::nullopt;
        }
        return run != nullptr ? (next - dma_address(run)) / sizeof(T) : 0u;
    }

    /// The channel stopped and bound as arm() left it, whatever ran, with nothing
    /// counted: what stop() and arm() do with the same words, inline in the caller, for
    /// a path placed in SRAM (DmaChannel::abort()).
    [[gnu::always_inline]] static void rebind_inline() {
        capacity_ = 0;
        taken_ = 0;
        Binding::bind_inline(base_ | dma_beat_bits<Elem>() | DMA_CH0_CTRL_TRIG_INCR_WRITE_BITS, line, true);
        Channel::read_addr() = data_;
    }

    static void stop() {
        Binding::release();
        capacity_ = 0;
        taken_ = 0;
    }

private:
    template <typename T>
    static bool begin(T* p, uint32_t length, uint32_t step) {
        static_assert(sizeof(T) == 1u || sizeof(T) == 2u || sizeof(T) == 4u,
                      "a DMA beat is one bus access wide: 1, 2 or 4 bytes");
        static_assert(sizeof(T) <= sizeof(Elem),
                      "a run's beat is at most the engine's Elem - the widest the binding allows");
        if (!dma_run_valid<T>(p, length)) {
            return false;
        }
        if (Channel::busy()) {
            // Never on a transport's path - a run is re-armed when it has
            // ended - but a caller that restarts a running receive gets
            // the abort, which leaves EN clear: bound again.
            bind();
        }
        Channel::clear_credits();   // a stale credit is a read of nothing (DmaChannel)
        capacity_ = length;
        taken_ = 0;
        Binding::steer(base_ | dma_beat_bits<T>() | step);
        Channel::write_addr() = dma_address(p);
        dma_handoff_fence();
        Channel::trans_count_trig() = length;   // the MODE nibble 0: count down and halt
        return true;
    }
    /// Bound: the data register written ONCE, here (12.6.2.1).
    static void bind() {
        Binding::bind(base_ | dma_beat_bits<Elem>() | DMA_CH0_CTRL_TRIG_INCR_WRITE_BITS, line, true);
        Channel::read_addr() = data_;
    }

    static inline uint32_t data_ = 0;
    static inline uint32_t base_ = 0;
    // Written by the line's handler (a transport's completion re-arms
    // and takes there, abandon() on an error) and read by the program
    // (take(), full(), faults()): volatile, so a loop polling them reads
    // the cell.
    static inline volatile uint32_t capacity_ = 0;
    static inline volatile uint32_t taken_ = 0;
    static inline volatile uint32_t faults_ = 0;
};

/// The owner of a copy engine's channel: no request paces a copy, so the
/// tag names the channel it runs on (util/dma_owner.hpp's tag owner).
template <uint8_t ch>
struct DmaCopyOwner {};

/**
 * Memory to memory, this controller's native case (12.6's opening: "the
 * DMA transfers data between two buffers in RAM, as fast as possible"):
 * any channel, no request (TREQ_SEL permanent), one read and one write a
 * clock.
 *
 *  copy(dst, src, n)    n elements of T, the beat T
 *  fill(dst, cell, n)   n copies of the element at `cell` - the read side
 *                       does not move - the beat T
 *
 * Three stores a block, alias 1's tuple (READ_ADDR, WRITE_ADDR,
 * TRANS_COUNT_TRIG); four when the beat or the read step changed. A bus
 * error halts the channel with busy() down and stands in errors(): the
 * channel ignores every trigger until clear_errors() (12.6.7.1).
 */
template <uint8_t ch, uint8_t line = 0>
class DmaCopyEngine {
    static_assert(ch < dma_channel_count, "no such DMA channel for this engine");
    // No request paces a copy, so the engine owns its channel through a tag
    // of its own (docs/design/dma.md, "The ownership rule"): a transport or a
    // program's tag on the same channel does not compile.
    static_assert(dma_claim<DmaSlotId<0, ch>, DmaCopyOwner<ch>>);
    static_assert(line < dma_line_count, "the RP2350 DMA has four interrupt lines, 0 to 3");
    using Channel = DmaChannel<ch>;
    using Binding = DmaBinding<ch>;

public:
    DmaCopyEngine() = delete;

    static constexpr bool present = true;
    static constexpr uint8_t channel = ch;
    static constexpr uint8_t irq_line = line;

    static constexpr uint8_t flag_complete = 1u << 0;
    static constexpr uint8_t flag_half = 0;
    static constexpr uint8_t flag_error = 1u << 1;

    [[gnu::always_inline]] static uint8_t service() { return Binding::template service<line>(); }

    /// Bind the channel, unpaced (TREQ_SEL permanent). With
    /// `DmaReport::blocks` every block's end reaches `line`, enabled in
    /// the calling core's interrupt controller; with `DmaReport::errors`
    /// the channel is left off every line and the caller polls busy() - a
    /// bus error then stands in errors() and stops the block. Normal
    /// priority by default, the rule's level for a copy: no request paces
    /// it, and a channel it outranked would wait behind it.
    static void arm(DmaReport report = DmaReport::blocks, bool high_priority = false) {
        const bool routed = report == DmaReport::blocks;
        base_ = dma_binding_word(ch, Dreq::permanent, high_priority, report);
        Binding::bind(base_ | dma_beat_bits<uint32_t>() | both_, line, routed);
        if (routed) {
            DmaLine<line>::enable();
        }
    }

    /// `n` elements from `src` to `dst`. False while a block runs, and for
    /// an empty, oversized or misaligned one. Both buffers belong to the
    /// block until busy() reads false.
    template <typename T>
    static bool copy(T* dst, const T* src, uint32_t n) {
        return program(dst, src, n, both_);
    }
    /// `n` copies of the element at `cell` into `dst`; the cell stays put
    /// until the block ends.
    template <typename T>
    static bool fill(T* dst, const T* cell, uint32_t n) {
        return program(dst, cell, n, DMA_CH0_CTRL_TRIG_INCR_WRITE_BITS);
    }

    /// A block in progress, as the channel says (CTRL.BUSY).
    static bool busy() { return Channel::busy(); }
    /// A bus error the last block met (DmaError's bits), and its clear.
    static uint32_t errors() { return Channel::errors(); }
    static void clear_errors() { Channel::clear_errors(); }
    /// Elements the running block has still to move (TRANS_COUNT, the
    /// mode masked off).
    static uint32_t remaining() { return Channel::count(); }

    /// Throw the running block away - the abort with E5's preparation,
    /// polled to its end (12.6.8.3) - and hand the channel back bound as
    /// it was, its error flags and its status cleared. False when the
    /// channel is still BUSY after it.
    static bool abandon() {
        const bool routed = Channel::routed(line);
        Binding::bind(Binding::ctrl != 0u ? Binding::ctrl : base_ | dma_beat_bits<uint32_t>() | both_,
                      line, routed);
        return !Channel::busy();
    }

    static void stop() { Binding::release(); }

private:
    static constexpr uint32_t both_ = DMA_CH0_CTRL_TRIG_INCR_READ_BITS | DMA_CH0_CTRL_TRIG_INCR_WRITE_BITS;

    template <typename T>
    static bool program(T* dst, const T* src, uint32_t n, uint32_t step) {
        static_assert(sizeof(T) == 1u || sizeof(T) == 2u || sizeof(T) == 4u,
                      "a DMA beat is one bus access wide: 1, 2 or 4 bytes");
        if (!dma_run_valid<T>(dst, n) || !dma_beat_aligned<T>(src) || src == nullptr || Channel::busy()) {
            return false;
        }
        Binding::steer(base_ | dma_beat_bits<T>() | step);
        Channel::read_addr() = dma_address(src);
        Channel::write_addr() = dma_address(dst);
        dma_handoff_fence();
        Channel::trans_count_trig() = n;
        return true;
    }

    static inline uint32_t base_ = 0;
};

} // namespace brio
