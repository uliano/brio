/*
 * dmamux_v1.hpp
 *
 * ST's DMA request multiplexer, version 1: it stands in front of the DMA
 * controllers, one of its channels wired to each of theirs, and decides
 * which peripheral's request each of them serves. The STM32G0 (RM0444
 * chapter 11) and the STM32G4 (RM0440 chapter 13) carry it; the two
 * chapters agree word for word but for the tables of what is wired to its
 * inputs, so section numbers below are RM0444's, and RM0440's 13.n is 11.n.
 * The registers are brio/st/regs/dmamux_v1.hpp, the document
 * docs/st/dmamux_v1.md.
 *
 * Most programs never meet it: an engine of brio/st/bdma_v1.hpp is armed
 * with the number its peripheral publishes, and the chip's table routes it.
 * What is here for a program is the rest of the block, under the names the
 * family's dma.hpp gives:
 *
 *   DmaMux               the channels: route a request, hold it back until a
 *                        synchronization edge lets a number of them through,
 *                        count them and send an event at every so many;
 *   DmaMuxGenerator<x>   the four request generators: an edge on a trigger
 *                        input becomes a number of requests, which a channel
 *                        routes like a peripheral's.
 *
 * The smallest use, eight items copied at each edge of trigger input 3,
 * with no peripheral in it (Channel a DmaChannel prepared, not enabled):
 *
 *     using Edge = brio::DmaMuxGenerator<0>;
 *     (void)Edge::configure(3, brio::DmaMuxEdge::rising, 8);
 *     (void)brio::DmaMux::request(Channel::mux_channel, Edge::request_id);
 *     (void)Channel::enable(true);
 *     Edge::enable(true);
 *
 * WHO NUMBERS WHAT. The request numbers and what is wired to the trigger
 * and synchronization inputs are the part's (RM0444 11.3.2, RM0440 13.3.2),
 * and no device header declares them. A peripheral's driver publishes its
 * own requests (Usart<n>::dma_rx_request() and its kin), so this file takes
 * a plain number; dmamux_trigger_event() names the four inputs that are
 * the block's own events.
 *
 * WHO CALLS WHAT. Every verb is a load, a store or a few of them, and none
 * waits or masks an interrupt. A channel and a generator have one owner,
 * whose context calls their verbs; the readings are callable from anywhere.
 * The block has no clock verb of its own: Dma<n>::bus_clock() opens it with
 * the controller's.
 *
 * ST'S ERRATA, read for the STM32G0 (ES0548 for the G0B1; the same items in
 * ES0418 and ES0487 for the G071 and the G031), shape three verbs:
 *
 *  - "Wrong input DMA request routed upon specific DMAMUX_CxCR register
 *    write coinciding with synchronization event" (ES0548 2.5.4): SPOL must
 *    be 00 whenever SE is 0, and set in the write that sets SE. request()
 *    leaves SPOL at zero, request_synchronized() writes both in one word,
 *    and no verb leaves the other combination behind.
 *  - SOFx and OFx are not raised when software writes the clear register in
 *    the same cycle (2.5.1, 2.5.3), with no workaround: do not run two
 *    synchronized channels, or two generators, that can both overrun.
 *  - OFx is not raised for a trigger that coincides with the last request
 *    of a batch, and the next trigger then gives one request instead of the
 *    batch, for a batch of more than two (2.5.2): the caller of
 *    DmaMuxGenerator::configure() keeps its trigger's period clear of the
 *    batch's end.
 */

#pragma once

#include <stdint.h>

#include <concepts>

#include "st/chip.hpp"
#include "st/regs/dmamux_v1.hpp"

namespace brio {

/// What the driver asks of a chip beyond StChip (st/chip.hpp).
template <typename C>
concept DmamuxV1Chip = StChip<C> && requires {
    { C::dmamux_regs() } -> std::same_as<DmamuxV1Regs::Block<typename C::Word>&>;
    /// How many channels the block has, numbered from 0, and how many trigger
    /// and synchronization inputs are wired.
    { C::dmamux_channel_count } -> std::convertible_to<uint8_t>;
    { C::dmamux_input_count } -> std::convertible_to<uint8_t>;
    /// Which register, x of CxCR and of the flags, is channel `channel`'s:
    /// one part numbers them with a hole.
    { C::dmamux_register(uint8_t{0}) } -> std::same_as<uint8_t>;
} && C::dmamux_channel_count <= DmamuxV1Regs::channels_most && C::dmamux_input_count <= 32u;

/// CxCR.SPOL and RGxCR.GPOL (11.6.1, 11.6.4): one enum, for the two fields
/// have the same codes. `none` is the reset value and detects nothing.
enum class DmaMuxEdge : uint8_t {
    none = 0,
    rising = 1,
    falling = 2,
    both = 3,
};

/// A synchronized channel: hold the peripheral's request back until an edge
/// arrives on `input`, then let `requests` of them through (11.4.4 - the
/// register's field is the count LESS ONE, and this is the count itself). An
/// edge that finds no request pending is discarded, and what is asked for
/// after it waits for the next one.
struct DmaMuxSync {
    uint8_t input = 0;                     ///< SYNC_ID, the part's table
    DmaMuxEdge edge = DmaMuxEdge::rising;  ///< SPOL
    uint8_t requests = 1;                  ///< NBREQ + 1
    bool generate_event = false;           ///< EGE
    bool overrun_interrupt = false;        ///< SOIE
};

/// The block's own events as trigger and synchronization inputs: 16 to 19
/// are channel 0's to channel 3's (RM0444 tables 56 and 57, RM0440 tables 94
/// and 95), what request_counted() emits.
constexpr uint8_t dmamux_trigger_event(uint8_t event) { return static_cast<uint8_t>(16u + event); }

/**
 * DmaMux: the request multiplexer, addressed by channel, 0-based as the
 * manual numbers them (DmaChannel<n, ch>::mux_channel is the map).
 *
 * There is no enable: a channel is off when its DMAREQ_ID is zero.
 */
template <DmamuxV1Chip C>
struct DmamuxV1 {
    using Ccr = DmamuxV1Regs::Ccr;

    DmamuxV1() = delete;

    static constexpr uint8_t channels = C::dmamux_channel_count;
    static constexpr uint8_t generators = DmamuxV1Regs::generators;

    [[gnu::always_inline]] static DmamuxV1Regs::Block<typename C::Word>& regs() { return C::dmamux_regs(); }

    static typename C::Word& ccr(uint8_t x) { return regs().CCR[C::dmamux_register(x)]; }

    /// Whether a synchronization is one the block can keep: a count its
    /// counter holds, an input the part wires, and an edge - with none the
    /// request would be held for ever, which is no way to switch the
    /// feature off.
    static constexpr bool sync_valid(const DmaMuxSync& s) {
        return s.requests >= 1u && s.requests <= 32u && s.edge != DmaMuxEdge::none && s.input < C::dmamux_input_count;
    }

    /**
     * Point channel `x` at request `id`, as the peripheral publishes it, with
     * no synchronization and SPOL left at zero (the file header's first
     * erratum).
     *
     * 11.4.4's caution is the caller's: one non-null request must not be
     * routed to two channels that are active together.
     */
    static bool request(uint8_t x, uint8_t id) {
        if (x >= channels || id > 0x7Fu) {
            return false;
        }
        write(x, Ccr::dmareq_id.of(id));
        return true;
    }

    /**
     * Point channel `x` at `id` AND synchronize it, SE and SPOL in one write
     * (the file header's first erratum) - which is why this is no
     * `synchronize()` to call after a request().
     */
    static bool request_synchronized(uint8_t x, uint8_t id, const DmaMuxSync& s) {
        if (x >= channels || id > 0x7Fu || !sync_valid(s)) {
            return false;
        }
        uint32_t v = Ccr::dmareq_id.of(id) | Ccr::sync_id.of(s.input) | Ccr::nbreq.of(s.requests - 1u) |
                     Ccr::spol.of(static_cast<uint32_t>(s.edge)) | Ccr::se;
        if (s.generate_event) {
            v |= Ccr::ege;
        }
        if (s.overrun_interrupt) {
            v |= Ccr::soie;
        }
        write(x, v);
        return true;
    }

    /**
     * Count requests and emit a channel event every `requests` of them,
     * WITHOUT synchronization (11.4.4's figure 25: EGE with SE clear). The
     * event is a pulse of one AHB clock cycle, and channels 0 to 3 have
     * theirs wired back as trigger and synchronization inputs
     * (dmamux_trigger_event()) - so this is how one channel paces another
     * with no peripheral in between.
     */
    static bool request_counted(uint8_t x, uint8_t id, uint8_t requests, bool overrun_interrupt = false) {
        if (x >= channels || id > 0x7Fu || requests < 1u || requests > 32u) {
            return false;
        }
        uint32_t v = Ccr::dmareq_id.of(id) | Ccr::nbreq.of(requests - 1u) | Ccr::ege;
        if (overrun_interrupt) {
            v |= Ccr::soie;
        }
        write(x, v);
        return true;
    }

    /// The request channel `x` routes, 0 for none.
    static uint8_t request(uint8_t x) {
        return x < channels ? static_cast<uint8_t>(Ccr::dmareq_id.in(ccr(x))) : uint8_t{0};
    }

    /// Put a channel back: no request, no synchronization, SPOL at zero.
    static bool release(uint8_t x) {
        if (x >= channels) {
            return false;
        }
        write(x, 0);
        return true;
    }

    /// SOFx, one bit a channel's register (11.6.2): a synchronization event
    /// arrived while the previous one's requests were still being served.
    static uint32_t overruns() { return regs().CSR; }
    static bool overrun(uint8_t x) { return x < channels && (regs().CSR & (1u << C::dmamux_register(x))) != 0u; }
    /// Clear the flags of `mask`, overruns()'s bits. One another channel
    /// raises during this very write is lost (the file header's second
    /// erratum).
    static void clear_overrun(uint32_t mask) { regs().CFR = mask; }

private:
    /// The channel's word. NBREQ "must only be written when both SE and EGE
    /// bits are low" (11.6.1), so a channel that counts is taken out of it
    /// first, its NBREQ kept.
    static void write(uint8_t x, uint32_t word) {
        typename C::Word& r = ccr(x);
        const uint32_t before = r;
        if ((before & (Ccr::se | Ccr::ege)) != 0u) {
            r = before & Ccr::nbreq;
        }
        r = word;
    }
};

/**
 * DmaMuxGenerator<x>: one of the four request generators (11.4.5). It
 * turns an EDGE on a trigger input into `requests` DMA requests, which a
 * channel then routes like any peripheral's: its output is request x + 1
 * on every part, and `request_id` says so.
 */
template <DmamuxV1Chip C, uint8_t x>
struct DmamuxV1Generator {
    static_assert(x < DmamuxV1Regs::generators,
                  "brio DmaMuxGenerator: the block has four request generators, "
                  "numbered 0..3");

    using Rgcr = DmamuxV1Regs::Rgcr;

    DmamuxV1Generator() = delete;

    static constexpr uint8_t index = x;
    static constexpr uint8_t request_id = static_cast<uint8_t>(x + 1u);

    static typename C::Word& rgcr() { return C::dmamux_regs().RGCR[x]; }

    /**
     * Select the trigger and how many requests one edge is worth.
     * REFUSED while the generator is enabled: 11.4.5 says GNBREQ may be
     * written only with GE clear, and warns that "there is no hardware write
     * protection" - so the refusal is the driver's.
     */
    static bool configure(uint8_t trigger, DmaMuxEdge edge, uint8_t requests = 1) {
        if (enabled() || trigger >= C::dmamux_input_count || requests < 1u || requests > 32u ||
            edge == DmaMuxEdge::none) {
            return false;
        }
        rgcr() = Rgcr::sig_id.of(trigger) | Rgcr::gnbreq.of(requests - 1u) | Rgcr::gpol.of(static_cast<uint32_t>(edge));
        return true;
    }

    /// GE: start or stop generating requests from the configured trigger.
    /// configure() comes first, with GE clear; a read-modify-write with
    /// no guard, so one context owns a generator.
    static void enable(bool on) { rgcr() = on ? (rgcr() | Rgcr::ge) : (rgcr() & ~Rgcr::ge); }
    static bool enabled() { return (rgcr() & Rgcr::ge) != 0u; }

    /// OIE: whether an overrun (OFx) raises the block's interrupt.
    static void overrun_interrupt(bool on) { rgcr() = on ? (rgcr() | Rgcr::oie) : (rgcr() & ~Rgcr::oie); }

    /// OFx (11.6.5): a trigger arrived before the previous batch was
    /// served.
    static bool overrun() { return (C::dmamux_regs().RGSR & (1u << x)) != 0u; }
    /// An OFx another generator raises during this write is lost (the file
    /// header's second erratum).
    static void clear_overrun() { C::dmamux_regs().RGCFR = 1u << x; }

    /// The generator off and its register back at zero: no trigger, no
    /// count, no interrupt.
    static void release() {
        enable(false);
        rgcr() = 0;
    }
};

} // namespace brio
