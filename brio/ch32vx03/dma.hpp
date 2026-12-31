/*
 * dma.hpp
 *
 * The DMA controllers of the CH32V203 and the CH32V303 (CH32FV2x_V3xRM,
 * chapter 11): ST's basic DMA controller, version 1, with no request
 * multiplexer - one of eight channels on every CH32V203, and on the CH32V303
 * two, DMA1 of seven and DMA2 of eleven. The driver is st/bdma_v1.hpp and its
 * account is docs/st/bdma_v1.md; the verbs WCH's families add are
 * wch/dma_engines.hpp's and wch/dma_circular_source.hpp's; here is this
 * family's table and the names a program uses. The family's facts are
 * docs/ch32vx03/dma.md.
 *
 * Every type names its controller first - Dma<1|2>, DmaChannel<controller, n>,
 * the engines <controller, n, Elem> - because a channel number alone names
 * two channels on the CH32V303. The smallest use, a fill and a copy with the
 * completion on the channel's vector (`saved` the program's own array of 1024
 * words):
 *
 *     using Copier = brio::DmaCopyEngine<1, 1>;
 *     Copier::arm();                                   // once: the gate, the mode
 *     BRIO_CH32_VECTOR(dma1_channel1_handler) { (void)Copier::service(); }
 *
 *     alignas(4) uint32_t frame[1024];
 *     static const uint32_t black = 0;
 *     (void)Copier::fill(frame, &black, 1024);         // 1024 word beats
 *     while (Copier::busy()) { }
 *     (void)Copier::copy(frame, saved, 1024);
 *
 * The wait finds the block's end by itself where the vector has not taken it
 * yet, so it ends with interrupts masked too; a copy engine armed with
 * `arm(DmaPriority::low, false)` takes no interrupt and needs no vector. On
 * the CH32V303's images the binding is a naked trampoline whose body must do
 * no floating-point work, and nothing here does any.
 *
 * THE CHANNEL IS THE REQUEST. The tables of 11.2.3 wire each peripheral event
 * to one channel of one controller, and ch32vx03/dma_engine.hpp holds them:
 * `DmaRequestOf<r>` names the request instead of the numbers, and a transport
 * refuses an engine on any other channel.
 *
 * WHAT THE FAMILY ADDS TO THE VERSION, each measured where it says so
 * (docs/ch32vx03/dma.md has the numbers and the parts):
 *
 *  - NO CHANNEL MOVES IN SLEEP, so a running channel keeps the core awake.
 *    The driver tells the table when it is about to enable a channel and when
 *    it has put one down, and the table counts a bus master for each
 *    (Ch32vx03DmaLedger below, ch32vx03/bus_activity.hpp): the kernel's idle
 *    path does not sleep while the count stands, and a program with an engine
 *    running holds itself awake without having to know that it does. A
 *    transfer error clears EN in hardware while the count stands, until a
 *    verb of the channel's owner puts it down.
 *  - DMA1 OF THE CH32V303 WRAPS AT 64 KB. The notes of 11.2.3 give that class
 *    a DMA1 whose accesses must not cross a 64 KB boundary on lots a program
 *    cannot tell from the others, so there every span DMA1 is handed is
 *    checked, end by end, and one that would cross is refused. DMA2 and the
 *    CH32V203 have no such bound. The verbs that program a piece of a channel
 *    never see a transfer whole and do not ask.
 *  - DMA2'S LAST FOUR CHANNELS SIT ELSEWHERE, sixteen bytes apart from offset
 *    0x90 of the controller, their flags in a register pair of their own
 *    (wch/regs/bdma_v1_extend.hpp). A channel knows its place; nothing above
 *    it has to.
 *  - THE BLOCK SOURCE IS THE CIRCULAR ONE. `DmaPingPongEngine` here is
 *    wch/dma_circular_source.hpp's: the converters it serves run free with no
 *    overrun flag, and a channel that stops or waits for a re-arm parts from
 *    their sequence.
 *  - A copy does not give way: a memory-to-memory channel asks without a
 *    pause, and a channel it outranks moves nothing until its block is over.
 *    So the default levels are the receive engine's and the source's at
 *    very_high, the transmit engine's and the player's at high, the copy's at
 *    low.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <utility>

#include "ch32vx03/bus_activity.hpp"
#include "ch32vx03/chip.hpp"
#include "ch32vx03/clock.hpp"
#include "ch32vx03/device.hpp"
#include "ch32vx03/dma_engine.hpp"
#include "ch32vx03/pfic.hpp"
#include "st/bdma_v1.hpp"
#include "wch/dma_circular_source.hpp"
#include "wch/dma_engines.hpp"
#include "wch/regs/bdma_v1_extend.hpp"

namespace brio {

// ---- the family's table ------------------------------------------------------------

/// How many channels controller `c` has on the part being built: none for a
/// controller it lacks.
constexpr uint8_t dma_channels_of(uint8_t c) {
    return c == 1u   ? device::dma1_channel_count
           : c == 2u ? (device::dma_controller_count >= 2u ? device::dma2_channel_count : 0u)
                     : 0u;
}
constexpr bool dma_channel_exists(uint8_t c, uint8_t ch) {
    return ch >= 1u && ch <= dma_channels_of(c);
}

/// The interrupt line of a channel: one each. DMA1's seven are consecutive and
/// its eighth is on the tail of the vector table; DMA2's first five and its
/// other six are two runs (the crt states the per-class truth, and device.hpp's
/// Irq carries it).
constexpr Irq dma_channel_irq(uint8_t c, uint8_t ch) {
    if (c == 2u) {
        return ch <= 5u ? static_cast<Irq>(static_cast<uint8_t>(Irq::dma2_channel1) + (ch - 1u))
                        : static_cast<Irq>(static_cast<uint8_t>(Irq::dma2_channel6) + (ch - 6u));
    }
    return ch == 8u ? Irq::dma1_channel8
                    : static_cast<Irq>(static_cast<uint8_t>(Irq::dma1_channel1) + (ch - 1u));
}

/// Whether a span DMA1 walks must stay inside 64 KB: the CH32V30x_D8's, by the
/// notes of 11.2.3.
inline constexpr bool dma1_bounded_to_64k = device::device_class == DeviceClass::v30x_d8;

/// Which channels hold a count of a bus master (ch32vx03/bus_activity.hpp): one
/// byte a channel, so that a channel enabled twice counts once and one stopped
/// twice gives back once. The byte is tested unmasked and, where it is about
/// to change, tested again with the change and the count's under one mask,
/// because the loop and the channel's own vector both come here. The second
/// test is what makes it hold: with the unmasked one alone, 161 of 8192 trials
/// of a loop racing a vector ended with the count wrong, on the CH32V203C8T6.
template <uint8_t c>
struct Ch32vx03DmaLedger {
    Ch32vx03DmaLedger() = delete;

    [[gnu::always_inline]] static void set(uint8_t ch, bool on) {
        const uint8_t to = on ? uint8_t{1} : uint8_t{0};
        if (counted_[ch - 1u] != to) {
            change(ch, to);
        }
    }
    static bool counted(uint8_t ch) { return counted_[ch - 1u] != 0u; }

private:
    /// One body for every channel: two calls a block, and some forty bytes less
    /// at every start and every stop the program has.
    [[gnu::noinline]] static void change(uint8_t ch, uint8_t to) {
        InterruptGuard guard;
        if (counted_[ch - 1u] != to) {
            counted_[ch - 1u] = to;
            if (to != 0u) {
                BusActivity::entered_masked();
            } else {
                BusActivity::left_masked();
            }
        }
    }

    // Written from the loop and from the channels' vectors.
    static inline volatile uint8_t counted_[dma_channels_of(c) != 0u ? dma_channels_of(c) : 1u] = {};
};

/// The CH32V203's one instance of the block and the CH32V303's two
/// (BdmaV1Chip, st/bdma_v1.hpp).
struct Ch32vx03Dma : Ch32vx03Chip, BdmaV1Book {
    template <uint8_t n>
    static constexpr uint8_t dma_channels() {
        return dma_channels_of(n);
    }
    template <uint8_t n>
    [[gnu::always_inline]] static BdmaV1Regs::Block<Word>& dma_regs() {
        return *reinterpret_cast<BdmaV1Regs::Block<Word>*>(n == 2u ? dma2_base : hb_base);
    }
    template <uint8_t n>
    static constexpr uint32_t dma_gate = n == 2u ? rcc_hb_dma2 : rcc_hb_dma1;
    template <uint8_t n>
    static void dma_clock(bool on) {
        if (on) {
            Rcc::enable(Bus::hb, dma_gate<n>);
        } else {
            Rcc::disable(Bus::hb, dma_gate<n>);
        }
    }
    template <uint8_t n>
    static bool dma_clock() {
        return Rcc::enabled(Bus::hb, dma_gate<n>);
    }
    /// RCC has no reset bit for a controller (3.4.11), so its registers are
    /// written back to what a reset leaves in them.
    template <uint8_t n>
    static void dma_reset() {
        constexpr uint8_t here = n == 2u && dma_channels_of(n) >= BdmaV1ExtendRegs::first
                                     ? static_cast<uint8_t>(BdmaV1ExtendRegs::first - 1u)
                                     : dma_channels_of(n);
        dma_block_reset(dma_regs<n>(), here);
        if constexpr (here != dma_channels_of(n)) {
            dma_block_reset(extend<n>(), BdmaV1ExtendRegs::channels);
        }
        for (uint8_t ch = 1; ch <= dma_channels_of(n); ++ch) {
            Ch32vx03DmaLedger<n>::set(ch, false);
        }
    }
    template <uint8_t n>
    static constexpr Irq dma_irq(uint8_t ch) {
        return dma_channel_irq(n, ch);
    }
    /// A request is wired to its channel.
    template <uint8_t n, uint8_t ch>
    [[gnu::always_inline]] static void dma_route(uint8_t) {}
    static uint32_t dma_address(const volatile void* at) {
        return static_cast<uint32_t>(reinterpret_cast<uintptr_t>(at));
    }

    // What a CH32 answers otherwise than BdmaV1Book.
    template <uint8_t n, uint8_t ch>
    static constexpr bool dma_apart() {
        return n == 2u && ch >= BdmaV1ExtendRegs::first;
    }
    template <uint8_t n, uint8_t ch>
    struct DmaApart {
        [[gnu::always_inline]] static BdmaV1ExtendRegs::Channel<Word>& regs() {
            return extend<n>().channel[ch - BdmaV1ExtendRegs::first];
        }
        [[gnu::always_inline]] static uint32_t status() { return extend<n>().ISR; }
        [[gnu::always_inline]] static void clear(uint32_t word) { extend<n>().IFCR = word; }
        static constexpr uint32_t shift = BdmaV1Regs::flags_each * (ch - BdmaV1ExtendRegs::first);
    };
    template <uint8_t n>
    static constexpr uint32_t dma_page_bytes() {
        return n == 1u && dma1_bounded_to_64k ? 0x10000u : 0u;
    }
    /// Measured: a copy is served by its level and number alone, and what it
    /// outranks waits for its end (docs/ch32vx03/dma.md).
    static constexpr bool dma_copies_give_way = false;
    /// The manual says that an error clears EN and no more.
    static constexpr bool dma_error_holds = false;
    /// What can be written "only [...] when the DMA channel is switched off" (the
    /// note of 11.2.1): these, the count and the two addresses are those it names.
    static constexpr uint32_t dma_held_fields =
        BdmaV1Regs::Ccr::dir | BdmaV1Regs::Ccr::circ | BdmaV1Regs::Ccr::pinc | BdmaV1Regs::Ccr::minc;
    static constexpr bool dma_holds_addresses = true;
    static constexpr bool dma_tells_running = true;
    template <uint8_t n, uint8_t ch>
    [[gnu::always_inline]] static void dma_running(bool on) {
        Ch32vx03DmaLedger<n>::set(ch, on);
    }

    /// One turn of a wait that leaves the bus alone (wch/dma_circular_source.hpp).
    [[gnu::always_inline]] static void dma_pause() { __asm__ volatile(""); }

private:
    template <uint8_t n>
    [[gnu::always_inline]] static BdmaV1ExtendRegs::Block<Word>& extend() {
        return *reinterpret_cast<BdmaV1ExtendRegs::Block<Word>*>(dma2_base + BdmaV1ExtendRegs::at);
    }
};

static_assert(BdmaV1Chip<Ch32vx03Dma>);

// ---- the names a program uses ------------------------------------------------------

/// The channels of controller `c` whose EN stands, bit ch - 1, by the
/// registers: 0 behind a closed gate and for a controller the part lacks.
/// Loads alone, one a channel.
template <uint8_t c>
uint16_t dma_enabled_channels() {
    if constexpr (dma_channels_of(c) == 0u) {
        return 0;
    } else {
        if (!Ch32vx03Dma::dma_clock<c>()) {
            return 0;
        }
        return []<size_t... i>(std::index_sequence<i...>) {
            return static_cast<uint16_t>(
                ((BdmaV1Channel<Ch32vx03Dma, c, static_cast<uint8_t>(i + 1u)>::enabled() ? 1u << i : 0u) | ...));
        }(std::make_index_sequence<dma_channels_of(c)>{});
    }
}

/// One controller: the driver's BdmaV1 and what this family asks of it.
template <uint8_t c>
struct Dma : BdmaV1<Ch32vx03Dma, c> {
    static constexpr uint8_t controller = c;
    static constexpr uint8_t channel_count = dma_channels_of(c);

    static void open() { Ch32vx03Dma::dma_clock<c>(true); }
    static bool opened() { return Ch32vx03Dma::dma_clock<c>(); }
    /// Every channel of the controller stopped and every register and flag of
    /// it as a reset leaves them, the gate open.
    static void stop_all() {
        open();
        Ch32vx03Dma::dma_reset<c>();
    }

    /// Whether channel `ch` holds a count of a bus master.
    static bool counted(uint8_t ch) { return Ch32vx03DmaLedger<c>::counted(ch); }

    /// The channels whose EN stands, bit ch - 1 (dma_enabled_channels()).
    static uint16_t enabled_channels() { return dma_enabled_channels<c>(); }
    /// Whether any channel of any controller the part has is enabled.
    static bool any_enabled() { return dma_enabled_channels<1>() != 0u || dma_enabled_channels<2>() != 0u; }
};

using DmaChannelConfig = BdmaV1Config<DmaPriority>;
using DmaTransfer = BdmaV1Transfer<DmaPriority>;
constexpr bool dma_channel_config_valid(const DmaChannelConfig& c) { return bdma_v1_config_valid(c); }
constexpr bool dma_transfer_valid(const DmaTransfer& t) { return bdma_v1_transfer_valid(t); }

/// `Elem` is the widest beat the binding takes; a run's own element is its
/// beat.
template <uint8_t c, uint8_t ch>
using DmaChannel = WchDmaChannel<Ch32vx03Dma, c, ch>;
template <uint8_t c, uint8_t ch, typename Elem = uint16_t>
using DmaTxEngine = WchDmaTxEngine<Ch32vx03Dma, c, ch, Elem>;
template <uint8_t c, uint8_t ch, typename Elem = uint16_t>
using DmaRxEngine = WchDmaRxEngine<Ch32vx03Dma, c, ch, Elem>;
template <uint8_t c, uint8_t ch>
using DmaCopyEngine = WchDmaCopyEngine<Ch32vx03Dma, c, ch>;
template <uint8_t c, uint8_t ch, typename Elem = uint16_t>
using DmaLoopEngine = WchDmaLoopEngine<Ch32vx03Dma, c, ch, Elem>;
template <uint8_t c, uint8_t ch, typename Elem = uint16_t>
using DmaPingPongEngine = WchDmaCircularSource<Ch32vx03Dma, c, ch, Elem>;

} // namespace brio
