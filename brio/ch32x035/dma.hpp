/*
 * dma.hpp
 *
 * The DMA controller of the CH32X035 and the CH32X033 (CH32X035RM, chapter
 * 9): ST's basic DMA controller, version 1, with eight channels and no request
 * multiplexer. The driver is st/bdma_v1.hpp and its account is
 * docs/st/bdma_v1.md; the verbs these families add are wch/dma_engines.hpp's;
 * here is this family's table and the names a program uses. The family's facts
 * are docs/ch32x035/dma.md.
 *
 * The smallest use is a transport's slot, a channel named by its request, and
 * the channel's vector bound by the program to the transport's body:
 *
 *     using Tx = brio::DmaTxEngine<brio::DmaRequestOf<brio::DmaRequest::usart1_tx>::channel>;
 *     using Rx = brio::DmaRxEngine<brio::DmaRequestOf<brio::DmaRequest::usart1_rx>::channel>;
 *     using Serial = brio::Uart<1, P, 64, 128, Tx, Rx>;
 *
 *     BRIO_CH32_VECTOR(dma1_channel5_handler) {
 *         if (Serial::dma_isr()) { brio::post<SerialLines>(brio::RxActivity{}); }
 *     }
 *     BRIO_CH32_VECTOR(dma1_channel4_handler) { (void)Serial::dma_isr(); }
 *
 * THE CHANNEL IS THE REQUEST: the table of 9.2.3 wires each peripheral event to
 * one channel, ch32x035/dma_engine.hpp carries it, and a transport refuses an
 * engine on any other channel.
 *
 * WHAT THE FAMILY ADDS TO THE VERSION, each measured (docs/ch32x035/dma.md says
 * how):
 *
 *  - In Sleep the controller moves nothing, so the kernel's idle asks
 *    Dma::any_working() and stays awake while a channel is enabled and circular
 *    or with items left: a circular receive ring keeps the core from sleeping
 *    at all.
 *  - A copy does not give way. The arbiter serves the highest level asking, the
 *    lower channel between equals, and a memory-to-memory channel asks without
 *    a pause: what it outranks moves nothing until its block is over.
 *  - A transfer to or from a hole of the memory map ends as a block like any
 *    other, TEIF down, and so does a write into the flash. An error comes from
 *    the address just past a memory's end.
 *  - A store into the registers of an enabled channel is dropped, the
 *    peripheral address's included.
 *
 * Not bound here: the driver's player and its two-buffer source
 * (BdmaV1LoopEngine, BdmaV1PingPongEngine), which no driver of this family
 * takes yet.
 */

#pragma once

#include <stdint.h>

#include "ch32x035/chip.hpp"
#include "ch32x035/device.hpp"
#include "ch32x035/dma_engine.hpp"
#include "ch32x035/dma_working.hpp"
#include "ch32x035/pfic.hpp"
#include "st/bdma_v1.hpp"
#include "wch/dma_engines.hpp"

namespace brio {

/// The interrupt line of a channel: one each.
constexpr Irq dma_channel_irq(uint8_t ch) {
    return ch == 8u ? Irq::dma1_channel8
                    : static_cast<Irq>(static_cast<uint8_t>(Irq::dma1_channel1) + (ch - 1u));
}

/// The CH32X035's one instance of the block (BdmaV1Chip, st/bdma_v1.hpp).
struct Ch32x035Dma : Ch32x035Chip, BdmaV1Book {
    template <uint8_t n>
    static constexpr uint8_t dma_channels() {
        return n == 1u ? dma_channel_count : uint8_t{0};
    }
    template <uint8_t n>
    [[gnu::always_inline]] static BdmaV1Regs::Block<Word>& dma_regs() {
        return dma_block();
    }
    template <uint8_t n>
    static void dma_clock(bool on) {
        if (on) {
            rcc()->AHBPCENR |= rcc_hb_dma1;
        } else {
            rcc()->AHBPCENR &= ~rcc_hb_dma1;
        }
    }
    template <uint8_t n>
    static bool dma_clock() {
        return dma_clock_open();
    }
    /// RCC has no reset bit for the controller, so its registers are written
    /// back to what a reset leaves in them.
    template <uint8_t n>
    static void dma_reset() {
        dma_block_reset(dma_block(), dma_channel_count);
    }
    template <uint8_t n>
    static constexpr Irq dma_irq(uint8_t ch) {
        return dma_channel_irq(ch);
    }
    /// A request is wired to its channel.
    template <uint8_t n, uint8_t ch>
    [[gnu::always_inline]] static void dma_route(uint8_t) {}
    static uint32_t dma_address(const volatile void* at) {
        return static_cast<uint32_t>(reinterpret_cast<uintptr_t>(at));
    }

    // What a CH32 answers otherwise than BdmaV1Book.
    /// Measured: a copy is served by its level and number alone, and what it
    /// outranks waits for its end (docs/ch32x035/dma.md).
    static constexpr bool dma_copies_give_way = false;
    /// The manual says that an error clears EN and no more.
    static constexpr bool dma_error_holds = false;
    /// What can be written "only when the DMA channel is turned off" (the note
    /// of 9.2.1): these, the count and the two addresses, and no more.
    static constexpr uint32_t dma_held_fields =
        BdmaV1Regs::Ccr::dir | BdmaV1Regs::Ccr::circ | BdmaV1Regs::Ccr::pinc | BdmaV1Regs::Ccr::minc;
    static constexpr bool dma_holds_addresses = true;
};

static_assert(BdmaV1Chip<Ch32x035Dma>);

// ---- the names a program uses ------------------------------------------------------

/// The controller: the driver's BdmaV1 by the names of a family with one.
struct Dma : BdmaV1<Ch32x035Dma, 1> {
    static void open() { bus_clock(true); }
    static bool is_open() { return bus_clock(); }
    /// Whether any channel is moving data or waiting to (ch32x035/dma_working.hpp).
    static bool any_working() { return dma_channels_working(); }
};

using DmaChannelConfig = BdmaV1Config<DmaPriority>;
using DmaTransfer = BdmaV1Transfer<DmaPriority>;
constexpr bool dma_channel_config_valid(const DmaChannelConfig& c) { return bdma_v1_config_valid(c); }
constexpr bool dma_transfer_valid(const DmaTransfer& t) { return bdma_v1_transfer_valid(t); }

template <uint8_t ch, typename Owner = DmaHandOwner<ch>>
using DmaChannel = WchDmaChannel<Ch32x035Dma, 1, ch, Owner>;
template <uint8_t ch, typename Elem = uint8_t>
using DmaTxEngine = WchDmaTxEngine<Ch32x035Dma, 1, ch, Elem, DmaTxOwner<ch>>;
template <uint8_t ch, typename Elem = uint8_t>
using DmaRxEngine = WchDmaRxEngine<Ch32x035Dma, 1, ch, Elem, DmaRxOwner<ch>>;
/// The beat is the pointers' own type, at most `Elem`.
template <uint8_t ch, typename Elem = uint32_t>
using DmaCopyEngine = WchDmaCopyEngine<Ch32x035Dma, 1, ch, Elem>;

} // namespace brio
