/*
 * usart.hpp
 *
 * The serial ports of the CH32V203 and the CH32V303: up to eight, USART1 to
 * USART3 and UART4 to UART8. This file is the family's table of them - where
 * the registers are, which bus, gate, interrupt line, DMA channels and pads
 * each has, which are full USARTs - over the driver of WCH's USART, version 1
 * (brio/wch/usart_v1.hpp, whose header says how the port behaves;
 * docs/wch/usart_v1.md is the page, docs/ch32vx03/usart.md the chip's facts).
 *
 * The smallest use, a console on USART1's default pads:
 *
 *     using P = brio::Ch32vx03Platform<>;
 *     using Serial = brio::Uart<1, P>;   // USART1 on PA9/PA10, 8N1, rings 64/64
 *     constexpr Serial serial;           // the tag of print(serial, ...)
 *
 *     BRIO_CH32_VECTOR(usart1_handler) { (void)Serial::isr(); }
 *
 *     Serial::init(clock, 115200);       // in main, after the clock task's init()
 *     brio::print(serial, "hello", brio::crlf);   // interrupts enabled
 *
 * TWO BUSES. USART1 is on PB2 and counts its divisor in PCLK2, the others on
 * PB1 and in PCLK1, which clock.hpp keeps at 72 MHz or less: at a core clock
 * above that the two rates differ.
 *
 * WHICH PORTS A PART HAS is the part's table (device::has_usart), and not
 * always the first n of them. WHICH IS A FULL USART, with the synchronous
 * clock, the smartcard and the flow-control pair, is the part's too
 * (device::usart_full): the CH32V203C8's fourth port is one, the CH32V203RB's
 * and the CH32V303's a UART4, and the fifth to the eighth are UARTs everywhere
 * (chapter 18's opening, and the data sheet's pin table).
 *
 * A PORT'S PADS are a remap code's column (afio.hpp), the `remap` parameter.
 * Code 0 is not written: the reset column is there already. Two columns have a
 * pad of the debug port, USART3's code 2 and UART8's code 1, and init() refuses
 * them while the two-wire port is on (Afio::debug_port_enabled()).
 *
 * THE LOT'S REGISTERS (18.10.1, 18.10.4, 18.10.8): CTLR4 with the mark and
 * space parity, CTLR1's short words, STATR's MS_ERR and RX_BUSY belong to the
 * CH32V30x_D8 "with the penultimate sixth digit of the lot number not being
 * zero". The verbs exist on the CH32V303 alone and ask the die. Two were
 * measured. The CH32V303VCT6 has none of the four: CTLR4's address read zero on
 * USART2 and UART4 and moved nothing when written, M_EXT did not keep a code,
 * RX_BUSY never rose under a frame. The CH32V303CBT6 has them all, on USART2 and
 * on USART3.
 */

#pragma once

#include <stdint.h>

#include "ch32vx03/afio.hpp"
#include "ch32vx03/chip.hpp"
#include "ch32vx03/clock.hpp"
#include "ch32vx03/device.hpp"
#include "ch32vx03/dma_engine.hpp"
#include "ch32vx03/pfic.hpp"
#include "ch32vx03/pin.hpp"
#include "util/clock.hpp"
#include "wch/usart_v1.hpp"

namespace brio {

// ---- the pads ------------------------------------------------------------------------

/// The two pads of a transport, out of the five a column carries.
struct UsartPads {
    Pad tx;
    Pad rx;
};

/// The AFIO field an instance's column is selected by.
constexpr Remap usart_remap_of(uint8_t n) { return afio_usart_remap(n); }

/// All the pads of a remap code's column (tables 10-23 to 10-31).
constexpr UsartPadSet usart_column_for(uint8_t n, uint8_t code = 0) { return afio_usart_pads(n, code); }
constexpr UsartPads usart_pads_for(uint8_t n, uint8_t code = 0) {
    const UsartPadSet p = usart_column_for(n, code);
    return UsartPads{p.tx, p.rx};
}

/// Whether this part has the column: the device class has the code and the
/// package brings one of its pads out at least.
constexpr bool usart_remap_valid(uint8_t n, uint8_t code) { return afio_remap_has_code(usart_remap_of(n), code); }

/// Whether a column's TX or RX is one of the debug port's two pads.
constexpr bool usart_column_on_debug_port(uint8_t n, uint8_t code) {
    const UsartPadSet p = usart_column_for(n, code);
    const Pad dio{device::debug_swdio_port, device::debug_swdio_pin};
    const Pad clk{device::debug_swclk_port, device::debug_swclk_pin};
    return p.tx == dio || p.tx == clk || p.rx == dio || p.rx == clk;
}

// ---- the instances ---------------------------------------------------------------------

constexpr Bus usart_bus_for(uint8_t n) { return n == 1 ? Bus::pb2 : Bus::pb1; }

/// An instance's bit in RCC_PB2PCENR or RCC_PB1PCENR (3.4.7, 3.4.8) and in the
/// reset register beside it.
constexpr uint32_t usart_gate_for(uint8_t n) {
    return n == 1 ? rcc_pb2_usart1 :
           n == 2 ? rcc_pb1_usart2 :
           n == 3 ? rcc_pb1_usart3 :
           n == 4 ? rcc_pb1_uart4 :
           n == 5 ? rcc_pb1_uart5 :
           n == 6 ? rcc_pb1_uart6 :
           n == 7 ? rcc_pb1_uart7 :
           n == 8 ? rcc_pb1_uart8 : 0;
}

/// The instance's interrupt line, irq_none for one the part's class has not got.
constexpr Irq usart_irq_for(uint8_t n) {
    return n == 1 ? Irq::usart1 :
           n == 2 ? Irq::usart2 :
           n == 3 ? Irq::usart3 :
           n == 4 ? Irq::uart4 :
           n == 5 ? Irq::uart5 :
           n == 6 ? Irq::uart6 :
           n == 7 ? Irq::uart7 : Irq::uart8;
}

/// The controller and the channel each request is wired to (11.2.3; the request
/// table is dma_engine.hpp's), the empty slot for an instance the part has not
/// got.
constexpr DmaSlot usart_dma_tx_slot(uint8_t n) {
    return n == 1 ? dma_request_channel(DmaRequest::usart1_tx) :
           n == 2 ? dma_request_channel(DmaRequest::usart2_tx) :
           n == 3 ? dma_request_channel(DmaRequest::usart3_tx) :
           n == 4 ? dma_request_channel(DmaRequest::uart4_tx) :
           n == 5 ? dma_request_channel(DmaRequest::uart5_tx) :
           n == 6 ? dma_request_channel(DmaRequest::uart6_tx) :
           n == 7 ? dma_request_channel(DmaRequest::uart7_tx) :
           n == 8 ? dma_request_channel(DmaRequest::uart8_tx) : DmaSlot{};
}
constexpr DmaSlot usart_dma_rx_slot(uint8_t n) {
    return n == 1 ? dma_request_channel(DmaRequest::usart1_rx) :
           n == 2 ? dma_request_channel(DmaRequest::usart2_rx) :
           n == 3 ? dma_request_channel(DmaRequest::usart3_rx) :
           n == 4 ? dma_request_channel(DmaRequest::uart4_rx) :
           n == 5 ? dma_request_channel(DmaRequest::uart5_rx) :
           n == 6 ? dma_request_channel(DmaRequest::uart6_rx) :
           n == 7 ? dma_request_channel(DmaRequest::uart7_rx) :
           n == 8 ? dma_request_channel(DmaRequest::uart8_rx) : DmaSlot{};
}
/// The channel numbers of those slots, 0 for none.
constexpr uint8_t usart_dma_tx_channel(uint8_t n) { return usart_dma_tx_slot(n).channel; }
constexpr uint8_t usart_dma_rx_channel(uint8_t n) { return usart_dma_rx_slot(n).channel; }

/// The rate of an instance's bus under a clock type.
template <uint8_t instance, typename C>
constexpr uint32_t usart_bus_hz(C) {
    if constexpr (C::is_static) {
        return instance == 1u ? C::pclk2_hz : C::pclk1_hz;
    } else {
        return instance == 1u ? C::pclk2_hz() : C::pclk1_hz();
    }
}
/// The same for a core clock: what a dynamic clock hands its users, before the
/// prescalers of the new rate are in the RCC.
template <uint8_t instance>
constexpr uint32_t usart_bus_hz_at(uint32_t hclk) {
    return instance == 1u ? pclk2_hz_at(hclk) : pclk1_hz_at(hclk);
}

/// Whether this device class can have the lot's registers; the die says.
inline constexpr bool usart_class_has_lot_registers = device::device_class == DeviceClass::v30x_d8;

/// The answers to the driver's questions (WchUsartV1Chip).
struct Ch32vx03Usart : Ch32vx03Chip {
    template <uint8_t n>
    static constexpr bool present() { return n >= 1u && n <= 8u && device::has_usart(n) && usart_base_for(n) != 0u; }
    template <uint8_t n>
    [[gnu::always_inline]] static WchUsartV1Regs::Block<Word>& regs() {
        return *reinterpret_cast<WchUsartV1Regs::Block<Word>*>(usart_base_for(n));
    }
    template <uint8_t n>
    static constexpr Irq irq() { return usart_irq_for(n); }
    template <uint8_t n>
    static constexpr WchUsartV1Features features() {
        return {.synchronous = device::usart_full(n),
                .smartcard = device::usart_full(n),
                .flow_control = device::usart_full(n),
                .lot_registers = usart_class_has_lot_registers};
    }

    template <uint8_t n>
    static void bus_clock(bool on) {
        if (on) {
            Rcc::enable(usart_bus_for(n), usart_gate_for(n));
        } else {
            Rcc::disable(usart_bus_for(n), usart_gate_for(n));
        }
    }
    template <uint8_t n>
    static bool bus_clock() { return Rcc::enabled(usart_bus_for(n), usart_gate_for(n)); }
    template <uint8_t n>
    static void reset() { (void)Rcc::reset(usart_bus_for(n), usart_gate_for(n)); }

    template <uint8_t n>
    static constexpr UsartPadSet column(uint8_t code) { return usart_column_for(n, code); }
    template <uint8_t n>
    static constexpr UsartPads pads(uint8_t code) { return usart_pads_for(n, code); }
    template <uint8_t n>
    static constexpr bool column_exists(uint8_t code) {
        return usart_remap_valid(n, code) && pad_bonded(usart_column_for(n, code).tx);
    }
    template <uint8_t n, uint8_t code>
    static bool column_taken() {
        if constexpr (usart_column_on_debug_port(n, code)) {
            return Afio::debug_port_enabled();
        } else {
            return false;
        }
    }
    template <uint8_t n>
    static bool route(uint8_t code) {
        Afio::clock_on();
        return Afio::remap(usart_remap_of(n), code);
    }
    static constexpr bool routes_reset_column = false;

    static constexpr bool drives(PinSel pad) { return pad_bonded(pad); }
    static constexpr bool bonded(PinSel pad) { return pad_bonded(pad); }
    /// One wire is open drain against an external pull-up (18.5).
    template <PinSel pad>
    static void tx_pad(bool one_wire) {
        Pad<pad>::function(one_wire ? PinDrive::open_drain : PinDrive::push_pull);
    }
    template <PinSel pad>
    static void rx_pad() { Pad<pad>::input(); }
    template <PinSel pad>
    static void rts_pad() { Pad<pad>::function(); }
    /// Pulled up: with no peer the port is held, not free to send.
    template <PinSel pad>
    static void cts_pad() { Pad<pad>::input(PinPull::up); }

    template <typename Engine, uint8_t n, bool transmit>
    static consteval bool engine_placed() {
        return dma_engine_slot<Engine>() == (transmit ? usart_dma_tx_slot(n) : usart_dma_rx_slot(n));
    }

    template <uint8_t n, typename Clock>
    static constexpr uint32_t bus_hz(Clock clock) { return usart_bus_hz<n>(clock); }
    template <uint8_t n>
    static constexpr uint32_t bus_hz_at(uint32_t hclk) { return usart_bus_hz_at<n>(hclk); }

    /// Measured at 144 MHz, cycles a copy into the ring: the byte loop is 7 a
    /// byte on both parts, 117 for 16 bytes and 145 for 20; memcpy with the two
    /// ends aligned alike 71 and 79 on the CH32V203, 56 and 63 on the CH32V303,
    /// and with the destination a byte past a word, the dearest case, 143 and
    /// 134, 119 and 119. The ends are aligned alike one time in four: taken so,
    /// memcpy is ahead from 20 bytes on the CH32V203 and from 16 on the
    /// CH32V303.
    static constexpr uint32_t copy_crossover = 20;
    static constexpr bool copy_without_engine = true;
    /// No port of this family takes a placement.
    static constexpr bool isr_placed = false;
};

static_assert(WchUsartV1Chip<Ch32vx03Usart>);

// ---- the names a program writes -----------------------------------------------------

using UartBits = WchUsartV1Bits;
using UartParity = WchUsartV1Parity;
using UartStop = WchUsartV1Stop;
using UartFormat = WchUsartV1Format;
using MuteWake = WchUsartV1Wake;
using MuteConfig = WchUsartV1MuteConfig;
using LinConfig = WchUsartV1LinConfig;
using IrdaConfig = WchUsartV1IrdaConfig;
using UsartSyncConfig = WchUsartV1SyncConfig;
using SmartcardConfig = WchUsartV1SmartcardConfig;
using UsartMarkSpace = WchUsartV1MarkSpace;
using UsartShortWord = WchUsartV1ShortWord;

constexpr uint32_t usart_divisor(uint32_t bus_hz, uint32_t baud) { return wch_usart_v1_divisor(bus_hz, baud); }
constexpr bool usart_divisor_valid(uint32_t brr) { return wch_usart_v1_divisor_valid(brr); }
constexpr uint32_t usart_actual_baud(uint32_t bus_hz, uint32_t brr) { return wch_usart_v1_actual_baud(bus_hz, brr); }
constexpr uint32_t usart_min_hz(uint32_t baud) { return wch_usart_v1_min_hz(baud); }

/// The port beyond its frame, its rings and its engines.
struct UartOptions {
    bool half_duplex = false;    ///< one wire: the TX pad both ways, the RX pad released
    bool rts = false;            ///< the column's RTS pad, the receiver's
    bool cts = false;            ///< the column's CTS pad, the transmitter's
    DmaPriority rx_priority = DmaPriority::very_high;    ///< the receive engine's rank (docs/design/dma.md)
};
/// The frame and the options as the driver takes them.
consteval WchUsartV1Options<Ch32vx03Usart> usart_options(const UartFormat& f, const UartOptions& o) {
    return {.format = f, .half_duplex = o.half_duplex, .rts = o.rts, .cts = o.cts, .rx_priority = o.rx_priority};
}

/// Serial instance `n`: the chapter, one verb per register fact.
template <uint8_t n>
struct Usart : WchUsartV1<Ch32vx03Usart, n> {
    static constexpr Bus bus = usart_bus_for(n);
    static constexpr UsartPads pads = usart_pads_for(n);
    static constexpr DmaSlot dma_tx_slot = usart_dma_tx_slot(n);
    static constexpr DmaSlot dma_rx_slot = usart_dma_rx_slot(n);
    static constexpr uint8_t dma_tx_channel = dma_tx_slot.channel;
    static constexpr uint8_t dma_rx_channel = dma_rx_slot.channel;
};

/// The byte transport on instance `instance`.
template <uint8_t instance, typename P, uint16_t rx_size = 64, uint16_t tx_size = 64, UartFormat format = {},
          typename TxEngine = NoDmaEngine, typename RxEngine = NoDmaEngine, uint8_t remap = 0, UartOptions opts = {}>
using Uart = WchUsartV1Uart<Ch32vx03Usart, Usart<instance>, P, rx_size, tx_size, TxEngine, RxEngine, remap,
                            usart_options(format, opts)>;

} // namespace brio
