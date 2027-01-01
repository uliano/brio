/*
 * usart.hpp
 *
 * The serial ports of the CH32X035 series: USART1 to USART4, each a full USART.
 * This file is the family's table of them - where the registers are, which bus,
 * gate, interrupt line, DMA channels and pads each has - over the driver of
 * WCH's USART, version 1 (brio/wch/usart_v1.hpp, whose header says how the port
 * behaves; docs/wch/usart_v1.md is the page, docs/ch32x035/usart.md the chip's
 * facts).
 *
 * The smallest use, a console on USART2's default pads:
 *
 *     using P = brio::Ch32x035Platform<>;
 *     using Serial = brio::Uart<2, P>;   // USART2 on PA2/PA3, 8N1, rings 64/64
 *     constexpr Serial serial;           // the tag of print(serial, ...)
 *
 *     BRIO_CH32_VECTOR(usart2_handler) { (void)Serial::isr(); }
 *
 *     Serial::init(clock, 115200);       // in main, after the clock task's init()
 *     brio::print(serial, "hello", brio::crlf);   // interrupts enabled
 *
 * TWO BUSES, ONE CLOCK. USART1 is on PB2 and the others on PB1, and neither has
 * a prescaler: every port counts its divisor in HCLK (14.3).
 *
 * WHICH PORTS A PART HAS is the part's table (device::has_usart): the 20-pin
 * packages have no USART1, bonding no column of it with both TX and RX.
 *
 * A PORT'S PADS are a remap code's column (afio.hpp), the `remap` parameter.
 * Code 0 is not written: the reset column is there already. A column is a
 * port's where its TX pad may be driven - a pad that shares its package pin
 * with another may not (pin.hpp) - and its RX pad is brought out. Columns with a
 * pad of the debug port, USART3's code 1 and USART4's codes 4 and 6, are refused
 * by init() while the two-wire port is on (Afio::debug_port_enabled()).
 *
 * ONE WIRE IS DRIVEN PUSH-PULL: the only alternate output of this series
 * (pin.hpp), where 14.5 asks for the TX pad "in output mode plus pull". Two
 * talkers can therefore fight, and whose turn it is is the program's.
 */

#pragma once

#include <stdint.h>

#include "ch32x035/afio.hpp"
#include "ch32x035/chip.hpp"
#include "ch32x035/clock.hpp"
#include "ch32x035/device.hpp"
#include "ch32x035/dma_engine.hpp"
#include "ch32x035/pfic.hpp"
#include "ch32x035/pin.hpp"
#include "util/clock.hpp"
#include "util/placement.hpp"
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

/// All the pads of a remap code's column.
constexpr UsartPadSet usart_column_for(uint8_t n, uint8_t code = 0) { return afio_usart_pads(n, code); }
constexpr UsartPads usart_pads_for(uint8_t n, uint8_t code = 0) {
    const UsartPadSet p = usart_column_for(n, code);
    return UsartPads{p.tx, p.rx};
}

/// Whether a transport can use the column on this part.
constexpr bool usart_remap_valid(uint8_t n, uint8_t code) {
    const UsartPadSet p = usart_column_for(n, code);
    return afio_remap_has_code(usart_remap_of(n), code) && pad_can_drive(p.tx) && pad_bonded(p.rx);
}

/// Whether a column's TX or RX is one of the debug port's two pads.
constexpr bool usart_column_on_debug_port(uint8_t n, uint8_t code) {
    const UsartPadSet p = usart_column_for(n, code);
    const Pad dio{debug_swdio_port, debug_swdio_pin};
    const Pad clk{debug_swclk_port, debug_swclk_pin};
    return p.tx == dio || p.tx == clk || p.rx == dio || p.rx == clk;
}

// ---- the instances ---------------------------------------------------------------------

constexpr Bus usart_bus_for(uint8_t n) { return n == 1 ? Bus::pb2 : Bus::pb1; }

/// An instance's bit in its bus's gate register and in the reset register.
constexpr uint32_t usart_gate_for(uint8_t n) {
    return n == 1 ? rcc_pb2_usart1 :
           n == 2 ? rcc_pb1_usart2 :
           n == 3 ? rcc_pb1_usart3 :
           n == 4 ? rcc_pb1_usart4 : 0;
}
constexpr Irq usart_irq_for(uint8_t n) {
    return n == 1 ? Irq::usart1 : n == 2 ? Irq::usart2 : n == 3 ? Irq::usart3 : Irq::usart4;
}

/// The answers to the driver's questions (WchUsartV1Chip).
struct Ch32x035Usart : Ch32x035Chip {
    template <uint8_t n>
    static constexpr bool present() { return n >= 1u && n <= 4u && device::has_usart(n); }
    template <uint8_t n>
    [[gnu::always_inline]] static WchUsartV1Regs::Block<Word>& regs() {
        return *reinterpret_cast<WchUsartV1Regs::Block<Word>*>(usart_base_for(n));
    }
    template <uint8_t n>
    static constexpr Irq irq() { return usart_irq_for(n); }
    /// Chapter 14 gives every instance CK, CTS and RTS.
    template <uint8_t n>
    static constexpr WchUsartV1Features features() {
        return {.synchronous = true, .smartcard = true, .flow_control = true};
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
    static constexpr bool column_exists(uint8_t code) { return usart_remap_valid(n, code); }
    template <uint8_t n, uint8_t code>
    static bool column_taken() {
        if constexpr (usart_column_on_debug_port(n, code)) {
            return Afio::debug_port_enabled();
        } else {
            return false;
        }
    }
    template <uint8_t n>
    static bool route(uint8_t code) { return Afio::remap(usart_remap_of(n), code); }
    static constexpr bool routes_reset_column = false;

    static constexpr bool drives(PinSel pad) { return pad_can_drive(pad); }
    static constexpr bool bonded(PinSel pad) { return pad_bonded(pad); }
    template <PinSel pad>
    static void tx_pad(bool) { Pad<pad>::function(); }
    template <PinSel pad>
    static void rx_pad() { (void)Pad<pad>::input(); }
    template <PinSel pad>
    static void rts_pad() { Pad<pad>::function(); }
    /// Pulled up: with no peer the port is held, not free to send.
    template <PinSel pad>
    static void cts_pad() { (void)Pad<pad>::input(PinPull::up); }

    template <typename Engine, uint8_t n, bool transmit>
    static consteval bool engine_placed() {
        return Engine::channel == (transmit ? usart_dma_tx_channel(n) : usart_dma_rx_channel(n));
    }

    template <uint8_t n, typename Clock>
    static constexpr uint32_t bus_hz(Clock clock) { return clock_hz(clock); }
    template <uint8_t n>
    static constexpr uint32_t bus_hz_at(uint32_t hclk) { return hclk; }

    /// Not measured on this family (docs/ch32x035/usart.md, "Not covered yet"),
    /// so a port with no transmit engine keeps the byte loop.
    static constexpr uint32_t copy_crossover = 16;
    static constexpr bool copy_without_engine = false;
    /// Measured on the CH32X035F8U6 at 48 MHz, a gapless run into the interrupt
    /// receiver: 2 Mbaud from the flash and 2.4 with isr() in SRAM.
    static constexpr bool isr_placed = true;
};

static_assert(WchUsartV1Chip<Ch32x035Usart>);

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
consteval WchUsartV1Options<Ch32x035Usart> usart_options(const UartFormat& f, const UartOptions& o) {
    return {.format = f, .half_duplex = o.half_duplex, .rts = o.rts, .cts = o.cts, .rx_priority = o.rx_priority};
}

/// Serial instance `n`: the chapter, one verb per register fact.
template <uint8_t n>
struct Usart : WchUsartV1<Ch32x035Usart, n> {
    static constexpr Bus bus = usart_bus_for(n);
    static constexpr UsartPads pads = usart_pads_for(n);
    static constexpr uint8_t dma_tx_channel = usart_dma_tx_channel(n);
    static constexpr uint8_t dma_rx_channel = usart_dma_rx_channel(n);
};

/// The byte transport on instance `instance`.
template <uint8_t instance, typename P, uint16_t rx_size = 64, uint16_t tx_size = 64, UartFormat format = {},
          typename TxEngine = NoDmaEngine, typename RxEngine = NoDmaEngine, uint8_t remap = 0, UartOptions opts = {},
          typename Placement = InFlash>
using Uart = WchUsartV1Uart<Ch32x035Usart, Usart<instance>, P, rx_size, tx_size, TxEngine, RxEngine, remap,
                            usart_options(format, opts), Placement>;

} // namespace brio
