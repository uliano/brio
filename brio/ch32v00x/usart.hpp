/*
 * usart.hpp
 *
 * The serial ports of the CH32V00x: USART1, and USART2 on the CH32V005, 006
 * and 007. This file is the family's table of them - where the registers are,
 * which gate, interrupt line, DMA channels and pads each has, and what its
 * block can do - over the driver of WCH's USART, version 1
 * (brio/wch/usart_v1.hpp, whose header says how the port behaves;
 * docs/wch/usart_v1.md is the page, docs/ch32v00x/usart.md the chip's facts).
 *
 * The smallest use, a console's glue:
 *
 *     using P = brio::Ch32v00xPlatform<>;
 *     using Serial = brio::Uart<1, P>;   // USART1 on PD5/PD6, 8N1, rings 64/64
 *     constexpr Serial serial;           // the tag of print(serial, ...)
 *
 *     BRIO_CH32_VECTOR(usart1_handler) { (void)Serial::isr(); }
 *
 *     Serial::init(clock, 115200);       // in main, after SysClock::init()
 *     brio::print(serial, "hello", brio::crlf);   // interrupts enabled
 *
 * Both ports count their divisor in HCLK (CH32V00XRM 14.3, CH32V003RM 12.3) and
 * have their gate and their reset in the PB2 registers, though USART2's own
 * registers are on PB1.
 *
 * A PORT'S PADS are a remap code's column (afio.hpp), the `remap` parameter,
 * which init() writes for every code, 0 included. USART2's code 0 has its TX on
 * PA7, the CH32V006K8's reset pin, and is refused.
 *
 * WHAT THE CHAPTERS DIFFER IN. The CH32V006's has no synchronous clock and no
 * smartcard: CTLR2 bits 11 to 7, CTLR3 bits 5 and 4 and GPR's upper half are
 * reserved (14.8.5 to 14.8.7), and written on the CH32V006K8U6 they do not
 * stick. The CH32V003's has both (12.4, 12.6).
 *
 * ONE WIRE IS A BUS HERE, NOT A LOOP. Under HDSEL the receiver listens on the TX
 * pad and hears a peer that drives the wire, but not the port's own frames
 * (measured on the CH32V006K8U6 six ways: push-pull or open drain, the RX pad
 * released, floating, pulled or handed to the function). The pad is open drain
 * and the wire's pull-up the board's.
 */

#pragma once

#include <stdint.h>

#include "ch32v00x/afio.hpp"
#include "ch32v00x/chip.hpp"
#include "ch32v00x/device.hpp"
#include "ch32v00x/dma_engine.hpp"
#include "ch32v00x/pfic.hpp"
#include "ch32v00x/pin.hpp"
#include "util/clock.hpp"
#include "util/placement.hpp"
#include "wch/usart_v1.hpp"

namespace brio {

// ---- the pads ------------------------------------------------------------------------

/// The two pads of a transport, as a program prints them.
struct UsartPads {
    char tx_port;
    uint8_t tx_pin;
    char rx_port;
    uint8_t rx_pin;
};

/// All the pads of a remap code's column (tables 7-10 and 7-11), all absent for
/// an instance the part has not got.
constexpr UsartPadSet usart_column_for(uint8_t instance, uint8_t remap = 0) {
    return instance == 1u ? afio_usart1_pads(remap) : instance == 2u ? afio_usart2_pads(remap) : UsartPadSet{};
}
constexpr UsartPads usart_pads_for(uint8_t instance, uint8_t remap = 0) {
    const UsartPadSet p = usart_column_for(instance, remap);
    return UsartPads{p.tx.port, p.tx.pin, p.rx.port, p.rx.pin};
}

/// The codes a transport takes: USART1's all, USART2's from 1.
constexpr bool usart_remap_valid(uint8_t instance, uint8_t remap) {
    return instance == 1u ? remap < afio_usart1_codes : instance == 2u && remap >= 1u && remap < afio_usart2_codes;
}

/// Whether this package brings the column's TX out on a pin of its own, and its
/// RX at all.
constexpr bool usart_pads_bonded(uint8_t instance, uint8_t remap) {
    const UsartPadSet c = usart_column_for(instance, remap);
    return pad_can_drive(c.tx) && pad_bonded(c.rx);
}

// ---- the instances ---------------------------------------------------------------------

/// Where an instance's registers are; 0 for one the part has not got.
constexpr uint32_t usart_base_for(uint8_t instance) {
    return instance == 1 ? pb2_base + 0x3800 : (instance == 2 && device::has_usart2) ? pb1_base + 0x4400 : 0;
}
/// An instance's bit in PB2PCENR and PB2PRSTR.
constexpr uint32_t usart_clock_for(uint8_t instance) {
    return instance == 1 ? rcc_pb2_usart1 : instance == 2 ? rcc_pb2_usart2 : 0;
}
constexpr Irq usart_irq_for(uint8_t instance) { return instance == 2 ? Irq::usart2 : Irq::usart1; }

/// The DMA channel each request is wired to (table 8-2), 0 for none.
constexpr uint8_t usart_dma_tx_channel(uint8_t instance) { return instance == 1 ? 4 : instance == 2 ? 6 : 0; }
constexpr uint8_t usart_dma_rx_channel(uint8_t instance) { return instance == 1 ? 5 : instance == 2 ? 7 : 0; }

/// The CH32V00x's answers to the driver's questions (WchUsartV1Chip).
struct Ch32v00xUsart : Ch32v00xChip {
    template <uint8_t n>
    static constexpr bool present() { return usart_base_for(n) != 0u; }
    template <uint8_t n>
    [[gnu::always_inline]] static WchUsartV1Regs::Block<Word>& regs() {
        return *reinterpret_cast<WchUsartV1Regs::Block<Word>*>(usart_base_for(n));
    }
    template <uint8_t n>
    static constexpr Irq irq() { return usart_irq_for(n); }
    template <uint8_t n>
    static constexpr WchUsartV1Features features() {
        return {.synchronous = device::usart_has_synchronous,
                .smartcard = device::usart_has_smartcard,
                .flow_control = true};
    }

    template <uint8_t n>
    static void bus_clock(bool on) {
        if (on) {
            rcc()->PB2PCENR |= usart_clock_for(n);
        } else {
            rcc()->PB2PCENR &= ~usart_clock_for(n);
        }
    }
    template <uint8_t n>
    static bool bus_clock() { return (rcc()->PB2PCENR & usart_clock_for(n)) != 0u; }
    template <uint8_t n>
    static void reset() {
        rcc()->PB2PRSTR |= usart_clock_for(n);
        rcc()->PB2PRSTR &= ~usart_clock_for(n);
    }

    template <uint8_t n>
    static constexpr UsartPadSet column(uint8_t code) { return usart_column_for(n, code); }
    template <uint8_t n>
    static constexpr UsartPads pads(uint8_t code) { return usart_pads_for(n, code); }
    template <uint8_t n>
    static constexpr bool column_exists(uint8_t code) {
        return usart_remap_valid(n, code) && pad_can_drive(usart_column_for(n, code).tx);
    }
    /// Nothing is refused here: a column on PD1, the debug port's one wire,
    /// takes the probe away at its init(), which is the program's to know.
    template <uint8_t n, uint8_t code>
    static bool column_taken() { return false; }
    template <uint8_t n>
    static bool route(uint8_t code) {
        if constexpr (n == 1u) {
            Afio::remap_usart1(code);
        } else {
            Afio::remap_usart2(code);
        }
        return true;
    }
    static constexpr bool routes_reset_column = true;

    static constexpr bool drives(PinSel pad) { return pad_can_drive(pad); }
    static constexpr bool bonded(PinSel pad) { return pad_bonded(pad); }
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
        return Engine::channel == (transmit ? usart_dma_tx_channel(n) : usart_dma_rx_channel(n));
    }

    template <uint8_t n, typename Clock>
    static constexpr uint32_t bus_hz(Clock clock) { return clock_hz(clock); }
    template <uint8_t n>
    static constexpr uint32_t bus_hz_at(uint32_t hclk) { return hclk; }

    /// Measured on the CH32V006 at 48 MHz, cycles a copy into the ring: the byte
    /// loop is 15 or 18 a byte by where it lies behind the flash's two wait
    /// states, 249 or 291 for 16 bytes and 309 or 363 for 20; memcpy 144 to 152
    /// and 159 to 167 with the two ends aligned alike, 285 to 293 and 309 to 317
    /// with the destination a byte past a word, the dearest case. The ring's head
    /// is at any offset of its word, so memcpy is ahead from 20 bytes on.
    static constexpr uint32_t copy_crossover = 20;
    static constexpr bool copy_without_engine = true;
    /// isr() is not placed: a call into SRAM and the return into the flash cost
    /// its short body more than SRAM saves it (measured, docs/ch32v00x/usart.md).
    static constexpr bool isr_placed = false;
};

static_assert(WchUsartV1Chip<Ch32v00xUsart>);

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

/// The port beyond its rings and its engines, the frame among it.
using UartOptions = WchUsartV1Options<Ch32v00xUsart>;

/// Serial instance `n`: the chapter, one verb per register fact.
template <uint8_t n>
struct Usart : WchUsartV1<Ch32v00xUsart, n> {
    static constexpr uint8_t dma_tx_channel = usart_dma_tx_channel(n);
    static constexpr uint8_t dma_rx_channel = usart_dma_rx_channel(n);
};

/// The byte transport on instance `instance`.
template <uint8_t instance, typename P, uint16_t rx_size = 64, uint16_t tx_size = 64, typename TxEngine = NoDmaEngine,
          typename RxEngine = NoDmaEngine, uint8_t remap = 0, UartOptions opts = {}, typename Placement = InFlash>
using Uart = WchUsartV1Uart<Ch32v00xUsart, Usart<instance>, P, rx_size, tx_size, TxEngine, RxEngine, remap, opts, Placement>;

} // namespace brio
