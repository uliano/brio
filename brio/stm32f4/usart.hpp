/*
 * usart.hpp
 *
 * The STM32F4's USART (RM0090 ch. 30, RM0390 ch. 25, RM0383 ch. 19, RM0386
 * ch. 30) as a serial port for a program: the console a program prints to, a
 * line-oriented link, a byte transport to another chip, or one of the protocol
 * shapes the peripheral offers (LIN, IrDA, smartcard, a synchronous master,
 * mute mode). The block is version 2 of ST's USART: its driver is
 * brio/st/usart_v2.hpp (docs/st/usart_v2.md), written once for every chip that
 * carries it, and this file is the STM32F4's table of its instances and the
 * names every program uses:
 *
 *  Usart<n>              the resource (UsartV2): one instance, one verb per
 *                        register fact;
 *  Uart<n, pins, ...>    the task (UsartV2Uart): the asynchronous byte
 *                        transport with a transmit ring and a receive ring
 *                        served by one interrupt body - every console's
 *                        personality, a ByteTransport for print() and
 *                        util/line_reader.hpp's LineReader.
 *
 * The smallest use, the console on USART1's PA9/PA10:
 *
 *   constexpr brio::UartPins console_pins{
 *       .tx = {'A', 9, brio::PinFunction::af7},    // USART1_TX
 *       .rx = {'A', 10, brio::PinFunction::af7},   // USART1_RX
 *   };
 *   using Serial = brio::Uart<1, console_pins>;
 *   extern "C" void USART1_IRQHandler() {
 *       if (Serial::isr()) { brio::post<SerialLines>(brio::RxActivity{}); }
 *   }
 *   if (!Serial::init(clock, 115200)) { for (;;) {} }   // after the clock task, before interrupts
 *
 * Who calls what, from which context, what waits and what masks is the
 * driver's to say (brio/st/usart_v2.hpp's opening comment): init() and
 * release() from setup, isr() from the program's handler for the instance's
 * vector, the transmit and receive verbs from the main context, never from an
 * interrupt handler.
 *
 * What the STM32F4 states, each in the table below:
 *  - the instances: USART1, 2, 3 and 6 are full; UART4, UART5, UART7..UART10,
 *    where a part has them, are given no synchronous mode, no smartcard, no
 *    half stop bits and no flow control (RM0090 30.5, table 148);
 *  - the clock BRR divides, which is the instance's bus: PCLK2 for USART1, 6
 *    and UART9, 10, PCLK1 for the rest. The two differ from HCLK at every rate
 *    above the buses' ceilings, so the divisor comes from the bus rate the
 *    clock type states. A port initialized before the clock task, with every
 *    bus still at the 16 MHz reset rate, speaks at the wrong rate until the
 *    bus is raised, and nothing refuses it;
 *  - the DMA placement: a request reaches the one or two cells (controller,
 *    stream, channel) its part's manual lists, so an engine slot is checked
 *    against that table at compile time, and on a part whose manual was not
 *    read it is refused;
 *  - one bit of a register through its bit-band alias (PM0214 2.2.5), one
 *    store no handler can split.
 */

#pragma once

#include <stdint.h>

#include <span>

#include "stm32f4xx.h"

#include "st/regs/usart_v2.hpp"
#include "st/usart_v2.hpp"
#include "stm32f4/chip.hpp"
#include "stm32f4/clock.hpp"
#include "stm32f4/device_tables.hpp"
#include "util/register.hpp"

namespace brio {

// ---- the words of a program ---------------------------------------------------------

using UartBits = UsartV2Bits;
using UartFormat = UsartV2Format;
constexpr uint16_t uart_data_mask(const UartFormat& f) { return usart_v2_data_mask(f); }
using UsartFlag = UsartV2Flag;
using MuteConfig = UsartV2MuteConfig;
using IrdaConfig = UsartV2IrdaConfig;
using UsartSyncConfig = UsartV2SyncConfig;
using SmartcardConfig = UsartV2SmartcardConfig;

/// The divisor with eight samples a bit, and the rate it gives.
constexpr std::optional<uint16_t> usart_brr_over8(uint32_t hz, uint32_t baud) { return usart_v2_brr_over8(hz, baud); }
constexpr uint32_t usart_actual_baud_over8(uint32_t hz, uint16_t brr) { return usart_v2_actual_baud_over8(hz, brr); }

/// The two pads of a link, each with the alternate function the data sheet
/// gives the signal on that pad (AF7 for USART1..3, AF8 for the rest, with the
/// exceptions its table lists).
using UartPins = UsartV2Pins<PinSel>;
constexpr bool uart_pins_valid(const UartPins& p) { return p.valid(); }
constexpr bool uart_pins_valid_single(const UartPins& p) { return p.valid_single(); }

// ---- the table --------------------------------------------------------------------------

/// The STM32F4's serial instances as the driver asks for them
/// (st/usart_v2.hpp's UsartV2Chip). Every answer reads
/// stm32f4/device_tables.hpp, so an instance a part does not have fails where
/// the resource is named.
struct Stm32f4Usart : Stm32f4Chip {
    using PinPull = brio::PinPull;
    using Options = UsartV2Options<Stm32f4Chip>;

    /// write_bulk()'s crossover to the runtime's memcpy, measured on the
    /// Cortex-M4 at 180 MHz (docs/stm32f4/usart.md, "The cost").
    static constexpr uint32_t copy_crossover = 12;
    static constexpr uint32_t dma_most_items = dma_max_items;

    template <uint8_t n>
    static constexpr bool present() { return usart_present(n); }
    template <uint8_t n>
    [[gnu::always_inline]] static UsartV2Regs::Block<Word>& regs() {
        return block_at<UsartV2Regs::Block<Word>>(usart_base(n));
    }
    template <uint8_t n>
    static constexpr IRQn_Type irq() { return usart_irq(n); }

    template <uint8_t n>
    static constexpr UsartV2Features features() {
        constexpr bool full = usart_is_full(n);
        return UsartV2Features{
            .full = full,
            .over8 = true,
            .one_bit = true,
            .half_stops = full,
            .synchronous = full,
            .smartcard = full,
            .flow_control = usart_has_flow_control(n),
        };
    }

    /// RCC_APB1ENR / RCC_APB2ENR and the reset registers, one mask for both.
    template <uint8_t n>
    static void bus_clock(bool on) {
        if constexpr (usart_on_apb2(n)) {
            Rcc::apb2_clock(usart_clock_mask(n), on);
        } else {
            Rcc::apb1_clock(usart_clock_mask(n), on);
        }
    }
    template <uint8_t n>
    static bool bus_clock() {
        if constexpr (usart_on_apb2(n)) {
            return Rcc::apb2_clock(usart_clock_mask(n));
        } else {
            return Rcc::apb1_clock(usart_clock_mask(n));
        }
    }
    template <uint8_t n>
    static void reset() {
        if constexpr (usart_on_apb2(n)) {
            Rcc::apb2_reset(usart_clock_mask(n));
        } else {
            Rcc::apb1_reset(usart_clock_mask(n));
        }
    }

    /// The bus rate: from the program's clock type; from a SYSCLK the clock is
    /// about to take, by its own prescaler rule; from a SYSCLK and the
    /// dividers in force.
    template <uint8_t n, typename Clock>
    static constexpr uint32_t bus_hz() { return apb_hz(Clock{}, usart_on_apb2(n)); }
    template <uint8_t n>
    static constexpr uint32_t bus_hz_at(uint32_t hz) { return apb_hz_at(hz, usart_on_apb2(n)); }
    template <uint8_t n>
    static uint32_t bus_hz_now(uint32_t hz) {
        return hz / (usart_on_apb2(n) ? Rcc::apb2_divider() : Rcc::apb1_divider());
    }

    /// The Cortex-M4's bit-band alias of the bit `mask` names (RM0390 2.2.5,
    /// PM0214 2.2.5: every peripheral of this family sits in the first megabyte
    /// from 0x4000_0000). A store there is a read-modify-write of that bit
    /// alone, done as one locked access: a handler cannot run between its read
    /// and its write, so nothing a handler does to the register's other bits is
    /// lost.
    template <uint32_t mask>
    [[gnu::always_inline]] static void assign_bit(Word& r, bool on) {
        static_assert(mask != 0u && (mask & (mask - 1u)) == 0u, "one bit");
        constexpr uint32_t bit = static_cast<uint32_t>(__builtin_ctz(mask));
        const uintptr_t a = reinterpret_cast<uintptr_t>(&r);
        *reinterpret_cast<volatile uint32_t*>(0x4200'0000u + (a - 0x4000'0000u) * 32u + bit * 4u) = on ? 1u : 0u;
    }

    /// The request is part of an engine's type (Stm32f4Chip::arm_engine).
    template <uint8_t n>
    static constexpr uint8_t dma_tx_request() { return 0; }
    template <uint8_t n>
    static constexpr uint8_t dma_rx_request() { return 0; }

    /// Whether an engine sits on a cell of the request mapping that carries
    /// the instance's request, false on a part class whose table was not read.
    template <typename E, uint8_t n, bool transmit>
    static consteval bool engine_placed() {
        return usart_dma_placement_valid(n, transmit, E::controller, E::stream, E::channel);
    }
    /// A stream moves data one way and has one FIFO.
    template <typename Tx, typename Rx>
    static consteval bool engines_distinct() {
        return Tx::controller != Rx::controller || Tx::stream != Rx::stream;
    }
    template <typename E>
    [[gnu::always_inline]] static bool launch(std::span<const uint8_t> run) {
        return E::start_claimed(run);
    }
    template <typename E>
    static bool arm_ring(volatile void* data, uint8_t, std::span<uint8_t> storage, DmaPriority level) {
        return E::arm(data, storage, level);
    }
    template <typename E>
    [[gnu::always_inline]] static uint8_t service_ring() {
        return E::service_ring();
    }
};

static_assert(UsartV2Chip<Stm32f4Usart>);

// ---- the public names ----------------------------------------------------------------------

/// Whether two engines of one transport use two different streams, an empty
/// slot using none. The transport asks it of its own two slots.
template <typename Tx, typename Rx>
constexpr bool uart_engines_distinct() {
    if constexpr (Tx::present && Rx::present) {
        return Stm32f4Usart::engines_distinct<Tx, Rx>();
    } else {
        return true;
    }
}

/// USARTn or UARTn, the resource.
template <uint8_t n>
using Usart = UsartV2<Stm32f4Usart, n>;

/// The task's options: every member and default is UsartV2Options'
/// (brio/st/usart_v2.hpp).
using UartOptions = Stm32f4Usart::Options;

/// The task over an instance: the name every application knows.
template <uint8_t n, UartPins pins, uint32_t rx_size = 64, uint32_t tx_size = 256, typename TxEngine = NoDmaEngine,
          typename RxEngine = NoDmaEngine, UartOptions opts = UartOptions{}>
using Uart = UsartV2Uart<Usart<n>, pins, rx_size, tx_size, TxEngine, RxEngine, opts>;

} // namespace brio
