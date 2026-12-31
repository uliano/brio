/*
 * usart.hpp
 *
 * The STM32G0's USART (RM0444 ch. 33) as a serial port for a program:
 * the console a program prints to, a line-oriented link, a byte
 * transport to another chip, or one of the protocol shapes the
 * peripheral offers (RS-485, LIN, smartcard, IrDA, a synchronous
 * master). The block is version 4 of ST's USART: its driver is
 * brio/st/usart_v4.hpp (docs/st/usart_v4.md), written once for every chip
 * that carries it, and this file is the STM32G0's table of its instances
 * and the names every program uses:
 *
 *  Usart<n>              the resource (UsartV4): one instance, one function
 *                        per register fact;
 *  Uart<n, pins, ...>    the task (UsartV4Uart): the asynchronous byte
 *                        transport with a transmit ring and a receive ring
 *                        served by one interrupt body - every console's
 *                        personality, a ByteTransport for print() and
 *                        LineReader. stm32g0/lpuart.hpp's
 *                        `LpUart<n, pins, ...>` names the same task over
 *                        an LPUART;
 *  Rs485<...>            a Uart with the driver enable filled in;
 *  SyncHost, IrdaLink, AutoBaud, Smartcard
 *                        the four polled personalities over the resource.
 *
 * The smallest use, the console on the Nucleo's virtual COM port:
 *
 *   constexpr brio::UartPins console_pins{
 *       .tx = {'A', 2, brio::PinFunction::af1},   // USART2_TX (DS13560 table 13)
 *       .rx = {'A', 3, brio::PinFunction::af1},   // USART2_RX
 *   };
 *   using Serial = brio::Uart<2, console_pins>;
 *   extern "C" void USART2_LPUART2_IRQHandler() {
 *       if (Serial::isr()) { brio::post<SerialLines>(brio::RxActivity{}); }
 *   }
 *   if (!Serial::init(clock, 115200)) { for (;;) {} }   // after the clock task, before interrupts
 *
 * Who calls what, from which context, what waits and what masks is the
 * driver's to say (brio/st/usart_v4.hpp's opening comment): init() and release() from
 * setup, isr() from the program's handler for the instance's vector, the
 * transmit and receive verbs from the main context, never from an
 * interrupt handler.
 *
 * What the STM32G0 states, each in the table below:
 *  - the instances and the implementation table (RM0444 tables 183/184):
 *    USART1..2 on the G031 class, 1..4 on the G071 class, 1..6 on the
 *    G0B1 class; an instance is full or basic, and a basic one has no
 *    FIFO, no prescaler, no kernel-clock multiplexer, no wake from Stop,
 *    no smartcard, no IrDA, no LIN, no auto-baud, no receiver time-out
 *    and no Modbus - but synchronous mode, which table 184 gives to the
 *    basic column too. `usart_is_full(n)` in the reserve
 *    (stm32g0/device_tables.hpp: the table of what each part has, read
 *    off the device header) is the compile-time answer - a stated table,
 *    because the device header expresses the split as pointer-comparison
 *    macros, which are not constant expressions;
 *  - the kernel clock (RCC_CCIPR USARTnSEL, 5.4.21): PCLK, SYSCLK, HSI16
 *    or LSE, the same four codes for every instance that has the
 *    multiplexer (USART1..3 where full, and every LPUART);
 *  - the resets and the clock gates (RCC_APBRSTR1/2, RCC_APBENR1/2), the
 *    NVIC lines - shared on this family: the program's handler for
 *    USART2_LPUART2_IRQHandler calls this instance's isr() and, if it uses
 *    LPUART2, that one's too - the direct EXTI wake lines (table 65), the
 *    DMAMUX request numbers (table 55) and the pads with their alternate
 *    functions (DS13560 tables 13..24);
 *  - the errata (ES0548 Rev 3, read on silicon revision Z): 2.11.1, a
 *    glitch to zero shorter than half a bit inside the second half of a
 *    stop bit corrupts the received byte with no workaround (the noise
 *    flag NE is what such a line shows first, and the task counts it
 *    separately); 2.11.2, a documentation erratum about the per-instance
 *    prescaler split, which usart_is_full() carries; 2.2.4, no wake from
 *    Stop on an HSI16 kernel with HSIDIV != 0.
 */

#pragma once

#include <stdint.h>

#include "stm32g0xx.h"

#include "st/regs/usart_v4.hpp"
#include "st/usart_v4.hpp"
#include "stm32g0/chip.hpp"
#include "stm32g0/clock.hpp"
#include "stm32g0/device_tables.hpp"
#include "stm32g0/exti.hpp"
#include "util/placement.hpp"
#include "util/register.hpp"

namespace brio {

// ---- the pads --------------------------------------------------------------------

/// The two pads of a link, each with the AF the data sheet gives the
/// signal on that pad (DS13560 tables 13..24).
using UartPins = UsartV4Pins<PinSel>;
constexpr bool uart_pins_valid(const UartPins& p) { return p.valid(); }
constexpr bool uart_pins_valid_single(const UartPins& p) { return p.valid_single(); }

// ---- the kernel clock (5.4.21) -----------------------------------------------------

/// The kernel clock an instance with a multiplexer may take (CCIPR
/// USARTnSEL / LPUARTnSEL codes, 5.4.21 - the same four codes and the
/// same order for every one of them).
enum class UsartClock : uint8_t { pclk = 0, sysclk = 1, hsi16 = 2, lse = 3 };

/// The rate a kernel-clock CODE is worth, given the application's clock
/// tag. HSI16 is 16 MHz by construction and LSE is the 32768 Hz crystal;
/// PCLK and SYSCLK come from the clock type, which is the one truth
/// about them (there is no F_CPU in this build).
template <typename Clock>
constexpr uint32_t usart_kernel_clock_hz(UsartClock c) {
    switch (c) {
        case UsartClock::pclk: return Clock::pclk_hz;
        case UsartClock::sysclk: return Clock::hz;
        case UsartClock::hsi16: return 16'000'000u;
        default: return 32768u;
    }
}

// ---- the tables ----------------------------------------------------------------------

/// What the USARTs and the LPUARTs of this family have in common: the
/// pads' pull, the kernel clocks and what each is worth, the EXTI's mask.
struct Stm32g0UsartClocks : Stm32g0Chip {
    using PinPull = brio::PinPull;
    using KernelClock = UsartClock;

    /// write_bulk()'s crossover to the runtime's memcpy, measured on the
    /// Cortex-M0+ at 64 MHz and two wait states (docs/st/usart_v4.md,
    /// "The receive side").
    static constexpr uint32_t copy_crossover = 24;
    /// The receive engine's kick is this family's cure for its FIFO wedge
    /// (docs/stm32g0/usart.md, "The receive FIFO under a starved
    /// channel"): DMAR dropped and raised under a running ring.
    static constexpr bool rx_request_restart = true;

    /// PCLK and SYSCLK are the clock tag's rate (the clock task pins the
    /// prescalers, so SYSCLK = PCLK) and move with it; HSI16 and LSE do
    /// not, and they are the two that keep running in Stop (33.5.21).
    static constexpr bool follows_core(UsartClock c) {
        return c == UsartClock::pclk || c == UsartClock::sysclk;
    }
    static constexpr uint32_t fixed_kernel_hz(UsartClock c) {
        return c == UsartClock::hsi16 ? 16'000'000u : 32768u;
    }
    static constexpr bool survives_stop(UsartClock c) {
        return c == UsartClock::hsi16 || c == UsartClock::lse;
    }
    /// Not asked of the silicon on this family: whether a port's request for
    /// a kernel clock starts the HSI16 or the LSE was not measured, and a
    /// port on an oscillator that is off may be mute (docs/stm32h5/usart.md
    /// has the STM32H5's, where it is).
    static constexpr bool kernel_clock_running(UsartClock) { return true; }
    template <typename Clock>
    static constexpr uint32_t kernel_clock_hz(UsartClock c) {
        return usart_kernel_clock_hz<Clock>(c);
    }

    /// The direct EXTI line of an instance that wakes the chip from Stop
    /// (table 65): its mask, written and read.
    static bool wake_line(uint8_t line, bool on) { return Exti::interrupt(line, on); }
    static bool wake_line(uint8_t line) { return Exti::interrupt(line); }

protected:
    /// The bus clock gate (RCC_APBENR1/2) and the reset pulse
    /// (RCC_APBRSTR1/2) of one instance, from the row of device_tables.hpp.
    template <UsartBusClock bc>
    [[gnu::always_inline]] static void gate(bool on) {
        if constexpr (bc.apb2) {
            Rcc::apb2_clock(bc.mask, on);
        } else {
            Rcc::apb1_clock(bc.mask, on);
        }
    }
    template <UsartBusClock bc>
    [[gnu::always_inline]] static void pulse_reset() {
        if constexpr (bc.apb2) {
            Rcc::apb2_reset(bc.mask);
        } else {
            Rcc::apb1_reset(bc.mask);
        }
    }
};

/// USART1..USART6 as the driver asks for them (st/usart_v4.hpp's
/// UsartV4Chip). Every answer reads stm32g0/device_tables.hpp, so an
/// instance a part does not have fails where the resource is named.
struct Stm32g0Usart : Stm32g0UsartClocks {
    using Options = UsartV4Options<Stm32g0UsartClocks>;

    template <uint8_t n>
    static constexpr bool present() { return usart_present(n); }
    template <uint8_t n>
    [[gnu::always_inline]] static UsartV4Regs::Block<Word>& regs() {
        return block_at<UsartV4Regs::Block<Word>>(usart_base(n));
    }
    template <uint8_t n>
    static constexpr IRQn_Type irq() { return usart_irq(n); }

    /// Tables 183/184: a full USART has every row, a basic one synchronous
    /// mode alone.
    template <uint8_t n>
    static constexpr UsartV4Features features() {
        constexpr bool full = usart_is_full(n);
        return UsartV4Features{
            .full = full,
            .fifo = full,
            .prescaler = full,
            .clock_select = usart_has_clock_select(n),
            .synchronous = true,
            .smartcard = full,
            .irda = full,
            .lin = full,
            .receiver_timeout = full,
            .auto_baud = full,
            .exti_line = usart_exti_line(n),
        };
    }

    template <uint8_t n>
    static void bus_clock(bool on) { gate<usart_bus_clock(n)>(on); }
    template <uint8_t n>
    static void reset() { pulse_reset<usart_bus_clock(n)>(); }

    /// RCC_CCIPR's USARTnSEL field, written and read; every code of the
    /// four is offered, so the write always answers true.
    template <uint8_t n>
    static bool select_kernel_clock(UsartClock c) {
        Rcc::kernel_clock(usart_clock_select_pos(n), static_cast<uint8_t>(c));
        return true;
    }
    template <uint8_t n>
    static UsartClock kernel_clock() {
        return static_cast<UsartClock>(Rcc::kernel_clock(usart_clock_select_pos(n)));
    }

    /// The DMAMUX request lines (RM0444 table 55: USART1_RX at 50 to
    /// USART4_TX at 57, USART5_RX at 74 to USART6_TX at 77), the same on
    /// every part of the family; no device header declares them.
    template <uint8_t n>
    static constexpr uint8_t dma_rx_request() {
        return static_cast<uint8_t>(n <= 4u ? 48u + 2u * n : 64u + 2u * n);
    }
    template <uint8_t n>
    static constexpr uint8_t dma_tx_request() { return static_cast<uint8_t>(dma_rx_request<n>() + 1u); }
};

static_assert(UsartV4Chip<Stm32g0Usart>);

// ---- the public names ----------------------------------------------------------------

/// USARTn, the resource.
template <uint8_t n>
using Usart = UsartV4<Stm32g0Usart, n>;

/// The task's options: every member and default is UsartV4Options'
/// (brio/st/usart_v4.hpp).
using UartOptions = Stm32g0Usart::Options;

/// A copy of `base` with the RS-485 driver enable filled in - the maker
/// the Rs485 alias below uses, so an application states the pad and the
/// timings once.
constexpr UartOptions uart_with_driver_enable(UartOptions base, PinSel de,
                                              uint8_t assertion = 0,
                                              uint8_t deassertion = 0,
                                              bool active_low = false) {
    base.driver_enable = true;
    base.de_pin = de;
    base.de_assertion = assertion;
    base.de_deassertion = deassertion;
    base.de_active_low = active_low;
    return base;
}

/// A copy of `base` in single-wire half-duplex. It is an OPTION and not
/// a task of its own, because 33.5.15 is a bit and not a mode.
constexpr UartOptions uart_half_duplex(UartOptions base = {}) {
    base.half_duplex = true;
    return base;
}

/// The task over a USART instance: the name every application knows.
template <uint8_t n, UartPins pins, uint32_t rx_size = 64, uint32_t tx_size = 256,
          typename TxEngine = NoDmaEngine, typename RxEngine = NoDmaEngine,
          UartOptions opts = UartOptions{}, typename Placement = InFlash>
using Uart = UsartV4Uart<Usart<n>, pins, rx_size, tx_size, TxEngine, RxEngine, opts, Placement>;

/// RS-485: a Uart with the driver enable of 33.5.20 on the RTS pad. The
/// DE timings are SAMPLE times (1/16 of a bit at OVER8 = 0), which is
/// the one thing about this feature that is easy to get wrong.
template <uint8_t n, UartPins pins, PinSel de_pin, uint8_t assertion = 0,
          uint8_t deassertion = 0, uint32_t rx_size = 64, uint32_t tx_size = 256,
          UartOptions base = UartOptions{}, typename Placement = InFlash>
using Rs485 = UsartV4Uart<Usart<n>, pins, rx_size, tx_size, NoDmaEngine, NoDmaEngine,
                       uart_with_driver_enable(base, de_pin, assertion, deassertion), Placement>;

/// The four polled personalities (brio/st/usart_v4.hpp has each one's
/// comment): the synchronous master, the IrDA SIR link, the auto-baud
/// detector and the smartcard.
template <uint8_t n, UartPins pins, PinSel ck>
using SyncHost = UsartV4SyncHost<Stm32g0Usart, n, pins, ck>;
template <uint8_t n, UartPins pins>
using IrdaLink = UsartV4IrdaLink<Stm32g0Usart, n, pins>;
template <uint8_t n>
using AutoBaud = UsartV4AutoBaud<Stm32g0Usart, n>;
template <uint8_t n, PinSel pad, PinSel ck = PinSel{}>
using Smartcard = UsartV4Smartcard<Stm32g0Usart, n, pad, ck>;

} // namespace brio
