/*
 * lpuart.hpp
 *
 * The STM32G0's low-power UART (RM0444 ch. 34) as a serial port that
 * costs little: one that runs off the 32.768 kHz LSE crystal with every
 * other oscillator stopped, or one that brings the chip out of Stop on
 * an incoming character. The block is the LPUART that comes with version 4
 * of ST's USART: its driver is brio/st/lpuart_v4.hpp (docs/st/lpuart_v4.md),
 * written once for every chip that carries it, and this file is the
 * STM32G0's table of its instances and the names every program uses:
 *
 *  Lpuart<n>              the resource (LpuartV4) - LPUART1 on every x1
 *                         part, LPUART2 on the G0B1/G0C1 class;
 *  LpUart<n, pins, ...>   the task, the USART's own (UsartV4Uart) named
 *                         over this resource. One implementation, two
 *                         peripherals.
 *
 * The smallest use is the USART's console with two changes: the task is
 * `brio::LpUart<1, pins, 64, 128, brio::NoDmaEngine, brio::NoDmaEngine,
 * opts>` with `opts.kernel_clock = brio::UsartClock::lse`, and the
 * crystal is started first - it belongs to the RTC domain
 * (RtcDomain::lse_enable(), stm32g0/rtc.hpp) and the kernel clock has to
 * be running before init() (docs/stm32g0/lpuart.md writes it out; 9600
 * baud is the crystal's ceiling). Everything the task does - its rings,
 * its options, print() and LineReader over it, which context calls what
 * and what waits - is brio/st/usart_v4.hpp's opening comment, and
 * holds here unchanged.
 *
 * Every LPUART has a kernel-clock multiplexer (RCC_CCIPR's LPUART1SEL at
 * bit 10 and LPUART2SEL at bit 8), where among the USARTs only the full
 * ones do.
 *
 * The vector is shared (device_tables.hpp): on the G0B1 class LPUART1
 * arrives on USART3_4_5_6_LPUART1_IRQn and LPUART2 on
 * USART2_LPUART2_IRQn - the console's own line - so an application that
 * puts a console on USART2 and a second link on LPUART2 writes one
 * handler and calls both isr() bodies from it.
 *
 * The wake lines are EXTI 28 (LPUART1) and 35 (LPUART2), both direct
 * (table 65). Line 35 lives in the EXTI's second register group, which
 * only the G0B1 class has - and which stm32g0/exti.hpp already handles.
 *
 * Compiled only where the device header declares a first instance: the
 * x0 value line has no LPUART at all, and the reserve answers no
 * question about one there.
 */

#pragma once

#include <stdint.h>

#include "st/lpuart_v4.hpp"
#include "st/regs/lpuart_v4.hpp"
#include "stm32g0/usart.hpp"

namespace brio {

#if defined(LPUART1_BASE)

/// The LPUARTs as the driver asks for them, over the kernel clocks and the
/// gates the USARTs have too (stm32g0/usart.hpp): table 184's low-power
/// column, with the wake.
struct Stm32g0Lpuart : Stm32g0UsartClocks {
    using Options = UsartV4Options<Stm32g0UsartClocks>;

    template <uint8_t n>
    static constexpr bool present() { return lpuart_present(n); }
    template <uint8_t n>
    [[gnu::always_inline]] static LpuartV4Regs::Block<Word>& regs() {
        return block_at<LpuartV4Regs::Block<Word>>(lpuart_base(n));
    }
    template <uint8_t n>
    static constexpr IRQn_Type irq() { return lpuart_irq(n); }
    template <uint8_t n>
    static constexpr UsartV4Features features() {
        return UsartV4Features{
            .fifo = true, .prescaler = true, .clock_select = true, .exti_line = lpuart_exti_line(n)};
    }
    template <uint8_t n>
    static void bus_clock(bool on) { gate<lpuart_bus_clock(n)>(on); }
    template <uint8_t n>
    static void reset() { pulse_reset<lpuart_bus_clock(n)>(); }

    /// RCC_CCIPR's LPUARTnSEL field: every code of the four is offered.
    template <uint8_t n>
    static bool select_kernel_clock(UsartClock c) {
        Rcc::kernel_clock(lpuart_clock_select_pos(n), static_cast<uint8_t>(c));
        return true;
    }
    template <uint8_t n>
    static UsartClock kernel_clock() {
        return static_cast<UsartClock>(Rcc::kernel_clock(lpuart_clock_select_pos(n)));
    }

    /// RM0444 table 55 calls LPUART1's lines `LPUART_RX` and `LPUART_TX`,
    /// without an index: 14 and 15, among the I2Cs and the SPIs. LPUART2's
    /// are 64 and 65.
    template <uint8_t n>
    static constexpr uint8_t dma_rx_request() { return n == 1u ? 14 : 64; }
    template <uint8_t n>
    static constexpr uint8_t dma_tx_request() { return n == 1u ? 15 : 65; }
};

static_assert(UsartV4Chip<Stm32g0Lpuart>);

/// LPUARTn, the resource.
template <uint8_t n>
using Lpuart = LpuartV4<Stm32g0Lpuart, n>;

/// The task over an LPUART instance: every verb, every default and every
/// engine slot is the USART's; what changes is what the resource answers.
template <uint8_t n, UartPins pins, uint32_t rx_size = 64, uint32_t tx_size = 256,
          typename TxEngine = NoDmaEngine, typename RxEngine = NoDmaEngine,
          UartOptions opts = UartOptions{}, typename Placement = InFlash>
using LpUart = UsartV4Uart<Lpuart<n>, pins, rx_size, tx_size, TxEngine, RxEngine, opts, Placement>;

#endif // LPUART1_BASE

} // namespace brio
