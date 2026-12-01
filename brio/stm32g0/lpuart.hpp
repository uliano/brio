/*
 * lpuart.hpp
 *
 * The STM32G0's low-power UART (RM0444 ch. 34) as a serial port that
 * costs little: one that runs off the 32.768 kHz LSE crystal with every
 * other oscillator stopped, or one that brings the chip out of Stop on
 * an incoming character. The block is ST's LPUART design, written once in
 * the IP stratum st_usart/ (st_usart/lpuart.hpp, and docs/st_usart/
 * README.md for its facts); this file keeps the G0's public names:
 *
 *  Lpuart<n>              the resource (st_usart's StLpuart) - LPUART1 on
 *                         every x1 part, LPUART2 on the G0B1/G0C1 class;
 *  LpUart<n, pins, ...>   the task, which is the USART's own `UartTask`
 *                         named over this resource. One implementation,
 *                         two peripherals.
 *
 * The family's facts - the base addresses, the clock gates and resets,
 * the kernel-clock fields, the lines, the DMAMUX rows - are the
 * USART's traits type, stm32g0/usart.hpp's Stm32g0Usart, asked with the
 * kind `lpuart`.
 *
 * The smallest use is the USART's console with two changes: the task is
 * `brio::LpUart<1, pins, 64, 128, brio::NoDmaEngine, brio::NoDmaEngine,
 * opts>` with `opts.kernel_clock = brio::UsartClock::lse`, and the
 * crystal is started first - it belongs to the RTC domain
 * (RtcDomain::lse_enable(), stm32g0/rtc.hpp) and the kernel clock has to
 * be running before init() (docs/stm32g0/lpuart.md writes it out; 9600
 * baud is the crystal's ceiling). Everything the task does - its rings,
 * its options, print() and LineReader over it, which context calls what
 * and what waits - is st_usart/usart.hpp's opening comment, and holds
 * here unchanged.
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

#include "stm32g0/usart.hpp"
#include "st_usart/lpuart.hpp"

namespace brio {

#if defined(LPUART1_BASE)

/// LPUARTn, the resource: st_usart's StLpuart over this family's facts,
/// a class of its own for Usart<n>'s reason (stm32g0/usart.hpp): the
/// name is in every task's symbol.
template <uint8_t n>
struct Lpuart : StLpuart<Stm32g0Usart, n> {};

/// The task over an LPUART instance - st_usart's UartTask, with this
/// chapter's resource under it. Every verb, every default and every
/// engine slot is the same; what changes is what the resource answers.
template <uint8_t n, UartPins pins, uint32_t rx_size = 64, uint32_t tx_size = 256,
          typename TxEngine = NoDmaEngine, typename RxEngine = NoDmaEngine,
          UartOptions opts = UartOptions{}, typename Placement = InFlash>
using LpUart = UartTask<Lpuart<n>, pins, rx_size, tx_size, TxEngine, RxEngine, opts, Placement>;

#endif // LPUART1_BASE

} // namespace brio
