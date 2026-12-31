/*
 * usart.hpp
 *
 * The STM32G4's USART, UART and LPUART (RM0440 ch. 40 and 41) as a serial
 * port for a program: the console a program prints to, a line-oriented
 * link, a byte transport to another chip. The block is version 4 of ST's
 * USART and the LPUART that comes with it: their drivers are
 * brio/st/usart_v4.hpp and brio/st/lpuart_v4.hpp (docs/st/usart_v4.md),
 * written once for every chip that carries them, and this header is the
 * STM32G4's table of its instances and the names an application uses:
 *
 *  Usart<n>      the resource, USARTn (n = 1..3) or UARTn (n = 4, 5)
 *                where the part has it
 *  Uart<n, pins, rx_size, tx_size, TxEngine, RxEngine, opts, Placement>
 *                the task: the asynchronous byte transport with a
 *                transmit ring and a receive ring served by one interrupt
 *                body, every target's Uart surface (util/stream.hpp's
 *                concepts), so print() and util/line_reader.hpp run over it
 *  Lpuart<1>, LpUart<1, pins, ...>
 *                the same over LPUART1 (41: the same block with another
 *                baud generator)
 *  Rs485, SyncHost, IrdaLink, AutoBaud, Smartcard
 *                the block's other personalities
 *
 * The smallest use, the console of the WeAct STM32G474 board (its board
 * file names the pads, USART2 on PA2/PA3 at AF7, DS12288 table 13):
 *
 *   using SysClock = board::Clock;                    // 170 MHz from the 8 MHz crystal
 *   constexpr SysClock clock;
 *   constexpr brio::UartPins console_pins{
 *       .tx = {'A', 2, brio::PinFunction::af7},
 *       .rx = {'A', 3, brio::PinFunction::af7},
 *   };
 *   using Serial = brio::Uart<2, console_pins>;
 *   constexpr Serial serial;                          // the tag print() takes
 *
 *   extern "C" void USART2_IRQHandler() { (void)Serial::isr(); }   // only a line reader needs the answer
 *
 *   int main() {
 *       if (!SysClock::init()) { for (;;) {} }        // the rate the divisor assumes, or nothing
 *       if (!Serial::init(clock, 115200)) { for (;;) {} }
 *       brio::enable_interrupts();
 *       brio::print(serial, "hello", brio::crlf);
 *   }
 *
 * Who calls what, and from where, is the driver's contract and is stated
 * there (brio/st/usart_v4.hpp): init() and release() are
 * main-context setup verbs, isr() is the interrupt body the program's
 * vector calls, the transmit and receive verbs belong to the main context.
 *
 * What is the STM32G4's (RM0440 40.4, 7.4; DS12288 table 13):
 *  - the instances (table 370): USART1, 2 and 3 FULL, UART4 and 5 BASIC
 *    (everything but the synchronous and smartcard modes), LPUART1
 *    LOW-POWER (no IrDA, LIN, receiver time-out, Modbus or auto-baud), as
 *    the device header declares them (stm32g4/device_tables.hpp: the
 *    STM32G474 has all six, the G431 no UART5, the G411 no USART3 and no
 *    UART5). USART_PRESC is in every instance's register map (40.8.14,
 *    41.7.12), so the prescaler is stated on every instance;
 *  - the FIFOs are eight characters deep each way on every instance
 *    (table 370);
 *  - the kernel clock of every instance has a two-bit multiplexer in
 *    RCC_CCIPR (7.4.26) with the same four codes: PCLK (the reset value),
 *    SYSCLK, the HSI16 and the LSE. PCLK and SYSCLK are HCLK at every rate
 *    of this stratum's clock tasks (stm32g4/clock.hpp), so they follow the
 *    rate: under a DynamicClock the task is one of the clock's users, its
 *    divisor computed again at each switch (the clock's list must name
 *    it); the HSI16 and the LSE are fixed rates that no switch moves (a
 *    switch never turns the HSI16 off), whose oscillators are the
 *    program's to keep running - init() answers false, and touches
 *    nothing, when the one it is asked for is not ready: the port would
 *    be mute;
 *  - the clock gates (7.4.17 to 7.4.19): USART1 on APB2, LPUART1 on APB1's
 *    second register, the rest on its first;
 *  - the errata (ES0430 Rev 10): 2.16.2, a glitch on the receive line
 *    inside the second half of a stop bit may corrupt the byte, the
 *    workaround a noiseless line or a filter (the board's business);
 *    2.16.3, clearing ABREN may corrupt a byte (AutoBaud's); 2.16.4, NE set
 *    with ONEBIT; 2.16.1, TC early in SPI slave mode (no slave mode here);
 *    2.17.1, the LPUART's transmitter at a kernel-to-baud ratio between 3
 *    and 4 (LpUart's to avoid). docs/stm32g4/usart.md says what each
 *    means for a program.
 *
 * The Uart's two engine slots take the engines of stm32g4/dma.hpp; both are
 * empty by default (NoDmaEngine).
 *
 * What this family does not state (docs/stm32g4/usart.md): the EXTI line
 * of an instance, without which the wake from Stop is refused.
 */
#pragma once

#include <stdint.h>

#include "stm32g4xx.h"

#include "st/lpuart_v4.hpp"
#include "st/regs/lpuart_v4.hpp"
#include "st/regs/usart_v4.hpp"
#include "st/usart_v4.hpp"
#include "stm32g4/chip.hpp"
#include "stm32g4/clock.hpp"
#include "stm32g4/device_tables.hpp"
#include "stm32g4/dma_engine.hpp"
#include "util/placement.hpp"
#include "util/register.hpp"

namespace brio {

// ---- the pads --------------------------------------------------------------------

/// The two pads of a link, each with the AF the data sheet gives the
/// signal on that pad (DS12288 table 13: AF7 for USART1..3 on their pads,
/// another number per pad for UART4, UART5 and LPUART1).
using UartPins = UsartV4Pins<PinSel>;
constexpr bool uart_pins_valid(const UartPins& p) { return p.valid(); }
constexpr bool uart_pins_valid_single(const UartPins& p) { return p.valid_single(); }

// ---- the kernel clock (7.4.26) --------------------------------------------------

/// The kernel clock an instance may take: the codes of USARTnSEL,
/// UARTnSEL and LPUART1SEL, the same four for every instance. `pclk` is
/// the instance's own bus clock, the reset value.
enum class UsartClock : uint8_t { pclk = 0, sysclk = 1, hsi16 = 2, lse = 3 };

/// Every code of the two-bit field is defined (7.4.26).
constexpr bool usart_kernel_clock_offered(UsartClock c) { return static_cast<uint8_t>(c) <= 3u; }

/// The rate a kernel-clock code is worth for a clock type: PCLK and
/// SYSCLK are the clock's (HCLK, every bus undivided under the clock
/// task), a constant of a static Clock and 0 under a DynamicClock, whose
/// rate the task reads at each commit instead (follows_core); the HSI16
/// 16 MHz and the LSE 32768 Hz under either, since no switch moves them.
template <typename Clock>
constexpr uint32_t usart_kernel_clock_hz(UsartClock c) {
    switch (c) {
        case UsartClock::pclk:
            if constexpr (Clock::is_static) {
                return Clock::pclk1_hz;
            } else {
                return 0u;   // moves with a DynamicClock's rate: the task follows it
            }
        case UsartClock::sysclk:
            if constexpr (Clock::is_static) {
                return Clock::hz;
            } else {
                return 0u;
            }
        case UsartClock::hsi16: return hsi_hz;
        case UsartClock::lse: return lse_hz;
    }
    return 0u;
}

// ---- the tables ----------------------------------------------------------------------

/// What the USARTs and the LPUART of this family have in common: the pads'
/// pull, the kernel clocks and what each is worth.
struct Stm32g4UsartClocks : Stm32g4Chip {
    using PinPull = brio::PinPull;
    using KernelClock = UsartClock;

    /// write_bulk()'s crossover to the runtime's memcpy: NOT measured on
    /// this family (docs/stm32g4/usart.md, "Not covered yet"); 8, the
    /// first length at which the runtime's copy moves two whole words.
    static constexpr uint32_t copy_crossover = 8;
    /// The receive engine's kick, DMAR dropped and raised under a running
    /// ring. The DMA controller and the DMAMUX that serve a request here
    /// are the ones whose starved channel leaves a receive FIFO wedged on
    /// the STM32G0 (RM0440 ch. 12 and 13, RM0444 ch. 10 and 11), and RM0440
    /// 40.8.4 puts no condition on clearing DMAR: the cure is taken, on
    /// that reading. Neither the wedge nor the cure was measured on this
    /// family.
    static constexpr bool rx_request_restart = true;

    /// PCLK and SYSCLK follow the clock task's rate; the HSI16 and the LSE
    /// are fixed rates, and the two that keep running in Stop for a
    /// peripheral that asks (RM0440 6.3.6).
    static constexpr bool follows_core(UsartClock c) { return c == UsartClock::pclk || c == UsartClock::sysclk; }
    static constexpr uint32_t fixed_kernel_hz(UsartClock c) {
        return c == UsartClock::hsi16 ? hsi_hz : (c == UsartClock::lse ? lse_hz : 0u);
    }
    static constexpr bool survives_stop(UsartClock c) { return c == UsartClock::hsi16 || c == UsartClock::lse; }
    /// The oscillator's own ready flag: a port whose source is off sends
    /// nothing, so init() refuses it.
    static bool kernel_clock_running(UsartClock c) {
        switch (c) {
            case UsartClock::pclk:
            case UsartClock::sysclk: return true;
            case UsartClock::hsi16: return Rcc::hsi_ready();
            case UsartClock::lse: return Rcc::lse_ready();
        }
        return false;
    }
    template <typename Clock>
    static constexpr uint32_t kernel_clock_hz(UsartClock c) {
        return usart_kernel_clock_hz<Clock>(c);
    }

protected:
    /// The bus clock gate (RCC_APB1ENR1, APB1ENR2, APB2ENR) and the reset
    /// pulse (the matching RSTR, 7.4.11 to 7.4.13, whose bits sit at the
    /// positions of the gates') of one instance, and its kernel-clock field,
    /// from the row of device_tables.hpp.
    template <UsartBusClock bc>
    [[gnu::always_inline]] static void gate(bool on) {
        if constexpr (bc.bus == UsartBus::apb2) {
            Rcc::apb2_clock(bc.mask, on);
        } else if constexpr (bc.bus == UsartBus::apb1r2) {
            Rcc::apb1r2_clock(bc.mask, on);
        } else {
            Rcc::apb1r1_clock(bc.mask, on);
        }
    }
    template <UsartBusClock bc>
    [[gnu::always_inline]] static void pulse_reset() {
        if constexpr (bc.bus == UsartBus::apb2) {
            Rcc::apb2_reset(bc.mask);
        } else if constexpr (bc.bus == UsartBus::apb1r2) {
            Rcc::apb1r2_reset(bc.mask);
        } else {
            Rcc::apb1r1_reset(bc.mask);
        }
    }
    template <uint8_t pos>
    [[gnu::always_inline]] static bool select(UsartClock c) {
        if (!usart_kernel_clock_offered(c)) {
            return false;
        }
        Rcc::kernel_clock(pos, static_cast<uint32_t>(c));
        return true;
    }
    template <uint8_t pos>
    [[gnu::always_inline]] static UsartClock selected() {
        return static_cast<UsartClock>(Rcc::kernel_clock(pos));
    }
};

/// USART1..USART3, UART4 and UART5 as the driver asks for them
/// (st/usart_v4.hpp's UsartV4Chip). Every answer reads
/// stm32g4/device_tables.hpp, so an instance a part does not have fails
/// where the resource is named.
struct Stm32g4Usart : Stm32g4UsartClocks {
    using Options = UsartV4Options<Stm32g4UsartClocks>;

    template <uint8_t n>
    static constexpr bool present() { return usart_present(n); }
    template <uint8_t n>
    [[gnu::always_inline]] static UsartV4Regs::Block<Word>& regs() {
        return block_at<UsartV4Regs::Block<Word>>(usart_base(n));
    }
    template <uint8_t n>
    static constexpr IRQn_Type irq() { return usart_irq(n); }

    /// Table 370: a full USART every row, a basic UART every row but the
    /// synchronous and smartcard modes. No instance states a wake line
    /// (above).
    template <uint8_t n>
    static constexpr UsartV4Features features() {
        constexpr bool full = usart_is_full(n);
        return UsartV4Features{
            .full = full,
            .fifo = true,
            .prescaler = true,
            .clock_select = usart_clock_select_pos(n) != 0xFFu,
            .synchronous = full,
            .smartcard = full,
            .irda = true,
            .lin = true,
            .receiver_timeout = true,
            .auto_baud = true,
            .exti_line = 0xFF,
        };
    }

    template <uint8_t n>
    static void bus_clock(bool on) { gate<usart_bus_clock(n)>(on); }
    template <uint8_t n>
    static void reset() { pulse_reset<usart_bus_clock(n)>(); }
    template <uint8_t n>
    static bool select_kernel_clock(UsartClock c) { return select<usart_clock_select_pos(n)>(c); }
    template <uint8_t n>
    static UsartClock kernel_clock() { return selected<usart_clock_select_pos(n)>(); }

    /// The instance's two DMAMUX requests (RM0440 table 93: USART1_RX at 24,
    /// USART1_TX at 25, and so on to UART5_TX at 33); no device header
    /// spells them.
    template <uint8_t n>
    static constexpr uint8_t dma_rx_request() {
        static_assert(n >= 1u && n <= 5u, "brio Usart: no DMA request is known for this instance (RM0440 table 93)");
        return static_cast<uint8_t>(22u + 2u * n);
    }
    template <uint8_t n>
    static constexpr uint8_t dma_tx_request() { return static_cast<uint8_t>(dma_rx_request<n>() + 1u); }
};

/// LPUART1, in the same words: table 370's low-power column.
struct Stm32g4Lpuart : Stm32g4UsartClocks {
    using Options = UsartV4Options<Stm32g4UsartClocks>;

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
        return UsartV4Features{.fifo = true, .prescaler = true, .clock_select = true};
    }
    template <uint8_t n>
    static void bus_clock(bool on) { gate<lpuart_bus_clock(n)>(on); }
    template <uint8_t n>
    static void reset() { pulse_reset<lpuart_bus_clock(n)>(); }
    template <uint8_t n>
    static bool select_kernel_clock(UsartClock c) { return select<lpuart_clock_select_pos(n)>(c); }
    template <uint8_t n>
    static UsartClock kernel_clock() { return selected<lpuart_clock_select_pos(n)>(); }
    /// RM0440 table 93: LPUART1_RX at 34, LPUART1_TX at 35.
    template <uint8_t n>
    static constexpr uint8_t dma_rx_request() {
        static_assert(n == 1u, "brio Lpuart: no DMA request is known for this instance (RM0440 table 93)");
        return 34;
    }
    template <uint8_t n>
    static constexpr uint8_t dma_tx_request() { return static_cast<uint8_t>(dma_rx_request<n>() + 1u); }
};

static_assert(UsartV4Chip<Stm32g4Usart>);
static_assert(UsartV4Chip<Stm32g4Lpuart>);

// ---- the public names ----------------------------------------------------------------

/// USARTn or UARTn, the resource.
template <uint8_t n>
using Usart = UsartV4<Stm32g4Usart, n>;

/// The task's options: every member and default is UsartV4Options'
/// (brio/st/usart_v4.hpp).
using UartOptions = Stm32g4Usart::Options;

/// A copy of `base` with the RS-485 driver enable filled in.
constexpr UartOptions uart_with_driver_enable(UartOptions base, PinSel de, uint8_t assertion = 0,
                                              uint8_t deassertion = 0, bool active_low = false) {
    base.driver_enable = true;
    base.de_pin = de;
    base.de_assertion = assertion;
    base.de_deassertion = deassertion;
    base.de_active_low = active_low;
    return base;
}

/// A copy of `base` in single-wire half-duplex.
constexpr UartOptions uart_half_duplex(UartOptions base = {}) {
    base.half_duplex = true;
    return base;
}

/// The task over a USART/UART instance: the name every application knows.
template <uint8_t n, UartPins pins, uint32_t rx_size = 64, uint32_t tx_size = 256,
          typename TxEngine = NoDmaEngine, typename RxEngine = NoDmaEngine,
          UartOptions opts = UartOptions{}, typename Placement = InFlash>
    requires(usart_kernel_clock_offered(opts.kernel_clock))
using Uart = UsartV4Uart<Usart<n>, pins, rx_size, tx_size, TxEngine, RxEngine, opts, Placement>;

/// RS-485: a Uart with the driver enable on the RTS pad.
template <uint8_t n, UartPins pins, PinSel de_pin, uint8_t assertion = 0, uint8_t deassertion = 0,
          uint32_t rx_size = 64, uint32_t tx_size = 256, UartOptions base = UartOptions{},
          typename Placement = InFlash>
    requires(usart_kernel_clock_offered(base.kernel_clock))
using Rs485 = UsartV4Uart<Usart<n>, pins, rx_size, tx_size, NoDmaEngine, NoDmaEngine,
                       uart_with_driver_enable(base, de_pin, assertion, deassertion), Placement>;

/// The four polled personalities (brio/st/usart_v4.hpp has each one's
/// comment).
template <uint8_t n, UartPins pins, PinSel ck>
using SyncHost = UsartV4SyncHost<Stm32g4Usart, n, pins, ck>;
template <uint8_t n, UartPins pins>
using IrdaLink = UsartV4IrdaLink<Stm32g4Usart, n, pins>;
template <uint8_t n>
using AutoBaud = UsartV4AutoBaud<Stm32g4Usart, n>;
template <uint8_t n, PinSel pad, PinSel ck = PinSel{}>
using Smartcard = UsartV4Smartcard<Stm32g4Usart, n, pad, ck>;

/// LPUART1, the resource, and the task over it.
template <uint8_t n>
using Lpuart = LpuartV4<Stm32g4Lpuart, n>;

template <uint8_t n, UartPins pins, uint32_t rx_size = 64, uint32_t tx_size = 256,
          typename TxEngine = NoDmaEngine, typename RxEngine = NoDmaEngine,
          UartOptions opts = UartOptions{}, typename Placement = InFlash>
    requires(usart_kernel_clock_offered(opts.kernel_clock))
using LpUart = UsartV4Uart<Lpuart<n>, pins, rx_size, tx_size, TxEngine, RxEngine, opts, Placement>;

} // namespace brio
