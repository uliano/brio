/*
 * usart.hpp
 *
 * The STM32H5's USART, UART and LPUART (RM0481 ch. 56 and 57) as a serial
 * port for a program: the console a program prints to, a line-oriented
 * link, a byte transport to another chip. The block is version 4 of ST's
 * USART and the LPUART that comes with it: their drivers are
 * brio/st/usart_v4.hpp and brio/st/lpuart_v4.hpp (docs/st/usart_v4.md),
 * written once for every chip that carries them, and this header is the
 * STM32H5's table of its instances and the names an application uses:
 *
 *  Usart<n>      the resource, USART/UARTn, n = 1..12 where the part has it
 *  Uart<n, pins, rx_size, tx_size, TxEngine, RxEngine, opts, Placement>
 *                the task: the asynchronous byte transport with a
 *                transmit ring and a receive ring served by one interrupt
 *                body, every target's Uart surface (util/stream.hpp's
 *                concepts), so print() and util/line_reader.hpp run over it
 *  Lpuart<1>, LpUart<1, pins, ...>
 *                the same over LPUART1 (57: the same block with another
 *                baud generator)
 *  Rs485, SyncHost, IrdaLink, AutoBaud, Smartcard
 *                the block's other personalities
 *
 * The smallest use, the console of the WeAct boards (their board file
 * names the pads, USART1 on PA9/PA10 at AF7):
 *
 *   using SysClock = board::Clock;                    // PLL1 from the 8 MHz crystal to 250 MHz
 *   constexpr SysClock clock;
 *   constexpr brio::UartPins console_pins{
 *       .tx = {'A', 9, brio::PinFunction::af7},
 *       .rx = {'A', 10, brio::PinFunction::af7},
 *   };
 *   using Serial = brio::Uart<1, console_pins>;
 *   constexpr Serial serial;                          // the tag print() takes
 *
 *   extern "C" void USART1_IRQHandler() { (void)Serial::isr(); }   // only a line reader needs the answer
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
 * What is the STM32H5's (RM0481 56.4, 11.8; DS14258 tables 15 and 16):
 *  - the instances: USART1, 2, 3, 6, 10 and 11 FULL, UART4, 5, 7, 8, 9
 *    and 12 BASIC, LPUART1 LOW-POWER, as the device header declares them
 *    (stm32h5/device_tables.hpp: the STM32H562 has all twelve, the H503
 *    three USARTs). A basic instance of this family has everything but
 *    the synchronous and smartcard modes (table 625: the FIFOs, IrDA,
 *    LIN, the receiver time-out, auto-baud, the dual clock domain and the
 *    wake from Stop are on it), so the table below says so row by row. Table 625 has no row for the prescaler; the table states
 *    it on every instance because USART_PRESC is in every instance's
 *    register map (56.8.15) and the clock-select field of every instance
 *    in RCC - an inference from the register description, not a bench
 *    reading on a basic UART;
 *  - the FIFOs are eight characters deep each way on every instance;
 *  - the kernel clock of every instance has a multiplexer (RCC_CCIPR1..3,
 *    11.8.40 to 11.8.42) with the same six codes: the instance's bus clock
 *    (the reset value), PLL2's and PLL3's Q outputs, the HSI's and the
 *    CSI's kernel clocks, the LSE. The bus clock is this task's default,
 *    HCLK at every rate of the clock task (stm32h5/clock.hpp), and it
 *    follows a rate change. The HSI's kernel clock is the HSI after the
 *    divider the clock task sets (RM0481 11.8.1): the system's own rate
 *    under an `hsi` clock (8, 16, 32 or 64 MHz), 32 MHz under every other,
 *    so its rate is the clock type's and the driver asks the type for it - in
 *    init() and in the clock-tag forms of set_baud(), can_baud() and
 *    actual_baud(); the forms that take a rate alone do not compile for
 *    it. The CSI (4 MHz) and the LSE are fixed rates, and their oscillators
 *    are the program's to keep running: the clock task switches the CSI
 *    off unless something in its type uses it, and never starts the LSE
 *    (Rcc::lse_enable() does). init() answers false, and touches nothing,
 *    when the source it is asked for is not running (the HSI, the CSI, the
 *    LSE or a PLL): the port would be mute. PLL2's and PLL3's Q outputs run where the
 *    program's Clock type asks for them (PllOutputs, stm32h5/clock.hpp), so
 *    their rate is the type's too: the driver asks it at init() and in the
 *    clock-tag verbs, and refuses at compile time a Q output the type does
 *    not run (a port with no clock). The resource's kernel_clock() verb is
 *    a register accessor: it writes every code the field defines, PLL3's
 *    too on a part without PLL3 (the H543/H553, where 11.8.40 calls the
 *    code reserved for USART1, 2, 3, 6 and UART4, 5, 7, 8, and 11.8.42
 *    says nothing of LPUART1's; the task refuses it there through the
 *    Clock type, which cannot run PLL3);
 *  - the clock gates: USART1 on APB2, LPUART1 on APB3, UART9 and UART12 on
 *    APB1's high register, the rest on its low one;
 *  - ES0565 2.16.1 (revisions Z, X and W): a glitch on the receive line
 *    inside the second half of a stop bit may corrupt the byte; the
 *    workaround is a noiseless line or a filter, the board's business, and
 *    the erratum does not say which flag, if any, the byte carries;
 *    2.16.2 and 2.17.1 (DMAT cleared and set again stops the transmit
 *    requests: the driver sets DMAT once and never clears it on a running
 *    transport; a closed bus clock loses the transmit request the same
 *    way, and init() raises UE from clear after its reset, which brings
 *    it back - docs/stm32h5/dma.md, "The release contract here");
 *    2.16.4 (clearing ABREN may corrupt a byte:
 *    AutoBaud's), 2.16.5 (NE set with ONEBIT: a noise count with one-bit
 *    sampling may overstate), 2.17.2 (the LPUART's transmitter at a low
 *    BRR: a low divisor is LpUart's to avoid) are listed in
 *    docs/stm32h5/usart.md with what each means for a program.
 *
 * The engine slots take stm32h5/dma.hpp's DmaTxEngine and DmaRxEngine on
 * any GPDMA channel, the requests from RM0481 table 142; the receive
 * engine runs without the kick - DMAR dropped and raised to restart a
 * receive request stalled behind a starved channel, the STM32G0's cure
 * (rx_request_restart below).
 *
 * What this family does not state (docs/stm32h5/usart.md): the EXTI line
 * of an instance, without which the wake from Stop is refused - born with
 * its first user, a program that wakes a Stop on a received byte.
 */
#pragma once

#include <stdint.h>

#include "stm32h5xx.h"

#include "st/lpuart_v4.hpp"
#include "st/regs/lpuart_v4.hpp"
#include "st/regs/usart_v4.hpp"
#include "st/usart_v4.hpp"
#include "stm32h5/chip.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/device_tables.hpp"
#include "util/placement.hpp"
#include "util/register.hpp"

namespace brio {

// ---- the pads --------------------------------------------------------------------

/// The two pads of a link, each with the AF the data sheet gives the
/// signal on that pad (DS14258 tables 15 and 16: AF7 the USARTs on most
/// pads, AF8 the UARTs and LPUART1 on many).
using UartPins = UsartV4Pins<PinSel>;
constexpr bool uart_pins_valid(const UartPins& p) { return p.valid(); }
constexpr bool uart_pins_valid_single(const UartPins& p) { return p.valid_single(); }

// ---- the kernel clock (11.8.40 .. 11.8.42) ------------------------------------------

/// The kernel clock an instance may take: the codes of USARTnSEL,
/// UARTnSEL and LPUART1SEL, the same six for every instance. `pclk` is the
/// instance's own bus clock (rcc_pclk1, 2 or 3), the reset value.
enum class UsartClock : uint8_t { pclk = 0, pll2_q = 1, pll3_q = 2, hsi = 3, csi = 4, lse = 5 };

/// Whether this family offers a kernel-clock code: the six the field
/// defines, not the two reserved ones (6 and 7). Every task alias below
/// requires it, and the resource's kernel_clock() verb refuses the rest at
/// run time. Whether a PLL output runs is the Clock type's to say
/// (usart_kernel_clock_hz()).
constexpr bool usart_kernel_clock_offered(UsartClock c) {
    return c == UsartClock::pclk || c == UsartClock::hsi || c == UsartClock::csi ||
           c == UsartClock::lse || c == UsartClock::pll2_q || c == UsartClock::pll3_q;
}

/// The rate a kernel-clock code is worth for a clock type: the bus clock
/// is the clock's (every bus at HCLK under the clock task), a constant of
/// a static Clock and 0 under a DynamicClock, whose rate the task reads at
/// each commit instead; the HSI's
/// kernel clock is the HSI after HSIDIV (RM0481 11.8.1: "hsi_ck,
/// hsi_ker_ck = 32 MHz" at the reset divider), so the clock type decides
/// it - 8, 16, 32 or 64 MHz under an `hsi` clock, 32 MHz under every
/// other; PLL2's and PLL3's Q outputs are worth the rate the type states
/// for them, 0 where it does not run them (and the task refuses a 0 at
/// compile time).
template <typename Clock>
constexpr uint32_t usart_kernel_clock_hz(UsartClock c) {
    switch (c) {
        case UsartClock::pclk:
            if constexpr (Clock::is_static) {
                return Clock::hz;
            } else {
                return 0u;   // moves with a DynamicClock's rate: the task follows it (follows_core)
            }
        case UsartClock::hsi: return hsi_undivided_hz >> Clock::hsidiv;
        case UsartClock::csi: return csi_hz;
        case UsartClock::lse: return 32'768u;
        case UsartClock::pll2_q: return Clock::pll2_q_hz;
        case UsartClock::pll3_q: return Clock::pll3_q_hz;
        default: return 0u;
    }
}

// ---- the tables ----------------------------------------------------------------------

/// What the USARTs and the LPUART of this family have in common: the pads'
/// pull, the kernel clocks and what each is worth.
struct Stm32h5UsartClocks : Stm32h5Chip {
    using PinPull = brio::PinPull;
    using KernelClock = UsartClock;

    /// write_bulk()'s crossover to the runtime's memcpy: measured on the
    /// Cortex-M33 at 250 MHz from the instruction cache
    /// (docs/stm32h5/usart.md), a byte loop takes 43 cycles for 4 bytes and
    /// 75 for 8, memcpy 42 and 47 - a tie at 4 and a lead of 28 cycles at
    /// 8, the length chosen.
    static constexpr uint32_t copy_crossover = 8;
    /// No kick under a receive engine: RM0481 56.5.20 says DMAR "must not
    /// be cleared before the DMA end of transfer", and a receive ring on
    /// the GPDMA never ends (16.4.13). The STM32G0's wedge, the kick's
    /// reason there, is that family's DMA's; on this one the receive ring
    /// was starved and recovered without it (docs/stm32h5/dma.md, "The
    /// serial ring"), which shows that starvation did not wedge it, not that
    /// no other can.
    static constexpr bool rx_request_restart = false;

    /// The bus clock follows the clock task's rate; the CSI and the LSE are
    /// fixed rates; the HSI's rate and the PLL outputs' are the clock
    /// type's (the divider its clock task sets, the rates its PllOutputs
    /// name), so their fixed rate is 0 and the driver asks
    /// kernel_clock_hz<Clock>() for them - which refuses a PLL output the
    /// type does not run, worth 0 there. The HSI, the CSI and the LSE keep
    /// running in Stop when the peripheral asks for them, and every PLL
    /// stops (RM0481 11.4.9).
    static constexpr bool follows_core(UsartClock c) { return c == UsartClock::pclk; }
    static constexpr uint32_t fixed_kernel_hz(UsartClock c) {
        return c == UsartClock::csi ? csi_hz : (c == UsartClock::lse ? 32'768u : 0u);
    }
    static constexpr bool survives_stop(UsartClock c) {
        return c == UsartClock::hsi || c == UsartClock::csi || c == UsartClock::lse;
    }
    /// The oscillator's own ready flag, or the PLL's. A port whose source is
    /// off sends nothing: a USART's request for a kernel clock does not start
    /// the HSI, the CSI or the LSE in Run mode (measured on an STM32H562 and
    /// an STM32H523, docs/stm32h5/usart.md), so init() refuses it.
    static bool kernel_clock_running(UsartClock c) {
        switch (c) {
            case UsartClock::pclk: return true;
            case UsartClock::pll2_q: return Rcc::pll_ready(2);
            case UsartClock::pll3_q: return Rcc::pll_ready(3);
            case UsartClock::hsi: return Rcc::hsi_ready();
            case UsartClock::csi: return Rcc::csi_ready();
            case UsartClock::lse: return Rcc::lse_ready();
        }
        return false;
    }
    template <typename Clock>
    static constexpr uint32_t kernel_clock_hz(UsartClock c) {
        return usart_kernel_clock_hz<Clock>(c);
    }

protected:
    /// The bus clock gate and the reset pulse of one instance (RCC_APB1LENR,
    /// APB1HENR, APB2ENR, APB3ENR and the matching RSTR), and its
    /// kernel-clock field, from the row of device_tables.hpp.
    template <UsartBusClock bc>
    [[gnu::always_inline]] static void gate(bool on) {
        if constexpr (bc.bus == UsartBus::apb2) {
            Rcc::apb2_clock(bc.mask, on);
        } else if constexpr (bc.bus == UsartBus::apb3) {
            Rcc::apb3_clock(bc.mask, on);
        } else if constexpr (bc.bus == UsartBus::apb1h) {
            Rcc::apb1h_clock(bc.mask, on);
        } else {
            Rcc::apb1l_clock(bc.mask, on);
        }
    }
    template <UsartBusClock bc>
    [[gnu::always_inline]] static void pulse_reset() {
        if constexpr (bc.bus == UsartBus::apb2) {
            Rcc::apb2_reset(bc.mask);
        } else if constexpr (bc.bus == UsartBus::apb3) {
            Rcc::apb3_reset(bc.mask);
        } else if constexpr (bc.bus == UsartBus::apb1h) {
            Rcc::apb1h_reset(bc.mask);
        } else {
            Rcc::apb1l_reset(bc.mask);
        }
    }
    template <UsartClockSelect sel>
    [[gnu::always_inline]] static bool select(UsartClock c) {
        if (!usart_kernel_clock_offered(c)) {
            return false;
        }
        (void)Rcc::kernel_clock(sel.reg, sel.pos, 3u, static_cast<uint32_t>(c));
        return true;
    }
    template <UsartClockSelect sel>
    [[gnu::always_inline]] static UsartClock selected() {
        return static_cast<UsartClock>(Rcc::kernel_clock(sel.reg, sel.pos, 3u));
    }
};

/// USART1..USART12 as the driver asks for them (st/usart_v4.hpp's
/// UsartV4Chip). Every answer reads stm32h5/device_tables.hpp, so an
/// instance a part does not have fails where the resource is named.
struct Stm32h5Usart : Stm32h5UsartClocks {
    using Options = UsartV4Options<Stm32h5UsartClocks>;

    template <uint8_t n>
    static constexpr bool present() { return usart_present(n); }
    template <uint8_t n>
    [[gnu::always_inline]] static UsartV4Regs::Block<Word>& regs() {
        return block_at<UsartV4Regs::Block<Word>>(usart_base(n));
    }
    template <uint8_t n>
    static constexpr IRQn_Type irq() { return usart_irq(n); }

    /// Tables 624 and 625: a full USART every row, a basic UART every row
    /// but the synchronous and smartcard modes. No instance states a wake
    /// line (above).
    template <uint8_t n>
    static constexpr UsartV4Features features() {
        constexpr bool full = usart_is_full(n);
        return UsartV4Features{
            .full = full,
            .fifo = true,
            .prescaler = true,
            .clock_select = usart_clock_select(n).reg != 0u,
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
    static bool select_kernel_clock(UsartClock c) { return select<usart_clock_select(n)>(c); }
    template <uint8_t n>
    static UsartClock kernel_clock() { return selected<usart_clock_select(n)>(); }

    /// The instance's two GPDMA requests, CxTR2.REQSEL's numbers in RM0481
    /// table 142 (stm32h5/device_tables.hpp): no device header spells them.
    /// 0xFF where the part lacks the instance or its manual was not read -
    /// and there stm32h5/dma.hpp refuses the channel first.
    template <uint8_t n>
    static constexpr uint8_t dma_rx_request() { return gpdma_usart_rx_request(n); }
    template <uint8_t n>
    static constexpr uint8_t dma_tx_request() { return gpdma_usart_tx_request(n); }
};

/// LPUART1, in the same words: table 625's low-power column.
struct Stm32h5Lpuart : Stm32h5UsartClocks {
    using Options = UsartV4Options<Stm32h5UsartClocks>;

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
    static bool select_kernel_clock(UsartClock c) { return select<lpuart_clock_select(n)>(c); }
    template <uint8_t n>
    static UsartClock kernel_clock() { return selected<lpuart_clock_select(n)>(); }
    template <uint8_t n>
    static constexpr uint8_t dma_rx_request() { return gpdma_lpuart_rx_request(n); }
    template <uint8_t n>
    static constexpr uint8_t dma_tx_request() { return gpdma_lpuart_tx_request(n); }
};

static_assert(UsartV4Chip<Stm32h5Usart>);
static_assert(UsartV4Chip<Stm32h5Lpuart>);

// ---- the public names ----------------------------------------------------------------

/// USART/UARTn, the resource.
template <uint8_t n>
using Usart = UsartV4<Stm32h5Usart, n>;

/// The task's options: every member and default is UsartV4Options'
/// (brio/st/usart_v4.hpp).
using UartOptions = Stm32h5Usart::Options;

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
/// PLL2's and PLL3's Q outputs are kernel clocks where the program's Clock
/// type runs them; the driver refuses one it does not run at init(), where the
/// clock type says it is worth 0, here and in every alias below.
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
using SyncHost = UsartV4SyncHost<Stm32h5Usart, n, pins, ck>;
template <uint8_t n, UartPins pins>
using IrdaLink = UsartV4IrdaLink<Stm32h5Usart, n, pins>;
template <uint8_t n>
using AutoBaud = UsartV4AutoBaud<Stm32h5Usart, n>;
template <uint8_t n, PinSel pad, PinSel ck = PinSel{}>
using Smartcard = UsartV4Smartcard<Stm32h5Usart, n, pad, ck>;

/// LPUART1, the resource, and the task over it.
template <uint8_t n>
using Lpuart = LpuartV4<Stm32h5Lpuart, n>;

template <uint8_t n, UartPins pins, uint32_t rx_size = 64, uint32_t tx_size = 256,
          typename TxEngine = NoDmaEngine, typename RxEngine = NoDmaEngine,
          UartOptions opts = UartOptions{}, typename Placement = InFlash>
    requires(usart_kernel_clock_offered(opts.kernel_clock))
using LpUart = UsartV4Uart<Lpuart<n>, pins, rx_size, tx_size, TxEngine, RxEngine, opts, Placement>;

} // namespace brio
