/*
 * usart.hpp
 *
 * The STM32G4's USART, UART and LPUART (RM0440 ch. 40 and 41) as a serial
 * port for a program: the console a program prints to, a line-oriented
 * link, a byte transport to another chip. The block is the IP the
 * `st_usart/` stratum is written over (brio/st_usart/usart.hpp, the
 * resource StUsart and the task UartTask; docs/st_usart/README.md): RM0440
 * 40.8 describes the same twelve registers at the same offsets, bit for
 * bit (USART_CR1 to USART_PRESC), and the same chapter text section by
 * section; this header is the STM32G4's facts and the public names an
 * application uses:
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
 *                the IP's other personalities over this family's facts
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
 * Who calls what, and from where, is the IP's contract and is stated
 * there (brio/st_usart/usart.hpp's header): init() and release() are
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
 * What this family does not give the IP yet, with its reason in
 * docs/stm32g4/usart.md: the wake from Stop (no Stop site). The Uart's two
 * engine slots take the engines of stm32g4/dma.hpp; both are empty by
 * default (NoDmaEngine).
 */
#pragma once

#include <stdint.h>

#include "stm32g4xx.h"

#include "kernel/platform.hpp"
#include "st_usart/usart.hpp"
#include "st_usart/lpuart.hpp"
#include "stm32g4/clock.hpp"
#include "stm32g4/device_tables.hpp"
#include "stm32g4/dma_engine.hpp"
#include "stm32g4/nvic.hpp"
#include "stm32g4/pin.hpp"
#include "stm32g4/platform.hpp"
#include "util/placement.hpp"

namespace brio {

// ---- the pads --------------------------------------------------------------------

/// The two pads of a link, each with the AF the data sheet gives the
/// signal on that pad (DS12288 table 13: AF7 for USART1..3 on their pads,
/// another number per pad for UART4, UART5 and LPUART1). No header symbol
/// can check the AF number: the data sheet is the authority, the bench
/// the proof.
struct UartPins {
    PinSel tx;
    PinSel rx;
};

constexpr bool uart_pins_valid(const UartPins& p) {
    return p.tx.valid() && p.rx.valid() && !(p.tx.port == p.rx.port && p.tx.pin == p.rx.pin);
}

/// A single-wire link (half-duplex, the smartcard's wire): only the TX pad.
constexpr bool uart_pins_valid_single(const UartPins& p) { return p.tx.valid(); }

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

// ---- the family's facts --------------------------------------------------------------

/// The EXTI's mask verbs for a wake line, which the IP asks of an
/// instance whose features name one. No instance names one on this
/// stratum (no Stop site yet), so both verbs refuse.
struct Stm32g4NoWake {
    Stm32g4NoWake() = delete;
    static bool interrupt(uint8_t, bool) { return false; }
    static bool interrupt(uint8_t) { return false; }
};

/**
 * The STM32G4's answers to st_usart's StUsartChip contract, one traits
 * type for the USART/UART instances (kind usart, n = 1..5 where the part
 * has them) and LPUART1 (kind lpuart, n = 1). Every per-instance answer
 * reads stm32g4/device_tables.hpp, so an instance a part does not have
 * fails where the resource is named.
 */
struct Stm32g4Usart {
    Stm32g4Usart() = delete;

    using Regs = USART_TypeDef;
    using Irq = IRQn_Type;
    using Interrupts = Nvic;
    using Guard = InterruptGuard;
    using Platform = Stm32g4Platform<>;
    using Wake = Stm32g4NoWake;
    using Pins = UartPins;
    using PinSel = brio::PinSel;
    using PinSpeed = brio::PinSpeed;
    using KernelClock = UsartClock;
    using DmaRequest = uint8_t;
    using DmaPriority = brio::DmaPriority;
    using NoEngine = NoDmaEngine;
    using Options = StUartOptions<Stm32g4Usart>;

    /// The TX pad's slew class unless the options say otherwise: low
    /// serves every console rate (DS12288 table 56: the low class reaches
    /// 5 MHz into 50 pF at 2.7 V and above).
    static constexpr PinSpeed default_tx_speed = PinSpeed::low;
    /// The levels a receive and a transmit engine would arm at (DMA_CCRx.PL,
    /// 12.6.3): a receive FIFO starved past its eight characters loses the
    /// next one, so the top level; a transmit that waits loses nothing, so
    /// the next. No engine exists on this stratum yet; the levels are
    /// stated so the options compile.
    static constexpr DmaPriority rx_dma_priority = DmaPriority::very_high;
    static constexpr DmaPriority tx_dma_priority = DmaPriority::high;
    /// Table 370: eight characters each way, every instance.
    static constexpr uint8_t fifo_depth = 8;
    /// write_bulk()'s crossover to the runtime's memcpy: NOT measured on
    /// this family (docs/stm32g4/usart.md, "Not covered yet"); 8, the
    /// first length at which the runtime's copy moves two whole words.
    static constexpr uint32_t copy_crossover = 8;
    /// No receive engine exists, so no kick.
    static constexpr bool rx_request_restart = false;

    template <StUsartKind k, uint8_t n>
    static constexpr bool present() {
        return k == StUsartKind::usart ? usart_present(n) : lpuart_present(n);
    }

    template <StUsartKind k, uint8_t n>
    [[gnu::always_inline]] static USART_TypeDef& regs() {
        if constexpr (k == StUsartKind::usart) {
            return *reinterpret_cast<USART_TypeDef*>(usart_base(n));
        } else {
            return *reinterpret_cast<USART_TypeDef*>(lpuart_base(n));
        }
    }

    template <StUsartKind k, uint8_t n>
    static constexpr IRQn_Type irq() {
        if constexpr (k == StUsartKind::usart) {
            return usart_irq(n);
        } else {
            return lpuart_irq(n);
        }
    }

    /// Table 370 for one instance: a full USART every row, a basic UART
    /// every row but the synchronous and smartcard modes, the LPUART the
    /// FIFO, the prescaler and the multiplexer. No instance states a wake
    /// line (above).
    template <StUsartKind k, uint8_t n>
    static constexpr StUsartFeatures features() {
        if constexpr (k == StUsartKind::usart) {
            constexpr bool full = usart_is_full(n);
            return StUsartFeatures{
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
        } else {
            return StUsartFeatures{
                .full = false,
                .fifo = true,
                .prescaler = true,
                .clock_select = lpuart_clock_select_pos(n) != 0xFFu,
                .exti_line = 0xFF,
            };
        }
    }

    /// The device header's instance macros, at run time - the second
    /// opinion a suite compares the feature table and the silicon against.
    template <StUsartKind k, uint8_t n, StUsartHeaderFact f>
    [[gnu::always_inline]] static bool header_has() {
        USART_TypeDef* const r = &regs<k, n>();   // the macros take one argument, and a template id has a comma
        if constexpr (f == StUsartHeaderFact::fifo) {
            return IS_UART_FIFO_INSTANCE(r) != 0;
        } else if constexpr (f == StUsartHeaderFact::auto_baud) {
            return IS_USART_AUTOBAUDRATE_DETECTION_INSTANCE(r) != 0;
        } else if constexpr (f == StUsartHeaderFact::lin) {
            return IS_UART_LIN_INSTANCE(r) != 0;
        } else if constexpr (f == StUsartHeaderFact::irda) {
            return IS_IRDA_INSTANCE(r) != 0;
        } else if constexpr (f == StUsartHeaderFact::smartcard) {
            return IS_SMARTCARD_INSTANCE(r) != 0;
        } else if constexpr (f == StUsartHeaderFact::half_duplex) {
            return IS_UART_HALFDUPLEX_INSTANCE(r) != 0;
        } else if constexpr (f == StUsartHeaderFact::flow_control) {
            return IS_UART_HWFLOW_INSTANCE(r) != 0;
        } else if constexpr (f == StUsartHeaderFact::driver_enable) {
            return IS_UART_DRIVER_ENABLE_INSTANCE(r) != 0;
        } else if constexpr (f == StUsartHeaderFact::wake_from_stop) {
            return IS_UART_WAKEUP_FROMSTOP_INSTANCE(r) != 0;
        } else {
            return IS_USART_INSTANCE(r) != 0;
        }
    }

    /// The bus clock gate (RCC_APB1ENR1, APB1ENR2, APB2ENR).
    template <StUsartKind k, uint8_t n>
    [[gnu::always_inline]] static void bus_clock(bool on) {
        constexpr UsartBusClock bc = k == StUsartKind::usart ? usart_bus_clock(n) : lpuart_bus_clock(n);
        if constexpr (bc.bus == UsartBus::apb2) {
            Rcc::apb2_clock(bc.mask, on);
        } else if constexpr (bc.bus == UsartBus::apb1r2) {
            Rcc::apb1r2_clock(bc.mask, on);
        } else {
            Rcc::apb1r1_clock(bc.mask, on);
        }
    }

    /// The reset pulse in the matching RSTR: the reset bits sit at the
    /// positions of the enable bits (7.4.11 to 7.4.13 against 7.4.17 to
    /// 7.4.19).
    template <StUsartKind k, uint8_t n>
    [[gnu::always_inline]] static void reset() {
        constexpr UsartBusClock bc = k == StUsartKind::usart ? usart_bus_clock(n) : lpuart_bus_clock(n);
        if constexpr (bc.bus == UsartBus::apb2) {
            Rcc::apb2_reset(bc.mask);
        } else if constexpr (bc.bus == UsartBus::apb1r2) {
            Rcc::apb1r2_reset(bc.mask);
        } else {
            Rcc::apb1r1_reset(bc.mask);
        }
    }

    /// The kernel-clock selector field, written and read.
    template <StUsartKind k, uint8_t n>
    [[gnu::always_inline]] static bool select_kernel_clock(UsartClock c) {
        if (!usart_kernel_clock_offered(c)) {
            return false;
        }
        constexpr uint8_t pos = k == StUsartKind::usart ? usart_clock_select_pos(n) : lpuart_clock_select_pos(n);
        Rcc::kernel_clock(pos, static_cast<uint32_t>(c));
        return true;
    }
    template <StUsartKind k, uint8_t n>
    [[gnu::always_inline]] static UsartClock kernel_clock() {
        constexpr uint8_t pos = k == StUsartKind::usart ? usart_clock_select_pos(n) : lpuart_clock_select_pos(n);
        return static_cast<UsartClock>(Rcc::kernel_clock(pos));
    }

    /// The instance's two DMAMUX requests (RM0440 table 93): the receive
    /// one, and the transmit one after it. No device header declares them.
    template <StUsartKind k, uint8_t n>
    static constexpr uint8_t dma_rx_request() {
        static_assert(k == StUsartKind::usart ? n >= 1u && n <= 5u : n == 1u,
                      "brio Usart: no DMA request is known for this instance (RM0440 table 93)");
        return k == StUsartKind::usart ? static_cast<uint8_t>(22u + 2u * n) : uint8_t{34};
    }
    template <StUsartKind k, uint8_t n>
    static constexpr uint8_t dma_tx_request() {
        return static_cast<uint8_t>(dma_rx_request<k, n>() + 1u);
    }

    /// The kernel clocks: PCLK and SYSCLK follow the clock task's rate;
    /// the HSI16 and the LSE are fixed rates. The HSI16 and the LSE keep
    /// running in Stop for a peripheral that asks (RM0440 6.3.6), the core
    /// clocks do not; nothing reaches survives_stop on this stratum yet,
    /// the wake from Stop being declined (Stm32g4NoWake).
    static constexpr bool follows_core(UsartClock c) { return c == UsartClock::pclk || c == UsartClock::sysclk; }
    static constexpr uint32_t core_divisor(UsartClock) { return 1u; }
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

    static constexpr bool pins_valid(const UartPins& p) { return uart_pins_valid(p); }
    static constexpr bool pins_valid_single(const UartPins& p) { return uart_pins_valid_single(p); }
    static constexpr bool pad_valid(const brio::PinSel& s) { return s.valid(); }

    /// One pad is the family's own pin (stm32g4/pin.hpp).
    template <brio::PinSel sel>
    using Pad = Pin<sel.port, sel.pin>;
    static constexpr PinFunction pad_function(const brio::PinSel& s) { return s.function; }
    /// TX, CK, DE, RTS: push-pull at a slew class.
    static constexpr PinConfig pad_output(brio::PinSpeed s) { return {.speed = s}; }
    /// RX, CTS: the pull-up, so an unconnected input reads idle.
    static constexpr PinConfig pad_pulled() { return {.pull = PinPull::up}; }
    /// The half-duplex wire: the pull-up, open drain or push-pull.
    static constexpr PinConfig pad_single_wire(bool open_drain, brio::PinSpeed s) {
        return {.pull = PinPull::up, .open_drain = open_drain, .speed = s};
    }
    /// The smartcard's wire: open drain with the pull-up.
    static constexpr PinConfig pad_open_drain_pulled() { return {.pull = PinPull::up, .open_drain = true}; }
    /// Held at a level by a pull, off the block.
    static constexpr PinPull pad_hold(bool high) { return high ? PinPull::up : PinPull::down; }

    template <typename Tx, typename Rx>
    static constexpr bool engines_distinct() {
        if constexpr (Tx::present && Rx::present) {
            return Tx::controller != Rx::controller || Tx::channel != Rx::channel;
        } else {
            return true;
        }
    }
    template <typename Engine, typename Owner>
    static consteval bool engine_claimed() {
        return dma_engine_claim<Engine, Owner>();
    }
};

static_assert(StUsartChip<Stm32g4Usart>);

// ---- the public names ----------------------------------------------------------------

/// USARTn or UARTn, the resource: st_usart's StUsart over this family's facts.
template <uint8_t n>
struct Usart : StUsart<Stm32g4Usart, n> {};

/// The task's options, the IP's struct over this family's facts: every
/// member and default is StUartOptions' (brio/st_usart/usart.hpp).
using UartOptions = StUartOptions<Stm32g4Usart>;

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
using Uart = UartTask<Usart<n>, pins, rx_size, tx_size, TxEngine, RxEngine, opts, Placement>;

/// RS-485: a Uart with the driver enable on the RTS pad.
template <uint8_t n, UartPins pins, PinSel de_pin, uint8_t assertion = 0, uint8_t deassertion = 0,
          uint32_t rx_size = 64, uint32_t tx_size = 256, UartOptions base = UartOptions{},
          typename Placement = InFlash>
    requires(usart_kernel_clock_offered(base.kernel_clock))
using Rs485 = UartTask<Usart<n>, pins, rx_size, tx_size, NoDmaEngine, NoDmaEngine,
                       uart_with_driver_enable(base, de_pin, assertion, deassertion), Placement>;

/// The four polled personalities (brio/st_usart/usart.hpp has each one's
/// comment).
template <uint8_t n, UartPins pins, PinSel ck>
using SyncHost = StSyncHost<Stm32g4Usart, n, pins, ck>;
template <uint8_t n, UartPins pins>
using IrdaLink = StIrdaLink<Stm32g4Usart, n, pins>;
template <uint8_t n>
using AutoBaud = StAutoBaud<Stm32g4Usart, n>;
template <uint8_t n, PinSel pad, PinSel ck = PinSel{}>
using Smartcard = StSmartcard<Stm32g4Usart, n, pad, ck>;

/// LPUART1, the resource, and the task over it.
template <uint8_t n>
struct Lpuart : StLpuart<Stm32g4Usart, n> {};

template <uint8_t n, UartPins pins, uint32_t rx_size = 64, uint32_t tx_size = 256,
          typename TxEngine = NoDmaEngine, typename RxEngine = NoDmaEngine,
          UartOptions opts = UartOptions{}, typename Placement = InFlash>
    requires(usart_kernel_clock_offered(opts.kernel_clock))
using LpUart = UartTask<Lpuart<n>, pins, rx_size, tx_size, TxEngine, RxEngine, opts, Placement>;

} // namespace brio
