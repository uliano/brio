/*
 * usart.hpp
 *
 * The STM32G0's USART (RM0444 ch. 33) as a serial port for a program:
 * the console a program prints to, a line-oriented link, a byte
 * transport to another chip, or one of the protocol shapes the
 * peripheral offers (RS-485, LIN, smartcard, IrDA, a synchronous
 * master). The block is ST's USART design, which the STM32H5 carries
 * too, so its driver is written once, in the IP stratum st_usart/ (a
 * directory of brio/ named for a peripheral design rather than for a
 * silicon: st_usart/usart.hpp, and docs/st_usart/README.md for the
 * engine's facts, costs and bench findings). This file is what the G0
 * adds: the family's facts as one traits type, `Stm32g0Usart`, and the
 * public names every G0 program uses, as aliases of the IP's templates.
 *
 *  Usart<n>              the resource (st_usart's StUsart): which
 *                        instance, where its registers are, its bus
 *                        clock, its kernel-clock multiplexer where it has
 *                        one, its NVIC line, its EXTI wake line, the
 *                        whole register description of chapter 33 and the
 *                        flag surface - one function per register fact;
 *  Uart<n, pins, ...>    the task (st_usart's UartTask): the asynchronous
 *                        byte transport with a transmit ring and a
 *                        receive ring served by one interrupt body -
 *                        every console's personality, a ByteTransport for
 *                        print() and LineReader. stm32g0/lpuart.hpp's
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
 * IP's (st_usart/usart.hpp's opening comment): init() and release() from
 * setup, isr() from the program's handler for the instance's vector, the
 * transmit and receive verbs from the main context, never from an
 * interrupt handler.
 *
 * What the G0 states, each in the traits below:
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
 *    macros, which are not constant expressions - and the resource's
 *    `has_*()` verbs are the run-time reads of those very macros, so a
 *    suite can compare the table, the header and the silicon against each
 *    other, which is what the bench does;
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

#include "stm32g0/clock.hpp"
#include "stm32g0/device_tables.hpp"
#include "stm32g0/dma_engine.hpp"
#include "stm32g0/exti.hpp"
#include "stm32g0/nvic.hpp"
#include "stm32g0/pin.hpp"
#include "stm32g0/platform.hpp"
#include "st_usart/usart.hpp"

namespace brio {

// ---- the pads --------------------------------------------------------------------

/// The two pads of a link, each with the AF the datasheet gives the
/// signal on that pad (DS13560 tables 13..24). No header symbol can
/// check the AF number: the datasheet is the authority, the bench the
/// proof.
struct UartPins {
    PinSel tx;
    PinSel rx;
};

constexpr bool uart_pins_valid(const UartPins& p) {
    return p.tx.valid() && p.rx.valid() &&
           !(p.tx.port == p.rx.port && p.tx.pin == p.rx.pin);
}

/// A single-wire link (33.5.15 half-duplex, and smartcard's own single
/// wire): only the TX pad exists, and it is open drain with a pull-up.
constexpr bool uart_pins_valid_single(const UartPins& p) { return p.tx.valid(); }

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

// ---- the engines -------------------------------------------------------------------

/// Two engines on one transport must not name the same DMA channel: a
/// channel moves data ONE way, and pointing both directions at it would
/// have each re-programming the other's block. Generic over any engine
/// that says `present`, `controller` and `channel` - `if constexpr` keeps
/// those from being looked up on an absent engine, which is what lets
/// NoDmaEngine (stm32g0/dma_engine.hpp, the slots' default, shared with
/// stm32g0/spi.hpp) stay a two-line tag.
template <typename Tx, typename Rx>
constexpr bool uart_engines_distinct() {
    if constexpr (Tx::present && Rx::present) {
        return Tx::controller != Rx::controller || Tx::channel != Rx::channel;
    } else {
        return true;
    }
}

// ---- the options ------------------------------------------------------------------

/**
 * Everything the chapter offers a byte transport, as one constexpr
 * struct (st_usart/usart.hpp's StUartOptions has every member's
 * comment). This family keeps its own struct rather than naming the
 * IP's template, because the options type's name is in every task's
 * symbol (Usart<n>, below, says why that counts). The members, their
 * order and their defaults are StUartOptions<Stm32g0Usart>'s, which
 * st_usart's StUsartOptions checks where a task is named.
 */
struct UartOptions {
    UsartClock kernel_clock = UsartClock::pclk;   ///< RCC_CCIPR USARTnSEL / LPUARTnSEL
    UsartPrescaler prescaler = UsartPrescaler::div1;
    bool over8 = false;
    UartFifo fifo{};
    UartFifoThreshold rx_threshold = UartFifoThreshold::half;
    UartFifoThreshold tx_threshold = UartFifoThreshold::full_or_empty;
    uint32_t rx_timeout = 10;
    bool swap = false;
    bool invert_tx = false;
    bool invert_rx = false;
    bool invert_data = false;
    bool msb_first = false;
    bool half_duplex = false;
    PinSpeed tx_speed = PinSpeed::low;   ///< OSPEEDR, 7.4.3
    bool single_wire_push_pull = false;
    bool one_bit = false;
    bool overrun_disable = false;
    bool driver_enable = false;
    PinSel de_pin{};
    uint8_t de_assertion = 0;
    uint8_t de_deassertion = 0;
    bool de_active_low = false;
    bool rts = false;
    bool cts = false;
    PinSel rts_pin{};
    PinSel cts_pin{};
    UsartWakeSource wake_from_stop = UsartWakeSource::none;
    DmaPriority rx_priority = DmaPriority::very_high;   ///< CCR.PL, RM0444 10.4.4
};

// ---- the family's facts --------------------------------------------------------------

/**
 * The STM32G0's answers to st_usart's StUsartChip contract, one traits
 * type for both of the IP's designs on this family: the USARTs (kind
 * usart, n = 1..6 where the part has them) and the LPUARTs (kind lpuart,
 * n = 1..2). Every per-instance answer reads stm32g0/device_tables.hpp,
 * the family's reserve, so an instance a part does not bond fails where
 * the resource is named. Nothing here runs on its own: the static
 * functions are the resource's verbs' bodies, inlined into them.
 */
struct Stm32g0Usart {
    Stm32g0Usart() = delete;

    using Regs = USART_TypeDef;
    using Irq = IRQn_Type;
    using Interrupts = Nvic;
    using Guard = InterruptGuard;
    using Platform = Stm32g0Platform<>;
    using Wake = Exti;
    using Pins = UartPins;
    using PinSel = brio::PinSel;
    using PinSpeed = brio::PinSpeed;
    using KernelClock = UsartClock;
    using DmaRequest = uint8_t;
    using DmaPriority = brio::DmaPriority;
    using NoEngine = NoDmaEngine;
    using Options = UartOptions;

    /// The TX pad's slew class unless the options say otherwise (OSPEEDR,
    /// 7.4.3): low serves the console rates.
    static constexpr PinSpeed default_tx_speed = PinSpeed::low;
    /// The receive engine's level, very high: RDR and the FIFO behind it
    /// hold nine characters at most, and a channel starved past them loses
    /// the next one to an overrun (docs/design/dma.md). The transmit
    /// engine's, high: a transmit channel that waits leaves TXE standing
    /// and the line idle a while, and loses nothing.
    static constexpr DmaPriority rx_dma_priority = DmaPriority::very_high;
    static constexpr DmaPriority tx_dma_priority = DmaPriority::high;
    /// Table 184: eight characters each way.
    static constexpr uint8_t fifo_depth = 8;
    /// write_bulk()'s crossover to the runtime's memcpy, measured on the
    /// Cortex-M0+ at 64 MHz and two wait states (docs/st_usart/README.md,
    /// "What it costs").
    static constexpr uint32_t copy_crossover = 24;
    /// The receive engine's kick is this family's cure for its FIFO wedge
    /// (docs/stm32g0/usart.md, "The receive FIFO under a starved
    /// channel"): DMAR dropped and raised under a running ring.
    static constexpr bool rx_request_restart = true;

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

    /// Tables 183/184 for one instance. A full USART has every row; a
    /// basic one synchronous mode alone; an LPUART the FIFO, the
    /// prescaler, the multiplexer and the wake. No full instance lacks a
    /// row and no basic one has one beyond synchronous mode, which is why
    /// usart_is_full() is the one table the reserve keeps.
    template <StUsartKind k, uint8_t n>
    static constexpr StUsartFeatures features() {
        if constexpr (k == StUsartKind::usart) {
            constexpr bool full = usart_is_full(n);
            return StUsartFeatures{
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
        } else {
            return StUsartFeatures{
                .full = false,
                .fifo = true,
                .prescaler = true,
                .clock_select = lpuart_clock_select_pos(n) != 0xFF,
                .exti_line = lpuart_exti_line(n),
            };
        }
    }

    /// The device header's instance macros, at run time.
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
            // IS_USART_INSTANCE is the header's "USART Instances :
            // Synchronous mode" macro, and it lists all six USARTs.
            return IS_USART_INSTANCE(r) != 0;
        }
    }

    /// RCC_APBENR1/2: the bus clock gate.
    template <StUsartKind k, uint8_t n>
    [[gnu::always_inline]] static void bus_clock(bool on) {
        constexpr UsartBusClock bc =
            k == StUsartKind::usart ? usart_bus_clock(n) : lpuart_bus_clock(n);
        if constexpr (bc.apb2) {
            Rcc::apb2_clock(bc.mask, on);
        } else {
            Rcc::apb1_clock(bc.mask, on);
        }
    }

    /// RCC_APBRSTR1/2: the reset pulse, set then cleared.
    template <StUsartKind k, uint8_t n>
    [[gnu::always_inline]] static void reset() {
        constexpr UsartBusClock bc =
            k == StUsartKind::usart ? usart_bus_clock(n) : lpuart_bus_clock(n);
        if constexpr (bc.apb2) {
            RCC->APBRSTR2 = RCC->APBRSTR2 | bc.mask;
            RCC->APBRSTR2 = RCC->APBRSTR2 & ~bc.mask;
        } else {
            RCC->APBRSTR1 = RCC->APBRSTR1 | bc.mask;
            RCC->APBRSTR1 = RCC->APBRSTR1 & ~bc.mask;
        }
    }

    /// RCC_CCIPR's USARTnSEL / LPUARTnSEL field, written and read; every
    /// code of the four is offered, so the write always answers true.
    template <StUsartKind k, uint8_t n>
    [[gnu::always_inline]] static bool select_kernel_clock(UsartClock c) {
        if constexpr (k == StUsartKind::usart) {
            Rcc::kernel_clock(usart_clock_select_pos(n), static_cast<uint8_t>(c));
        } else {
            Rcc::kernel_clock(lpuart_clock_select_pos(n), static_cast<uint8_t>(c));
        }
        return true;
    }
    template <StUsartKind k, uint8_t n>
    [[gnu::always_inline]] static UsartClock kernel_clock() {
        if constexpr (k == StUsartKind::usart) {
            return static_cast<UsartClock>(Rcc::kernel_clock(usart_clock_select_pos(n)));
        } else {
            return static_cast<UsartClock>(Rcc::kernel_clock(lpuart_clock_select_pos(n)));
        }
    }

    /**
     * The DMAMUX request lines each instance publishes (RM0444 table 55).
     * They live here and not in stm32g0/device_tables.hpp because no
     * device header of this pack declares them - the DMAMUX_REQ_*
     * spellings are ST's HAL/LL, which this project does not vendor -
     * and stm32g0/dma.hpp takes a plain request id and knows nothing
     * about USARTs. The numbers are the same on every part of the
     * family; an instance a part does not bond has no user for its row.
     * LPUART1's rows are the ones the table calls `LPUART_RX` and
     * `LPUART_TX` without an index - 14 and 15, low down among the I2Cs
     * and the SPIs and nowhere near the USARTs' block - while LPUART2
     * sits at 64 and 65 with the rest of the G0B1 class's additions.
     * Reading the table by shape rather than by name puts LPUART1 at 22
     * and 23, which are TIM1_CH3 and TIM1_CH4.
     */
    template <StUsartKind k, uint8_t n>
    static constexpr uint8_t dma_rx_request() {
        if constexpr (k == StUsartKind::lpuart) {
            return n == 1 ? 14 : 64;
        } else {
            switch (n) {
                case 1: return 50;
                case 2: return 52;
                case 3: return 54;
                case 4: return 56;
                case 5: return 74;
                default: return 76;
            }
        }
    }
    template <StUsartKind k, uint8_t n>
    static constexpr uint8_t dma_tx_request() {
        if constexpr (k == StUsartKind::lpuart) {
            return n == 1 ? 15 : 65;
        } else {
            switch (n) {
                case 1: return 51;
                case 2: return 53;
                case 3: return 55;
                case 4: return 57;
                case 5: return 75;
                default: return 77;
            }
        }
    }

    /// The kernel clocks: PCLK and SYSCLK are the clock tag's rate (the
    /// clock task pins the prescalers, so SYSCLK = PCLK) and move with
    /// it; HSI16 and LSE do not, and they are the two that keep running in
    /// Stop (33.5.21).
    static constexpr bool follows_core(UsartClock c) {
        return c == UsartClock::pclk || c == UsartClock::sysclk;
    }
    static constexpr uint32_t core_divisor(UsartClock) { return 1u; }
    static constexpr uint32_t fixed_kernel_hz(UsartClock c) {
        return c == UsartClock::hsi16 ? 16'000'000u : 32768u;
    }
    /// Not asked of the silicon on this family: whether a port's request for
    /// a kernel clock starts the HSI16 or the LSE was not measured, and a
    /// port on an oscillator that is off may be mute (docs/stm32h5/usart.md
    /// has the STM32H5's, where it is).
    static constexpr bool kernel_clock_running(UsartClock) { return true; }
    static constexpr bool survives_stop(UsartClock c) {
        return c == UsartClock::hsi16 || c == UsartClock::lse;
    }
    template <typename Clock>
    static constexpr uint32_t kernel_clock_hz(UsartClock c) {
        return usart_kernel_clock_hz<Clock>(c);
    }

    static constexpr bool pins_valid(const UartPins& p) { return uart_pins_valid(p); }
    static constexpr bool pins_valid_single(const UartPins& p) {
        return uart_pins_valid_single(p);
    }
    static constexpr bool pad_valid(const brio::PinSel& s) { return s.valid(); }

    /// One pad is the family's own pin (stm32g0/pin.hpp), and the IP
    /// hands it over with the alternate function its selection names, in
    /// one of five setups.
    template <brio::PinSel sel>
    using Pad = Pin<sel.port, sel.pin>;
    static constexpr PinFunction pad_function(const brio::PinSel& s) { return s.function; }
    /// TX, CK, DE, RTS: push-pull at a slew class (OSPEEDR, 7.4.3).
    static constexpr PinConfig pad_output(brio::PinSpeed s) { return {.speed = s}; }
    /// RX, CTS: the pull-up, so an unconnected input reads idle.
    static constexpr PinConfig pad_pulled() { return {.pull = PinPull::up}; }
    /// The half-duplex wire (33.5.15): the pull-up, open drain or
    /// push-pull as the options say.
    static constexpr PinConfig pad_single_wire(bool open_drain, brio::PinSpeed s) {
        return {.pull = PinPull::up, .open_drain = open_drain, .speed = s};
    }
    /// The smartcard's wire: open drain with the pull-up.
    static constexpr PinConfig pad_open_drain_pulled() {
        return {.pull = PinPull::up, .open_drain = true};
    }
    /// Held at a level by a pull, off the block (IrdaLink's idle).
    static constexpr PinPull pad_hold(bool high) { return high ? PinPull::up : PinPull::down; }

    template <typename Tx, typename Rx>
    static constexpr bool engines_distinct() {
        return uart_engines_distinct<Tx, Rx>();
    }
    template <typename Engine, typename Owner>
    static consteval bool engine_claimed() {
        return dma_engine_claim<Engine, Owner>();
    }
};

static_assert(StUsartChip<Stm32g0Usart>);

// ---- the public names ----------------------------------------------------------------

/**
 * USARTn, the resource: st_usart's StUsart over this family's facts.
 *
 * A class of its own deriving from the IP's, and not an alias, for one
 * measured reason: a type's name is part of the symbol of every task
 * built over it, and the linker orders the long-branch veneers to an
 * SRAM-placed handler (a task's `InRam` placement) by symbol - an alias
 * renames `UartTask<Usart<1>, ...>` to `UartTask<StUsart<Stm32g0Usart,
 * 1>, ...>` and moves those images, the code itself unchanged. It adds
 * nothing: every member is the IP's.
 */
template <uint8_t n>
struct Usart : StUsart<Stm32g0Usart, n> {};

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
using Uart = UartTask<Usart<n>, pins, rx_size, tx_size, TxEngine, RxEngine, opts, Placement>;

/// RS-485: a Uart with the driver enable of 33.5.20 on the RTS pad. The
/// DE timings are SAMPLE times (1/16 of a bit at OVER8 = 0), which is
/// the one thing about this feature that is easy to get wrong.
template <uint8_t n, UartPins pins, PinSel de_pin, uint8_t assertion = 0,
          uint8_t deassertion = 0, uint32_t rx_size = 64, uint32_t tx_size = 256,
          UartOptions base = UartOptions{}, typename Placement = InFlash>
using Rs485 = UartTask<Usart<n>, pins, rx_size, tx_size, NoDmaEngine, NoDmaEngine,
                       uart_with_driver_enable(base, de_pin, assertion, deassertion), Placement>;

/// The four polled personalities (st_usart/usart.hpp has each one's
/// comment): the synchronous master, the IrDA SIR link, the auto-baud
/// detector and the smartcard.
template <uint8_t n, UartPins pins, PinSel ck>
using SyncHost = StSyncHost<Stm32g0Usart, n, pins, ck>;
template <uint8_t n, UartPins pins>
using IrdaLink = StIrdaLink<Stm32g0Usart, n, pins>;
template <uint8_t n>
using AutoBaud = StAutoBaud<Stm32g0Usart, n>;
template <uint8_t n, PinSel pad, PinSel ck = PinSel{}>
using Smartcard = StSmartcard<Stm32g0Usart, n, pad, ck>;

} // namespace brio
