/*
 * i2c.hpp (stm32g4)
 *
 * The STM32G4's I2C (RM0440 ch. 39): ST's block, version 2. The driver is
 * brio/st/i2c_v2.hpp - the resource I2c<n>, the transfer task I2cHost, the
 * bus target I2cClient, the timing arithmetic: read its opening comment for
 * every rule of calling, and docs/st/i2c_v2.md for the smallest use. This file
 * is what the driver needs to know of this chip, with the names a program uses.
 *
 * What is this chip's:
 *
 *  - I2C1 and I2C2 on every part, I2C3 on every part but the G411, I2C4 on
 *    the G471, G473, G474, G483 and G484 alone. Every instance has every
 *    feature of the block: the independent clock, the SMBus half and the
 *    wake from Stop (table 352).
 *
 *  - Two interrupt lines an instance, the events' and the errors', shared
 *    with nothing, so a host has two bodies to bind:
 *
 *        extern "C" void I2C1_EV_IRQHandler() {
 *            if (I2cHw::isr()) { brio::post<Sensors>(brio::TransferDone{I2cHw::status()}); }
 *        }
 *        extern "C" void I2C1_ER_IRQHandler() {
 *            if (I2cHw::error_isr()) { brio::post<Sensors>(brio::TransferDone{I2cHw::status()}); }
 *        }
 *
 *  - The kernel clock is a selector of three (RCC_CCIPR, 7.4.26, and
 *    RCC_CCIPR2, 7.4.30, for I2C4): the PCLK, the default, SYSCLK and the
 *    HSI16. The clock tasks hold every prescaler at 1, so the first two run
 *    at the core's rate and move with it; the HSI16 stands still, and is the
 *    only one a wake from Stop accepts (39.4.16).
 *
 *  - The 20 mA drive is SYSCFG_CFGR1's (10.2.2), one bit for an instance's
 *    pads, whichever they are.
 *
 *  - The EXTI's direct line of an instance's wake-up (table 101) is unmasked
 *    out of reset (15.5.1, 15.5.7), so there is nothing to write for it. The
 *    alternate function a program names is not held against a table: DS12288
 *    table 13 has them.
 *
 * docs/st/i2c_v2.md describes the block, docs/stm32g4/i2c.md this chip.
 */

#pragma once

#include <stdint.h>

#include "stm32g4xx.h"

#include "st/i2c_v2.hpp"
#include "stm32g4/chip.hpp"
#include "stm32g4/clock.hpp"
#include "stm32g4/device_tables.hpp"
#include "stm32g4/dma_engine.hpp"
#include "stm32g4/pin.hpp"

namespace brio {

/// The data sheets' tAF (DS12288 table 88 on the G474).
inline constexpr StI2cAnalogFilter i2c_analog_filter{50, 90};

} // namespace brio

#include "st/i2c_v2_names.hpp"

namespace brio {

/// RCC_CCIPR's I2CnSEL (7.4.26), the enumerator's value the field's code;
/// code 3 is reserved.
enum class I2cClock : uint8_t {
    pclk = 0,
    sysclk = 1,
    hsi16 = 2,   ///< the one choice a wake from Stop accepts (39.4.16)
};

constexpr bool i2c_clock_valid(I2cClock c) {
    return c == I2cClock::pclk || c == I2cClock::sysclk || c == I2cClock::hsi16;
}

/// The STM32G4's instances of the block (I2cV2Chip).
struct Stm32g4I2c : Stm32g4Chip {
    using Regs = I2cV2Regs;
    using KernelClock = I2cClock;
    using PinPull = brio::PinPull;

    static constexpr StI2cAnalogFilter analog_filter = i2c_analog_filter;

    template <uint8_t n>
    static constexpr bool present() {
        return i2c_present(n);
    }
    template <uint8_t n>
    [[gnu::always_inline]] static Regs::Block<Word>& regs() {
        return block_at<Regs::Block<Word>>(i2c_base(n));
    }
    template <uint8_t n>
    static constexpr IRQn_Type event_irq() {
        return i2c_event_irq(n);
    }
    template <uint8_t n>
    static constexpr IRQn_Type error_irq() {
        return i2c_error_irq(n);
    }

    template <uint8_t n>
    static void bus_clock(bool on) {
        constexpr I2cBusClock g = i2c_bus_clock(n);
        if constexpr (g.second) {
            Rcc::apb1r2_clock(g.mask, on);
        } else {
            Rcc::apb1r1_clock(g.mask, on);
        }
    }
    template <uint8_t n>
    static bool bus_clock() {
        constexpr I2cBusClock g = i2c_bus_clock(n);
        if constexpr (g.second) {
            return Rcc::apb1r2_clock(g.mask);
        } else {
            return Rcc::apb1r1_clock(g.mask);
        }
    }
    template <uint8_t n>
    static void reset() {
        constexpr I2cBusClock g = i2c_bus_clock(n);
        if constexpr (g.second) {
            Rcc::apb1r2_reset(g.mask);
        } else {
            Rcc::apb1r1_reset(g.mask);
        }
    }
    /// The clock tasks hold every APB prescaler at 1.
    static constexpr uint32_t bus_hz(uint32_t core_hz) { return core_hz; }

    static constexpr I2cClock kernel_default = I2cClock::pclk;
    template <uint8_t n>
    static bool kernel_clock(I2cClock k) {
        constexpr I2cClockSelect sel = i2c_clock_select(n);
        if (!i2c_clock_valid(k)) {
            return false;
        }
        if constexpr (sel.second) {
            Rcc::kernel_clock2(sel.pos, static_cast<uint32_t>(k));
        } else {
            Rcc::kernel_clock(sel.pos, static_cast<uint32_t>(k));
        }
        return true;
    }
    template <uint8_t n>
    static I2cClock kernel_clock() {
        constexpr I2cClockSelect sel = i2c_clock_select(n);
        if constexpr (sel.second) {
            return static_cast<I2cClock>(Rcc::kernel_clock2(sel.pos));
        } else {
            return static_cast<I2cClock>(Rcc::kernel_clock(sel.pos));
        }
    }
    static constexpr bool kernel_moves(I2cClock k) { return k != I2cClock::hsi16; }
    static constexpr uint32_t kernel_hz_at(I2cClock k, uint32_t core_hz) { return kernel_moves(k) ? core_hz : 0u; }
    static constexpr bool kernel_wakes(I2cClock k) { return k == I2cClock::hsi16; }
    // clock-lint: the tasks' init() asserts clock_follows before it asks
    template <uint8_t n, typename Clock>
    static uint32_t kernel_begin(Clock clock, I2cClock k) {
        if (k == I2cClock::hsi16) {
            return Rcc::hsi_ready() ? hsi_hz : 0u;
        }
        return i2c_clock_valid(k) ? clock_hz(clock) : 0u;
    }

    /// Table 352: both rows on every instance.
    template <uint8_t>
    static constexpr bool smbus() {
        return true;
    }
    template <uint8_t>
    static constexpr bool wakes() {
        return true;
    }
    template <uint8_t n>
    static constexpr uint8_t exti_line() {
        return i2c_exti_line(n);
    }
    template <uint8_t>
    static void wake_line(bool) {}

    static constexpr bool pad_carries(uint8_t, StI2cSignal, const PinSel& p) { return p.valid(); }
    /// The instance's bit serves any pad.
    static constexpr bool pad_fast_plus(uint8_t n, const PinSel&) { return i2c_instance_fmp_bit(n) != 0u; }
    template <uint8_t n, PinSel, PinSel>
    static void fast_plus(bool on) {
        constexpr uint32_t bit = i2c_instance_fmp_bit(n);
        Rcc::apb2_clock(RCC_APB2ENR_SYSCFGEN, true);
        SYSCFG->CFGR1 = on ? (SYSCFG->CFGR1 | bit) : (SYSCFG->CFGR1 & ~bit);
    }
    /// SYSCFG's gate closed reads as no drive raised: nothing here raised it.
    template <uint8_t n, PinSel, PinSel>
    static bool fast_plus() {
        return (SYSCFG->CFGR1 & i2c_instance_fmp_bit(n)) != 0u;
    }

    /// The DMAMUX request numbers (table 93).
    static constexpr DmaPeriph dma_periph = DmaPeriph::i2c;
    template <uint8_t n>
    static constexpr uint8_t dma_rx_request() {
        return i2c_dma_rx_request(n);
    }
    template <uint8_t n>
    static constexpr uint8_t dma_tx_request() {
        return i2c_dma_tx_request(n);
    }
    template <typename Engine, bool>
    static constexpr bool engine_carries() {
        return sizeof(typename Engine::element) == 1u;
    }
    template <typename Tx>
    [[gnu::always_inline]] static void engine_start(std::span<const uint8_t> run) {
        Tx::mark_busy();
        (void)Tx::launch(run);
    }
    /// CNDTR counts down after each read and write (12.6.4): the count is what
    /// the channel has still to move, on either side, and a zero means the
    /// last byte is in place.
    template <typename Tx>
    static uint16_t engine_unsent() {
        return Tx::progress().remaining;
    }
    template <typename Rx>
    static bool engine_done() {
        return Rx::remaining() == 0u;
    }
    template <typename Rx>
    static uint16_t engine_unread() {
        return static_cast<uint16_t>(Rx::remaining());
    }
    /// This controller holds no byte back: a counted one is in memory.
    template <typename Rx>
    static bool engine_drained(uint16_t, uint32_t) {
        return true;
    }
};

static_assert(I2cV2Chip<Stm32g4I2c>);

// ---- the names a program uses ------------------------------------------------------

using I2cPins = StI2cPins<PinSel, PinSpeed>;
using I2cSetup = StI2cSetup<Stm32g4I2c>;

constexpr bool i2c_pins_valid(const I2cPins& p) { return st_i2c_pins_valid<Stm32g4I2c>(1, p); }

template <uint8_t n>
using I2c = I2cV2<Stm32g4I2c, n>;

template <uint8_t n, I2cPins pins, typename TxEngine = NoDmaEngine, typename RxEngine = NoDmaEngine>
using I2cHost = I2cV2Host<Stm32g4I2c, n, pins, TxEngine, RxEngine>;

template <uint8_t n, I2cPins pins>
using I2cClient = I2cV2Client<Stm32g4I2c, n, pins>;

} // namespace brio
