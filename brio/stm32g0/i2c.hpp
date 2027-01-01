/*
 * i2c.hpp (stm32g0)
 *
 * The STM32G0's I2C (RM0444 ch. 32): ST's block, version 2. The driver is
 * brio/st/i2c_v2.hpp - the resource I2c<n>, the transfer task I2cHost, the
 * bus target I2cClient, the timing arithmetic: read its opening comment for
 * every rule of calling, and docs/st/i2c_v2.md for the smallest use. This file
 * is what the driver needs to know of this chip, with the names a program uses.
 *
 * What is this chip's:
 *
 *  - I2C1 and I2C2 on every part, I2C3 on the G0B1/G0C1 alone. Three rows of
 *    table 165 - the independent clock, the SMBus half and the wake from
 *    Stop - are I2C1's everywhere, I2C2's on the G0B1/G0C1 alone and never
 *    I2C3's. An instance without them has its PCLK for a kernel clock, and
 *    its timeouts(), pec_byte() and wake_from_stop() answer false.
 *
 *  - One interrupt line an instance, events and errors together, so a host's
 *    isr() is its one body; and one line for I2C2 and I2C3 where both exist.
 *    A program binds BRIO_STM32G0_I2C2_HANDLER (stm32g0/device_tables.hpp)
 *    and calls both instances' bodies.
 *
 *        extern "C" void I2C1_IRQHandler() {
 *            if (I2cHw::isr()) { brio::post<Sensors>(brio::TransferDone{I2cHw::status()}); }
 *        }
 *
 *  - The kernel clock is a selector of three (RCC_CCIPR, 5.4.21): the PCLK,
 *    the default, SYSCLK and the HSI16. The clock tasks hold every prescaler
 *    at 1, so the first two run at the core's rate and move with it; the
 *    HSI16 stands still, and is the only one a wake from Stop accepts
 *    (32.4.16).
 *
 *  - The 20 mA drive is SYSCFG_CFGR1's (8.1.1): one bit for an instance's
 *    pads, whichever they are, and one for each of PB6, PB7, PB8, PB9, PA9
 *    and PA10. The PB9 bit is also the infrared output's high sink
 *    (stm32g0/irtim.hpp): one bit, two uses.
 *
 *  - The wake goes through the EXTI's direct line of the instance (table 65),
 *    which I2cHost and I2cClient unmask with it. Every pad with the right
 *    port bonded is accepted: the alternate function a program names is not
 *    held against a table.
 *
 * docs/st/i2c_v2.md describes the block, docs/stm32g0/i2c.md this chip.
 */

#pragma once

#include <stdint.h>

#include "stm32g0xx.h"

#include "st/i2c_v2.hpp"
#include "stm32g0/chip.hpp"
#include "stm32g0/clock.hpp"
#include "stm32g0/device_tables.hpp"
#include "stm32g0/dma_engine.hpp"
#include "stm32g0/exti.hpp"
#include "stm32g0/pin.hpp"

namespace brio {

/// The data sheets' tAF (DS13560 table 75 on the G0B1).
inline constexpr StI2cAnalogFilter i2c_analog_filter{50, 260};

} // namespace brio

#include "st/i2c_v2_names.hpp"

namespace brio {

/// RCC_CCIPR's I2CnSEL (5.4.21), the enumerator's value the field's code;
/// code 3 is reserved.
enum class I2cClock : uint8_t {
    pclk = 0,
    sysclk = 1,
    hsi16 = 2,   ///< the one choice a wake from Stop accepts (32.4.16)
};

constexpr bool i2c_clock_valid(I2cClock c) {
    return c == I2cClock::pclk || c == I2cClock::sysclk || c == I2cClock::hsi16;
}

/// SYSCFG_CFGR1's drive bit of instance n, written and read (8.1.1): 20 mA
/// on every pad configured for it, their OSPEEDR class then ignored. Opens
/// SYSCFG's clock gate, which stays open. False when the part has no bit.
inline bool i2c_instance_fast_plus(uint8_t n, bool on) {
    const uint32_t bit = i2c_instance_fmp_bit(n);
    if (bit == 0u) {
        return false;
    }
    Rcc::apb2_clock(RCC_APBENR2_SYSCFGEN, true);
    SYSCFG->CFGR1 = on ? (SYSCFG->CFGR1 | bit) : (SYSCFG->CFGR1 & ~bit);
    return true;
}
/// The same drive on one pad that has a bit of its own. False, nothing
/// written, for any other.
inline bool i2c_pad_fast_plus(char port, uint8_t pin, bool on) {
    const uint32_t bit = i2c_pad_fmp_bit(port, pin);
    if (bit == 0u) {
        return false;
    }
    Rcc::apb2_clock(RCC_APBENR2_SYSCFGEN, true);
    SYSCFG->CFGR1 = on ? (SYSCFG->CFGR1 | bit) : (SYSCFG->CFGR1 & ~bit);
    return true;
}

/// The STM32G0's instances of the block (I2cV2Chip).
struct Stm32g0I2c : Stm32g0Chip {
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
        return i2c_irq(n);
    }
    template <uint8_t n>
    static constexpr IRQn_Type error_irq() {
        return i2c_irq(n);
    }

    template <uint8_t n>
    static void bus_clock(bool on) {
        Rcc::apb1_clock(i2c_bus_clock(n), on);
    }
    template <uint8_t n>
    static bool bus_clock() {
        return Rcc::apb1_clock(i2c_bus_clock(n));
    }
    template <uint8_t n>
    static void reset() {
        Rcc::apb1_reset(i2c_bus_clock(n));
    }
    /// The clock tasks hold PPRE at 1.
    static constexpr uint32_t bus_hz(uint32_t core_hz) { return core_hz; }

    static constexpr I2cClock kernel_default = I2cClock::pclk;
    /// An instance with no selector runs from its PCLK and offers that alone.
    template <uint8_t n>
    static bool kernel_clock(I2cClock k) {
        constexpr uint8_t pos = i2c_clock_select_pos(n);
        if constexpr (pos == 0xFF) {
            return k == I2cClock::pclk;
        } else {
            if (!i2c_clock_valid(k)) {
                return false;
            }
            Rcc::kernel_clock(pos, static_cast<uint8_t>(k));
            return true;
        }
    }
    template <uint8_t n>
    static I2cClock kernel_clock() {
        constexpr uint8_t pos = i2c_clock_select_pos(n);
        if constexpr (pos == 0xFF) {
            return I2cClock::pclk;
        } else {
            return static_cast<I2cClock>(Rcc::kernel_clock(pos));
        }
    }
    static constexpr bool kernel_moves(I2cClock k) { return k != I2cClock::hsi16; }
    static constexpr uint32_t kernel_hz_at(I2cClock k, uint32_t core_hz) { return kernel_moves(k) ? core_hz : 0u; }
    static constexpr bool kernel_wakes(I2cClock k) { return k == I2cClock::hsi16; }
    // clock-lint: the tasks' init() asserts clock_follows before it asks
    template <uint8_t n, typename Clock>
    static uint32_t kernel_begin(Clock clock, I2cClock k) {
        if (k == I2cClock::hsi16) {
            return Rcc::hsi_ready() ? hsi16_hz : 0u;
        }
        return i2c_clock_valid(k) ? clock_hz(clock) : 0u;
    }

    /// Table 165's two rows.
    template <uint8_t n>
    static constexpr bool smbus() {
        return i2c_has_smbus(n);
    }
    template <uint8_t n>
    static constexpr bool wakes() {
        return i2c_wakes_from_stop(n);
    }
    template <uint8_t n>
    static constexpr uint8_t exti_line() {
        return i2c_exti_line(n);
    }
    template <uint8_t n>
    static void wake_line(bool on) {
        if constexpr (i2c_exti_line(n) != 0xFF) {
            (void)Exti::interrupt(i2c_exti_line(n), on);
        }
    }

    static constexpr bool pad_carries(uint8_t, StI2cSignal, const PinSel& p) { return p.valid(); }
    /// The instance's bit serves any pad.
    static constexpr bool pad_fast_plus(uint8_t n, const PinSel&) { return i2c_instance_fmp_bit(n) != 0u; }
    template <uint8_t n, PinSel scl, PinSel sda>
    static void fast_plus(bool on) {
        (void)i2c_instance_fast_plus(n, on);
        (void)i2c_pad_fast_plus(scl.port, scl.pin, on);
        (void)i2c_pad_fast_plus(sda.port, sda.pin, on);
    }
    /// SYSCFG's gate closed reads as no drive raised: nothing here raised it.
    template <uint8_t n, PinSel, PinSel>
    static bool fast_plus() {
        return (SYSCFG->CFGR1 & i2c_instance_fmp_bit(n)) != 0u;
    }

    /// The DMAMUX request numbers (table 56).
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
    /// CNDTR counts down after each read and write (10.6.4): the count is what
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

static_assert(I2cV2Chip<Stm32g0I2c>);

// ---- the names a program uses ------------------------------------------------------

using I2cPins = StI2cPins<PinSel, PinSpeed>;
using I2cSetup = StI2cSetup<Stm32g0I2c>;

constexpr bool i2c_pins_valid(const I2cPins& p) { return st_i2c_pins_valid<Stm32g0I2c>(1, p); }

template <uint8_t n>
using I2c = I2cV2<Stm32g0I2c, n>;

template <uint8_t n, I2cPins pins, typename TxEngine = NoDmaEngine, typename RxEngine = NoDmaEngine>
using I2cHost = I2cV2Host<Stm32g0I2c, n, pins, TxEngine, RxEngine>;

template <uint8_t n, I2cPins pins>
using I2cClient = I2cV2Client<Stm32g0I2c, n, pins>;

} // namespace brio
