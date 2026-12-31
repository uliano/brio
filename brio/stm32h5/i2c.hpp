/*
 * i2c.hpp (stm32h5)
 *
 * The STM32H5's I2C (RM0481 ch. 53): ST's block, version 3. The driver is
 * brio/st/i2c_v2.hpp - the resource I2c<n>, the transfer task I2cHost, the
 * bus target I2cClient, the timing arithmetic - and this file is what it
 * needs to know of this chip, with the names a program uses.
 *
 * What is this chip's:
 *
 *  - Four instances of one design (table 578: every feature in every
 *    column): I2C3 on every part but the H503, I2C4 on the parts whose
 *    device header declares it. Two interrupt lines each, the events' and
 *    the errors' (table 593), so a host has two bodies to bind.
 *
 *        extern "C" void I2C1_EV_IRQHandler() {
 *            if (I2cHw::isr()) { brio::post<Sensors>(brio::TransferDone{I2cHw::status()}); }
 *        }
 *        extern "C" void I2C1_ER_IRQHandler() {
 *            if (I2cHw::error_isr()) { brio::post<Sensors>(brio::TransferDone{I2cHw::status()}); }
 *        }
 *
 *  - The kernel clock is a selector of four (RCC_CCIPR4, 11.8.43): the
 *    instance's PCLK, a PLL's R output, the HSI and the CSI. The default is
 *    the HSI, 32 MHz through HSIDIV: the bus rate then depends on no PLL, and
 *    the HSI starts by itself in Stop. DS14258 table 21 allows the kernel
 *    clock the APB's rate at every voltage scale.
 *
 *  - Version 3's own bits: the 20 mA drive is the instance's (CR1.FMP,
 *    fast_plus_drive()), and ADDR and STOPF can clear themselves
 *    (I2cClient::auto_clear()).
 *
 *  - The pads are checked against the data sheets' alternate-function tables
 *    (DS14258 tables 15 and 16 for the H562 and H563, DS14540 tables 14 and
 *    15 for the H523); on the other parts, their bonding alone. Every pad
 *    DS14258 gives an I2C has the 20 mA structure; five of DS14540's have not
 *    (PB3, PB4, PB12, PD6, PD7), and a host on one of them never raises it.
 *
 *  - The wake from Stop: the EXTI's direct line of the instance (table 157)
 *    is unmasked out of reset, so WUPEN is all there is to write. The I2C
 *    wakes the chip from SVOS3 alone (RM0481 table 108).
 *
 * docs/st/i2c_v2.md describes the block, docs/stm32h5/i2c.md this chip.
 */

#pragma once

#include <stdint.h>

#include "stm32h5xx.h"

#include "st/i2c_v2.hpp"
#include "stm32h5/chip.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/device_tables.hpp"
#include "stm32h5/dma_engine.hpp"
#include "stm32h5/pin.hpp"

namespace brio {

/// DS14258 table 111's tAF.
inline constexpr StI2cAnalogFilter i2c_analog_filter{50, 160};

} // namespace brio

#include "st/i2c_v2_names.hpp"

namespace brio {

/// RCC_CCIPR4's I2CnSEL (11.8.43), the enumerator's value the field's code.
/// Code 01 is PLL3's R output, and on the H543/H553, which have no PLL3,
/// PLL2's: each runs only where the program's Clock type asks for it
/// (PllOutputs, stm32h5/clock.hpp), and init() refuses it otherwise. The
/// PCLK is APB1's for I2C1 and I2C2 and APB3's for I2C3 and I2C4.
enum class I2cClock : uint8_t {
    pclk = 0,
    pll3_r = 1,   ///< PLL3's R output (where the part has PLL3)
    hsi = 2,      ///< the HSI through HSIDIV: 32 MHz, or the core's rate when the core runs from the HSI
    csi = 3,      ///< the CSI, 4 MHz: the standard speed alone
};

/// Code 01 on the H543/H553 (11.8.43: "pll2_r_ck for STM32H543/553xx"),
/// spelled `i2c_pll2_r<>`. The name exists where code 01 is PLL2's R alone:
/// on a part with a PLL3 it does not compile, where it would mean PLL3's R.
template <bool here = pll2_stands_for_pll3>
    requires here
inline constexpr I2cClock i2c_pll2_r = I2cClock::pll3_r;

/// The PLL output code 01 names on this part: PLL3's R, or PLL2's where
/// PLL3 is missing.
inline constexpr PllOutput i2c_pll_output = pll3_present ? PllOutput::pll3_r : PllOutput::pll2_r;

constexpr bool i2c_clock_valid(I2cClock c) {
    return c == I2cClock::pclk || c == I2cClock::hsi || c == I2cClock::csi ||
           (c == I2cClock::pll3_r && rm0481_class);
}

/// The kernel clock's rate under the clock task of type C: the PCLK, the
/// HSI at the rate the task gives HSIDIV, the CSI's 4 MHz, or the PLL output
/// code 01 names at the rate the type states for it (0 where the type does
/// not run it). Under a DynamicClock the PCLK is no constant (0 here).
template <typename C>
constexpr uint32_t i2c_kernel_hz(uint8_t n, I2cClock k) {
    switch (k) {
        case I2cClock::hsi: return hsi_undivided_hz >> C::hsidiv;
        case I2cClock::csi: return csi_hz;
        case I2cClock::pll3_r: return pll_output_hz<C>(i2c_pll_output);
        default:
            if constexpr (C::is_static) {
                return i2c_bus_clock(n).bus == UsartBus::apb3 ? C::pclk3_hz : C::pclk1_hz;
            } else {
                return 0u;
            }
    }
}

/// The STM32H5's instances of the block (I2cV2Chip).
struct Stm32h5I2c : Stm32h5Chip {
    using Regs = I2cV3Regs;
    using KernelClock = I2cClock;
    using PinPull = brio::PinPull;

    static constexpr StI2cAnalogFilter analog_filter = i2c_analog_filter;

    template <uint8_t n>
    static constexpr bool present() {
        return i2c_known && i2c_present(n);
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
        constexpr UsartBusClock g = i2c_bus_clock(n);
        if constexpr (g.bus == UsartBus::apb3) {
            Rcc::apb3_clock(g.mask, on);
        } else {
            Rcc::apb1l_clock(g.mask, on);
        }
    }
    template <uint8_t n>
    static bool bus_clock() {
        constexpr UsartBusClock g = i2c_bus_clock(n);
        if constexpr (g.bus == UsartBus::apb3) {
            return Rcc::apb3_clock(g.mask);
        } else {
            return Rcc::apb1l_clock(g.mask);
        }
    }
    template <uint8_t n>
    static void reset() {
        constexpr UsartBusClock g = i2c_bus_clock(n);
        if constexpr (g.bus == UsartBus::apb3) {
            Rcc::apb3_reset(g.mask);
        } else {
            Rcc::apb1l_reset(g.mask);
        }
    }
    /// The clock tasks hold every APB prescaler at 1.
    static constexpr uint32_t bus_hz(uint32_t core_hz) { return core_hz; }

    static constexpr I2cClock kernel_default = I2cClock::hsi;
    template <uint8_t n>
    static bool kernel_clock(I2cClock k) {
        return i2c_clock_valid(k) && Rcc::kernel_clock(4, i2c_clock_select_pos(n), 2, static_cast<uint32_t>(k));
    }
    template <uint8_t n>
    static I2cClock kernel_clock() {
        return static_cast<I2cClock>(Rcc::kernel_clock(4, i2c_clock_select_pos(n), 2));
    }
    /// HSIDIV, the CSI and the PLLs' outputs do not move under a DynamicClock
    /// (stm32h5/clock.hpp).
    static constexpr bool kernel_moves(I2cClock k) { return k == I2cClock::pclk; }
    static constexpr uint32_t kernel_hz_at(I2cClock k, uint32_t core_hz) { return kernel_moves(k) ? core_hz : 0u; }
    /// 53.4.16: a wake wants a clock that starts at the START condition. A
    /// PLL stops in Stop (11.4.9).
    static constexpr bool kernel_wakes(I2cClock k) { return k == I2cClock::hsi || k == I2cClock::csi; }
    /// A CSI turned on here comes back after a Stop with the clock task's
    /// restore(); a later Clock::init() turns it off unless its type uses it,
    /// and the I2C is then to be initialized again, as every driver is.
    // clock-lint: the tasks' init() asserts clock_follows before it asks
    template <uint8_t n, typename Clock>
    static uint32_t kernel_begin(Clock clock, I2cClock k) {
        switch (k) {
            case I2cClock::pclk: return clock_hz(clock);
            case I2cClock::hsi: return Rcc::hsi_hz();
            case I2cClock::pll3_r: return pll_output_hz<Clock>(i2c_pll_output);
            case I2cClock::csi: Rcc::csi_enable(true); return Rcc::csi_wait_ready() ? csi_hz : 0u;
            default: return 0u;
        }
    }

    /// Table 578: both rows on every instance.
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

    static constexpr bool pad_carries(uint8_t n, StI2cSignal s, const PinSel& p) {
        if (!p.valid()) {
            return false;
        }
        if (!i2c_pad_map_read) {
            return true;
        }
        const I2cSignal signal = s == StI2cSignal::scl ? I2cSignal::scl : s == StI2cSignal::sda ? I2cSignal::sda : I2cSignal::smba;
        return i2c_pad_function(n, signal, p.port, p.pin) == static_cast<uint8_t>(p.function);
    }
    static constexpr bool pad_fast_plus(uint8_t, const PinSel& p) { return i2c_pad_fm_plus(p.port, p.pin); }

    /// The GPDMA request numbers (table 142).
    static constexpr DmaPeriph dma_periph = DmaPeriph::i2c;
    template <uint8_t n>
    static constexpr uint8_t dma_rx_request() {
        return gpdma_i2c_rx_request(n);
    }
    template <uint8_t n>
    static constexpr uint8_t dma_tx_request() {
        return gpdma_i2c_tx_request(n);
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
    /// A channel reads one beat ahead only once its request is up (16.4.11),
    /// so its source count is what it has not read.
    template <typename Tx>
    static uint16_t engine_unsent() {
        return Tx::source_left();
    }
    /// EN falls when the block's last byte is in memory (16.8.9).
    template <typename Rx>
    static bool engine_done() {
        return Rx::idle();
    }
    template <typename Rx>
    static uint16_t engine_unread() {
        return Rx::source_left();
    }
    /// The channel has a FIFO: what it read from the data register is in
    /// memory when its destination address says so (16.8.15).
    template <typename Rx>
    static bool engine_drained(uint16_t want, uint32_t turns) {
        uint32_t landed = Rx::take();
        for (; turns != 0u && landed < want; --turns) {
            landed += Rx::take();
        }
        return landed >= want;
    }
};

static_assert(I2cV2Chip<Stm32h5I2c>);

// ---- the names a program uses ------------------------------------------------------

using I2cPins = StI2cPins<PinSel, PinSpeed>;
using I2cSetup = StI2cSetup<Stm32h5I2c>;

constexpr bool i2c_pins_valid(uint8_t n, const I2cPins& p) { return st_i2c_pins_valid<Stm32h5I2c>(n, p); }

template <uint8_t n>
using I2c = I2cV2<Stm32h5I2c, n>;

template <uint8_t n, I2cPins pins, typename TxEngine = NoDmaEngine, typename RxEngine = NoDmaEngine>
using I2cHost = I2cV2Host<Stm32h5I2c, n, pins, TxEngine, RxEngine>;

template <uint8_t n, I2cPins pins>
using I2cClient = I2cV2Client<Stm32h5I2c, n, pins>;

} // namespace brio
