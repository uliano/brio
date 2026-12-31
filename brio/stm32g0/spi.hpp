/*
 * spi.hpp (stm32g0)
 *
 * The STM32G0's SPI / I2S (RM0444 ch. 35). The block is version 3 of ST's
 * design and its driver is brio/st/spi_v3.hpp, which the STM32G4 shares:
 * read its opening comment for the types, the smallest use and every rule of
 * calling. This file states what the STM32G0 decides around the block and
 * gives the driver's types the names a program uses:
 *
 *   Spi<n>        the resource, instance n
 *   SpiHost<...>  the host task: Spi<n>, its pads, two optional DMA engines
 *                 (stm32g0/dma.hpp) and the placement of its hot path
 *   SpiClient<..> the client task
 *   SpiPins       the four pads, each with its alternate function number
 *                 (DS13560 tables 13 to 19 on the G0B1)
 *
 * The family's facts (docs/stm32g0/spi.md):
 *
 *  - SPI1 and SPI2 on every part, SPI3 on the G0B1/G0C1 alone; an I2S in
 *    SPI1 everywhere and in SPI2 on those parts only (table 205).
 *  - SPI2 and SPI3 share a vector where both exist: a program binds
 *    BRIO_STM32G0_SPI2_HANDLER (stm32g0/device_tables.hpp) and calls both
 *    instances' bodies.
 *  - The I2S kernel clock has a selector per instance, in CCIPR on the small
 *    parts and in CCIPR2 on the G0B1/G0C1 (5.4.21, 5.4.22).
 */

#pragma once

#include <stdint.h>

#include "stm32g0xx.h"

#include "st/spi_v3.hpp"
#include "stm32g0/chip.hpp"
#include "stm32g0/clock.hpp"
#include "stm32g0/device_tables.hpp"
#include "stm32g0/dma_engine.hpp"
#include "stm32g0/pin.hpp"

namespace brio {

/// RCC_CCIPR(2)'s I2SnSEL codes, the same four in both registers
/// (5.4.21, 5.4.22).
enum class I2sClock : uint8_t { sysclk = 0, pllpclk = 1, hsi16 = 2, ckin = 3 };

/// The STM32G0's instances of the block (SpiV3Chip).
struct Stm32g0Spi : Stm32g0Chip {
    using I2sClock = brio::I2sClock;

    template <uint8_t n>
    static constexpr bool present() {
        return spi_present(n);
    }
    template <uint8_t n>
    [[gnu::always_inline]] static SpiV3Regs::Block<Word>& regs() {
        return block_at<SpiV3Regs::Block<Word>>(spi_base(n));
    }
    template <uint8_t n>
    static constexpr IRQn_Type irq() {
        return spi_irq(n);
    }
    template <uint8_t n>
    static constexpr bool has_i2s() {
        return spi_has_i2s(n);
    }

    template <uint8_t n>
    [[gnu::always_inline]] static void bus_clock(bool on) {
        constexpr SpiBusClock bc = spi_bus_clock(n);
        if constexpr (bc.apb2) {
            Rcc::apb2_clock(bc.mask, on);
        } else {
            Rcc::apb1_clock(bc.mask, on);
        }
    }
    template <uint8_t n>
    [[gnu::always_inline]] static bool bus_clock() {
        constexpr SpiBusClock bc = spi_bus_clock(n);
        if constexpr (bc.apb2) {
            return Rcc::apb2_clock(bc.mask);
        } else {
            return Rcc::apb1_clock(bc.mask);
        }
    }
    template <uint8_t n>
    [[gnu::always_inline]] static void reset() {
        constexpr SpiBusClock bc = spi_bus_clock(n);
        if constexpr (bc.apb2) {
            Rcc::apb2_reset(bc.mask);
        } else {
            Rcc::apb1_reset(bc.mask);
        }
    }

    template <uint8_t n>
    [[gnu::always_inline]] static bool i2s_kernel_clock(I2sClock c) {
        constexpr I2sClockSelect sel = i2s_clock_select(n);
        if constexpr (sel.pos == 0xFF) {
            (void)c;
            return false;
        } else if constexpr (sel.ccipr2) {
            return Rcc::kernel_clock2(sel.pos, static_cast<uint8_t>(c));
        } else {
            Rcc::kernel_clock(sel.pos, static_cast<uint8_t>(c));
            return true;
        }
    }
    template <uint8_t n>
    [[gnu::always_inline]] static I2sClock i2s_kernel_clock() {
        constexpr I2sClockSelect sel = i2s_clock_select(n);
        if constexpr (sel.pos == 0xFF) {
            return I2sClock::sysclk;
        } else if constexpr (sel.ccipr2) {
            return static_cast<I2sClock>(Rcc::kernel_clock2(sel.pos) & 0x3u);
        } else {
            return static_cast<I2sClock>(Rcc::kernel_clock(sel.pos));
        }
    }

    /// The DMAMUX request numbers (table 56).
    template <uint8_t n>
    static constexpr uint8_t dma_rx_request() {
        return spi_dma_rx_request(n);
    }
    template <uint8_t n>
    static constexpr uint8_t dma_tx_request() {
        return spi_dma_tx_request(n);
    }
};

static_assert(SpiV3Chip<Stm32g0Spi>);

// ---- the names a program uses ------------------------------------------------------

using SpiPins = StSpiPins<PinSel>;

template <uint8_t n>
using Spi = SpiV3<Stm32g0Spi, n>;

template <uint8_t n, SpiPins pins, typename TxEngine = NoDmaEngine, typename RxEngine = NoDmaEngine,
          typename Placement = InFlash>
using SpiHost = SpiV3Host<Stm32g0Spi, n, pins, TxEngine, RxEngine, Placement>;

template <uint8_t n, SpiPins pins>
using SpiClient = SpiV3Client<Stm32g0Spi, n, pins>;

} // namespace brio
