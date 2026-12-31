/*
 * spi.hpp (stm32g4)
 *
 * The STM32G4's SPI / I2S (RM0440 ch. 42). The block is version 3 of ST's
 * design and its driver is brio/st/spi_v3.hpp, which the STM32G0 shares:
 * read its opening comment for the types, the smallest use and every rule of
 * calling. This file states what the STM32G4 decides around the block and
 * gives the driver's types the names a program uses:
 *
 *   Spi<n>        the resource, instance n
 *   SpiHost<...>  the host task: Spi<n>, its pads, two DMA engine slots, which
 *                 take the engines of stm32g4/dma.hpp or stay empty, and the
 *                 placement of its hot path, which stays InFlash (its
 *                 platform places no code in SRAM)
 *   SpiClient<..> the client task
 *   SpiPins       the four pads, each with its alternate function number
 *                 (DS12288 table 13 on the G474: AF5 for SPI1, SPI2 and
 *                 SPI4, AF6 for SPI3)
 *
 * With both slots empty a host runs its requests on SpiEngine::polled, takes
 * no interrupt line, and refuses SpiEngine::dma with spi_rejected.
 *
 * The family's facts (docs/stm32g4/spi.md):
 *
 *  - SPI1 and SPI2 on every part, SPI3 on every part but the G411, SPI4 on
 *    the G471, G473, G474, G483 and G484 alone; an I2S in SPI2 and SPI3
 *    (table 390).
 *  - One interrupt vector an instance, shared with nothing.
 *  - The two I2S share one kernel clock selector, I2S23SEL in RCC_CCIPR
 *    (7.4.26): i2s_kernel_clock() on either instance moves both.
 *  - SpiClock::div2 can pass what the data sheet allows: at 170 MHz it is
 *    85 MHz, and DS12288 table 89 gives a master 75 MHz at most (2.7 to
 *    3.6 V, range 1). Nothing refuses it by itself: a program that runs so
 *    fast gives init() a ceiling.
 */

#pragma once

#include <stdint.h>

#include "stm32g4xx.h"

#include "st/spi_v3.hpp"
#include "stm32g4/chip.hpp"
#include "stm32g4/clock.hpp"
#include "stm32g4/device_tables.hpp"
#include "stm32g4/dma_engine.hpp"
#include "stm32g4/pin.hpp"

namespace brio {

/// RCC_CCIPR's I2S23SEL codes (7.4.26). The kernel clock must not be
/// slower than the APB's (42.7.4's warning), which here is HCLK: `sysclk`
/// always is as fast, `hsi16` only under a clock of 16 MHz at most. The
/// clock task leaves the PLL's Q output off (stm32g4/clock.hpp), so `pllq`
/// needs a program that turns it on. Nothing here checks either.
enum class I2sClock : uint8_t { sysclk = 0, pllq = 1, ckin = 2, hsi16 = 3 };

/// The STM32G4's instances of the block (SpiV3Chip).
struct Stm32g4Spi : Stm32g4Chip {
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
            Rcc::apb1r1_clock(bc.mask, on);
        }
    }
    template <uint8_t n>
    [[gnu::always_inline]] static bool bus_clock() {
        constexpr SpiBusClock bc = spi_bus_clock(n);
        if constexpr (bc.apb2) {
            return (RCC->APB2ENR & bc.mask) != 0u;
        } else {
            return (RCC->APB1ENR1 & bc.mask) != 0u;
        }
    }
    template <uint8_t n>
    [[gnu::always_inline]] static void reset() {
        constexpr SpiBusClock bc = spi_bus_clock(n);
        if constexpr (bc.apb2) {
            Rcc::apb2_reset(bc.mask);
        } else {
            Rcc::apb1r1_reset(bc.mask);
        }
    }

    /// One selector for SPI2 and SPI3: the write moves both.
    template <uint8_t n>
    [[gnu::always_inline]] static bool i2s_kernel_clock(I2sClock c) {
        constexpr I2sClockSelect sel = i2s_clock_select(n);
        if constexpr (sel.pos == 0xFF) {
            (void)c;
            return false;
        } else {
            Rcc::kernel_clock(sel.pos, static_cast<uint32_t>(c));
            return true;
        }
    }
    template <uint8_t n>
    [[gnu::always_inline]] static I2sClock i2s_kernel_clock() {
        constexpr I2sClockSelect sel = i2s_clock_select(n);
        if constexpr (sel.pos == 0xFF) {
            return I2sClock::sysclk;
        } else {
            return static_cast<I2sClock>(Rcc::kernel_clock(sel.pos));
        }
    }

    /// The DMAMUX request numbers (table 93).
    template <uint8_t n>
    static constexpr uint8_t dma_rx_request() {
        static_assert(spi_dma_rx_request(n) != 0u, "brio Spi: no DMA request is known for this instance (RM0440 table 93)");
        return spi_dma_rx_request(n);
    }
    template <uint8_t n>
    static constexpr uint8_t dma_tx_request() {
        static_assert(spi_dma_tx_request(n) != 0u, "brio Spi: no DMA request is known for this instance (RM0440 table 93)");
        return spi_dma_tx_request(n);
    }
};

static_assert(SpiV3Chip<Stm32g4Spi>);

// ---- the names a program uses ------------------------------------------------------

using SpiPins = StSpiPins<PinSel>;

template <uint8_t n>
using Spi = SpiV3<Stm32g4Spi, n>;

template <uint8_t n, SpiPins pins, typename TxEngine = NoDmaEngine, typename RxEngine = NoDmaEngine,
          typename Placement = InFlash>
using SpiHost = SpiV3Host<Stm32g4Spi, n, pins, TxEngine, RxEngine, Placement>;

template <uint8_t n, SpiPins pins>
using SpiClient = SpiV3Client<Stm32g4Spi, n, pins>;

} // namespace brio
