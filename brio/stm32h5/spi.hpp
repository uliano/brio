/*
 * spi.hpp (stm32h5)
 *
 * The STM32H5's SPI (RM0481 ch. 58). The block is version 5 of ST's design
 * and its driver is brio/st/spi_v5.hpp: read its opening comment for the
 * types, the smallest use and every rule of calling. This file states what
 * the STM32H5 decides around the block and gives the driver's types the
 * names a program uses:
 *
 *   Spi<n>        the resource, instance n = 1..6 where the part has it
 *   SpiHost<...>  the host task: Spi<n>, its pads, two optional DMA engines
 *                 (stm32h5/dma.hpp) and its kernel clock
 *   SpiClient<..> the client task
 *   SpiPins       the five pads, each with the alternate function the part's
 *                 data sheet gives the signal there (DS14258 tables 15 and
 *                 16, DS14540 tables 14 and 15)
 *   SpiKernel     the kernel clock a task runs on
 *
 * The family's facts (docs/stm32h5/spi.md):
 *
 *  - TWO CLASSES (table 645). SPI1..3 take frames and checksums of 4 to 32
 *    bits over FIFOs of sixteen bytes and carry the I2S; SPI4..6 take 4 to 16
 *    bits over eight bytes.
 *  - THE KERNEL CLOCK (11.8.42, DS14258 table 21): the SPI's rate divides
 *    a kernel clock that must stay at or below 125 MHz at VOS0 and 50 MHz
 *    at VOS3. SPI1..3 take PLL1's Q output, PLL2's or PLL3's P outputs,
 *    AUDIOCLK (a pad, not offered) or per_ck; SPI4..6 take their bus clock
 *    (above the ceiling at 250 MHz), PLL2/PLL3's Q outputs, the HSI, the
 *    CSI or the HSE. The HSI, which the clock task always keeps running, is
 *    every instance's default: per_ck at its reset selection on SPI1..3, the
 *    HSI's own code on SPI4..6. A PLL output is a kernel clock only where
 *    the program's Clock type asks for it (PllOutputs, stm32h5/clock.hpp):
 *    a host or client naming one the type does not run does not compile,
 *    and one above the ceiling does not either. A clock task that runs the
 *    HSI undivided (64 MHz) at VOS3, whose ceiling is 50 MHz, makes the
 *    HSI default a compile error; a PLL output is SPI1..3's other way.
 *  - ES0565 2.18.1 (no workaround on revision X): a client's RDY fails
 *    when SCK exceeds twice its APB clock with 8..15-bit frames, six times
 *    it with 16..23, fourteen times it with 24..32 - a client's program
 *    keeps its APB clock above that (docs/stm32h5/spi.md). ES0565 2.18.2:
 *    disabling right after EOT truncates the outputs, which the driver's
 *    request ends avoid (brio/st/spi_v5.hpp).
 *  - A part whose reference manual was not read (the H503's RM0492, the
 *    H5Ex/H5Fx classes') has no SPI here: Spi<n> does not compile.
 */

#pragma once

#include <stdint.h>

#include <optional>

#include "stm32h5xx.h"

#include "st/spi_v5.hpp"
#include "stm32h5/chip.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/device_tables.hpp"
#include "stm32h5/dma_engine.hpp"
#include "stm32h5/pin.hpp"
#include "stm32h5/pwr.hpp"

namespace brio {

// =============================================================================
// The kernel clock (11.8.42; DS14258 table 21) and the pads' ceiling
// =============================================================================

/// The kernel clock a task selects (11.8.42): `hsi` on every
/// instance; `csi`, `hse` and `pclk` on SPI4..6 alone, SPI1..3 reaching
/// them only through per_ck, a selector shared with other blocks that this
/// driver never writes; PLL1's Q output and PLL2's and PLL3's P outputs on
/// SPI1..3, PLL2's and PLL3's Q outputs on SPI4..6 (11.8.42), each running
/// only where the program's Clock type asks for it (PllOutputs).
enum class SpiKernel : uint8_t { hsi, csi, hse, pclk, pll1_q, pll2_p, pll3_p, pll2_q, pll3_q };

/// SPIxSEL's code for kernel `k` on SPIn, 0xFF for a source the instance
/// has not got (or that is not offered: this file's opening comment).
/// PLL3's codes are reserved where the part has no PLL3 (the H543/H553,
/// 11.8.42), and refused there.
constexpr uint8_t spi_kernel_code(uint8_t n, SpiKernel k) {
    if (n <= 3u) {
        switch (k) {
            case SpiKernel::hsi: return 4;   // per_ck, CKPERSEL at its reset value
            case SpiKernel::pll1_q: return 0;
            case SpiKernel::pll2_p: return 1;
            case SpiKernel::pll3_p: return pll3_present ? uint8_t{2} : uint8_t{0xFF};
            default: return 0xFF;
        }
    }
    switch (k) {
        case SpiKernel::pclk: return 0;
        case SpiKernel::hsi: return 3;
        case SpiKernel::csi: return 4;
        case SpiKernel::hse: return 5;
        case SpiKernel::pll2_q: return 1;
        case SpiKernel::pll3_q: return pll3_present ? uint8_t{2} : uint8_t{0xFF};
        default: return 0xFF;
    }
}

/// The PLL output behind a PLL kernel, or nullopt for the others.
constexpr std::optional<PllOutput> spi_kernel_pll(SpiKernel k) {
    switch (k) {
        case SpiKernel::pll1_q: return PllOutput::pll1_q;
        case SpiKernel::pll2_p: return PllOutput::pll2_p;
        case SpiKernel::pll3_p: return PllOutput::pll3_p;
        case SpiKernel::pll2_q: return PllOutput::pll2_q;
        case SpiKernel::pll3_q: return PllOutput::pll3_q;
        default: return std::nullopt;
    }
}

/// Whether the clock task of type C keeps kernel `k` running: the HSI and
/// the bus clock always, the CSI and the HSE where the task keeps them on,
/// a PLL output where the type asks for it.
template <typename C>
constexpr bool spi_kernel_runs(SpiKernel k) {
    switch (k) {
        case SpiKernel::hsi: return true;
        case SpiKernel::csi: return C::csi_runs;
        case SpiKernel::hse: return C::hse_runs;
        case SpiKernel::pclk: return true;
        default: return pll_output_hz<C>(*spi_kernel_pll(k)) != 0u;
    }
}

/// The kernel clock's rate on SPIn under the clock task of type C. The bus
/// clock (SPIxSEL code 000, 11.8.42) is SPI4's and SPI6's PCLK2 and SPI5's
/// PCLK3; SPI1..3 never take it here. A PLL output is the rate the type
/// states for it (0 where it does not run). Under a DynamicClock the bus
/// clock is no constant (0 here): a check on it is asked of each rate of
/// the pack (clock_every_rate(), stm32h5/clock.hpp).
template <typename C>
constexpr uint32_t spi_kernel_hz(uint8_t n, SpiKernel k) {
    switch (k) {
        case SpiKernel::hsi: return hsi_undivided_hz >> C::hsidiv;
        case SpiKernel::csi: return csi_hz;
        case SpiKernel::hse: return C::hse_clock_hz;
        case SpiKernel::pclk:
            if constexpr (C::is_static) {
                return n == 5u ? C::pclk3_hz : C::pclk2_hz;
            } else {
                return 0u;   // moves with the rate: the host's commit() learns it
            }
        default: return pll_output_hz<C>(*spi_kernel_pll(k));
    }
}

/// DS14258 table 21's ceiling for fspi_ker_ck at each voltage scale.
constexpr uint32_t spi_kernel_ceiling_hz(VoltageScale s) {
    switch (s) {
        case VoltageScale::vos0: return 125'000'000u;
        case VoltageScale::vos1: return 100'000'000u;
        case VoltageScale::vos2: return 75'000'000u;
        default: return 50'000'000u;
    }
}

/// DS14258 table 115's master ceiling for the SCK pad: 3 MHz on PB13 (its
/// note 2), elsewhere 135 MHz with VDD from 2.7 V to 3.6 V and 120 MHz from
/// 1.71 V. The driver does not know VDD, so it takes the lower row: 120 MHz,
/// below the 125 MHz a kernel clock may reach at VOS0 (table 21).
constexpr uint32_t spi_sck_pad_ceiling_hz(const PinSel& sck) {
    return (sck.port == 'B' && sck.pin == 13u) ? 3'000'000u : 120'000'000u;
}

// =============================================================================
// The table
// =============================================================================

/// The STM32H5's instances of the block (SpiV5Chip).
struct Stm32h5Spi : Stm32h5Chip {
    using SpiKernel = brio::SpiKernel;
    using PinPull = brio::PinPull;

    static constexpr uint32_t dma_max_bytes = brio::dma_max_bytes;   // GPDMA_CxBR1.BNDT (16.8.12)

    template <uint8_t n>
    static constexpr bool present() {
        return spi_known && spi_present(n);
    }
    template <uint8_t n>
    [[gnu::always_inline]] static SpiV5Regs::Block<Word>& regs() {
        return block_at<SpiV5Regs::Block<Word>>(spi_base(n));
    }
    template <uint8_t n>
    static constexpr IRQn_Type irq() {
        return spi_irq(n);
    }
    template <uint8_t n>
    static constexpr SpiV5Class instance_class() {
        return {spi_max_bits(n), spi_fifo_bytes(n), spi_has_sampling_delay};
    }
    template <uint8_t n>
    static constexpr bool has_i2s() {
        return n <= 3u;   // table 645
    }

    template <uint8_t n>
    [[gnu::always_inline]] static void bus_clock(bool on) {
        constexpr UsartBusClock g = spi_bus_clock(n);
        if constexpr (g.bus == UsartBus::apb2) {
            Rcc::apb2_clock(g.mask, on);
        } else if constexpr (g.bus == UsartBus::apb3) {
            Rcc::apb3_clock(g.mask, on);
        } else {
            Rcc::apb1l_clock(g.mask, on);
        }
    }
    template <uint8_t n>
    [[gnu::always_inline]] static bool bus_clock() {
        constexpr UsartBusClock g = spi_bus_clock(n);
        if constexpr (g.bus == UsartBus::apb2) {
            return Rcc::apb2_clock(g.mask);
        } else if constexpr (g.bus == UsartBus::apb3) {
            return Rcc::apb3_clock(g.mask);
        } else {
            return Rcc::apb1l_clock(g.mask);
        }
    }
    template <uint8_t n>
    [[gnu::always_inline]] static void reset() {
        constexpr UsartBusClock g = spi_bus_clock(n);
        if constexpr (g.bus == UsartBus::apb2) {
            Rcc::apb2_reset(g.mask);
        } else if constexpr (g.bus == UsartBus::apb3) {
            Rcc::apb3_reset(g.mask);
        } else {
            Rcc::apb1l_reset(g.mask);
        }
    }

    // ---- the kernel clock --------------------------------------------------------

    static constexpr SpiKernel kernel_default = SpiKernel::hsi;

    /// SPIxSEL (11.8.42) by its raw code.
    template <uint8_t n>
    [[gnu::always_inline]] static void kernel_clock(uint8_t code) {
        (void)Rcc::kernel_clock(3, spi_clock_select_pos(n), 3, code);
    }
    template <uint8_t n>
    [[gnu::always_inline]] static uint8_t kernel_clock() {
        return static_cast<uint8_t>(Rcc::kernel_clock(3, spi_clock_select_pos(n), 3));
    }
    template <uint8_t n>
    static constexpr uint8_t kernel_code(SpiKernel k) {
        return spi_kernel_code(n, k);
    }
    /// per_ck's selection, RCC_CCIPR5.CKPERSEL (11.8.44; the header spells
    /// it CKERPSEL): 0 the HSI (the reset value), 1 the CSI, 2 the HSE.
    static uint8_t per_ck() { return static_cast<uint8_t>(Rcc::kernel_clock(5, 30, 2)); }
    /// SPI1..3 reach the HSI through per_ck, a selector other blocks share.
    template <uint8_t n>
    [[gnu::always_inline]] static bool kernel_sound(SpiKernel k) {
        return n > 3u || k != SpiKernel::hsi || per_ck() == 0u;
    }
    static constexpr bool kernel_follows_core(SpiKernel k) { return k == SpiKernel::pclk; }

    template <typename Clock>
    static constexpr bool kernel_runs(SpiKernel k) {
        return spi_kernel_runs<Clock>(k);
    }
    template <typename Clock, uint8_t n>
    static constexpr uint32_t kernel_hz(SpiKernel k) {
        return spi_kernel_hz<Clock>(n, k);
    }
    template <typename Clock, uint8_t n>
    static constexpr bool kernel_within_ceiling(SpiKernel k) {
        return clock_every_rate<Clock>([k]<typename R>() {
            return spi_kernel_hz<R>(n, k) <= spi_kernel_ceiling_hz(R::regime.scale);
        });
    }

    // ---- the pads ------------------------------------------------------------------

    /// Bonded by the build's package, and where the pad map was read,
    /// carrying the signal at that function.
    template <uint8_t n>
    static constexpr bool pad_carries(SpiV5Signal s, const PinSel& p) {
        if (!p.valid()) {
            return false;
        }
        return !spi_pad_map_read ||
               spi_pad_function(n, static_cast<SpiSignal>(s), p.port, p.pin) == static_cast<uint8_t>(p.function);
    }
    static_assert(static_cast<uint8_t>(SpiV5Signal::sck) == static_cast<uint8_t>(SpiSignal::sck) &&
                      static_cast<uint8_t>(SpiV5Signal::miso) == static_cast<uint8_t>(SpiSignal::miso) &&
                      static_cast<uint8_t>(SpiV5Signal::mosi) == static_cast<uint8_t>(SpiSignal::mosi) &&
                      static_cast<uint8_t>(SpiV5Signal::nss) == static_cast<uint8_t>(SpiSignal::nss) &&
                      static_cast<uint8_t>(SpiV5Signal::rdy) == static_cast<uint8_t>(SpiSignal::rdy),
                  "the driver and the pad map number the five signals alike");
    template <uint8_t n>
    static constexpr bool has_ready_pad() {
        return spi_has_bonded_rdy(n);
    }
    static constexpr uint32_t sck_ceiling_hz(const PinSel& sck) { return spi_sck_pad_ceiling_hz(sck); }

    /// The GPDMA's request numbers (table 142).
    template <uint8_t n>
    static constexpr uint8_t dma_rx_request() {
        return gpdma_spi_rx_request(n);
    }
    template <uint8_t n>
    static constexpr uint8_t dma_tx_request() {
        return gpdma_spi_tx_request(n);
    }
};

static_assert(SpiV5Chip<Stm32h5Spi>);

// =============================================================================
// The names a program uses
// =============================================================================

using SpiPins = SpiV5Pins<PinSel, PinSpeed>;
using SpiClock = SpiV5Clock;
using SpiDataSize = SpiV5DataSize;
using SpiCommunication = SpiV5Communication;
using SpiNss = SpiV5Nss;
using SpiUnderrun = SpiV5Underrun;
using SpiFlag = SpiV5Flag;
using SpiInterrupt = SpiV5Interrupt;
using SpiConfig = SpiV5Config;

constexpr std::optional<SpiClock> spi_rate_for(uint32_t ker_hz, uint32_t max_sck_hz) {
    return spi_v5_rate_for(ker_hz, max_sck_hz);
}
constexpr std::optional<SpiDataSize> spi_data_size_of(uint8_t bits) { return spi_v5_data_size_of(bits); }
/// The chapter's rules for SPIn (brio/st/spi_v5.hpp).
constexpr bool spi_config_valid(uint8_t n, const SpiConfig& c) {
    return spi_config_valid(SpiV5Class{spi_max_bits(n), spi_fifo_bytes(n), spi_has_sampling_delay}, c);
}

template <uint8_t n>
using Spi = SpiV5<Stm32h5Spi, n>;

template <uint8_t n, SpiPins pins, typename TxEngine = NoDmaEngine, typename RxEngine = NoDmaEngine,
          SpiKernel kernel = SpiKernel::hsi>
using SpiHost = SpiV5Host<Stm32h5Spi, n, pins, TxEngine, RxEngine, kernel>;

template <uint8_t n, SpiPins pins, SpiKernel kernel = SpiKernel::hsi>
using SpiClient = SpiV5Client<Stm32h5Spi, n, pins, kernel>;

} // namespace brio
