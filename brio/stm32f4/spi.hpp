/*
 * spi.hpp (stm32f4)
 *
 * The STM32F4's SPI and I2S (RM0090 ch. 28, RM0390 ch. 26, RM0383 ch. 20,
 * RM0386 ch. 31). The block is version 2 of ST's design and its driver is
 * brio/st/spi_v2.hpp: read its opening comment for the types, the smallest
 * use and every rule of calling. This file states what the STM32F4 decides
 * around the block and gives the driver's types the names a program uses:
 *
 *   Spi<n>        the resource, instance n = 1..6 where the part has it
 *   I2s<n>        the same instance in its audio face, I2sExt<n> its
 *                 full-duplex extension block, where the part has them
 *   SpiHost<...>  the host task: Spi<n>, its pads, two optional DMA engines
 *                 (stm32f4/dma.hpp)
 *   SpiClient<..> the client task
 *   SpiPins       the four pads, each with the alternate function number the
 *                 part's data sheet gives the signal there: AF5 for SPI1,
 *                 SPI2, SPI4, SPI5 and SPI6 and AF6 for SPI3, with a handful
 *                 of exceptions only the data sheet's table settles
 *
 * The family's facts (docs/stm32f4/spi.md):
 *
 *  - SPI1, SPI4, SPI5 and SPI6 sit on APB2, SPI2 and SPI3 on APB1, and each
 *    has a vector of its own. The two buses differ from HCLK, and from each
 *    other, at every rate above their ceilings.
 *  - The I2S is on the instances the part's reference manual names, which no
 *    device header says: a part class whose manual was not read has no I2s
 *    here, and no DMA engine for its SPI either.
 *  - THE SCK PAD'S SLEW CLASS IS A CORRECTNESS PARAMETER ("Corrupted last bit
 *    of data and/or CRC received in Master mode with delayed SCK feedback",
 *    ES0206 2.12.4, ES0287 2.11.4, ES0298 2.14.5): a host's SCK goes out at
 *    `medium` up to 75 MHz of APB clock and at `high` above, unless its
 *    Config names a class.
 *  - No stream reaches the CCM (RM0090 2.3.1): a buffer there is refused on
 *    the engines.
 */

#pragma once

#include <stdint.h>

#include <optional>

#include "stm32f4xx.h"

#include "st/spi_v2.hpp"
#include "stm32f4/chip.hpp"
#include "stm32f4/clock.hpp"
#include "stm32f4/device_tables.hpp"
#include "stm32f4/dma_engine.hpp"
#include "stm32f4/pin.hpp"

namespace brio {

// =============================================================================
// The SCK pad's class and the bus clock it bears
// =============================================================================

/**
 * ES0206 2.12.4 / ES0287 2.11.4 / ES0298's twin, table 5: the highest APB
 * frequency at which a MASTER's last received bit is still captured, per
 * the SCK pad's OSPEEDR class at a 30 pF load. Above it the last bit of
 * each received frame may keep the previous pattern's value, and a CRC
 * over such data may report a false error. `for_i2s` gives the I2S
 * column, which is half as forgiving.
 */
constexpr uint32_t spi_errata_apb_ceiling_hz(PinSpeed sck_speed, bool for_i2s = false) {
    switch (sck_speed) {
        case PinSpeed::very_high:
        case PinSpeed::high:   return for_i2s ? 42'000'000u : 84'000'000u;
        case PinSpeed::medium: return for_i2s ? 35'000'000u : 75'000'000u;
        case PinSpeed::low:    return for_i2s ? 16'000'000u : 25'000'000u;
    }
    return 0u;
}

/// The slew class a host's SCK pad takes when the program names none:
/// `medium`, the class a bus of wires carries, at every APB rate at which
/// the table above allows it; `high` above that rate (75 MHz), the table's
/// next row. Above 84 MHz no row covers the rate and `high` stays: the
/// table gives `very_high` the same figure.
constexpr PinSpeed spi_default_sck_speed(uint32_t apb_hz) {
    return apb_hz <= spi_errata_apb_ceiling_hz(PinSpeed::medium) ? PinSpeed::medium : PinSpeed::high;
}

/// The same for a clock: at the instance's APB rate, and for a dynamic
/// clock at the fastest APB rate among the rates of its pack - which need
/// not be the fastest core's, the APB prescaler following the rate. A
/// constant of the Clock type: init() loads it, nothing is computed there.
template <typename Clock>
consteval PinSpeed spi_default_sck_speed_for(bool on_apb2) {
    if constexpr (Clock::is_static) {
        return spi_default_sck_speed(apb_hz(Clock{}, on_apb2));
    } else {
        uint32_t fastest = 0;
        for (uint8_t i = 0; i < Clock::rate_count; ++i) {
            const uint32_t hz = on_apb2 ? Clock::rate_pclk2_hz(i) : Clock::rate_pclk1_hz(i);
            fastest = hz > fastest ? hz : fastest;
        }
        return spi_default_sck_speed(fastest);
    }
}

/// Whether an engine sits on a cell of the request mapping that really
/// carries instance `n`'s transmit (or receive) request (RM0090 tables 43
/// and 44, RM0390's, RM0383's and RM0386's twins). True for an absent
/// engine, and FALSE on a part class whose request table was not read - a
/// refusal, never a guess.
template <uint8_t n, typename E, bool transmit>
constexpr bool spi_engine_placed() {
    if constexpr (!E::present) {
        return true;
    } else {
        return spi_dma_placement_valid(n, transmit, E::controller, E::stream, E::channel);
    }
}

// =============================================================================
// The table
// =============================================================================

/// The STM32F4's instances of the block (SpiV2Chip).
struct Stm32f4Spi : Stm32f4Chip {
    using PinPull = brio::PinPull;

    template <uint8_t n>
    static constexpr bool present() {
        return spi_present(n);
    }
    template <uint8_t n>
    [[gnu::always_inline]] static SpiV2Regs::Block<Word>& regs() {
        return block_at<SpiV2Regs::Block<Word>>(spi_base(n));
    }
    template <uint8_t n>
    static constexpr IRQn_Type irq() {
        return spi_irq(n);
    }
    template <uint8_t n>
    static constexpr bool on_apb2() {
        return spi_on_apb2(n);
    }

    template <uint8_t n>
    [[gnu::always_inline]] static void bus_clock(bool on) {
        if constexpr (spi_on_apb2(n)) {
            Rcc::apb2_clock(spi_clock_mask(n), on);
        } else {
            Rcc::apb1_clock(spi_clock_mask(n), on);
        }
    }
    template <uint8_t n>
    [[gnu::always_inline]] static bool bus_clock() {
        if constexpr (spi_on_apb2(n)) {
            return Rcc::apb2_clock(spi_clock_mask(n));
        } else {
            return Rcc::apb1_clock(spi_clock_mask(n));
        }
    }
    template <uint8_t n>
    [[gnu::always_inline]] static void reset() {
        if constexpr (spi_on_apb2(n)) {
            Rcc::apb2_reset(spi_clock_mask(n));
        } else {
            Rcc::apb1_reset(spi_clock_mask(n));
        }
    }

    // ---- the bus clock -----------------------------------------------------------

    /// HCLK over PPRE1 or PPRE2, a power of two up to 16 (6.3.3).
    template <uint8_t n>
    static constexpr uint32_t pclk_hz_at(uint32_t hclk) {
        return apb_hz_at(hclk, spi_on_apb2(n));
    }
    template <uint8_t n, typename Clock>
    static constexpr uint32_t pclk_hz(Clock clock) {
        return apb_hz(clock, spi_on_apb2(n));
    }

    // ---- the pads ----------------------------------------------------------------

    static constexpr uint32_t sck_pclk_ceiling_hz(PinSpeed speed) { return spi_errata_apb_ceiling_hz(speed); }
    static constexpr uint32_t i2s_pclk_ceiling_hz(PinSpeed speed) { return spi_errata_apb_ceiling_hz(speed, true); }
    template <uint8_t n, typename Clock>
    static consteval PinSpeed default_sck_speed() {
        return spi_default_sck_speed_for<Clock>(spi_on_apb2(n));
    }

    /// CR2.FRF is in every STM32F4's block (28.5.2).
    static constexpr bool has_ti_format = true;

    // ---- the DMA -----------------------------------------------------------------

    /// The request is the stream's channel, part of an engine's type
    /// (10.3.3): no number to arm it with.
    template <uint8_t n>
    static constexpr uint8_t dma_rx_request() {
        return 0;
    }
    template <uint8_t n>
    static constexpr uint8_t dma_tx_request() {
        return 0;
    }
    template <uint8_t n, typename Engine, bool transmit>
    static constexpr bool engine_placed() {
        return spi_engine_placed<n, Engine, transmit>();
    }
    /// Two streams: a stream moves data one way and has one FIFO.
    template <typename Tx, typename Rx>
    static constexpr bool engines_distinct() {
        if constexpr (Tx::present && Rx::present) {
            return Tx::controller != Rx::controller || Tx::stream != Rx::stream;
        } else {
            return true;
        }
    }
    /// A buffer anywhere in 0x1000 0000 to 0x1FFF FFFF is refused, one
    /// compare of an address's top four bits: the region opens with the CCM,
    /// 64 KB at 0x1000 0000 on the parts that have one, which sits on the
    /// CPU's D-bus alone so no stream reaches it (RM0090 2.3.1) - on a part
    /// without one nothing answers there and a block would die on its first
    /// beat in a bus error. The same compare also refuses the region's top,
    /// the system memory, the OTP area and the option bytes, where that reason
    /// does not hold (whether a stream reads them is not measured).
    [[gnu::always_inline]] static bool dma_reaches(const void* at) {
        return (static_cast<uint32_t>(reinterpret_cast<uintptr_t>(at)) >> 28) != 1u;
    }

    // ---- the audio face ----------------------------------------------------------

    static constexpr bool i2s_known = spi_i2s_facts().known;
    template <uint8_t n>
    static constexpr bool has_i2s() {
        return spi_i2s_capable(n);
    }
    template <uint8_t n>
    static constexpr bool has_i2s_extension() {
        return i2s_ext_present(n);
    }
    template <uint8_t n>
    [[gnu::always_inline]] static SpiV2Regs::Block<Word>& i2s_extension_regs() {
        return block_at<SpiV2Regs::Block<Word>>(i2s_ext_base(n));
    }
    /// The I2S kernel clock from a PLL is at least 100 MHz / 7 (the VCO's
    /// floor over R's ceiling, 6.3.2 and 6.3.23; RM0383's and RM0390's the
    /// same), the HSI 16 MHz, so at the family's top HCLK of 180 MHz a kernel
    /// cycle is at most 13 core cycles. An I2S_CKIN input, and the F446's HSE
    /// (from 1 MHz in bypass, DS10693 table 37), have no floor to state.
    static constexpr uint32_t i2s_kernel_core_cycles = 13;
};

static_assert(SpiV2Chip<Stm32f4Spi>);

// =============================================================================
// The names a program uses
// =============================================================================

using SpiFlag = SpiV2Flag;
using SpiClock = SpiV2Clock;
using SpiDataSize = SpiV2DataSize;
using SpiNss = SpiV2Nss;
using SpiDirection = SpiV2Direction;
using SpiConfig = SpiV2Config;
using SpiPins = SpiV2Pins<PinSel>;

constexpr bool spi_mode_cpol(SpiMode m) { return spi_cpol(m); }
constexpr bool spi_mode_cpha(SpiMode m) { return spi_cpha(m); }
constexpr uint32_t spi_sck_hz(uint32_t pclk, SpiClock c) { return spi_v2_sck_hz(pclk, c); }
constexpr std::optional<SpiClock> spi_rate_for(uint32_t pclk, uint32_t max_hz) {
    return spi_v2_rate_for(pclk, max_hz);
}
constexpr bool spi_frame_is_halfword(SpiDataSize s) { return spi_v2_frame_is_halfword(s); }
constexpr uint8_t spi_data_bits(SpiDataSize s) { return spi_v2_data_bits(s); }
constexpr uint16_t spi_frame_mask(SpiDataSize s) { return spi_v2_frame_mask(s); }
constexpr bool spi_config_valid(const SpiConfig& c) { return spi_v2_config_valid(c); }
constexpr uint32_t spi_cr1_of(const SpiConfig& c) { return spi_v2_cr1_of(c); }
constexpr uint32_t spi_cr2_of(const SpiConfig& c) { return spi_v2_cr2_of(c); }
constexpr bool spi_master_receive_only(const SpiConfig& c) { return spi_v2_master_receive_only(c); }
constexpr bool spi_pins_valid(const SpiPins& p) { return spi_v2_pins_valid(p); }

using I2sMode = I2sV2Mode;
using I2sStandard = I2sV2Standard;
using I2sDataLength = I2sV2DataLength;
using I2sChannelLength = I2sV2ChannelLength;
using I2sConfig = I2sV2Config;
using I2sPrescaler = I2sV2Prescaler;
using I2sPins = I2sV2Pins<PinSel>;

constexpr bool i2s_mode_is_host(I2sMode m) { return i2s_v2_mode_is_host(m); }
constexpr bool i2s_mode_is_transmit(I2sMode m) { return i2s_v2_mode_is_transmit(m); }
constexpr bool i2s_channel_is_32(const I2sConfig& c) { return i2s_v2_channel_is_32(c); }
constexpr uint32_t i2s_frame_factor(bool channel_32, bool master_clock_out) {
    return i2s_v2_frame_factor(channel_32, master_clock_out);
}
constexpr uint32_t i2s_fs_hz(uint32_t i2s_clk_hz, uint8_t div, bool odd, bool channel_32, bool master_clock_out) {
    return i2s_v2_fs_hz(i2s_clk_hz, div, odd, channel_32, master_clock_out);
}
constexpr std::optional<I2sPrescaler> i2s_prescaler_for(uint32_t i2s_clk_hz, uint32_t fs_hz, bool channel_32,
                                                        bool master_clock_out) {
    return i2s_v2_prescaler_for(i2s_clk_hz, fs_hz, channel_32, master_clock_out);
}
constexpr bool i2s_config_valid(const I2sConfig& c) { return i2s_v2_config_valid(c); }
constexpr uint32_t i2s_i2scfgr_of(const I2sConfig& c) { return i2s_v2_i2scfgr_of(c); }
constexpr uint32_t i2s_i2spr_of(const I2sConfig& c) { return i2s_v2_i2spr_of(c); }
constexpr bool i2s_pins_valid(const I2sPins& p) { return i2s_v2_pins_valid(p); }

template <uint8_t n>
using Spi = SpiV2<Stm32f4Spi, n>;

template <uint8_t n>
using I2s = I2sV2<Stm32f4Spi, n>;

/// The full-duplex extension block of instance `n` (28.4.2).
template <uint8_t n>
using I2sExt = I2sV2<Stm32f4Spi, n, true>;

template <uint8_t n, SpiPins pins, typename TxEngine = NoDmaEngine, typename RxEngine = NoDmaEngine>
using SpiHost = SpiV2Host<Stm32f4Spi, n, pins, TxEngine, RxEngine>;

template <uint8_t n, SpiPins pins>
using SpiClient = SpiV2Client<Stm32f4Spi, n, pins>;

// ES0206 2.12.4's table, and the default read off it: medium up to its own
// ceiling, high above, at every APB rate this family reaches (100 MHz at most,
// the STM32F411's APB2).
static_assert(spi_errata_apb_ceiling_hz(PinSpeed::very_high) == 84'000'000UL);
static_assert(spi_errata_apb_ceiling_hz(PinSpeed::low) == 25'000'000UL);
static_assert(spi_errata_apb_ceiling_hz(PinSpeed::very_high, true) == 42'000'000UL);
static_assert(spi_default_sck_speed(75'000'000UL) == PinSpeed::medium);
static_assert(spi_default_sck_speed(75'000'001UL) == PinSpeed::high);
static_assert(spi_default_sck_speed(100'000'000UL) == PinSpeed::high);

static_assert(!spi_pins_valid(SpiPins{}));
static_assert(!i2s_pins_valid(I2sPins{}));

} // namespace brio
