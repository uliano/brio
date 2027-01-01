/*
 * spi.hpp (ch32v00x)
 *
 * The SPI of the CH32V003 (CH32V003RM ch. 14) and of the CH32V006
 * (CH32V00XRM ch. 16). The block is version 1 of WCH's design and its driver is
 * brio/wch/spi_v1.hpp: read its opening comment for the types, the smallest
 * use and every rule of calling. This file states what the CH32V00x decides
 * around the block and gives the driver's types the names a program uses:
 *
 *   Spi<1>        the resource
 *   SpiHost<...>  the host: Spi<1>, its pads, two optional DMA engines
 *                 (ch32v00x/dma.hpp), and where its polled loops live
 *   SpiClient<..> the client
 *   SpiPins       the four pads and their column of the AFIO
 *                 (ch32v00x/afio.hpp), spi1_pins_for(code) for a whole one
 *
 * The family's facts (docs/ch32v00x/spi.md has them with their measurements):
 *
 *  - One instance, on PB2, clocked at HCLK. SPI1 receives on DMA channel 2 and
 *    transmits on channel 3.
 *  - A CLIENT ANSWERS WITH THE CLOCK IDLE HIGH ALONE, modes 2 and 3 (measured
 *    on the CH32V006K8U6; the CH32V003 is held to the same rule and was not
 *    measured). A listener is served in all four.
 *  - The high-speed read is off until asked for: no die of this family was
 *    measured with it.
 *  - Flash is the scarce thing (16 KB on the CH32V003): the host is built for
 *    size, one copy of start() and one polled loop for each frame width.
 */

#pragma once

#include <stdint.h>

#include <type_traits>

#include "ch32v00x/afio.hpp"
#include "ch32v00x/chip.hpp"
#include "ch32v00x/device.hpp"
#include "ch32v00x/dma_engine.hpp"
#include "ch32v00x/pfic.hpp"
#include "ch32v00x/pin.hpp"
#include "wch/spi_names.hpp"

namespace brio {

inline constexpr uint32_t spi1_base = pb2_base + 0x3000;
/// The base address of an instance, 0 for one the family has not.
constexpr uint32_t spi_base_for(uint8_t instance) { return instance == 1 ? spi1_base : 0; }

/// The pads of a link. MISO may stay out on a write-only bus and NSS wherever
/// the select is a GPIO; `remap` is the AFIO's code for the column.
struct SpiPins {
    Pad sck{};
    Pad mosi{};
    Pad miso{};
    Pad nss{};
    uint8_t remap = 0;
};

/// A whole column of the AFIO's table.
constexpr SpiPins spi1_pins_for(uint8_t code) {
    const SpiPadSet p = afio_spi1_pads(code);
    return SpiPins{.sck = p.sck, .mosi = p.mosi, .miso = p.miso, .nss = p.nss, .remap = code};
}
inline constexpr SpiPins spi1_default_pins = spi1_pins_for(0);

/// Does the package bond every pad named?
constexpr bool spi_pins_bonded(const SpiPins& p) {
    const Pad pads[] = {p.sck, p.mosi, p.miso, p.nss};
    for (const Pad& pad : pads) {
        if (pad.valid() && !pad_bonded(pad)) {
            return false;
        }
    }
    return true;
}
/// Are they a link: SCK named, a column the AFIO has, no two pads the same?
constexpr bool spi_pins_valid(const SpiPins& p) {
    const Pad pads[] = {p.sck, p.mosi, p.miso, p.nss};
    return p.sck.valid() && p.remap < afio_spi1_codes && wch_spi_v1_pads_apart(pads);
}

/// Does a client whose MISO is driven answer in this mode?
constexpr bool spi_client_may_answer(SpiMode m) { return spi_cpol(m); }

/// The CH32V00x's instance of the block (WchSpiV1Chip).
struct Ch32v00xSpi : Ch32v00xChip {
    using SpiPins = brio::SpiPins;

    template <uint8_t n>
    static constexpr bool present() {
        return n == 1u;
    }
    template <uint8_t n>
    [[gnu::always_inline]] static WchSpiV1Regs::Block<Word>& regs() {
        return block_at<WchSpiV1Regs::Block<Word>>(spi_base_for(n));
    }
    template <uint8_t n>
    static constexpr Irq irq() {
        return Irq::spi1;
    }
    template <uint8_t n>
    [[gnu::always_inline]] static void bus_clock(bool on) {
        if (on) {
            rcc()->PB2PCENR |= rcc_pb2_spi1;
        } else {
            rcc()->PB2PCENR &= ~rcc_pb2_spi1;
        }
    }
    template <uint8_t n>
    [[gnu::always_inline]] static bool bus_clock() {
        return (rcc()->PB2PCENR & rcc_pb2_spi1) != 0u;
    }
    template <uint8_t n>
    [[gnu::always_inline]] static void reset() {
        rcc()->PB2PRSTR |= rcc_pb2_spi1;
        rcc()->PB2PRSTR &= ~rcc_pb2_spi1;
    }
    /// The bus this family's peripherals sit on has no divider of its own.
    template <uint8_t n>
    static constexpr uint32_t bus_hz_at(uint32_t hclk) {
        return hclk;
    }

    template <uint8_t n>
    static bool route(uint8_t column) {
        if (column >= afio_spi1_codes) {
            return false;
        }
        Afio::remap_spi1(column);
        return true;
    }
    template <uint8_t n>
    static constexpr bool pins_valid(const SpiPins& p) {
        return spi_pins_valid(p) && spi_pins_bonded(p);
    }
    static constexpr bool pad_drives(brio::Pad pad) { return pad_can_drive(pad); }
    template <brio::Pad sel>
    static void drive(PinSpeed) {
        Pad<sel>::function();
    }
    template <brio::Pad sel>
    static void listen(bool pull_up) {
        Pad<sel>::input(pull_up ? PinPull::up : PinPull::none);
    }

    /// CH32V003RM table 8-2, CH32V00XRM table 8-2.
    template <uint8_t n>
    static constexpr uint8_t dma_rx_channel() {
        return 2;
    }
    template <uint8_t n>
    static constexpr uint8_t dma_tx_channel() {
        return 3;
    }
    template <uint8_t n, typename Engine, bool transmit>
    static constexpr bool engine_placed() {
        if constexpr (Engine::present) {
            return Engine::channel == (transmit ? dma_tx_channel<n>() : dma_rx_channel<n>());
        } else {
            return true;
        }
    }
    template <typename Tx, typename Rx>
    static constexpr bool engines_distinct() {
        return dma_engines_distinct<Tx, Rx>();
    }

    static constexpr bool has_open_drain = false;
    static constexpr bool high_speed_read_default = false;
    /// Measured on the CH32V006F8U6, and not on the CH32V003.
    static constexpr bool busy_ends_early = false;
    static constexpr bool client_answers(SpiMode m, bool) { return spi_client_may_answer(m); }
    static constexpr bool select_rings = false;
    static constexpr bool compact = true;
    static constexpr PinSpeed default_speed = PinSpeed::fast;
    template <uint8_t n>
    static constexpr bool has_i2s() {
        return false;
    }
};

static_assert(WchSpiV1Chip<Ch32v00xSpi>);

constexpr bool spi_config_valid(const SpiConfig& c) { return WchSpiV1<Ch32v00xSpi, 1>::config_valid(c); }

template <uint8_t n>
struct Spi : WchSpiV1<Ch32v00xSpi, n> {
    static constexpr Irq irq() { return Ch32v00xSpi::irq<n>(); }
};

template <uint8_t n, SpiPins pins = spi1_default_pins, typename TxEngine = NoDmaEngine,
          typename RxEngine = NoDmaEngine, typename Placement = InFlash>
using SpiHost = WchSpiV1Host<Ch32v00xSpi, n, pins, TxEngine, RxEngine, Placement>;

template <uint8_t n, SpiPins pins = spi1_default_pins>
using SpiClient = WchSpiV1Client<Ch32v00xSpi, n, pins>;

static_assert(spi1_default_pins.sck == Pad{'C', 5} && spi1_default_pins.mosi == Pad{'C', 6} &&
              spi1_default_pins.miso == Pad{'C', 7} && spi1_default_pins.nss == Pad{'C', 1});
static_assert(!spi_pins_valid(SpiPins{.sck = {'C', 5}, .mosi = {'C', 5}}) &&
              !spi_pins_valid(SpiPins{.mosi = {'C', 6}}) &&
              !spi_pins_valid(SpiPins{.sck = {'C', 5}, .remap = afio_spi1_codes}));
static_assert(!spi_config_valid({.open_drain = true}), "no ODEN here");

} // namespace brio
