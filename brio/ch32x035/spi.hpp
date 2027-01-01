/*
 * spi.hpp (ch32x035)
 *
 * The SPI of the CH32X035 and the CH32X033 (CH32X035RM ch. 16). The block is
 * version 1 of WCH's design and its driver is brio/wch/spi_v1.hpp: read its
 * opening comment for the types, the smallest use and every rule of calling.
 * This file states what the CH32X035 decides around the block and gives the
 * driver's types the names a program uses:
 *
 *   Spi<1>        the resource
 *   SpiHost<...>  the host: Spi<1>, its pads, two optional DMA engines
 *                 (ch32x035/dma.hpp), and where its polled loops live
 *   SpiClient<..> the client
 *   SpiPins       the four pads, all of one column of the AFIO
 *                 (ch32x035/afio.hpp), spi1_pins_for(code) for a whole one
 *
 * The family's facts (docs/ch32x035/spi.md has them with their measurements,
 * all made on the CH32X035F8U6):
 *
 *  - One instance, on PB2, clocked at HCLK. SPI1 receives on DMA channel 2 and
 *    transmits on channel 3.
 *  - CTLR2.ODEN makes NSS, SCK and MOSI open drain, and is the only class
 *    these pads have: the port has no speed and no open drain of its own.
 *  - BSY FALLS A FEW CYCLES BEFORE THE LAST FRAME IS IN DATAR.
 *  - The high-speed read is on at /2 unless the program says no: without it
 *    a client's answer has no timing margin at 24 MHz.
 *  - A client answers in all four modes with the most significant bit first;
 *    with the least significant first its MISO never moves. It receives in
 *    both orders.
 *  - A pad the package joins with another may not be driven (ch32x035/pin.hpp).
 */

#pragma once

#include <stdint.h>

#include <type_traits>

#include "ch32x035/afio.hpp"
#include "ch32x035/chip.hpp"
#include "ch32x035/clock.hpp"
#include "ch32x035/device.hpp"
#include "ch32x035/dma_engine.hpp"
#include "ch32x035/pfic.hpp"
#include "ch32x035/pin.hpp"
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

/// Are they a link: SCK named, every pad named the column's own, and bonded?
constexpr bool spi_pins_valid(const SpiPins& p) {
    if (p.remap >= afio_spi1_codes || !p.sck.valid()) {
        return false;
    }
    const SpiPadSet col = afio_spi1_pads(p.remap);
    const Pad named[] = {p.sck, p.mosi, p.miso, p.nss};
    const Pad column[] = {col.sck, col.mosi, col.miso, col.nss};
    for (uint8_t i = 0; i < 4u; ++i) {
        if (named[i].valid() && !(named[i] == column[i] && pad_bonded(named[i]))) {
            return false;
        }
    }
    return true;
}

/// Does a client whose MISO is driven answer in this mode and bit order?
constexpr bool spi_client_answers(SpiMode, bool lsb_first) { return !lsb_first; }

/// The CH32X035's instance of the block (WchSpiV1Chip).
struct Ch32x035Spi : Ch32x035Chip {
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
            Rcc::enable(Bus::pb2, rcc_pb2_spi1);
        } else {
            Rcc::disable(Bus::pb2, rcc_pb2_spi1);
        }
    }
    template <uint8_t n>
    [[gnu::always_inline]] static bool bus_clock() {
        return Rcc::enabled(Bus::pb2, rcc_pb2_spi1);
    }
    template <uint8_t n>
    [[gnu::always_inline]] static void reset() {
        (void)Rcc::reset(Bus::pb2, rcc_pb2_spi1);
    }
    /// Every bus of this series runs at HCLK.
    template <uint8_t n>
    static constexpr uint32_t bus_hz_at(uint32_t hclk) {
        return hclk;
    }

    template <uint8_t n>
    [[gnu::noinline]] static bool route(uint8_t column) {
        return Afio::remap(Remap::spi1, column);
    }
    template <uint8_t n>
    static constexpr bool pins_valid(const SpiPins& p) {
        return spi_pins_valid(p);
    }
    static constexpr bool pad_drives(brio::Pad pad) { return pad_can_drive(pad); }
    template <brio::Pad sel>
    static void drive(PinSpeed) {
        Pad<sel>::function();
    }
    template <brio::Pad sel>
    static void listen(bool pull_up) {
        (void)Pad<sel>::input(pull_up ? PinPull::up : PinPull::none);
    }

    /// CH32X035RM 9.2.3.
    template <uint8_t n>
    static constexpr uint8_t dma_rx_channel() {
        return dma_request_channel(DmaRequest::spi1_rx);
    }
    template <uint8_t n>
    static constexpr uint8_t dma_tx_channel() {
        return dma_request_channel(DmaRequest::spi1_tx);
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

    static constexpr bool has_open_drain = true;
    static constexpr bool high_speed_read_default = true;
    static constexpr bool busy_ends_early = true;
    static constexpr bool client_answers(SpiMode m, bool lsb_first) { return spi_client_answers(m, lsb_first); }
    static constexpr bool select_rings = false;
    static constexpr bool compact = false;
    static constexpr PinSpeed default_speed = PinSpeed::fast;
    template <uint8_t n>
    static constexpr bool has_i2s() {
        return false;
    }
};

static_assert(WchSpiV1Chip<Ch32x035Spi>);

constexpr bool spi_config_valid(const SpiConfig& c) { return WchSpiV1<Ch32x035Spi, 1>::config_valid(c); }

template <uint8_t n>
struct Spi : WchSpiV1<Ch32x035Spi, n> {
    static constexpr Irq irq() { return Ch32x035Spi::irq<n>(); }
};

template <uint8_t n, SpiPins pins = spi1_default_pins, typename TxEngine = NoDmaEngine,
          typename RxEngine = NoDmaEngine, typename Placement = InFlash>
using SpiHost = WchSpiV1Host<Ch32x035Spi, n, pins, TxEngine, RxEngine, Placement>;

template <uint8_t n, SpiPins pins = spi1_default_pins>
using SpiClient = WchSpiV1Client<Ch32x035Spi, n, pins>;

static_assert(Ch32x035Spi::dma_rx_channel<1>() == 2u && Ch32x035Spi::dma_tx_channel<1>() == 3u);
static_assert(spi1_default_pins.nss == Pad{'A', 4} && spi1_default_pins.sck == Pad{'A', 5} &&
              spi1_default_pins.miso == Pad{'A', 6} && spi1_default_pins.mosi == Pad{'A', 7});
static_assert(!spi_pins_valid(SpiPins{.sck = {'A', 5}, .mosi = {'A', 6}}) &&
              !spi_pins_valid(SpiPins{.mosi = {'A', 7}}) &&
              !spi_pins_valid(SpiPins{.sck = {'A', 5}, .remap = afio_spi1_codes}));

} // namespace brio
