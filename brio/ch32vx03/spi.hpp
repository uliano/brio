/*
 * spi.hpp (ch32vx03)
 *
 * The SPI of the CH32V203 and the CH32V303, and the I2S of the CH32V303RC and
 * VC (CH32FV2x_V3xRM ch. 20). The block is version 1 of WCH's design and its
 * driver is brio/wch/spi_v1.hpp: read its opening comment for the types, the
 * smallest use and every rule of calling. This file states what the family
 * decides around the block and gives the driver's types the names a program
 * uses:
 *
 *   Spi<n>        the resource, instance n = 1..3 where the part has it
 *   I2s<n>        SPI2 or SPI3 in its audio face, where the part has it
 *   SpiHost<...>  the host: Spi<n>, its pads, two optional DMA engines
 *                 (ch32vx03/dma.hpp), and where its polled loops live
 *   SpiClient<..> the client
 *   SpiPins       the four pads and their column of the AFIO
 *                 (ch32vx03/afio.hpp), spi_pins_for(n, code) for a whole one
 *
 * The family's facts (docs/ch32vx03/spi.md has them with their measurements):
 *
 *  - TWO BUSES. SPI1 is on PB2, at HCLK, and SPI2 and SPI3 on PB1, at 72 MHz
 *    at the most: one SpiClock is two rates, so ask the instance
 *    (Spi<n>::bus_hz(clock)).
 *  - SPI3 and the audio face are the CH32V303RC's and VC's; the parts below the
 *    CH32V203C8 have SPI1 alone.
 *  - SPI1 is on DMA1's channels 2 and 3, SPI2 on its 4 and 5, SPI3 on DMA2's
 *    1 and 2.
 *  - THE SELECT RINGS between two boards at the pads' fastest slew, so a
 *    client's run takes two high looks in a row for the host's close.
 *  - The high-speed read is off until asked for; HSRXEN2, the CH32V30x_D8's,
 *    is high_speed_read2() and is confirmed by reading it back.
 *  - The I2S is clocked by SYSCLK.
 */

#pragma once

#include <stdint.h>

#include <type_traits>

#include "ch32vx03/afio.hpp"
#include "ch32vx03/chip.hpp"
#include "ch32vx03/clock.hpp"
#include "ch32vx03/device.hpp"
#include "ch32vx03/dma_engine.hpp"
#include "ch32vx03/pfic.hpp"
#include "ch32vx03/pin.hpp"
#include "wch/spi_names.hpp"

namespace brio {

// ---- the instances ----------------------------------------------------------

constexpr uint32_t spi_base_for(uint8_t n) {
    return n == 1 ? pb2_base + 0x3000 : n == 2 ? pb1_base + 0x3800 : n == 3 ? spi3_base : 0;
}
constexpr Bus spi_bus_for(uint8_t n) { return n == 1 ? Bus::pb2 : Bus::pb1; }
constexpr uint32_t spi_gate_for(uint8_t n) {
    return n == 1 ? rcc_pb2_spi1 : n == 2 ? rcc_pb1_spi2 : n == 3 ? rcc_pb1_spi3 : 0;
}
constexpr Irq spi_irq_for(uint8_t n) { return n == 1 ? Irq::spi1 : n == 2 ? Irq::spi2 : Irq::spi3; }
/// The datasheets' tables 2-1 and 2-1-1, by part (parts/<part>.hpp).
constexpr bool spi_present(uint8_t n) {
    return n >= 1u && n <= 3u && (device::spi_instances & static_cast<uint16_t>(1U << n)) != 0u;
}
constexpr DmaSlot spi_dma_rx_slot(uint8_t n) {
    return dma_request_channel(n == 1 ? DmaRequest::spi1_rx : n == 2 ? DmaRequest::spi2_rx : DmaRequest::spi3_rx);
}
constexpr DmaSlot spi_dma_tx_slot(uint8_t n) {
    return dma_request_channel(n == 1 ? DmaRequest::spi1_tx : n == 2 ? DmaRequest::spi2_tx : DmaRequest::spi3_tx);
}
constexpr uint8_t spi_dma_rx_channel(uint8_t n) { return spi_dma_rx_slot(n).channel; }
constexpr uint8_t spi_dma_tx_channel(uint8_t n) { return spi_dma_tx_slot(n).channel; }

/// The rate an instance's SCK divides, at an HCLK and for a clock.
template <uint8_t instance>
constexpr uint32_t spi_bus_hz_at(uint32_t hclk) {
    return instance == 1u ? pclk2_hz_at(hclk) : pclk1_hz_at(hclk);
}
template <uint8_t instance, typename C>
constexpr uint32_t spi_bus_hz(C clock) {
    return spi_bus_hz_at<instance>(clock_hz(clock));
}

// ---- the pads ---------------------------------------------------------------

/// The pads of a link. MISO may stay out on a write-only bus and NSS wherever
/// the select is a GPIO; `remap` is the AFIO's code for the column.
struct SpiPins {
    Pad nss{};
    Pad sck{};
    Pad miso{};
    Pad mosi{};
    uint8_t remap = 0;
};
/// SPI1 and SPI3 have two columns, SPI2 the one of the datasheet's pin table.
constexpr uint8_t spi_column_count(uint8_t n) { return n == 1 ? afio_spi1_codes : n == 3 ? afio_spi3_codes : 1u; }
constexpr SpiPins spi_pins_for(uint8_t n, uint8_t code) {
    const SpiPadSet p = n == 1 ? afio_spi1_pads(code) : n == 3 ? afio_spi3_pads(code) : afio_spi2_pad_set;
    return SpiPins{.nss = p.nss, .sck = p.sck, .miso = p.miso, .mosi = p.mosi,
                   .remap = static_cast<uint8_t>(n == 2 ? 0u : code)};
}
template <uint8_t n>
inline constexpr SpiPins spi_default_pins = spi_pins_for(n, 0);
inline constexpr SpiPins spi1_default_pins = spi_default_pins<1>;
inline constexpr SpiPins spi2_default_pins = spi_default_pins<2>;
inline constexpr SpiPins spi3_default_pins = spi_default_pins<3>;

/// Are they a link: SCK named, a column the instance has, every pad bonded and
/// no two the same?
constexpr bool spi_pins_valid(uint8_t n, const SpiPins& p) {
    const Pad pads[] = {p.nss, p.sck, p.miso, p.mosi};
    for (const Pad& pad : pads) {
        if (pad.valid() && !pad_bonded(pad)) {
            return false;
        }
    }
    return p.sck.valid() && p.remap < spi_column_count(n) && wch_spi_v1_pads_apart(pads);
}

/// The audio face's pads: SPI2's and SPI3's NSS, SCK and MOSI by other names,
/// and a master clock pad of its own.
struct I2sPins {
    Pad ws{};
    Pad ck{};
    Pad sd{};
    Pad mck{};
    uint8_t remap = 0;
};
constexpr I2sPins i2s_pins_for(uint8_t n, uint8_t code = 0, bool with_mck = false) {
    const I2sPadSet p = n == 3 ? afio_i2s3_pads(code) : afio_i2s2_pad_set;
    return I2sPins{.ws = p.ws, .ck = p.ck, .sd = p.sd, .mck = with_mck ? p.mck : Pad{},
                   .remap = static_cast<uint8_t>(n == 3 ? code : 0u)};
}
template <uint8_t n>
inline constexpr I2sPins i2s_default_pins = i2s_pins_for(n, 0);
constexpr bool i2s_present(uint8_t n) { return device::has_i2s && (n == 2u || n == 3u) && spi_present(n); }
/// Are they a column of the instance, whole but for the master clock, and
/// bonded?
constexpr bool i2s_pins_valid(uint8_t n, const I2sPins& p) {
    if ((n != 2u && n != 3u) || p.remap >= (n == 3u ? afio_spi3_codes : 1u)) {
        return false;
    }
    const I2sPins column = i2s_pins_for(n, p.remap, true);
    return p.ws == column.ws && p.ck == column.ck && p.sd == column.sd &&
           (!p.mck.valid() || (p.mck == column.mck && pad_bonded(p.mck))) && pad_bonded(p.ws) && pad_bonded(p.ck) &&
           pad_bonded(p.sd);
}

// ---- the table --------------------------------------------------------------

/// The CH32V203's and CH32V303's instances of the block (WchSpiV1Chip,
/// WchI2sV1Chip).
struct Ch32vx03Spi : Ch32vx03Chip {
    using SpiPins = brio::SpiPins;
    using I2sPins = brio::I2sPins;

    template <uint8_t n>
    static constexpr bool present() {
        return spi_present(n);
    }
    template <uint8_t n>
    [[gnu::always_inline]] static WchSpiV1Regs::Block<Word>& regs() {
        return block_at<WchSpiV1Regs::Block<Word>>(spi_base_for(n));
    }
    template <uint8_t n>
    static constexpr Irq irq() {
        return spi_irq_for(n);
    }
    template <uint8_t n>
    [[gnu::always_inline]] static void bus_clock(bool on) {
        if (on) {
            Rcc::enable(spi_bus_for(n), spi_gate_for(n));
        } else {
            Rcc::disable(spi_bus_for(n), spi_gate_for(n));
        }
    }
    template <uint8_t n>
    [[gnu::always_inline]] static bool bus_clock() {
        return Rcc::enabled(spi_bus_for(n), spi_gate_for(n));
    }
    template <uint8_t n>
    [[gnu::always_inline]] static void reset() {
        Rcc::reset(spi_bus_for(n), spi_gate_for(n));
    }
    template <uint8_t n>
    static constexpr uint32_t bus_hz_at(uint32_t hclk) {
        return spi_bus_hz_at<n>(hclk);
    }

    template <uint8_t n>
    [[gnu::noinline]] static bool route(uint8_t column) {
        if constexpr (n == 1) {
            return Afio::remap(Remap::spi1, column);
        } else if constexpr (n == 3) {
            return Afio::remap(Remap::spi3, column);
        } else {
            return column == 0u;
        }
    }
    template <uint8_t n>
    static constexpr bool pins_valid(const SpiPins& p) {
        return spi_pins_valid(n, p);
    }
    static constexpr bool pad_drives(brio::Pad) { return true; }
    template <brio::Pad sel>
    static void drive(PinSpeed speed) {
        Pad<sel>::function(PinDrive::push_pull, speed);
    }
    template <brio::Pad sel>
    static void listen(bool pull_up) {
        Pad<sel>::input(pull_up ? PinPull::up : PinPull::none);
    }

    /// Tables 11-2 to 11-5.
    template <uint8_t n>
    static constexpr uint8_t dma_rx_channel() {
        return spi_dma_rx_channel(n);
    }
    template <uint8_t n>
    static constexpr uint8_t dma_tx_channel() {
        return spi_dma_tx_channel(n);
    }
    template <uint8_t n, typename Engine, bool transmit>
    static constexpr bool engine_placed() {
        if constexpr (Engine::present) {
            return dma_engine_slot<Engine>() == (transmit ? spi_dma_tx_slot(n) : spi_dma_rx_slot(n));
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
    /// Measured on the CH32V203C8T6 and the CH32V303CBT6.
    static constexpr bool busy_ends_early = false;
    static constexpr bool client_answers(SpiMode, bool) { return true; }
    static constexpr bool select_rings = true;
    static constexpr bool compact = false;
    static constexpr PinSpeed default_speed = PinSpeed::fast;

    template <uint8_t n>
    static constexpr bool has_i2s() {
        return i2s_present(n);
    }
    template <uint8_t n>
    static constexpr bool i2s_pins_valid(const I2sPins& p) {
        return brio::i2s_pins_valid(n, p);
    }
    /// The divider divides SYSCLK, and HCLK is SYSCLK or slower.
    static constexpr uint32_t i2s_kernel_core_cycles = 1;
};

static_assert(WchSpiV1Chip<Ch32vx03Spi> && WchI2sV1Chip<Ch32vx03Spi>);

// ---- the names --------------------------------------------------------------

constexpr bool spi_config_valid(const SpiConfig& c) { return WchSpiV1<Ch32vx03Spi, 1>::config_valid(c); }

/// PB2 at which HSRXEN2 is worth asking for (20.4.10).
inline constexpr uint32_t spi_hsrxen2_min_bus_hz = 120'000'000UL;

template <uint8_t n>
struct Spi : WchSpiV1<Ch32vx03Spi, n> {
    using Base = WchSpiV1<Ch32vx03Spi, n>;
    static constexpr Bus bus = spi_bus_for(n);
    static constexpr DmaSlot dma_rx_slot = spi_dma_rx_slot(n);
    static constexpr DmaSlot dma_tx_slot = spi_dma_tx_slot(n);
    /// I2SPR is in SPI2's and SPI3's register tables alone (tables 20-1 to 20-3).
    static constexpr bool has_i2s_prescaler = n != 1;

    /// A constant configuration with the high-speed read over it.
    template <SpiConfig c>
    static void configure_high_speed_read() {
        static_assert(c.clock == SpiClock::div2 && c.role == SpiRole::host,
                      "brio Spi: the high-speed read is a host's at BR = /2, the one code that means the same on "
                      "every lot (20.4.10)");
        constexpr SpiConfig with = [] {
            SpiConfig v = c;
            v.high_speed_read = true;
            return v;
        }();
        Base::template configure<with>();
    }
    /// HSRXEN2 over HSRXEN, for a bus of 120 MHz and more: true when the die
    /// kept both bits, else HSRXEN alone is left on. A CH32V303CBT6 kept it, a
    /// CH32V303VCT6 did not. HSCR's word is read first: with a bit outside its
    /// two it is another register's, and the answer is false with nothing
    /// written. Off: HSRXEN2 down, and HSRXEN as it was last asked for, which
    /// a true answer to `on` is.
    static bool high_speed_read2(bool on, uint32_t bus_hz) {
        static_assert(device::device_class == DeviceClass::v30x_d8,
                      "brio Spi: HSRXEN2 is the CH32V30x_D8's (20.4.10's note) - no CH32V203 has it");
        if (on && (bus_hz < spi_hsrxen2_min_bus_hz || Base::clock() != SpiClock::div2)) {
            return false;
        }
        constexpr uint16_t both = spi_hsrxen | spi_hsrxen2;
        if ((Base::hscr_register() & static_cast<uint16_t>(~both)) != 0u) {
            return false;   // the address answers for another register: nothing is written
        }
        if (!on) {
            Base::high_speed_read_raw(Base::high_speed_read());
            return true;
        }
        Base::high_speed_read_raw(true);
        Base::regs().HSCR = both;
        if (Base::hscr_register() == both) {
            return true;
        }
        Base::high_speed_read_raw(true);
        return false;
    }
    /// Does this die take I2SMOD on this instance? The register is left as
    /// it was, with SPE clear.
    static bool i2s_config_writable() {
        auto& r = Base::regs();
        const uint32_t saved = r.I2SCFGR;
        r.CTLR1 = r.CTLR1 & ~WchSpiV1Regs::Ctlr1::spe;
        r.I2SCFGR = saved | WchSpiV1Regs::I2scfgr::i2smod;
        const bool took = (r.I2SCFGR & WchSpiV1Regs::I2scfgr::i2smod) != 0u;
        r.I2SCFGR = saved;
        return took;
    }
};

template <uint8_t n, SpiPins pins = spi_default_pins<n>, typename TxEngine = NoDmaEngine,
          typename RxEngine = NoDmaEngine, typename Placement = InFlash>
using SpiHost = WchSpiV1Host<Ch32vx03Spi, n, pins, TxEngine, RxEngine, Placement>;

template <uint8_t n, SpiPins pins = spi_default_pins<n>>
using SpiClient = WchSpiV1Client<Ch32vx03Spi, n, pins>;

using I2sMode = WchI2sV1Mode;
using I2sStandard = WchI2sV1Standard;
using I2sDataLength = WchI2sV1DataLength;
using I2sChannelLength = WchI2sV1ChannelLength;
using I2sConfig = WchI2sV1Config;
using I2sPrescaler = WchI2sV1Prescaler;
using I2sReceiveStop = WchI2sV1ReceiveStop;

constexpr bool i2s_mode_is_host(I2sMode m) { return wch_i2s_v1_mode_is_host(m); }
constexpr bool i2s_mode_is_transmit(I2sMode m) { return wch_i2s_v1_mode_is_transmit(m); }
constexpr bool i2s_channel_is_32(const I2sConfig& c) { return wch_i2s_v1_channel_is_32(c); }
constexpr uint8_t i2s_accesses_per_channel(const I2sConfig& c) { return wch_i2s_v1_accesses_per_channel(c); }
constexpr uint32_t i2s_frame_factor(bool channel_32, bool master_clock_out) {
    return wch_i2s_v1_frame_factor(channel_32, master_clock_out);
}
constexpr uint32_t i2s_fs_hz(uint32_t i2s_clk_hz, uint8_t div, bool odd, bool channel_32, bool master_clock_out) {
    return wch_i2s_v1_fs_hz(i2s_clk_hz, div, odd, channel_32, master_clock_out);
}
constexpr uint32_t i2s_fs_hz(uint32_t i2s_clk_hz, const I2sConfig& c) { return wch_i2s_v1_fs_hz(i2s_clk_hz, c); }
constexpr uint32_t i2s_bit_clock_hz(uint32_t i2s_clk_hz, const I2sConfig& c) {
    return wch_i2s_v1_bit_clock_hz(i2s_clk_hz, c);
}
constexpr std::optional<I2sPrescaler> i2s_prescaler_for(uint32_t i2s_clk_hz, uint32_t fs_hz, bool channel_32,
                                                        bool master_clock_out) {
    return wch_i2s_v1_prescaler_for(i2s_clk_hz, fs_hz, channel_32, master_clock_out);
}
constexpr bool i2s_config_valid(const I2sConfig& c) { return wch_i2s_v1_config_valid(c); }
constexpr uint32_t i2s_i2scfgr_of(const I2sConfig& c) { return wch_i2s_v1_i2scfgr_of(c); }
constexpr uint32_t i2s_i2spr_of(const I2sConfig& c) { return wch_i2s_v1_i2spr_of(c); }
constexpr I2sReceiveStop i2s_receive_stop(const I2sConfig& c) { return wch_i2s_v1_receive_stop(c); }

/// The clock the audio face divides: SYSCLK (20.3.3), which a static Clock
/// states.
template <typename C>
constexpr uint32_t i2s_clock_hz(C) {
    static_assert(C::is_static,
                  "brio I2s: the I2S clock is SYSCLK, which a static Clock states - under a DynamicClock the rate in "
                  "force is the program's to hand to i2s_prescaler_for()");
    return C::sysclk_hz;
}

template <uint8_t n>
struct I2s : WchI2sV1<Ch32vx03Spi, n> {
    static constexpr DmaSlot dma_rx_slot = spi_dma_rx_slot(n);
    static constexpr DmaSlot dma_tx_slot = spi_dma_tx_slot(n);
};

static_assert(spi_base_for(1) == 0x40013000UL && spi_base_for(2) == 0x40003800UL && spi_base_for(3) == 0x40003C00UL &&
              spi_base_for(4) == 0);
static_assert(spi_bus_hz_at<1>(144'000'000UL) == 144'000'000UL && spi_bus_hz_at<2>(144'000'000UL) == 72'000'000UL &&
              spi_bus_hz_at<3>(144'000'000UL) == 72'000'000UL);
static_assert(spi_present(2) == (device::spi_count >= 2u) && spi_present(3) == (device::spi_count >= 3u));
static_assert(spi_dma_rx_slot(1) == DmaSlot{1, 2} && spi_dma_tx_slot(1) == DmaSlot{1, 3});
static_assert(!spi_present(3) || (spi_dma_rx_slot(3) == DmaSlot{2, 1} && spi_dma_tx_slot(3) == DmaSlot{2, 2}));
static_assert(spi1_default_pins.sck == Pad{'A', 5} && spi_pins_for(1, 1).sck == Pad{'B', 3} &&
              spi_pins_for(1, 1).nss == Pad{'A', 15} && spi2_default_pins.sck == Pad{'B', 13} &&
              spi3_default_pins.sck == Pad{'B', 3} && spi_pins_for(3, 1).sck == Pad{'C', 10});
static_assert(!spi_pins_valid(2, SpiPins{.sck = {'B', 13}, .mosi = {'B', 15}, .remap = 1}) &&
              !spi_pins_valid(1, SpiPins{.sck = {'A', 5}, .mosi = {'A', 5}}) &&
              !spi_pins_valid(1, SpiPins{.mosi = {'A', 7}}));
static_assert(!spi_config_valid({.open_drain = true}), "no ODEN here");

} // namespace brio
