/*
 * i2c.hpp (ch32v00x)
 *
 * The I2C of the CH32V003 (CH32V003RM ch. 13) and of the CH32V006 (CH32V00XRM ch.
 * 15, quoted here): the same block at the same address. It is version 1 of WCH's
 * design and its driver is brio/wch/i2c_v1.hpp: read its opening comment for the
 * types, the smallest use and every rule of calling. This file states what these
 * parts decide around the block and gives the driver's types the names a program
 * uses:
 *
 *   I2c<1>        the resource
 *   I2cHost<...>  the host: I2c<1>, its pads, two optional DMA engines
 *                 (ch32v00x/dma.hpp)
 *   I2cClient<..> the target
 *   I2cPins       the two pads, one column of the AFIO (ch32v00x/afio.hpp):
 *                 i2c1_pins_for(code), i2c1_default_pins being PC2 and PC1
 *
 * The family's facts (docs/ch32v00x/i2c.md has them with their measurements, made
 * on the CH32V006K8U6 and the CH32V003F4P6):
 *
 *  - One instance, on PB1, clocked at HCLK. FREQ takes 8 to 48 MHz (15.10.2): below
 *    8 MHz no speed is legal and init() refuses. No rise-time register, whatever
 *    15.3's text says of one, and no SMBus bit.
 *  - TXE stands at ADDR already, so the entry that clears ADDR loads a write's first
 *    two bytes at its first two looks.
 *  - OADDR1's bit 14 is reserved and reads zero whatever is written (measured):
 *    nothing here writes it.
 *  - I2C1 transmits on DMA channel 6 and receives on channel 7 (table 8-2).
 *  - The event vector's body takes no placement: it is inline in the vector that
 *    binds it, and a program that wants it in SRAM places that vector
 *    (`.fast_text`).
 */

#pragma once

#include <stdint.h>

#include <optional>
#include <type_traits>

#include "ch32v00x/afio.hpp"
#include "ch32v00x/chip.hpp"
#include "ch32v00x/device.hpp"
#include "ch32v00x/dma_engine.hpp"
#include "ch32v00x/pfic.hpp"
#include "ch32v00x/pin.hpp"
#include "wch/i2c_names.hpp"

namespace brio {

inline constexpr uint32_t i2c1_base = pb1_base + 0x5400;
/// The base address of an instance, 0 for one the family has not.
constexpr uint32_t i2c_base_for(uint8_t instance) { return instance == 1 ? i2c1_base : 0; }

/// The bus clocks FREQ may state (15.10.2).
inline constexpr uint32_t i2c_min_hz = 8'000'000UL;
inline constexpr uint32_t i2c_max_hz = 48'000'000UL;

/// The two lines of a bus and the AFIO's code for the column they are.
struct I2cPins {
    Pad scl{};
    Pad sda{};
    uint8_t remap = 0;
};

constexpr I2cPins i2c1_pins_for(uint8_t code) {
    const I2cPadSet p = afio_i2c1_pads(code);
    return I2cPins{.scl = p.scl, .sda = p.sda, .remap = code};
}
inline constexpr I2cPins i2c1_default_pins = i2c1_pins_for(0);

/// Are they a bus: both lines of the column the code names?
constexpr bool i2c_pins_valid(const I2cPins& p) {
    return p.scl.valid() && p.sda.valid() && !(p.scl == p.sda) && p.remap < 8u &&
           afio_i2c1_pads(p.remap).scl == p.scl && afio_i2c1_pads(p.remap).sda == p.sda;
}
/// Does the package bring out both, each alone on its pin?
constexpr bool i2c_pins_bonded(const I2cPins& p) { return pad_can_drive(p.scl) && pad_can_drive(p.sda); }

/// The CH32V00x's instance of the block (WchI2cV1Chip).
struct Ch32v00xI2c : Ch32v00xChip {
    using I2cPins = brio::I2cPins;

    template <uint8_t n>
    static constexpr bool present() {
        return n == 1u;
    }
    template <uint8_t n>
    [[gnu::always_inline]] static WchI2cV1Regs::Block<Word>& regs() {
        return block_at<WchI2cV1Regs::Block<Word>>(i2c_base_for(n));
    }
    template <uint8_t n>
    static constexpr Irq event_irq() {
        return Irq::i2c1_ev;
    }
    template <uint8_t n>
    static constexpr Irq error_irq() {
        return Irq::i2c1_er;
    }
    template <uint8_t n>
    [[gnu::always_inline]] static void bus_clock(bool on) {
        if (on) {
            rcc()->PB1PCENR |= rcc_pb1_i2c1;
        } else {
            rcc()->PB1PCENR &= ~rcc_pb1_i2c1;
        }
    }
    template <uint8_t n>
    [[gnu::always_inline]] static bool bus_clock() {
        return (rcc()->PB1PCENR & rcc_pb1_i2c1) != 0u;
    }
    template <uint8_t n>
    static void reset() {
        rcc()->PB1PRSTR |= rcc_pb1_i2c1;
        rcc()->PB1PRSTR &= ~rcc_pb1_i2c1;
    }
    /// Every bus of this family runs at HCLK.
    template <uint8_t n>
    static constexpr uint32_t bus_hz_at(uint32_t hclk) {
        return hclk;
    }

    template <uint8_t n>
    static bool route(uint8_t column) {
        if (column > 7u) {   // the field has three bits
            return false;
        }
        Afio::remap_i2c1(column);
        return true;
    }
    template <uint8_t n>
    static constexpr bool pins_valid(const I2cPins& p) {
        return i2c_pins_valid(p) && i2c_pins_bonded(p);
    }
    template <I2cPins>
    static constexpr bool column_free() {
        return true;
    }
    template <brio::Pad sel>
    static void drive() {
        Pad<sel>::function(PinDrive::open_drain);
    }
    template <brio::Pad sel>
    static void let_go() {
        Pad<sel>::output(true, PinDrive::open_drain);
    }
    template <brio::Pad sel>
    static void pull_low() {
        Pad<sel>::clear();
    }

    static constexpr WchI2cV1Limits limits{.min_hz = i2c_min_hz, .max_hz = i2c_max_hz, .rise_time = false};
    static constexpr bool has_smbus = false;
    static constexpr bool has_arp = false;
    static constexpr bool may_be_absent = false;
    static constexpr bool refuses_rate = false;
    [[gnu::always_inline]] static uint32_t cycles() { return stk()->CNT; }

    /// CH32V00XRM table 8-2, and the same table of the CH32V003RM.
    template <uint8_t n>
    static constexpr uint8_t dma_tx_channel() {
        return 6;
    }
    template <uint8_t n>
    static constexpr uint8_t dma_rx_channel() {
        return 7;
    }
    template <uint8_t n, typename Engine, bool transmit>
    static constexpr bool engine_carries() {
        if constexpr (Engine::present) {
            return Engine::channel == (transmit ? dma_tx_channel<n>() : dma_rx_channel<n>()) &&
                   std::is_same_v<typename Engine::element, uint8_t>;
        } else {
            return true;
        }
    }
    template <typename Tx, typename Rx>
    static constexpr bool engines_distinct() {
        return dma_engines_distinct<Tx, Rx>();
    }
};

static_assert(WchI2cV1Chip<Ch32v00xI2c>);

/// The registers for a speed over a bus clock, or nothing where 15.10.2 allows none.
constexpr std::optional<I2cTiming> i2c_timing_for(uint32_t pclk, I2cSpeed speed, I2cDuty duty = I2cDuty::ratio_2) {
    return wch_i2c_v1_timing_for(Ch32v00xI2c::limits, pclk, speed, duty);
}

template <uint8_t n>
struct I2c : WchI2cV1<Ch32v00xI2c, n> {
    static constexpr uint8_t dma_tx_channel = Ch32v00xI2c::dma_tx_channel<n>();
    static constexpr uint8_t dma_rx_channel = Ch32v00xI2c::dma_rx_channel<n>();
};

template <uint8_t n, I2cPins pins = i2c1_default_pins, typename TxEngine = NoDmaEngine,
          typename RxEngine = NoDmaEngine>
using I2cHost = WchI2cV1Host<Ch32v00xI2c, n, pins, TxEngine, RxEngine>;

template <uint8_t n, I2cPins pins = i2c1_default_pins>
using I2cClient = WchI2cV1Client<Ch32v00xI2c, n, pins>;

static_assert(i2c_timing_for(8'000'000UL, I2cSpeed::standard_100k)->ckcfgr == 40u &&
              !i2c_timing_for(6'000'000UL, I2cSpeed::standard_100k).has_value());
static_assert(i2c_pins_valid(i2c1_default_pins) && i2c_pins_valid(i2c1_pins_for(1)));
static_assert(i2c1_pins_for(1).scl == Pad{'D', 1} && i2c1_pins_for(1).sda == Pad{'D', 0});
static_assert(device::part == Ch32Part::v003 ? i2c1_pins_for(2).sda == Pad{'C', 6}
                                             : i2c1_pins_for(5).sda == Pad{'D', 1});
static_assert(!i2c_pins_valid(I2cPins{.scl = {'C', 2}, .sda = {'C', 2}}));

} // namespace brio
