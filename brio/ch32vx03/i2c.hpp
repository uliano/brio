/*
 * i2c.hpp (ch32vx03)
 *
 * The I2Cs of the CH32V203 and the CH32V303 (CH32FV2x_V3xRM ch. 19). The block is
 * version 1 of WCH's design and its driver is brio/wch/i2c_v1.hpp: read its opening
 * comment for the types, the smallest use and every rule of calling. This file
 * states what these parts decide around the block and gives the driver's types the
 * names a program uses:
 *
 *   I2c<n>        the resource
 *   I2cHost<...>  the host: an I2c<n>, its pads, two optional DMA engines
 *                 (ch32vx03/dma.hpp)
 *   I2cClient<..> the target
 *   I2cPins       the two pads, one column of the AFIO (ch32vx03/afio.hpp):
 *                 i2c_pins_for(n, code), i2c_default_pins<n> the first
 *
 * The family's facts (docs/ch32vx03/i2c.md has them with their measurements, each
 * with the part it was made on):
 *
 *  - HOW MANY A PART HAS is device::i2c_count (the datasheets' tables 2-1 and
 *    2-1-1): none on the CH32V203F6, I2C1 alone up to the CH32V203K8, both on the
 *    CH32V203C8 and RB and on every CH32V303. One it has not does not compile.
 *  - THE BUS CLOCK IS PB1's, AND FREQ STOPS AT 60 MHz (19.12.2) where PB1 goes to
 *    72: an HCLK of up to 60 MHz, or above 72 and up to 120 through the /2
 *    prescaler. A rate outside is refused where the clock's pack is written.
 *  - THE RISE-TIME REGISTER AND THE SMBUS BITS are these parts' alone. RTR holds the
 *    wire's rise, which init() takes in nanoseconds; standard mode's overflows its
 *    six bits just past 60 MHz.
 *  - I2C1 has two columns, PB6/PB7 and PB8/PB9 (table 10-34), I2C2 one, PB10/PB11,
 *    and no field. The SMBus alert pad, PB5 and PB12, does not move and is the
 *    program's to claim.
 *  - I2C1 transmits on DMA1's channel 6 and receives on 7, I2C2 on 4 and 5 (table
 *    11-5). On the CH32V303 a run that crosses 64 KB is refused by the channel and
 *    its phase goes to the event vector.
 *  - THE LOSS BEHIND A REPEATED START ASKED FOR AFTER BTF, which decides the order
 *    the driver uses, was measured on the CH32V303VCT6 and on the CH32V203C8T6's
 *    self-link.
 */

#pragma once

#include <stdint.h>

#include <optional>

#include "ch32vx03/afio.hpp"
#include "ch32vx03/chip.hpp"
#include "ch32vx03/clock.hpp"
#include "ch32vx03/device.hpp"
#include "ch32vx03/dma_engine.hpp"
#include "ch32vx03/pfic.hpp"
#include "ch32vx03/pin.hpp"
#include "wch/i2c_names.hpp"

namespace brio {

/// The base address of an instance, 0 for one the family has not.
constexpr uint32_t i2c_base_for(uint8_t n) {
    return n == 1 ? pb1_base + 0x5400 : n == 2 ? pb1_base + 0x5800 : 0;
}
constexpr Bus i2c_bus_for(uint8_t) { return Bus::pb1; }
constexpr uint32_t i2c_gate_for(uint8_t n) { return n == 1 ? rcc_pb1_i2c1 : n == 2 ? rcc_pb1_i2c2 : 0; }
constexpr Irq i2c_event_irq_for(uint8_t n) { return n == 1 ? Irq::i2c1_ev : Irq::i2c2_ev; }
constexpr Irq i2c_error_irq_for(uint8_t n) { return n == 1 ? Irq::i2c1_er : Irq::i2c2_er; }
/// Does THIS part offer the instance?
constexpr bool i2c_present(uint8_t n) { return n >= 1u && n <= device::i2c_count; }

constexpr DmaSlot i2c_dma_tx_slot(uint8_t n) {
    return dma_request_channel(n == 1 ? DmaRequest::i2c1_tx : DmaRequest::i2c2_tx);
}
constexpr DmaSlot i2c_dma_rx_slot(uint8_t n) {
    return dma_request_channel(n == 1 ? DmaRequest::i2c1_rx : DmaRequest::i2c2_rx);
}
constexpr uint8_t i2c_dma_tx_channel(uint8_t n) { return i2c_dma_tx_slot(n).channel; }
constexpr uint8_t i2c_dma_rx_channel(uint8_t n) { return i2c_dma_rx_slot(n).channel; }

/// The bus clocks FREQ may state (19.12.2).
inline constexpr uint32_t i2c_min_hz = 4'000'000UL;
inline constexpr uint32_t i2c_max_hz = 60'000'000UL;

/// The clock the instances count, for a core rate and for a program's clock.
constexpr uint32_t i2c_bus_hz_at(uint32_t hclk) { return pclk1_hz_at(hclk); }
// clock-lint: a rate helper - it returns the rate in force and keeps nothing; its callers are judged
template <typename C>
constexpr uint32_t i2c_bus_hz(C clock) {
    return i2c_bus_hz_at(clock_hz(clock));
}

/// The two lines of a bus and the AFIO's code for the column they are.
struct I2cPins {
    Pad scl{};
    Pad sda{};
    uint8_t remap = 0;
};

constexpr uint8_t i2c_column_count(uint8_t n) { return n == 1 ? afio_i2c1_codes : 1u; }
constexpr I2cPins i2c_pins_for(uint8_t n, uint8_t code) {
    const I2cPadSet p = n == 1 ? afio_i2c1_pads(code) : afio_i2c2_pad_set;
    return I2cPins{.scl = p.scl, .sda = p.sda, .remap = static_cast<uint8_t>(n == 1 ? code : 0u)};
}
/// An instance's first column.
template <uint8_t n>
inline constexpr I2cPins i2c_default_pins = i2c_pins_for(n, 0);

/// Are they a bus of that instance on this part: a whole column it has, both pads
/// brought out?
constexpr bool i2c_pins_valid(uint8_t n, const I2cPins& p) {
    return p.scl.valid() && p.sda.valid() && !(p.scl == p.sda) && p.remap < i2c_column_count(n) &&
           i2c_pins_for(n, p.remap).scl == p.scl && i2c_pins_for(n, p.remap).sda == p.sda && pad_bonded(p.scl) &&
           pad_bonded(p.sda);
}

/// The CH32V203's and the CH32V303's instances of the block (WchI2cV1Chip).
struct Ch32vx03I2c : Ch32vx03Chip {
    using I2cPins = brio::I2cPins;

    template <uint8_t n>
    static constexpr bool present() {
        return i2c_present(n);
    }
    template <uint8_t n>
    [[gnu::always_inline]] static WchI2cV1Regs::Block<Word>& regs() {
        return block_at<WchI2cV1Regs::Block<Word>>(i2c_base_for(n));
    }
    template <uint8_t n>
    static constexpr Irq event_irq() {
        return i2c_event_irq_for(n);
    }
    template <uint8_t n>
    static constexpr Irq error_irq() {
        return i2c_error_irq_for(n);
    }
    template <uint8_t n>
    [[gnu::always_inline]] static void bus_clock(bool on) {
        if (on) {
            Rcc::enable(i2c_bus_for(n), i2c_gate_for(n));
        } else {
            Rcc::disable(i2c_bus_for(n), i2c_gate_for(n));
        }
    }
    template <uint8_t n>
    [[gnu::always_inline]] static bool bus_clock() {
        return Rcc::enabled(i2c_bus_for(n), i2c_gate_for(n));
    }
    template <uint8_t n>
    static void reset() {
        Rcc::reset(i2c_bus_for(n), i2c_gate_for(n));
    }
    /// Derived from the core's rate by the prescaler's one rule
    /// (ch32vx03/clock.hpp), never read back from an RCC that may still hold the
    /// rate being left.
    template <uint8_t n>
    static constexpr uint32_t bus_hz_at(uint32_t hclk) {
        return i2c_bus_hz_at(hclk);
    }

    template <uint8_t n>
    static bool route(uint8_t column) {
        if constexpr (n == 1) {
            return Afio::remap(Remap::i2c1, column);
        } else {
            return column == 0u;
        }
    }
    template <uint8_t n>
    static constexpr bool pins_valid(const I2cPins& p) {
        return i2c_pins_valid(n, p);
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

    static constexpr WchI2cV1Limits limits{.min_hz = i2c_min_hz, .max_hz = i2c_max_hz, .rise_time = true};
    static constexpr bool has_smbus = true;
    static constexpr bool has_arp = true;
    static constexpr bool may_be_absent = false;
    static constexpr bool refuses_rate = true;
    [[gnu::always_inline]] static uint32_t cycles() { return stk()->CNTL; }

    /// The channel is the request (RM table 11-5). An element may be a half-word: a
    /// run moves bytes either way.
    template <uint8_t n, typename Engine, bool transmit>
    static constexpr bool engine_carries() {
        if constexpr (Engine::present) {
            return dma_engine_slot<Engine>() == (transmit ? i2c_dma_tx_slot(n) : i2c_dma_rx_slot(n)) &&
                   sizeof(typename Engine::element) <= 2u;
        } else {
            return true;
        }
    }
    template <typename Tx, typename Rx>
    static constexpr bool engines_distinct() {
        return dma_engines_distinct<Tx, Rx>();
    }
};

static_assert(WchI2cV1Chip<Ch32vx03I2c>);

/// The registers for a speed over a bus clock, or nothing where 19.12.2 allows none
/// or RTR cannot hold the rise. `rise_ns` 0 is the mode's own maximum.
constexpr std::optional<I2cTiming> i2c_timing_for(uint32_t pclk, I2cSpeed speed, I2cDuty duty = I2cDuty::ratio_2,
                                                  uint16_t rise_ns = 0) {
    return wch_i2c_v1_timing_for(Ch32vx03I2c::limits, pclk, speed, duty, rise_ns);
}

template <uint8_t n>
struct I2c : WchI2cV1<Ch32vx03I2c, n> {
    static constexpr Bus bus = i2c_bus_for(n);
    static constexpr DmaSlot dma_tx_slot = i2c_dma_tx_slot(n);
    static constexpr DmaSlot dma_rx_slot = i2c_dma_rx_slot(n);
    static constexpr uint8_t dma_tx_channel = dma_tx_slot.channel;
    static constexpr uint8_t dma_rx_channel = dma_rx_slot.channel;
};

template <uint8_t n, I2cPins pins = i2c_default_pins<n>, typename TxEngine = NoDmaEngine,
          typename RxEngine = NoDmaEngine>
using I2cHost = WchI2cV1Host<Ch32vx03I2c, n, pins, TxEngine, RxEngine>;

template <uint8_t n, I2cPins pins = i2c_default_pins<n>>
using I2cClient = WchI2cV1Client<Ch32vx03I2c, n, pins>;

static_assert(i2c_timing_for(48'000'000UL, I2cSpeed::standard_100k)->trise == 49u &&
              i2c_timing_for(48'000'000UL, I2cSpeed::fast_400k)->trise == 15u);
static_assert(i2c_timing_for(60'000'000UL, I2cSpeed::standard_100k)->trise == 61u &&
              !i2c_timing_for(72'000'000UL, I2cSpeed::standard_100k).has_value());
static_assert(i2c_pins_for(1, 0).scl == Pad{'B', 6} && i2c_pins_for(1, 0).sda == Pad{'B', 7});
static_assert(i2c_pins_for(1, 1).scl == Pad{'B', 8} && i2c_pins_for(1, 1).sda == Pad{'B', 9});
static_assert(i2c_pins_for(2, 0).scl == Pad{'B', 10} && i2c_pins_for(2, 0).sda == Pad{'B', 11});
static_assert(!i2c_pins_valid(2, I2cPins{.scl = {'B', 10}, .sda = {'B', 11}, .remap = 1}));
static_assert(!i2c_pins_valid(1, I2cPins{.scl = {'B', 6}, .sda = {'B', 6}}));

} // namespace brio
