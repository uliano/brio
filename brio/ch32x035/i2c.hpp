/*
 * i2c.hpp (ch32x035)
 *
 * The I2C of the CH32X035 and the CH32X033 (CH32X035RM ch. 15). The block is
 * version 1 of WCH's design and its driver is brio/wch/i2c_v1.hpp: read its
 * opening comment for the types, the smallest use and every rule of calling.
 * This file states what the CH32X035 decides around the block and gives the
 * driver's types the names a program uses:
 *
 *   I2c<1>        the resource
 *   I2cHost<...>  the host: I2c<1>, its pads, two optional DMA engines
 *                 (ch32x035/dma.hpp), and where its event vector's body lives
 *   I2cClient<..> the target
 *   I2cPins       the two pads, one column of the AFIO (ch32x035/afio.hpp):
 *                 i2c1_pins_for(code), i2c1_default_pins the part's first
 *
 * The family's facts (docs/ch32x035/i2c.md has them with their measurements, all
 * made on the CH32X035F8U6):
 *
 *  - One instance, on PB1, clocked at HCLK. FREQ takes 4 to 60 MHz (15.9.2), so
 *    a rate under 4 MHz makes no speed. No rise-time register. Of the SMBus bits
 *    ENARP alone, a verb with nothing behind it.
 *  - THE BLOCK MAY NOT BE THERE. The datasheet (V1.7, table 2-1's note 3 and
 *    1.4.16) withdraws the I2C from the lots with a 0 in the penultimate 5 digits
 *    of the lot number, and no register names a die's lot. So I2c<1>::present()
 *    and both init()s ask the block to hold a value.
 *  - A PAD IS OPEN DRAIN UNDER I2C1'S FUNCTION ALONE (8.2.8, table 8-5): the port
 *    has no open drain, so unstick() pulls a line low by making it an output and
 *    lets it go by making it an input. The wire's pull-ups are outside the chip.
 *  - The six columns are PA10/PA11, PA13/PA14, the USB's PC16/PC17 both ways round
 *    and the debug port's PC18/PC19 both ways round. One whose pads the package
 *    does not bring out, or joins with another pad, does not compile; one on the
 *    debug port's pads is refused by init() while the probe has them, and one on
 *    PC16/PC17 while the USB transceiver has them (AFIO_CTLR's USB_IOEN, 8.3.2.4).
 *  - On PC17 the pull-up cannot go to the supply: that pad high at power-up is
 *    WCH's boot loader. It hangs from a pad the program drives high.
 *  - I2C1 transmits on DMA channel 6 and receives on channel 7, which are USART2's
 *    two as well: one owner a channel (docs/design/dma.md).
 */

#pragma once

#include <stdint.h>

#include <optional>
#include <type_traits>

#include "ch32x035/afio.hpp"
#include "ch32x035/chip.hpp"
#include "ch32x035/clock.hpp"
#include "ch32x035/device.hpp"
#include "ch32x035/dma_engine.hpp"
#include "ch32x035/pfic.hpp"
#include "ch32x035/pin.hpp"
#include "wch/i2c_names.hpp"

namespace brio {

/// The base address of an instance, 0 for one the family has not.
constexpr uint32_t i2c_base_for(uint8_t instance) { return instance == 1 ? pb1_base + 0x5400 : 0; }

/// The bus clocks FREQ may state (15.9.2).
inline constexpr uint32_t i2c_min_hz = 4'000'000UL;
inline constexpr uint32_t i2c_max_hz = 60'000'000UL;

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

/// Are they a bus on this part: a whole column of the field, both pads brought out
/// alone on their package pins. The datasheet's notes 4 to 7 forbid a pad that
/// shares its pin as an output, and an I2C pad is one.
constexpr bool i2c_pins_valid(const I2cPins& p) {
    return p.scl.valid() && p.sda.valid() && !(p.scl == p.sda) && p.remap < afio_i2c1_codes &&
           afio_i2c1_pads(p.remap).scl == p.scl && afio_i2c1_pads(p.remap).sda == p.sda && pad_can_drive(p.scl) &&
           pad_can_drive(p.sda);
}

/// Does the column put a line on the debug port's pads?
constexpr bool i2c_pins_on_debug_port(const I2cPins& p) {
    const Pad dio{debug_swdio_port, debug_swdio_pin};
    const Pad clk{debug_swclk_port, debug_swclk_pin};
    return p.scl == dio || p.scl == clk || p.sda == dio || p.sda == clk;
}

/// Does it use the USB's PC16 and PC17?
constexpr bool i2c_pins_on_usb_pads(const I2cPins& p) {
    const auto usb = [](Pad x) { return x.port == 'C' && (x.pin == 16u || x.pin == 17u); };
    return usb(p.scl) || usb(p.sda);
}

/// The lowest code that is a bus on this part off the debug port, or, on a part
/// with none, the lowest that is a bus at all.
constexpr uint8_t i2c1_first_column() {
    for (uint8_t c = 0; c < afio_i2c1_codes; ++c) {
        if (i2c_pins_valid(i2c1_pins_for(c)) && !i2c_pins_on_debug_port(i2c1_pins_for(c))) {
            return c;
        }
    }
    for (uint8_t c = 0; c < afio_i2c1_codes; ++c) {
        if (i2c_pins_valid(i2c1_pins_for(c))) {
            return c;
        }
    }
    return 0;
}
inline constexpr I2cPins i2c1_default_pins = i2c1_pins_for(i2c1_first_column());

/// May the column be taken now: neither the probe nor the USB transceiver has it.
template <I2cPins pins>
bool i2c_column_free() {
    if constexpr (i2c_pins_on_debug_port(pins)) {
        if (Afio::debug_port_enabled()) {
            return false;
        }
    }
    if constexpr (i2c_pins_on_usb_pads(pins)) {
        if (Afio::usb_pads_taken()) {
            return false;
        }
    }
    return true;
}

/// The CH32X035's instance of the block (WchI2cV1Chip).
struct Ch32x035I2c : Ch32x035Chip {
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
            Rcc::enable(Bus::pb1, rcc_pb1_i2c1);
        } else {
            Rcc::disable(Bus::pb1, rcc_pb1_i2c1);
        }
    }
    template <uint8_t n>
    [[gnu::always_inline]] static bool bus_clock() {
        return Rcc::enabled(Bus::pb1, rcc_pb1_i2c1);
    }
    template <uint8_t n>
    static void reset() {
        (void)Rcc::reset(Bus::pb1, rcc_pb1_i2c1);
    }
    /// Every bus of this series runs at HCLK.
    template <uint8_t n>
    static constexpr uint32_t bus_hz_at(uint32_t hclk) {
        return hclk;
    }

    template <uint8_t n>
    static bool route(uint8_t column) {
        return Afio::remap(Remap::i2c1, column);
    }
    template <uint8_t n>
    static constexpr bool pins_valid(const I2cPins& p) {
        return i2c_pins_valid(p);
    }
    template <I2cPins pins>
    static bool column_free() {
        return i2c_column_free<pins>();
    }
    template <brio::Pad sel>
    static void drive() {
        Pad<sel>::function();
    }
    template <brio::Pad sel>
    static void let_go() {
        (void)Pad<sel>::input();
    }
    template <brio::Pad sel>
    static void pull_low() {
        Pad<sel>::output(false);
    }

    static constexpr WchI2cV1Limits limits{.min_hz = i2c_min_hz, .max_hz = i2c_max_hz, .rise_time = false};
    static constexpr bool has_smbus = false;
    static constexpr bool has_arp = true;
    static constexpr bool may_be_absent = true;
    static constexpr bool refuses_rate = false;
    [[gnu::always_inline]] static uint32_t cycles() { return stk()->CNTL; }

    /// CH32X035RM figure 9-1.
    template <uint8_t n>
    static constexpr uint8_t dma_tx_channel() {
        return dma_request_channel(DmaRequest::i2c1_tx);
    }
    template <uint8_t n>
    static constexpr uint8_t dma_rx_channel() {
        return dma_request_channel(DmaRequest::i2c1_rx);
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

static_assert(WchI2cV1Chip<Ch32x035I2c>);

/// The registers for a speed over a bus clock, or nothing where 15.9.2 allows none.
constexpr std::optional<I2cTiming> i2c_timing_for(uint32_t pclk, I2cSpeed speed, I2cDuty duty = I2cDuty::ratio_2) {
    return wch_i2c_v1_timing_for(Ch32x035I2c::limits, pclk, speed, duty);
}

template <uint8_t n>
struct I2c : WchI2cV1<Ch32x035I2c, n> {
    static constexpr uint8_t dma_tx_channel = Ch32x035I2c::dma_tx_channel<n>();
    static constexpr uint8_t dma_rx_channel = Ch32x035I2c::dma_rx_channel<n>();
};

template <uint8_t n, I2cPins pins = i2c1_default_pins, typename TxEngine = NoDmaEngine,
          typename RxEngine = NoDmaEngine, typename Placement = InFlash>
using I2cHost = WchI2cV1Host<Ch32x035I2c, n, pins, TxEngine, RxEngine, Placement>;

template <uint8_t n, I2cPins pins = i2c1_default_pins>
using I2cClient = WchI2cV1Client<Ch32x035I2c, n, pins>;

static_assert(i2c_timing_for(48'000'000UL, I2cSpeed::standard_100k)->ckcfgr == 240u &&
              i2c_timing_for(48'000'000UL, I2cSpeed::standard_100k)->freq_mhz == 48u);
static_assert(i2c_timing_for(4'000'000UL, I2cSpeed::standard_100k)->ckcfgr == 20u &&
              !i2c_timing_for(3'000'000UL, I2cSpeed::standard_100k).has_value());
static_assert(i2c1_pins_for(2).scl == Pad{'C', 16} && i2c1_pins_for(2).sda == Pad{'C', 17});
static_assert(i2c1_pins_for(4).scl == Pad{'C', 17} && i2c1_pins_for(6).sda == Pad{'C', 16});
static_assert(i2c1_pins_for(3).scl == Pad{'C', 19} && i2c1_pins_for(7).scl == Pad{'C', 18});
static_assert(i2c_pins_on_debug_port(i2c1_pins_for(3)) && i2c_pins_on_debug_port(i2c1_pins_for(5)));
static_assert(!i2c_pins_on_debug_port(i2c1_pins_for(2)) && i2c_pins_on_usb_pads(i2c1_pins_for(4)));
static_assert(!i2c_pins_valid(I2cPins{.scl = {'C', 16}, .sda = {'C', 16}, .remap = 2}));
static_assert(!i2c_pins_valid(I2cPins{.scl = {'C', 17}, .sda = {'C', 16}, .remap = 2}));

} // namespace brio
