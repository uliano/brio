// test_wch_i2c_v1 (ch32vx03) - the suite of the I2C of the CH32V203 and the CH32V303.
//
// The letters and what each judges are test/wch/i2c_v1_suite.hpp; the driver
// under test is brio/wch/i2c_v1.hpp through this family's table
// (brio/ch32vx03/i2c.hpp). This file states the clock, the pads, the engines and
// the vectors; the counter and the console are the family's desk
// (test/st/desk_ch32vx03.hpp).
//
// TWO WIRES, each with a resistor to 3.3 V, 2.2 kOhm, which the letters at 400 kHz
// need, and neither to anything else:
//   PB6 (I2C1's SCL, column 0)  <->  PB10, the hand's clock and I2C2's SCL
//   PB7 (I2C1's SDA)            <->  PB11, the hand's data and I2C2's SDA
// A part with one I2C has the hand alone on PB10 and PB11, and not the letters that
// want the second instance.
//
// THE CLOCK IS 96 MHz, where the other suites of these chips run at 144: FREQ
// holds 60 MHz at most (RM 19.12.2), and PB1 is 48 MHz here.
//
// The console is USART1 on PA9 (TX) and PA10 (RX), 115200 baud.
//
// build: boards = v203c6,v203c8,v303cb,v303vc
// build: groups = abcdefgh,ijklmno,pqrstuvw
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_ch32vx03.hpp"
#include "../../../test/wch/i2c_v1_suite.hpp"
#include "ch32vx03/dma.hpp"
#include "ch32vx03/i2c.hpp"

namespace {

using namespace brio;

struct Parts : Ch32vx03DeskParts {
    using Clock = brio::Clock<ClockSource::pll, 96'000'000>;
};
struct OneBus : StDesk<Parts> {
    using Chip = Ch32vx03I2c;
    using Pull = PinPull;
    static constexpr uint8_t bus = 1;
    static constexpr I2cPins pins = i2c_default_pins<1>;
    static constexpr Pad hand_scl{'B', 10};
    static constexpr Pad hand_sda{'B', 11};
    using Tx = DmaTxEngine<1, 6, uint8_t>;
    using Rx = DmaRxEngine<1, 7, uint8_t>;
    /// The top of the SRAM's region, where a channel's access raises the error.
    static const uint8_t* nowhere() { return reinterpret_cast<const uint8_t*>(0x2FFF'F000u); }
    /// The end of the flash's first 64 KB, read alone: no letter writes there.
    static const uint8_t* across() { return reinterpret_cast<const uint8_t*>(0x0801'0000u); }
};
struct TwoBuses : OneBus {
    static constexpr uint8_t other = 2;
    static constexpr I2cPins other_pins = i2c_default_pins<2>;
};
using Desk = std::conditional_t<(device::i2c_count > 1u), TwoBuses, OneBus>;
using Suite = WchI2cV1Suite<Desk>;

} // namespace

// Which body runs is a pointer's to say, so what it reaches cannot be read in
// the image: on the CH32V303 the entry saves the float registers.
BRIO_CH32_VECTOR_FLOAT(i2c1_ev_handler) { Suite::event_isr(); }
BRIO_CH32_VECTOR_FLOAT(i2c1_er_handler) { Suite::error_isr(); }
BRIO_CH32_VECTOR_FLOAT(i2c2_ev_handler) { Suite::other_event_isr(); }
BRIO_CH32_VECTOR_FLOAT(i2c2_er_handler) { Suite::other_error_isr(); }
BRIO_CH32_VECTOR(dma1_channel6_handler) { Suite::dma_isr(); }
BRIO_CH32_VECTOR(dma1_channel7_handler) { Suite::dma_isr(); }
BRIO_CH32_VECTOR(usart1_handler) { (void)Desk::Console::isr(); }
BRIO_CH32_VECTOR(systick_handler) { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_wch_i2c_v1 - the I2C of a CH32V203 or CH32V303");
    Suite::letters();
    Desk::serve();
}
