// test_wch_i2c_v1 (ch32x035) - the suite of the I2C of the CH32X035 and the CH32X033.
//
// The letters and what each judges are test/wch/i2c_v1_suite.hpp; the driver
// under test is brio/wch/i2c_v1.hpp through this family's table
// (brio/ch32x035/i2c.hpp). This file states the pads, the engines and the
// vectors; the clock, the counter and the console are the family's desk
// (test/st/desk_ch32x035.hpp).
//
// TWO WIRES, and neither to another board:
//   PC16 (I2C1's SCL, AFIO's code 010)  <->  PA0, the hand's clock
//   PC17 (I2C1's SDA)                   <->  PA1, the hand's data
// THE PULL-UPS are the hand pads' own, some 45 kOhm. PC17 is this chip's boot pin: a
// high level on it at power-up enters WCH's loader, so no resistor goes from it to
// 3.3 V. Resistors from the two wires to PB3, where a board has them
// (docs/boards/weact-ch32x035f8.md), may stay: this image drives PB3 high, without
// which the pair of them would join the two wires to each other.
//
// Some lots of these chips have no I2C at all. Letter a says so, and every other
// letter then fails.
//
// The console is USART2 on PA2 (TX) and PA3 (RX), 115200 baud.
//
// build: boards = x035f8
// build: groups = abcdefghi,jklmnopqrvw
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_ch32x035.hpp"
#include "../../../test/wch/i2c_v1_suite.hpp"
#include "ch32x035/dma.hpp"
#include "ch32x035/i2c.hpp"

namespace {

using namespace brio;

struct Desk : Ch32x035Desk {
    using Chip = Ch32x035I2c;
    using Pull = PinPull;
    static constexpr uint8_t bus = 1;
    static constexpr I2cPins pins = i2c1_pins_for(2);
    static constexpr Pad hand_scl{'A', 0};
    static constexpr Pad hand_sda{'A', 1};
    using Tx = DmaTxEngine<6, uint8_t>;
    using Rx = DmaRxEngine<7, uint8_t>;
    /// The first byte past the flash, where a channel's access raises the error.
    static const uint8_t* nowhere() { return reinterpret_cast<const uint8_t*>(device::flash_bytes); }
};
using Suite = WchI2cV1Suite<Desk>;
using PullUpRail = Pin<'B', 3>;

} // namespace

BRIO_CH32_VECTOR(i2c1_ev_handler) { Suite::event_isr(); }
BRIO_CH32_VECTOR(i2c1_er_handler) { Suite::error_isr(); }
BRIO_CH32_VECTOR(dma1_channel6_handler) { Suite::dma_isr(); }
BRIO_CH32_VECTOR(dma1_channel7_handler) { Suite::dma_isr(); }
BRIO_CH32_VECTOR(usart2_handler) { (void)Desk::Console::isr(); }
BRIO_CH32_VECTOR(systick_handler) { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_wch_i2c_v1 - the I2C of a CH32X035");
    PullUpRail::output(true);
    Suite::letters();
    Desk::serve();
}
