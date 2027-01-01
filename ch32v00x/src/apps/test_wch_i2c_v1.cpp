// test_wch_i2c_v1 (ch32v00x) - the suite of the I2C of the CH32V006 and the CH32V003.
//
// The letters and what each judges are test/wch/i2c_v1_suite.hpp; the driver
// under test is brio/wch/i2c_v1.hpp through this family's table
// (brio/ch32v00x/i2c.hpp). This file states the pads, the engines and the
// vectors; the clock, the counter and the console are the family's desk
// (test/st/desk_ch32v00x.hpp).
//
// TWO WIRES, and neither to anything else:
//   PC2 (I2C1's SCL, column 0 of AFIO's table)  <->  PC3, the hand's clock
//   PC1 (I2C1's SDA)                            <->  PD0, the hand's data
// The bus of a link to another board comes off those pads. The pull-ups are the
// two hand pads' own, some 45 kOhm, and the letters run the clock as slowly as
// the block can: no resistor is wanted, and one to 3.3 V does no harm.
//
// The console is USART1 on PD5 (TX) and PD6 (RX), 115200 baud.
//
// build: boards = v006k8,v006f8,v003f4
// build: groups = a,b,c,d,e,f,g,h,i,j,k,l,mn,o,p,q,r,v,w
// build: groups.v006k8 = abcdefghi,jklmnopqrvw
// build: groups.v006f8 = abcdefghi,jklmnopqrvw
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_ch32v00x.hpp"
#include "../../../test/wch/i2c_v1_suite.hpp"
#include "ch32v00x/dma.hpp"
#include "ch32v00x/i2c.hpp"

namespace {

using namespace brio;

struct Desk : Ch32v00xDesk {
    using Chip = Ch32v00xI2c;
    using Pull = PinPull;
    static constexpr uint8_t bus = 1;
    static constexpr I2cPins pins = i2c1_default_pins;
    static constexpr Pad hand_scl{'C', 3};
    static constexpr Pad hand_sda{'D', 0};
    using Tx = DmaTxEngine<6, uint8_t>;
    using Rx = DmaRxEngine<7, uint8_t>;
    /// The first byte past the flash, where a channel's access raises the error.
    static const uint8_t* nowhere() { return reinterpret_cast<const uint8_t*>(device::flash_bytes); }
};
using Suite = WchI2cV1Suite<Desk>;

} // namespace

BRIO_CH32_VECTOR(i2c1_ev_handler) { Suite::event_isr(); }
BRIO_CH32_VECTOR(i2c1_er_handler) { Suite::error_isr(); }
BRIO_CH32_VECTOR(dma1_channel6_handler) { Suite::dma_isr(); }
BRIO_CH32_VECTOR(dma1_channel7_handler) { Suite::dma_isr(); }
BRIO_CH32_VECTOR(usart1_handler) { (void)Desk::Console::isr(); }
BRIO_CH32_VECTOR(systick_handler) { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_wch_i2c_v1 - the I2C of a CH32V00x");
    Suite::letters();
    Desk::serve();
}
