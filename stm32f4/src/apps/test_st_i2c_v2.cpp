// test_st_i2c_v2 (stm32f4) - the suite of ST's I2C, version 2, on an STM32F446.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/i2c_v2_suite.hpp; the driver under test is brio/st/i2c_v2.hpp
// through this family's table (brio/stm32f4/fmpi2c.hpp). This file states the
// pads, the two DMA streams and the vectors; the clock, the counter and the
// console are the family's desk (test/st/desk_stm32f4.hpp).
//
// The chip has one instance of the block, the FMPI2C1, so the other end of the
// bus is a hand: two pads the suite drives as open-drain outputs. The letters
// that need two blocks say that they are skipped.
//
// THE WIRES are the nets `scl` and `sda` of the board's table
// (test/st/nets_stm32f4.hpp). Each has a third pad, the far end of the suite
// of the I2C version 1, released here:
//
//   signal   FMPI2C1   the hand   released
//   SCL      PC6       PB6        PB10
//   SDA      PC7       PB7        PC12
//
// The pads' own pull-ups, some 40 kOhm at each end, are enough, and slow: an
// edge of a wire of 60 pF rises in a microsecond, one of 130 pF in two and a
// half,
// so the suite runs at 100 kHz, says that it skips the faster speeds, and the
// setup states a rise of 3 us (`bus`), where the standard's own limit is 1 us.
// On a bus with resistors of its own `fastest` may name a faster speed, and
// `bus` goes.
// The console is USART2 on PA2 (TX) and PA3 (RX), 115200 baud.
//
// build: boards = f446re
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_stm32f4.hpp"
#include "../../../test/st/i2c_v2_suite.hpp"
#include "../../../test/st/nets_stm32f4.hpp"
#include "stm32f4/dma.hpp"
#include "stm32f4/fmpi2c.hpp"

namespace {

using namespace brio;

struct Desk : Stm32f4Desk {
    using Chip = Stm32f4FmpI2c;

    static constexpr uint8_t host = 1;
    static constexpr uint8_t client = 1;
    static constexpr FmpI2cPins host_pins{.scl = Nets::third(Net::scl, PinFunction::af4),
                                          .sda = Nets::third(Net::sda, PinFunction::af4)};
    static constexpr FmpI2cPins client_pins = host_pins;
    static constexpr FmpI2cPins hand{.scl = Nets::near(Net::scl), .sda = Nets::near(Net::sda)};
    static constexpr StI2cSetup<Chip> setup{.kernel = FmpI2cClock::hsi,
                                            .internal_pull_up = true,
                                            .bus = StI2cBusTiming{3000, 300, 250, 0}};
    static constexpr StI2cSpeed fastest = StI2cSpeed::standard_100k;

    using HostTx = DmaTxEngine<1, 5, 2>;
    using HostRx = DmaRxEngine<1, 2, 2>;

    /// A reserved address (RM0390 2.2.2) for a destination. No source: the host
    /// itself reads a write's first byte, and what the core reads by the byte
    /// in the memories the streams read too.
    static const uint8_t* nowhere(bool source) {
        return source ? nullptr : reinterpret_cast<const uint8_t*>(0x1000'0000u);
    }
};

using Suite = I2cV2Suite<Desk>;

} // namespace

extern "C" void FMPI2C1_EV_IRQHandler() { Suite::host_isr(); }
extern "C" void FMPI2C1_ER_IRQHandler() { Suite::host_error_isr(); }
extern "C" void DMA1_Stream2_IRQHandler() { Suite::dma_isr(); }
extern "C" void DMA1_Stream5_IRQHandler() { Suite::dma_isr(); }
extern "C" void USART2_IRQHandler() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_i2c_v2 - ST's I2C, version 2, on an STM32F446");
    Nets::rest();
    Suite::letters();
    Desk::serve();
}
