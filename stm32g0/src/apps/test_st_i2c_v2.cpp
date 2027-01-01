// test_st_i2c_v2 (stm32g0) - the suite of ST's I2C, version 2, on an STM32G0.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/i2c_v2_suite.hpp; the driver under test is brio/st/i2c_v2.hpp
// through this family's table (brio/stm32g0/i2c.hpp). This file states the
// pads, the two DMA channels and the vectors; the clock, the counter and the
// console are the family's desk (test/st/desk_stm32g0.hpp).
//
// THE WIRES are the nets `scl` and `sda` of the board's table
// (test/st/nets_stm32g0.hpp). I2C1 is the host and I2C2 the client:
//
//   signal   I2C1   I2C2, on the STM32G0B1   on the STM32G071
//   SCL      PB8    PA9                      PB10
//   SDA      PB9    PA10                     PB11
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
// THE COPIES of letter r run on channels 4 and 5 of DMA1, at the level above
// the host's.
//
// build: boards = g0b1cb,g0b1re,g071rb
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/bdma_copies.hpp"
#include "../../../test/st/desk_stm32g0.hpp"
#include "../../../test/st/i2c_v2_suite.hpp"
#include "../../../test/st/nets_stm32g0.hpp"
#include "stm32g0/dma.hpp"
#include "stm32g0/i2c.hpp"

extern "C" uint8_t __stack_top[];   // the first address past the SRAM (ld/)

namespace {

using namespace brio;

using Copies = BdmaCopies<DmaCopyEngine<1, 4>, DmaCopyEngine<1, 5>>;

struct Desk : Stm32g0Desk {
    using Chip = Stm32g0I2c;

    static constexpr uint8_t host = 1;
    static constexpr uint8_t client = 2;
    static constexpr I2cPins host_pins{.scl = Nets::near(Net::scl, PinFunction::af6),
                                       .sda = Nets::near(Net::sda, PinFunction::af6)};
    /// I2C2 is function 8 on port A and 6 on port B.
    static constexpr PinFunction i2c2 = Nets::far(Net::scl).port == 'A' ? PinFunction::af8 : PinFunction::af6;
    static constexpr I2cPins client_pins{.scl = Nets::far(Net::scl, i2c2), .sda = Nets::far(Net::sda, i2c2)};
    static constexpr I2cSetup setup{.kernel = I2cClock::hsi16,
                                    .internal_pull_up = true,
                                    .bus = StI2cBusTiming{3000, 300, 250, 0}};
    static constexpr StI2cSpeed fastest = StI2cSpeed::standard_100k;

    using HostTx = DmaTxEngine<1, 1>;
    using HostRx = DmaRxEngine<1, 2>;

    /// The last byte of the SRAM: the core reads it, and the next address is
    /// reserved, which the DMA answers with a transfer error (RM0444 10.4.7). The
    /// engines' destination is a reserved address.
    static const uint8_t* nowhere(bool source) {
        return reinterpret_cast<const uint8_t*>(source ? reinterpret_cast<uintptr_t>(__stack_top) - 1u : 0x3000'0000u);
    }

    static void idle() { Copies::feed(); }
    static void others(bool on) { Copies::run(on, DmaPriority::very_high, DmaIrq::error_only); }
    static bool others_right() { return Copies::right(); }
};

using Suite = I2cV2Suite<Desk>;

} // namespace

extern "C" void I2C1_IRQHandler() { Suite::host_isr(); }
extern "C" void BRIO_STM32G0_I2C2_HANDLER() { Suite::client_isr(); }
extern "C" void DMA1_Channel1_IRQHandler() { Suite::dma_isr(); }
extern "C" void DMA1_Channel2_3_IRQHandler() { Suite::dma_isr(); }
extern "C" void BRIO_STM32G0_DMA1_CH4_UP_HANDLER() { Copies::isr(); }
extern "C" void BRIO_STM32G0_USART2_HANDLER() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_i2c_v2 - ST's I2C, version 2, on an STM32G0");
    Nets::rest();
    Suite::letters();
    Desk::serve();
}
