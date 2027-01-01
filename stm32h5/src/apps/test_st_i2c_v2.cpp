// test_st_i2c_v2 (stm32h5) - the suite of ST's I2C, version 3, on an STM32H5.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/i2c_v2_suite.hpp; the driver under test is brio/st/i2c_v2.hpp
// through this family's table (brio/stm32h5/i2c.hpp). This file states the
// pads, the two DMA channels and the vectors; the clock, the counter and the
// console are the family's desk (test/st/desk_stm32h5.hpp).
//
// THE WIRES are the nets `scl` and `sda` of the board's table
// (test/st/nets_stm32h5.hpp). I2C1 is the host and I2C2 the client:
//
//   signal   I2C1   I2C2
//   SCL      PB6    PB10
//   SDA      PB7    PB12
//
// The pads' own pull-ups, some 40 kOhm at each end, are enough, and slow: an
// edge of a wire of 60 pF rises in a microsecond, one of 130 pF in two and a
// half,
// so the suite runs at 100 kHz, says that it skips the faster speeds, and the
// setup states a rise of 3 us (`bus`), where the standard's own limit is 1 us.
// On a bus with resistors of its own `fastest` may name a faster speed, and
// `bus` goes.
// The console is the board's (boards/<type>/board.hpp). PB12 is also the far
// end of the net `nss`: PA15 is released here, and its capacitance is the
// wire's.
//
// THE COPIES of letter r run on three channels of the host's own controller, at
// the level that is served before every other (RM0481 16.4.11); the host's two
// are of the class below, and wait while three such copies run. Each time one
// of the three ends its block two are left, beside which the host's channel
// was never late, so a wait lasts a block of 2 Kbytes at most. A fourth would
// close that gap: while four run the host's channel may wait as long as they do.
//
// build: boards = h562rg,h562vg,h523ce
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_stm32h5.hpp"
#include "../../../test/st/i2c_v2_suite.hpp"
#include "../../../test/st/nets_stm32h5.hpp"
#include "copy_load_h5.hpp"
#include "stm32h5/dma.hpp"
#include "stm32h5/i2c.hpp"

namespace {

using namespace brio;

struct Ruler {
    static uint32_t now() { return CycleCounter::now(); }
    static constexpr uint32_t hz() { return Stm32h5DeskParts::Clock::hz; }
};
template <uint8_t n, uint8_t ch>
using Load = h5load::Load<Ruler, n, ch>;
using Copies = h5load::LoadSet<Load<1, 2>, Load<1, 3>, Load<1, 4>>;

struct Desk : Stm32h5Desk {
    using Chip = Stm32h5I2c;

    static constexpr uint8_t host = 1;
    static constexpr uint8_t client = 2;
    static constexpr I2cPins host_pins{.scl = Nets::near(Net::scl, PinFunction::af4),
                                       .sda = Nets::near(Net::sda, PinFunction::af4)};
    static constexpr I2cPins client_pins{.scl = Nets::far(Net::scl, PinFunction::af4),
                                         .sda = Nets::far(Net::sda, PinFunction::af4)};
    static constexpr I2cSetup setup{.kernel = I2cClock::hsi,
                                    .internal_pull_up = true,
                                    .bus = StI2cBusTiming{3000, 300, 250, 0}};
    static constexpr StI2cSpeed fastest = StI2cSpeed::standard_100k;

    using HostTx = DmaTxEngine<1, 0>;
    using HostRx = DmaRxEngine<1, 1>;

    /// The interrupt priorities of the core's NVIC, which it reads by the byte
    /// and no master port of the GPDMA reaches (RM0481 16.4.17).
    static const uint8_t* nowhere(bool) { return reinterpret_cast<const uint8_t*>(0xE000'E400u); }

    /// Every wait of a letter feeds the copies while they run.
    static void idle() {
        if (copying) {
            Copies::pump();
        }
    }
    static void others(bool on) {
        if (on) {
            Copies::arm(DmaPriority::high);
            Copies::prime();
        }
        copying = on;
    }
    static bool others_right() { return Copies::settle_and_check() && Copies::blocks() >= Copies::count; }
    static inline bool copying = false;
};

using Suite = I2cV2Suite<Desk>;

} // namespace

extern "C" void I2C1_EV_IRQHandler() { Suite::host_isr(); }
extern "C" void I2C1_ER_IRQHandler() { Suite::host_error_isr(); }
extern "C" void I2C2_EV_IRQHandler() { Suite::client_isr(); }
extern "C" void I2C2_ER_IRQHandler() { Suite::client_error_isr(); }
extern "C" void GPDMA1_Channel0_IRQHandler() { Suite::dma_isr(); }
extern "C" void GPDMA1_Channel1_IRQHandler() { Suite::dma_isr(); }
extern "C" void USART1_IRQHandler() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_i2c_v2 - ST's I2C, version 3, on an STM32H5");
    Nets::rest();
    Suite::letters();
    Desk::serve();
}
