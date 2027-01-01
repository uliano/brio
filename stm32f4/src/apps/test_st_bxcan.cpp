// test_st_bxcan (stm32f4) - the suite of ST's bxCAN on an STM32F4.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/bxcan_suite.hpp; the driver under test is brio/st/bxcan.hpp
// through this family's table (brio/stm32f4/can.hpp). This file states the
// pads, the bus clock and the vectors; the clock, the counter and the
// console are the family's desk (test/st/desk_stm32f4.hpp).
//
// THE PADS, all AF9, and nothing connected to the receive ones but what is
// said here: their pull is the bus of the letters that need one. The board's
// table of wires (test/st/nets_stm32f4.hpp) keeps them bare; the two
// transmitters are the far ends of its nets `nss` and `sck`, whose other pads
// are released.
//
//   board        CAN1 RX  CAN1 TX  CAN2 RX  CAN2 TX
//   NUCLEO-F446  PB8      PB9      PB12     PB13    (DS10693 table 11)
//   F469I-DISCO  PD0      none     PB5      none    (DS11189 table 12)
//
// PD0 is the SDRAM's D2, whose controller this program never starts; PB5 is
// CN12's pin 9 there.
//
// OPTIONAL JUMPERS, on the Nucleo alone: PB8, PB9, PB12 and PB13 joined, all
// four, are a bus of two nodes with no transceiver, `bus` in the table. They
// are for this suite alone: they join the two nets, and come out after it.
// Without them the two letters that need the bus are skipped, and say so.
//
// THE BUS CLOCK is PCLK1, 45 MHz. The console is USART2 on the Nucleo and
// USART3 on the Discovery, each the ST-LINK's, 115200 baud.
//
// build: boards = f446re,f469ni
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/bxcan_suite.hpp"
#include "../../../test/st/desk_stm32f4.hpp"
#include "../../../test/st/nets_stm32f4.hpp"
#include "stm32f4/can.hpp"

namespace {

using namespace brio;

struct Desk : Stm32f4Desk {
    using Chip = Stm32f4Can;

#if defined(STM32F469xx)
    static constexpr PinSel rx = Nets::bare('D', 0, PinFunction::af9);
    static constexpr PinSel second_rx = Nets::bare('B', 5, PinFunction::af9);
    static constexpr PinSel tx{};
    static constexpr PinSel second_tx{};
    static constexpr uint32_t bus_hz = 0;
#else
    static constexpr PinSel rx = Nets::bare('B', 8, PinFunction::af9);
    static constexpr PinSel tx = Nets::far(Net::nss, PinFunction::af9);
    static constexpr PinSel second_tx = Nets::far(Net::sck, PinFunction::af9);
    /// The pads' own pull-ups are the wire's: 40 kOhm in parallel against four
    /// pads and their jumpers take a microsecond, a tenth of this bit.
    static constexpr uint32_t bus_hz = 100'000;
    static constexpr PinSel second_rx = Nets::bare('B', 12, PinFunction::af9);
#endif
    static constexpr uint32_t can_hz = Clock::pclk1_hz;

    static constexpr PinPull pull_up = PinPull::up;
    static constexpr PinPull pull_down = PinPull::down;
};

using Suite = BxcanSuite<Desk>;

} // namespace

extern "C" void CAN1_TX_IRQHandler() { Suite::on_tx(); }
extern "C" void CAN1_RX0_IRQHandler() { Suite::on_rx(0); }
extern "C" void CAN1_RX1_IRQHandler() { Suite::on_rx(1); }
extern "C" void CAN1_SCE_IRQHandler() { Suite::on_sce(); }
#if defined(STM32F469xx)
extern "C" void USART3_IRQHandler() { (void)Desk::Console::isr(); }
#else
extern "C" void USART2_IRQHandler() { (void)Desk::Console::isr(); }
#endif
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_bxcan - ST's bxCAN on an STM32F4");
    Nets::rest();
    Suite::letters();
    Desk::serve();
}
