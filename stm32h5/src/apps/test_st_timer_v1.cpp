// test_st_timer_v1 (stm32h5) - the suite of ST's general timer, versions 1,
// 2 and 3, on an STM32H5: version 2.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/timer_v1_suite.hpp; the driver under test is brio/st/timer_v1.hpp
// through this family's table (brio/stm32h5/tim.hpp). This file states the
// timers' roles, the pads and the vectors; the clock, the counter and the
// console are the family's desk (test/st/desk_stm32h5.hpp).
//
// THE WIRES are three nets of the board's table (test/st/nets_stm32h5.hpp),
// `rx_tx`, `tx_rx` and `cts_rts`:
//
//   PA3 - PC6   TIM2 channel 4 to TIM3 and TIM8 channel 1
//   PA2 - PC7   TIM2 channel 3 and TIM15 channel 1 to TIM3 and TIM8 channel 2
//   PA1 - PA0   TIM2 channel 2 and TIM15 channel 1N to TIM8's ETR, TIM2
//               channel 1 and TIM15's break
//
// PB0, TIM3's third input, goes nowhere: letter r holds it low by a pull-down.
//
// Letters a, b, g, h, o, p, q, t and u need none; r needs the first two, for
// its second half. The pads are the data sheet's (DS14258, the alternate
// function tables).
//
// build: boards = h562rg,h562vg
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_stm32h5.hpp"
#include "../../../test/st/nets_stm32h5.hpp"
#include "../../../test/st/timer_v1_suite.hpp"
#include "stm32h5/dma.hpp"
#include "stm32h5/tim.hpp"

namespace {

using namespace brio;

struct Desk : Stm32h5Desk {
    using Chip = Stm32h5Timer;

    static constexpr uint8_t source = 2;
    static constexpr uint8_t meter = 3;
    static constexpr uint8_t counter = 8;
    static constexpr uint8_t pair = 15;
    static constexpr uint8_t advanced = 1;
    static constexpr uint8_t basic = 6;
    static constexpr uint8_t twin_a = 0;    // no two timers of this family share a line
    static constexpr uint8_t twin_b = 0;
    static constexpr uint8_t watcher = 3;
    static constexpr uint8_t ruler = 0;

    static constexpr uint8_t wave = 3;
    static constexpr uint8_t gate = 1;
    static constexpr PinSel source_wave = Nets::near(Net::rx_tx, PinFunction::af1);
    static constexpr PinSel source_wave2 = Nets::near(Net::tx_rx, PinFunction::af1);
    static constexpr PinSel source_gate = Nets::far(Net::cts_rts, PinFunction::af1);
    static constexpr PinSel source_1 = Nets::near(Net::cts_rts, PinFunction::af1);
    static constexpr PinSel meter_1 = Nets::far(Net::rx_tx, PinFunction::af2);
    static constexpr PinSel meter_2 = Nets::far(Net::tx_rx, PinFunction::af2);
    static constexpr PinSel meter_3 = Nets::bare('B', 0, PinFunction::af2);
    static constexpr PinSel counter_1 = Nets::far(Net::rx_tx, PinFunction::af3);
    static constexpr PinSel counter_2 = Nets::far(Net::tx_rx, PinFunction::af3);
    static constexpr PinSel counter_etr = Nets::near(Net::cts_rts, PinFunction::af3);
    static constexpr PinSel pair_out = Nets::near(Net::tx_rx, PinFunction::af4);
    static constexpr PinSel pair_out_n = Nets::far(Net::cts_rts, PinFunction::af4);
    static constexpr PinSel pair_break = Nets::near(Net::cts_rts, PinFunction::af4);
    static constexpr PinSel break_drive = Nets::far(Net::cts_rts);
    static constexpr PinSpeed speed = PinSpeed::high;

    /// TIM15's TI1 reads TIM2's channel 1 inside the chip.
    static constexpr uint8_t inner_reader = 15;
    static constexpr uint8_t inner_code = TimInput::tim15_tim2_ch1;
    static constexpr uint8_t inner_source = 0;
    static constexpr PinSel inner_pad = source_1;

    using Burst = DmaTxEngine<1, 0, uint16_t>;
    static constexpr uint8_t burst_request = 81;   // tim3_upd_dma (RM0481 table 142, GPDMA1's requests)
    static constexpr bool may_write_reserved = true;

    static constexpr TimTrigger link(uint8_t slave, uint8_t master) {
        return static_cast<TimTrigger>(tim_trigger_index_for(slave, master));
    }
    static constexpr uint32_t timer_hz(uint8_t) { return Clock::hz; }
};
static_assert(tim_trigger_index_for(Desk::meter, Desk::source) != 0xFFu &&
              tim_trigger_index_for(Desk::meter, Desk::advanced) != 0xFFu &&
              tim_trigger_index_for(Desk::advanced, Desk::source) != 0xFFu &&
              tim_trigger_index_for(Desk::source, Desk::meter) != 0xFFu &&
              tim_trigger_index_for(Desk::watcher, Desk::counter) != 0xFFu);

using Suite = TimerV1Suite<Desk>;

} // namespace

extern "C" void TIM2_IRQHandler() { Suite::isr(TIM2_IRQn); }
extern "C" void TIM1_UP_IRQHandler() { Suite::isr(TIM1_UP_IRQn); }
extern "C" void TIM1_CC_IRQHandler() { Suite::isr(TIM1_CC_IRQn); }
extern "C" void TIM1_TRG_COM_IRQHandler() { Suite::isr(TIM1_TRG_COM_IRQn); }
extern "C" void TIM1_BRK_IRQHandler() { Suite::isr(TIM1_BRK_IRQn); }
extern "C" void TIM6_IRQHandler() { Suite::isr(TIM6_IRQn); }
extern "C" void GPDMA1_Channel0_IRQHandler() { Suite::dma_isr(); }
extern "C" void USART1_IRQHandler() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_timer_v1 - ST's timer, versions 1 to 3, on an STM32H5");
    Nets::rest();
    Suite::letters();
    Desk::serve();
}
