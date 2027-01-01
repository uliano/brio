// test_st_timer_v1 (stm32f4) - the suite of ST's general timer, versions 1,
// 2 and 3, on an STM32F4: version 1.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/timer_v1_suite.hpp; the driver under test is brio/st/timer_v1.hpp
// through this family's table (brio/stm32f4/tim.hpp). This file states the
// timers' roles, the pads and the vectors; the clock, the counter and the
// console are the family's desk (test/st/desk_stm32f4.hpp).
//
// THE WIRES, three jumpers, of three, four and five pads:
//
//   PB9 - PB4 - PA15          TIM4 channel 4 to TIM3 and TIM2 channel 1
//   PB8 - PB5 - PA1 - PA8     TIM4 channel 3 and TIM1 channel 1 to TIM3 and
//                             TIM2 channel 2
//   PB7 - PB6 - PB13 - PB12 - PA5
//                             TIM4 channel 2 and TIM1 channel 1N to TIM2's
//                             ETR, TIM4 channel 1 and TIM1's break
//
// PB0, TIM3's third input, goes nowhere: letter r holds it low by a pull-down.
//
// Letters a, b, g, h, o, p, t and u need none; r needs the first two. The pads
// are the data sheet's (DS10314, the alternate function table). On a board
// whose pads reach another one, that one is held in reset while the suite
// runs.
//
// build: boards = f411ce
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_stm32f4.hpp"
#include "../../../test/st/timer_v1_suite.hpp"
#include "stm32f4/dma.hpp"
#include "stm32f4/tim.hpp"

namespace {

using namespace brio;

struct Desk : Stm32f4Desk {
    using Chip = Stm32f4Timer;

    static constexpr uint8_t source = 4;
    static constexpr uint8_t meter = 3;
    static constexpr uint8_t counter = 2;
    static constexpr uint8_t pair = 1;
    static constexpr uint8_t advanced = 1;
    static constexpr uint8_t basic = 5;    // the part has no basic timer
    static constexpr uint8_t twin_a = 1;
    static constexpr uint8_t twin_b = 10;
    static constexpr uint8_t watcher = 3;
    static constexpr uint8_t ruler = 0;

    static constexpr uint8_t wave = 3;
    static constexpr uint8_t gate = 1;
    static constexpr PinSel source_wave{'B', 9, PinFunction::af2};
    static constexpr PinSel source_wave2{'B', 8, PinFunction::af2};
    static constexpr PinSel source_gate{'B', 7, PinFunction::af2};
    static constexpr PinSel source_1{'B', 6, PinFunction::af2};
    static constexpr PinSel meter_1{'B', 4, PinFunction::af2};
    static constexpr PinSel meter_2{'B', 5, PinFunction::af2};
    static constexpr PinSel meter_3{'B', 0, PinFunction::af2};
    static constexpr PinSel counter_1{'A', 15, PinFunction::af1};
    static constexpr PinSel counter_2{'A', 1, PinFunction::af1};
    static constexpr PinSel counter_etr{'A', 5, PinFunction::af1};
    static constexpr PinSel pair_out{'A', 8, PinFunction::af1};
    static constexpr PinSel pair_out_n{'B', 13, PinFunction::af1};
    static constexpr PinSel pair_break{'B', 12, PinFunction::af1};
    static constexpr PinSel break_drive{'B', 7};
    static constexpr PinSpeed speed = PinSpeed::high;

    /// No timer of this family reads another's channel inside the chip.
    static constexpr uint8_t inner_reader = 0;
    static constexpr uint8_t inner_code = 0;
    static constexpr uint8_t inner_source = 0;
    static constexpr PinSel inner_pad = source_1;

    using Burst = DmaTxEngine<1, 2, 5, uint16_t>;
    static constexpr uint8_t burst_request = 5;   // TIM3_UP: DMA1 stream 2, channel 5 (RM0383 table 27)
    static constexpr bool may_write_reserved = true;

    static constexpr TimTrigger link(uint8_t slave, uint8_t master) {
        return tim_itr(tim_trigger_index_for(slave, master));
    }
    static constexpr uint32_t timer_hz(uint8_t n) {
        return n == 1u ? Tim<1>::clock_hz(Clock{}) : Tim<3>::clock_hz(Clock{});   // APB2's, APB1's
    }
};
static_assert(tim_trigger_index_for(Desk::meter, Desk::source) != 0xFFu &&
              tim_trigger_index_for(Desk::meter, Desk::advanced) != 0xFFu &&
              tim_trigger_index_for(Desk::advanced, Desk::source) != 0xFFu &&
              tim_trigger_index_for(Desk::source, Desk::meter) != 0xFFu &&
              tim_trigger_index_for(Desk::watcher, Desk::counter) != 0xFFu);

using Suite = TimerV1Suite<Desk>;

} // namespace

extern "C" void TIM4_IRQHandler() { Suite::isr(TIM4_IRQn); }
extern "C" void TIM1_UP_TIM10_IRQHandler() { Suite::isr(TIM1_UP_TIM10_IRQn); }
extern "C" void TIM1_CC_IRQHandler() { Suite::isr(TIM1_CC_IRQn); }
extern "C" void TIM1_TRG_COM_TIM11_IRQHandler() { Suite::isr(TIM1_TRG_COM_TIM11_IRQn); }
extern "C" void TIM1_BRK_TIM9_IRQHandler() { Suite::isr(TIM1_BRK_TIM9_IRQn); }
extern "C" void TIM5_IRQHandler() { Suite::isr(TIM5_IRQn); }
extern "C" void DMA1_Stream2_IRQHandler() { Suite::dma_isr(); }
extern "C" void USART1_IRQHandler() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_timer_v1 - ST's timer, versions 1 to 3, on an STM32F4");
    Suite::letters();
    Desk::serve();
}
