// test_st_timer_v1 (stm32f4) - the suite of ST's general timer, versions 1,
// 2 and 3, on an STM32F4: version 1.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/timer_v1_suite.hpp; the driver under test is brio/st/timer_v1.hpp
// through this family's table (brio/stm32f4/tim.hpp). This file states the
// timers' roles, the pads and the vectors; the clock, the counter and the
// console are the family's desk (test/st/desk_stm32f4.hpp).
//
// THE WIRES are the nets `miso`, `mosi` and `cts_rts` of the board's table
// (test/st/nets_stm32f4.hpp); what is not named here is released:
//
//   PB4 - PA5                 TIM3 channel 1 to TIM2 channel 1
//   PB5 - PA8 - PA1           TIM3 channel 2 and TIM1 channel 1 to TIM2
//                             channel 2
//   PB1 - PA7 - PA6 - PA15    TIM3 channel 4 and TIM1 channel 1N to TIM2's
//                             ETR, and, both PA6, TIM3 channel 1 and TIM1's
//                             break
//
// PA2, TIM2's third input, is the one pad of the net `tx_rx`: letter r holds it
// low by a pull-down, and nothing may drive it.
//
// Letters a, b, g, h, o, p, t and u need none; r needs the first two. The pads
// are the data sheet's (DS10314, the alternate function table).
//
// build: boards = f411ce
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_stm32f4.hpp"
#include "../../../test/st/nets_stm32f4.hpp"
#include "../../../test/st/timer_v1_suite.hpp"
#include "stm32f4/dma.hpp"
#include "stm32f4/tim.hpp"

namespace {

using namespace brio;

struct Desk : Stm32f4Desk {
    using Chip = Stm32f4Timer;

    static constexpr uint8_t source = 3;
    static constexpr uint8_t meter = 2;
    static constexpr uint8_t counter = 2;
    static constexpr uint8_t pair = 1;
    static constexpr uint8_t advanced = 1;
    static constexpr uint8_t basic = 5;    // the part has no basic timer
    static constexpr uint8_t twin_a = 1;
    static constexpr uint8_t twin_b = 10;
    static constexpr uint8_t watcher = 4;
    static constexpr uint8_t ruler = 0;

    static constexpr uint8_t wave = 0;
    static constexpr uint8_t gate = 3;
    static constexpr PinSel source_wave = Nets::near(Net::miso, PinFunction::af2);
    static constexpr PinSel source_wave2 = Nets::near(Net::mosi, PinFunction::af2);
    static constexpr PinSel source_gate = Nets::near(Net::cts_rts, PinFunction::af2);
    static constexpr PinSel source_1 = Nets::third(Net::cts_rts, PinFunction::af2);
    static constexpr PinSel meter_1 = Nets::third(Net::miso, PinFunction::af1);
    static constexpr PinSel meter_2 = Nets::fourth(Net::mosi, PinFunction::af1);
    static constexpr PinSel meter_3 = Nets::near(Net::tx_rx, PinFunction::af1);
    static constexpr PinSel counter_1 = meter_1;
    static constexpr PinSel counter_2 = meter_2;
    static constexpr PinSel counter_etr = Nets::fourth(Net::cts_rts, PinFunction::af1);
    static constexpr PinSel pair_out = Nets::third(Net::mosi, PinFunction::af1);
    static constexpr PinSel pair_out_n = Nets::far(Net::cts_rts, PinFunction::af1);
    static constexpr PinSel pair_break = Nets::third(Net::cts_rts, PinFunction::af1);
    static constexpr PinSel break_drive = Nets::near(Net::cts_rts);
    static constexpr PinSpeed speed = PinSpeed::high;

    /// No timer of this family reads another's channel inside the chip.
    static constexpr uint8_t inner_reader = 0;
    static constexpr uint8_t inner_code = 0;
    static constexpr uint8_t inner_source = 0;
    static constexpr PinSel inner_pad = source_1;

    using Burst = DmaTxEngine<1, 1, 3, uint32_t>;
    static constexpr uint8_t burst_request = 3;   // TIM2_UP: DMA1 stream 1, channel 3 (RM0383 table 27)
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

extern "C" void TIM3_IRQHandler() { Suite::isr(TIM3_IRQn); }
extern "C" void TIM1_UP_TIM10_IRQHandler() { Suite::isr(TIM1_UP_TIM10_IRQn); }
extern "C" void TIM1_CC_IRQHandler() { Suite::isr(TIM1_CC_IRQn); }
extern "C" void TIM1_TRG_COM_TIM11_IRQHandler() { Suite::isr(TIM1_TRG_COM_TIM11_IRQn); }
extern "C" void TIM1_BRK_TIM9_IRQHandler() { Suite::isr(TIM1_BRK_TIM9_IRQn); }
extern "C" void TIM5_IRQHandler() { Suite::isr(TIM5_IRQn); }
extern "C" void DMA1_Stream1_IRQHandler() { Suite::dma_isr(); }
extern "C" void USART1_IRQHandler() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_timer_v1 - ST's timer, versions 1 to 3, on an STM32F4");
    Nets::rest();
    Suite::letters();
    Desk::serve();
}
