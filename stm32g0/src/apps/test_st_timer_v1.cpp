// test_st_timer_v1 (stm32g0) - the suite of ST's general timer, versions 1,
// 2 and 3, on an STM32G0: version 3.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/timer_v1_suite.hpp; the driver under test is brio/st/timer_v1.hpp
// through this family's table (brio/stm32g0/tim.hpp). This file states the
// timers' roles, the pads and the vectors; the clock, the counter and the
// console are the family's desk (test/st/desk_stm32g0.hpp),
// but for the counter: the family's is TIM2.
//
// THE WIRES are three nets of the board's table (test/st/nets_stm32g0.hpp),
// `miso`, `tx_rx` and `cts_rts`; what is not named here is released:
//
//   PC7 - PB4           TIM2 channel 4 to TIM3 channel 1
//   PB10 - PA8 - PA7    TIM2 channel 3 and TIM1 channel 1 to TIM3 channel 2
//   PA0 - PD2 - PA6     TIM2 channel 1, both ways, TIM1 channel 1N and TIM3's
//                       ETR, both PD2, and TIM1's break
//
// PB0, TIM3's third input, goes nowhere: letter r holds it low by a pull-down.
//
// Letters a, b, g, h, o, p, t and u need none; r needs the first two. The pads
// are the data sheet's (DS13560, the alternate function tables).
//
// build: boards = g0b1cb
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_stm32g0.hpp"
#include "../../../test/st/nets_stm32g0.hpp"
#include "../../../test/st/timer_v1_suite.hpp"
#include "stm32g0/dma.hpp"
#include "stm32g0/tim.hpp"

namespace {

using namespace brio;

/// The family's desk but for its counter, which is TIM2, the timer this suite
/// wants most: here TIM7 counts microseconds, and the 32 bits are kept by
/// adding up. A wait looks far more often than TIM7 goes round (65 ms).
struct Parts : Stm32g0DeskParts {
    using Counter = Tim<7>;
    static constexpr uint16_t cycles_per_us = Clock::hz / 1'000'000u;
    static bool start_counter() {
        Counter::init();
        const bool ok = Counter::configure({.prescaler = cycles_per_us - 1u, .period = Counter::max_period}) &&
                        Counter::clock_ok();
        Counter::update();
        Counter::enable(true);
        return ok;
    }
    static uint32_t cycles() {
        const uint16_t now = static_cast<uint16_t>(Counter::count());
        total += uint32_t{static_cast<uint16_t>(now - last)} * cycles_per_us;
        last = now;
        return total;
    }
    static inline uint32_t total = 0;
    static inline uint16_t last = 0;
};

struct Desk : StDesk<Parts> {
    using Chip = Stm32g0Timer;

    static constexpr uint8_t source = 2;
    static constexpr uint8_t meter = 3;
    static constexpr uint8_t counter = 3;
    static constexpr uint8_t pair = 1;
    static constexpr uint8_t advanced = 1;
    static constexpr uint8_t basic = 6;
    static constexpr uint8_t twin_a = 3;
    static constexpr uint8_t twin_b = 4;
    static constexpr uint8_t watcher = 1;
    static constexpr uint8_t ruler = 7;    // the counter above

    static constexpr uint8_t wave = 3;
    static constexpr uint8_t gate = 0;
    static constexpr PinSel source_wave = Nets::third(Net::miso, PinFunction::af2);
    static constexpr PinSel source_wave2 = Nets::near(Net::tx_rx, PinFunction::af2);
    static constexpr PinSel source_gate = Nets::third(Net::cts_rts, PinFunction::af2);
    static constexpr PinSel source_1 = Nets::third(Net::cts_rts, PinFunction::af2);
    static constexpr PinSel meter_1 = Nets::near(Net::miso, PinFunction::af1);
    static constexpr PinSel meter_2 = Nets::third(Net::tx_rx, PinFunction::af1);
    static constexpr PinSel meter_3 = Nets::bare('B', 0, PinFunction::af1);
    static constexpr PinSel counter_1 = meter_1;
    static constexpr PinSel counter_2 = meter_2;
    static constexpr PinSel counter_etr = Nets::far(Net::cts_rts, PinFunction::af1);
    static constexpr PinSel pair_out = Nets::fourth(Net::tx_rx, PinFunction::af2);
    static constexpr PinSel pair_out_n = Nets::far(Net::cts_rts, PinFunction::af2);
    static constexpr PinSel pair_break = Nets::near(Net::cts_rts, PinFunction::af2);
    static constexpr PinSel break_drive = Nets::third(Net::cts_rts);
    static constexpr PinSpeed speed = PinSpeed::very_high;

    /// No timer of this family reads another's channel inside the chip.
    static constexpr uint8_t inner_reader = 0;
    static constexpr uint8_t inner_code = 0;
    static constexpr uint8_t inner_source = 0;
    static constexpr PinSel inner_pad = source_1;

    using Burst = DmaTxEngine<1, 1, uint16_t>;
    static constexpr uint8_t burst_request = Tim<meter>::dma_update_request();
    static constexpr bool may_write_reserved = true;

    static constexpr TimTrigger link(uint8_t slave, uint8_t master) {
        return tim_itr(tim_trigger_index_for(slave, master));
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
extern "C" void TIM1_BRK_UP_TRG_COM_IRQHandler() { Suite::isr(TIM1_BRK_UP_TRG_COM_IRQn); }
extern "C" void TIM1_CC_IRQHandler() { Suite::isr(TIM1_CC_IRQn); }
extern "C" void BRIO_STM32G0_TIM3_HANDLER() { Suite::isr(Tim<3>::irq()); }
extern "C" void BRIO_STM32G0_TIM6_HANDLER() { Suite::isr(Tim<6>::irq()); }
extern "C" void DMA1_Channel1_IRQHandler() { Suite::dma_isr(); }
extern "C" void BRIO_STM32G0_USART2_HANDLER() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_timer_v1 - ST's timer, versions 1 to 3, on an STM32G0");
    Nets::rest();
    Suite::letters();
    Desk::serve();
}
