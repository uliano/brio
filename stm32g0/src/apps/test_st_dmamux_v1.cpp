// test_st_dmamux_v1 (stm32g0) - the suite of ST's DMA request multiplexer,
// version 1, on an STM32G0.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/dmamux_v1_suite.hpp; the driver under test is brio/st/dmamux_v1.hpp
// through this family's table (brio/stm32g0/dma.hpp). This file states the
// requester, the level and the vector; the clock, the counter and the console
// are the family's desk (test/st/desk_stm32g0.hpp).
//
// NO WIRE. The requester is USART1 in single-wire mode on PB6 (DS13560 table
// 14, AF0). Nothing else drives it: where the board's table
// (test/st/nets_stm32g0.hpp) has it on a net, the net's other pad is released.
// The level on a trigger input is TIM14's
// output compare, input 22 (RM0444 table 56), forced high and low with no pad.
// The console is USART2 on PA2 (TX) and PA3 (RX), 115200 baud.
//
// IF `e` ALONE FAILS, the first suspect is what only it asks: a DMAMUX event,
// a pulse of one AHB cycle, as the edge of a synchronized channel, where
// RM0444 11.4.4 asks for a level that lasts more than two, and an event's
// falling edge. Neither was ever measured. The channels of `d` and `f` wait
// for TIM14's level.
//
// build: boards = g0b1cb,g0b1re,g071rb
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_stm32g0.hpp"
#include "../../../test/st/dmamux_v1_suite.hpp"
#include "../../../test/st/nets_stm32g0.hpp"
#include "../../../test/st/port_usart.hpp"
#include "stm32g0/dma.hpp"
#include "stm32g0/tim.hpp"

namespace {

using namespace brio;

struct Desk : Stm32g0Desk {
    using Chip = Stm32g0Dma;
    using Port = UsartPort<Usart<1>, Nets::PinOf<Nets::alone('B', 6)>, PinFunction::af0>;
    template <uint8_t n, uint8_t ch>
    static constexpr uint8_t mux_channel = DmaChannel<n, ch>::mux_channel;
    static constexpr IRQn_Type overrun_line = dmamux_irq();

    struct Level {
        using Timer = Tim<14>;
        static constexpr bool present = true;
        static constexpr uint8_t input = 22;
        static bool open() {
            Timer::init();
            set(false);
            Timer::enable(true);
            return Timer::clock_ok();
        }
        static void set(bool high) {
            (void)Timer::output_channel(0, {.mode = high ? TimOutputMode::force_active : TimOutputMode::force_inactive,
                                            .preload = false});
        }
        static void close() { Timer::release(); }
    };
};
using Suite = DmamuxV1Suite<Desk>;

} // namespace

extern "C" void BRIO_STM32G0_DMA1_CH4_UP_HANDLER() { Suite::overrun_isr(); }
extern "C" void BRIO_STM32G0_USART2_HANDLER() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_dmamux_v1 - ST's DMA multiplexer, version 1, on an STM32G0");
    Nets::rest();
    Suite::letters();
    Desk::serve();
}
