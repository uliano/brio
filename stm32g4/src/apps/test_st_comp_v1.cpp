// test_st_comp_v1 (stm32g4) - the suite of ST's analog comparator on an
// STM32G4, whose block is version 2.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/comp_v1_suite.hpp; the driver under test is brio/st/comp_v1.hpp
// through this family's table (brio/stm32g4/comp.hpp). This file states the
// pads, the blanking signals and the DACs; the clock, the counter and the
// console are the family's desk (test/st/desk_stm32g4.hpp).
//
// SEVEN PADS: the letters drive PA1 (COMP1), PA7 (COMP2), PA0 (COMP3, and
// COMP1's output), PB0 (COMP4), PB13 (COMP5), PB11 (COMP6) and PB14 (COMP7)
// from rail to rail, one at a time. PA7 and PB0 are bare by the board's table
// (test/st/nets_stm32g4.hpp) and the others on nets whose other pads are
// released; PB13 and PB14 are on one. A pad something else holds is found, and
// its letters skip.
//
// ONE WIRE for letter w: PA4, DAC1's first output, to PA1, `own` in the same
// table: it joins two nets, so it goes in for this suite alone. It may stay in
// for all its letters.
//
// NOTHING COUNTS THE EDGES YET: the family has no driver for the EXTI, so
// letter d skips. The place that waits for it is marked in the desk below.
//
// build: boards = g474ce
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_stm32g4.hpp"
#include "../../../test/st/nets_stm32g4.hpp"
#include "stm32g4/comp.hpp"
#include "stm32g4/dac.hpp"
#include "stm32g4/tim.hpp"

#include "../../../test/st/comp_v1_parts.hpp"

namespace {

using namespace brio;

template <uint8_t n, PinSel pad>
struct Leg {
    using Chip = Stm32g4Comp<n>;
    using Pad = Nets::PinOf<pad>;
    static constexpr CompPositive input = CompPositive::input0;
    static constexpr char text[] = {'C', 'O', 'M', 'P', static_cast<char>('0' + n), '\0'};
    static constexpr const char* name = text;
    static_assert(Chip::positive_pin(input).port == pad.port && Chip::positive_pin(input).pin == pad.pin);
};

struct Desk : Stm32g4Desk {
    using Legs = CompLegs<Leg<1, Nets::third(Net::mosi)>, Leg<2, Nets::bare('A', 7)>, Leg<3, Nets::fourth(Net::tx_rx)>,
                          Leg<4, Nets::bare('B', 0)>, Leg<5, Nets::near(Net::cts_rts)>, Leg<6, Nets::near(Net::rx_tx)>,
                          Leg<7, Nets::far(Net::cts_rts)>>;
    using Pull = PinPull;

    /// Those COMP1 can take, whose output alone reaches a pad here.
    static constexpr CompBlankSource<CompBlank> blanks[] = {
        comp_timer_blank<Tim<1>, 4>("TIM1's OC5", CompBlank::tim1_oc5),
        comp_timer_blank<Tim<2>, 2>("TIM2's OC3", CompBlank::tim2_oc3),
        comp_timer_blank<Tim<3>, 2>("TIM3's OC3", CompBlank::tim3_oc3),
        comp_timer_blank<Tim<8>, 4>("TIM8's OC5", CompBlank::tim8_oc5),
        comp_timer_blank<Tim<20>, 4>("TIM20's OC5", CompBlank::tim20_oc5),
        comp_timer_blank<Tim<15>, 0>("TIM15's OC1", CompBlank::tim15_oc1),
        comp_timer_blank<Tim<4>, 2>("TIM4's OC3", CompBlank::tim4_oc3),
    };

    // THE EDGES COUNTED: the place of the family's EXTI. With a driver for it
    // `counts_edges` becomes true, watch<Leg>(on) arms Leg::Chip::exti_line
    // for both edges with the counts at zero, edges<Leg>() gives them, and the
    // three vectors Leg::Chip::irq() names count them, as in the STM32G0's
    // program.
    static constexpr bool counts_edges = false;

    using Out = Nets::PinOf<Nets::fourth(Net::tx_rx)>;   // PA0
    static constexpr bool shows_output = true;
    static void output(bool on) {
        if (on) {
            Out::function(PinFunction::af8);
        } else {
            Out::release();
        }
    }
    static bool output() { return Out::read(); }

    /// COMP1's two channels (RM0440 table 200): DAC3's first, and DAC1's
    /// first, which feeds the wire as well.
    using Wire = CompDacChannel<Desk, Dac<1>, 0, DacMode::pin_buffered, true>;
    using Slow = CompDacChannel<Desk, Dac<1>, 0, DacMode::internal_unbuffered, false>;
    using Fast = CompDacChannel<Desk, Dac<3>, 0, DacMode::internal_unbuffered, false>;
    static bool wire(uint16_t code) { return Wire::set(code); }
    static void wire_off() { Wire::drop(); }
    static constexpr CompDacSource<CompNegative> dacs[] = {
        {"DAC3's first channel", CompNegative::fast_dac, &Fast::set, &Fast::drop},
        {"DAC1's first channel", CompNegative::slow_dac, &Slow::set, &Slow::drop, true},
    };

    /// VREFINT (DS12288 table 20), and a 3.3 V regulator within five per cent.
    static constexpr uint32_t vref_min_mv = 1182, vref_max_mv = 1232;
    static constexpr uint32_t supply_min_mv = 3135, supply_max_mv = 3465;
    /// The comparator's offset, 9 mV, the divider's, 10 (DS12288 table 79),
    /// and the buffered DAC's total unadjusted error, 30 codes of 0.85 mV at
    /// the most (table 75).
    static constexpr uint32_t error_mv = 9 + 10 + 26;
    /// DS12288 table 79.
    static constexpr CompBand bands[] = {{4, 16}, {7, 32}, {11, 47}, {15, 63}, {19, 79}, {23, 95}, {26, 110}};
};

using Suite = CompV1Suite<Desk>;

} // namespace

extern "C" void USART2_IRQHandler() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_comp_v1 - ST's comparator, version 2, on an STM32G4\r\n"
                "PA0, PA1, PA7, PB0, PB11, PB13 and PB14 are driven: nothing else may drive them.\r\n"
                "Letter w wants one wire of its own, PA4 to PA1: out again for the next suite");
    Nets::rest();
    Suite::letters();
    Desk::serve();
}
