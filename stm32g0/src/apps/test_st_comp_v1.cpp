// test_st_comp_v1 (stm32g0) - the suite of ST's analog comparator on an
// STM32G0, whose block is version 1.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/comp_v1_suite.hpp; the driver under test is brio/st/comp_v1.hpp
// through this family's table (brio/stm32g0/comp.hpp). This file states the
// pads, the blanking signals, the EXTI lines, the DAC and the vector; the
// clock, the counter and the console are the family's desk
// (test/st/desk_stm32g0.hpp).
//
// FOUR PADS: the letters drive PA1 (COMP1), PB4 (COMP2) and PB0 (COMP3) from
// rail to rail, and PA0 carries COMP1's output. No two of them are on one net
// of the board's table (test/st/nets_stm32g0.hpp), and the other pads of their
// nets are released. A pad something else holds is found, and its letters
// skip.
//
// ONE WIRE, for letter w: the net `nss`, which joins PA4, the DAC's first
// output, to PA1.
//
// build: boards = g0b1cb,g0b1re,g071rb
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_stm32g0.hpp"
#include "../../../test/st/nets_stm32g0.hpp"
#include "stm32g0/comp.hpp"
#include "stm32g0/dac.hpp"
#include "stm32g0/exti.hpp"
#include "stm32g0/tim.hpp"

#include "../../../test/st/comp_v1_parts.hpp"

namespace {

using namespace brio;

struct Leg1 {
    using Chip = Stm32g0Comp<1>;
    using Pad = Nets::PinOf<Nets::third(Net::nss)>;
    static constexpr CompPositive input = CompPositive::input2;
    static constexpr const char* name = "COMP1";
};
struct Leg2 {
    using Chip = Stm32g0Comp<2>;
    using Pad = Nets::PinOf<Nets::near(Net::miso)>;
    static constexpr CompPositive input = CompPositive::input0;
    static constexpr const char* name = "COMP2";
};
struct Leg3 {
    using Chip = Stm32g0Comp<3>;
    using Pad = Nets::PinOf<Nets::bare('B', 0)>;
    static constexpr CompPositive input = CompPositive::input0;
    static constexpr const char* name = "COMP3";
};
template <bool third>
struct LegsOf {
    using type = CompLegs<Leg1, Leg2, Leg3>;
};
template <>
struct LegsOf<false> {
    using type = CompLegs<Leg1, Leg2>;
};

struct Desk : Stm32g0Desk {
    using Legs = LegsOf<comp_present(3)>::type;
    using Pull = PinPull;

    /// TIM2 is the desk's counter and goes on counting. TIM1's OC5 has no
    /// driver in this family.
    static constexpr CompBlankSource<uint8_t> blanks[] = {
        comp_timer_blank<Tim<1>, 3>("TIM1's OC4", CompBlank::tim1_oc4),
        comp_timer_blank<Tim<2>, 2, true>("TIM2's OC3", CompBlank::tim2_oc3),
        comp_timer_blank<Tim<3>, 2>("TIM3's OC3", CompBlank::tim3_oc3),
        comp_timer_blank<Tim<15>, 1>("TIM15's OC2", CompBlank::tim15_oc2),
    };

    static constexpr bool counts_edges = true;
    static inline volatile uint8_t line = 0xFF;
    static inline volatile uint32_t rising = 0;
    static inline volatile uint32_t falling = 0;
    template <typename Leg>
    static void watch(bool on) {
        constexpr uint8_t own = Leg::Chip::exti_line;
        (void)Exti::interrupt(own, false);
        (void)Exti::sense(own, on ? ExtiSense::both : ExtiSense::none);
        (void)Exti::clear(own);
        rising = 0;
        falling = 0;
        line = own;
        Nvic::clear_pending(Leg::Chip::irq());
        if (on) {
            Nvic::enable(Leg::Chip::irq());
            (void)Exti::interrupt(own, true);
        } else {
            Nvic::disable(Leg::Chip::irq());
        }
    }
    template <typename Leg>
    static CompEdges edges() {
        return {rising, falling};
    }

    using Out = Nets::PinOf<Nets::alone('A', 0)>;
    static constexpr bool shows_output = true;
    static void output(bool on) {
        if (on) {
            Out::function(PinFunction::af7);
        } else {
            Out::release();
        }
    }
    static bool output() { return Out::read(); }

    using Wire = CompDacChannel<Desk, Dac, 0, DacMode::pin_buffered, true>;
    using Inside = CompDacChannel<Desk, Dac, 1, DacMode::internal_unbuffered, false>;
    using First = CompDacChannel<Desk, Dac, 0, DacMode::internal_unbuffered, false>;
    static bool wire(uint16_t code) { return Wire::set(code); }
    static void wire_off() { Wire::drop(); }
    static constexpr CompDacSource<CompNegative> dacs[] = {
        {"the DAC's first channel", CompNegative::dac_channel1, &First::set, &First::drop, true},
        {"the DAC's second channel", CompNegative::dac_channel2, &Inside::set, &Inside::drop},
    };

    /// VREFINT (DS13560 table 27), and a 3.3 V regulator within five per cent.
    static constexpr uint32_t vref_min_mv = 1182, vref_max_mv = 1232;
    static constexpr uint32_t supply_min_mv = 3135, supply_max_mv = 3465;
    /// The comparator's offset, 20 mV, the divider's, 10 (DS13560 table 68),
    /// and the buffered DAC's total unadjusted error, 30 codes of 0.85 mV at
    /// the most (table 66).
    static constexpr uint32_t error_mv = 20 + 10 + 26;
    /// 10, 20 and 30 mV are typical figures: the data sheet gives no limits.
    static constexpr CompBand bands[3] = {};
};

using Suite = CompV1Suite<Desk>;

} // namespace

/// The ADC's vector and the comparators': one line is watched at a time.
extern "C" void BRIO_STM32G0_ADC1_HANDLER() {
    const uint8_t line = Desk::line;
    if (Exti::rising_pending(line)) {
        Exti::clear_rising(1UL << line);
        Desk::rising = Desk::rising + 1u;
    }
    if (Exti::falling_pending(line)) {
        Exti::clear_falling(1UL << line);
        Desk::falling = Desk::falling + 1u;
    }
}
extern "C" void BRIO_STM32G0_USART2_HANDLER() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_comp_v1 - ST's comparator, version 1, on an STM32G0\r\n"
                "PA0, PA1, PB0 and PB4 are driven: nothing else may drive them");
    Nets::rest();
    Suite::letters();
    Desk::serve();
}
