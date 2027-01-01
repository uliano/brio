// test_st_adc_v1 (stm32f4) - the suite of ST's ADC, version 1, on an STM32F4.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/adc_v1_suite.hpp; the driver under test is brio/st/adc_v1.hpp through
// this family's table (brio/stm32f4/adc.hpp). This file states the source of
// known voltages, the timer behind the hardware triggers, the two DMA streams
// and the vectors; the clock, the counter and the console are the family's
// desk (test/st/desk_stm32f4.hpp).
//
// THE SOURCE is the DAC, on the boards whose chip has one: DAC_OUT1 and
// DAC_OUT2 are on PA4 and PA5, which are channels 4 and 5 of ADC1 and of ADC2
// (DS10693 table 10), so nothing is wired for them. The STM32F411 has no DAC:
// there the pads are not read, and the letters that want them skip or leave
// them out. It has one converter too, so m judges the refusals alone and n
// and q skip.
//
// ONE WIRE, on the STM32F446 Nucleo alone: PA4 - PC0 (A2 and A5 of its
// Arduino connector), `first output` in the board's table of wires
// (test/st/nets_stm32f4.hpp), which gives the third converter the first one's
// voltage (PC0 is its channel 10). Letters n and q need it and no other does.
// On the other two boards with three converters the third converts PA0,
// whatever is on it, and its datum is not judged.
//
// THE BOUNDS OF THE SOURCE, in counts of 4096, with VREF+ on VDDA for both
// blocks (DS10693). A pad with nothing on it: the DAC's offset, gain error and
// INL, 37 (table 85), the converter's total unadjusted error, 5 (table 76),
// and four times its noise, 4 (table 79): 46. Two of the boards load a pad with
// more than the data sheet's 5 kOhm, and there the bound is a measurement's:
// on the Nucleo PA5 carries the LED and its resistor, and code 3000 reads up
// to 139 counts away and full scale 145; on the STM32F429I-DISC1 PA4 is pulled
// up by the display, and the buffer holds it within 46 of an unloaded pad. The
// suite's voltages are 640 counts apart or more, so either still tells them
// apart. One input twice: five sigma of the difference of two readings, 5.
//
// build: boards = f429zi,f446re,f411ce,f469ni
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/adc_v1_suite.hpp"
#include "../../../test/st/desk_stm32f4.hpp"
#include "../../../test/st/nets_stm32f4.hpp"
#include "stm32f4/adc.hpp"
#include "stm32f4/dma.hpp"
#include "stm32f4/tim.hpp"

// ---- the source: the DAC, and nothing else of this file knows it --------------------
#if defined(DAC_BASE)
#include "stm32f4/dac.hpp"
namespace {
struct Source {
    static constexpr bool present = true;
#if defined(STM32F446xx)
    static constexpr brio::PinSel first_output = brio::Nets::own("first output", brio::WireEnd::near);
#else
    static constexpr brio::PinSel first_output = brio::Nets::bare('A', 4);
#endif
    static bool on() {
        using namespace brio;
        Dac::init();
        Dac::claim_pad<Nets::PinOf<first_output>>();
        Dac::claim_pad<Nets::PinOf<Nets::bare('A', 5)>>();
        return Dac::configure(0, {}) && Dac::configure(1, {}) && Dac::enable(0, true) && Dac::enable(1, true);
    }
    static void set(uint8_t which, uint16_t code) { (void)brio::Dac::write(which, code); }
    static void off() { brio::Dac::release(); }
};
} // namespace
#else
namespace {
struct Source {
    static constexpr bool present = false;
    static bool on() { return false; }
    static void set(uint8_t, uint16_t) {}
    static void off() {}
};
} // namespace
#endif

namespace {

using namespace brio;

struct Desk : Stm32f4Desk {
    using Chip = Stm32f4Adc;
    static constexpr uint32_t ceiling = adc_max_hz;   // every board's supply is above 2.4 V

    /// VDDA is the board's: a 3.3 V regulator, 5 % either way for it and the
    /// measurement, and on the STM32F429I-DISC1 a diode's drop below it, 2.93 V
    /// measured. The die of a board on a table is above 15 and below 50
    /// degrees, and the sensor's and the converter's errors are 10 more. What
    /// VBAT is joined to is the board's: printed.
#if defined(STM32F429xx)
    static constexpr AdcV1Limits supply{2780, 3465};
#else
    static constexpr AdcV1Limits supply{3135, 3465};
#endif
    static constexpr AdcV1Limits celsius{500, 6000};
    static constexpr AdcV1Limits battery{};

    static constexpr bool source = Source::present;
#if defined(STM32F446xx)
    static constexpr PinSel pad_a = Nets::own("first output", WireEnd::near);
    static constexpr PinSel pad_third = Nets::own("first output", WireEnd::far);
#else
    static constexpr PinSel pad_a = Nets::alone('A', 4);
#endif
    static constexpr PinSel pad_b = Nets::alone('A', 5);
#if defined(STM32F446xx)
    static constexpr uint32_t source_error = 200;   // the LED on PA5
#elif defined(STM32F429xx)
    static constexpr PinSel pad_third{};
    static constexpr uint32_t source_error = 92;    // the display's pull on PA4
#else
    static constexpr PinSel pad_third{};
    static constexpr uint32_t source_error = 46;
#endif
    static constexpr uint32_t repeat = 5;
    static bool source_on() { return Source::on(); }
    /// The buffered output settles in 6 us at most and wakes in 10 (DS10693
    /// table 85).
    static void source_set(uint8_t which, uint16_t code) {
        Source::set(which, code);
        (void)delay_us(clock, 30);
    }
    static void source_off() { Source::off(); }

    // ---- the pace: TIM2's TRGO, which both groups' tables have --------------------------

    static constexpr bool paced = true;
    static constexpr AdcTrigger trigger = AdcTrigger::tim2_trgo;
    static constexpr AdcInjectedTrigger injected_trigger = AdcInjectedTrigger::tim2_trgo;
    using Pacer = Tim<2>;
    /// The timer counts at the core's rate or at half of it.
    static constexpr uint32_t slower = Clock::hz / Pacer::clock_hz(clock);
    static_assert(slower * Pacer::clock_hz(clock) == Clock::hz, "a period below is a whole number of counts");
    /// Low, then high for the last `high` cycles of each period. The compare
    /// value goes in while the channel is frozen: PWM over a compare value of 0
    /// is high, an edge nobody asked for.
    static void pace(uint32_t period, uint32_t high) {
        const uint32_t counts = period / slower;
        const uint32_t low = counts - high / slower;
        Pacer::init();
        (void)Pacer::configure({.prescaler = 0, .period = counts - 1u});
        (void)Pacer::master(TimMasterMode::oc1ref);
        (void)Pacer::output_channel(0, {.compare = low, .preload = false, .enable = false});
        (void)Pacer::output_channel(0, {.mode = TimOutputMode::pwm2, .compare = low, .preload = false});
        Pacer::enable(true);
    }
    static void pace_off() {
        Pacer::init();   // its reset stops the timer with the output low
        Pacer::release();
    }

    // ---- the DMA --------------------------------------------------------------------------

    /// ADC1's request is on DMA2's streams 0 and 4, channel 0 (RM0090 table 44):
    /// one is the ring's, the other the blocks'.
    using RingStream = DmaStream<2, 0>;
    struct Ring : DmaRxEngine<2, 0, 0, uint16_t> {
        /// This engine's ring body counts its laps itself.
        static uint8_t service() { return service_ring(); }
        static void count_marks(uint8_t) {}
    };
    static void starve_ring() { (void)RingStream::abort(); }
    using Block = DmaRxEngine<2, 4, 0, uint16_t>;
    using Wide = DmaRxEngine<2, 4, 0, uint32_t>;
};

using Suite = AdcV1Suite<Desk>;

} // namespace

extern "C" void ADC_IRQHandler() { Suite::isr(); }
extern "C" void DMA2_Stream0_IRQHandler() { Suite::ring_isr(); }
extern "C" void DMA2_Stream4_IRQHandler() { Suite::block_isr(); }
#if defined(STM32F446xx)
extern "C" void USART2_IRQHandler() { (void)Desk::Console::isr(); }
#elif defined(STM32F469xx)
extern "C" void USART3_IRQHandler() { (void)Desk::Console::isr(); }
#else
extern "C" void USART1_IRQHandler() { (void)Desk::Console::isr(); }
#endif
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_adc_v1 - ST's ADC, version 1, on an STM32F4");
    Nets::rest();
    brio::Dma<2>::init();
    Suite::letters();
    Desk::serve();
}
