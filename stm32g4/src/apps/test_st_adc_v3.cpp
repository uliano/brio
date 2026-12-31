// test_st_adc_v3 (stm32g4) - the suite of ST's ADC, version 3, on an STM32G4.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/adc_v3_suite.hpp; the driver under test is brio/st/adc_v3.hpp through
// this family's table (brio/stm32g4/adc.hpp). This file states what is
// converted, the timer behind the hardware triggers, the two DMA channels and
// the vectors; the clock, the counter and the console are the family's desk
// (test/st/desk_stm32g4.hpp).
//
// NOTHING TO WIRE. The converters are ADC1 and its slave ADC2, the inputs
// ADC1's internal reference and temperature sensor. Pads PA0 and PA1 stay
// unconnected.
//
// WHAT SKIPS. The desk has no source of known voltages, so the letters that ask
// for one skip themselves: m whole, d's pads, and n's data, for ADC2 sees no
// internal source. The rest runs on the internal inputs. The DAC, once this
// family has its driver, turns those three on: `source` true below, and
// source_on(), source_set() and source_off() from its verbs. DAC1's outputs,
// PA4 and PA5, reach ADC2 alone (DS12288 table 12), so two jumpers bring them
// to pads both converters have:
//
//   PA4 (DAC1_OUT1) - PA0 (ADC1 and ADC2, channel 1)
//   PA5 (DAC1_OUT2) - PA1 (channel 2, and channel 1's negative input)
//
// build: boards = g474ce
// build: monitor_speed = 115200

#include <stdint.h>

#include <array>

#include "../../../test/st/adc_v3_suite.hpp"
#include "../../../test/st/desk_stm32g4.hpp"
#include "stm32g4/adc.hpp"
#include "stm32g4/dma.hpp"
#include "stm32g4/tim.hpp"

namespace {

using namespace brio;

struct Desk : Stm32g4Desk {
    using Chip = Stm32g4Adc;
    static constexpr uint8_t first = 1;
    static constexpr uint8_t second = 2;

    static constexpr AdcClockConfig usual{.mode = AdcClockMode::hclk_div4};   // 42.5 MHz
    /// The first is the same rate by another road.
    static constexpr AdcClockConfig others[]{
        {.mode = AdcClockMode::kernel, .source = AdcKernelClock::sysclk, .prescaler = AdcPresc::div4},
        {.mode = AdcClockMode::kernel, .source = AdcKernelClock::sysclk, .prescaler = AdcPresc::div16},
        {.mode = AdcClockMode::kernel, .source = AdcKernelClock::sysclk, .prescaler = AdcPresc::div64}};
    /// SYSCLK is HCLK, the counter's own clock.
    static constexpr std::array<uint16_t, 3> others_error{};
    /// SYSCLK is the one kernel clock the family offers, and it runs.
    static constexpr std::array<AdcClockConfig, 0> refused{};

    /// VDDA is the board's 3.3 V regulator, 5 % of it either way for the
    /// regulator and the measurement. The die of a board on a table is above
    /// 15 and below 50 degrees, and the sensor's and the converter's errors
    /// are 8 more: 0 to 60. What VBAT is joined to is the board's: printed.
    static constexpr AdcInternal<Chip> internals[]{{"VDDA through VREFINT", AdcInput::vrefint, 1, 3135, 3465},
                                                   {"the temperature sensor", AdcInput::temperature, 1, 1, 600},
                                                   {"VBAT, a third of it", AdcInput::vbat, 3, 0, 0}};

    static constexpr bool source = false;
    static constexpr PinSel pad_a{'A', 0};
    static constexpr PinSel pad_b{'A', 1};
    /// Five sigma of the difference of two readings of one input, 4.7 counts at
    /// 10.8 effective bits.
    static constexpr uint32_t repeat = 5;

    // ---- the pace: TIM2, the same wave on two of its channels ----------------------------

    static constexpr bool paced = true;
    static constexpr AdcTrigger trigger = AdcTrigger::tim2_oc2;
    static constexpr AdcInjectedTrigger injected_trigger = AdcInjectedTrigger::tim2_oc1;
    using Pacer = Tim<2>;
    static_assert(Pacer::clock_hz(clock) == Clock::hz, "a period below is in core cycles");
    /// Low, then high for the last `high` cycles of each period. The compare
    /// value goes in while the channel is frozen: PWM over a compare value of 0
    /// is high, an edge nobody asked for.
    static void pace(uint32_t period, uint32_t high) {
        Pacer::init();
        (void)Pacer::configure({.prescaler = 0, .period = period - 1u});
        for (const uint8_t ch : {uint8_t{0}, uint8_t{1}}) {
            (void)Pacer::output_channel(ch, {.compare = period - high, .preload = false, .enable = false});
            (void)Pacer::output_channel(ch, {.mode = TimOutputMode::pwm2, .compare = period - high, .preload = false});
        }
        Pacer::enable(true);
    }
    static void pace_off() {
        Pacer::init();   // its reset stops the timer with both outputs low
        Pacer::release();
    }

    // ---- the DMA --------------------------------------------------------------------------

    using Ring = DmaRxEngine<1, 1, uint16_t>;
    using Block = DmaRxEngine<1, 2, uint16_t>;
    /// The channel stopped, and nothing to let go: this controller has no
    /// suspension, and the ring runs again when restart_stream() starts it.
    static void hold_ring(bool on) {
        if (on) {
            Ring::stop();
        }
    }
};
static_assert(Desk::Clock::hz == 170'000'000u, "the roads above are written for this clock");

using Suite = AdcV3Suite<Desk>;

} // namespace

extern "C" void ADC1_2_IRQHandler() { Suite::isr(); }
extern "C" void DMA1_Channel1_IRQHandler() { Suite::ring_isr(); }
extern "C" void DMA1_Channel2_IRQHandler() { Suite::block_isr(); }
extern "C" void USART2_IRQHandler() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_adc_v3 - ST's ADC, version 3, on an STM32G4");
    Suite::letters();
    Desk::serve();
}
