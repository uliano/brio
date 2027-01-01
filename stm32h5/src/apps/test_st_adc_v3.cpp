// test_st_adc_v3 (stm32h5) - the suite of ST's ADC, version 3, on an STM32H5.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/adc_v3_suite.hpp; the driver under test is brio/st/adc_v3.hpp through
// this family's table (brio/stm32h5/adc.hpp). This file states the source of
// known voltages, the timer behind the hardware triggers, the two DMA channels
// and the vectors; the clock, the counter and the console are the family's
// desk (test/st/desk_stm32h5.hpp).
//
// NOTHING TO WIRE. DAC1_OUT1 and DAC1_OUT2 are on PA4 and PA5, which are
// channels 18 and 19 of ADC1 and of ADC2 (DS14258's pinout), and channel 18
// against PA5 is a differential input: the DAC drives a pad and a converter
// reads it. Both are bare by the board's table (test/st/nets_stm32h5.hpp).
//
// The letters that use the source: d's pads, m, n's data. Without it they
// would skip; every other letter runs on the internal reference and the
// temperature sensor.
//
// THE BOUNDS OF THE SOURCE, in counts of 4096, with VREF+ on VDDA for both
// blocks. One pad: the DAC's total unadjusted error, buffered, 30 (DS14258
// table 99), the converter's 12 (table 97), five sigma of its noise, 3.3 (10.8
// effective bits): 45.3, so 46. A difference: each DAC output's 30 is 15 of
// the 2048 a difference is scaled by, both together 30, the converter's 7.5,
// noise 2.0: 39.5, so 40. One input twice: five sigma of the difference of two
// readings, 4.7, so 5.
//
// build: boards = h562rg,h562vg,h523ce
// build: monitor_speed = 115200

#include <stdint.h>

#include <array>

#include "../../../test/st/adc_v3_suite.hpp"
#include "../../../test/st/desk_stm32h5.hpp"
#include "../../../test/st/nets_stm32h5.hpp"
#include "stm32h5/adc.hpp"
#include "stm32h5/dac.hpp"
#include "stm32h5/dma.hpp"
#include "stm32h5/tim.hpp"

namespace {

using namespace brio;

struct Desk : Stm32h5Desk {
    using Chip = Stm32h5Adc;
    static constexpr uint8_t first = 1;
    static constexpr uint8_t second = 2;

    static constexpr AdcClockConfig usual{.mode = AdcClockMode::hclk_div4};   // 62.5 MHz
    /// The first is the same rate by another road. The last leaves the selector
    /// on HCLK.
    static constexpr AdcClockConfig others[]{
        {.mode = AdcClockMode::kernel, .source = AdcKernelClock::hclk, .prescaler = AdcPresc::div4},
        {.mode = AdcClockMode::kernel, .source = AdcKernelClock::hsi, .prescaler = AdcPresc::div1},
        {.mode = AdcClockMode::kernel, .source = AdcKernelClock::sysclk, .prescaler = AdcPresc::div16},
        {.mode = AdcClockMode::kernel, .source = AdcKernelClock::hclk, .prescaler = AdcPresc::div32}};
    /// In thousandths. The core counts in the crystal's time, and so do three
    /// of the roads. The HSI is 63.7 to 64.3 MHz at 30 degrees, 0.47 %, and
    /// moves by 1 % more from -20 to 105 (DS14540 table 43): 1.47, so 15.
    static constexpr std::array<uint16_t, 4> others_error{0, 15, 0, 0};
    /// The CSI, which the board's clock does not start.
    static constexpr std::array<AdcClockConfig, 1> refused{
        {{.mode = AdcClockMode::kernel, .source = AdcKernelClock::csi, .prescaler = AdcPresc::div1}}};

    /// VDDA is the board's 3.3 V regulator, 5 % of it either way for the
    /// regulator and the measurement. The die of a board on a table is above
    /// 15 and below 50 degrees, and the sensor's and the converter's errors
    /// are 8 more: 0 to 60. VDDCORE at VOS0 is 1.30 to 1.40 V (DS14258 table
    /// 20) and 12 counts, 10 mV, either side. What VBAT is joined to is the
    /// board's: printed.
    static constexpr AdcInternal<Chip> internals[]{{"VDDA through VREFINT", AdcInput::vrefint, 1, 3135, 3465},
                                                   {"the temperature sensor", AdcInput::temperature, 1, 1, 600},
                                                   {"VBAT, a quarter of it", AdcInput::vbat, 4, 0, 0},
                                                   {"VDDCORE", AdcInput::vddcore, 1, 1290, 1410}};

    // ---- the source: the DAC ----------------------------------------------------------

    static constexpr bool source = true;
    static constexpr PinSel pad_a = Nets::bare('A', 4);
    static constexpr PinSel pad_b = Nets::bare('A', 5);
    static bool source_on() {
        Dac::release();
        Chip::kernel_select(first, AdcKernelClock::hclk);   // the selector is the DAC's too (ES0565 2.2.31)
        if (!Dac::init(clock)) {
            return false;
        }
        Dac::claim_pad(0);
        Dac::claim_pad(1);
        return Dac::configure(0, {}) && Dac::configure(1, {}) && Dac::enable(0, true) && Dac::enable(1, true);
    }
    /// The buffered output settles in 3 us at most (DS14258 table 98).
    static void source_set(uint8_t which, uint16_t code) {
        (void)Dac::write(which, code);
        (void)delay_us(clock, 20);
    }
    static void source_off() { Dac::release(); }
    /// What the internal levels move by, which are volts and not parts of
    /// VREF+: the supply of the board follows the load. After 50 us of rest
    /// both read 0.35 % under what readings in a row give (STM32H562RG), and a
    /// pad driven by the DAC does not. Three times that is 1 %, 16 counts of
    /// VREFINT's 1510; the two nearest levels are 700 apart.
    static constexpr uint32_t supply_moves = 16;
    static constexpr uint32_t source_error = 46;
    static constexpr uint32_t differential_error = 40;
    static constexpr uint32_t repeat = 5 + supply_moves;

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
    /// The channel suspended (RM0481 16.4.4), and let go. EN is written 0,
    /// which a running channel ignores (16.8.9).
    static void hold_ring(bool on) {
        using Ccr = GpdmaV1Regs::Ccr;
        auto& ch = DmaChannel<1, 1>::regs();
        const uint32_t cr = ch.CCR & ~static_cast<uint32_t>(Ccr::en | Ccr::susp);
        ch.CCR = on ? (cr | Ccr::susp) : cr;
        if (!on) {
            ch.CFCR = GpdmaV1Regs::Cfcr::suspf;
        }
    }
};
static_assert(Desk::Clock::hz == 250'000'000u, "the roads above are written for this clock");

using Suite = AdcV3Suite<Desk>;

} // namespace

extern "C" void ADC1_IRQHandler() { Suite::isr(); }
extern "C" void GPDMA1_Channel1_IRQHandler() { Suite::ring_isr(); }
extern "C" void GPDMA1_Channel2_IRQHandler() { Suite::block_isr(); }
extern "C" void USART1_IRQHandler() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_adc_v3 - ST's ADC, version 3, on an STM32H5");
    Nets::rest();
    Suite::letters();
    Desk::serve();
}
