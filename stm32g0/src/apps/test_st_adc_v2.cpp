// test_st_adc_v2 (stm32g0) - the suite of ST's ADC, version 2, on an STM32G0.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/adc_v2_suite.hpp; the driver under test is brio/st/adc_v2.hpp through
// this family's table (brio/stm32g0/adc.hpp). This file states what is
// converted, the timer behind the hardware triggers, the two DMA channels and
// the vectors; the clock, the counter and the console are the family's desk
// (test/st/desk_stm32g0.hpp).
//
// NOTHING TO WIRE. The inputs are the converter's internal ones and the pads
// PA4 and PA5, which the DAC drives and which are the converter's channels 4 and
// 5. By the board's table (test/st/nets_stm32g0.hpp) PA5 is bare and PA4 is the
// near end of the net `nss`, whose other pads are released. On a part with no DAC the letters that ask for a known
// voltage skip themselves and the rest runs on the internal inputs.
//
// build: boards = g0b1cb
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/adc_v2_suite.hpp"
#include "../../../test/st/desk_stm32g0.hpp"
#include "../../../test/st/nets_stm32g0.hpp"
#include "stm32g0/adc.hpp"
#include "stm32g0/dac.hpp"
#include "stm32g0/dma.hpp"
#include "stm32g0/tim.hpp"

namespace {

using namespace brio;

// ---- the source: the DAC, in the four functions below and nowhere else ---------------

template <bool present>
struct Source {
    static bool on() { return false; }
    static void set(uint8_t, uint16_t) {}
    static void off() {}
};
#if defined(DAC1_BASE)
template <>
struct Source<true> {
    static bool on() {
        Dac::init();
        Dac::claim_pad<Nets::PinOf<Nets::near(Net::nss)>>();
        Dac::claim_pad<Nets::PinOf<Nets::bare('A', 5)>>();
        return Dac::configure(0, {}) && Dac::configure(1, {}) && Dac::enable(0, true) && Dac::enable(1, true);
    }
    /// The buffered output settles in microseconds (DS13560
    /// table 65: 3 at most, and 7.5 from its enabling).
    static void set(uint8_t which, uint16_t code) {
        (void)Dac::write(which, code);
        (void)delay_us(Stm32g0Desk::clock, 20);
    }
    static void off() { Dac::release(); }
};
#endif

struct Desk : Stm32g0Desk {
    using Chip = Stm32g0Adc;
    using Road = AdcV2Road<Chip>;

    static constexpr Road usual{.mode = AdcClockMode::pclk_div4};   // 16 MHz
    static constexpr Road slow{.mode = AdcClockMode::async, .source = AdcAsyncSource::hsi16, .prescaler = AdcPresc::div2};
    static constexpr Road others[]{
        {.mode = AdcClockMode::pclk_div2},
        {.mode = AdcClockMode::async, .source = AdcAsyncSource::sysclk, .prescaler = AdcPresc::div6},
        {.mode = AdcClockMode::async, .source = AdcAsyncSource::hsi16, .prescaler = AdcPresc::div1},
        {.mode = AdcClockMode::async, .source = AdcAsyncSource::sysclk, .prescaler = AdcPresc::div64}};
    /// SYSCLK is the PLL's, from the HSI16: one oscillator behind every road.
    static constexpr uint16_t others_error = 0;
    /// 64 MHz, 62.5 kHz, and the PLL's P output, which the clock task leaves
    /// off.
    static constexpr Road refused[]{
        {.mode = AdcClockMode::pclk_div1},
        {.mode = AdcClockMode::async, .source = AdcAsyncSource::hsi16, .prescaler = AdcPresc::div256},
        {.mode = AdcClockMode::async, .source = AdcAsyncSource::pllp, .stated_hz = 32'000'000}};

    /// VDDA is the board's 3.3 V regulator, 5 % of it either way for the
    /// regulator and the measurement. The die of a board on a table is above
    /// 15 and below 50 degrees, and the sensor's and the converter's errors are
    /// ten more: 0 to 60. What VBAT is joined to is the board's: printed.
    static constexpr AdcV2Internal<Chip> internals[]{{"VDDA through VREFINT", AdcInput::vrefint, 1, 3135, 3465},
                                                     {"the temperature sensor", AdcInput::temperature, 1, 1, 600},
                                                     {"VBAT, a third of it", AdcInput::vbat, 3, 0, 0}};

    static constexpr bool source = dac_present();
    using Volts = Source<source>;
    static constexpr PinSel pad_a = Nets::near(Net::nss);
    static constexpr PinSel pad_b = Nets::bare('A', 5);
    static constexpr uint8_t channel_a = 4;
    static constexpr uint8_t channel_b = 5;
    static bool source_on() { return Volts::on(); }
    static void source_set(uint8_t which, uint16_t code) { Volts::set(which, code); }
    static void source_off() { Volts::off(); }
    /// The total unadjusted errors of the DAC with its buffer on, 30 counts
    /// (DS13560 table 66), and of the converter, 6.5 (table 64), and five sigma
    /// of one reading's noise (`repeat`, below).
    static constexpr uint32_t source_error = 30 + 7 + 6;
    /// One reading against the mean of sixteen of the same input. DS13560 table
    /// 64 gives 63 dB of signal to noise at least at 3 V and 25 degrees, a full
    /// scale sine being 1448 counts rms: 1448 / 1412 = 1.03 counts of noise;
    /// 1.03 x sqrt(1 + 1/16) x 5 sigma = 5.3.
    static constexpr uint32_t repeat = 6;

    // ---- the pace: TIM3, its first channel's wave as its trigger output -----------------

    static constexpr bool paced = true;
    static constexpr AdcTrigger trigger = AdcTrigger::tim3_trgo;
    using Pacer = Tim<3>;
    /// Low, then high for the last `high` cycles of each period. The compare
    /// value goes in while the channel is frozen: PWM over a compare value of 0
    /// is high, an edge nobody asked for.
    static void pace(uint32_t period, uint32_t high) {
        // Sixteen bits: a longer period is counted in steps of 2^k cycles.
        uint32_t step = 1;
        while (period / step > 0xFFFFu) {
            step *= 2u;
        }
        Pacer::init();
        (void)Pacer::configure({.prescaler = static_cast<uint16_t>(step - 1u), .period = period / step - 1u});
        (void)Pacer::output_channel(0, {.compare = (period - high) / step, .preload = false, .enable = false});
        (void)Pacer::output_channel(0, {.mode = TimOutputMode::pwm2, .compare = (period - high) / step, .preload = false, .enable = false});
        (void)Pacer::master(TimMasterMode::oc1ref);
        Pacer::enable(true);
    }
    static void pace_off() {
        Pacer::init();   // its reset stops the timer with its output low
        Pacer::release();
    }

    // ---- the DMA --------------------------------------------------------------------------

    using Ring = DmaRxEngine<1, 1, uint16_t>;
    using Block = DmaRxEngine<1, 2, uint16_t>;
};
static_assert(Desk::Clock::hz == 64'000'000u, "the roads above are written for this clock");

using Suite = AdcV2Suite<Desk>;

} // namespace

extern "C" void BRIO_STM32G0_ADC1_HANDLER() { Suite::isr(); }
extern "C" void DMA1_Channel1_IRQHandler() { Suite::ring_isr(); }
extern "C" void DMA1_Channel2_3_IRQHandler() { Suite::block_isr(); }
extern "C" void BRIO_STM32G0_USART2_HANDLER() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_adc_v2 - ST's ADC, version 2, on an STM32G0");
    Nets::rest();
    Dma<1>::bus_clock(true);
    Suite::letters();
    Desk::serve();
}
