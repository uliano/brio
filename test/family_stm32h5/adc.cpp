// ADC family smoke TU: the vocabulary's arithmetic, the clock rules, the
// configuration rules of 28.4 and table 291, the factory words, the pad
// map, both converters and their common block (and ADC3 on the H543/553),
// the inputs, every verb, and the stream over a receive ring; on every
// RM0481 class. The H503 and the H5Ex/H5Fx refuse the converter by name
// (neg/adc_manual_unread.cpp), so the verbs are compiled where the reserve
// knows the chapter.
#include <span>

#include "stm32h5/adc.hpp"
#include "stm32h5/clock.hpp"
#include "util/analog.hpp"
#include "util/analog_sampler.hpp"

using namespace brio;

// The vocabulary: tSAR, the sampling times, the steps, the dividers.
static_assert(adc_sample_steps(AdcRes::bits12) == 4096u && adc_sample_steps(AdcRes::bits6) == 64u);
static_assert(adc_sar_half_cycles(AdcRes::bits12) == 25u && adc_sar_half_cycles(AdcRes::bits6) == 13u);
static_assert(adc_sample_half_cycles(AdcSampleTime::c2_5) == 5u &&
              adc_sample_half_cycles(AdcSampleTime::c2_5, true) == 7u &&
              adc_sample_half_cycles(AdcSampleTime::c640_5) == 1281u);
static_assert(adc_presc_divisor(AdcPresc::div10) == 10u && adc_presc_divisor(AdcPresc::div256) == 256u);
static_assert(adc_oversampling_ratio(AdcOversampling::x256) == 256u);
// 28.4.12's example: 2.5 + 12.5 cycles = 15.
static_assert(adc_conversion_half_cycles(AdcSampleTime::c2_5, false, AdcRes::bits12) == 30u);

#if !defined(STM32H503xx) && !defined(STM32H5E4xx) && !defined(STM32H5E5xx) && !defined(STM32H5F4xx) && \
    !defined(STM32H5F5xx)
using Fast = Clock<ClockSource::pll_hsi, 250'000'000>;
using Reset = Clock<ClockSource::hsi, 32'000'000>;

// The clock rules: 250 MHz / 4 = 62.5 MHz in, / 2 = 125 MHz out (table
// 95's 75 MHz), the reset clock's 32 MHz in synchronously.
static_assert(adc_clock_hz<Fast>(AdcClockConfig{}) == 62'500'000u && adc_clock_valid<Fast>(AdcClockConfig{}));
static_assert(!adc_clock_valid<Fast>(AdcClockConfig{.mode = AdcClockMode::hclk_div2}));
static_assert(adc_clock_valid<Reset>(AdcClockConfig{.mode = AdcClockMode::hclk_div1}));
static_assert(adc_clock_valid<Fast>(AdcClockConfig{.mode = AdcClockMode::kernel, .source = AdcKernelClock::hsi,
                                                  .prescaler = AdcPresc::div1}));
static_assert(!adc_clock_valid<Fast>(AdcClockConfig{.mode = AdcClockMode::kernel,
                                                   .source = AdcKernelClock::pll2_r}));
// PLL2's R output where the type runs it: 120 MHz / 2 = 60 MHz.
using Pll2r = Clock<ClockSource::pll_hsi, 250'000'000, 0, HseMode::crystal, PllOutputs{.pll2_r = 120'000'000}>;
static_assert(adc_clock_hz<Pll2r>(AdcClockConfig{.mode = AdcClockMode::kernel, .source = AdcKernelClock::pll2_r,
                                                 .prescaler = AdcPresc::div2}) == 60'000'000u);
static_assert(adc_clock_valid<Pll2r>(AdcClockConfig{.mode = AdcClockMode::kernel, .source = AdcKernelClock::pll2_r,
                                                    .prescaler = AdcPresc::div2}));
static_assert(!adc_clock_valid<Fast>(AdcClockConfig{.mode = AdcClockMode::kernel, .source = AdcKernelClock::hse}));
static_assert(!adc_clock_valid<Fast>(AdcClockConfig{.mode = AdcClockMode::kernel, .source = AdcKernelClock::csi,
                                                   .prescaler = AdcPresc::div4}));   // 1 MHz, below the floor
// Table 21's ceiling per voltage scale: a 64 MHz clock task runs at VOS3,
// where the converter may not exceed 50 MHz - HCLK / 1 and the undivided
// HSI refused, HCLK / 2 accepted; at VOS0 the HSI's 64 MHz is legal.
using Mid = Clock<ClockSource::hsi, 64'000'000>;
static_assert(Mid::regime.scale == VoltageScale::vos3 && Fast::regime.scale == VoltageScale::vos0);
static_assert(adc_scale_max_hz(VoltageScale::vos0) == 125'000'000u &&
              adc_scale_max_hz(VoltageScale::vos3) == 50'000'000u);
static_assert(!adc_clock_valid<Mid>(AdcClockConfig{.mode = AdcClockMode::hclk_div1}));
static_assert(adc_clock_valid<Mid>(AdcClockConfig{.mode = AdcClockMode::hclk_div2}));
static_assert(!adc_clock_valid<Mid>(AdcClockConfig{.mode = AdcClockMode::kernel, .source = AdcKernelClock::hsi,
                                                  .prescaler = AdcPresc::div1}));
static_assert(adc_clock_valid<Mid>(AdcClockConfig{.mode = AdcClockMode::kernel, .source = AdcKernelClock::hsi,
                                                 .prescaler = AdcPresc::div2}));

// The configuration rules.
static_assert(adc_config_valid(AdcConfig{}));
static_assert(!adc_config_valid(AdcConfig{.continuous = true, .discontinuous = 2}));
static_assert(!adc_config_valid(AdcConfig{.discontinuous = 9}));
static_assert(!adc_config_valid(AdcConfig{.left_aligned = true, .oversample = true}));
static_assert(!adc_config_valid(AdcConfig{.oversample = true, .ratio = AdcOversampling::x256}));   // 20 bits
static_assert(adc_config_valid(AdcConfig{.oversample = true, .ratio = AdcOversampling::x256, .shift = 4}));
static_assert(!adc_config_valid(AdcConfig{.oversample = true, .triggered_oversampling = true}));
static_assert(adc_config_valid(AdcConfig{.trigger = AdcTrigger::tim2_trgo, .edge = AdcEdge::rising, .oversample = true,
                                         .triggered_oversampling = true, .resumed_oversampling = true}));
// With the software trigger the sum would never end.
static_assert(!adc_config_valid(AdcConfig{.oversample = true, .triggered_oversampling = true,
                                          .resumed_oversampling = true}));
static_assert(!adc_config_valid(AdcConfig{.oversample = true, .oversample_injected = true}));
static_assert(!adc_config_valid(AdcConfig{.continuous = true, .sampling = AdcSampling::bulb}));
static_assert(!adc_config_valid(AdcConfig{.edge = AdcEdge::falling, .sampling = AdcSampling::trigger_controlled}));
// Trigger-controlled sampling on the software trigger is SWTRIG's, which no
// verb drives: refused; on a rising hardware edge accepted.
static_assert(!adc_config_valid(AdcConfig{.sampling = AdcSampling::trigger_controlled}));
static_assert(adc_config_valid(AdcConfig{.trigger = AdcTrigger::tim2_trgo, .edge = AdcEdge::rising,
                                         .sampling = AdcSampling::trigger_controlled}));
// Table 282: the injected group's code 16 is reserved, the regular one's
// is EXTI15.
static_assert(adc_trigger_code_valid(16) && !adc_injected_trigger_code_valid(16) &&
              !adc_injected_trigger_code_valid(17) && adc_injected_trigger_code_valid(15) &&
              adc_injected_trigger_code_valid(18) && adc_injected_trigger_code_valid(20) == play_triggers);
static_assert(!adc_config_valid(AdcConfig{.trigger = static_cast<AdcTrigger>(17), .edge = AdcEdge::rising}));
static_assert(adc_config_valid(AdcConfig{.trigger = AdcTrigger::play_out7, .edge = AdcEdge::rising}) ==
              play_triggers);
static_assert(!adc_config_valid(AdcConfig{.differential = 1u}));           // DIFSEL[0] is read-only
static_assert(!adc_config_valid(AdcConfig{.differential = 1u << 17}));     // VREFINT is single-ended
static_assert(adc_result_steps(AdcConfig{.oversample = true, .ratio = AdcOversampling::x16, .shift = 2}) ==
              16384u);
static_assert(adc_dual_valid(AdcDual::regular_simultaneous) && !adc_dual_valid(static_cast<AdcDual>(4)));

// The reserve's facts: requests, vectors, internal channels.
static_assert(gpdma_adc_request(1) == 0u && gpdma_adc_request(2) == 1u);
static_assert(adc_input_channel(1, AdcInput::vrefint) == 17u && adc_input_channel(1, AdcInput::temperature) == 16u &&
              adc_input_channel(2, AdcInput::vbat) == 16u && adc_input_channel(2, AdcInput::vddcore) == 17u &&
              adc_input_channel(1, AdcInput::vbat) == 0xFFu);
static_assert(Adc<1>::input_code(AdcInput::vrefint) == 17u && Adc<2>::input_code(AdcInput::vddcore) == 17u);
static_assert(adc_in_pair(1) && adc_in_pair(2) && !adc_in_pair(3));
#if defined(ADC3_BASE)
static_assert(gpdma_adc_request(3) == 142u && adc_input_channel(3, AdcInput::dac1_out1) == 18u &&
              !adc_in_pair(3) && AdcCommon<3>::first == 3u);
#endif

#if defined(STM32H562xx) || defined(STM32H563xx)
// DS14258's map: PA4 and PA5 (the DAC's pads) on 18 and 19, PA5 INN18,
// PA0 INP0 and INN1, PF11 ADC1's 2 and PF13 ADC2's 2.
static_assert(adc_pad_channel(1, 'A', 4) == 18u && adc_pad_channel(2, 'A', 5) == 19u &&
              adc_pad_negative_of(1, 'A', 5) == 18u && adc_pad_negative_of(1, 'A', 0) == 1u);
static_assert(adc_pad_channel(1, 'F', 11) == 2u && adc_pad_channel(2, 'F', 11) == 0xFFu &&
              adc_pad_channel(2, 'F', 13) == 2u && adc_pad_channel(1, 'B', 2) == 0xFFu);
static_assert(adc_channel_differential(1, 18) && adc_channel_differential(1, 1) && !adc_channel_differential(1, 14) &&
              !adc_channel_differential(1, 0));
// 28.4.7's caution across the converters: PA5 (INN18, INP19 on both)
// shadows 19 on ADC1 and ADC2; PA0 (INN1, INP0 on both) shadows 0; PF12,
// ADC1's INN2 alone, shadows ADC1's 6 and nothing on ADC2.
static_assert(adc_shadowed_channels(1, 2, 1u << 18) == (1u << 19) &&
              adc_shadowed_channels(2, 1, 1u << 18) == (1u << 19) &&
              adc_shadowed_channels(1, 1, (1u << 18) | (1u << 1)) == ((1u << 19) | 1u));
static_assert(adc_shadowed_channels(1, 1, 1u << 2) == (1u << 6) && adc_shadowed_channels(1, 2, 1u << 2) == 0u &&
              adc_shadowed_channels(2, 2, 1u << 2) == (1u << 6) && adc_shadowed_channels(1, 2, 0u) == 0u);
static_assert(AnalogIn<Pin<'A', 4>>::channel == 18u && AnalogIn<Pin<'C', 0>>::channel == 10u);
static_assert(AnalogDiff<Pin<'A', 4>, Pin<'A', 5>>::channel == 18u);
#endif

// The sampler's concepts over the converter.
static_assert(AnalogConverter<Adc<1>>);
static_assert(SamplerInput<Adc<1>, AdcInput::vrefint>);
static_assert(SamplerInput<Adc<1>, AnalogIn<Pin<'A', 1>, 1>{}>);

template <uint8_t N>
void verbs() {
    using A = Adc<N>;
    using C = AdcCommon<N>;
    constexpr Fast clock;
    (void)C::clock(clock, AdcClockConfig{});
    (void)C::internal(AdcInput::vrefint, true);
    (void)C::internal(AdcInput::vddcore);
    (void)C::dual(AdcDual::regular_simultaneous, AdcDualDma::half_words, true);
    (void)C::status();
    (void)C::data();
    (void)C::all_disabled();
    (void)A::init(clock, AdcConfig{}, AdcClockConfig{});
    (void)A::regulator_on(clock);
    (void)A::calibrate(true);
    (void)A::set_calibration(0x40, 0x41);
    (void)A::calibration_single();
    (void)A::enable();
    (void)A::configure(AdcConfig{.oversample = true, .ratio = AdcOversampling::x16, .shift = 4});
    (void)A::sample_time(3, AdcSampleTime::c47_5);
    (void)A::conversion_half_cycles(3);
    const uint8_t order[3] = {1, 3, 18};
    (void)A::sequence(order, 3);
    (void)A::sequence_channel(2);
    (void)A::selected();
    A::start();
    (void)A::read();
    (void)A::read_settled(4);
    (void)A::injected_sequence(order, 2, AdcInjectedTrigger::tim15_trgo, AdcEdge::rising);
    A::start_injected();
    (void)A::injected_result(1);
    (void)A::offset(0, 3, 0x100, true, true);
    (void)A::offset_off(0);
    (void)A::watchdog1(100, 4000, true, false, true, 3, 4);
    (void)A::watchdog2(1u << 3, 10, 200);
    (void)A::watchdog_thresholds(1, 0, 4095);
    (void)A::isr();
    A::interrupts(AdcFlag::overrun, true);
    (void)A::vdda_mv(1500);
    (void)A::temperature_centi_c(1000, 3300);
    (void)A::stop();
    (void)A::disable();
    A::release();
    (void)AdcFactory::plausible();
}

void use() {
    verbs<1>();
    verbs<2>();
#if defined(ADC3_BASE)
    verbs<3>();
#endif
    Adc<1>::select(AdcInput::temperature);
    (void)Adc<1>::select_sync(AnalogIn<Pin<'A', 1>, 1>{});
    Adc<1>::claim(AnalogIn<Pin<'A', 1>, 1>{});
}
#endif
