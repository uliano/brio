// ADC family smoke TU: the clock's rules at the family's two ranges, the
// triggers by name on the two blocks, the pad map, the internal inputs, the
// inputs' types and every verb on every converter the header declares. The
// G411 and the G414 refuse the converter by name (neg/adc_manual_unread.cpp),
// so the verbs are compiled where RM0440 is the part's manual.
#include "stm32g4/adc.hpp"
#include "stm32g4/clock.hpp"
#include "stm32g4/dma.hpp"
#include "util/analog.hpp"
#include "util/analog_sampler.hpp"

using namespace brio;

static_assert(adc_sample_steps(AdcRes::bits12) == 4096u && adc_sar_half_cycles(AdcRes::bits6) == 13u);

#if defined(STM32G431xx) || defined(STM32G441xx) || defined(STM32G471xx) || defined(STM32G473xx) || \
    defined(STM32G474xx) || defined(STM32G483xx) || defined(STM32G484xx) || defined(STM32G491xx) || \
    defined(STM32G4A1xx)

using Reset = Clock<ClockSource::hsi, 16'000'000, PowerRegime::range1>;
using Low = Clock<ClockSource::hsi, 16'000'000, PowerRegime::range2>;

// DS12288 table 66's ceiling, and the two roads.
static_assert(adc_clock_hz<Reset>(AdcClockConfig{}) == 4'000'000u && adc_clock_valid<Reset>(AdcClockConfig{}));
static_assert(adc_clock_valid<Low>(AdcClockConfig{.mode = AdcClockMode::hclk_div1}));
static_assert(adc_clock_hz<Reset>(AdcClockConfig{.mode = AdcClockMode::kernel, .prescaler = AdcPresc::div2}) ==
              8'000'000u);
static_assert(!adc_clock_valid<Reset>(AdcClockConfig{.mode = AdcClockMode::kernel, .prescaler = AdcPresc::div128}));
static_assert(!adc_clock_valid<Reset>(AdcClockConfig{.mode = AdcClockMode::kernel,
                                                    .source = static_cast<AdcKernelClock>(1)}));   // PLL P
#if defined(STM32G474xx)
using Fast = Clock<ClockSource::pll_hsi, 170'000'000>;
static_assert(adc_clock_hz<Fast>(AdcClockConfig{}) == 42'500'000u && adc_clock_valid<Fast>(AdcClockConfig{}));
static_assert(!adc_clock_valid<Fast>(AdcClockConfig{.mode = AdcClockMode::hclk_div2}));   // 85 MHz
#endif

// A trigger is a name: the code is the block's, and what a block does not
// reach is refused on its converters.
static_assert(Stm32g4Adc::trigger_code(1, AdcTrigger::tim6_trgo) == 13u &&
              Stm32g4Adc::trigger_code(3, AdcTrigger::tim6_trgo) == 13u &&
              Stm32g4Adc::trigger_code(2, AdcTrigger::exti11) == 6u &&
              Stm32g4Adc::trigger_code(4, AdcTrigger::exti11) == 0xFFu &&
              Stm32g4Adc::trigger_code(5, AdcTrigger::exti2) == 5u &&
              Stm32g4Adc::injected_trigger_code(1, AdcInjectedTrigger::tim16_oc1) == 27u &&
              Stm32g4Adc::injected_trigger_code(3, AdcInjectedTrigger::hrtim_adc_trg1) == 27u);
constexpr AdcConfig on_exti11{.trigger = AdcTrigger::exti11, .edge = AdcEdge::rising};
static_assert(Adc<1>::config_valid(on_exti11));
static_assert(!adc_config_valid(AdcConfig{.trigger = static_cast<AdcTrigger>(0x1F1F), .edge = AdcEdge::rising}));
#if defined(ADC3_BASE)
static_assert(!Adc<3>::config_valid(on_exti11));
#endif

static_assert(!adc_config_valid(AdcConfig{.differential = 1u}) && !adc_config_valid(AdcConfig{.differential = 1u << 16}));
static_assert(Adc<1>::input_code(AdcInput::vrefint) == 18u && Adc<1>::input_code(AdcInput::temperature) == 16u &&
              Stm32g4Adc::input_channel(2, AdcInput::vrefint) == 0xFFu);
static_assert(Adc<1>::dma_request == 5u && Adc<2>::dma_request == 36u);

#if defined(STM32G474xx)
// DS12288 table 12: one pad, two channels; the negative input is the next
// channel's pad, where figures 84 to 88 give one.
static_assert(adc_pad_channel(1, 'B', 0) == 15u && adc_pad_channel(3, 'B', 0) == 12u &&
              adc_pad_channel(2, 'B', 0) == 0xFFu && adc_pad_channel(2, 'A', 4) == 17u);
static_assert(Adc<1>::input_code(AnalogIn<Pin<'B', 0>>{}) == 15u && Adc<3>::input_code(AnalogIn<Pin<'B', 0>>{}) == 12u);
static_assert(adc_pad_negative_of(1, 'A', 1) == 1u && adc_pad_negative_of(1, 'A', 0) == 0xFFu &&
              adc_pad_negative_of(2, 'A', 4) == 0xFFu && adc_pad_negative_of(1, 'B', 0) == 14u);
static_assert(Adc<1>::input_code(AnalogDiff<Pin<'A', 0>, Pin<'A', 1>>{}) == 1u);
// PA1 is INN1 and INP2 on ADC1 and ADC2 alike; PA3 is ADC1's alone.
static_assert(adc_shadowed_channels(1, 2, 1u << 1) == (1u << 2) && adc_shadowed_channels(1, 2, 1u << 3) == 0u &&
              adc_shadowed_channels(1, 1, 1u << 3) == (1u << 4));
static_assert(AdcCommon<4>::first == 3u && AdcCommon<4>::last == 5u);
static_assert(Stm32g4Adc::pair_master(2) == 1u && Stm32g4Adc::pair_master(4) == 3u && Stm32g4Adc::pair_master(5) == 0u);
#endif

static_assert(AnalogConverter<Adc<1>>);
static_assert(SamplerInput<Adc<1>, AdcInput::vrefint>);
static_assert(SamplerInput<Adc<1>, AnalogIn<Pin<'A', 1>, 2>{}>);

template <uint8_t N>
void verbs() {
    using A = Adc<N>;
    using C = AdcCommon<N>;
    constexpr Reset clock;
    (void)C::clock(clock, AdcClockConfig{.mode = AdcClockMode::kernel, .prescaler = AdcPresc::div1});
    (void)C::internal(AdcInput::vrefint, true);
    (void)C::internal(AdcInput::vbat);
    (void)C::dual(AdcDual::regular_simultaneous, AdcDualDma::half_words, true);
    (void)C::status();
    (void)C::data();
    (void)A::init(clock, AdcConfig{});
    (void)A::set_calibration(0x40, 0x41);
    (void)A::configure(AdcConfig{.oversample = true, .ratio = AdcOversampling::x16, .shift = 4});
    (void)A::sample_time(3, AdcSampleTime::c47_5);
    (void)A::conversion_half_cycles(3);
    const uint8_t order[3] = {1, 3, 18};
    (void)A::sequence(order, 3);
    (void)A::sequence_channel(2);
    (void)A::read();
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
    A::release();
    A::reset();
}

alignas(4) uint16_t ring[64];
void stream() {
    using Engine = DmaRxEngine<1, 1, uint16_t>;
    (void)Adc<1>::claim_stream<Engine>(ring);
    (void)Engine::start();
    Adc<1>::start();
    (void)Adc<1>::restart_stream<Engine>();
    using Block = DmaRxEngine<2, 1, uint16_t>;
    Block::arm(Adc<2>::data_address(), Adc<2>::dma_request);
}

void use() {
    stream();
    verbs<1>();
    verbs<2>();
#if defined(ADC3_BASE)
    verbs<3>();
#endif
#if defined(ADC4_BASE)
    verbs<4>();
    verbs<5>();
#endif
    (void)AdcFactory::plausible();
    Adc<1>::select(AdcInput::temperature);
    (void)Adc<1>::select_sync(AnalogIn<Pin<'A', 1>, 2>{});
    Adc<1>::claim(AnalogIn<Pin<'A', 1>, 2>{});
}
#endif
