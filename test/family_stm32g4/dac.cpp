// DAC family smoke TU: the STM32G4's table for the converters of RM0440
// ch. 22, checked, and the driver's every verb (test/st/dac_v2_verbs.hpp)
// instantiated on each converter the header declares: DAC1 and DAC3
// everywhere, DAC2 and DAC4 on the parts of table 183. A part whose manual
// was not read has the reserve's facts and no driver
// (neg/dac_manual_unread.cpp).
#include "stm32g4/clock.hpp"
#include "stm32g4/dac.hpp"

#include "../st/dac_v2_verbs.hpp"

using namespace brio;

using SysClock = Clock<ClockSource::hsi, 16'000'000>;   // the reset state: every header has it

// ---- the reserve ------------------------------------------------------------

static_assert(dac_present(1) && dac_present(3) && !dac_present(0) && !dac_present(5));
static_assert(dac_channels(1) == 2 && dac_channels(3) == 2 && dac_channels(5) == 0);
// Table 183: two parts of the family, four converters or two.
static_assert(dac_present(2) == dac_present(4) && dac_channels(2) == (dac_present(2) ? 1 : 0));
static_assert(dac_clock_mask(1) == RCC_AHB2ENR_DAC1EN && dac_clock_mask(3) == RCC_AHB2ENR_DAC3EN);
static_assert(RCC_AHB2ENR_DAC1EN == RCC_AHB2RSTR_DAC1RST && RCC_AHB2ENR_DAC3EN == RCC_AHB2RSTR_DAC3RST);
static_assert(dac_irq(1) == 54 && dac_irq(3) == 54);
static_assert(dac_dma_request(1, 0) == 6 && dac_dma_request(1, 1) == 7 && dac_dma_request(3, 0) == 102 &&
              dac_dma_request(3, 1) == 103);
#if defined(DAC2_BASE)
static_assert(dac_clock_mask(2) == RCC_AHB2ENR_DAC2EN && dac_clock_mask(4) == RCC_AHB2ENR_DAC4EN);
static_assert(RCC_AHB2ENR_DAC2EN == RCC_AHB2RSTR_DAC2RST && RCC_AHB2ENR_DAC4EN == RCC_AHB2RSTR_DAC4RST);
static_assert(dac_irq(2) == 55 && dac_irq(4) == 55);
static_assert(dac_dma_request(2, 0) == 41 && dac_dma_request(2, 1) == 0 && dac_dma_request(4, 0) == 104 &&
              dac_dma_request(4, 1) == 105);
#endif

// ---- the triggers, converter by converter (tables 186 to 189) -----------------

static_assert(dac_trigger_valid(1, DacTrigger::tim8_trgo) && !dac_trigger_valid(1, DacTrigger::tim1_trgo));
static_assert(!dac_trigger_valid(3, DacTrigger::tim8_trgo) && dac_trigger_valid(3, DacTrigger::tim1_trgo));
static_assert(dac_step_trigger_valid(4, DacStepTrigger::tim8_trgo) &&
              !dac_step_trigger_valid(3, DacStepTrigger::tim8_trgo));
static_assert(dac_trigger_valid(1, DacTrigger::hrtim_trg1) == hrtim_present &&
              dac_trigger_valid(4, DacTrigger::hrtim_trg1) == hrtim_present &&
              !dac_trigger_valid(1, DacTrigger::hrtim_trg2) && !dac_trigger_valid(2, DacTrigger::hrtim_trg3) &&
              dac_trigger_valid(3, DacTrigger::hrtim_trg3) == hrtim_present);
static_assert(dac_trigger_valid(1, DacTrigger::hrtim_reset6) == hrtim_present &&
              dac_step_trigger_valid(1, DacStepTrigger::hrtim_step6) == hrtim_present);
// The step list ends at code 14.
static_assert(!dac_step_trigger_valid(1, static_cast<DacStepTrigger>(15)));
// A code comes back as the name of the converter it was read from.
static_assert(Stm32g4Dac<3>::trigger_from(1) == DacTrigger::tim1_trgo &&
              Stm32g4Dac<1>::trigger_from(1) == DacTrigger::tim8_trgo &&
              Stm32g4Dac<2>::trigger_from(15) == DacTrigger::hrtim_trg2 &&
              Stm32g4Dac<3>::trigger_from(15) == DacTrigger::hrtim_trg3 &&
              Stm32g4Dac<4>::trigger_from(15) == DacTrigger::hrtim_trg1);
static_assert(Stm32g4Dac<3>::trigger_code(DacTrigger::hrtim_trg3) == 15u &&
              Stm32g4Dac<3>::trigger_code(DacTrigger::tim1_trgo) == 1u);

// ---- the settings a converter refuses --------------------------------------------

static_assert(dac_channel_config_valid<1>({}));
// The fast converters have neither pad nor buffer, and their default setting
// asks for neither.
static_assert(dac_channel_config_valid<3>({}) && DacChannelConfig<3>{}.mode == DacMode::internal_unbuffered);
static_assert(!dac_channel_config_valid<3>({.mode = DacMode::pin_unbuffered}));
static_assert(!dac_channel_config_valid<3>({.mode = DacMode::pin_and_internal_buffered}));
static_assert(!dac_channel_config_valid<1>({.wave = DacWave::noise}));   // no trigger
static_assert(!dac_channel_config_valid<1>({.triggered = true, .trigger = DacTrigger::tim1_trgo}));
static_assert(!dac_channel_config_valid<1>({.triggered = true, .trigger = DacTrigger::software, .dma = true}));
// A ramp and sample-and-hold exclude each other (22.4.12).
static_assert(!dac_channel_config_valid<1>({.mode = DacMode::sample_hold_pin_buffered, .triggered = true,
                                            .wave = DacWave::sawtooth}));

#if defined(STM32G411xB) || defined(STM32G411xC) || defined(STM32G414xx) || defined(STM32GBK1CB)
static_assert(!Stm32g4Dac<1>::known());
#else
static_assert(Stm32g4Dac<1>::known());

void slow_converter() {
    using D = Dac<1>;
    dac_v2_test::common_verbs<D, SysClock>({}, DacWave::triangle);
    dac_v2_test::pad_verbs<D>();
    D::claim_pad<Pin<'A', 5>>();
    dac_v2_test::mode_verbs<D, SysClock>();
    dac_v2_test::rate_verbs<D, SysClock>();
    dac_v2_test::sawtooth_verbs<D>(DacSawtooth<1>{});
    static_assert(D::dma_request(1) == 7);
}

void fast_converter() {
    using D = Dac<3>;
    static_assert(D::channels == 2);
    dac_v2_test::common_verbs<D, SysClock>({.mode = DacMode::internal_unbuffered}, DacWave::sawtooth);
    dac_v2_test::mode_verbs<D, SysClock>();
    dac_v2_test::rate_verbs<D, SysClock>();
    dac_v2_test::sawtooth_verbs<D>(DacSawtooth<3>{.restart = DacTrigger::tim1_trgo});
}

#if defined(DAC2_BASE)
void one_channel() {
    using D = Dac<2>;
    static_assert(D::channels == 1);
    dac_v2_test::common_verbs<D, SysClock>({}, DacWave::noise);
    dac_v2_test::pad_verbs<D>();
    D::claim_pad<Pin<'A', 6>>();
    dac_v2_test::mode_verbs<D, SysClock>();
    dac_v2_test::rate_verbs<D, SysClock>();
    dac_v2_test::sawtooth_verbs<D>(DacSawtooth<2>{});
}
void fourth() {
    using D = Dac<4>;
    dac_v2_test::common_verbs<D, SysClock>({.mode = DacMode::internal_unbuffered}, DacWave::sawtooth);
    dac_v2_test::mode_verbs<D, SysClock>();
    dac_v2_test::rate_verbs<D, SysClock>();
    dac_v2_test::sawtooth_verbs<D>(DacSawtooth<4>{});
}
#endif
// ---- the listing of docs/stm32g4/dac.md ---------------------------------------------

namespace listing {

constexpr SysClock clock;

using Ramp = brio::Dac<3>;

bool ramp_setup() {
    if (!Ramp::init(clock)) {
        return false;
    }
    brio::DacChannelConfig<3> cfg{};                      // inside the chip: no pad
    cfg.triggered = true;
    cfg.wave = brio::DacWave::sawtooth;
    return Ramp::configure(0, cfg) &&
           Ramp::sawtooth(0, {.start = 3000, .slope = 40, .rising = false,
                              .restart = brio::DacTrigger::tim15_trgo,
                              .step = brio::DacStepTrigger::tim7_trgo}) &&
           Ramp::enable(0, true);
}

} // namespace listing

#endif
