// Family smoke TU: stm32g0/dac.hpp (RM0444 ch. 16). Instantiation only -
// no main(), no hardware.
//
// THE PER-HEADER DIFFERENCE THIS FIXTURE IS FOR: 16.3's own table says
// the G031/G041 have NO DAC, and neither has any x0 value-line part -
// their device headers declare no DAC1_BASE - so on those headers this
// file must compile to the PRESENCE CHECK AND NOTHING ELSE, which is
// what the guard below is, keyed on the header's own symbol. (Spelling
// brio::Dac there is a compile error, and neg/dac_off_the_g031.cpp is
// where that is proven.) Where the DAC does exist it has both channels,
// its own two DMA request lines, and a vector shared with TIM6 and
// LPTIM1.

#include <stdint.h>

#include "stm32g0/device_tables.hpp"
#include "stm32g0/platform.hpp"

using namespace brio;

#if !defined(DAC1_BASE)

static_assert(!dac_present(), "no DAC on this part (16.3)");
static_assert(dac_channels() == 0);

#else

#include "stm32g0/clock.hpp"
#include "stm32g0/dac.hpp"
#include "stm32g0/dma.hpp"
#include "util/analog.hpp"

#include "../st/dac_v2_verbs.hpp"

static_assert(dac_present() && dac_channels() == 2, "two output channels (16.3)");
static_assert(dac_irq() == TIM6_DAC_LPTIM1_IRQn,
              "the DAC's only vector is shared with TIM6 and LPTIM1 (table 61)");
static_assert(Dac::dma_request(0) == 8 && Dac::dma_request(1) == 9,
              "table 55 rows 8 and 9");
static_assert(Dac::steps == 4096);

// The trigger table's holes are real (16.4.2's interconnect table).
static_assert(dac_trigger_valid(DacTrigger::software));
static_assert(dac_trigger_valid(DacTrigger::tim6_trgo));
static_assert(dac_trigger_valid(DacTrigger::exti9));
static_assert(!dac_trigger_valid(static_cast<DacTrigger>(4)), "dac_chx_trg4 is nothing");
static_assert(!dac_trigger_valid(static_cast<DacTrigger>(15)));

// The refusals.
static_assert(dac_channel_config_valid({}));
static_assert(!dac_channel_config_valid({.trigger = static_cast<DacTrigger>(7)}));
// Codes 12 to 15 of the amplitude mean what 11 means; 16 is past the field.
static_assert(dac_channel_config_valid({.amplitude = 15}) && !dac_channel_config_valid({.amplitude = 16}));
// A software trigger raises no DMA request (16.4.8).
static_assert(!dac_channel_config_valid({.triggered = true, .trigger = DacTrigger::software, .dma = true}));
static_assert(!dac_channel_config_valid({.triggered = false, .wave = DacWave::triangle}),
              "16.7.1: a wave generator is only used with TENx set");
static_assert(dac_channel_config_valid({.triggered = true,
                                        .trigger = DacTrigger::tim6_trgo,
                                        .wave = DacWave::triangle,
                                        .amplitude = 5}));

// util/analog.hpp against this converter's full scale.
static_assert(dac_code(1650, Dac::steps, 3300) == 2048);
static_assert(dac_mv(2048, Dac::steps, 3300) == 1650);

using SysClock = Clock<ClockSource::internal, 16'000'000>;   // the reset state

alignas(4) const uint32_t table[4] = {0, 1024, 2048, 3072};

void use() {
    dac_v2_test::common_verbs<Dac, SysClock>({}, DacWave::noise);
    dac_v2_test::pad_verbs<Dac>();
    Dac::claim_pad<Pin<'A', 4>>();   // DAC1_OUT1 (16.3)
    Dac::claim_pad<Pin<'A', 5>>();   // DAC1_OUT2
    dac_v2_test::mode_verbs<Dac, SysClock>();
    dac_v2_test::stream_verbs<Dac, 0, DmaLoopEngine<1, 1, uint32_t>>(table);
    dac_v2_test::stream_verbs<Dac, 1, DmaLoopEngine<1, 2, uint32_t>>(table);
}

#endif
