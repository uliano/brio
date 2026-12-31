// The digital-to-analog converter's family smoke TU (RM0090 ch. 14, RM0390
// ch. 14; the F401, F411 and F412 have no converter, and RM0383 no chapter
// of it). The vocabulary is every part's; the resource exists only where the
// header declares the block (neg/dac_absent_block.cpp), and there the
// driver's every verb is instantiated (test/st/dac_v2_verbs.hpp).
#include "stm32f4/clock.hpp"
#include "stm32f4/dac.hpp"
#include "stm32f4/dma.hpp"
#include "stm32f4/dma_engine.hpp"
#include "util/analog.hpp"

#include "../st/dac_v2_verbs.hpp"

using namespace brio;

using SysClock = Clock<ClockSource::hsi, 16'000'000>;   // the reset state: every header has it

// ---- the triggers and the pads ---------------------------------------------------

static_assert(dac_trigger_valid(DacTrigger::software) && dac_trigger_valid(DacTrigger::exti9));
static_assert(dac_trigger_timer(DacTrigger::tim6_trgo) == 6);
static_assert(dac_trigger_timer(DacTrigger::exti9) == 0);
static_assert(dac_exti_line == 9);
static_assert(dac_pad_port(0) == 'A' && dac_pad_pin(0) == 4);
static_assert(dac_pad_port(1) == 'A' && dac_pad_pin(1) == 5);
static_assert(dac_trigger_valid(DacTrigger::tim7_trgo) == tim_present(7));
static_assert(dac_trigger_valid(DacTrigger::tim8_trgo) == tim_present(8));

// ---- the settings a channel refuses -------------------------------------------------

constexpr DacChannelConfig dac_default{};
static_assert(dac_channel_config_valid(dac_default));
constexpr DacChannelConfig wave_untriggered{.wave = DacWave::triangle};
static_assert(!dac_channel_config_valid(wave_untriggered),
              "14.5.1: WAVEx is only used with TENx set");
constexpr DacChannelConfig dma_on_software{.triggered = true,
                                           .trigger = DacTrigger::software,
                                           .dma = true};
static_assert(!dac_channel_config_valid(dma_on_software),
              "14.3.7: a software trigger raises no DMA request");
constexpr DacChannelConfig amplitude_off_the_field{
    .triggered = true, .wave = DacWave::noise, .amplitude = 16};
static_assert(!dac_channel_config_valid(amplitude_off_the_field));

// ---- the block and its channels --------------------------------------------------------
//
// Two authorities: the block from the HEADER, the count from the MANUAL - so
// a part whose manual was not read has the block and one usable channel.

static_assert(dac_present() == (dac_channel_facts().channels != 0u));
static_assert(!dac_channel_facts().known || dac_channel_facts().channels == 2u);
static_assert(dac_channel_facts().known || dac_channel_facts().channels <= 1u);

// ---- the DMA's places -------------------------------------------------------------------

static_assert(dac_dma_placements(0).known == (dac_present() && dac_channel_facts().known));
static_assert(!dac_dma_placements(0).known || dac_dma_placements(0).count == 1);
static_assert(dac_dma_placement_valid(0, 1, 5, 7) == dac_dma_placements(0).known,
              "RM0090 table 43: DAC1 is DMA1's stream 5, channel 7");
static_assert(dac_dma_placement_valid(1, 1, 6, 7) == dac_dma_placements(1).known);
static_assert(!dac_dma_placement_valid(0, 2, 0, 0), "an ADC cell is not the DAC's");

#if defined(DAC_BASE)
using DacStream = DmaTxEngine<1, 5, 7, uint32_t>;
static_assert(Dac::engine_placed<NoDmaEngine>(0));
static_assert(Dac::engine_placed<DacStream>(0) == dac_dma_placements(0).known);
static_assert(!Dac::engine_placed<DacStream>(1), "stream 5 is channel 1's, not channel 2's");
static_assert(Dac::dma_placements(0).known == dac_dma_placements(0).known);

static_assert(Dac::channels == dac_channel_facts().channels);
static_assert(Dac::irq() == TIM6_DAC_IRQn);
static_assert(dac_code(1650, Dac::steps, 3300) == 2048);

void dac_verbs() {
    dac_v2_test::common_verbs<Dac, SysClock>(dac_default, DacWave::noise);
    dac_v2_test::pad_verbs<Dac>();
    Dac::claim_pad<Pin<'A', 4>>();
}

#endif
