// DAC family smoke TU: the vocabulary (the triggers of table 306, the
// four modes this part implements, the waves, HFSEL), the configuration
// rules, every verb of both channels, and the stream over a loop engine
// (stm32h5/dma.hpp's DmaLoopEngine, util/block_stream.hpp's BlockPlayer),
// on every RM0481 class. The H503 and the H5Ex/H5Fx refuse the converter
// by name (neg/dac_manual_unread.cpp).
#include "stm32h5/clock.hpp"
#include "stm32h5/dac.hpp"
#include "stm32h5/dma.hpp"
#include "util/block_stream.hpp"

#include "../st/dac_v2_verbs.hpp"

using namespace brio;

static_assert(dac_trigger_valid(DacTrigger::tim6_trgo) && !dac_trigger_valid(static_cast<DacTrigger>(9)) &&
              !dac_trigger_valid(static_cast<DacTrigger>(10)));
static_assert(dac_trigger_valid(DacTrigger::play_out11) == play_triggers);
static_assert(dac_mode_valid(DacMode::pad_buffered) && dac_mode_valid(DacMode::sample_hold_unbuffered) &&
              !dac_mode_valid(static_cast<DacMode>(1)) && !dac_mode_valid(static_cast<DacMode>(7)));
static_assert(dac_mode_buffered(DacMode::sample_hold_buffered) && !dac_mode_buffered(DacMode::pad_unbuffered));
static_assert(dac_wave_amplitude(0) == 1u && dac_wave_amplitude(11) == 4095u && dac_wave_amplitude(15) == 4095u);
static_assert(dac_hfsel(250'000'000u) == 2u && dac_hfsel(100'000'000u) == 1u && dac_hfsel(32'000'000u) == 0u);
// Table 308's ">= 160 MHz" and ">= 80 MHz": the higher code at the boundary.
static_assert(dac_hfsel(160'000'000u) == 2u && dac_hfsel(80'000'000u) == 1u && dac_hfsel(79'999'999u) == 0u);
static_assert(dac_update_cycles(250'000'000u) == 7u);
static_assert(dac_channel_config_valid(DacChannelConfig{}));
static_assert(!dac_channel_config_valid(DacChannelConfig{.wave = DacWave::triangle}));       // no trigger
static_assert(!dac_channel_config_valid(DacChannelConfig{.trigger_enable = true, .dma = true}));   // software trigger
static_assert(dac_channel_config_valid(
    DacChannelConfig{.trigger_enable = true, .trigger = DacTrigger::tim2_trgo, .dma = true, .dma_double = true}));
static_assert(!dac_channel_config_valid(DacChannelConfig{.dma_double = true}));
static_assert(dac_channel_config_valid(DacChannelConfig{.trigger_enable = true, .amplitude = 15}) &&
              !dac_channel_config_valid(DacChannelConfig{.trigger_enable = true, .amplitude = 16}));
static_assert(!dac_channel_config_valid(DacChannelConfig{.mode = static_cast<DacMode>(3)}));   // no way inside
static_assert(DacFlag::underrun(1) == DAC_SR_DMAUDR2 && DacFlag::ready(0) == DAC_SR_DAC1RDY &&
              DacFlag::calibration(1) == DAC_SR_CAL_FLAG2 && DacFlag::busy(0) == DAC_SR_BWST1 &&
              DacFlag::double_b(1) == DAC_SR_DORSTAT2);

#if !defined(STM32H503xx) && !defined(STM32H5E4xx) && !defined(STM32H5E5xx) && !defined(STM32H5F4xx) && \
    !defined(STM32H5F5xx)
static_assert(gpdma_dac_request(0) == 2u && gpdma_dac_request(1) == 3u && Dac::dma_request(1) == 3u);
using Player = DmaLoopEngine<1, 2, uint32_t>;
static_assert(BlockPlayer<Player>);
alignas(4) const uint32_t table[8] = {0, 512, 1024, 1536, 2048, 2560, 3072, 3584};

void use() {
    using SysClock = Clock<ClockSource::pll_hsi, 250'000'000>;
    dac_v2_test::common_verbs<Dac, SysClock>({}, DacWave::noise);
    dac_v2_test::pad_verbs<Dac>();
    Dac::claim_pad<Pin<'A', 5>>();
    dac_v2_test::mode_verbs<Dac, SysClock>();
    dac_v2_test::rate_verbs<Dac, SysClock>();
    static_assert(Dac::update_cycles(SysClock{}) == 7u);
    Dac::hold_clock(DacHoldClock::lsi);
    dac_v2_test::stream_verbs<Dac, 0, Player>(table);
    (void)Player::laps();
    (void)Player::remaining();
    (void)Player::service();
    (void)Player::complete();
}

#endif
