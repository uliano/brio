// The listing of docs/stm32h5/dac.md, and of docs/st/dac_v2.md the one that
// takes this family's name of a mode, as those pages print them. A unit of
// its own: a DMA channel has one owner in a unit, and dac.cpp gives them to
// others.
#include <stdint.h>

#include "stm32h5xx.h"

#if !defined(STM32H503xx) && !defined(STM32H5E4xx) && !defined(STM32H5E5xx) && !defined(STM32H5F4xx) && \
    !defined(STM32H5F5xx)

#include "stm32h5/clock.hpp"
#include "stm32h5/dac.hpp"
#include "stm32h5/dma.hpp"
#include "stm32h5/tim.hpp"

constexpr brio::Clock<brio::ClockSource::pll_hsi, 250'000'000> clock;

bool hold_level(uint16_t code) {
    (void)brio::Dac::write(0, code);
    if (!brio::Dac::configure(0, {.mode = brio::DacMode::sample_hold_buffered})) {
        return false;
    }
    for (uint32_t i = 0; brio::Dac::busy(0) && i < 100'000u; ++i) {   // some 100 us, bounded
    }
    return brio::Dac::sample_hold(0, 10, 200, 5) &&                   // false while busy() stands
           brio::Dac::enable(0, true);
}

using Player = brio::DmaLoopEngine<1, 0, uint32_t>;  // GPDMA1 channel 0, a word a sample
alignas(4) uint32_t ramp[26];                         // one code a word

bool play() {
    using T2 = brio::Tim<2>;
    T2::init();
    if (!T2::configure({.prescaler = 0, .period = 499}) || !T2::master(brio::TimMasterMode::update)) {
        return false;
    }
    if (!brio::Dac::init(clock)) {
        return false;
    }
    brio::Dac::claim_pad(0);
    if (!brio::Dac::configure(0, {.trigger_enable = true, .trigger = brio::DacTrigger::tim2_trgo, .dma = true}) ||
        !brio::Dac::claim_stream<0, Player>(ramp) || !brio::Dac::enable(0, true) || !Player::start(ramp)) {
        return false;
    }
    T2::enable(true);                                 // each update: a sample out, then the next one asked
    return true;
}

// The channel's vector: claim_stream() enabled its interrupt line, so it
// must be bound.
extern "C" void GPDMA1_Channel0_IRQHandler() {
    const uint8_t f = Player::service();
    if ((f & Player::flag_error) != 0u) {
        (void)Player::abandon();                      // a transfer error: counted, the channel reset
    } else if ((f & Player::flag_complete) != 0u) {
        (void)Player::complete();                     // a lap counted
    }
}

#endif
