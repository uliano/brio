// The listings of docs/st/dac_v2.md, with the names of a family that has one
// converter, and of docs/stm32g0/dac.md, as those pages print them. A unit of
// its own: a DMA channel has one owner in a unit, and dac.cpp gives them to
// others.
#include <stdint.h>

#include "stm32g0/clock.hpp"
#include "stm32g0/device_tables.hpp"

#if defined(DAC1_BASE)

#include "stm32g0/dac.hpp"
#include "stm32g0/dma.hpp"
#include "stm32g0/tim.hpp"
#include "util/analog.hpp"

constexpr brio::Clock<brio::ClockSource::pll, 64'000'000> clock;

bool dac_setup() {
    if (!brio::Dac::init(clock)) {
        return false;
    }
    brio::Dac::claim_pad(0);                                            // PA4 to analog mode
    (void)brio::Dac::write(0, 0);                                       // a code before the mode
    return brio::Dac::configure(0, {}) && brio::Dac::enable(0, true);   // the pad, buffered
}

bool set_level(uint16_t mv, uint16_t vref_mv) {
    return brio::Dac::write(0, brio::dac_code(mv, brio::Dac::steps, vref_mv));   // one store
}

void held() {
    brio::DacChannelConfig cfg{};
    cfg.triggered = true;                          // trigger_enable on the STM32H5
    cfg.trigger = brio::DacTrigger::software;
    (void)brio::Dac::write(0, 0);                  // before the mode: ES0418 2.7.1
    (void)brio::Dac::configure(0, cfg);
    (void)brio::Dac::enable(0, true);
    (void)brio::Dac::write(0, 0x777);              // the output does not move
    (void)brio::Dac::trigger(0);                   // now it does
}

void both_at_once() {
    (void)brio::Dac::write_dual(0x111, 0x222);     // both set as above
    brio::Dac::trigger_both();
}

void triangle() {
    brio::DacChannelConfig cfg{};
    cfg.triggered = true;
    cfg.trigger = brio::DacTrigger::tim6_trgo;     // a step at every update of TIM6
    cfg.wave = brio::DacWave::triangle;
    cfg.amplitude = 9;                             // up to 1023 codes above the level
    (void)brio::Dac::write(0, 1000);               // the level, and before the mode: ES0418 2.7.1
    (void)brio::Dac::configure(0, cfg);
    (void)brio::Dac::enable(0, true);
}

using Player = brio::DmaLoopEngine<1, 1, uint32_t>;   // DMA1 channel 1, a word a sample
alignas(4) uint32_t wave[16];

bool play() {
    using T6 = brio::Tim<6>;
    T6::init();
    if (!T6::configure({.prescaler = 0, .period = 639}) || !T6::master(brio::TimMasterMode::update)) {
        return false;
    }
    if (!brio::Dac::init(clock)) {
        return false;
    }
    brio::Dac::claim_pad(0);
    (void)brio::Dac::write(0, 0);                     // a code before the mode: ES0418 2.7.1
    if (!brio::Dac::configure(0, {.triggered = true, .trigger = brio::DacTrigger::tim6_trgo, .dma = true}) ||
        !brio::Dac::claim_stream<0, Player>(wave) || !brio::Dac::enable(0, true) || !Player::start(wave, 16)) {
        return false;
    }
    T6::enable(true);                                 // each update: a sample out, then the next one asked
    return true;
}

#endif
