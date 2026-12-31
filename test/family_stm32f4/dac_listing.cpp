// The listing of docs/stm32f4/dac.md, as the page prints it, on the parts
// whose manual gives the DMA's places.
#include <stdint.h>

#include <span>

#include "stm32f4xx.h"

#if defined(STM32F446xx) || defined(STM32F429xx) || defined(STM32F469xx)

#include "stm32f4/dac.hpp"
#include "stm32f4/dma.hpp"

using DacStream = brio::DmaTxEngine<1, 5, 7, uint32_t>;   // channel 0's place
static_assert(brio::Dac::engine_placed<DacStream>(0));
static_assert(brio::dma_claim<brio::DmaSlotId<1, 5>,
                              brio::DmaOwner<brio::DmaPeriph::dac, 1, brio::DmaSignal::tx>>);
alignas(4) uint32_t table[8];                             // one code a word, filled before

bool play_once() {
    brio::DacChannelConfig cfg{};
    cfg.triggered = true;
    cfg.trigger = brio::DacTrigger::exti9;                // or a timer's TRGO
    cfg.dma = true;
    if (!brio::Dac::configure(0, cfg)) {
        return false;
    }
    (void)brio::Dac::write(0, static_cast<uint16_t>(table[0]));
    brio::Dma<1>::init();
    DacStream::arm(brio::Dac::data_address_12r(0));
    return DacStream::start(std::span<const uint32_t>(table).subspan(1)) && brio::Dac::enable(0, true);
}

#endif
