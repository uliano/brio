// test_st_crc_v3 (stm32h5) - the suite of ST's CRC calculation unit,
// version 3, on an STM32H5.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/crc_v3_suite.hpp; the driver under test is brio/st/crc_v3.hpp
// through this family's table (brio/stm32h5/crc.hpp). This file states the
// DMA channel that feeds the unit, GPDMA1's channel 0; the clock, the counter
// and the console are the family's desk (test/st/desk_stm32h5.hpp).
//
// NOTHING TO WIRE: the unit has no pad. The letter of the byte and half-word
// swaps skips itself on a part without them (RM0481 19.3).
//
// build: boards = h562rg,h562vg,h523ce
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_stm32h5.hpp"
#include "../../../test/st/crc_v3_suite.hpp"
#include "stm32h5/crc.hpp"
#include "stm32h5/dma.hpp"

namespace {

using namespace brio;

struct CrcFeed {};   // no request paces the channel: a tag owns it
static_assert(dma_claim<DmaSlotId<1, 0>, CrcFeed>);

struct Desk : Stm32h5Desk {
    using Chip = Stm32h5Crc;

    static bool feed_by_dma(volatile void* to, const void* from, uint32_t bytes, uint8_t beat) {
        using Channel = DmaChannel<1, 0>;
        const DmaWidth width = beat == 1u ? DmaWidth::byte : beat == 2u ? DmaWidth::half : DmaWidth::word;
        Dma<1>::init();
        const bool loaded = Channel::load({.source = reinterpret_cast<uintptr_t>(from),
                                           .destination = reinterpret_cast<uintptr_t>(to),
                                           .bytes = bytes,
                                           .source_width = width,
                                           .destination_width = width,
                                           .destination_increment = false});
        if (!loaded) {
            return false;
        }
        Channel::enable();
        // A beat is a handful of cycles; sixty-four of them for each byte is far
        // past the slowest.
        const uint32_t t0 = cycles();
        while ((Channel::flags() & (DmaFlag::complete | DmaFlag::error)) == 0u && cycles() - t0 < 64u * bytes) {
        }
        const bool over = (Channel::flags() & DmaFlag::complete) != 0u;
        (void)Channel::reset();
        return over;
    }
};
using Suite = CrcV3Suite<Desk>;

} // namespace

extern "C" void USART1_IRQHandler() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_crc_v3 - ST's CRC calculation unit, version 3, on an STM32H5");
    Suite::letters();
    Desk::serve();
}
