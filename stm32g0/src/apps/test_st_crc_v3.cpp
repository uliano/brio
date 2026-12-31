// test_st_crc_v3 (stm32g0) - the suite of ST's CRC calculation unit,
// version 3, on an STM32G0.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/crc_v3_suite.hpp; the driver under test is brio/st/crc_v3.hpp
// through this family's table (brio/stm32g0/crc.hpp). This file states the
// DMA channel that feeds the unit, DMA1's channel 1; the clock, the counter
// and the console are the family's desk (test/st/desk_stm32g0.hpp).
//
// NOTHING TO WIRE: the unit has no pad. The letter of the byte and half-word
// swaps skips itself: no STM32G0 has them.
//
// build: boards = g0b1cb,g0b1re,g071rb,g031k8
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_stm32g0.hpp"
#include "../../../test/st/crc_v3_suite.hpp"
#include "stm32g0/crc.hpp"
#include "stm32g0/dma.hpp"

namespace {

using namespace brio;

struct CrcFeed {};   // no request paces the channel: a tag owns it
static_assert(dma_claim<DmaSlotId<1, 1>, CrcFeed>);

struct Desk : Stm32g0Desk {
    using Chip = Stm32g0Crc;

    static bool feed_by_dma(volatile void* to, const void* from, uint32_t bytes, uint8_t beat) {
        using Channel = DmaChannel<1, 1>;
        const DmaWidth width = beat == 1u ? DmaWidth::byte : beat == 2u ? DmaWidth::half : DmaWidth::word;
        Dma<1>::bus_clock(true);
        Dma<1>::reset();
        // Memory to memory, so the "peripheral" is the source and advances.
        const bool ready = Channel::prepare({.peripheral = const_cast<void*>(from),
                                             .memory = to,
                                             .count = static_cast<uint16_t>(bytes / beat),
                                             .config = {.direction = DmaDirection::peripheral_to_memory,
                                                        .memory_to_memory = true,
                                                        .peripheral_increment = true,
                                                        .memory_increment = false,
                                                        .peripheral_width = width,
                                                        .memory_width = width}});
        if (!ready || !Channel::enable(true)) {
            return false;
        }
        // A beat is a handful of cycles; sixty-four of them for each byte is far
        // past the slowest.
        const uint32_t t0 = cycles();
        while (!Channel::flag(DmaFlag::complete) && cycles() - t0 < 64u * bytes) {
        }
        const bool over = Channel::flag(DmaFlag::complete);
        Channel::stop();
        return over;
    }
};
using Suite = CrcV3Suite<Desk>;

} // namespace

extern "C" void BRIO_STM32G0_USART2_HANDLER() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_crc_v3 - ST's CRC calculation unit, version 3, on an STM32G0");
    Suite::letters();
    Desk::serve();
}
