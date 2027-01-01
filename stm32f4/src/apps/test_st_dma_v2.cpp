// test_st_dma_v2 (stm32f4) - the suite of ST's DMA controller, version 2, on
// an STM32F4.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/dma_v2_suite.hpp; the driver under test is brio/st/dma_v2.hpp
// through this family's table (brio/stm32f4/dma.hpp). This file states the
// requester and the vectors, one a stream; the clock, the counter and the
// console are the family's desk (test/st/desk_stm32f4.hpp).
//
// NO WIRE. The requester is a USART in single-wire mode on one pad, its
// pull-up on, which nothing may drive and nothing may hold low. Two of the pads
// are on a net of the board's table (test/st/nets_stm32f4.hpp), whose other
// pads are released; a pull-up on the wire does it no harm:
//
//   STM32F446RE   USART6 on PC6, of the net `scl`
//   STM32F411CE   USART2 on PA2, of the net `tx_rx`
//   STM32F429ZI   USART2 on PD5
//   STM32F469NI   USART6 on PG14, the Arduino header's D1: that connector empty
//
// The console is the board's own USART on interrupts and takes no stream. The
// address no DMA access reaches is 0x10000000: reserved on the STM32F411 and
// the STM32F446, and on the STM32F429 and the STM32F469 the core coupled
// memory, which only the core's data bus reaches (RM0090 2.3.1).
//
// build: boards = f429zi,f446re,f411ce,f469ni
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_stm32f4.hpp"
#include "../../../test/st/dma_v2_suite.hpp"
#include "../../../test/st/nets_stm32f4.hpp"
#include "stm32f4/dma.hpp"

namespace {

using namespace brio;

/// The first cell of the part's table a request of the USART sits on.
template <uint8_t usart, bool transmit>
consteval DmaV2Cell cell() {
    constexpr DmaPlacements all = usart_dma_placements(usart, transmit);
    static_assert(all.known && all.count != 0u, "this part's table gives the USART no such request");
    return {all.at[0].controller, all.at[0].stream, all.at[0].channel};
}

/// A USART as the suite's requester: single-wire mode joins its receiver to
/// its transmitter inside the chip (RM0090 30.3.10), and the pad, released
/// between two blocks, is held high by its pull.
template <uint8_t usart, PinSel pad>
struct StreamPort {
    using U = Usart<usart>;
    using Pad = Nets::PinOf<pad>;

    static constexpr DmaV2Cell tx_cell = cell<usart, true>();
    static constexpr DmaV2Cell rx_cell = cell<usart, false>();
    /// The desk counts in the core's cycles and BRR in the bus's.
    static constexpr uint32_t ratio = Stm32f4Desk::Clock::hz / apb_hz(Stm32f4Desk::Clock{}, usart_on_apb2(usart));
    /// Twice the least BRR takes (16): a pad and a pull, and no clean edge.
    static constexpr uint32_t shortest_bit = 32u * ratio;

    static bool open(uint32_t bit) {
        U::bus_clock(true);
        U::reset();
        Pad::function(pad.function, {.pull = PinPull::up, .speed = PinSpeed::high});
        const uint32_t brr = (bit + ratio - 1u) / ratio;
        const bool ok = brr <= 0xFFFFu && U::configure(UartFormat{}, static_cast<uint16_t>(brr)) && U::half_duplex(true);
        U::transmitter(true);
        U::receiver(true);
        bit_ = bit;
        U::enable(true);
        return ok;
    }
    static void close() {
        U::bus_clock(true);
        U::reset();
        U::bus_clock(false);
        Pad::release();
    }
    static volatile void* tx() { return U::data_address(); }
    static volatile void* rx() { return U::data_address(); }
    static void ask_tx(bool on) { U::dma_transmit(on); }
    static void ask_rx(bool on) { U::dma_receive(on); }
    /// At rest: the data register empty for longer than the frame before it
    /// can last. TC does not say so here: only a read of SR and then a write
    /// of DR clears it (RM0090 30.6.1), and a block that follows another with
    /// no such read finds it still standing.
    static bool sent() {
        const uint32_t t0 = Stm32f4Desk::cycles();
        while (Stm32f4Desk::cycles() - t0 < 12u * bit_) {
            if (!U::tx_empty()) {
                return false;
            }
        }
        return true;
    }
    static bool overrun() { return U::flag(UsartFlag::ore); }
    static void drain() { U::clear_by_read(); }

private:
    static inline uint32_t bit_ = shortest_bit;
};

struct Desk : Stm32f4Desk {
    using Chip = Stm32f4Dma;
#if defined(STM32F446xx)
    using Port = StreamPort<6, Nets::third(Net::scl, PinFunction::af8)>;
#elif defined(STM32F411xE)
    using Port = StreamPort<2, Nets::near(Net::tx_rx, PinFunction::af7)>;
#elif defined(STM32F469xx)
    using Port = StreamPort<6, Nets::bare('G', 14, PinFunction::af8)>;
#else
    using Port = StreamPort<2, Nets::bare('D', 5, PinFunction::af7)>;
#endif
    static volatile void* reserved() { return reinterpret_cast<volatile void*>(0x1000'0000u); }
};
using Suite = DmaV2Suite<Desk>;

} // namespace

extern "C" void DMA1_Stream0_IRQHandler() { Suite::isr(); }
extern "C" void DMA1_Stream1_IRQHandler() { Suite::isr(); }
extern "C" void DMA1_Stream2_IRQHandler() { Suite::isr(); }
extern "C" void DMA1_Stream3_IRQHandler() { Suite::isr(); }
extern "C" void DMA1_Stream4_IRQHandler() { Suite::isr(); }
extern "C" void DMA1_Stream5_IRQHandler() { Suite::isr(); }
extern "C" void DMA1_Stream6_IRQHandler() { Suite::isr(); }
extern "C" void DMA1_Stream7_IRQHandler() { Suite::isr(); }
extern "C" void DMA2_Stream0_IRQHandler() { Suite::isr(); }
extern "C" void DMA2_Stream1_IRQHandler() { Suite::isr(); }
extern "C" void DMA2_Stream2_IRQHandler() { Suite::isr(); }
extern "C" void DMA2_Stream3_IRQHandler() { Suite::isr(); }
extern "C" void DMA2_Stream4_IRQHandler() { Suite::isr(); }
extern "C" void DMA2_Stream5_IRQHandler() { Suite::isr(); }
extern "C" void DMA2_Stream6_IRQHandler() { Suite::isr(); }
extern "C" void DMA2_Stream7_IRQHandler() { Suite::isr(); }
#if defined(STM32F411xE) || defined(STM32F429xx)
extern "C" void USART1_IRQHandler() { (void)Desk::Console::isr(); }
#elif defined(STM32F469xx)
extern "C" void USART3_IRQHandler() { (void)Desk::Console::isr(); }
#else
extern "C" void USART2_IRQHandler() { (void)Desk::Console::isr(); }
#endif
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_dma_v2 - ST's DMA, version 2, on an STM32F4");
    Nets::rest();
    Suite::letters();
    Desk::serve();
}
