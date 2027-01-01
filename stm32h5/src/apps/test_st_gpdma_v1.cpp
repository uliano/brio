// test_st_gpdma_v1 (stm32h5) - the suite of ST's GPDMA, version 1, on an
// STM32H5.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/gpdma_v1_suite.hpp; the driver under test is brio/st/gpdma_v1.hpp
// through this family's table (brio/stm32h5/dma.hpp). This file states the
// peripheral that asks for data, the memory on another slave of the bus
// matrix, and the vectors; the clock, the counter and the console are the
// family's desk (test/st/desk_stm32h5.hpp).
//
// NO WIRE. The peripheral is USART3 in single-wire half duplex on PB10 (AF7,
// driven push-pull), which hears what it sends: ten megabaud, no FIFO, so it
// holds one byte in its data register and one in its shift register. PB10 is
// the far end of the net `scl` (test/st/nets_stm32h5.hpp), and nothing else
// drives that net here: its other pad is released.
// "The TX pin is always released when no data is transmitted" (RM0481
// 56.5.16), and the receiver listens all the while: what holds the line
// between frames is the pad's own PULL-UP, without which a level the wire
// picks up would be a start bit and a stray byte. The transmitter drives each
// stop bit high, so the pull has only to hold that level; it has to raise the
// line once, before the USART is enabled, and begin() waits for that. A
// resistor to the supply on the same net, an I2C bus's, only helps it.
// USART3 is programmed here at its registers, because what the suite judges
// is the channel that serves it and not a transport.
//
// build: boards = h562rg,h562vg,h523ce
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_stm32h5.hpp"
#include "../../../test/st/gpdma_v1_suite.hpp"
#include "../../../test/st/nets_stm32h5.hpp"
#include "stm32h5/dma.hpp"

extern "C" uint8_t __bss_end;

namespace {

using namespace brio;

struct Desk : Stm32h5Desk {
    using Chip = Stm32h5Gpdma;

    static constexpr uint8_t tx_n = 1;
    static constexpr uint8_t tx_ch = 0;
    static constexpr uint8_t rx_n = 1;
    static constexpr uint8_t rx_ch = 1;
    static constexpr uint8_t play_n = 2;
    static constexpr uint8_t play_ch = 0;

    struct Loop {
        static constexpr uint8_t out_request = gpdma_usart_tx_request(3);
        static constexpr uint8_t in_request = gpdma_usart_rx_request(3);
        /// USART3's clock is PCLK1, HCLK undivided here: 25 cycles a bit,
        /// ten bits a frame.
        static constexpr uint32_t bit = 25;
        static constexpr uint32_t frame = 10u * bit;
        /// The longest begin() waits for the pull-up to raise the line: 50
        /// kOhm at most into the 200 pF of two pads and a long wire reach
        /// 0.7 VDD in 1.2 x 50k x 200p = 12 us, and this is eight of them. A
        /// line held low past it is somebody else's, and the letters say so.
        static constexpr uint32_t rise = 100u * (Clock::hz / 1'000'000u);
        /// The idle frame a transmitter sends once enabled (RM0481 56.5.6).
        static constexpr uint32_t lead = 1;

        static void begin(bool out_asks, bool in_asks) {
            end();
            Pad::input(PinPull::up);
            const uint32_t t0 = Stm32h5Desk::cycles();
            while (!Pad::read() && Stm32h5Desk::cycles() - t0 < rise) {
            }
            Rcc::apb1l_clock(clock_gate.mask, true);
            USART3->BRR = bit;
            USART3->CR3 = USART_CR3_HDSEL | (out_asks ? USART_CR3_DMAT : 0u) | (in_asks ? USART_CR3_DMAR : 0u);
            Pad::function(PinFunction::af7, {.pull = PinPull::up, .speed = PinSpeed::medium});
            USART3->CR1 = USART_CR1_UE | USART_CR1_TE | (in_asks ? USART_CR1_RE : 0u);
        }
        /// Reset, its gate closed, its pad let go: it asks for nothing.
        static void end() {
            Rcc::apb1l_clock(clock_gate.mask, true);
            Rcc::apb1l_reset(clock_gate.mask);
            Rcc::apb1l_clock(clock_gate.mask, false);
            Pad::release();
        }
        static volatile void* out() { return &USART3->TDR; }
        static volatile void* in() { return &USART3->RDR; }
        static bool overrun() { return (USART3->ISR & USART_ISR_ORE) != 0u; }
        /// In this order: with ORE up nothing else reads RDR.
        static void clear_input() {
            USART3->RQR = USART_RQR_RXFRQ;
            USART3->ICR = USART_ICR_ORECF;
        }
        static void feed() {
            if ((USART3->ISR & USART_ISR_TXE_TXFNF) != 0u) {
                USART3->TDR = 0xFFu;
            }
        }

    private:
        using Pad = Nets::PinOf<Nets::far(Net::scl)>;
        static constexpr UsartBusClock clock_gate = usart_bus_clock(3);
        static_assert(clock_gate.bus == UsartBus::apb1l);
    };

    /// In SRAM3, a slave of the bus matrix apart from SRAM1, where the image's
    /// data start: 64 Kbytes in where SRAM3 is larger than that, at its base
    /// where it is not, and in both cases more than 28 Kbytes under the top,
    /// which is the stack's. Null when the image's data or the stack reach it.
    static constexpr uint32_t far_bytes = 4096;
    static constexpr uint32_t far_at = sram3_bytes > 0x1'0000u ? sram3_base + 0x1'0000u : sram3_base;
    static uint8_t* far() {
        uint32_t sp = 0;
        asm volatile("mov %0, sp" : "=r"(sp));
        const bool clear = reinterpret_cast<uintptr_t>(&__bss_end) <= far_at && sp > far_at + far_bytes + 0x1000u;
        return clear ? reinterpret_cast<uint8_t*>(far_at) : nullptr;
    }
    /// On the core's private bus, which is not among what the controllers'
    /// ports reach (RM0481 2.1.5).
    static void* nowhere() { return reinterpret_cast<void*>(0xE000'ED00u); }
    static constexpr uint32_t samples = 2000;
    /// An SRAM answers in a cycle or two, USART3 behind its bridge in a few.
    static constexpr uint32_t access_most = 8;
};
using Suite = GpdmaV1Suite<Desk>;

} // namespace

extern "C" void GPDMA1_Channel0_IRQHandler() { Suite::tx_isr(); }
extern "C" void GPDMA1_Channel1_IRQHandler() { Suite::rx_isr(); }
extern "C" void GPDMA2_Channel0_IRQHandler() { Suite::play_isr(); }
extern "C" void USART1_IRQHandler() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_gpdma_v1 - ST's GPDMA, version 1, on an STM32H5");
    Nets::rest();
    Suite::letters();
    Desk::serve();
}
