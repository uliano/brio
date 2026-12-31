// test_st_usb_v4 (stm32g0) - the suite of ST's USB device block, version 4,
// on an STM32G0B1, its 48 MHz from the HSI48 trimmed by the CRS to the host's
// frames.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/usb_v4_suite.hpp; the driver under test is brio/st/usb_v4.hpp
// through this family's table (brio/stm32g0/usb.hpp). The clock, 64 MHz, the
// counter and the console are the family's desk (test/st/desk_stm32g0.hpp).
//
// TWO CABLES, no jumper. PA11 (D-) and PA12 (D+), the board's USB connector
// where it has one, go to a computer, and so does the console, USART2 on PA2
// (TX) and PA3 (RX), 115200 baud. Letters a to h need no more than the board.
// For i to s that computer runs the other half, which drives the console
// itself:
//
//     python3 test/st/usb_v4_host.py /dev/cu.usbmodem1234 z
//
// Without it they skip.
//
// build: boards = g0b1cb,g0b1re
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_stm32g0.hpp"
#include "../../../test/st/usb_v4_host.hpp"
#include "../../../test/st/usb_v4_suite.hpp"
#include "stm32g0/dma.hpp"
#include "stm32g0/usb.hpp"

namespace {

using namespace brio;

struct Desk : Stm32g0Desk {
    using Chip = Stm32g0Usb<>;
    static constexpr UsbKernel source = UsbKernel::hsi48;
    using Host = UsbHostOnConsole<Console>;

    /// The load: one channel copying 2 KB from SRAM to SRAM at the highest
    /// level, begun again at a turn of the suite's waits. The DMA takes the
    /// bus for one transfer at a time whatever its channels.
    using Copy = DmaCopyEngine<1, 1>;
    static bool load(bool on) {
        if (on) {
            for (uint32_t i = 0; i < words; ++i) {
                from[i] = i * 0x9E37'79B9UL;
            }
            Copy::arm(DmaPriority::very_high, DmaIrq::error_only);
            blocks = 0;
            loaded = true;
            return true;
        }
        loaded = false;
        // 512 words, two accesses each, a few cycles an access: a millisecond
        // is a bound with room to spare.
        const uint32_t t0 = cycles();
        while (!Copy::poll() && cycles() - t0 < Clock::hz / 1'000u) {
        }
        bool sound = Copy::poll();
        for (uint32_t i = 0; i < words; ++i) {
            sound = sound && to[i] == from[i];
        }
        return sound;
    }
    static uint32_t load_blocks() { return blocks; }
    static void idle() {
        if (loaded && Copy::poll() && Copy::copy(to, from, words)) {
            ++blocks;
        }
    }

private:
    static constexpr uint32_t words = 512;
    static inline bool loaded = false;
    static inline uint32_t blocks = 0;
    static inline uint32_t from[words];
    static inline uint32_t to[words];
};
using Suite = UsbV4Suite<Desk>;

} // namespace

extern "C" void USB_UCPD1_2_IRQHandler() { Suite::isr(); }
extern "C" void BRIO_STM32G0_USART2_HANDLER() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_usb_v4 - ST's USB device, version 4, on an STM32G0");
    Suite::begin();
    Suite::letters();
    Desk::serve();
}
