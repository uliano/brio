// test_st_spi_v3 (stm32g0) - the suite of ST's SPI / I2S block, version 3,
// on an STM32G0.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/spi_v3_suite.hpp; the driver under test is brio/st/spi_v3.hpp
// through this family's table (brio/stm32g0/spi.hpp). This file is the desk
// alone: the clock, the pads, the four DMA channels, the vectors and the
// console.
//
// THE WIRES. SPI1 is the host and SPI2 the client, on four jumpers that
// carry 32 MHz, so short ones:
//
//   signal   SPI1   SPI2
//   SCK      PB3    PB10
//   MISO     PB4    PB14
//   MOSI     PB5    PB11
//   NSS      PA15   PB12
//
// PB0 is the host's D/C line and stays unconnected. The console is USART2 on
// PA2 (TX) and PA3 (RX), 115200 baud. Every pad named here is bonded on the
// packages of 48 pins and more (DS13560 table 12). On a board whose pads
// reach another one, that one is held in reset while the suite runs.
//
// build: boards = g0b1cb,g0b1re,g071rb
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/spi_v3_suite.hpp"
#include "stm32g0/clock.hpp"
#include "stm32g0/dma.hpp"
#include "stm32g0/nvic.hpp"
#include "stm32g0/pin.hpp"
#include "stm32g0/platform.hpp"
#include "stm32g0/spi.hpp"
#include "stm32g0/ticker.hpp"
#include "stm32g0/usart.hpp"
#include "util/print.hpp"
#include "util/testbench.hpp"

namespace {

using namespace brio;

/// The PLL from the HSI16 at the part's ceiling; PCLK, the block's clock,
/// is the same 64 MHz.
using SysClock = Clock<ClockSource::pll, 64'000'000>;

constexpr UartPins console_pins{.tx = {'A', 2, PinFunction::af1}, .rx = {'A', 3, PinFunction::af1}};
using Serial = Uart<2, console_pins>;
constexpr Serial serial;

struct Desk {
    using Chip = Stm32g0Spi;
    using Clock = SysClock;
    static constexpr Clock clock{};

    static constexpr uint8_t host = 1;
    static constexpr uint8_t client = 2;
    static constexpr SpiPins host_pins{.sck = {'B', 3, PinFunction::af0},
                                       .miso = {'B', 4, PinFunction::af0},
                                       .mosi = {'B', 5, PinFunction::af0},
                                       .nss = {'A', 15, PinFunction::af0}};
    static constexpr SpiPins client_pins{.sck = {'B', 10, PinFunction::af5},
                                         .miso = {'B', 14, PinFunction::af0},
                                         .mosi = {'B', 11, PinFunction::af0},
                                         .nss = {'B', 12, PinFunction::af0}};
    static constexpr PinSel dc{'B', 0};
    static constexpr PinPull pull_up = PinPull::up;
    static constexpr PinPull pull_down = PinPull::down;
    /// The class the block's timing table is characterized at (DS13560 table
    /// 76), which gives a master PCLK / 2 = 32 MHz in full duplex.
    static constexpr PinSpeed speed = PinSpeed::very_high;
    static constexpr SpiClock fastest = SpiClock::div2;

    using HostTx = DmaTxEngine<1, 1, uint16_t>;
    using HostRx = DmaRxEngine<1, 2, uint16_t>;
    using ClientTx = DmaTxEngine<1, 3, uint16_t>;
    using ClientRx = DmaRxEngine<1, 4, uint16_t>;
    /// At PCLK / 2 a frame of 8 bits lasts 16 cycles, and four channels on
    /// one bus matrix were measured to fall behind it; at PCLK / 4 they keep up.
    static constexpr SpiClock dma_fastest = SpiClock::div4;

    /// The tick's cycle count: right while interrupts are masked for less
    /// than a millisecond (util/cycle_count.hpp), and a burst of the suite,
    /// 64 bits at PCLK / 256, is 0.26 ms.
    static uint32_t cycles() { return Ticker::cycles(); }
    static void idle() {}
    static bool pending(IRQn_Type line) { return Nvic::pending(line); }
    static void clear_pending(IRQn_Type line) { Nvic::clear_pending(line); }

    using Console = Serial;
    static inline TestBench<Serial> bench{};
};

using Suite = SpiV3Suite<Desk>;

void banner() {
    print(serial, crlf, "test_st_spi_v3 - ST's SPI / I2S, version 3, on an STM32G0", crlf);
    Desk::bench.menu();
}

} // namespace

extern "C" void SPI1_IRQHandler() { Suite::host_isr(); }
extern "C" void BRIO_STM32G0_SPI2_HANDLER() { Suite::client_isr(); }
extern "C" void DMA1_Channel1_IRQHandler() { Suite::dma_isr(); }
extern "C" void DMA1_Channel2_3_IRQHandler() { Suite::dma_isr(); }
extern "C" void BRIO_STM32G0_DMA1_CH4_UP_HANDLER() { Suite::dma_isr(); }
extern "C" void BRIO_STM32G0_USART2_HANDLER() { (void)Serial::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    const bool clock_ok = SysClock::init();
    const bool serial_ok = Serial::init(Desk::clock, 115200);
    const bool tick_ok = brio::Ticker::init(Desk::clock);
    brio::enable_interrupts();

    Suite::letters();

    if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "PLL 64 MHz" : "FAILED", " tick=",
                    tick_ok ? "SysTick" : "FAILED", brio::crlf);
        banner();
        Desk::bench.prompt();
    }
    for (;;) {
        uint8_t c = 0;
        if (!Serial::read_byte(c) || c == '\r' || c == '\n') {
            continue;
        }
        brio::print(serial, static_cast<char>(c), brio::crlf);
        if (c == '?') {
            banner();
        } else {
            Desk::bench.handle(static_cast<char>(c));
        }
        Desk::bench.prompt();
    }
}
