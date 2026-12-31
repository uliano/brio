// test_st_spi_v3 (stm32g4) - the suite of ST's SPI / I2S block, version 3,
// on an STM32G4.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/spi_v3_suite.hpp and, for the I2S, test/st/spi_v3_i2s_suite.hpp; the
// driver under test is brio/st/spi_v3.hpp through this family's table
// (brio/stm32g4/spi.hpp). This file is the desk alone: the clock, the pads,
// the vectors and the console. The family has no DMA driver, so the letter
// that asks for engines skips itself.
//
// THE WIRES. SPI3 is the host and SPI2 the client, the two instances that are
// also an I2S (RM0440 table 390), on four short jumpers:
//
//   signal   SPI3   SPI2   as an I2S
//   SCK      PB3    PB13   CK
//   MISO     PB4    PB14   -
//   MOSI     PB5    PB15   SD
//   NSS      PA4    PB12   WS
//
// PB0 is the host's D/C line and stays unconnected. The console is the
// board's (boards/g474ce/board.hpp). On a board whose PA4 reaches another
// one, that one is held in reset while the suite runs.
//
// build: boards = g474ce
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/spi_v3_i2s_suite.hpp"
#include "../../../test/st/spi_v3_suite.hpp"
#include "board.hpp"
#include "stm32g4/clock.hpp"
#include "stm32g4/dwt.hpp"
#include "stm32g4/nvic.hpp"
#include "stm32g4/pin.hpp"
#include "stm32g4/platform.hpp"
#include "stm32g4/spi.hpp"
#include "stm32g4/ticker.hpp"
#include "stm32g4/usart.hpp"
#include "util/print.hpp"
#include "util/testbench.hpp"

namespace {

using namespace brio;

constexpr UartPins console_pins{.tx = board::console_tx, .rx = board::console_rx};
using Serial = Uart<board::console_usart, console_pins>;
constexpr Serial serial;

struct Desk {
    using Chip = Stm32g4Spi;
    using Clock = board::Clock;
    static constexpr Clock clock{};

    static constexpr uint8_t host = 3;
    static constexpr uint8_t client = 2;
    static constexpr SpiPins host_pins{.sck = {'B', 3, PinFunction::af6},
                                       .miso = {'B', 4, PinFunction::af6},
                                       .mosi = {'B', 5, PinFunction::af6},
                                       .nss = {'A', 4, PinFunction::af6}};
    static constexpr SpiPins client_pins{.sck = {'B', 13, PinFunction::af5},
                                         .miso = {'B', 14, PinFunction::af5},
                                         .mosi = {'B', 15, PinFunction::af5},
                                         .nss = {'B', 12, PinFunction::af5}};
    static constexpr PinSel dc{'B', 0};
    static constexpr PinPull pull_up = PinPull::up;
    static constexpr PinPull pull_down = PinPull::down;
    static constexpr PinSpeed speed = PinSpeed::very_high;
    /// 170 MHz / 8 = 21.25 MHz. A slave that transmits is given 41 MHz at
    /// most (DS12288 table 89), and PCLK / 4 is 42.5.
    static constexpr SpiClock fastest = SpiClock::div8;

    using HostTx = NoDmaEngine;
    using HostRx = NoDmaEngine;
    using ClientTx = NoDmaEngine;
    using ClientRx = NoDmaEngine;
    static constexpr SpiClock dma_fastest = fastest;

    static uint32_t cycles() { return CycleCounter::now(); }
    static void idle() {}
    static bool pending(IRQn_Type line) { return Nvic::pending(line); }
    static void clear_pending(IRQn_Type line) { Nvic::clear_pending(line); }

    using Console = Serial;
    static inline TestBench<Serial> bench{};
};
static_assert(Desk::Clock::hz == 170'000'000u, "the rates above are written for this clock");

using Suite = SpiV3Suite<Desk>;
using I2sSuite = SpiV3I2sSuite<Desk>;

void banner() {
    print(serial, crlf, "test_st_spi_v3 - ST's SPI / I2S, version 3, on an STM32G4", crlf);
    Desk::bench.menu();
}

} // namespace

// The I2S half first: it answers false, having touched no register, when none
// of its letters is waiting for an interrupt.
extern "C" void SPI3_IRQHandler() {
    if (!I2sSuite::host_isr()) {
        Suite::host_isr();
    }
}
extern "C" void SPI2_IRQHandler() {
    if (!I2sSuite::client_isr()) {
        Suite::client_isr();
    }
}
extern "C" void USART2_IRQHandler() { (void)Serial::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    const bool clock_ok = Desk::Clock::init();
    (void)brio::CycleCounter::init();   // the Cortex-M4 has one
    const bool serial_ok = Serial::init(Desk::clock, 115200);
    const bool tick_ok = brio::Ticker::init(Desk::clock);
    brio::enable_interrupts();

    if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "PLL 170 MHz" : "FAILED", " tick=",
                    tick_ok ? "SysTick" : "FAILED", brio::crlf);
    }
    Suite::letters();
    I2sSuite::letters();
    if (serial_ok) {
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
