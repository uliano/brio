// test_st_spi_v2 (stm32f4) - the suite of ST's SPI / I2S block, version 2,
// on an STM32F4.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/spi_v2_suite.hpp and, for the I2S, test/st/spi_v2_i2s_suite.hpp; the
// driver under test is brio/st/spi_v2.hpp through this family's table
// (brio/stm32f4/spi.hpp). This file states the pads, the DMA streams, the
// audio PLL and the vectors; the clock, the counter and the console are the
// family's desk (test/st/desk_stm32f4.hpp).
//
// THE WIRES, short jumpers. SPI3 is the host and SPI2 the client. On the
// STM32F446RE (a Nucleo-64):
//
//   signal   SPI3   SPI2   as an I2S
//   SCK      PB3    PB13   CK
//   MISO     PB4    PB14   -
//   MOSI     PB5    PB15   SD
//   NSS      PA15   PB12   WS
//
// PB3 is also the SWO line of the board's ST-LINK, an input there. PA5, whose
// LED would load a clock, is not used.
//
// On the STM32F411CE (a WeAct board):
//
//   signal   SPI3   SPI2   as an I2S
//   SCK      PB3    PB10   CK
//   MISO     PB4    PB14   the way back of letter y
//   MOSI     PB5    PB15   SD
//   NSS      PA4    PB12   WS
//
// The jumpers of the timers' suite on this board (test_st_timer_v1.cpp) may
// stand beside these: three nets then join, and the pads the other suite left
// there are inputs that drive nothing. PA15 is one of them, on the MISO wire,
// and comes out of reset with a pull-up (the debug port's TDI): this program
// takes the pull off. The jumper of the pads' suite (PB5 to PB7) may stand
// beside these alone, not beside both: it would join MOSI to the select.
//
// Letter y needs the extension blocks of the I2S, which the STM32F446 has not:
// the console says so. PB0 is the host's D/C line and stays unconnected. A
// board joined to another one by these pads is parted from it, or the other is
// held in reset, while the suite runs.
//
// WHY SPI3. It sits on APB1, 45 MHz on the STM32F446 and 50 on the STM32F411,
// where the errata promise a host its last received bit with the pads of
// `medium` (75 MHz at most, ES0298 2.14.5, ES0287 2.11.4); SPI1 sits on APB2,
// at 90 and 100 MHz above every row of that table. As an I2S the row is 35 MHz,
// under both: there the suite counts a wrong last bit and does not judge it.
// SPI3 also carries, with SPI2, the full duplex of the STM32F411's I2S.
//
// THE RATES are what SPI2 keeps up with as a client, whose limits are its data
// sheet's: 11.25 MHz on the STM32F446, 12.5 MHz on the STM32F411. The kernel
// clock of the I2S is the audio PLL's 48 MHz.
//
// build: boards = f446re,f411ce
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_stm32f4.hpp"
#include "../../../test/st/spi_v2_i2s_suite.hpp"
#include "../../../test/st/spi_v2_suite.hpp"
#include "stm32f4/dma.hpp"
#include "stm32f4/spi.hpp"
#include "util/test_wait.hpp"

namespace {

using namespace brio;

struct Ruler {
    static uint32_t now() { return CycleCounter::now(); }
    static constexpr uint32_t hz() { return Stm32f4Desk::Clock::hz; }
};

/// Copies on two streams of DMA2, 2 Kbytes over and over. DMA1, which has the
/// four engines, cannot copy memory.
template <uint8_t s>
struct Load {
    using Engine = DmaCopyEngine<2, s>;
    static constexpr uint32_t words = 512;
    alignas(16) static inline uint32_t src[words];
    alignas(16) static inline uint32_t dst[words];
    static inline uint32_t blocks = 0;
    static inline uint32_t faults = 0;

    static void prime() {
        uint32_t x = 0x1234'5678u + s;
        for (uint32_t& w : src) {
            x = x * 1'664'525u + 1'013'904'223u;
            w = x;
        }
        blocks = 0;
        Engine::arm(DmaPriority::low);
        faults = Engine::faults();
    }
    static void feed() {
        if (!Engine::busy() && Engine::copy(dst, src, words)) {
            blocks = blocks + 1u;
        }
    }
    /// 512 words in 1 ms are a hundred cycles and more a word.
    static bool right() {
        if (!wait_until<Ruler>([] { return !Engine::busy(); }, 1'000)) {
            (void)Engine::abandon();
            return false;
        }
        for (uint32_t i = 0; i < words; ++i) {
            if (dst[i] != src[i]) {
                return false;
            }
        }
        return blocks != 0u && Engine::faults() == faults;
    }
};

struct Desk : Stm32f4Desk {
    using Chip = Stm32f4Spi;

    // Both on APB1 and on DMA1, whichever the chip.
    static constexpr uint8_t host = 3;
    static constexpr uint8_t client = 2;
    static constexpr SpiClock fastest = SpiClock::div4;       // of PCLK1's 45 or 50 MHz
    static constexpr SpiClock dma_fastest = SpiClock::div8;   // the one controller serves four streams
    using HostTx = DmaTxEngine<1, 5, 0, uint16_t>;
    using HostRx = DmaRxEngine<1, 0, 0, uint16_t>;
    using ClientTx = DmaTxEngine<1, 4, 0, uint16_t>;
    using ClientRx = DmaRxEngine<1, 3, 0, uint16_t>;
#if defined(STM32F411xE)
    static constexpr SpiPins host_pins{.sck = {'B', 3, PinFunction::af6},
                                       .miso = {'B', 4, PinFunction::af6},
                                       .mosi = {'B', 5, PinFunction::af6},
                                       .nss = {'A', 4, PinFunction::af6}};
    static constexpr SpiPins client_pins{.sck = {'B', 10, PinFunction::af5},
                                         .miso = {'B', 14, PinFunction::af5},
                                         .mosi = {'B', 15, PinFunction::af5},
                                         .nss = {'B', 12, PinFunction::af5}};
    static constexpr PinFunction host_ext_function = PinFunction::af7;     // I2S3ext_SD
    static constexpr PinFunction client_ext_function = PinFunction::af6;   // I2S2ext_SD
    static constexpr uint32_t oscillator_hz = 25'000'000;
#else
    static constexpr SpiPins host_pins{.sck = {'B', 3, PinFunction::af6},
                                       .miso = {'B', 4, PinFunction::af6},
                                       .mosi = {'B', 5, PinFunction::af6},
                                       .nss = {'A', 15, PinFunction::af6}};
    static constexpr SpiPins client_pins{.sck = {'B', 13, PinFunction::af5},
                                         .miso = {'B', 14, PinFunction::af5},
                                         .mosi = {'B', 15, PinFunction::af5},
                                         .nss = {'B', 12, PinFunction::af5}};
    static constexpr uint32_t oscillator_hz = 8'000'000;
#endif

    static constexpr PinSel dc{'B', 0};
    static constexpr PinPull pull_up = PinPull::up;
    static constexpr PinPull pull_down = PinPull::down;
    /// `medium` carries 25 MHz into 50 pF (DS10693 table 58), above every rate
    /// here, and is what jumpers bear: at `high` the far input sees SCK's edge
    /// twice, down to 351 kHz, and MOSI slips a bit where frames run back to back
    /// at 11.25 MHz, which none does at `medium` (measured, docs/stm32f4/spi.md).
    static constexpr PinSpeed speed = PinSpeed::medium;

    // ---- the engines in trouble ------------------------------------------------------

    /// The core-coupled memory, or nothing where a part has none: no DMA
    /// master reaches it (RM0090 2.3), and the table refuses it.
    static const uint8_t* refused_memory() { return reinterpret_cast<const uint8_t*>(0x1000'0000u); }
    /// A reserved address, which ends a stream's beat in a bus error and does
    /// the core no harm (RM0390 2.2.2; measured, docs/stm32f4/spi.md).
    static const uint8_t* nowhere(bool) { return reinterpret_cast<const uint8_t*>(0x3000'0000u); }

    using LoadA = Load<4>;
    using LoadB = Load<6>;
    static inline bool copying = false;
    static void idle() {
        if (copying) {
            LoadA::feed();
            LoadB::feed();
        }
    }
    static void others(bool on) {
        if (on) {
            LoadA::prime();
            LoadB::prime();
        }
        copying = on;
    }
    static constexpr const char* others_share =
        "the copies run on DMA2, the four engines on DMA1: they share the bus matrix and the SRAM, not the "
        "controller; contention inside DMA1 is not covered";
    static bool others_right() {
        const bool a = LoadA::right();
        const bool b = LoadB::right();
        return a && b;
    }

    // ---- the I2S clock -----------------------------------------------------------------

    static constexpr uint32_t i2s_hz = 48'000'000;
    static constexpr PllI2sConfig audio_pll = plli2s_config_for(oscillator_hz, i2s_hz);
    static_assert(plli2s_has_m() && audio_pll.n != 0u);
    /// The audio PLL from the core's own crystal, and both instances on it.
    static uint32_t i2s_kernel_hz() {
        if (!Rcc::plli2s_ready()) {
            (void)Rcc::plli2s_configure(audio_pll);
            Rcc::plli2s_enable(true);
            if (!Rcc::plli2s_wait(true)) {
                print(Console{}, "  the audio PLL does not lock: the I2S letters mean nothing", crlf);
            }
            (void)Rcc::i2s_source(I2sSource::plli2s_r, false);
            (void)Rcc::i2s_source(I2sSource::plli2s_r, true);
        }
        return i2s_hz;
    }
};

using Suite = SpiV2Suite<Desk>;
using I2sSuite = SpiV2I2sSuite<Desk>;

// The I2S half first: it answers false, having touched no register, when none
// of its letters is waiting for an interrupt.
void host_isr() {
    if (!I2sSuite::host_isr()) {
        Suite::host_isr();
    }
}
void dma_isr() {
    if (!I2sSuite::dma_isr()) {
        Suite::dma_isr();
    }
}

} // namespace

extern "C" void SPI2_IRQHandler() {
    if (!I2sSuite::client_isr()) {
        Suite::client_isr();
    }
}
extern "C" void SPI3_IRQHandler() { host_isr(); }
extern "C" void DMA1_Stream0_IRQHandler() { dma_isr(); }
extern "C" void DMA1_Stream3_IRQHandler() { dma_isr(); }
extern "C" void DMA1_Stream4_IRQHandler() { dma_isr(); }
extern "C" void DMA1_Stream5_IRQHandler() { dma_isr(); }
#if defined(STM32F411xE)
extern "C" void USART1_IRQHandler() { (void)Desk::Console::isr(); }
#else
extern "C" void USART2_IRQHandler() { (void)Desk::Console::isr(); }
#endif
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
#if defined(STM32F411xE)
    brio::Pin<'A', 15>::analog();
#endif
    Desk::begin("test_st_spi_v2 - ST's SPI / I2S, version 2, on an STM32F4");
    Suite::letters();
    I2sSuite::letters();
    Desk::serve();
}
