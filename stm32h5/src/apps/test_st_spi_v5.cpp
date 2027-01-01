// test_st_spi_v5 (stm32h5) - the suite of ST's SPI, version 5, on an
// STM32H5.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/spi_v5_suite.hpp; the driver under test is brio/st/spi_v5.hpp
// through this family's table (brio/stm32h5/spi.hpp). This file states the
// pads, the engines, the vectors and the board's clock with two PLL outputs
// more; the counter and the console are the family's desk
// (test/st/desk_stm32h5.hpp).
//
// THE WIRES. SPI1 is the host and SPI2 the client, two instances of the
// larger class (RM0481 table 645), at AF5, on the nets of the board's table
// (test/st/nets_stm32h5.hpp):
//
//   signal   SPI1   SPI2
//   SCK      PB3    PB13
//   MISO     PB4    PB14
//   MOSI     PB5    PB15
//   NSS      PA15   PB12
//   RDY      PA8    PC0    (AF7 on PC0)
//
// Letter y runs SPI6 as the host on the same four wires (PB3, PB4 and PB5 at
// AF8, PA15 at AF7): the smaller class, 16 bits and 8 bytes a FIFO, whose
// client is SPI2 still. PB0 is the host's D/C line and stays unconnected. SPI6
// also times the letter in which the client sleeps, its SCK on PA5 (AF8), which
// stays unconnected too: without a pad for it the block's run never ends.
//
// TWO RESISTORS MAY STAND ON THESE WIRES, each stronger than a pad's pull:
//
//  - PB12 is also the far end of the net `sda`, and where the bus has its
//    pull-up, 2.2 to 4.7 kOhm to 3.3 V, the select's wire is held
//    high. Letters e and n therefore drive the wire from the client's end, and
//    letter t skips the polarity whose pull cannot reach its level;
//  - PA8 goes through 10 kOhm to the microSD socket's card-detect contacts,
//    which hold it to ground (docs/boards/weact-h562rg.md): the level the host
//    reads is the one PC0 drives.
//
// THE STM32H523CE has no SPI6, and its LQFP48 bonds no PC0: letter y is not
// there, and letter q runs on PA8 alone, which the table keeps bare, its level
// the pad's own pull: the wait for a client that never says ready, the request
// that goes when the pad does, and the two refusals are judged. The pair of
// RDY pads and the client that sleeps want the fifth wire and are skipped.
//
// THE RATE. The kernel clock is the HSI's 32 MHz, and the fastest judged is an
// eighth of it, 4 MHz: PB14 answers as a client at 6 MHz at most (DS14258
// table 115), which kernel/4 already passes. The second source of letter u is
// a PLL's output, PLL2's P for SPI1 and PLL3's Q for SPI6.
//
// THE ENGINES are channels 0 to 3 of GPDMA1, and 4 and 5 for SPI6's. The ten
// channels left copy memory in letter x while the engines run.
//
// build: boards = h562rg,h562vg,h523ce
// build: monitor_speed = 115200

#include <stdint.h>

#include <type_traits>

#include "../../../test/st/desk_stm32h5.hpp"
#include "../../../test/st/nets_stm32h5.hpp"
#include "../../../test/st/spi_v5_suite.hpp"
#include "copy_load_h5.hpp"
#include "stm32h5/dma.hpp"
#include "stm32h5/spi.hpp"

namespace {

using namespace brio;

/// The board's clock with a PLL output for each host's second source.
struct Parts : Stm32h5DeskParts {
    using Clock = brio::Clock<ClockSource::pll_hse, board::Clock::hz, board::hse_hz, HseMode::crystal,
                              PllOutputs{.pll2_p = 80'000'000, .pll3_q = 40'000'000}>;
};
struct Ruler {
    static uint32_t now() { return CycleCounter::now(); }
    static constexpr uint32_t hz() { return Parts::Clock::hz; }
};

/// The copies of letter x, a block of 2 Kbytes over and over on each of the
/// channels no engine here has.
template <uint8_t n, uint8_t ch>
using Load = h5load::Load<Ruler, n, ch>;
using Copies = h5load::LoadSet<Load<1, 6>, Load<1, 7>, Load<2, 0>, Load<2, 1>, Load<2, 2>, Load<2, 3>, Load<2, 4>,
                               Load<2, 5>, Load<2, 6>, Load<2, 7>>;

struct Desk : StDesk<Parts> {
    using Chip = Stm32h5Spi;

    static constexpr uint8_t host = 1;
    static constexpr uint8_t client = 2;
    static constexpr SpiPins host_pins{.sck = Nets::near(Net::sck, PinFunction::af5),
                                       .miso = Nets::near(Net::miso, PinFunction::af5),
                                       .mosi = Nets::near(Net::mosi, PinFunction::af5),
                                       .nss = Nets::near(Net::nss, PinFunction::af5)};
    static constexpr SpiPins client_pins{.sck = Nets::far(Net::sck, PinFunction::af5),
                                         .miso = Nets::far(Net::miso, PinFunction::af5),
                                         .mosi = Nets::far(Net::mosi, PinFunction::af5),
                                         .nss = Nets::far(Net::nss, PinFunction::af5)};
    static constexpr PinSel dc = Nets::bare('B', 0);
    static constexpr bool ready_wired = Nets::has(Net::rdy);
    static constexpr PinSel host_ready = ready_wired ? Nets::pad_or_none(Net::rdy, WireEnd::near, PinFunction::af5)
                                                     : Nets::bare_or_none('A', 8, PinFunction::af5);
    static constexpr PinSel client_ready = Nets::pad_or_none(Net::rdy, WireEnd::far, PinFunction::af7);
    static constexpr uint8_t spare = 6;
    static constexpr PinSel spare_sck = Nets::bare('A', 5, PinFunction::af8);
    static constexpr SpiClock fastest = SpiClock::div8;
    static constexpr SpiKernel second_kernel = SpiKernel::pll2_p;
    static constexpr uint8_t no_kernel_code = 7;   // SPIxSEL: "reserved, the kernel clock is disabled"
    /// The HSI against the crystal the counter runs from: 1.6 % at most over
    /// the temperature (DS14258 table 45), and the crystal's share.
    static constexpr uint32_t kernel_permille = 17;

    using HostTx = DmaTxEngine<1, 0, uint32_t>;
    using HostRx = DmaRxEngine<1, 1, uint32_t>;
    using ClientTx = DmaTxEngine<1, 2, uint32_t>;
    using ClientRx = DmaRxEngine<1, 3, uint32_t>;

    /// Every wait of a letter feeds the copies while they run.
    static void idle() {
        if (copying) {
            Copies::pump();
        }
    }
    static void others(bool on) {
        if (on) {
            Copies::arm();
            Copies::prime();
        }
        copying = on;
    }
    static bool others_right() { return Copies::settle_and_check() && Copies::blocks() >= Copies::count; }
    static inline bool copying = false;

    /// The core's private peripherals, which no master port of the GPDMA
    /// reaches (RM0481 16.4.17).
    static const uint8_t* nowhere(bool) { return reinterpret_cast<const uint8_t*>(0xE000'E000u); }

    /// SUSP is written with EN clear, which a running channel ignores and
    /// which does not start again one that has ended (16.8.9).
    static void starve(bool on) {
        auto& ch = DmaChannel<HostRx::controller, HostRx::channel>::regs();
        const uint32_t rest = ch.CCR & ~(DMA_CCR_EN | DMA_CCR_SUSP);
        ch.CCR = on ? rest | DMA_CCR_SUSP : rest;
        if (!on) {
            ch.CFCR = DMA_CFCR_SUSPF;
        }
    }

    /// per_ck, through which SPI1 to SPI3 reach the HSI: the CSI in its place
    /// (11.8.44).
    static void divert_kernel(bool on) { (void)Rcc::kernel_clock(5, RCC_CCIPR5_CKERPSEL_Pos, 2, on ? 1u : 0u); }
};
static_assert(Desk::Clock::hz == 250'000'000u, "the letters' figures are for this clock");

using Suite = SpiV5Suite<Desk>;

/// The same wires with SPI6 at the host's end.
struct SmallerHost : Desk {
    static constexpr uint8_t host = 6;
    static constexpr SpiPins host_pins{.sck = Nets::near(Net::sck, PinFunction::af8),
                                       .miso = Nets::near(Net::miso, PinFunction::af8),
                                       .mosi = Nets::near(Net::mosi, PinFunction::af8),
                                       .nss = Nets::near(Net::nss, PinFunction::af7)};
    static constexpr bool ready_wired = false;
    static constexpr PinSel host_ready{};
    static constexpr PinSel client_ready{};
    static constexpr SpiKernel second_kernel = SpiKernel::pll3_q;

    using HostTx = DmaTxEngine<1, 4, uint32_t>;
    using HostRx = DmaRxEngine<1, 5, uint32_t>;
};
constexpr bool has_smaller = spi_present(6);
using Lesser = std::conditional_t<has_smaller, SpiV5Suite<SmallerHost>, Suite>;

/// Whose letter runs: the two suites share the client and its vectors.
volatile bool lesser = false;

void client_isr() {
    if (lesser) {
        Lesser::client_isr();
    } else {
        Suite::client_isr();
    }
}
void client_dma_isr() {
    if (lesser) {
        Lesser::dma_isr();
    } else {
        Suite::dma_isr();
    }
}
void smaller_class() {
    lesser = true;
    Lesser::lesser();
    lesser = false;
}

} // namespace

extern "C" void SPI1_IRQHandler() { Suite::host_isr(); }
extern "C" void SPI2_IRQHandler() { client_isr(); }
#if defined(SPI6_BASE)
extern "C" void SPI6_IRQHandler() { Suite::spare_isr(); }
#endif
extern "C" void GPDMA1_Channel0_IRQHandler() { Suite::dma_isr(); }
extern "C" void GPDMA1_Channel1_IRQHandler() { Suite::dma_isr(); }
extern "C" void GPDMA1_Channel2_IRQHandler() { client_dma_isr(); }
extern "C" void GPDMA1_Channel3_IRQHandler() { client_dma_isr(); }
extern "C" void GPDMA1_Channel4_IRQHandler() { Lesser::dma_isr(); }
extern "C" void GPDMA1_Channel5_IRQHandler() { Lesser::dma_isr(); }
extern "C" void USART1_IRQHandler() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_spi_v5 - ST's SPI, version 5, on an STM32H5");
    Nets::rest();
    Suite::letters();
    if constexpr (has_smaller) {
        Desk::bench.letter('y', "the smaller class: SPI6 the host on the same wires, its widths and its depth", smaller_class);
    }
    Desk::serve();
}
