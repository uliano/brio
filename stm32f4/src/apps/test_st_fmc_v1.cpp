// test_st_fmc_v1 (stm32f4) - the suite of ST's flexible memory controller,
// versions 1 and 2, on an STM32F4.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/fmc_v1_suite.hpp; the driver under test is brio/st/fmc_v1.hpp
// through this family's table (brio/stm32f4/fmc.hpp). This file states the memory,
// its pads and the vectors; the clock, the counter and the console are the
// family's desk (test/st/desk_stm32f4.hpp).
//
// THE BOARDS are the two of ST's that carry an SDRAM, soldered to the
// controller's pads, so there is no jumper:
//   - the STM32F429I-DISC1 (version 1): an IS42S16400J, 8 MB, 16 bits wide, on
//     bank 2, its clock enable and select on PB5 and PB6;
//   - the 32F469IDISCOVERY (version 2): an IS42S32400F, 16 MB, 32 bits wide, on
//     bank 1, its clock enable and select on PH2 and PH3.
// Everything in the memory is written over.
//
// Letter a judges what the registers held when the program started, so the
// board is reset, not only restarted by a debugger, before it. Letters g and k
// leave the memory alone for ten seconds each: its cells, with no refresh at all,
// were seen to hold for between three and seven.
//
// build: boards = f429zi,f469ni
// build: monitor_speed = 115200

#include <stdint.h>

#include "../../../test/st/desk_stm32f4.hpp"
#include "../../../test/st/fmc_v1_suite.hpp"
#include "stm32f4/dma.hpp"
#include "stm32f4/fmc.hpp"

namespace {

using namespace brio;

/// The stream that copies for letter m; its tag owns it.
struct Copier {};
static_assert(dma_claim<DmaSlotId<2, 0>, Copier>);

struct Desk : Stm32f4Desk {
    using Chip = Stm32f4Fmc;
#if defined(STM32F469xx)
    static constexpr uint8_t bank = 1;
    static constexpr SdramConfig config{.width = SdramWidth::bits32};
#else
    static constexpr uint8_t bank = 2;
    static constexpr SdramConfig config{.width = SdramWidth::bits16};
#endif
    /// Both data sheets at 90 MHz, 11.1 ns a cycle, rounded up: tMRD 2 cycles or
    /// 12 ns, tXSR 70 ns, tRAS 42 ns, tRC 60 ns, tWR 2 cycles or 12 ns, tRP and
    /// tRCD 15 or 18 ns.
    static constexpr SdramTiming timing{.load_mode_to_active = 2, .exit_self_refresh = 7, .self_refresh = 4,
                                        .row_cycle = 6, .write_recovery = 2, .row_precharge = 2, .row_to_column = 2};
    /// 4096 rows in 64 ms.
    static constexpr SdramInit boot{
        .mode_register = sdram_mode_register(config.cas),
        .refresh_count = static_cast<uint16_t>(sdram_refresh_count(sdram_clock_hz(Clock::hz, config.clock), 64'000, 4096))};
    static constexpr uint32_t array_bytes = sdram_capacity_bytes(config);
    static constexpr uint32_t hold_ms = 10'000;

    /// The block's signals as the boards wire them, all at alternate function 12
    /// (the parts' data sheets, table 12 of either).
    static void pads() {
        constexpr PinConfig fast{.pull = PinPull::up, .speed = PinSpeed::very_high};
        const auto hand = [&]<char port>(uint32_t mask) {
            Port<port>::configure_mask(mask, PinMode::alternate, fast, PinFunction::af12);
        };
        hand.template operator()<'C'>(0x0001);   // SDNWE
        hand.template operator()<'D'>(0xC703);   // D0 to D3, D13 to D15
        hand.template operator()<'E'>(0xFF83);   // D4 to D12, NBL0, NBL1
        hand.template operator()<'F'>(0xF83F);   // A0 to A9, SDNRAS
        hand.template operator()<'G'>(0x8133);   // A10, A11, BA0, BA1, SDCLK, SDNCAS
#if defined(STM32F469xx)
        hand.template operator()<'H'>(0xFF0C);   // SDCKE0, SDNE0, D16 to D23
        hand.template operator()<'I'>(0x06FF);   // D24 to D31, NBL2, NBL3
#else
        hand.template operator()<'B'>(0x0060);   // SDCKE1, SDNE1
#endif
    }
    static bool clock_level() { return Pin<'G', 8>::read(); }

    static uint8_t load8(const volatile uint8_t* at) { return *at; }
    static uint16_t load16(const volatile uint16_t* at) { return *at; }
    static uint32_t load32(const volatile uint32_t* at) { return *at; }
    static void store8(volatile uint8_t* at, uint8_t v) { *at = v; }
    static void store16(volatile uint16_t* at, uint16_t v) { *at = v; }
    static void store32(volatile uint32_t* at, uint32_t v) { *at = v; }

    /// A block of DMA2, the one that copies memory to memory (RM0090 10.3.6).
    static bool copy(const volatile uint32_t* from, volatile uint32_t* to, uint32_t words) {
        using Stream = DmaStream<2, 0>;
        Dma<2>::init();
        DmaTransfer t{};
        t.peripheral = const_cast<volatile uint32_t*>(from);
        t.memory = to;
        t.count = static_cast<uint16_t>(words);
        t.config.direction = DmaDirection::memory_to_memory;
        t.config.peripheral_increment = t.config.memory_increment = true;
        t.config.peripheral_width = t.config.memory_width = DmaWidth::word;
        t.config.use_fifo = true;
        t.config.fifo_threshold = DmaFifoThreshold::full;
        t.config.memory_burst = DmaBurst::incr4;
        if (!Stream::prepare(t) || !Stream::trigger()) {
            return false;
        }
        const uint32_t t0 = cycles();
        while (!Stream::flag(DmaFlag::complete)) {
            if (cycles() - t0 > Clock::hz / 100u) {   // 4 KB take microseconds
                return false;
            }
        }
        return true;
    }
};

using Suite = FmcV1Suite<Desk>;

} // namespace

#if defined(STM32F469xx)
extern "C" void USART3_IRQHandler() { (void)Desk::Console::isr(); }
#else
extern "C" void USART1_IRQHandler() { (void)Desk::Console::isr(); }
#endif
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }
extern "C" void FMC_IRQHandler() { Suite::isr(); }

int main() {
    Suite::note_reset();
    Desk::begin("test_st_fmc_v1 - ST's memory controller, versions 1 and 2, on an STM32F4");
    Suite::letters();
    Desk::serve();
}
