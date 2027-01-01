// test_st_dac_v2 (stm32g4) - the suite of ST's digital-to-analog converter on
// an STM32G4, whose block is version 7.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/dac_v2_suite.hpp; the driver under test is brio/st/dac_v2.hpp
// through this family's table (brio/stm32g4/dac.hpp). This file states the
// triggers, the DMA channels, the slow clock and the vectors; the clock, the
// counter and the console are the family's desk (test/st/desk_stm32g4.hpp).
//
// TWO CONVERTERS: DAC1, on PA4 and PA5 behind its output buffers, has every
// letter, in lower case. DAC3, which reaches no pad and has no buffer, has in
// upper case the letters its own table decides.
//
// NOTHING TO WIRE: DAC1 drives PA4 and PA5, and ADC2 reads them back on its
// channels 17 and 13 (letter v). By the board's table
// (test/st/nets_stm32g4.hpp) they are on the net `nss` and on the timers' wire,
// whose other pads are released: a level on either is a wrong verdict in v and
// two outputs against each other. Every other letter reads the block's registers and passes with
// anything on the pads.
//
// The trigger inputs of EXTI line 9 and of the high-resolution timer are not
// fired: the family has no driver for either.
//
// build: boards = g474ce
// build: monitor_speed = 115200

#include <stdint.h>

#include <array>

#include "../../../test/st/desk_stm32g4.hpp"
#include "../../../test/st/nets_stm32g4.hpp"
#include "stm32g4/adc.hpp"
#include "stm32g4/dac.hpp"
#include "stm32g4/dma.hpp"
#include "stm32g4/tim.hpp"

#include "../../../test/st/dac_v2_edges.hpp"

namespace {

using namespace brio;

using Edge = DacEdge<DacTrigger>;

/// What the two converters' desks share.
template <uint8_t n>
struct Desk : Stm32g4Desk {
    using Chip = Stm32g4Dac<n>;
    /// The converters sit on the AHB, at HCLK.
    static constexpr uint32_t bus_hz = Clock::hz;

    /// Code 1 is TIM8's on DAC1 and TIM1's on DAC3: the other's name is the
    /// trigger this one has not.
    static constexpr DacTrigger absent = n == 3u ? DacTrigger::tim8_trgo : DacTrigger::tim1_trgo;
    static constexpr DacStepTrigger absent_step = n == 3u ? DacStepTrigger::tim8_trgo : DacStepTrigger::tim1_trgo;

    static constexpr std::array<Edge, 7> edges{
        dac_timer_edge<Tim<6>>("TIM6's TRGO", DacTrigger::tim6_trgo),
        n == 3u ? dac_timer_edge<Tim<1>>("TIM1's TRGO", DacTrigger::tim1_trgo)
                : dac_timer_edge<Tim<8>>("TIM8's TRGO", DacTrigger::tim8_trgo),
        dac_timer_edge<Tim<7>>("TIM7's TRGO", DacTrigger::tim7_trgo),
        dac_timer_edge<Tim<15>>("TIM15's TRGO", DacTrigger::tim15_trgo),
        dac_timer_edge<Tim<2>>("TIM2's TRGO", DacTrigger::tim2_trgo),
        dac_timer_edge<Tim<4>>("TIM4's TRGO", DacTrigger::tim4_trgo),
        dac_timer_edge<Tim<3>>("TIM3's TRGO", DacTrigger::tim3_trgo),
    };
    static constexpr DacEdge<DacStepTrigger> step_edge =
        dac_timer_edge<Tim<7>>("TIM7's TRGO", DacStepTrigger::tim7_trgo);
    static void pace(uint32_t period) {
        if (period == 0u) {
            Tim<6>::enable(false);
        } else {
            (void)Tim<6>::set_period(period - 1u);
            Tim<6>::enable(true);
        }
    }

    /// DMA1's channels 1 and 2 for DAC1, 3 and 4 for DAC3.
    template <uint8_t ch>
    using Engine = DmaLoopEngine<1, (n == 3u ? 3u : 1u) + ch, uint32_t>;
    template <uint8_t ch>
    static bool start(const uint32_t* table, uint16_t count) {
        return Engine<ch>::start(table, count);
    }

    static void enable(IRQn_Type line) { Nvic::enable(line); }
    static void disable(IRQn_Type line) { Nvic::disable(line); }

    /// The LSI: 29.5 kHz at least (DS12288 table 45).
    static uint32_t slow_period() {
        Rcc::lsi_enable(true);
        const uint32_t t0 = cycles();
        while (!Rcc::lsi_ready()) {
            // It starts within 130 us (DS12288 table 45): a millisecond.
            if (cycles() - t0 > Clock::hz / 1000u) {
                return 0;
            }
        }
        return Clock::hz / 29'500u + 1u;
    }

    // THE PADS READ BACK. PA4 is channel 17 and PA5 channel 13 of ADC2, and of
    // no other converter (DS12288 table 12); the longest sampling, for the
    // 13.8 kOhm of an output without its buffer.
    static constexpr bool reads_pads = n == 1u;
    static uint32_t level(uint8_t ch) {
        using Reader = Adc<2>;
        using First = AnalogIn<Nets::PinOf<Nets::near(Net::nss)>>;
        using Second = AnalogIn<Nets::PinOf<Nets::own("wave", WireEnd::far)>>;
        static bool ready = false;
        if (!ready) {
            ready = Reader::init(clock, AdcConfig{.sample = AdcSampleTime::c640_5});
        }
        const bool chosen = ready && (ch == 0u ? Reader::select_sync(First{}) : Reader::select_sync(Second{}));
        return chosen ? Reader::read_settled(2) : 0xFFFFu;
    }
    // The ADC's own part, one converter working above 2 V: a total unadjusted
    // error of 8.0 counts on a slow channel, as these two are, and at 10.0
    // effective bits at least a noise of 0.29 x 2^(12 - 10) = 1.16 counts, 5.8
    // at five sigma (DS12288 table 69).
    // Buffered: the DAC's total unadjusted error, 30 codes at most (table 75,
    // TUE): 43.8.
    static constexpr uint32_t level_buffered = 44;
    // Unbuffered: the DAC's 12, and the pad's leakage of 150 nA (table 54)
    // through the 13.8 kOhm of the output (table 74, RO), 2.1 mV or 2.6 codes:
    // 28.4.
    static constexpr uint32_t level_unbuffered = 29;
};

using Slow = DacV2Suite<Desk<1>>;
using Fast = DacV2Suite<Desk<3>>;

template <typename Engine>
void lap() {
    if ((Engine::service() & Engine::flag_complete) != 0u) {
        (void)Engine::complete();
    }
}

} // namespace

/// DAC1's, DAC3's and TIM6's vector; the timer's interrupt is off here, and
/// one converter at a time has its clock.
extern "C" void TIM6_DAC_IRQHandler() {
    if (Dac<1>::bus_clock()) {
        Slow::isr();
    } else {
        Fast::isr();
    }
}
extern "C" void DMA1_Channel1_IRQHandler() { lap<Desk<1>::Engine<0>>(); }
extern "C" void DMA1_Channel2_IRQHandler() { lap<Desk<1>::Engine<1>>(); }
extern "C" void DMA1_Channel3_IRQHandler() { lap<Desk<3>::Engine<0>>(); }
extern "C" void DMA1_Channel4_IRQHandler() { lap<Desk<3>::Engine<1>>(); }
extern "C" void USART2_IRQHandler() { (void)Stm32g4Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Stm32g4Desk::begin("test_st_dac_v2 - ST's DAC, version 7, on an STM32G4\r\n"
                       "PA4 and PA5 are driven: nothing else may drive them");
    Nets::rest();
    Slow::letters();
    Fast::second_letters();
    Stm32g4Desk::serve();
}
