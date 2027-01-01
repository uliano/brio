// test_st_dac_v2 (stm32f4) - the suite of ST's digital-to-analog converter on
// an STM32F4, whose block is version 2.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/dac_v2_suite.hpp; the driver under test is brio/st/dac_v2.hpp
// through this family's table (brio/stm32f4/dac.hpp). This file states the
// triggers, the two DMA streams, the ADC that reads the pads and the vectors;
// the clock, the counter and the console are the family's desk
// (test/st/desk_stm32f4.hpp).
//
// NOTHING TO WIRE. The converter drives PA4 and PA5, which ADC1 reads back on
// its channels 4 and 5 (letter v). What the boards have on them is stated in
// load(): the NUCLEO-F446RE its LED on PA5, the STM32F429I-DISC1 its
// display's VSYNC on PA4; the level of a loaded pad is not judged. On the
// NUCLEO-F446RE the wire of the ADC's suite (`first output` in
// test/st/nets_stm32f4.hpp) stays on PA4, its other end released, and the
// program drives PC9, which that table keeps bare, for the trigger input of
// EXTI line 9; the discovery boards have a use of their own for that pad and
// the row is not there.
//
// The STM32F411 has no DAC, so the black pill is not in the list.
//
// build: boards = f446re,f429zi,f469ni
// build: monitor_speed = 115200

#include <stdint.h>

#include <span>

#include "../../../test/st/desk_stm32f4.hpp"
#include "../../../test/st/nets_stm32f4.hpp"
#include "stm32f4/adc.hpp"
#include "stm32f4/dac.hpp"
#include "stm32f4/dma.hpp"
#include "stm32f4/exti.hpp"
#include "stm32f4/tim.hpp"

#include "../../../test/st/dac_v2_edges.hpp"

namespace {

using namespace brio;

struct Desk : Stm32f4Desk {
    using Chip = Stm32f4Dac;
    /// The converter sits on APB1.
    static constexpr uint32_t bus_hz = Clock::pclk1_hz;

    static constexpr DacTrigger absent = static_cast<DacTrigger>(8);
#if defined(STM32F446xx)
    using Line9 = Nets::PinOf<Nets::bare('C', 9)>;
#endif
    static constexpr DacEdge<DacTrigger> edges[] = {
        dac_timer_edge<Tim<6>>("TIM6's TRGO", DacTrigger::tim6_trgo),
        dac_timer_edge<Tim<2>>("TIM2's TRGO", DacTrigger::tim2_trgo),
        dac_timer_edge<Tim<4>>("TIM4's TRGO", DacTrigger::tim4_trgo),
        dac_timer_edge<Tim<5>>("TIM5's TRGO", DacTrigger::tim5_trgo),
        dac_timer_edge<Tim<7>>("TIM7's TRGO", DacTrigger::tim7_trgo),
        dac_timer_edge<Tim<8>>("TIM8's TRGO", DacTrigger::tim8_trgo),
#if defined(STM32F446xx)
        // The line's event, not its interrupt, is what reaches the converter.
        {"EXTI line 9, on PC9", DacTrigger::exti9,
         [] {
             Line9::output(false);
             return Exti::select(dac_exti_line, 'C') && Exti::sense(dac_exti_line, ExtiSense::rising) &&
                    Exti::event(dac_exti_line, true);
         },
         [] {
             Line9::set();
             (void)delay_us(clock, 2);
             Line9::clear();
         },
         [] {
             (void)Exti::release(dac_exti_line);
             Line9::release();
         }},
#endif
    };
    static void pace(uint32_t period) {
        if (period == 0u) {
            Tim<6>::enable(false);
        } else {
            (void)Tim<6>::set_period(period / (Clock::hz / Tim<6>::clock_hz(clock)) - 1u);
            Tim<6>::enable(true);
        }
    }

    /// The one place of each channel's request.
    template <uint8_t ch>
    using Engine = DmaTxEngine<1, 5 + ch, 7, uint32_t>;
    static_assert(Dac::engine_placed<Engine<0>>(0) && Dac::engine_placed<Engine<1>>(1));
    template <uint8_t ch>
    static void arm(volatile void* data) {
        Dma<1>::init();
        Engine<ch>::arm(data);
    }
    template <uint8_t ch>
    static bool start(const uint32_t* table, uint16_t n) {
        return Engine<ch>::start(std::span<const uint32_t>(table, n));
    }

    static void enable(IRQn_Type line) { Nvic::enable(line); }
    static void disable(IRQn_Type line) { Nvic::disable(line); }

    static uint32_t slow_period() { return 0; }

    // THE PADS READ BACK, on ADC1_IN4 and ADC1_IN5 with the longest sampling.
    static constexpr bool reads_pads = true;
    static uint32_t level(uint8_t ch) {
        static bool ready = false;
        if (!ready) {
            AdcConfig c{};
            c.eoc_per_conversion = true;
            ready = Adc<1>::init(clock, c);
            Adc<1>::sample_time_all(AdcSampleTime::cycles480);
        }
        return ready && Adc<1>::select_channel(ch == 0u ? 4 : 5) ? Adc<1>::read_settled(2) : 0xFFFFu;
    }
    static const char* load(uint8_t ch) {
#if defined(STM32F446xx)
        return ch == 1u ? "the board's LED" : nullptr;
#elif defined(STM32F429xx)
        return ch == 0u ? "the display's VSYNC" : nullptr;
#else
        (void)ch;
        return nullptr;
#endif
    }
    // The STM32F446's sheet (DS10693); the other two boards' are not read and
    // are held to the same figures. Buffered: the DAC's offset of 10 mV, 12.4
    // codes at 3.3 V, its gain error of 0.5 %, 19 at the highest code read,
    // its INL of 4 (table 85), the ADC's 5 (table 76) and four times its
    // noise's 0.91 rms (table 79). 44.1.
    static constexpr uint32_t level_buffered = 45;
    // Unbuffered: the same, the gain's 20.2 at code 4032, and the pad's
    // leakage of 1 uA (table 56) through the output's 15 kOhm (table 85, RO),
    // 15 mV or 18.6 codes. 63.9.
    static constexpr uint32_t level_unbuffered = 64;
};
// The program arms the engines, so it says whose they are.
static_assert(dma_engine_claim<Desk::Engine<0>, DmaOwner<DmaPeriph::dac, 1, DmaSignal::tx>>());
static_assert(dma_engine_claim<Desk::Engine<1>, DmaOwner<DmaPeriph::dac, 2, DmaSignal::tx>>());

using Suite = DacV2Suite<Desk>;

template <typename Engine>
void ended() {
    if ((Engine::service() & Engine::flag_complete) != 0u) {
        (void)Engine::complete();
    }
}

} // namespace

/// TIM6's vector too, whose interrupt is not on here.
extern "C" void TIM6_DAC_IRQHandler() { Suite::isr(); }
extern "C" void DMA1_Stream5_IRQHandler() { ended<Desk::Engine<0>>(); }
extern "C" void DMA1_Stream6_IRQHandler() { ended<Desk::Engine<1>>(); }
#if defined(STM32F429xx)
extern "C" void USART1_IRQHandler() { (void)Desk::Console::isr(); }
#elif defined(STM32F469xx)
extern "C" void USART3_IRQHandler() { (void)Desk::Console::isr(); }
#else
extern "C" void USART2_IRQHandler() { (void)Desk::Console::isr(); }
#endif
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_dac_v2 - ST's DAC, version 2, on an STM32F4\r\n"
                "PA4 and PA5 are driven: nothing else may drive them, take their wires out");
    Nets::rest();
    Suite::letters();
    Desk::serve();
}
