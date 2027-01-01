// test_st_dac_v2 (stm32g0) - the suite of ST's digital-to-analog converter on
// an STM32G0, whose block is version 4.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/dac_v2_suite.hpp; the driver under test is brio/st/dac_v2.hpp
// through this family's table (brio/stm32g0/dac.hpp). This file states the
// triggers, the two DMA channels, the slow clock, the ADC that reads the pads
// and the vectors; the clock, the counter and the console are the family's
// desk (test/st/desk_stm32g0.hpp).
//
// NOTHING TO WIRE: the converter drives PA4 and PA5, and the ADC reads them
// back on its channels 4 and 5 (letter v). By the board's table
// (test/st/nets_stm32g0.hpp) PA5 is bare and PA4 is the near end of the net
// `nss`, whose other pads are released: a level on either is a wrong verdict
// in v and two outputs against each other. The NUCLEO-G0B1RE's LED on PA5
// does not load the output. Every other letter reads the block's registers
// and passes with anything on the pads.
//
// The trigger input of EXTI line 9 is fired by PC9's own pull resistors, on
// the packages that bond PC9; the LQFP48 does not (DS13560 table 12), and
// the row is not there.
//
// build: boards = g0b1cb,g0b1re,g071rb
// build: monitor_speed = 115200

#include <stdint.h>

#include <array>

#include "../../../test/st/desk_stm32g0.hpp"
#include "../../../test/st/nets_stm32g0.hpp"
#include "stm32g0/adc.hpp"
#include "stm32g0/dac.hpp"
#include "stm32g0/dma.hpp"
#include "stm32g0/exti.hpp"
#include "stm32g0/lptim.hpp"
#include "stm32g0/tim.hpp"

#include "../../../test/st/dac_v2_edges.hpp"

namespace {

using namespace brio;

using Edge = DacEdge<DacTrigger>;

/// An LPTIM's output as a trigger: it is a waveform, so an edge is the
/// counter started, let past its compare value and stopped. A period of 2000
/// cycles holds one rising edge; those of a second period convert the same
/// code again.
template <typename L>
bool lptim_ready() {
    L::init();
    L::kernel_clock(LptimClock::pclk);
    return L::configure({});
}
template <typename L>
constexpr Edge lptim_edge(const char* name, DacTrigger trigger) {
    return {name, trigger, &lptim_ready<L>,
            [] {
                L::enable();
                (void)L::set_arr(2000);
                (void)L::wait_arr_ok();
                (void)L::set_cmp(1000);
                (void)L::wait_cmp_ok();
                (void)L::start_continuous();
                (void)delay_us(Stm32g0Desk::clock, 80);
                (void)lptim_ready<L>();
            },
            [] { L::release(); }};
}

/// TIM2 is the desk's counter and stays running: its update event is given
/// all the same, and starts the count from zero between two waits.
constexpr Edge tim2_edge{"TIM2's TRGO", DacTrigger::tim2_trgo,
                         [] { return Tim<2>::master(TimMasterMode::update); }, [] { Tim<2>::update(); },
                         [] { (void)Tim<2>::master(TimMasterMode::reset); }};

/// EXTI line 9 by PC9, walked up by its own pull: 300 us is seven time
/// constants of 55 kOhm (DS13560 table 55, the most) into 800 pF.
constexpr bool line9_bonded = pad_bonded('C', 9);
using Line9 = Pin<'C', line9_bonded ? 9 : 13>;
constexpr Edge exti9_edge{"EXTI line 9, on PC9", DacTrigger::exti9,
                          [] {
                              Line9::input(PinPull::down);
                              (void)delay_us(Stm32g0Desk::clock, 300);
                              return Exti::select(9, 'C') && Exti::sense(9, ExtiSense::rising);
                          },
                          [] {
                              Line9::pull(PinPull::up);
                              (void)delay_us(Stm32g0Desk::clock, 300);
                              Line9::pull(PinPull::down);
                              (void)delay_us(Stm32g0Desk::clock, 300);
                          },
                          [] {
                              (void)Exti::release(9);
                              Line9::release();
                          }};

constexpr std::array<Edge, 8> inside{
    dac_timer_edge<Tim<6>>("TIM6's TRGO", DacTrigger::tim6_trgo),
    dac_timer_edge<Tim<1>>("TIM1's TRGO", DacTrigger::tim1_trgo),
    tim2_edge,
    dac_timer_edge<Tim<3>>("TIM3's TRGO", DacTrigger::tim3_trgo),
    dac_timer_edge<Tim<7>>("TIM7's TRGO", DacTrigger::tim7_trgo),
    dac_timer_edge<Tim<15>>("TIM15's TRGO", DacTrigger::tim15_trgo),
    lptim_edge<Lptim<1>>("LPTIM1's output", DacTrigger::lptim1_out),
    lptim_edge<Lptim<2>>("LPTIM2's output", DacTrigger::lptim2_out),
};

struct Desk : Stm32g0Desk {
    using Chip = Stm32g0Dac;
    /// The converter sits on the APB, whose prescaler is kept at 1.
    static constexpr uint32_t bus_hz = Clock::hz;

    static constexpr DacTrigger absent = static_cast<DacTrigger>(4);
    static constexpr auto edges = [] {
        std::array<Edge, inside.size() + (line9_bonded ? 1u : 0u)> all{};
        for (size_t i = 0; i < inside.size(); ++i) {
            all[i] = inside[i];
        }
        if constexpr (line9_bonded) {
            all[inside.size()] = exti9_edge;
        }
        return all;
    }();
    static void pace(uint32_t period) {
        if (period == 0u) {
            Tim<6>::enable(false);
        } else {
            (void)Tim<6>::set_period(period - 1u);
            Tim<6>::enable(true);
        }
    }

    template <uint8_t ch>
    using Engine = DmaLoopEngine<1, ch + 1u, uint32_t>;
    template <uint8_t ch>
    static bool start(const uint32_t* table, uint16_t n) {
        return Engine<ch>::start(table, n);
    }

    static void enable(IRQn_Type line) { Nvic::enable(line); }
    static void disable(IRQn_Type line) { Nvic::disable(line); }

    /// The LSI: 29.5 kHz at least (DS13560 table 46).
    static uint32_t slow_period() {
        Rcc::lsi_enable(true);
        return Rcc::lsi_wait_ready() ? Clock::hz / 29'500u + 1u : 0u;
    }

    // THE PADS READ BACK, on ADC_IN4 and ADC_IN5 with the longest sampling.
    static constexpr bool reads_pads = true;
    static uint32_t level(uint8_t ch) {
        static bool ready = false;
        if (!ready) {
            ready = Adc::init(clock, AdcConfig{.clock_mode = AdcClockMode::pclk_div2,
                                               .sample1 = AdcSampleTime::cycles160_5});
        }
        if (!ready || !Adc::select_channel(ch == 0u ? 4 : 5)) {
            return 0xFFFFu;
        }
        (void)Adc::read();
        return Adc::read();
    }
    // Buffered: the DAC's total unadjusted error, 30 codes (DS13560 table
    // 66), the ADC's 6.5 (table 64, ET, 2 to 3.6 V), and the ADC's noise: 9.6
    // effective bits at least (table 64) are 2^2.4 times the 0.29 codes rms
    // of a perfect converter, 1.5, and 7.6 at five sigma. 44.1.
    static constexpr uint32_t level_buffered = 45;
    // Unbuffered: 12 (table 66), 6.5, 7.6, and the pad's leakage of 150 nA
    // (table 55, TT_a) through the output's 13.8 kOhm (table 65, RO), 2.1 mV
    // or 2.6 codes at 3.3 V. 28.7.
    static constexpr uint32_t level_unbuffered = 29;
};

using Suite = DacV2Suite<Desk>;

template <typename Engine>
void lap() {
    if ((Engine::service() & Engine::flag_complete) != 0u) {
        (void)Engine::complete();
    }
}

} // namespace

/// TIM6's and LPTIM1's vector too; neither has an interrupt on here.
extern "C" void BRIO_STM32G0_TIM6_HANDLER() { Suite::isr(); }
extern "C" void DMA1_Channel1_IRQHandler() { lap<Desk::Engine<0>>(); }
extern "C" void DMA1_Channel2_3_IRQHandler() { lap<Desk::Engine<1>>(); }
extern "C" void BRIO_STM32G0_USART2_HANDLER() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_dac_v2 - ST's DAC, version 4, on an STM32G0\r\n"
                "PA4 and PA5 are driven: nothing else may drive them");
    Nets::rest();
    Suite::letters();
    Desk::serve();
}
