// test_st_dac_v2 (stm32h5) - the suite of ST's digital-to-analog converter on
// an STM32H5, whose block is version 6.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/dac_v2_suite.hpp; the driver under test is brio/st/dac_v2.hpp
// through this family's table (brio/stm32h5/dac.hpp). This file states the
// triggers, the two DMA channels, the slow clock, the ADC that reads the pads
// and the vectors; the clock, the counter and the console are the family's
// desk (test/st/desk_stm32h5.hpp).
//
// NOTHING TO WIRE, AND TWO PADS TO LEAVE FREE: the converter drives PA4 and
// PA5, and ADC1 and ADC2 read them back on their channel 18 and 19 (letter
// v). Both are bare by the board's table (test/st/nets_stm32h5.hpp). A level
// on one of them is a wrong verdict in v and two outputs against each other;
// every other letter reads the block's registers and passes with anything on
// the pads.
//
// The trigger input of EXTI line 9 is not fired: the LQFP48 bonds no pad of
// that line but PA9, the console, and the LQFP64 only PC9 beside it, which
// the bench boards wire to a memory card's socket.
//
// build: boards = h562rg,h562vg,h523ce
// build: monitor_speed = 115200

#include <stdint.h>

#include <span>

#include "../../../test/st/desk_stm32h5.hpp"
#include "../../../test/st/nets_stm32h5.hpp"
#include "stm32h5/adc.hpp"
#include "stm32h5/dac.hpp"
#include "stm32h5/dma.hpp"
#include "stm32h5/lptim.hpp"
#include "stm32h5/tim.hpp"

#include "../../../test/st/dac_v2_edges.hpp"

namespace {

using namespace brio;

/// An LPTIM's channel 1 as a trigger: its output is a waveform, so an edge is
/// the counter started, let past its compare value and stopped. A period of
/// 2000 cycles holds one rising edge; those of a second period convert the
/// same code again.
template <typename L>
constexpr DacEdge<DacTrigger> lptim_edge(const char* name, DacTrigger trigger) {
    return {name, trigger,
            [] {
                L::init();
                L::kernel_clock(LptimClock::pclk);
                return L::configure({}) && L::channel(0, {});
            },
            [] {
                L::enable();
                (void)L::set_arr(2000);
                (void)L::wait_arr_ok();
                (void)L::set_compare(0, 1000);
                (void)L::wait_cmp_ok(0);
                (void)L::start_continuous();
                (void)delay_us(Stm32h5Desk::clock, 20);
                L::reset();
                (void)L::configure({});
                (void)L::channel(0, {});
            },
            [] { L::release(); }};
}

struct Desk : Stm32h5Desk {
    using Chip = Stm32h5Dac;
    /// The converter sits on AHB2, at HCLK.
    static constexpr uint32_t bus_hz = Clock::hz;

    static constexpr DacTrigger absent = static_cast<DacTrigger>(9);
    static constexpr DacEdge<DacTrigger> edges[] = {
        dac_timer_edge<Tim<6>>("TIM6's TRGO", DacTrigger::tim6_trgo),
        dac_timer_edge<Tim<1>>("TIM1's TRGO", DacTrigger::tim1_trgo),
        dac_timer_edge<Tim<2>>("TIM2's TRGO", DacTrigger::tim2_trgo),
        dac_timer_edge<Tim<4>>("TIM4's TRGO", DacTrigger::tim4_trgo),
        dac_timer_edge<Tim<5>>("TIM5's TRGO", DacTrigger::tim5_trgo),
        dac_timer_edge<Tim<7>>("TIM7's TRGO", DacTrigger::tim7_trgo),
        dac_timer_edge<Tim<8>>("TIM8's TRGO", DacTrigger::tim8_trgo),
        dac_timer_edge<Tim<15>>("TIM15's TRGO", DacTrigger::tim15_trgo),
        lptim_edge<Lptim<1>>("LPTIM1's channel 1", DacTrigger::lptim1_ch1),
        lptim_edge<Lptim<2>>("LPTIM2's channel 1", DacTrigger::lptim2_ch1),
    };
    static void pace(uint32_t period) {
        if (period == 0u) {
            Tim<6>::enable(false);
        } else {
            (void)Tim<6>::set_period(period - 1u);
            Tim<6>::enable(true);
        }
    }
    static_assert(Tim<6>::clock_hz(Clock{}) == Clock::hz, "TIM6 counts at the desk's rate");

    template <uint8_t ch>
    using Engine = DmaLoopEngine<1, ch, uint32_t>;
    template <uint8_t ch>
    static bool start(const uint32_t* table, uint16_t n) {
        return Engine<ch>::start(std::span<const uint32_t>(table, n));
    }

    static void enable(IRQn_Type line) { Nvic::enable(line); }
    static void disable(IRQn_Type line) { Nvic::disable(line); }

    /// The board's 32.768 kHz crystal, given three seconds to start (its
    /// tSU(LSE) is two, typical), or else the LSI, 32 kHz: counted at half
    /// its rate, no closer figure is needed of a limit.
    static uint32_t slow_period() {
        if (!Rcc::lse_ready()) {
            (void)Rcc::lse_enable(LseDrive::medium_high);
            const uint32_t t0 = cycles();
            while (!Rcc::lse_ready() && cycles() - t0 < 3u * Clock::hz) {
            }
        }
        if (Rcc::lse_ready()) {
            Dac::hold_clock(DacHoldClock::lse);
            return Clock::hz / 32'768u + 1u;
        }
        Rcc::lsi_enable(true);
        (void)delay_us(clock, 1000);
        Dac::hold_clock(DacHoldClock::lsi);
        return Rcc::lsi_ready() ? Clock::hz / 16'000u : 0u;
    }

    // THE PADS READ BACK. PA4 is channel 18 and PA5 channel 19 of both
    // converters; the longest sampling, for the 16 kOhm of an output without
    // its buffer.
    static constexpr bool reads_pads = true;
    static uint32_t level(uint8_t ch) {
        return ch == 0u ? read<Adc<1>, Nets::PinOf<Nets::bare('A', 4)>>() : read<Adc<2>, Nets::PinOf<Nets::bare('A', 5)>>();
    }
    template <typename Converter, typename Pad>
    static uint32_t read() {
        static bool ready = false;
        if (!ready) {
            ready = Converter::init(clock, AdcConfig{.sample = AdcSampleTime::c640_5}) &&
                    Converter::select_channel(AnalogIn<Pad>::channel);
        }
        return ready ? Converter::read_settled(2) : 0xFFFFu;
    }
    // Buffered: the DAC's total unadjusted error, 30 codes at most (DS14258
    // table 99, TUE), the ADC's 12 (table 97, ET) and its noise's 3.3 at five
    // sigma: 45.3. Table 97 is characterized on BGA packages.
    static constexpr uint32_t level_buffered = 46;
    // Unbuffered: the DAC's 12, the ADC's 12, the pad's leakage of 200 nA
    // (table 58) through the 16 kOhm of the output (table 98, RO), 3.2 mV or
    // 4 codes, and the noise's 3.3: 31.3.
    static constexpr uint32_t level_unbuffered = 32;
};

using Suite = DacV2Suite<Desk>;

} // namespace

extern "C" void DAC1_IRQHandler() { Suite::isr(); }
extern "C" void GPDMA1_Channel0_IRQHandler() {
    if ((Desk::Engine<0>::service() & Desk::Engine<0>::flag_complete) != 0u) {
        (void)Desk::Engine<0>::complete();
    }
}
extern "C" void GPDMA1_Channel1_IRQHandler() {
    if ((Desk::Engine<1>::service() & Desk::Engine<1>::flag_complete) != 0u) {
        (void)Desk::Engine<1>::complete();
    }
}
extern "C" void USART1_IRQHandler() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_dac_v2 - ST's DAC, version 6, on an STM32H5\r\n"
                "PA4 and PA5 are driven: nothing else may drive them, take their wires out");
    Nets::rest();
    Suite::letters();
    Desk::serve();
}
