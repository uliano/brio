// clock_ladder - the supply current of an STM32F446 against its clock, read
// by an ammeter in the place of a Nucleo board's IDD jumper, which feeds the
// microcontroller alone (see ../README.md for the experiment this belongs to;
// ../ladder_meter.py is the host's half). The commands are those of
// ../stm32h5/clock_ladder.cpp, whose header says what each one holds; the
// body is shared, ../clock_ladder_stm32.hpp. What is this chip's:
//
//   the rates      180 MHz in regulator scale 1 with the over-drive, 168 in
//                  scale 1 without it, 144 in scale 2, 120, 72 and 24 in
//                  scale 3, the lowest voltage, all on the PLL from the
//                  HSI; the HSI's 16 MHz; and 8 MHz, the ST-LINK's clock
//                  into HSE in bypass
//   STOP [0|1]     0: a Stop on the main regulator, the flash awake; 1: on
//                  the low-power regulator, the flash in power-down
//   DUTY ... 0     its Stop is the second
//   GATE <0|1>     1: in Sleep the clocks of the flash, the SRAMs, the ports
//                  and every peripheral but the console's stop too
//
// build: boards = f446re
// build: monitor_speed = 115200

#include <initializer_list>
#include <stdint.h>

#include "kernel/event_queue.hpp"
#include "kernel/fsm.hpp"
#include "kernel/tenuto.hpp"
#include "kernel/time.hpp"
#include "kernel/time_event.hpp"
#include "stm32f4/clock.hpp"
#include "stm32f4/dwt.hpp"
#include "stm32f4/nvic.hpp"
#include "stm32f4/platform.hpp"
#include "stm32f4/pwr.hpp"
#include "stm32f4/rtc.hpp"
#include "stm32f4/sleep.hpp"
#include "stm32f4/ticker.hpp"
#include "stm32f4/usart.hpp"
#include "util/crc.hpp"
#include "util/line_reader.hpp"
#include "util/power.hpp"
#include "util/print.hpp"
#include "util/proto/line_parser.hpp"

namespace {

using Serial = brio::Uart<2, brio::UartPins{.tx = {'A', 2, brio::PinFunction::af7},
                                            .rx = {'A', 3, brio::PinFunction::af7}}>;

template <uint32_t hz>
using Pll = brio::Clock<brio::ClockSource::pll_hsi, hz>;

using SysClock = brio::DynamicClock<
    brio::Rates<Pll<180'000'000>, Pll<168'000'000>, Pll<144'000'000>, Pll<120'000'000>, Pll<72'000'000>,
                Pll<24'000'000>,
                brio::Clock<brio::ClockSource::hsi, 16'000'000>,
                brio::Clock<brio::ClockSource::hse, 8'000'000, 8'000'000, brio::HseMode::bypass>>,
    brio::Ticker, Serial>;
using P = brio::Managed<brio::Stm32f4Platform<>, SysClock>;
using Pm = brio::RateManager<P>;
using Site = brio::Stm32f4TimedSleepSite<P, SysClock>;   // its init() sets the RTC up
using Stop = Site::Plain;                                // and its plain half stops the chip

constexpr SysClock clock;
constexpr Serial serial;
constexpr uint32_t console_baud = 115200;
constexpr uint32_t full_hz = 180'000'000;
constexpr uint32_t mega = 1'000'000u;
constexpr uint32_t wake_hz = 2048u;         // the LSE over 16, the wake-up timer's clock
constexpr uint32_t periods_per_second = 8u;

constexpr const char* board_name = "f446re";
constexpr const char* rates_refusal = "refused: the rates are 180, 168, 144, 120, 72, 24, 16 and 8 MHz";
constexpr uint32_t shallow_stop = 0;
constexpr uint32_t deep_stop = 1;

/// The low-power enables say which clocks stay on in Sleep. Written here and
/// not by a driver: this measures an offer of the silicon brio does not
/// take. APB1LPENR keeps the console's bit.
void sleep_clocks(bool all) {
    const uint32_t on = all ? 0xffff'ffffu : 0u;   // every bit that exists is set out of reset
    RCC->AHB1LPENR = on;
    RCC->AHB2LPENR = on;
    RCC->AHB3LPENR = on;
    RCC->APB1LPENR = on | RCC_APB1LPENR_USART2LPEN;
    RCC->APB2LPENR = on;
}

/// Every pad but the debug port's and the console's as an analog input, its
/// Schmitt trigger off. This family's pads leave reset as digital inputs:
/// left floating, and PH0 with the ST-LINK's 8 MHz on it, they take current
/// in every state but Standby. The crystal's pads and HSE's are their
/// oscillators' while those run.
void park_pads() {
    constexpr uint32_t ports = RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN | RCC_AHB1ENR_GPIOCEN |
                               RCC_AHB1ENR_GPIODEN | RCC_AHB1ENR_GPIOHEN;
    constexpr uint32_t debug_port = (3u << (2u * 13u)) | (3u << (2u * 14u));   // PA13, PA14
    RCC->AHB1ENR |= ports;
    (void)RCC->AHB1ENR;
    GPIOA->MODER |= ~debug_port;
    GPIOA->PUPDR &= debug_port;
    for (GPIO_TypeDef* port : {GPIOB, GPIOC, GPIOD, GPIOH}) {
        port->MODER = 0xffff'ffffu;
        port->PUPDR = 0u;
    }
    RCC->AHB1ENR &= ~ports;   // the console opens its own again
}

void cycles_init() { (void)brio::CycleCounter::init(); }

uint32_t cycles_of(void (*f)()) {
    brio::disable_interrupts();
    const uint32_t t0 = brio::CycleCounter::now();
    f();
    const uint32_t cycles = brio::CycleCounter::now() - t0;
    brio::enable_interrupts();
    return cycles;
}

/// Also takes back what a probe may have left: with its bits set the chip
/// keeps its clocks in Sleep and in a Stop, and they outlive a reset.
bool boot_after_standby() {
    park_pads();
    brio::Pwr::debug_low_power(false);
    const bool was = brio::Pwr::standby_flag();
    brio::Pwr::clear_standby_flag();
    brio::Pwr::clear_wakeup_flags();
    return was;
}

bool wake_every(uint32_t counts) { return brio::Rtc::set_wakeup(brio::RtcWakeupClock::div16, counts - 1u); }

[[gnu::always_inline]] inline void wake_isr() { (void)brio::Rtc::wakeup_isr(); }

void enter_standby() {
    brio::Pwr::enter(brio::PwrMode::standby);
    (void)brio::Pwr::arm(brio::PwrMode::sleep);
}

bool debug_in_stop() { return brio::Pwr::debug_in_stop(); }

}  // namespace

#include "../clock_ladder_stm32.hpp"

extern "C" void USART2_IRQHandler() { on_console_interrupt(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }
extern "C" void RTC_WKUP_IRQHandler() { on_period(); }
