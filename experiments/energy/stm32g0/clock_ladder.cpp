// clock_ladder - the supply current of an STM32G0B1 against its clock, read
// by an ammeter in the place of the board's IDD jumper, which feeds the
// microcontroller alone (see ../README.md for the experiment this belongs to;
// ../ladder_smu.py is the host's half). The commands are those of
// ../stm32h5/clock_ladder.cpp, whose header says what each one holds; the
// body is shared, ../clock_ladder_stm32.hpp. What is this chip's:
//
//   the rates      64, 48, 32 and 24 MHz on the PLL in the regulator's Range 1;
//                  16, 8 and 4 MHz on HSI16 in Range 2, the lower voltage;
//                  2 MHz in low-power run, on the low-power regulator
//   STOP [0|1]     Stop 0 (the main regulator) or Stop 1 (the low-power one)
//   DUTY ... 0     its Stop is Stop 1
//   GATE <0|1>     1: in Sleep the clocks of the flash, the SRAM, the ports
//                  and every peripheral but the console's stop too
//
// build: boards = g0b1re
// build: monitor_speed = 115200

#include <stdint.h>

#include "kernel/event_queue.hpp"
#include "kernel/fsm.hpp"
#include "kernel/tenuto.hpp"
#include "kernel/time.hpp"
#include "kernel/time_event.hpp"
#include "stm32g0/clock.hpp"
#include "stm32g0/nvic.hpp"
#include "stm32g0/platform.hpp"
#include "stm32g0/pwr.hpp"
#include "stm32g0/rtc.hpp"
#include "stm32g0/sleep.hpp"
#include "stm32g0/ticker.hpp"
#include "stm32g0/usart.hpp"
#include "util/crc.hpp"
#include "util/line_reader.hpp"
#include "util/power.hpp"
#include "util/print.hpp"
#include "util/proto/line_parser.hpp"

namespace {

using Serial = brio::Uart<2, brio::UartPins{.tx = {'A', 2, brio::PinFunction::af1},
                                            .rx = {'A', 3, brio::PinFunction::af1}}>;

template <uint32_t hz>
using Pll = brio::Clock<brio::ClockSource::pll, hz>;
template <uint32_t hz, brio::PowerRegime regime = brio::PowerRegime::range2>
using Hsi = brio::Clock<brio::ClockSource::internal, hz, regime>;

using SysClock = brio::DynamicClock<
    brio::Rates<Pll<64'000'000>, Pll<48'000'000>, Pll<32'000'000>, Pll<24'000'000>, Hsi<16'000'000>,
                Hsi<8'000'000>, Hsi<4'000'000>, Hsi<2'000'000, brio::PowerRegime::low_power_run>>,
    brio::Ticker, Serial>;
using P = brio::Managed<brio::Stm32g0Platform<>, SysClock>;
using Pm = brio::RateManager<P>;
using Site = brio::Stm32g0TimedSleepSite<P, SysClock>;   // its init() sets the RTC up
using Stop = Site::Plain;                                // and its plain half stops the chip

constexpr SysClock clock;
constexpr Serial serial;
constexpr uint32_t console_baud = 115200;
constexpr uint32_t full_hz = 64'000'000;
constexpr uint32_t mega = 1'000'000u;
constexpr uint32_t wake_hz = 2048u;         // the LSI over 16, roughly: an RC sets the period
constexpr uint32_t periods_per_second = 8u;

constexpr const char* board_name = "g0b1re";
constexpr const char* rates_refusal = "refused: the rates are 64, 48, 32, 24, 16, 8, 4 and 2 MHz";
constexpr uint32_t shallow_stop = 0;
constexpr uint32_t deep_stop = 1;

/// The sleep-mode enables say which clocks stay on in Sleep. Written here
/// and not by a driver: this measures an offer of the silicon brio does not
/// take. APBSMENR1 keeps the console's bit.
void sleep_clocks(bool all) {
    const uint32_t on = all ? 0xffff'ffffu : 0u;   // every bit that exists is set out of reset
    RCC->IOPSMENR = on;
    RCC->AHBSMENR = on;
    RCC->APBSMENR1 = on | RCC_APBSMENR1_USART2SMEN;
    RCC->APBSMENR2 = on;
}

/// A Cortex-M0+ has no cycle counter: the millisecond tick over enough
/// rounds to make its one count of error small.
void cycles_init() {}

uint32_t cycles_of(void (*f)()) {
    constexpr uint32_t times = 256;
    const uint32_t t0 = brio::Ticker::ticks();
    for (uint32_t i = 0; i < times; ++i) {
        f();
    }
    return (brio::Ticker::ticks() - t0) * (SysClock::hz() / 1000u / times);
}

/// Also takes back what a probe may have left: with DBG_STOP set a Stop
/// keeps its clocks, and only a power cycle would clear it.
bool boot_after_standby() {
    brio::Pwr::debug_in_stop(false);
    const bool was = brio::Pwr::standby_flag();
    brio::Pwr::clear_wakeup_flags();
    return was;
}

[[gnu::always_inline]] inline bool wake_every(uint32_t counts) { return brio::Rtc::set_wakeup(brio::RtcWakeupClock::div16, counts - 1u); }

[[gnu::always_inline]] inline void wake_isr() { (void)brio::Rtc::isr(); }

[[gnu::always_inline]] inline void enter_standby() {
    brio::Pwr::enter(brio::PwrMode::standby);
    (void)brio::Pwr::arm(brio::PwrMode::sleep);
}

[[gnu::always_inline]] inline bool debug_in_stop() { return brio::Pwr::debug_in_stop(); }

}  // namespace

#include "../clock_ladder_stm32.hpp"

extern "C" void USART2_LPUART2_IRQHandler() { on_console_interrupt(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }
extern "C" void RTC_TAMP_IRQHandler() { on_period(); }
