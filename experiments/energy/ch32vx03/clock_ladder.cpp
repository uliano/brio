// clock_ladder - the supply current of a CH32V203 or a CH32V303 against its
// clock, read by the source-measure unit that feeds the board (see
// ../README.md for the experiment this belongs to; ../ladder_smu.py is the
// host's half). The commands are those of ../stm32h5/clock_ladder.cpp, whose
// header says what each one holds; the body is shared,
// ../clock_ladder_body.hpp. What is this family's:
//
//   the rates      144, 112, 72, 56, 24 and 20 MHz on the PLL from the HSI,
//                  and the HSI's own 8 MHz. There is no voltage to choose: the
//                  regulator gives one
//   STOP [0|1]     0: a Stop on the main regulator; 1: on the low-power one
//   DUTY ... 0     its Stop is the second
//   GATE <0|1>     1: in Sleep the SRAM's clock stops too, the one clock this
//                  family can gate in Sleep alone
//
// The period is the RTC's alarm, placed again by its own handler: this family
// has no wake-up timer.
//
// build: boards = v203c8, v303cb
// build: monitor_speed = 115200

#include <stdint.h>

#include "board.hpp"

#include "ch32vx03/clock.hpp"
#include "ch32vx03/exti.hpp"
#include "ch32vx03/pfic.hpp"
#include "ch32vx03/pin.hpp"
#include "ch32vx03/platform.hpp"
#include "ch32vx03/pwr.hpp"
#include "ch32vx03/rtc.hpp"
#include "ch32vx03/sleep.hpp"
#include "ch32vx03/ticker.hpp"
#include "ch32vx03/usart.hpp"
#include "kernel/event_queue.hpp"
#include "kernel/fsm.hpp"
#include "kernel/tenuto.hpp"
#include "kernel/time.hpp"
#include "kernel/time_event.hpp"
#include "util/crc.hpp"
#include "util/line_reader.hpp"
#include "util/power.hpp"
#include "util/print.hpp"
#include "util/proto/line_parser.hpp"

namespace {

using Serial = brio::Uart<board::console_usart, brio::Ch32vx03Platform<>>;

template <uint32_t hz>
using Pll = brio::Clock<brio::ClockSource::pll, hz>;

using SysClock = brio::DynamicClock<
    brio::Rates<Pll<144'000'000>, Pll<112'000'000>, Pll<72'000'000>, Pll<56'000'000>, Pll<24'000'000>,
                Pll<20'000'000>, brio::Clock<brio::ClockSource::internal, 8'000'000>>,
    brio::Ticker, Serial>;
using P = brio::Managed<brio::Ch32vx03Platform<>, SysClock>;
using Pm = brio::RateManager<P>;
using Site = brio::Ch32vx03TimedSleepSite<P, SysClock>;   // its init() sets the RTC up
using Stop = Site::Plain;                                 // and its plain half stops the chip

constexpr SysClock clock;
constexpr Serial serial;
constexpr uint32_t console_baud = 115200;
constexpr uint32_t full_hz = 144'000'000;
constexpr uint32_t mega = 1'000'000u;
constexpr uint32_t wake_hz = Site::tr_hz;   // the crystal over 32, the RTC's count
constexpr uint32_t periods_per_second = 8u;

constexpr const char* board_name = board::type.data();
constexpr const char* rates_refusal = "refused: the rates are 144, 112, 72, 56, 24, 20 and 8 MHz";
constexpr uint32_t shallow_stop = 0;
constexpr uint32_t deep_stop = 1;

void sleep_clocks(bool all) {
    if (all) {
        brio::Rcc::enable(brio::Bus::hb, brio::rcc_hb_sram);
    } else {
        brio::Rcc::disable(brio::Bus::hb, brio::rcc_hb_sram);
    }
}

/// Every pad but the debug port's and the console's as an analog input, its
/// Schmitt trigger off: reset leaves them floating digital inputs. It also
/// keeps this board off the wires of a peer it may be joined to.
template <char letter>
void park_port(uint16_t keep) {
    using Pads = brio::Port<letter>;
    Pads::configure_pins(static_cast<uint16_t>(Pads::bonded & ~keep),
                         brio::pin_nibble(brio::PinMode::analog, brio::PinDrive::push_pull, brio::PinSpeed::slow));
    brio::Rcc::disable(brio::Bus::pb2, brio::gpio_clock_for(letter));   // the console opens its own again
}

void cycles_init() {}

uint32_t cycles_of(void (*f)()) {
    const uint32_t t0 = brio::Ticker::cycles();   // HCLK, the tick's handler included
    f();
    return brio::Ticker::cycles() - t0;
}

bool boot_after_standby() {
    park_port<'A'>((1u << 9) | (1u << 10) | (1u << 13) | (1u << 14));
    park_port<'B'>(0);
    park_port<'C'>(0);
    park_port<'D'>(0);
    const bool was = brio::Pwr::standby_flag();
    brio::Pwr::clear_flags();
    return was;
}

uint32_t wake_step;   // the counts of a period
uint32_t wake_at;     // the alarm standing

/// The alarm's line is an interrupt and an event: the first is what the
/// program waits for, the second what ends a WFE in a Stop.
bool wake_every(uint32_t counts) {
    (void)brio::Exti::interrupt(brio::Rtc::wake_line, false);
    (void)brio::Exti::event(brio::Rtc::wake_line, false);
    if (!brio::Rtc::synchronize()) {   // a Stop leaves the counter's copy stale
        return false;
    }
    wake_step = counts;
    wake_at = brio::Rtc::count() + counts;
    if (!brio::Rtc::alarm(wake_at)) {
        return false;
    }
    (void)brio::Rtc::alarm_isr();   // whatever an earlier value matched
    brio::Pfic::clear_pending(brio::Irq::rtc_alarm);
    return brio::Exti::interrupt(brio::Rtc::wake_line, true) && brio::Exti::event(brio::Rtc::wake_line, true);
}

[[gnu::always_inline]] inline void wake_isr() {
    (void)brio::Rtc::alarm_isr();
    wake_at = wake_at + wake_step;
    (void)brio::Rtc::alarm(wake_at);   // two to three RTCCLK periods, spun
}

/// Twice: an interrupt served since the last sleep, the console's for one,
/// leaves its event latched, and the first wait ends on it at once.
void enter_standby() {
    brio::Pwr::enter(brio::PwrMode::standby);
    brio::Pwr::enter(brio::PwrMode::standby);
    (void)brio::Pwr::arm(brio::PwrMode::sleep);
}

/// The debug module's word: read here, never written, a write from the
/// program resets the chip.
bool debug_in_stop() { return brio::Pwr::debug_holds_clocks(); }

}  // namespace

#include "../clock_ladder_body.hpp"

BRIO_CH32_VECTOR(usart1_handler) { on_console_interrupt(); }
BRIO_CH32_VECTOR(systick_handler) { brio::Ticker::tick(); }
BRIO_CH32_VECTOR(rtc_alarm_handler) { on_period(); }
