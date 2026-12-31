// test_stm32_wait - the bench suite for the waits the STM32G0's bus
// drivers time on the clock init() bound them to: the SPI host's select
// setup time (a Request's cs_setup_us, st/spi_v3.hpp) and the I2C
// host's unstick() half bit (stm32g0/i2c.hpp). Each is a delay_us() on
// the clock itself (cortexm/delay.hpp's delay_bound()), and a wait the
// clock refuses - SysTick not running - is answered as a refusal, never
// taken for a wait served. The STM32G0 has no clock security system on
// its HSE, so no crystal's fall moves the rate under a wait here
// (stm32g0/clock.hpp).
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp owns that grammar).
//
// NOTHING TO WIRE. The console is the board file's USART2. The SPI host is
// SPI2 on PB13 (SCK), PB14 (MISO, pulled up) and PB15 (MOSI), its select a
// GPIO on PB12; the I2C host is I2C2 on PB10 and PB11 with the pads' own
// pull-ups: pads no wire of a pair reaches. The pads are their own
// witnesses: EXTI line 12 sees the select's falls, line 13 SCK's rises
// (the EXTI watches a pad in alternate mode too, stm32g0/exti.hpp).
//
// What is exercised, letter by letter:
//   a  THE SETUP REFUSED WITH SYSTICK STOPPED: start() answers spi_rejected
//      within the call, the select never fell, no SCK edge, the receive
//      buffer untouched; the same request with SysTick running, spi_ok,
//      one fall and eight rises
//   b  UNSTICK REFUSED WITH SYSTICK STOPPED: i2c_unstick_untimed, both pads
//      still the peripheral's; with SysTick running, 0 on a healthy wire
// and `z` runs them all.
//
// build: boards = g0b1cb
// build: monitor_speed = 115200

#include <stdint.h>

#include "board.hpp"
#include "stm32g0/clock.hpp"
#include "stm32g0/delay.hpp"
#include "stm32g0/exti.hpp"
#include "stm32g0/i2c.hpp"
#include "stm32g0/nvic.hpp"
#include "stm32g0/pin.hpp"
#include "stm32g0/platform.hpp"
#include "stm32g0/spi.hpp"
#include "stm32g0/ticker.hpp"
#include "stm32g0/usart.hpp"
#include "util/i2c_bus.hpp"
#include "util/print.hpp"
#include "util/spi_bus.hpp"
#include "util/test_wait.hpp"
#include "util/testbench.hpp"

namespace {

using namespace brio;

using SysClock = board::Clock;
constexpr SysClock clock{};

constexpr UartPins console_pins{.tx = board::console_tx, .rx = board::console_rx};
using Serial = Uart<board::console_usart, console_pins>;
constexpr Serial serial;

TestBench<Serial> bench;

struct Ruler {
    static uint32_t now() { return Ticker::cycles(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};
static_assert(CycleRuler<Ruler>);

void console_drain() { (void)brio::console_drain<Ruler, Serial>(); }

constexpr SpiPins spi_pins{.sck = {'B', 13, PinFunction::af0}, .miso = {'B', 14, PinFunction::af0},
                           .mosi = {'B', 15, PinFunction::af0}, .nss = {}};   // the select a GPIO
using Host = SpiHost<2, spi_pins>;
using CsPin = Pin<'B', 12>;
using SckPad = Pin<'B', 13>;
using MisoPad = Pin<'B', 14>;
using SelWatch = ExtInt<CsPin>;
using SckWatch = ExtInt<SckPad>;

constexpr I2cPins twi_pins{.scl = {'B', 10, PinFunction::af6}, .sda = {'B', 11, PinFunction::af6}};
using Wire = I2cHost<2, twi_pins>;
using SclPad = Pin<'B', 10>;
using SdaPad = Pin<'B', 11>;

volatile uint16_t sel_falls = 0;
volatile uint16_t sck_rises = 0;

void watch_pads(bool on) {
    if (on) {
        sel_falls = 0;
        sck_rises = 0;
        (void)SelWatch::select();
        (void)SelWatch::configure(ExtiSense::falling);
        (void)SckWatch::select();
        (void)SckWatch::configure(ExtiSense::rising);
        (void)SelWatch::clear();
        (void)SckWatch::clear();
        (void)SelWatch::arm(true);
        (void)SckWatch::arm(true);
        Nvic::enable(SelWatch::irq());
    } else {
        (void)SelWatch::arm(false);
        (void)SckWatch::arm(false);
        Nvic::disable(SelWatch::irq());
        (void)SelWatch::clear();
        (void)SckWatch::clear();
    }
}

// =============================================================================
// a - the select's setup refused with SysTick stopped
// =============================================================================
//
// SysTick's ENABLE cleared by hand - what a program that runs a request
// before its ticker starts has, the reachable case (st/spi_v3.hpp, "THE
// PER-REQUEST CHIP-SELECT DELAY") - then a polled request of one frame with
// a setup of 100 us: start() must end within the call with spi_rejected
// and move nothing - the select never falls (EXTI line 12 counts no fall,
// its output latch high), SCK never rises (line 13 counts none), the
// receive byte keeps its fill 0xEE. SysTick back, the same request must
// run: spi_ok, one fall, eight rises (a frame of eight bits in mode 0), the
// byte the pulled-up MISO's 0xFF. Every count is exact: nothing else drives
// these pads.
//
// THE SCK THE COUNT CAN FOLLOW, DERIVED. Each rise sets EXTI line 13's
// pending bit (RPR); a rise that lands before the handler's store clearing
// that bit merges with the one before and is never counted. So the period
// between two rises must exceed the longest span from a rise to that store.
// The release listing (EXTI4_15_IRQHandler and ExtInt<PB13>::clear()) runs,
// from the vector to the store: a literal load, the push, FPR's read
// for line 12, its shift and branch, the literal and RPR's read for
// line 13, the shift and branch, the bl, and clear()'s movs, ldr, lsls and
// str - 14 instructions. On the Cortex-M0+ none costs more than 3 cycles
// (a bl), and each fetch from flash adds at most the 2 wait states this
// rate runs with (64 MHz, RM0444 3.3.4): 5 cycles each, 70. The exception's
// entry is 15 cycles and its vector and stacking at most 10 more, 25; the
// edge's synchronisation into the EXTI, 3. A rise that finds the tick's
// handler running waits for it: 19 instructions at most (the listing's
// SysTick_Handler with the wrap), 95 cycles, and the tail-chain into
// EXTI4_15, 6. So: 25 + 95 + 6 + 70 + 3 = 199 cycles from a rise to its
// clear at worst, under the 256 of SCK at PCLK / 256 = 250 kHz; SCK at
// 2 MHz (32 cycles) would merge every second rise.

/// The ceiling that makes the request's /256 the clock: 64 MHz / 256 =
/// 250 kHz (derivation above).
constexpr uint32_t sck_ceiling_hz = 250'000u;

alignas(4) const uint8_t refuse_tx[1] = {0x5A};
alignas(4) uint8_t refuse_rx[1] = {0};

struct RefuseRun {
    bool ended = false;
    uint8_t status = 0;
    uint16_t falls = 0;
    uint16_t rises = 0;
    bool latch_high = false;
    uint8_t rx = 0;
};

RefuseRun refuse_once(bool tick_on) {
    RefuseRun run{};
    refuse_rx[0] = 0xEE;
    watch_pads(true);
    Host::Request r{};
    r.cs = CsPin::ref();
    r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(refuse_tx));
    r.rx = lend<Lease::reply>(refuse_rx);
    r.len = 1;
    r.clock = SpiClock::div256;   // 250 kHz: one SCK rise each 256 core cycles (letter a's bound)
    r.mode = SpiMode::mode0;
    r.engine = SpiEngine::polled;
    r.cs_setup_us = 100u;
    const uint32_t ctrl = SysTick->CTRL;
    if (!tick_on) {
        SysTick->CTRL = ctrl & ~SysTick_CTRL_ENABLE_Msk;
    }
    const SpiStart a = Host::start(r);
    SysTick->CTRL = ctrl;
    // Ten microseconds for the last edge's handler, SysTick running again.
    spin_us<Ruler>(10u);
    watch_pads(false);
    run.ended = a.ended;
    run.status = a.status;
    run.falls = sel_falls;
    run.rises = sck_rises;
    run.latch_high = CsPin::read_out();
    run.rx = refuse_rx[0];
    return run;
}

void ta_setup_refused() {
    console_drain();
    CsPin::output(true);
    const bool up = Host::init(clock, sck_ceiling_hz);
    MisoPad::pull(PinPull::up);
    const RefuseRun off = refuse_once(false);
    const RefuseRun on = refuse_once(true);
    Host::release();
    print(serial, "  SysTick stopped: ended ", off.ended ? 1u : 0u, ", status ", off.status, ", select falls ",
          off.falls, ", SCK rises ", off.rises, ", rx ", hex(off.rx), crlf);
    print(serial, "  SysTick running: ended ", on.ended ? 1u : 0u, ", status ", on.status, ", select falls ",
          on.falls, ", SCK rises ", on.rises, ", rx ", hex(on.rx), crlf);
    bench.verdict("the host up", up);
    bench.verdict("SysTick stopped: start() ends in the call with spi_rejected, the select never fell (no fall, "
                  "latch high), no SCK rise, the receive byte untouched",
                  off.ended && off.status == spi_rejected && off.falls == 0u && off.latch_high && off.rises == 0u &&
                      off.rx == 0xEEu);
    bench.verdict("SysTick running: the same request ends spi_ok, one select fall, eight SCK rises, 0xFF received",
                  on.ended && on.status == spi_ok && on.falls == 1u && on.latch_high && on.rises == 8u &&
                      on.rx == 0xFFu);
}

// =============================================================================
// b - unstick() refused with SysTick stopped
// =============================================================================
//
// The I2C host up on a healthy wire (both pads pulled up, nothing else on
// them), SysTick's ENABLE cleared by hand: unstick() must answer
// i2c_unstick_untimed and leave both pads with the peripheral (alternate
// mode, has_function()); SysTick back, it must answer 0 - SDA high, nothing
// stuck, nothing pulsed - with both pads handed back to the peripheral.

void tb_unstick_refused() {
    console_drain();
    const bool up = Wire::init(clock);
    SclPad::pull(PinPull::up);
    SdaPad::pull(PinPull::up);
    const uint32_t ctrl = SysTick->CTRL;
    SysTick->CTRL = ctrl & ~SysTick_CTRL_ENABLE_Msk;
    const uint8_t off = Wire::unstick();
    SysTick->CTRL = ctrl;
    const bool pads_off = SclPad::has_function() && SdaPad::has_function();
    const uint8_t on = Wire::unstick();
    const bool pads_on = SclPad::has_function() && SdaPad::has_function();
    Wire::release();
    print(serial, "  SysTick stopped: unstick() ", off, ", pads ", pads_off ? "the peripheral's" : "MOVED",
          "; SysTick running: ", on, ", pads ", pads_on ? "the peripheral's" : "MOVED", crlf);
    bench.verdict("the I2C host up", up);
    bench.verdict("SysTick stopped: unstick() answers i2c_unstick_untimed, both pads still the peripheral's",
                  off == i2c_unstick_untimed && pads_off);
    bench.verdict("SysTick running: unstick() answers 0 on the healthy wire, both pads the peripheral's",
                  on == 0u && pads_on);
}

void banner() {
    print(serial, crlf, "test_stm32_wait - the bus drivers' waits refused with SysTick stopped", crlf);
    bench.menu();
}

}   // namespace

/// The I2C host enables its instance's line at init().
extern "C" void BRIO_STM32G0_I2C2_HANDLER() { (void)Wire::isr(); }

extern "C" void BRIO_STM32G0_USART2_HANDLER() { (void)Serial::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }
/// The select's falls on PB12 and SCK's rises on PB13: one vector for both
/// lines (EXTI4_15).
extern "C" void EXTI4_15_IRQHandler() {
    if (SelWatch::falling_pending()) {
        (void)SelWatch::clear();
        sel_falls = static_cast<uint16_t>(sel_falls + 1u);
    }
    if (SckWatch::rising_pending()) {
        (void)SckWatch::clear();
        sck_rises = static_cast<uint16_t>(sck_rises + 1u);
    }
}

int main() {
    const bool clock_ok = SysClock::init();
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    brio::enable_interrupts();

    bench.letter('a', "the select's setup refused with SysTick stopped, served with it running", ta_setup_refused);
    bench.letter('b', "unstick() refused with SysTick stopped, served with it running", tb_unstick_refused);

    if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "64 MHz" : "FAILED", " tick=",
                    tick_ok ? "SysTick" : "FAILED", brio::crlf);
        banner();
        bench.prompt();
    }

    for (;;) {
        uint8_t c = 0;
        if (!Serial::read_byte(c)) {
            continue;
        }
        if (c == '\r' || c == '\n') {
            continue;
        }
        brio::print(serial, static_cast<char>(c), brio::crlf);
        if (c == '?') {
            banner();
        } else {
            bench.handle(static_cast<char>(c));
        }
        bench.prompt();
    }
}
