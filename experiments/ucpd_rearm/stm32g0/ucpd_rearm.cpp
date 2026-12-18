// ucpd_rearm - the STM32G0 half of the experiment that asks what connects
// UCPD1's dead-battery pull-down again once SYSCFG_CFGR1.UCPD1_STROBE has
// released it: a power-on only, or any system reset while the arming pad
// is high (experiments/ucpd_rearm/README.md).
//
// THE APPARATUS WRITES THE REGISTERS ITSELF. brio's pin verbs release the
// pull-down of every pad they configure (stm32g0/pin.hpp, fact 4), so no
// verb can put a pull on PA8 or PB15 without spending the strobe. The
// reading below is raw: the port's clock gate, PUPDR = pull-up, MODER =
// input, 200 us, IDR, then MODER back to analog and PUPDR to none. It is
// made at boot, after the clock and the console (PA2/PA3) and before
// anything else, and again on request.
//
// The arming pads, PA9 (for PA8) and PA10 (for PB15), are the pair's
// serial wires to the STM32H523CE's PA3 and PA2: the H523 half
// (ucpd_hold) drives them high, low or not at all, through this board's
// resets. This half never configures PA9 or PA10; it reads them raw,
// input with no pull.
//
// Commands at 115200: b the boot record again, m measure now, s spend the
// strobe (brio's explicit verb) and measure, r a system reset
// (SYSRESETREQ), ? the menu.
//
// build: boards = g0b1cb
// build: monitor_speed = 115200

#include <stdint.h>

#include "stm32g0/clock.hpp"
#include "stm32g0/delay.hpp"
#include "stm32g0/pin.hpp"
#include "stm32g0/platform.hpp"
#include "stm32g0/reset.hpp"
#include "stm32g0/ticker.hpp"
#include "stm32g0/usart.hpp"
#include "util/print.hpp"

using SysClock = brio::Clock<brio::ClockSource::pll, 64'000'000>;
constexpr SysClock clock;

namespace {

using namespace brio;

constexpr UartPins console_pins{.tx = {'A', 2, PinFunction::af1}, .rx = {'A', 3, PinFunction::af1}};
using Serial = Uart<2, console_pins>;
constexpr Serial serial;

struct Reading {
    bool syscfg_open = false;   ///< SYSCFG's clock gate: a strobe spent since the reset
    bool pa9 = false;           ///< the arming pad of PA8, no pull
    bool pa10 = false;          ///< the arming pad of PB15, no pull
    bool pa8 = false;           ///< PA8 (UCPD1_CC1) under its own pull-up
    bool pb15 = false;          ///< PB15 (UCPD1_CC2) under its own pull-up
};

/// One pad read raw: input with `pull` (0 none, 1 up), 200 us, IDR, then
/// analog and no pull again - the reset state. 200 us is two hundred
/// time constants of the pull-up (55 kOhm at most, DS13560 table 55)
/// against the pad and the wire (under 20 pF).
bool settle_refused = false;

bool raw_read(GPIO_TypeDef& g, uint32_t ioen, uint8_t n, uint32_t pull) {
    RCC->IOPENR = RCC->IOPENR | ioen;
    (void)RCC->IOPENR;
    const uint32_t shift = 2u * n;
    g.PUPDR = (g.PUPDR & ~(0x3UL << shift)) | (pull << shift);
    g.MODER = g.MODER & ~(0x3UL << shift);
    settle_refused = settle_refused || !delay_us(clock, 200);   // SysTick must run (stm32g0/delay.hpp)
    const bool level = (g.IDR & (1UL << n)) != 0u;
    g.MODER = g.MODER | (0x3UL << shift);
    g.PUPDR = g.PUPDR & ~(0x3UL << shift);
    return level;
}

Reading measure() {
    Reading r{};
    r.syscfg_open = (RCC->APBENR2 & RCC_APBENR2_SYSCFGEN) != 0u;
    r.pa9 = raw_read(*GPIOA, RCC_IOPENR_GPIOAEN, 9, 0u);
    r.pa10 = raw_read(*GPIOA, RCC_IOPENR_GPIOAEN, 10, 0u);
    r.pa8 = raw_read(*GPIOA, RCC_IOPENR_GPIOAEN, 8, 1u);
    r.pb15 = raw_read(*GPIOB, RCC_IOPENR_GPIOBEN, 15, 1u);
    return r;
}

void show(const char* what, const Reading& r) {
    print(serial, what, ": SYSCFG ", r.syscfg_open ? "open" : "shut", " PA9 ", r.pa9 ? 1 : 0, " PA10 ",
          r.pa10 ? 1 : 0, " | PA8 ", r.pa8 ? 1 : 0, " PB15 ", r.pb15 ? 1 : 0,
          settle_refused ? " SETTLE REFUSED" : "", crlf);
}

uint32_t boot_flags = 0;
Reading boot{};

void boot_record() {
    print(serial, "RESET", (boot_flags & ResetFlag::power) != 0u ? " power" : "",
          (boot_flags & ResetFlag::software) != 0u ? " software" : "",
          (boot_flags & ResetFlag::pin) != 0u ? " pin" : "", " (RCC_CSR ", hex(boot_flags), ")", crlf);
    show("BOOT", boot);
}

void menu() { print(serial, "ucpd_rearm: b boot record, m measure, s strobe, r system reset", crlf, "> "); }

} // namespace

extern "C" void BRIO_STM32G0_USART2_HANDLER() { (void)Serial::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    boot_flags = Reset::take_flags();
    (void)SysClock::init();
    const bool serial_ok = Serial::init(clock, 115200);
    (void)Ticker::init(clock);
    enable_interrupts();
    boot = measure();
    if (!serial_ok) {
        for (;;) {
        }
    }
    print(serial, crlf);
    boot_record();
    menu();
    for (;;) {
        uint8_t c = 0;
        if (!Serial::read_byte(c) || c == '\r' || c == '\n') {
            continue;
        }
        print(serial, static_cast<char>(c), crlf);
        if (c == 'b') {
            boot_record();
        } else if (c == 'm') {
            show("NOW", measure());
        } else if (c == 's') {
            const bool spent = ucpd_dead_battery(1, false);
            print(serial, "STROBE ", spent ? "spent" : "REFUSED", crlf);
            show("NOW", measure());
        } else if (c == 'r') {
            print(serial, "RESETTING", crlf);
            (void)delay_us(clock, 5'000);   // 5 ms: the line above leaves the wire (60 bytes at 115200)
            Reset::software();
        }
        menu();
    }
}
