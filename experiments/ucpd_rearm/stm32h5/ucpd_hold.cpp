// ucpd_hold - the STM32H523CE half of experiments/ucpd_rearm: it holds the
// STM32G0B1CB's two dead-battery arming pads at a level of its choosing,
// through the G0's resets. The pair's serial wires join this board's PA3 to
// the G0's PA9 (UCPD1_DBCC1) and this board's PA2 to the G0's PA10
// (UCPD1_DBCC2); the G0 half never drives either.
//
// Commands at 115200 on this board's console (USART1, PA9/PA10): h drive
// PA2 and PA3 high, l drive them low, z give them back (analog), ? the
// menu. Boot state: analog, the reset state.
//
// build: boards = h523ce
// build: monitor_speed = 115200

#include <stdint.h>

#include "board.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/pin.hpp"
#include "stm32h5/platform.hpp"
#include "stm32h5/usart.hpp"
#include "util/print.hpp"

using SysClock = board::Clock;
constexpr SysClock clock;

namespace {

using namespace brio;

constexpr UartPins console_pins{.tx = board::console_tx, .rx = board::console_rx};
using Serial = Uart<board::console_usart, console_pins>;
constexpr Serial serial;

using ToG0Pa9 = Pin<'A', 3>;
using ToG0Pa10 = Pin<'A', 2>;

void menu() { print(serial, "ucpd_hold: h high, l low, z analog", crlf, "> "); }

} // namespace

extern "C" void USART1_IRQHandler() { (void)Serial::isr(); }

int main() {
    (void)SysClock::init();
    const bool serial_ok = Serial::init(clock, 115200);
    enable_interrupts();
    if (!serial_ok) {
        for (;;) {
        }
    }
    print(serial, crlf, "HOLD analog", crlf);
    menu();
    for (;;) {
        uint8_t c = 0;
        if (!Serial::read_byte(c) || c == '\r' || c == '\n') {
            continue;
        }
        print(serial, static_cast<char>(c), crlf);
        if (c == 'h') {
            ToG0Pa9::output(true);
            ToG0Pa10::output(true);
            print(serial, "HOLD high", crlf);
        } else if (c == 'l') {
            ToG0Pa9::output(false);
            ToG0Pa10::output(false);
            print(serial, "HOLD low", crlf);
        } else if (c == 'z') {
            ToG0Pa9::analog();
            ToG0Pa10::analog();
            print(serial, "HOLD analog", crlf);
        }
        menu();
    }
}
