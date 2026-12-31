/*
 * desk.hpp (test/st)
 *
 * The program around a version's suite, on a board. A suite is a template
 * over a DESK (the head of each suite says what it asks), and most of a desk
 * is the same for every suite of a family: the clock, the console, a cycle
 * counter, the interrupt controller's pending bit, the loop that reads a key
 * and runs its letter. That part is StDesk, over the few lines a family
 * states (test/st/desk_stm32h5.hpp and its siblings). What a program adds is
 * the block's: its table, its instances, its pads, its vectors.
 *
 *     #include "../../../test/st/desk_stm32h5.hpp"
 *     #include "../../../test/st/crc_v3_suite.hpp"
 *
 *     struct Desk : brio::Stm32h5Desk {
 *         using Chip = brio::Stm32h5Crc;
 *     };
 *     using Suite = brio::CrcV3Suite<Desk>;
 *
 *     extern "C" void USART1_IRQHandler() { (void)Desk::Console::isr(); }
 *     extern "C" void SysTick_Handler() { brio::Ticker::tick(); }
 *
 *     int main() {
 *         Desk::begin("test_st_crc_v3 - ST's CRC, version 3, on an STM32H5");
 *         Suite::letters();
 *         Desk::serve();
 *     }
 *
 * The family's header comes first: it includes what this file names.
 */

#pragma once

#include <stdint.h>

#include "util/print.hpp"
#include "util/testbench.hpp"

namespace brio {

/// `F` states the family's part: `Clock`, `Console` (its Uart, not yet
/// initialized), `start_counter()`, whether the counter runs, and `cycles()`,
/// a 32-bit counter at Clock::hz which masked interrupts do not stop.
template <typename F>
struct StDesk {
    StDesk() = delete;

    using Clock = typename F::Clock;
    static constexpr Clock clock{};
    using Console = typename F::Console;
    /// Room for a suite with every letter of the alphabet, and a few digits.
    static inline TestBench<Console, 32> bench{};

    static uint32_t cycles() { return F::cycles(); }
    /// A board's wait needs nothing between two looks; the model's needs time
    /// to pass.
    static void idle() {}
    static bool pending(IRQn_Type line) { return Nvic::pending(line); }
    static void clear_pending(IRQn_Type line) { Nvic::clear_pending(line); }

    /// The chip brought up and its boot line said, before the suite registers
    /// its letters.
    static void begin(const char* title) {
        title_ = title;
        const bool clock_ok = Clock::init();
        const bool counter_ok = F::start_counter();
        const bool console_ok = Console::init(clock, 115200);
        const bool tick_ok = Ticker::init(clock);
        enable_interrupts();
        if (console_ok) {
            print(Console{}, crlf, "boot: clock ", clock_ok ? "ok" : "FAILED", ", counter ",
                  counter_ok ? "ok" : "FAILED", ", tick ", tick_ok ? "ok" : "FAILED", crlf);
        }
    }

    /// The console's loop: a key, its letter, the prompt.
    [[noreturn]] static void serve() {
        banner();
        bench.prompt();
        for (;;) {
            uint8_t c = 0;
            if (!Console::read_byte(c) || c == '\r' || c == '\n') {
                continue;
            }
            print(Console{}, static_cast<char>(c), crlf);
            if (c == '?') {
                banner();
            } else {
                bench.handle(static_cast<char>(c));
            }
            bench.prompt();
        }
    }

private:
    static void banner() {
        print(Console{}, crlf, title_, crlf);
        bench.menu();
    }

    static inline const char* title_ = "";
};

} // namespace brio
