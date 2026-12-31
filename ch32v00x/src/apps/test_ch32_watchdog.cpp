// test_ch32_watchdog - a dead crystal waited for under each running watchdog,
// on a CH32V006 whose board fits no crystal: what ch32v00x/watchdog_wait.hpp
// does inside Clock::init()'s bounded wait. The two watchdogs themselves are
// ST's blocks and are judged by the suites of their versions
// (test_st_iwdg_v1, test_st_wwdg_v1).
//
// A test_<target>_<subject> suite is a menu of single-letter tests over
// the console, judged by brio's "ALL: N pass, M fail" grammar
// (util/testbench.hpp). It is a REFERENCE test.
//
// NOTHING TO WIRE. NO SOFTWARE STOPS THE INDEPENDENT WATCHDOG once started:
// letter k leaves it running and the console loop feeds it from then on.
//
//   k  A DEAD HSE WAITED FOR UNDER EACH WATCHDOG, on a board with no
//      crystal: Clock::init()'s wait for HSERDY under the independent
//      watchdog at a period shorter than the wait (served: the wait
//      returns false and nothing bites), then under a window watchdog
//      with a window (cut: the wait ends at half the counter's way to
//      0x40 and the program serves its window after it)
//
// build: boards = v006k8,v006f8
// build: monitor_speed = 115200

#include <stdint.h>

#include "ch32v00x/clock.hpp"
#include "ch32v00x/pfic.hpp"
#include "ch32v00x/pin.hpp"
#include "ch32v00x/platform.hpp"
#include "ch32v00x/reset.hpp"
#include "ch32v00x/ticker.hpp"
#include "ch32v00x/usart.hpp"
#include "util/print.hpp"
#include "util/testbench.hpp"
#include "util/test_wait.hpp"

#include "board.hpp"

using P = brio::Ch32v00xPlatform<>;
using SysClock = brio::Clock<brio::ClockSource::pll, 48'000'000>;
constexpr SysClock clock;

namespace {

using namespace brio;

using Serial = Uart<1, P>;
constexpr Serial serial;

TestBench<Serial> bench;

uint32_t boot_flags = 0;
bool iwdg_running = false;   ///< letter k leaves it running: the loop feeds it

/// The suite's ruler (util/test_wait.hpp): the kernel ticker's own
/// cycles(), the tick count and the counter's position composed right
/// across the reload (util/cycle_count.hpp); it wraps at 2^32, so only
/// differences are used.
struct Ruler {
    static uint32_t now() { return Ticker::cycles(); }
    static constexpr uint32_t hz() { return SysClock::hz; }
};

/// The slowest LSI of the CH32V006 (data sheet V2.0 table 3-12).
constexpr uint32_t lsi_min_hz = 90'000u;

// ===========================================================================
// k - a dead HSE waited for under each watchdog
// ===========================================================================
//
// THE STAGE: Clock::init() with the HSE as the PLL's source on a board
// that fits no crystal (board::has_crystal false: PA1 and PA2 go to the
// header alone), so HSERDY never rises and the wait runs its whole bound,
// clock_timeout_turns (100 000) polls. The clock type names the rate in
// force (48 MHz, HPRE 1), so the flash latency and the divider init()
// writes before the HSE are the ones the program already runs on, and the
// PLL it never reaches is left as it is; the HSE is turned off and PA1/PA2
// handed back after. A poll is seven instructions in the release listing
// with no window watchdog running (HSERDY's load, shift and branch, the
// refresh store, the window watchdog's test, the count and its branch),
// at least a cycle each on the QingKe V2: the wait lasts at least
// 700 000 cycles, 14.6 ms at 48 MHz.
//   Leg 1: the independent watchdog at /4, reload 63 - 256 LSI periods,
//   2.84 ms at the datasheet's slowest 90 kHz (1.49 ms at its fastest 172
//   kHz) - under the wait's shortest. Without ch32v00x/watchdog_wait.hpp
//   it bites inside the wait, every run, and the letter never reports.
//   With it the wait is served, returns false, and lasts longer than the
//   dog's longest period.
//   Leg 2: the window watchdog at /1 (a step 4096 HCLK cycles, 85.3 us),
//   W = 0x50, started at 0x7F: 64 steps, 5.46 ms, to the reset - again
//   under the wait's shortest. With the header the wait refreshes nothing
//   and ends once the counter has fallen half the way to 0x40 (0x5F from
//   0x7F, 2.73 ms), and the program then refreshes inside its window.

using DeadHse = Clock<ClockSource::pll, 48'000'000, 24'000'000>;
static_assert(DeadHse::uses_hse && DeadHse::hz == SysClock::hz && DeadHse::hpre_code == SysClock::hpre_code,
              "letter k: the dead HSE's clock names the rate in force, so its init() moves nothing the program runs on");

/// The independent watchdog's period at /4, reload 63, at the datasheet's
/// slowest LSI: (63 + 1) x 4 / 90 kHz = 2844 us.
constexpr uint32_t k_iwdg_longest_us = 64u * 4u * 1'000'000u / lsi_min_hz;
static_assert(k_iwdg_longest_us == 2844u);

/// Clock::init() over the dead HSE, the HSE turned off and PA1/PA2 handed
/// back after: its answer, and its span in cycles of the ruler.
struct DeadWait {
    bool ready;
    uint32_t cycles;
};
DeadWait dead_hse_wait() {
    const bool gpio = Afio::pa1_pa2_are_gpio();
    const uint32_t t0 = Ruler::now();
    const bool ready = DeadHse::init();
    const uint32_t span = Ruler::now() - t0;
    Rcc::hse(false);
    Rcc::hse_bypass(false);
    Afio::pa1_pa2_gpio(gpio);
    return {ready, span};
}

void tk_dead_hse() {
    if constexpr (board::has_crystal) {
        bench.skip("this board fits a crystal: an HSE that never starts cannot be staged");
        return;
    }
    // Leg 1: the independent watchdog, shorter than the wait.
    const bool short_dog = Iwdg::arm({.prescaler = IwdgPrescaler::div4, .reload = 63});
    const DeadWait served = dead_hse_wait();
    Iwdg::refresh();
    const bool long_dog = Iwdg::arm({.prescaler = IwdgPrescaler::div32, .reload = 999});
    iwdg_running = true;   // it cannot be stopped: the loop feeds it from here
    const uint32_t served_us = served.cycles / (SysClock::hz / 1'000'000u);
    print(serial, "  leg 1: the wait under the independent watchdog at /4, reload 63 (at most ", k_iwdg_longest_us,
          " us): returned after ", served_us, " us, answering ", served.ready ? "READY" : "not ready", crlf);
    bench.verdict("the stage: the independent watchdog set to /4, reload 63, and back to /32, reload 999",
                  short_dog && long_dog);
    bench.verdict("THE HSE'S WAIT RETURNED UNDER A RUNNING INDEPENDENT WATCHDOG: served through a wait longer "
                  "than its longest period, answering not ready, nothing bit",
                  !served.ready && served_us > k_iwdg_longest_us);

    // Leg 2: the window watchdog with a window, shorter than the wait.
    Wwdg::bus_clock(true);
    Wwdg::reset_block();
    const bool configured = Wwdg::configure({.prescaler = WwdgPrescaler::div1, .window = 0x50});
    Wwdg::start(0x7F);
    const uint8_t t0 = Wwdg::counter();
    const DeadWait cut = dead_hse_wait();
    const uint8_t t_after = Wwdg::counter();
    // The program's own refresh, inside its window: the counter at or below
    // 0x50 - 15 steps after the mark at most, 1.3 ms; bounded at 5 ms.
    const bool in_window = brio::wait_until<Ruler>([] { return Wwdg::counter() <= 0x50u; }, 5'000);
    if (in_window) {
        Wwdg::refresh(0x7F);
    }
    const bool refreshed = in_window && Wwdg::counter() > 0x70u;
    Wwdg::reset_block();
    // The mark the wait ends at is computed from the counter it read on
    // entry - t0 or the step after it (a step is 4096 cycles, the two reads
    // tens of cycles apart) - and the return is seen at the mark or one step
    // under it (a poll is a few cycles, the read after it fewer).
    const auto mark_of = [](uint8_t t) { return static_cast<uint8_t>(0x40u + (t - 0x40u) / 2u); };
    const uint8_t hi = mark_of(t0);
    const uint8_t lo = static_cast<uint8_t>(mark_of(static_cast<uint8_t>(t0 - 1u)) - 1u);
    print(serial, "  leg 2: the wait under the window watchdog at /1, W = 0x50: returned at T = ", hex(t_after),
          " (entered at ", hex(t0), ", the mark ", hex(hi), "), answering ", cut.ready ? "READY" : "not ready",
          ", the program's refresh ", refreshed ? "made" : "NOT made", crlf);
    bench.verdict("THE HSE'S WAIT RETURNED UNDER A WINDOWED WINDOW WATCHDOG, refreshing nothing: it ended at "
                  "half the counter's way to 0x40, answering not ready",
                  configured && !cut.ready && t_after <= hi && t_after >= lo);
    bench.verdict("and the program served its own window after it; the block's reset line put it back",
                  refreshed && !Wwdg::enabled());
}

void banner() {
    print(serial, crlf, "test_ch32_watchdog - ", device::part_name, ", a dead crystal under each watchdog", crlf);
    print(serial, "  boot flags ", hex(boot_flags), "; the IWDG is ", iwdg_running ? "RUNNING (fed by the loop)"
                                                                                 : "off", crlf);
    bench.menu();
}

} // namespace

BRIO_CH32_VECTOR(systick_handler) { brio::Ticker::tick(); }
BRIO_CH32_VECTOR(usart1_handler) { (void)Serial::isr(); }

int main() {
    boot_flags = brio::Reset::take_flags();
    const bool clock_ok = SysClock::init();
    const bool serial_ok = Serial::init(clock, 115200);
    const bool tick_ok = brio::Ticker::init(clock);
    brio::enable_interrupts();

    bench.letter('k', "A DEAD HSE WAITED FOR UNDER EACH WATCHDOG (leaves the IWDG running)", tk_dead_hse, false);

    if (serial_ok) {
        brio::print(serial, brio::crlf, "boot: clk=", clock_ok ? "PLL48" : "FAILED",
                    " tick=", tick_ok ? "STK" : "FAILED", " flags=", brio::hex(boot_flags), brio::crlf);
        banner();
        bench.prompt();
    }

    for (;;) {
        if (iwdg_running) {
            brio::Iwdg::refresh();
        }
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
            bench.handle(static_cast<char>(c));   // a key it does not hold answered by the bench
        }
        brio::print(serial, "  stack: ", brio::stack_untouched(), " B never touched", brio::crlf);
        bench.prompt();
    }
}
