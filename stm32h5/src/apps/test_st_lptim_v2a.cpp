// test_st_lptim_v2a (stm32h5) - the suite of ST's low-power timer, version
// 2a, on an STM32H5.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/lptim_v2a_suite.hpp and test/st/lptim_suite_parts.hpp; the driver
// under test is brio/st/lptim_v2a.hpp through this family's table
// (brio/stm32h5/lptim.hpp). This file states the pads and the vectors, and
// adds letter t, what the table itself does around the block; the clock, the
// counter and the console are the family's desk (test/st/desk_stm32h5.hpp).
//
// NO WIRE. Every pad is walked by its own pull or read back on itself, so
// nothing else may drive it:
//
//   PA1 LPTIM1_IN1 (AF5)   PA2 LPTIM1_IN2 (AF5)   PB4 LPTIM1_CH2 (AF4)
//   PC4 LPTIM2_ETR (AF3), on the packages of 64 pins and more
//
// Of the board's table (test/st/nets_stm32h5.hpp) PC4 is bare; the others are
// each on a net of its own where the board has it, `cts_rts`, `tx_rx` and
// `miso`, whose other pad is released. The 32.768 kHz crystal must be fitted. The
// console is USART1 on PA9 (TX) and PA10 (RX), 115200 baud.
//
// build: boards = h562rg,h562vg,h523ce
// build: monitor_speed = 115200

#include <stdint.h>

#include <utility>

#include "../../../test/st/desk_stm32h5.hpp"
#include "../../../test/st/lptim_v2a_suite.hpp"
#include "../../../test/st/nets_stm32h5.hpp"
#include "stm32h5/exti.hpp"
#include "stm32h5/lptim.hpp"
#include "stm32h5/tim.hpp"

namespace {

using namespace brio;

struct Desk : Stm32h5Desk {
    using Chip = Stm32h5Lptim;

    static constexpr uint8_t timer = 1;
    static constexpr uint8_t other = 2;
    /// LPTIM4 has one compare value and one output (RM0481 table 527).
    static constexpr uint8_t plain = lptim_present(4) ? 4 : 0;
    using Instances = std::conditional_t<lptim_present(6), std::integer_sequence<uint8_t, 1, 2, 3, 4, 5, 6>,
                                         std::integer_sequence<uint8_t, 1, 2>>;

    static constexpr PinSel in1 = Nets::alone('A', 1, PinFunction::af5);
    static constexpr PinSel in2 = Nets::alone('A', 2, PinFunction::af5);
    static constexpr uint8_t out_channel = 1;
    static constexpr PinSel out = Nets::near(Net::miso, PinFunction::af4);
    static constexpr uint8_t etr_timer = 2;
    static constexpr PinSel etr = Nets::bare_or_none('C', 4, PinFunction::af3);
    static constexpr bool has_etr = etr.valid();
    static constexpr PinPull pull_up = PinPull::up;
    static constexpr PinPull pull_down = PinPull::down;

    static constexpr LptimTrigger alarm = LptimTrigger::rtc_alarm_a;
    static constexpr LptimTrigger not_on_other = LptimTrigger::tamp_trg2;
    static constexpr LptimCapture2Source capture_lse = LptimCapture2Source::lptim1_lse;
    static constexpr LptimCapture2Source capture_lsi = LptimCapture2Source::lptim1_lsi;

    static bool until(bool (*ready)(), uint32_t ms) {
        const uint32_t t0 = cycles();
        while (!ready()) {
            if (cycles() - t0 > ms * (Clock::hz / 1000u)) {
                return ready();
            }
        }
        return true;
    }
    /// The crystal takes some two seconds to start (DS14258, tSU(LSE)).
    static bool lse_up() {
        return Rcc::lse_enable(LseDrive::medium_high) && until([] { return Rcc::lse_ready(); }, 4000);
    }
    static bool lsi_up() {
        Rcc::lsi_enable(true);
        return until([] { return Rcc::lsi_ready(); }, 2);
    }
};

using Suite = LptimV2aSuite<Desk>;

/// What the STM32H5's table does beside the block.
void table() {
    auto& bench = Desk::bench;
    using L2 = Lptim<2>;

    // ES0565 2.2.32, ES0621 2.2.17: LPTIM2's channel 1 as an output masks EXTI
    // line 49, and nothing else does.
    const bool was = Exti::interrupt(49);
    (void)Exti::interrupt(49, true);
    L2::init();
    const bool second = L2::channel(1, {}) && Exti::interrupt(49);
    const bool first = L2::channel(0, {}) && !Exti::interrupt(49);
    (void)Exti::interrupt(49, was);
    L2::release();
    bench.verdict("EXTI line 49 masked by LPTIM2's channel 1 as an output, and not by channel 2", second && first);

    // LPTIM2's capture of the HSI over 1024, whose clock TIMICSEL opens: one
    // capture in eight edges, thirty-three of them.
    using Capture = LptimCapture<L2, 1>;
    tim_internal_capture_clocks(true);
    L2::init();
    L2::kernel_clock(LptimClock::pclk);
    bool ok = Capture::setup(LptimPrescaler::div16, LptimCapture2Source::lptim2_hsi_div1024, 3);
    uint32_t counts = 0;
    for (uint8_t got = 0; ok && got < 33u; ++got) {
        ok = Desk::until([] { return (L2::status() & Capture::flag) != 0u; }, 10);
        counts += Capture::interval().value_or(0);
    }
    L2::release();
    tim_internal_capture_clocks(false);
    // 256 periods of HSI / 1024 in counts of the bus clock over 16; 1.6 % for
    // the HSI (DS14258 table 45: 0.47 % at 30 degrees, 1 % of drift, 0.12 % over
    // the supply), and a count at each end.
    const uint32_t want =
        static_cast<uint32_t>(uint64_t{256} * 1024u * (Desk::Clock::hz / 16u) / Rcc::hsi_hz());
    const uint32_t room = want / 1000u * 16u + 2u;
    bench.within("256 periods of the HSI over 1024, captured by LPTIM2", ok ? counts : 0u, want - room, want + room,
                 "counts");
}

} // namespace

extern "C" void LPTIM1_IRQHandler() { Suite::timer_isr(); }
extern "C" void USART1_IRQHandler() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_lptim_v2a - ST's low-power timer, version 2a, on an STM32H5");
    Nets::rest();
    Suite::letters();
    Desk::bench.letter('t', "the chip's table: EXTI line 49, the HSI captured", &table);
    Desk::serve();
}
