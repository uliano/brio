// test_st_lptim_v1b (stm32g0) - the suite of ST's low-power timer, version
// 1b, on an STM32G0.
//
// The letters, what each judges and why no verdict depends on this chip are
// test/st/lptim_v1b_suite.hpp and test/st/lptim_suite_parts.hpp; the driver
// under test is brio/st/lptim_v1b.hpp through this family's table
// (brio/stm32g0/lptim.hpp). This file states the pads and the vectors, and
// adds letter t, two connections the table names around the block; the clock,
// the counter and the console are the family's desk
// (test/st/desk_stm32g0.hpp).
//
// NO WIRE. Every pad is walked by its own pull or read back on itself, so
// nothing else may drive it:
//
//   PB5 LPTIM1_IN1   PB7 LPTIM1_IN2   PB6 LPTIM1_ETR   PB0 LPTIM1_OUT, AF5
//   PA1 COMP1's plus input (letter t)
//
// Of the board's table (test/st/nets_stm32g0.hpp) PB0 is bare; each of the
// others is bare too, or on a net of its own whose other pads are released.
// The 32.768 kHz crystal must be fitted. The console is
// USART2 on PA2 (TX) and PA3 (RX), 115200 baud.
//
// build: boards = g0b1cb,g0b1re,g071rb
// build: monitor_speed = 115200

#include <stdint.h>

#include <utility>

#include "../../../test/st/desk_stm32g0.hpp"
#include "../../../test/st/lptim_v1b_suite.hpp"
#include "../../../test/st/nets_stm32g0.hpp"
#include "stm32g0/comp.hpp"
#include "stm32g0/dma.hpp"
#include "stm32g0/lptim.hpp"
#include "stm32g0/rtc.hpp"

namespace {

using namespace brio;

struct Desk : Stm32g0Desk {
    using Chip = Stm32g0Lptim;

    static constexpr uint8_t timer = 1;
    static constexpr uint8_t other = 2;
    using Instances = std::integer_sequence<uint8_t, 1, 2>;

    static constexpr PinSel in1 = Nets::near(Net::mosi, PinFunction::af5);
    static constexpr PinSel in2 = Nets::alone('B', 7, PinFunction::af5);
    static constexpr PinSel etr = Nets::alone('B', 6, PinFunction::af5);
    static constexpr PinSel out = Nets::bare('B', 0, PinFunction::af5);
    static constexpr bool has_etr = true;
    static constexpr uint8_t etr_timer = 1;
    static constexpr PinPull pull_up = PinPull::up;
    static constexpr PinPull pull_down = PinPull::down;

    static constexpr LptimTrigger alarm = LptimTrigger::rtc_alarm_a;
    static constexpr LptimTrigger not_on_other = LptimTrigger::comp3_out;
    static constexpr LptimInput1 inner1 = LptimInput1::comp1_out;
    static constexpr LptimInput2 inner2 = LptimInput2::comp2_out;
    static constexpr uint32_t inner_word = 0x11;   // IN1SEL 1, IN2SEL 1 (RM0444 26.7.9)
    /// Table 142 has no third comparator, and COMP1 and COMP2 are both there:
    /// a code the register does not name.
    static constexpr LptimInput1 inner_not_on_other = static_cast<LptimInput1>(4);

    static bool until(bool (*ready)(), uint32_t ms) {
        const uint32_t t0 = cycles();
        while (!ready()) {
            if (cycles() - t0 > ms * (Clock::hz / 1000u)) {
                return ready();
            }
        }
        return true;
    }
    /// The crystal takes some two seconds to start (DS13560, tSU(LSE)).
    static bool lse_up() {
        RtcDomain::pwr_bus_clock(true);
        RtcDomain::unlock(true);
        RtcDomain::lse_enable(true);
        return until([] { return RtcDomain::lse_ready(); }, 4000);
    }
    static bool lsi_up() {
        Rcc::lsi_enable(true);
        return until([] { return Rcc::lsi_ready(); }, 2);
    }
    /// The board's clock runs from it.
    static bool hsi16_up() { return Rcc::hsi_ready(); }
};

using Suite = LptimV1bSuite<Desk>;

/// The channel letter t programs by hand: its tag owns it.
struct Hand {};
static_assert(dma_claim<DmaSlotId<1, 1>, Hand>);

uint32_t dma_from = 0;
uint32_t dma_to = 0;

/// The rising edges of instance n's output in some 100 ms, counted by a DMA
/// channel through the DMAMUX's request generator: half the crystal's rate.
template <uint8_t n>
void output_to_the_dma() {
    using L = Lptim<n>;
    using Channel = DmaChannel<1, 1>;
    using Generator = DmaMuxGenerator<0>;
    auto& bench = Desk::bench;
    Dma<1>::bus_clock(true);
    Dma<1>::reset();
    L::init();
    L::kernel_clock(LptimClock::lse);
    bool ok = lptim_v1b_bring_up<L>({}, 1, 0) && L::start_continuous();
    ok = Generator::configure(L::dmamux_generator_input, DmaMuxEdge::rising, 1) &&
         Channel::prepare({.peripheral = &dma_from,
                           .memory = &dma_to,
                           .count = 20'000,
                           .config = {.direction = DmaDirection::peripheral_to_memory,
                                      .peripheral_increment = false,
                                      .memory_increment = false,
                                      .peripheral_width = DmaWidth::word,
                                      .memory_width = DmaWidth::word}}) &&
         ok;
    DmaMux::request(Channel::mux_channel, Generator::request_id);
    ok = Channel::enable(true) && ok;
    Generator::enable(true);
    const uint32_t t0 = Desk::cycles();
    const uint16_t first = Channel::count();
    while (Desk::cycles() - t0 < Desk::Clock::hz / 10u) {
    }
    const uint16_t last = Channel::count();
    Generator::enable(false);
    Channel::stop();
    Generator::release();
    Dma<1>::reset();
    Dma<1>::bus_clock(false);
    L::release();
    // 1638 edges; two per cent for the HSI16 behind the core's clock (1.9 %
    // over its range), and an edge at each end.
    bench.within(n == 1u ? "LPTIM1's output as a DMA request, edges in 100 ms"
                         : "LPTIM2's output as a DMA request, edges in 100 ms",
                 ok ? static_cast<uint32_t>(first - last) : 0u, 1604u, 1673u);
}

/// COMP1's plus input charged to a rail through its own pad, then left to the
/// comparator, whose minus input is half the reference.
using Plus = Nets::PinOf<Nets::third(Net::nss)>;   // PA1
void comparator(bool high) {
    Plus::output(high);
    (void)delay_us(Desk::clock, 300);
    Plus::analog();
    (void)delay_us(Desk::clock, 300);
}

void table() {
    auto& bench = Desk::bench;
    if (!Desk::lse_up()) {
        bench.verdict("the 32.768 kHz crystal runs", false);
        return;
    }
    output_to_the_dma<1>();
    output_to_the_dma<2>();

    using C1 = Comp<1>;
    constexpr CompConfig config{.positive = CompPositive::input2, .negative = CompNegative::vrefint_half};
    C1::init();
    const bool up = C1::claim_inputs(config) && C1::configure(config) && C1::enable(true);
    comparator(false);
    using L1 = Lptim<1>;
    L1::init();
    L1::kernel_clock(LptimClock::pclk);
    bool ok = LptimPulseCounter<L1>::setup_sampled(LptimClockPolarity::rising, LptimInput1::comp1_out);
    for (uint8_t i = 0; i < 5u; ++i) {
        comparator(true);
        comparator(false);
    }
    bench.equals("COMP1 as Input1: edges counted", up && ok ? L1::count_raw() : 0u, 5u);
    L1::init();
    ok = lptim_v1b_bring_up<L1>({.prescaler = LptimPrescaler::div128,
                                 .trigger = LptimTrigger::comp1_out,
                                 .trigger_edge = LptimTriggerEdge::rising},
                                0xFFFF) &&
         L1::start_continuous();
    comparator(false);
    const bool waits = L1::count_raw() == 0u;
    comparator(true);
    bench.verdict("COMP1 as the trigger: it starts the counter",
                  up && ok && waits && L1::count_raw() != 0u && (L1::status() & LptimFlag::exttrig) != 0u);
    L1::release();
    (void)C1::release();
    Plus::analog();
}

} // namespace

extern "C" void BRIO_STM32G0_LPTIM1_HANDLER() { Suite::timer_isr(); }
extern "C" void BRIO_STM32G0_USART2_HANDLER() { (void)Desk::Console::isr(); }
extern "C" void SysTick_Handler() { brio::Ticker::tick(); }

int main() {
    Desk::begin("test_st_lptim_v1b - ST's low-power timer, version 1b, on an STM32G0");
    Nets::rest();
    Suite::letters();
    Desk::bench.letter('t', "the chip's connections: the output to the DMA, a comparator in", &table);
    Desk::serve();
}
