// USART family smoke TU: the Usart<n> resource, the Uart task above it,
// the LPUART and the personalities, over the STM32H5's tables - on
// USART1, USART2 and LPUART1, which every H5 has; the higher instances
// are checked where the header declares them, and refused where it does
// not by the negatives. The pads are PA9/PA10 (USART1, AF7) and PA2/PA3
// (USART2, AF7), DS14258 table 15 - bonded in every package.
#include "stm32h5/clock.hpp"
#include "stm32h5/usart.hpp"

using namespace brio;

using SysClock = Clock<ClockSource::hsi, 32'000'000>;   // the reset state: every header has it

static_assert(UsartV4Chip<Stm32h5Usart> && UsartV4Chip<Stm32h5Lpuart>);
static_assert(usart_present(1) && usart_present(2) && usart_present(3) && lpuart_present(1));
static_assert(!usart_present(0) && !usart_present(13) && !lpuart_present(2));
static_assert(usart_bus_clock(1).bus == UsartBus::apb2 && usart_bus_clock(1).mask == RCC_APB2ENR_USART1EN);
static_assert(usart_bus_clock(2).bus == UsartBus::apb1l && usart_bus_clock(2).mask == RCC_APB1LENR_USART2EN);
static_assert(lpuart_bus_clock(1).bus == UsartBus::apb3);
static_assert(usart_clock_select(1).reg == 1 && usart_clock_select(1).pos == 0);
static_assert(lpuart_clock_select(1).reg == 3 && lpuart_clock_select(1).pos == 24);
static_assert(usart_irq(1) == USART1_IRQn && lpuart_irq(1) == LPUART1_IRQn);
static_assert(usart_is_full(1) && usart_is_full(6) && !usart_is_full(4) && !usart_is_full(12));
#if defined(UART12_BASE)
static_assert(usart_present(12) && usart_bus_clock(12).bus == UsartBus::apb1h);
static_assert(usart_clock_select(11).reg == 2 && usart_clock_select(12).reg == 2);
#endif
#if defined(UART4_BASE)
// Table 625: a basic UART of this family has every row but the
// synchronous and smartcard modes.
static_assert(Usart<4>::has_fifo_mode && Usart<4>::has_lin_mode && Usart<4>::has_auto_baud_mode);
static_assert(!Usart<4>::has_synchronous_mode && !Usart<4>::has_smartcard_mode);
#endif
static_assert(Usart<1>::is_full && Usart<1>::has_synchronous_mode && Usart<1>::fifo_depth == 8);

// The kernel clocks' rates under a clock type.
static_assert(usart_kernel_clock_hz<SysClock>(UsartClock::pclk) == 32'000'000);
static_assert(usart_kernel_clock_hz<SysClock>(UsartClock::hsi) == 32'000'000);
static_assert(usart_kernel_clock_hz<SysClock>(UsartClock::csi) == 4'000'000);
static_assert(usart_kernel_clock_hz<SysClock>(UsartClock::lse) == 32'768);
// PLL2's and PLL3's Q outputs: offered, worth the Clock type's rate, 0
// where it does not run them.
static_assert(usart_kernel_clock_offered(UsartClock::pll2_q) && usart_kernel_clock_offered(UsartClock::pll3_q) &&
              !usart_kernel_clock_offered(static_cast<UsartClock>(6)));
static_assert(usart_kernel_clock_hz<SysClock>(UsartClock::pll2_q) == 0);

constexpr UartPins u1{.tx = {'A', 9, PinFunction::af7}, .rx = {'A', 10, PinFunction::af7}};
constexpr UartPins u2{.tx = {'A', 2, PinFunction::af7}, .rx = {'A', 3, PinFunction::af7}};
static_assert(uart_pins_valid(u1));
static_assert(!uart_pins_valid({.tx = {'A', 9, PinFunction::af7}, .rx = {'A', 9, PinFunction::af7}}));

using Console = Uart<1, u1>;
constexpr UartOptions on_hsi{.kernel_clock = UsartClock::hsi};
using Link = Uart<2, u2, 64, 256, NoDmaEngine, NoDmaEngine, on_hsi>;
using Low = LpUart<1, u2>;
using Bus485 = Rs485<2, u2, PinSel{'A', 1, PinFunction::af7}>;
using Sync = SyncHost<1, u1, PinSel{'A', 8, PinFunction::af7}>;
using Ir = IrdaLink<2, u2>;
using Baud = AutoBaud<1>;

// The HSI kernel clock follows HSIDIV (RM0481 11.8.1), which the clock
// task sets: under an `hsi` clock the divisor divides the clock's own
// rate, under every other clock 32 MHz - and init(), the clock-tag forms
// of the baud verbs and kernel_hz<Clock>() give one answer per clock
// type. The divisor's input is pinned by the rate at which BRR reaches
// its floor of 16 (OVER8 = 0: kernel / 16 is reachable, kernel / 8 is
// not), and by the LPUART's 0x300 floor (kernel / 3). Only the reset
// state compiles on a class whose manual was not read, so the other
// three rates are checked where the ladder is known.
using Hsi32 = Clock<ClockSource::hsi, 32'000'000>;
using LowOnHsi = LpUart<1, u2, 64, 256, NoDmaEngine, NoDmaEngine, UartOptions{.kernel_clock = UsartClock::hsi}>;

template <typename C>
constexpr bool hsi_divisor_follows() {
    constexpr uint32_t ker = C::hz;   // an `hsi` clock: the kernel clock is the system's rate
    return Link::kernel_hz<C>() == ker && usart_kernel_clock_hz<C>(UsartClock::hsi) == ker &&
           Link::can_baud(C{}, ker / 16u) && !Link::can_baud(C{}, ker / 8u) &&
           Link::can_baud(C{}, 115200u) == usart_brr(ker, 115200u).has_value() &&
           LowOnHsi::kernel_hz<C>() == ker && LowOnHsi::can_baud(C{}, ker / 3u) &&
           !LowOnHsi::can_baud(C{}, ker / 2u);
}
static_assert(hsi_divisor_follows<Hsi32>());

// A clock type that depends on `known`, so that the branch below is not
// instantiated (and its clocks not refused) where the ladder is unknown.
template <bool known, ClockSource src, uint32_t hz>
using ClockIfKnown = Clock<known ? src : ClockSource::hsi, known ? hz : hsi_reset_hz>;

template <bool known>
void hsi_divisor_at_every_rate() {
    if constexpr (known) {
        using Hsi64 = ClockIfKnown<known, ClockSource::hsi, 64'000'000>;
        using Hsi16 = ClockIfKnown<known, ClockSource::hsi, 16'000'000>;
        using Hsi8 = ClockIfKnown<known, ClockSource::hsi, 8'000'000>;
        static_assert(hsi_divisor_follows<Hsi64>());
        static_assert(hsi_divisor_follows<Hsi16>());
        static_assert(hsi_divisor_follows<Hsi8>());
        // 4 Mbaud is BRR 16 at 64 MHz, and out of reach at 32 MHz, the
        // HSI's kernel rate under every clock but an `hsi` one.
        static_assert(Link::can_baud(Hsi64{}, 4'000'000u));
        // Under a clock that is not an `hsi` one, HSIDIV stays at its
        // reset /2: the HSI kernel clock is 32 MHz whatever the system's
        // rate.
        using Pll = ClockIfKnown<known, ClockSource::pll_hsi, 200'000'000>;
        static_assert(Link::kernel_hz<Pll>() == 32'000'000u);
        static_assert(Link::can_baud(Pll{}, 2'000'000u) && !Link::can_baud(Pll{}, 4'000'000u));
        constexpr Hsi64 hsi64;
        constexpr Hsi8 hsi8;
        (void)Link::init(hsi64, 115200);
        (void)Link::init(hsi8, 115200);
        (void)Link::set_baud(hsi64, 9600);
        (void)Link::actual_baud(hsi8);
        (void)LowOnHsi::init(hsi8, 9600);

    }
}
template void hsi_divisor_at_every_rate<rm0481_class>();

void usart_verbs() {
    constexpr SysClock clock;
    (void)Console::init(clock, 115200);
    (void)Link::init(clock, 9600);
    (void)Low::init(clock, 9600);
    (void)Bus485::init(clock, 115200);
    (void)Console::isr();
    (void)Link::isr();
    (void)Low::isr();
    static_assert(BulkSink<Console> && EdgeSink<Console> && SpanSource<Console>);
    (void)Console::write_byte(0x55);
    uint8_t b;
    (void)Console::read_byte(b);
    const uint8_t buf[4] = {1, 2, 3, 4};
    (void)Console::write_bulk(buf);
    (void)Console::tx_idle();
    (void)Console::actual_baud(SysClock::pclk2_hz);
    (void)Console::actual_baud(clock);
    (void)Console::set_baud(clock, 57600);
    (void)Link::set_baud(clock, 19200);
    (void)Link::actual_baud(clock);
    Console::release();
    (void)Sync::init(clock, 1'000'000, SyncConfig{});
    (void)Ir::init(clock, 9600, IrdaConfig{});
    (void)Baud::arm(AutoBaudMode{});
    (void)Baud::disarm();
    Usart<1>::bus_clock(true);
    Usart<1>::reset();
    (void)Usart<1>::status();
}

#if !defined(STM32H503xx) && !defined(STM32H5E4xx) && !defined(STM32H5E5xx) && !defined(STM32H5F4xx) && \
    !defined(STM32H5F5xx)
// A port on PLL2's Q output, its divisor from the type's rate (RM0481
// classes only: elsewhere the clock task runs no PLL output).
using Pll2 = Clock<ClockSource::pll_hse, 250'000'000, 8'000'000, HseMode::crystal, PllOutputs{.pll2_q = 60'000'000}>;
static_assert(usart_kernel_clock_hz<Pll2>(UsartClock::pll2_q) == 60'000'000);
constexpr UartOptions on_pll{.kernel_clock = UsartClock::pll2_q};
using OnPll = Uart<2, u2, 64, 256, NoDmaEngine, NoDmaEngine, on_pll>;
static_assert(OnPll::kernel_hz<Pll2>() == 60'000'000u);
bool port_on_pll() { return OnPll::init(Pll2{}, 115200); }
#endif
