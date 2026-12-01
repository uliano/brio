// USART family smoke TU: the Usart<n> resource, the Uart task above it,
// the LPUART and the personalities, over the STM32H5's traits - on
// USART1, USART2 and LPUART1, which every H5 has; the higher instances
// are checked where the header declares them, and refused where it does
// not by the negatives. The pads are PA9/PA10 (USART1, AF7) and PA2/PA3
// (USART2, AF7), DS14258 table 15 - bonded in every package.
#include "stm32h5/clock.hpp"
#include "stm32h5/usart.hpp"

using namespace brio;

using SysClock = Clock<ClockSource::hsi, 32'000'000>;   // the reset state: every header has it

static_assert(StUsartChip<Stm32h5Usart>);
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
    Console::release();
    (void)Sync::init(clock, 1'000'000, SyncConfig{});
    (void)Ir::init(clock, 9600, IrdaConfig{});
    (void)Baud::arm(AutoBaudMode{});
    (void)Baud::disarm();
    Usart<1>::bus_clock(true);
    Usart<1>::reset();
    (void)Usart<1>::status();
}
