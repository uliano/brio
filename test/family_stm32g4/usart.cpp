// USART family smoke TU: the Usart<n> resource, the Uart task above it,
// the LPUART and the personalities, over the STM32G4's traits - on USART1,
// USART2 and LPUART1, which every G4 has; the higher instances are checked
// where the header declares them, and refused where it does not by the
// negatives. The pads are PA9/PA10 (USART1, AF7) and PA2/PA3 (USART2,
// AF7), DS12288 table 13 - bonded in every package.
#include "stm32g4/clock.hpp"
#include "stm32g4/usart.hpp"

using namespace brio;

using SysClock = Clock<ClockSource::hsi, 16'000'000>;   // the reset state: every header has it
constexpr SysClock sys;

static_assert(StUsartChip<Stm32g4Usart>);
static_assert(usart_present(1) && usart_present(2) && lpuart_present(1));
static_assert(!usart_present(0) && !usart_present(6) && !lpuart_present(2));
static_assert(usart_bus_clock(1).bus == UsartBus::apb2 && usart_bus_clock(1).mask == RCC_APB2ENR_USART1EN);
static_assert(usart_bus_clock(2).bus == UsartBus::apb1r1 && usart_bus_clock(2).mask == RCC_APB1ENR1_USART2EN);
static_assert(lpuart_bus_clock(1).bus == UsartBus::apb1r2);
static_assert(usart_clock_select_pos(1) == 0 && usart_clock_select_pos(2) == 2 && lpuart_clock_select_pos(1) == 10);
static_assert(usart_irq(1) == USART1_IRQn && lpuart_irq(1) == LPUART1_IRQn);
static_assert(usart_is_full(1) && usart_is_full(2) && !usart_is_full(4));
#if defined(USART3_BASE)
static_assert(usart_present(3) && usart_is_full(3) && usart_clock_select_pos(3) == 4);
#endif
#if defined(UART5_BASE)
static_assert(usart_present(5) && usart_clock_select_pos(5) == 8);
#endif

constexpr UartPins pins2{.tx = {'A', 2, PinFunction::af7}, .rx = {'A', 3, PinFunction::af7}};
constexpr UartPins pins1{.tx = {'A', 9, PinFunction::af7}, .rx = {'A', 10, PinFunction::af7}};
using Serial = Uart<2, pins2>;
using Serial1 = Uart<1, pins1>;

void uart_verbs() {
    (void)Serial::init(sys, 115200);
    (void)Serial::isr();
    uint8_t c = 0;
    (void)Serial::read_byte(c);
    (void)Serial::write_byte('x');
    (void)Serial::tx_idle();
    (void)Serial1::init(sys, 9600);
}
