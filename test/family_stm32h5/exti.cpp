// EXTI family smoke TU: the block's verbs and ExtInt on every header. The
// sixteen GPIO lines and their sixteen vectors exist on every H5; the
// lines above 15 are read off each header (stm32h5/device_tables.hpp).
#include "stm32h5/exti.hpp"

using namespace brio;

static_assert(exti_gpio_lines == 16);
static_assert(exti_line_configurable(0) && exti_line_configurable(15) && exti_line_configurable(16));
static_assert(exti_line_implemented(17) && !exti_line_configurable(17));   // RTC: a direct line
static_assert(exti_vector_lines(EXTI0_IRQn) == 1u && exti_vector_lines(EXTI15_IRQn) == (1u << 15));
static_assert(exti_vector_lines(USART1_IRQn) == 0u);
static_assert(exti_port_code('A') == 0 && exti_port_code('H') == 7 && exti_port_code('J') == 0xFF);
#if defined(STM32H562xx)
// Table 157 for the H56x: LPTIM1 on 38, LPTIM6 on 57, both direct; the
// DTS on 50 configurable.
static_assert(exti_line_implemented(38) && !exti_line_configurable(38));
static_assert(exti_line_implemented(57) && exti_line_configurable(50));
static_assert(!exti_line_implemented(64));
#endif

using KeyInt = ExtInt<Pin<'C', 13>>;
using AInt = ExtInt<Pin<'A', 3>>;
using BInt = ExtInt<Pin<'B', 3>>;
static_assert(KeyInt::line == 13 && KeyInt::irq() == EXTI13_IRQn);
static_assert(exti_lines_distinct<KeyInt, AInt>());
static_assert(!exti_lines_distinct<AInt, BInt>());

void exti_verbs() {
    (void)KeyInt::claim(PinPull::down);
    (void)KeyInt::configure(ExtiSense::both);
    (void)KeyInt::sense();
    (void)KeyInt::arm(true);
    (void)KeyInt::armed();
    (void)KeyInt::event(true);
    (void)KeyInt::event();
    (void)KeyInt::trigger();
    (void)KeyInt::pending();
    (void)KeyInt::rising_pending();
    (void)KeyInt::falling_pending();
    (void)KeyInt::clear();
    (void)KeyInt::selected();
    (void)KeyInt::select();
    KeyInt::release();
    (void)Exti::sense(16, ExtiSense::rising);
    (void)Exti::interrupt(38, true);
    (void)Exti::event(38, true);         // refused: a direct line has no event bit
    (void)Exti::release(66);
    (void)Exti::selected(3);
    Exti::clear_rising(1u);
    Exti::clear_falling(1u);
    const ExtiPending p = Exti::isr(exti_vector_lines(EXTI13_IRQn));
    (void)p.any();
}
