// Smartcard mode is a full instance's (RM0481 table 625): UART4 is basic.
// mcu: stm32h562xx stm32h523xx
#include "stm32h5/clock.hpp"
#include "stm32h5/usart.hpp"
using Card = brio::Smartcard<4, brio::PinSel{'A', 0, brio::PinFunction::af8}>;
void f() { (void)Card::init(brio::Clock<brio::ClockSource::hsi, 32'000'000>{}, 9600, brio::SmartcardConfig{}); }
