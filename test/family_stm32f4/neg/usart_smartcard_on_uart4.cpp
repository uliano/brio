// UART4 has no smartcard and no clock output (RM0090 30.5, table 148): the
// resource's verb for it does not compile there, where USART1's does.
// mcu: stm32f429xx stm32f446xx
#include "stm32f4/usart.hpp"
using namespace brio;
void f() { (void)Usart<4>::smartcard(SmartcardConfig{}); }
