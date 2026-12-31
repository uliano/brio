// mcu: stm32g474xx stm32g431xx stm32g411xb
// RM0440 33.4.11: clocked from Input1 the counter follows one edge or the
// other, never both.
#include "stm32g4/lptim.hpp"
constexpr brio::LptimConfig cfg{.clock = brio::LptimClockSource::external_input1,
                                .clock_polarity = brio::LptimClockPolarity::both};
void f() { (void)brio::Lptim<1>::configure<cfg>(); }
