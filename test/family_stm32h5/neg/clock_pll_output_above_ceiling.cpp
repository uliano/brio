// A system clock of 100 MHz runs at VOS3, where DS14258 table 48 holds every
// PLL output to 100 MHz: PLL2's P at 120 MHz is refused on that message.
// mcu: stm32h562xx
#include "stm32h5/clock.hpp"
using C = brio::Clock<brio::ClockSource::pll_hse, 100'000'000, 8'000'000, brio::HseMode::crystal,
                      brio::PllOutputs{.pll2_p = 120'000'000}>;
bool f() { return C::init(); }
