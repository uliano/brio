// The four Run scales need the class's errata sheet read for VOS1 and VOS2:
// the H543/H553's was not.
// mcu: stm32h543xx stm32h553xx
#include "stm32h5/clock.hpp"
using C = brio::FourScaleClock<brio::ClockSource::pll_hse, 200'000'000, 8'000'000>;
void f() { (void)C::init(); }
