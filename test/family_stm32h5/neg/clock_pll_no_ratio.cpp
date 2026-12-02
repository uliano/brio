// PLL1 runs the system clock at 250 MHz and is asked for 48 MHz on Q from
// the 8 MHz crystal: no VCO in 128..560 MHz is a multiple of both, so the
// outputs have no exact ratio together (PLL3 is the USB's way).
// mcu: stm32h562xx
#include "stm32h5/clock.hpp"
using C = brio::Clock<brio::ClockSource::pll_hse, 250'000'000, 8'000'000, brio::HseMode::crystal,
                      brio::PllOutputs{.pll1_q = 48'000'000}>;
bool f() { return C::init(); }
