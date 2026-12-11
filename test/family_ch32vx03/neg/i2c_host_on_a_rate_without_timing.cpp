// mcu: ch32v203f8 ch32v203g6 ch32v203g8 ch32v203k6 ch32v203k8 ch32v203c6 ch32v203c8 ch32v203rb ch32v303cb ch32v303rb ch32v303rc ch32v303vc
// A RATE THE I2C HOST CANNOT FOLLOW IS REFUSED WHERE THE PACK IS WRITTEN.
// At 144 MHz PB1 is 72 MHz, outside 19.12.2's 4..60 MHz window, where FREQ
// has no legal value and no row can be made: the host's serves() says so,
// and a clock that lists the host beside such a rate does not compile.
#include "ch32vx03/clock.hpp"
#include "ch32vx03/i2c.hpp"
using Top = brio::Clock<brio::ClockSource::pll, 144'000'000>;
using Mid = brio::Clock<brio::ClockSource::pll, 48'000'000>;
using Dyn = brio::DynamicClock<brio::Rates<Top, Mid>, brio::I2cHost<1>>;
bool f() { return brio::I2cHost<1>::init(Dyn{}); }
