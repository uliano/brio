// mcu: ch32v203f8 ch32v203g8 ch32v203c6 ch32v203c8 ch32v203rb ch32v303cb ch32v303rb ch32v303rc ch32v303vc
// A DYNAMIC CLOCK UNDER THE HOST/DEVICE CONTROLLER. init() keeps waits
// computed for the rate it is given and the driver follows no clock
// round, and a round under a configured device would stop the bus's 48 MHz
// under live transfers: the controller takes a static clock, even a pack
// whose every rate feeds 48 MHz.
#include "ch32vx03/clock.hpp"
#include "ch32vx03/platform.hpp"
#include "ch32vx03/usbfs.hpp"
using Usb96 = brio::Clock<brio::ClockSource::pll, 96'000'000>;
using Usb48 = brio::Clock<brio::ClockSource::pll, 48'000'000>;
using Rescaling = brio::DynamicClock<brio::Rates<Usb96, Usb48>>;
void f() { (void)brio::Usbfs<>::init<brio::Ch32vx03Platform<>>(Rescaling{}); }
