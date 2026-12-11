// mcu: ch32v203f6 ch32v203g6 ch32v203g8 ch32v203k6 ch32v203k8 ch32v203c6 ch32v203c8 ch32v203rb
// A DYNAMIC CLOCK UNDER THE DEVICE CONTROLLER. init() keeps a delay rate
// computed for the rate it is given and the driver follows no clock round,
// and a round under a configured device would stop the 48 MHz it runs on:
// the controller takes a static clock, even a pack whose every rate feeds
// 48 MHz.
#include "ch32vx03/clock.hpp"
#include "ch32vx03/platform.hpp"
#include "ch32vx03/usb.hpp"
using Usb96 = brio::Clock<brio::ClockSource::pll, 96'000'000>;
using Usb48 = brio::Clock<brio::ClockSource::pll, 48'000'000>;
using Rescaling = brio::DynamicClock<brio::Rates<Usb96, Usb48>>;
void f() { (void)brio::Usbd<>::init<brio::Ch32vx03Platform<>>(Rescaling{}); }
