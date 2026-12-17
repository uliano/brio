// The device counts its waits in core cycles of one rate and its hand-over
// window is a figure of one HCLK: a DynamicClock is refused where the
// device is brought up.
// mcu: stm32h562xx@64
// expect: brio Usb: a DynamicClock is refused
#include "stm32h5/clock.hpp"
#include "stm32h5/platform.hpp"
#include "stm32h5/usb.hpp"
using namespace brio;
using Dyn = DynamicClock<Rates<Clock<ClockSource::hsi, 32'000'000>>>;
bool f() { return Usb::init<Stm32h5Platform<>>(Dyn{}); }
