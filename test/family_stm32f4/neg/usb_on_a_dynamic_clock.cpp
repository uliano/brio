// mcu: stm32f429xx stm32f446xx stm32f411xe
// The controller's 48 MHz is the main PLL's Q output, which every clock
// round stops (a switch parks SYSCLK on the HSI with the PLL off), and its
// turnaround time is chosen for one AHB rate: a DynamicClock is refused
// where the device is brought up.
// expect: brio UsbOtg: a DynamicClock is refused
#include "stm32f4/clock.hpp"
#include "stm32f4/platform.hpp"
#include "stm32f4/usb.hpp"
using namespace brio;
using Dyn = DynamicClock<Rates<Clock<ClockSource::hsi, 16'000'000>>>;
bool f() { return UsbFs::init<Stm32f4Platform<>>(Dyn{}); }
