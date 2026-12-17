// The synchronous host has no commit(): it cannot be a clock's user, and a
// DynamicClock is refused where it is brought up.
// mcu: stm32h562xx@64
// expect: no commit() - a dynamic clock is refused
#include "stm32h5/clock.hpp"
#include "stm32h5/usart.hpp"
using namespace brio;
constexpr UartPins u1{.tx = {'A', 9, PinFunction::af7}, .rx = {'A', 10, PinFunction::af7}};
using Sync = SyncHost<1, u1, PinSel{'A', 8, PinFunction::af7}>;
using Dyn = DynamicClock<Rates<Clock<ClockSource::hsi, 32'000'000>>>;
bool f() { return Sync::init(Dyn{}, 115200, SyncConfig{}); }
