// mcu: avr128db48 avr64ea48
// An I2cClient fed a DynamicClock that does not list it: its four-times
// readback and the instance's record unstick() times from would keep the
// init rate.
// expect: this I2cClient is initialized with a DynamicClock
#include "avrxt/clock.hpp"
#include "avrxt/twi.hpp"
using namespace brio;
using Boot = Clock<ClockSource::internal, has_oschf_frqsel ? 24'000'000 : 20'000'000>;
using Dyn = DynamicClock<Boot>;
void f() { (void)I2cClient<0>::init(Dyn{}, {.address = 0x42}); }
