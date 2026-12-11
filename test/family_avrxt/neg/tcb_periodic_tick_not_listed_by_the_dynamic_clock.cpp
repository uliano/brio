// mcu: avr128db48 avr64ea48
// A PeriodicTick fed a DynamicClock that does not list it: no round would
// ask whether its rate fits the new clock, nor move its count after.
// expect: PeriodicTick on a DynamicClock that does not list it
#include "avrxt/clock.hpp"
#include "avrxt/tcb.hpp"
using namespace brio;
using Boot = Clock<ClockSource::internal, has_oschf_frqsel ? 24'000'000 : 20'000'000>;
using Dyn = DynamicClock<Boot>;
void f() { (void)PeriodicTick<Tcb<0>>::init(Dyn{}, 1000); }
