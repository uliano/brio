// mcu: avr128db48 avr64ea48
// A OneShotPulse in microseconds fed a DynamicClock that does not list it:
// its width would go stale at the next switch.
// expect: OneShotPulse on a DynamicClock that does not list it
#include "avrxt/clock.hpp"
#include "avrxt/evsys.hpp"
#include "avrxt/tcb.hpp"
using namespace brio;
using Boot = Clock<ClockSource::internal, has_oschf_frqsel ? 24'000'000 : 20'000'000>;
using Dyn = DynamicClock<Boot>;
void f() { (void)OneShotPulse<Tcb<2>>::init(Dyn{}, 100, EventChannel<1>{}); }
