// mcu: avr128db48 avr64ea48
// A Heartbeat fed a DynamicClock that does not list it: its rate and its
// pulses would drift with the main prescaler.
// expect: Heartbeat on a DynamicClock that does not list it
#include "avrxt/clock.hpp"
#include "avrxt/tca.hpp"
using namespace brio;
using Boot = Clock<ClockSource::internal, has_oschf_frqsel ? 24'000'000 : 20'000'000>;
using Dyn = DynamicClock<Boot>;
void f() { (void)Heartbeat<0, 'A'>::init(Dyn{}, 100); }
