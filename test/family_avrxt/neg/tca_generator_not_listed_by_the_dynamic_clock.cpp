// mcu: avr128db48 avr64ea48
// A FrequencyGenerator fed a DynamicClock that does not list it: its
// frequency would drift with the main prescaler.
// expect: FrequencyGenerator on a DynamicClock that does not list it
#include "avrxt/clock.hpp"
#include "avrxt/tca.hpp"
using namespace brio;
using Boot = Clock<ClockSource::internal, has_oschf_frqsel ? 24'000'000 : 20'000'000>;
using Dyn = DynamicClock<Boot>;
void f() { (void)FrequencyGenerator<0, 'A'>::init(Dyn{}, 1000); }
