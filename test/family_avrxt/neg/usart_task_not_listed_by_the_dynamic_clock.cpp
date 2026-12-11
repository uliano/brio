// mcu: avr128db48 avr64ea48
// A polled USART task fed a DynamicClock that does not list it: its BAUD
// would keep the old rate's divisor.
// expect: OneWire on a DynamicClock that does not list it
#include "avrxt/clock.hpp"
#include "avrxt/usart.hpp"
using namespace brio;
using Boot = Clock<ClockSource::internal, has_oschf_frqsel ? 24'000'000 : 20'000'000>;
using Dyn = DynamicClock<Boot>;
void f() { (void)OneWire<0>::init(Dyn{}, 115'200u); }
