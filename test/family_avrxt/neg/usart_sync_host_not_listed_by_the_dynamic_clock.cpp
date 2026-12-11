// mcu: avr128db48 avr64ea48
// A SyncHost fed a DynamicClock that does not list it: its XCK would keep
// the old rate's divisor, and no round would ask whether the new rate
// keeps it under CLK_PER/2.
// expect: SyncHost on a DynamicClock that does not list it
#include "avrxt/clock.hpp"
#include "avrxt/usart.hpp"
using namespace brio;
using Boot = Clock<ClockSource::internal, has_oschf_frqsel ? 24'000'000 : 20'000'000>;
using Dyn = DynamicClock<Boot>;
void f() { (void)SyncHost<0>::init(Dyn{}, 1'000'000u); }
