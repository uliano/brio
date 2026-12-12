// mcu: avr128db48 avr64ea48
// An SpiClient fed a DynamicClock that does not list it: its CLK_PER/6
// readback (max_sck_hz(), can_follow()) would keep the init rate.
// expect: this SpiClient is initialized with a DynamicClock
#include "avrxt/clock.hpp"
#include "avrxt/spi.hpp"
using namespace brio;
using Boot = Clock<ClockSource::internal, has_oschf_frqsel ? 24'000'000 : 20'000'000>;
using Dyn = DynamicClock<Boot>;
void f() { (void)SpiClient<0>::init(Dyn{}, {.buffer_mode = true}); }
