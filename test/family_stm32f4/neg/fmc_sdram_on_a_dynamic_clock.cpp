// mcu: stm32f429xx stm32f446xx stm32f469xx
// The SDRAM's timing words and refresh count are counts of the memory
// clock, a fraction of HCLK: a clock round would change every one of
// them in time, and the memory wants re-initializing after a change of
// its clock (RM0090 37.7.5). A DynamicClock is refused where the SDRAM is
// brought up.
// expect: brio Sdram: a DynamicClock is refused
#include "stm32f4/clock.hpp"
#include "stm32f4/fmc.hpp"
using namespace brio;
using Dyn = DynamicClock<Rates<Clock<ClockSource::hsi, 16'000'000>>>;
bool f() { return FmcSdram<1>::initialize(Dyn{}, SdramConfig{}, SdramTiming{}, SdramInit{}); }
