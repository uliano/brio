// test_stm32h5_tickless_lsi - test_stm32h5_tickless with the tickless
// timebase on LPTIM2 clocked by the LSI at the stated 33600 Hz (1050 ticks
// a second) instead of LPTIM1 on the LSE crystal: every letter of that
// suite, the same menu, over the other instance and the other clock. The
// suite's header comment is the reference (its "second image" paragraph
// says how the bounds take a clock whose rate no header knows); this file
// only names the timebase.
//
// build: boards = h562rg,h562vg,h523ce
// build: monitor_speed = 115200

#define TICKLESS_SUITE_LSI 1
#include "test_stm32h5_tickless.cpp"
