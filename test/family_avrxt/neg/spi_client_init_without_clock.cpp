// mcu: avr128db48 avr128da28 avr64ea48
// An SpiClient's init() takes the clock: without it the CLK_PER/6
// readback (max_sck_hz(), can_follow()) would have no rate to answer
// from, so the clock-less call does not exist.
// expect: no matching function for call to
#include "avrxt/spi.hpp"
using namespace brio;
void f() { (void)SpiClient<0>::init({.mode = SpiMode::mode1, .buffer_mode = true}); }
