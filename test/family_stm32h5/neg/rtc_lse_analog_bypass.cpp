// mcu: stm32h562xx stm32h503xx
// ES0565 2.2.25: the LSE's analog (low-swing) bypass may not work, so
// LseMode offers the crystal and the digital bypass only ("'bypass_analog'
// is not a member of 'brio::LseMode'").
#include "stm32h5/clock.hpp"
bool f() { return brio::Rcc::lse_mode() == brio::LseMode::bypass_analog; }
