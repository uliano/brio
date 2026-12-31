// The receive pad alone is held to the same rule as the pair: a port this
// package does not bond is refused where the claim is written.
// mcu: stm32f446xx stm32f429xx
#include "stm32f4/can.hpp"
void f() { brio::Can<1>::claim_rx_pad<brio::PinSel{'Z', 9, brio::PinFunction::af9}>(); }
