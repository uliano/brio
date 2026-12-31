// A board that ties VREF+ to VDDA: the buffer would drive against the supply, so
// enable() does not compile on its word.
// mcu: stm32g474xx
#include "stm32g4/vref.hpp"
void f() { (void)brio::Vref::enable<brio::VrefPlus::tied_to_vdda>(brio::VrefScale::v2_5); }
