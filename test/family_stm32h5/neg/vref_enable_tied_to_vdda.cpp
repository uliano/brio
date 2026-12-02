// A board that ties VREF+ to VDDA (both bench boards) never drives it: the
// buffer's enable on that word does not compile.
// mcu: stm32h562xx@100 stm32h563xx
#include "stm32h5/vref.hpp"
void f() { (void)brio::Vref::enable<brio::VrefPlus::tied_to_vdda>(brio::VrefScale::v2_5); }
