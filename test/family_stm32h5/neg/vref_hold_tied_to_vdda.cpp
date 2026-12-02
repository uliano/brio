// Hold mode keeps the buffer on behind a released pad, meaningful only
// after the buffer drove VREF+: on a board that ties VREF+ to VDDA it does
// not compile either.
// mcu: stm32h562xx@100 stm32h563xx
#include "stm32h5/vref.hpp"
void f() { brio::Vref::hold<brio::VrefPlus::tied_to_vdda>(); }
