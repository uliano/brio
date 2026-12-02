// The LQFP64 bonds VREF+ to VDDA in the package (DS14258): even a board
// claiming the pad free cannot enable the buffer there.
// mcu: stm32h562xx@64 stm32h563xx@64
#include "stm32h5/vref.hpp"
void f() { (void)brio::Vref::enable<brio::VrefPlus::free>(brio::VrefScale::v2_5); }
