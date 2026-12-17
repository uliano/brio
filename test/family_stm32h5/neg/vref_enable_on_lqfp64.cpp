// The LQFP64 bonds VREF+ to VDDA in the package (DS14258), and so does
// the STM32H523's LQFP48 (DS14540): even a board claiming the pad free
// cannot enable the buffer there.
// mcu: stm32h562xx@64 stm32h563xx@64 stm32h523xx@48
#include "stm32h5/vref.hpp"
void f() { (void)brio::Vref::enable<brio::VrefPlus::free>(brio::VrefScale::v2_5); }
