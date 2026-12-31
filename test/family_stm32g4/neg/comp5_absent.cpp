// Four comparators on these parts, whose headers declare no COMP5_BASE.
// mcu: stm32g431xx stm32g471xx stm32g491xx
// expect: brio Comp: this part has no comparator of that number
#include "stm32g4/comp.hpp"
void go() { brio::Comp<5>::init(); }
