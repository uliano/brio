// The low-power modes are RM0481's facts: on a class whose reference manual
// was not read (the H503's RM0492, the H5Ex/H5Fx) arming a Stop is refused
// by name, while the voltage scale the clock task needs still compiles.
// mcu: stm32h503xx stm32h5e4xx stm32h5f5xx
#include "stm32h5/pwr.hpp"
bool f() { return brio::Pwr::arm(brio::PwrMode::stop); }
