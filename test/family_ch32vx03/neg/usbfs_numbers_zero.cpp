// mcu: ch32v203f8 ch32v203g8 ch32v203c6 ch32v203c8 ch32v203rb ch32v303cb ch32v303rb ch32v303rc ch32v303vc
// A pool with no endpoint number past zero: the device's classes claim at
// least one, so a pool for none is refused.
#include "ch32vx03/platform.hpp"
#include "ch32vx03/usbfs.hpp"
void f() { brio::Usbfs<0>::connect<brio::Ch32vx03Platform<>>(true); }
