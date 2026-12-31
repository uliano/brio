// mcu: ch32v203f6 ch32v203f8 ch32v203g6 ch32v203g8 ch32v203k6 ch32v203k8 ch32v203c6 ch32v203c8 ch32v203rb ch32v303cb ch32v303rb ch32v303rc ch32v303vc
// IWDG_RLDR is twelve bits (RM 7.3.3): a reload that would lose its top is
// refused where the setting is a constant.
#include "ch32vx03/watchdog.hpp"

void f() {
    (void)brio::Iwdg::configure<brio::IwdgConfig{.reload = 0x1000}>();
}
