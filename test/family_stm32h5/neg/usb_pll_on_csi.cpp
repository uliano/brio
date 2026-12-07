// The USB on PLL3's Q output at 48 MHz with PLL3 fed by the CSI: refused -
// full speed allows 0.25 % and nothing trims a PLL (DS14258 tables 45, 46).
// mcu: stm32h562xx@64
#include "stm32h5/clock.hpp"
#include "stm32h5/platform.hpp"
#include "stm32h5/usb.hpp"
using C = brio::Clock<brio::ClockSource::pll_hse, 250'000'000, 8'000'000, brio::HseMode::crystal,
                      brio::PllOutputs{.pll3_q = 48'000'000, .pll3_root = brio::PllRoot::csi}>;
void f() { (void)brio::UsbOn<brio::UsbKernel::pll3_q>::init<brio::Stm32h5Platform<>>(C{}); }
