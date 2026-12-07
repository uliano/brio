// The USB on PLL1's Q output with the Clock type running it at 50 MHz, not
// the block's 48 (RM0481 61.4.3): refused.
// mcu: stm32h562xx@64
#include "stm32h5/clock.hpp"
#include "stm32h5/platform.hpp"
#include "stm32h5/usb.hpp"
using C = brio::Clock<brio::ClockSource::pll_hse, 250'000'000, 8'000'000, brio::HseMode::crystal,
                      brio::PllOutputs{.pll1_q = 50'000'000}>;
void f() { (void)brio::UsbOn<brio::UsbKernel::pll1_q>::init<brio::Stm32h5Platform<>>(C{}); }
