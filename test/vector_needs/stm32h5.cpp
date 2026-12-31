// test/vector_needs/stm32h5.cpp - the vector needs guard's fixture on the
// STM32H5 (test/vector_needs/CMakeLists.txt): an I2C host, which enables
// I2C1's two lines at init() and states in the image that the program must
// bind both (brio/st/i2c_v2.hpp, util/vector_need.hpp). The error line is
// bound in every build; the event line only where VECTOR_NEEDS_BOUND is
// defined. Where VECTOR_NEEDS_LIBRARY is defined this is a library of the
// program's own and library_main.cpp holds main(). The engine_default form is
// not built here: this stratum's DMA engines state nothing yet
// (cli/check.py, NEEDS_NO_ENGINE). Built and linked, never run: the guard
// reads the images. PB6 and PB7 are on every part with a preset.

#include <stdint.h>

#include "stm32h5/clock.hpp"
#include "stm32h5/i2c.hpp"

namespace {

using SysClock = brio::Clock<brio::ClockSource::hsi, 32'000'000>;
constexpr SysClock clock;
constexpr brio::I2cPins pins{.scl = {'B', 6, brio::PinFunction::af4}, .sda = {'B', 7, brio::PinFunction::af4}};
using Bus = brio::I2cHost<1, pins>;

}  // namespace

extern "C" void I2C1_ER_IRQHandler() { (void)Bus::error_isr(); }
#if defined(VECTOR_NEEDS_BOUND)
extern "C" void I2C1_EV_IRQHandler() { (void)Bus::isr(); }
#endif

bool vector_needs_bring_up() {
    return SysClock::init() && Bus::init(clock);
}

#if !defined(VECTOR_NEEDS_LIBRARY)
int main() {
    // The answer is not acted on: the guard reads the image, nobody runs it.
    (void)vector_needs_bring_up();
    for (;;) {
    }
}
#endif
