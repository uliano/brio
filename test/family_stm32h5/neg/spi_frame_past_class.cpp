// SPI6 takes 4..16-bit frames (table 645): a client of 24-bit frames is
// refused by the checked init.
// mcu: stm32h562xx@64
#include "stm32h5/clock.hpp"
#include "stm32h5/spi.hpp"
constexpr brio::SpiPins pins{.sck = {'A', 5, brio::PinFunction::af8},
                             .miso = {'A', 6, brio::PinFunction::af8},
                             .mosi = {'A', 7, brio::PinFunction::af8},
                             .nss = {'A', 4, brio::PinFunction::af8}};
using C = brio::SpiClient<6, pins>;
void f() {
    (void)C::init<C::Config{.bits = brio::SpiDataSize::bits24}>(brio::Clock<brio::ClockSource::hsi, 32'000'000>{});
}
