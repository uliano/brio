// mcu: stm32g0b1xx@48
// SPI2's MISO and MOSI on PC2 and PC3 (AF1, DS13560 table 17) are pads the
// LQFP48 does not bond: a host on them does not compile.
// expect: the build's package does not bond this pad
#include "stm32g0/clock.hpp"
#include "stm32g0/spi.hpp"
constexpr brio::SpiPins pins{.sck = {'B', 13, brio::PinFunction::af0},
                             .miso = {'C', 2, brio::PinFunction::af1},
                             .mosi = {'C', 3, brio::PinFunction::af1},
                             .nss = {}};
using Host = brio::SpiHost<2, pins>;
constexpr brio::Clock<brio::ClockSource::pll, 64'000'000> clock;
bool f() { return Host::init(clock, 8'000'000); }
