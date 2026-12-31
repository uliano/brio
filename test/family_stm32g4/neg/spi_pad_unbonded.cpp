// SPI3's MOSI on PC12 (AF6, DS12288 table 13) is a pad neither 48-pin
// package bonds (table 12): a host on it does not compile.
// mcu: stm32g474xx@ufqfpn48 stm32g474xx@lqfp48
// expect: does not bond this pad
#include "stm32g4/clock.hpp"
#include "stm32g4/spi.hpp"
constexpr brio::SpiPins pins{.sck = {'B', 3, brio::PinFunction::af6},
                             .miso = {'B', 4, brio::PinFunction::af6},
                             .mosi = {'C', 12, brio::PinFunction::af6},
                             .nss = {}};
constexpr brio::Clock<brio::ClockSource::hsi, 16'000'000> sys;
bool f() { return brio::SpiHost<3, pins>::init(sys, 8'000'000); }
