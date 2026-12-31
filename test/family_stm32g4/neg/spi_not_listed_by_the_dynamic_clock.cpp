// A SpiHost brought up under a DynamicClock whose users do not name it is
// REFUSED: it would keep an SCK ceiling resolved against a rate that is
// gone.
// mcu: stm32g474xx stm32g431xx
// expect: does not list it among its Users
#include "stm32g4/clock.hpp"
#include "stm32g4/spi.hpp"
#include "stm32g4/ticker.hpp"
using namespace brio;
constexpr SpiPins pins{.sck = {'A', 5, PinFunction::af5},
                       .miso = {'A', 6, PinFunction::af5},
                       .mosi = {'A', 7, PinFunction::af5},
                       .nss = {}};
using Dyn = DynamicClock<Rates<Clock<ClockSource::hsi, 16'000'000>>, Ticker>;
bool f() { return SpiHost<1, pins>::init(Dyn{}, 8'000'000); }
