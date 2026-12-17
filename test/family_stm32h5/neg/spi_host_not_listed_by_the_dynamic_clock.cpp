// A SpiHost counts its polled bounds and its setup delay in core cycles:
// a DynamicClock that does not list it is refused where it is brought up.
// mcu: stm32h562xx@64 stm32h523xx
// expect: this SpiHost is fed by a DynamicClock that does not list it
#include "stm32h5/clock.hpp"
#include "stm32h5/spi.hpp"
using namespace brio;
struct Other {
    static constexpr bool serves(uint32_t) { return true; }
    static ClockReady prepare(uint32_t) { return ClockReady::ready; }
    static void commit(uint32_t) {}
};
constexpr SpiPins pins{
    .sck = {'A', 5, PinFunction::af5},
    .miso = {'A', 6, PinFunction::af5},
    .mosi = {'A', 7, PinFunction::af5},
};
using Host = SpiHost<1, pins>;
using Dyn = DynamicClock<Rates<Clock<ClockSource::hsi, 32'000'000>>, Other>;
bool f() { return Host::init(Dyn{}, 1'000'000); }
