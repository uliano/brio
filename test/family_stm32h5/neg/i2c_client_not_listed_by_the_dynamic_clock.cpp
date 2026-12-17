// An I2cClient on the PCLK holds TIMINGR's delays solved for one kernel
// rate: a DynamicClock that does not list the client among its users would
// move the rate under delays that no longer state it, and is refused where
// the client is brought up.
// mcu: stm32h562xx@64 stm32h523xx
// expect: this I2cClient is initialized with a DynamicClock that does not list it
#include "stm32h5/clock.hpp"
#include "stm32h5/i2c.hpp"
using namespace brio;
struct Other {
    static constexpr bool serves(uint32_t) { return true; }
    static ClockReady prepare(uint32_t) { return ClockReady::ready; }
    static void commit(uint32_t) {}
};
constexpr I2cPins pins{.scl = {'B', 6, PinFunction::af4}, .sda = {'B', 7, PinFunction::af4}};
using Peer = I2cClient<1, pins>;
using Dyn = DynamicClock<Rates<Clock<ClockSource::hsi, 32'000'000>>, Other>;
bool f() { return Peer::init(Dyn{}, I2cAddressConfig{.own = 0x2A}, I2cSpeed::standard_100k, I2cClock::pclk); }
