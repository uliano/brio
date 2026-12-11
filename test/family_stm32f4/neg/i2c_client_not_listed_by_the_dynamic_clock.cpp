// mcu: stm32f429xx stm32f446xx stm32f411xe stm32f401xe stm32f405xx
// An I2cClient states the APB1 clock in FREQ, which the block derives its
// data setup and hold times from: a DynamicClock that does not list the
// client among its users would move the clock under a FREQ that no longer
// states it, and is refused where the client is brought up.
// expect: this I2cClient is initialized with a DynamicClock that does not list it
#include "stm32f4/clock.hpp"
#include "stm32f4/i2c.hpp"
using namespace brio;
struct Other {
    static constexpr bool serves(uint32_t) { return true; }
    static ClockReady prepare(uint32_t) { return ClockReady::ready; }
    static void commit(uint32_t) {}
};
constexpr I2cPins pins{.scl = {'B', 8, PinFunction::af4}, .sda = {'B', 9, PinFunction::af4}};
using Peer = I2cClient<1, pins>;
using Dyn = DynamicClock<Rates<Clock<ClockSource::hsi, 16'000'000>>, Other>;
bool f() { return Peer::init(Dyn{}, I2cAddressConfig{.own = 0x2A}); }
