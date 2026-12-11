// mcu: stm32f446xx stm32f410cx stm32f412rx stm32f413xx
// An FmpI2cClient's TIMINGR holds the data hold and setup delays it gives
// the bus, solved against its kernel clock: a DynamicClock that does not
// list the client among its users would move a PCLK or SYSCLK kernel
// under a TIMINGR solved for the old rate, and is refused where the
// client is brought up.
// expect: this FmpI2cClient is initialized with a DynamicClock that does not list it
#include "stm32f4/clock.hpp"
#include "stm32f4/fmpi2c.hpp"
using namespace brio;
struct Other {
    static constexpr bool serves(uint32_t) { return true; }
    static ClockReady prepare(uint32_t) { return ClockReady::ready; }
    static void commit(uint32_t) {}
};
constexpr FmpI2cPins pins{.scl = {'C', 6, PinFunction::af4}, .sda = {'C', 7, PinFunction::af4}};
using Peer = FmpI2cClient<1, pins>;
using Dyn = DynamicClock<Rates<Clock<ClockSource::hsi, 16'000'000>>, Other>;
bool f() { return Peer::init(Dyn{}, FmpI2cAddressConfig{.own = 0x2A}); }
