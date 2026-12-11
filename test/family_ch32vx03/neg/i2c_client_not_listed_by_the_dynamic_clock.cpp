// mcu: ch32v203f8 ch32v203g6 ch32v203g8 ch32v203k6 ch32v203k8 ch32v203c6 ch32v203c8 ch32v203rb ch32v303cb ch32v303rb ch32v303rc ch32v303vc
// The I2C client derives FREQ - the target's data setup and hold - from
// the clock it is given and follows a change through commit(), but only
// when the dynamic clock LISTS it among the users it commits: one that
// does not is refused at compile time rather than read once and left
// stale (util/clock.hpp's clock_follows, docs/design/clock.md).
#include "ch32vx03/clock.hpp"
#include "ch32vx03/i2c.hpp"
struct Other {
    static constexpr bool serves(uint32_t) { return true; }
    static brio::ClockReady prepare(uint32_t) { return brio::ClockReady::ready; }
    static void commit(uint32_t) {}
};
using Dyn = brio::DynamicClock<brio::Rates<brio::Clock<brio::ClockSource::pll, 96'000'000>>, Other>;
bool f() { return brio::I2cClient<1>::init(Dyn{}, brio::I2cAddressConfig{.own = 0x2C}); }
