// mcu: ch32x035r8 ch32x035f8
// expect: FREQ, which times its data setup and hold, would go stale
// The I2C client states its bus clock in FREQ, its data's set-up and hold,
// and follows a change through commit() - only when the dynamic clock
// LISTS it among its users. One that does not is refused
// (util/clock.hpp's clock_follows, docs/design/clock.md).
#include "ch32x035/clock.hpp"
#include "ch32x035/i2c.hpp"
struct Other {
    static constexpr bool serves(uint32_t) { return true; }
    static brio::ClockReady prepare(uint32_t) { return brio::ClockReady::ready; }
    static void commit(uint32_t) {}
};
using Dyn = brio::DynamicClock<brio::Clock<brio::ClockSource::internal, 24'000'000>, Other>;
bool f() { return brio::I2cClient<1>::init(Dyn{}, brio::I2cAddressConfig{.own = 0x2C}); }
