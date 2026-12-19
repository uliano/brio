// Delay family smoke TU: the cycles-per-microsecond factor at compile
// time, and the two wait verbs.
#include "ch32v00x/clock.hpp"
#include "ch32v00x/delay.hpp"

using namespace brio;

using Fast = Clock<ClockSource::pll, 48'000'000>;
using Reset = Clock<ClockSource::internal, 8'000'000>;

static_assert(delay_rate(48'000'000).cycles_per_us == 48);
static_assert(delay_rate(8'000'000).cycles_per_us == 8);
static_assert(delay_rate(48'000'001).cycles_per_us == 49);   // ceil: late, never early
static_assert(delay_rate(0).cycles_per_us == 0);

struct Follower {
    static constexpr bool serves(uint32_t) { return true; }
    static brio::ClockReady prepare(uint32_t) { return brio::ClockReady::ready; }
    static void commit(uint32_t) {}
};
using Dyn = DynamicClock<Fast, Follower>;
static_assert(delay_rates<Dyn>.size() == 16);
static_assert(delay_rates<Dyn>[0].cycles_per_us == 48);
static_assert(delay_rates<Dyn>[11].cycles_per_us == 3);
static_assert(delay_rates<Dyn>[15].cycles_per_us == 1);   // 187.5 kHz rounds up

void delay_verbs() {
    constexpr Fast fast;
    constexpr Reset slow;
    constexpr Dyn dyn;
    (void)delay_us(fast, 100);
    (void)delay_us(slow, 100);
    (void)delay_us(dyn, 100);
    (void)delay_us(delay_rate(24'000'000), 10);
}

/// What a driver binds and asks (util/delay_rate.hpp): the judge and the
/// bound wait, on a static clock and on a dynamic one, whose rate moves are
/// counted.
static_assert(RateChangesCounted<Dyn>);
void delay_bindings() {
    constexpr Fast fixed;
    constexpr Dyn moving;
    (void)delay_admits(fixed, 100);
    (void)delay_admits(moving, 100);
    DelayBound wait = delay_unbound;
    (void)wait(5, true);
    wait = &delay_bound<Fast>;
    (void)wait(5, false);
    wait = &delay_bound<Dyn>;
    (void)wait(5, true);
}
