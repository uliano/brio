// delay_us family smoke TU: the cycles-per-microsecond factor, which is
// pure arithmetic and so checkable here, and the wait itself over a
// static clock.
#include "ch32vx03/clock.hpp"
#include "ch32vx03/delay.hpp"

using namespace brio;

using SysClock = Clock<ClockSource::pll, 48'000'000>;
using FastClock = Clock<ClockSource::pll, 144'000'000>;

// Ceil, never floor: a wait of one microsecond at 48 MHz counts 48
// cycles, and a rate that is not a whole number of megahertz rounds UP,
// so the wait is late and never early.
static_assert(delay_rate(48'000'000UL).cycles_per_us == 48u);
static_assert(delay_rate(144'000'000UL).cycles_per_us == 144u);
static_assert(delay_rate(8'000'000UL).cycles_per_us == 8u);
static_assert(delay_rate(24'500'000UL).cycles_per_us == 25u);
static_assert(delay_rate(0u).cycles_per_us == 0u);

void delay_verbs() {
    constexpr SysClock slow;
    constexpr FastClock fast;
    (void)delay_us(slow, 1);
    (void)delay_us(fast, 100);
    (void)delay_us(delay_rate(clock_hz(fast)), 250);
    // Refused, and no time spent: a factor of zero, and a wait of a tick
    // period or more.
    (void)delay_us(DelayRate{0}, 10);
    (void)delay_us(fast, 65'536u);
}

struct DelayFollower {
    static constexpr bool serves(uint32_t) { return true; }
    static brio::ClockReady prepare(uint32_t) { return brio::ClockReady::ready; }
    static void commit(uint32_t) {}
};
/// A pack fed by the PLL, its landing rate named.
using Moving = DynamicClock<Rates<Clock<ClockSource::pll, 144'000'000>, Clock<ClockSource::internal, 8'000'000>>,
                            DelayFollower>;

/// What a driver binds and asks (util/delay_rate.hpp): the judge and the
/// bound wait, on a static clock and on a dynamic one, whose rate moves are
/// counted.
static_assert(RateChangesCounted<Moving>);
void delay_bindings() {
    constexpr FastClock fixed;
    constexpr Moving moving;
    (void)delay_admits(fixed, 100);
    (void)delay_admits(moving, 100);
    DelayBound wait = delay_unbound;
    (void)wait(5, true);
    wait = &delay_bound<FastClock>;
    (void)wait(5, false);
    wait = &delay_bound<Moving>;
    (void)wait(5, true);
}
