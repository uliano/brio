// mcu: ch32v203f8 ch32v203g6 ch32v203g8 ch32v203k6 ch32v203k8 ch32v203c6 ch32v203c8 ch32v203rb ch32v303cb ch32v303rb ch32v303rc ch32v303vc
// THE CLOCK USERS UNDER A DYNAMIC CLOCK (docs/design/clock.md, "A rate
// the driver cannot make is refused before the switch"): the SPI host and
// the I2C client listed in a DynamicClock's users, brought up through it,
// and every verb of the round instantiated - serves() asserted over the
// pack by the clock itself, prepare(), commit(), the SPI host's
// fail_over() and the clock's fan-out of a round and of the forced commit
// over both; and the I2C host's serves(), the PB1 window, pinned. No program of the tree passes these two a dynamic clock for every
// part, so nothing else compiles their verbs where this TU does. The
// CH32V203F6 has no I2C (neg/i2c_absent.cpp).
#include <stdint.h>

#include "ch32vx03/clock.hpp"
#include "ch32vx03/i2c.hpp"
#include "ch32vx03/platform.hpp"
#include "ch32vx03/spi.hpp"

using namespace brio;

using Top = Clock<ClockSource::pll, 96'000'000>;
using Mid = Clock<ClockSource::pll, 48'000'000>;
using Boot = Clock<ClockSource::internal, 8'000'000>;

using Host = SpiHost<1>;
using Client = I2cClient<1>;

using SysClock = DynamicClock<Rates<Top, Mid, Boot>, Host, Client>;

// The client's row is standard mode's, so the rate alone decides and its
// serves() answers it: PB1 inside 19.12.2's 4..60 MHz window at each rate
// of this pack, outside it at 144 MHz (PB1 72).
static_assert(Client::serves(96'000'000UL) && Client::serves(48'000'000UL) &&
              Client::serves(8'000'000UL));
static_assert(!Client::serves(144'000'000UL));
// The host's ceiling is a run-time figure: serves() is true for every
// rate, the refusal prepare()'s.
static_assert(Host::serves(144'000'000UL));
// The I2C host's serves() is the rate alone too: PB1 inside 19.12.2's
// 4..60 MHz window (PB1 is HCLK up to 72 MHz and half of it above,
// clock.hpp's pb1_max_hz) - so 96 (PB1 48), 48 and 8 are served, and 144
// (PB1 72), 72 and 64 (PB1 at HCLK) and 2 MHz are not; the client agrees.
using I2cHostOne = I2cHost<1>;
static_assert(I2cHostOne::serves(96'000'000UL) && I2cHostOne::serves(48'000'000UL) &&
              I2cHostOne::serves(8'000'000UL));
static_assert(!I2cHostOne::serves(144'000'000UL) && !I2cHostOne::serves(72'000'000UL) &&
              !I2cHostOne::serves(64'000'000UL) && !I2cHostOne::serves(2'000'000UL));
static_assert(Client::serves(64'000'000UL) == I2cHostOne::serves(64'000'000UL));

void clock_users() {
    constexpr SysClock clock{};
    (void)SysClock::init();
    (void)Host::init(clock, 400'000UL);
    (void)Client::init(clock, I2cAddressConfig{.own = 0x2C});
    (void)Host::prepare(144'000'000UL);
    Host::commit(48'000'000UL);
    (void)Host::fail_over(8'000'000UL);
    (void)Client::prepare(48'000'000UL);
    Client::commit(48'000'000UL);
    // The clock's own fan-out over the pack (util/clock.hpp), as its round
    // and its forced commit run them.
    (void)users_prepare<Host, Client>(48'000'000UL);
    users_commit<false, Host, Client>(48'000'000UL);
    (void)users_fail_over<false, Host, Client>(8'000'000UL);
    (void)SysClock::follow_failure();
}
