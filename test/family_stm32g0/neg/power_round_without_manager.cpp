// mcu: stm32g0b1xx stm32g071xx stm32g031xx
// A program that declares a dynamic clock switches it during run() through
// its power manager alone: a kernel pack without that manager is REFUSED.
#include <stdint.h>

#include "stm32g0/clock.hpp"
#include "stm32g0/platform.hpp"
#include "kernel/tenuto.hpp"
#include "util/bus_master.hpp"
#include "util/power.hpp"

struct User {
    static constexpr bool serves(uint32_t) { return true; }
    static brio::ClockReady prepare(uint32_t) { return brio::ClockReady::ready; }
    static void commit(uint32_t) {}
};
struct Engine {
    struct Request {
        uint8_t id;
        brio::ReplyTo<brio::BusDone> reply;
    };
    static bool start(const Request&) { return false; }
    static uint8_t status() { return brio::bus_ok; }
};
using SysClock = brio::DynamicClock<brio::Rates<brio::Clock<brio::ClockSource::internal, 16'000'000>>, User>;
using P = brio::Managed<brio::Stm32g0Platform<>, SysClock>;
using Bus = brio::BusMaster<Engine, P>;
using Pm = brio::PowerManager<P, brio::NoSleepSite, brio::PowerConfig{.rate_deadline_ticks = 8}, Bus>;
using K = brio::Tenuto<P, Bus>;
void f() { K::run(); }
