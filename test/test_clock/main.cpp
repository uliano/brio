// Host tests for the clock contract (brio/util/clock.hpp) and the baud
// change's arithmetic (brio/util/stream.hpp's tx_tail_us()): a dynamic
// clock made of RAM (brio/host/sim_clock.hpp) driving a real user - the
// PL011 transport over its simulated block (brio/host/sim_pl011.hpp) -
// beside a ticker and a converter of the test's own. What is judged here
// is what a bench stages only slowly or not at all: a switch refused
// because one user has a byte in flight, with nothing moved anywhere; a
// user that cannot follow a rate hiding nobody else's busy; a failed
// switch telling no user; the refusal of a direct switch once the kernel
// runs, and the keyed switch that is still allowed; a crystal's failure,
// the tick told in the failure's own handler and every other user only at
// the forced commit.
// Run with: ctest --preset host (or ctest --preset host -R test_clock)

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include "host/platform.hpp"
#include "host/sim_clock.hpp"
#include "host/sim_pl011.hpp"
#include "pl011/uart.hpp"
#include "util/clock.hpp"
#include "util/stream.hpp"

using namespace brio;

namespace {

using PortClock = SimPl011Clock<48'000'000>;
constexpr SimPl011Pins pins{.tx = 0, .rx = 1};
using Port = Pl011Transport<SimPl011, 0, pins, 64, 256, SimNoEngine, SimNoEngine>;

/// The kernel tick of a family whose SysTick rides the core clock: always
/// ready, told at once by a crystal's failure (`clock_tick`).
struct Tick {
    static constexpr bool clock_tick = true;
    static inline uint32_t hz = 0;
    static inline uint32_t commits = 0;
    static inline bool counting = true;
    static constexpr bool serves(uint32_t r) { return r / 1000u != 0u; }
    static ClockReady prepare(uint32_t) { return ClockReady::ready; }
    static void hold() { counting = false; }
    static void commit(uint32_t r) {
        hz = r;
        commits = commits + 1u;
        counting = true;
    }
};

/// A bus host: busy while a transfer is on its engine; its forced commit
/// ends the transfer and owes the requester clock_lost_status.
struct Host {
    static inline bool transfer = false;
    static inline bool lost = false;
    static inline uint32_t hz = 0;
    static constexpr bool serves(uint32_t) { return true; }
    static ClockReady prepare(uint32_t) { return transfer ? ClockReady::busy : ClockReady::ready; }
    static void commit(uint32_t r) { hz = r; }
    static bool fail_over(uint32_t r) {
        if (transfer) {
            transfer = false;   // recover(): the engine silenced
            lost = true;
        }
        commit(r);
        return true;
    }
};

/// A converter: busy while a conversion runs, unable to follow a rate
/// whose slowest division leaves its clock under 1 MHz.
struct Converter {
    static inline bool converting = false;
    static inline uint32_t hz = 0;
    static inline uint32_t commits = 0;
    static constexpr bool serves(uint32_t) { return true; }
    static ClockReady prepare(uint32_t r) {
        if (r < 2'000'000u) {
            return ClockReady::cannot;
        }
        return converting ? ClockReady::busy : ClockReady::ready;
    }
    static void commit(uint32_t r) {
        hz = r;
        commits = commits + 1u;
    }
};

using Clock = SimDynamicClock<SimRates<48'000'000, 24'000'000, 1'000'000, 8'000'000>, Port, Tick, Converter, Host>;

/// The one type that may make a keyed switch: the power manager's stand-in.
struct Manager {
    static RateChange switch_to(uint32_t hz) { return Clock::set(RateKey<Manager>{}, hz); }
};

void fresh() {
    SimPl011::reset_all();
    HostPlatform::reset();
    SimClockBench::reset();
    Tick::hz = 0;
    Tick::commits = 0;
    Tick::counting = true;
    Host::transfer = false;
    Host::lost = false;
    Host::hz = 0;
    Converter::converting = false;
    Converter::hz = 0;
    Converter::commits = 0;
    REQUIRE(Clock::init());
    constexpr PortClock port_clock;
    REQUIRE(Port::init(port_clock, 9600));
}

}  // namespace

TEST_CASE("the concept: the three members, serves() a constant") {
    static_assert(ClockUser<Port>);
    static_assert(ClockUser<Tick>);
    static_assert(ClockUser<Converter>);
    static_assert(clock_tick_user<Tick> && !clock_tick_user<Port> && !clock_tick_user<Converter>);
    static_assert(fail_over_user<Port> && fail_over_user<Host> && !fail_over_user<Converter>);
    static_assert(users_serve<Port, Tick, Converter>(8'000'000));
    static_assert(!users_serve<Tick>(999));
    static_assert(Clock::lists<Port> && Clock::lists<Tick> && !Clock::lists<Manager>);
    static_assert(clock_follows<Clock, Port>() && !clock_follows<Clock, Manager>());
}

TEST_CASE("a switch asks, then tells: busy moves nothing, ready moves everything") {
    fresh();
    CHECK(Clock::state() == ClockState::boot);

    // A byte in the port's FIFO: the switch is busy, and nothing moved.
    const uint32_t ibrd = SimPl011::regs<0>().UARTIBRD;
    REQUIRE(Port::write_byte(0x55));
    CHECK(Clock::set(24'000'000) == RateChange::busy);
    CHECK(Clock::hz() == 48'000'000u);
    CHECK(SimClockBench::hz == 48'000'000u);
    CHECK(SimClockBench::switches == 0u);
    CHECK(SimPl011::regs<0>().UARTIBRD == ibrd);
    CHECK(Tick::commits == 0u);
    CHECK(Converter::commits == 0u);
    CHECK(Clock::commit() == RateChange::refused);   // nothing was prepared

    // The wire takes it: done, the tree moved and every user told the rate.
    REQUIRE(SimPl011::shift<0>().has_value());
    CHECK(Clock::set(24'000'000) == RateChange::done);
    CHECK(Clock::hz() == 24'000'000u);
    CHECK(SimClockBench::hz == 24'000'000u);
    CHECK(Tick::hz == 24'000'000u);
    CHECK(Converter::hz == 24'000'000u);
    CHECK(Port::actual_baud(24'000'000) == 9600u);

    // prepare() and commit() apart, and abandon() between them.
    CHECK(Clock::prepare(8'000'000) == ClockReady::ready);
    Clock::abandon();
    CHECK(Clock::commit() == RateChange::refused);
    CHECK(Clock::hz() == 24'000'000u);
}

TEST_CASE("cannot is never hidden by busy, and a rate outside the pack is refused") {
    fresh();
    Converter::converting = true;
    REQUIRE(Port::write_byte(0xA5));
    // 1 MHz: the port and the converter both say no; cannot wins.
    CHECK(Clock::prepare(1'000'000) == ClockReady::cannot);
    CHECK(Clock::set(1'000'000) == RateChange::refused);
    // 8 MHz: both busy.
    CHECK(Clock::set(8'000'000) == RateChange::busy);
    CHECK(Clock::set(12'000'000) == RateChange::refused);   // not in the pack
    CHECK(SimClockBench::switches == 0u);
}

TEST_CASE("a failed switch goes back and tells nobody but the held tick") {
    fresh();
    SimClockBench::fail_next = true;
    CHECK(Clock::set(24'000'000) == RateChange::failed);
    CHECK(Clock::hz() == 48'000'000u);
    CHECK(SimClockBench::hz == 48'000'000u);
    CHECK(Tick::commits == 1u);          // restarted at the rate left
    CHECK(Tick::hz == 48'000'000u);
    CHECK(Tick::counting);
    CHECK(Converter::commits == 0u);
}

TEST_CASE("a switch whose return fails too lands on the fallback and tells everyone") {
    fresh();
    SimClockBench::fail_next = true;
    SimClockBench::fail_return = true;
    CHECK(Clock::set(24'000'000) == RateChange::failed);
    CHECK(Clock::hz() == 8'000'000u);
    CHECK(SimClockBench::hz == 8'000'000u);
    CHECK(Converter::hz == 8'000'000u);
    CHECK(Tick::hz == 8'000'000u);
    CHECK(Port::actual_baud(8'000'000) == 9600u);
}

TEST_CASE("the tick is held across a switch and restarted at the commit") {
    fresh();
    CHECK(Clock::prepare(24'000'000) == ClockReady::ready);
    REQUIRE(Clock::commit() == RateChange::done);
    CHECK(Tick::counting);
    CHECK(Tick::hz == 24'000'000u);
}

TEST_CASE("a crystal's failure inside a switch: its record wins") {
    fresh();
    SimClockBench::fall_inside = true;
    CHECK(Clock::set(24'000'000) == RateChange::failed);
    CHECK(Clock::state() == ClockState::failed);
    CHECK(Clock::hz() == 8'000'000u);
    CHECK(Tick::hz == 8'000'000u);
    CHECK(Tick::counting);                // the held tick runs again at the record
    CHECK(Converter::commits == 0u);
    CHECK(Clock::follow_failure() == RateChange::done);
    CHECK(Converter::hz == 8'000'000u);
}

TEST_CASE("once the kernel runs a direct switch is refused, and the keyed one is not") {
    fresh();
    Clock::run_begins();
    CHECK(Clock::state() == ClockState::running);
    CHECK(Clock::prepare(24'000'000) == ClockReady::cannot);
    CHECK(Clock::set(24'000'000) == RateChange::refused);
    CHECK(Clock::hz() == 48'000'000u);
    CHECK(Manager::switch_to(24'000'000) == RateChange::done);
    CHECK(Clock::hz() == 24'000'000u);
    CHECK(Converter::hz == 24'000'000u);
}

TEST_CASE("a crystal's failure: the tick told in the handler, the rest at the forced commit") {
    fresh();
    CHECK_FALSE(Clock::failure_isr());   // no flag: not the security system's
    SimClockBench::crystal_fails();
    REQUIRE(Clock::failure_isr());
    CHECK(Clock::state() == ClockState::failed);
    CHECK(Clock::hz() == 8'000'000u);
    CHECK(Tick::hz == 8'000'000u);
    CHECK(Tick::commits == 1u);
    CHECK(Converter::commits == 0u);      // not yet: main context's
    // Until the forced commit no switch is anyone's, keyed or not.
    CHECK(Clock::set(48'000'000) == RateChange::refused);
    CHECK(Manager::switch_to(48'000'000) == RateChange::refused);

    // A byte in flight does not hold the forced commit, and a transfer in
    // flight is ended, owed its answer: no prepare().
    REQUIRE(Port::write_byte(0x55));
    Host::transfer = true;
    REQUIRE(Clock::follow_failure() == RateChange::done);
    CHECK(Clock::state() == ClockState::boot);
    CHECK(Converter::hz == 8'000'000u);
    CHECK(Host::hz == 8'000'000u);
    CHECK(Host::lost);
    CHECK_FALSE(Host::transfer);
    CHECK(Tick::commits == 2u);           // in the handler, and again by the forced commit
    CHECK(Tick::counting);
    CHECK(Port::actual_baud(8'000'000) == 9600u);
    CHECK(Clock::follow_failure() == RateChange::refused);   // nothing left to follow
}

TEST_CASE("a user that cannot follow the fallback makes the forced commit answer failed") {
    SimPl011::reset_all();
    HostPlatform::reset();
    SimClockBench::reset();
    REQUIRE(Clock::init());
    constexpr PortClock port_clock;
    REQUIRE(Port::init(port_clock, 921'600));   // 921600 baud has no divisor at 8 MHz
    const uint32_t ibrd = SimPl011::regs<0>().UARTIBRD;
    SimClockBench::crystal_fails();
    REQUIRE(Clock::failure_isr());
    CHECK(Clock::follow_failure() == RateChange::failed);
    CHECK(SimPl011::regs<0>().UARTIBRD == ibrd);   // left as it was
}

TEST_CASE("the tail behind the transmit edge, in microseconds, rounded up") {
    CHECK(tx_tail_us(2, 9600) == 2709u);          // 26 bits at 9600: 2708.3 us
    CHECK(tx_tail_us(2, 9600, 10) == 2084u);      // 20 bits: 2083.3 us
    CHECK(tx_tail_us(3, 115200) == 339u);         // 39 bits: 338.5 us
    CHECK(tx_tail_us(33, 921600, 10) == 359u);    // 330 bits: 358.07 us
    CHECK(tx_tail_us(1, 0) == 0u);
    static_assert(tx_tail_us(9, 1'000'000, 10) == 90u);
}
