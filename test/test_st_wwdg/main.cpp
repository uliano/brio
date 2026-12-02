// Host tests for ST's window watchdog driver (brio/st_wwdg/wwdg.hpp) over a
// block that is not a chip (brio/host/sim_st_wwdg.hpp). What is judged
// here is what a bench cannot see cheaply: the exact WORD each verb stores
// - T6 forced on every refresh, WDGA only where the verb means it, the
// rc_w0 flag cleared by a zero - and that the driver compiles and runs with
// no silicon and no family header under it.
// Run with: ctest --preset host (or ctest --preset host -R test_st_wwdg)

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include <stdint.h>

#include "host/sim_st_wwdg.hpp"
#include "st_wwdg/wwdg.hpp"

using namespace brio;

namespace {
using W = StWwdg<SimStWwdg>;
using Sim = SimStWwdg;
}  // namespace

static_assert(StWwdgChip<SimStWwdg>);

TEST_CASE("the vocabulary: steps, time-outs and the window predicate") {
    CHECK(wwdg_step_cycles(WwdgPrescaler::div1) == 4096u);
    CHECK(wwdg_step_cycles(WwdgPrescaler::div128) == 524288u);
    // Both manuals' worked example: 48 MHz, WDGTB 3, T[5:0] = 63 -> 43.69 ms.
    CHECK(wwdg_timeout_us(48'000'000u, WwdgPrescaler::div8, 0x7F) == 43690u);
    CHECK(wwdg_timeout_us(48'000'000u, WwdgPrescaler::div8, 0x3F) == 0u);   // T6 clear: no time
    CHECK(wwdg_timeout_us(500'000u, WwdgPrescaler::div8, 0x7F) == 0u);      // below 1 MHz: refused
    CHECK(wwdg_timeout_us(1'500'000u, WwdgPrescaler::div1, 0x7F) == 0u);   // not whole megahertz: refused
    CHECK(wwdg_timeout_us(250'000'000u, WwdgPrescaler::div128, 0x7F) == 134217u);   // the H5's rate
    CHECK(wwdg_config_valid(WwdgConfig{}));
    CHECK(wwdg_config_valid(WwdgConfig{.window = 0x40}));
    CHECK_FALSE(wwdg_config_valid(WwdgConfig{.window = 0x3F}));
    CHECK_FALSE(wwdg_config_valid(WwdgConfig{.window = 0x80}));
}

TEST_CASE("configure stores the CFR word and refuses an unservable window") {
    Sim::reset_all();
    W::bus_clock(true);
    CHECK(Sim::gate);
    CHECK(W::bus_clock());
    REQUIRE(W::configure(WwdgConfig{.prescaler = WwdgPrescaler::div8, .window = 0x5A,
                                    .early_wakeup = true}));
    CHECK(Sim::block.CFR == ((3u << 11) | (1u << 9) | 0x5Au));
    CHECK(W::prescaler() == WwdgPrescaler::div8);
    CHECK(W::window() == 0x5Au);
    CHECK(W::early_wakeup_enabled());
    const uint32_t before = Sim::block.CFR;
    CHECK_FALSE(W::configure(WwdgConfig{.window = 0x3F}));
    CHECK(Sim::block.CFR == before);   // nothing written
    CHECK(W::configure<WwdgConfig{.prescaler = WwdgPrescaler::div128, .window = 0x7F}>());
    CHECK(Sim::block.CFR == ((7u << 11) | 0x7Fu));
}

TEST_CASE("refresh forces T6 and never sets WDGA; start sets it; force_reset clears T6") {
    Sim::reset_all();
    W::refresh(0x05);   // a value below 0x40 cannot be reached through refresh
    CHECK(Sim::block.CR == (0x05u | 0x40u));
    CHECK_FALSE(W::enabled());
    W::refresh();
    CHECK(Sim::block.CR == 0x7Fu);
    W::start(0x70);
    CHECK(Sim::block.CR == (0x80u | 0x70u));
    CHECK(W::enabled());
    CHECK(W::counter() == 0x70u);
    W::force_reset();
    CHECK(Sim::block.CR == 0x80u);   // WDGA with T6 clear: the deliberate reset
}

TEST_CASE("the early flag: rc_w0, the ISR body clears it with a zero and reports it") {
    Sim::reset_all();
    CHECK_FALSE(W::isr());
    Sim::block.SR = 1u;   // EWIF raised at 0x40
    CHECK(W::flag());
    CHECK(W::isr());
    CHECK(Sim::block.SR == 0u);
    CHECK_FALSE(W::flag());
    Sim::block.SR = 1u;
    W::clear_flag();
    CHECK(Sim::block.SR == 0u);
}

TEST_CASE("the family's debug freeze bit is the family's") {
    Sim::reset_all();
    W::debug_freeze(true);
    CHECK(Sim::frozen);
    CHECK(W::debug_freeze());
    W::debug_freeze(false);
    CHECK_FALSE(W::debug_freeze());
    CHECK(W::irq() == 0);
}
