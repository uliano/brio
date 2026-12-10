// Host tests for the boot-record decodes the reset drivers of the five
// families with a USB device on util/usb/usb_device.hpp run at the image's
// start (stm32h5/boot_record.hpp, stm32f4/boot_record.hpp,
// rp2040/boot_record.hpp, rp2350/boot_record.hpp, ch32vx03/boot_record.hpp):
// each family's map, row by row, as its
// reset.hpp's boot_cause() comment states it. The decodes include nothing
// of their chips, so the tables here are the functions the images run.
// The rule every row obeys: cold (power_on, brown_out) only where the
// record proves the supply went away AND that this boot followed it; every
// other record warm.
// Run with: ctest --preset host (or ctest --preset host -R test_boot_cause)

#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <doctest.h>

#include "ch32vx03/boot_record.hpp"
#include "rp2040/boot_record.hpp"
#include "rp2350/boot_record.hpp"
#include "stm32f4/boot_record.hpp"
#include "stm32h5/boot_record.hpp"
#include "util/reset_cause.hpp"

using brio::BootCause;

namespace {

// The decodes are constant expressions: a row checked by the compiler.
static_assert(brio::stm32h5_boot_cause({.brownout = true, .pin = true, .sram1_kept = true}) == BootCause::power_on);
static_assert(brio::stm32f4_boot_cause({.power_on = true, .brown_out = true, .pin = true}) == BootCause::power_on);
static_assert(brio::rp2040_boot_cause({.power_on = true}) == BootCause::power_on);
static_assert(brio::rp2350_boot_cause({.brown_out = true}) == BootCause::brown_out);
static_assert(brio::ch32vx03_boot_cause({.power = true, .pin = true}) == BootCause::power_on);

// ---- the STM32H5 (RM0481 11.8.46, table 118, 10.11.4, 7.11.23) -------------

struct H5Row {
    const char* what;
    brio::Stm32h5BootRecord record;
    BootCause want;
};

// A power-on's record is BORRSTF with PINRSTF (table 118 rows 1 and 3).
constexpr brio::Stm32h5BootRecord h5_power_on{.brownout = true, .pin = true, .sram1_kept = true};

constexpr H5Row h5_rows[] = {
    {"a power-on: BORRSTF and PINRSTF, the mark lost, SRAM1 kept by a reset", h5_power_on, BootCause::power_on},
    {"the same record with the mark whole: a pin reset after the power-on",
     {.brownout = true, .pin = true, .marked = true, .sram1_kept = true}, BootCause::pin},
    {"the same record where a reset erases SRAM1: the mark says nothing, warm",
     {.brownout = true, .pin = true}, BootCause::pin},
    {"a Standby's exit after a power-on: SBF, the mark lost with every SRAM, warm",
     {.brownout = true, .pin = true, .standby = true, .sram1_kept = true}, BootCause::other},
    {"SFTRSTF beside the power-on's flags: a software reset after it",
     {.software = true, .brownout = true, .pin = true, .sram1_kept = true}, BootCause::software},
    {"IWDGRSTF or WWDGRSTF beside them: a watchdog after it",
     {.watchdog = true, .brownout = true, .pin = true, .sram1_kept = true}, BootCause::watchdog},
    {"a watchdog and a software reset both standing: the watchdog first",
     {.watchdog = true, .software = true, .pin = true}, BootCause::watchdog},
    {"LPWRRSTF: a low-power entry turned into a reset, warm",
     {.low_power = true, .brownout = true, .pin = true, .sram1_kept = true}, BootCause::other},
    {"PINRSTF alone: the pin", {.pin = true, .sram1_kept = true}, BootCause::pin},
    {"nothing standing: flags cleared by an earlier run, a start with no reset", {.sram1_kept = true},
     BootCause::other},
    {"nothing standing and SBF: a Standby's exit after the flags were cleared", {.standby = true, .sram1_kept = true},
     BootCause::other},
};

TEST_CASE("stm32h5: every row of the map, cold only for a power-on this boot followed") {
    for (const H5Row& row : h5_rows) {
        CAPTURE(row.what);
        CHECK(brio::stm32h5_boot_cause(row.record) == row.want);
    }
}

TEST_CASE("stm32h5: every record but a power-on with the mark lost where SRAM1 is kept reads warm") {
    // All 256 records: cold exactly where BORRSTF stands with no warm flag,
    // no Standby, the mark lost and SRAM1 kept by a reset.
    for (unsigned bits = 0; bits < 256u; ++bits) {
        const brio::Stm32h5BootRecord r{
            .watchdog = (bits & 1u) != 0u,
            .software = (bits & 2u) != 0u,
            .low_power = (bits & 4u) != 0u,
            .brownout = (bits & 8u) != 0u,
            .pin = (bits & 16u) != 0u,
            .standby = (bits & 32u) != 0u,
            .marked = (bits & 64u) != 0u,
            .sram1_kept = (bits & 128u) != 0u,
        };
        const bool proven = r.brownout && !r.watchdog && !r.software && !r.low_power && !r.standby && !r.marked &&
                            r.sram1_kept;
        CAPTURE(bits);
        CHECK(brio::cold(brio::stm32h5_boot_cause(r)) == proven);
    }
}

// ---- the STM32F4 (RM0383 6.1.2, 6.3.18, 5.4.2) -----------------------------

struct F4Row {
    const char* what;
    brio::Stm32f4BootRecord record;
    BootCause want;
};

// A power reset's record is RCC_CSR's reset value: PORRSTF, PINRSTF and
// BORRSTF (6.3.18).
constexpr brio::Stm32f4BootRecord f4_power_on{.power_on = true, .brown_out = true, .pin = true};

constexpr F4Row f4_rows[] = {
    {"a power-on: PORRSTF, BORRSTF and PINRSTF, the mark lost", f4_power_on, BootCause::power_on},
    {"the same record with the mark whole: a pin reset after the power-on",
     {.power_on = true, .brown_out = true, .pin = true, .marked = true}, BootCause::pin},
    {"BORRSTF and PINRSTF without PORRSTF, the mark lost: a brown-out", {.brown_out = true, .pin = true},
     BootCause::brown_out},
    {"a Standby's exit: the power-on's flags and SBF, the mark lost with the SRAM, warm",
     {.power_on = true, .brown_out = true, .pin = true, .standby = true}, BootCause::other},
    {"SFTRSTF beside the power-on's flags: a software reset after it",
     {.software = true, .power_on = true, .brown_out = true, .pin = true}, BootCause::software},
    {"IWDGRSTF or WWDGRSTF beside them: a watchdog after it",
     {.watchdog = true, .power_on = true, .brown_out = true, .pin = true}, BootCause::watchdog},
    {"LPWRRSTF: a low-power entry turned into a reset, warm",
     {.low_power = true, .power_on = true, .brown_out = true, .pin = true}, BootCause::other},
    {"PINRSTF alone: the pin", {.pin = true}, BootCause::pin},
    {"nothing standing: flags cleared by an earlier run, a start with no reset", {}, BootCause::other},
};

TEST_CASE("stm32f4: every row of the map, cold only for a supply event with the mark lost and no Standby") {
    for (const F4Row& row : f4_rows) {
        CAPTURE(row.what);
        CHECK(brio::stm32f4_boot_cause(row.record) == row.want);
    }
    for (unsigned bits = 0; bits < 256u; ++bits) {
        const brio::Stm32f4BootRecord r{
            .watchdog = (bits & 1u) != 0u,
            .software = (bits & 2u) != 0u,
            .low_power = (bits & 4u) != 0u,
            .power_on = (bits & 8u) != 0u,
            .brown_out = (bits & 16u) != 0u,
            .pin = (bits & 32u) != 0u,
            .standby = (bits & 64u) != 0u,
            .marked = (bits & 128u) != 0u,
        };
        const bool proven = (r.power_on || r.brown_out) && !r.watchdog && !r.software && !r.low_power &&
                            !r.standby && !r.marked;
        CAPTURE(bits);
        CHECK(brio::cold(brio::stm32f4_boot_cause(r)) == proven);
    }
}

// ---- the RP2040 (datasheet 2.12.7, 2.13, 4.7) -------------------------------

struct Rp2040Row {
    const char* what;
    brio::Rp2040BootRecord record;
    BootCause want;
};

constexpr Rp2040Row rp2040_rows[] = {
    {"HAD_POR, the mark lost: a power-on or a brown-out", {.power_on = true}, BootCause::power_on},
    {"HAD_POR with the mark whole: a core's own reset after it", {.power_on = true, .marked = true},
     BootCause::other},
    {"REASON.TIMER beside HAD_POR: a watchdog reboot after it", {.power_on = true, .watchdog_timer = true},
     BootCause::watchdog},
    {"REASON.FORCE beside HAD_POR: Reset::software() after it", {.power_on = true, .watchdog_force = true},
     BootCause::software},
    {"HAD_RUN: the RUN pin", {.run_pin = true}, BootCause::pin},
    {"HAD_PSM_RESTART: the rescue debug port", {.rescue = true}, BootCause::debugger},
    {"no latch at all", {}, BootCause::other},
};

TEST_CASE("rp2040: every row of the map, cold only for HAD_POR with the mark lost") {
    for (const Rp2040Row& row : rp2040_rows) {
        CAPTURE(row.what);
        CHECK(brio::rp2040_boot_cause(row.record) == row.want);
    }
    for (unsigned bits = 0; bits < 64u; ++bits) {
        const brio::Rp2040BootRecord r{
            .power_on = (bits & 1u) != 0u,
            .run_pin = (bits & 2u) != 0u,
            .rescue = (bits & 4u) != 0u,
            .watchdog_timer = (bits & 8u) != 0u,
            .watchdog_force = (bits & 16u) != 0u,
            .marked = (bits & 32u) != 0u,
        };
        const bool proven =
            r.power_on && !r.marked && !r.run_pin && !r.rescue && !r.watchdog_timer && !r.watchdog_force;
        CAPTURE(bits);
        CHECK(brio::cold(brio::rp2040_boot_cause(r)) == proven);
    }
}

// ---- the RP2350 (datasheet 6.4, 7.3, table 560, 12.9) -----------------------

struct Rp2350Row {
    const char* what;
    brio::Rp2350BootRecord record;
    BootCause want;
};

constexpr Rp2350Row rp2350_rows[] = {
    {"HAD_POR, the mark lost", {.power_on = true}, BootCause::power_on},
    {"HAD_BOR, the mark lost", {.brown_out = true}, BootCause::brown_out},
    {"HAD_POR with the mark whole: a restart after it that set no latch", {.power_on = true, .marked = true},
     BootCause::other},
    {"HAD_BOR with the mark whole", {.brown_out = true, .marked = true}, BootCause::other},
    {"REASON.TIMER beside HAD_POR", {.power_on = true, .watchdog_timer = true}, BootCause::watchdog},
    {"REASON.FORCE beside HAD_BOR", {.brown_out = true, .watchdog_force = true}, BootCause::software},
    {"HAD_RUN_LOW: the RUN pin", {.run_pin = true}, BootCause::pin},
    {"a debugger's latch", {.debugger = true}, BootCause::debugger},
    {"a HAD_WATCHDOG_* latch", {.chip_watchdog = true}, BootCause::watchdog},
    {"no latch (or HAD_SWCORE_PD, HAD_GLITCH_DETECT)", {}, BootCause::other},
};

TEST_CASE("rp2350: every row of the map, cold only for a supply latch with the mark lost") {
    for (const Rp2350Row& row : rp2350_rows) {
        CAPTURE(row.what);
        CHECK(brio::rp2350_boot_cause(row.record) == row.want);
    }
    for (unsigned bits = 0; bits < 256u; ++bits) {
        const brio::Rp2350BootRecord r{
            .power_on = (bits & 1u) != 0u,
            .brown_out = (bits & 2u) != 0u,
            .run_pin = (bits & 4u) != 0u,
            .debugger = (bits & 8u) != 0u,
            .chip_watchdog = (bits & 16u) != 0u,
            .watchdog_timer = (bits & 32u) != 0u,
            .watchdog_force = (bits & 64u) != 0u,
            .marked = (bits & 128u) != 0u,
        };
        const bool proven = (r.power_on || r.brown_out) && !r.marked && !r.watchdog_timer && !r.watchdog_force;
        CAPTURE(bits);
        CHECK(brio::cold(brio::rp2350_boot_cause(r)) == proven);
    }
}

// ---- the CH32V203 and CH32V303 (RM 3.2, 3.4.10, 2.4.2) ----------------------

struct Ch32Row {
    const char* what;
    brio::Ch32vx03BootRecord record;
    BootCause want;
};

constexpr Ch32Row ch32_rows[] = {
    {"a power-on: PORRSTF and PINRSTF (3.4.10's reset value), the mark lost", {.power = true, .pin = true},
     BootCause::power_on},
    {"the same record with the mark whole: a pin reset after the power-on, the flags not cleared",
     {.power = true, .pin = true, .marked = true}, BootCause::pin},
    {"a Standby's exit: PORRSTF with PINRSTF and SBF, the supply kept, warm",
     {.power = true, .pin = true, .standby = true}, BootCause::other},
    {"SFTRSTF beside the power-on's flags: a software reset after it", {.software = true, .power = true, .pin = true},
     BootCause::software},
    {"IWDGRSTF or WWDGRSTF beside them: a watchdog after it", {.watchdog = true, .power = true, .pin = true},
     BootCause::watchdog},
    {"LPWRRSTF: a low-power entry turned into a reset, warm", {.low_power = true, .power = true, .pin = true},
     BootCause::other},
    {"PINRSTF alone: the pin", {.pin = true}, BootCause::pin},
    {"nothing standing: flags cleared by an earlier run, a start with no reset", {}, BootCause::other},
};

TEST_CASE("ch32vx03: every row of the map, cold only for PORRSTF with the mark lost and no Standby") {
    for (const Ch32Row& row : ch32_rows) {
        CAPTURE(row.what);
        CHECK(brio::ch32vx03_boot_cause(row.record) == row.want);
    }
    for (unsigned bits = 0; bits < 128u; ++bits) {
        const brio::Ch32vx03BootRecord r{
            .watchdog = (bits & 1u) != 0u,
            .software = (bits & 2u) != 0u,
            .low_power = (bits & 4u) != 0u,
            .power = (bits & 8u) != 0u,
            .pin = (bits & 16u) != 0u,
            .standby = (bits & 32u) != 0u,
            .marked = (bits & 64u) != 0u,
        };
        const bool proven = r.power && !r.watchdog && !r.software && !r.low_power && !r.standby && !r.marked;
        CAPTURE(bits);
        CHECK(brio::cold(brio::ch32vx03_boot_cause(r)) == proven);
    }
}

}  // namespace
