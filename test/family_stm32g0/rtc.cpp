// RTC family smoke TU: the STM32G0's table for ST's real-time clock and its
// TAMP block (stm32g0/rtc.hpp), checked, the drivers' every verb
// (test/st/rtc_v2_verbs.hpp) instantiated over it, and the family's own RTC
// domain. Every part carries ONE RTC, ONE TAMP with five backup registers and
// one shared vector; the inputs are two or three.
#include <type_traits>

#include "stm32g0/rtc.hpp"

#include "../st/rtc_v2_verbs.hpp"

using namespace brio;

// ---- the table --------------------------------------------------------------

static_assert(RtcV2Chip<Stm32g0Rtc> && TampG0Chip<Stm32g0Rtc>);
static_assert(Rtc::one_vector && !Rtc::has_binary_mode && !Tamp::shared_latched_line);
static_assert(Rtc::irq() == RTC_TAMP_IRQn && Tamp::irq() == RTC_TAMP_IRQn);
static_assert(Rtc::exti_line == 19 && Tamp::exti_line == 21);
static_assert(Tamp::backup_count == 5);
static_assert(Tamp::input_count >= 2 && Tamp::input_count <= 3);
// ITAMP3..ITAMP6 and no others (31.6.1), by the header's own bits.
static_assert(TampFlag::internal == (TAMP_CR1_ITAMP3E | TAMP_CR1_ITAMP4E | TAMP_CR1_ITAMP5E | TAMP_CR1_ITAMP6E));
static_assert(internal_tamper_flag(2) == 0u && internal_tamper_flag(3) == TAMP_CR1_ITAMP3E);
static_assert(internal_tamper_flag(6) == TAMP_CR1_ITAMP6E && internal_tamper_flag(7) == 0u);
static_assert(tamper_flag(0) == 0u && tamper_flag(1) == TampFlag::tamper1);
static_assert(tamper_input_valid({.index = 1}, TamperFilter::edge) && !tamper_input_valid({.index = 4}, TamperFilter::edge));
static_assert(Rtc::wakeup_tim16_ti1_code == 3);
static_assert(std::is_same_v<RtcFlag, Rtc::Flag> && std::is_same_v<TampFlag, Tamp::Flag>);

// ---- the verbs --------------------------------------------------------------

void domain_verbs() {
    RtcDomain::pwr_bus_clock(true);
    (void)RtcDomain::pwr_bus_clock();
    RtcDomain::apb_clock(true);
    (void)RtcDomain::apb_clock();
    RtcDomain::unlock(true);
    (void)RtcDomain::unlocked();
    (void)RtcDomain::bdcr();
    RtcDomain::lse_enable(true);
    (void)RtcDomain::lse_enabled();
    (void)RtcDomain::lse_ready();
    (void)RtcDomain::lse_wait_ready(10);
    (void)RtcDomain::lse_drive(LseDrive::medium_low);
    (void)RtcDomain::lse_drive();
    (void)RtcDomain::lse_bypass(false);
    (void)RtcDomain::lse_bypass();
    (void)RtcDomain::lse_css(true);
    (void)RtcDomain::lse_css();
    (void)RtcDomain::lse_css_failed();
    (void)RtcDomain::select(RtcClockSource::lsi);
    (void)RtcDomain::selected();
    RtcDomain::enable(true);
    (void)RtcDomain::enabled();
    RtcDomain::lsco(false);
    (void)RtcDomain::lsco();
    (void)RtcDomain::open(RtcClockSource::lsi, false);
    static_assert(RtcDomain::css_exti_line == 31);
    static_assert(RtcDomain::lse_tim16_ti1_code == 2);
    if (false) {
        RtcDomain::reset();   // wipes the domain: named, not called
    }
}

void driver_verbs() {
    rtc_v2_test::clock_verbs<Rtc>();
    rtc_v2_test::tamper_verbs<Tamp>();
}
