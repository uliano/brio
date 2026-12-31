// RTC family smoke TU: the STM32G4's table for ST's real-time clock and its
// TAMP block (stm32g4/rtc.hpp), checked, the drivers' every verb
// (test/st/rtc_v2_verbs.hpp) instantiated over it, and the family's own RTC
// domain. Every part carries ONE RTC with three vectors and ONE TAMP on the
// timestamp's; the backup registers are 16 or 32.
#include "stm32g4/rtc.hpp"

#include "../st/rtc_v2_verbs.hpp"

using namespace brio;

// ---- the table --------------------------------------------------------------

static_assert(RtcV2Chip<Stm32g4Rtc> && TampG0Chip<Stm32g4Rtc>);
static_assert(!Rtc::one_vector && !Rtc::has_binary_mode && Tamp::shared_latched_line);
// Table 101 for the lines, table 100 for the vectors.
static_assert(Rtc::alarm_exti_line == 17 && Rtc::wakeup_exti_line == 20 && Rtc::tamper_stamp_exti_line == 19);
static_assert(Rtc::alarm_irq() == RTC_Alarm_IRQn && Rtc::wakeup_irq() == RTC_WKUP_IRQn);
static_assert(Rtc::tamper_stamp_irq() == RTC_TAMP_LSECSS_IRQn && Tamp::irq() == RTC_TAMP_LSECSS_IRQn);
static_assert(Tamp::backup_count == 16 || Tamp::backup_count == 32);
#if defined(STM32G474xx)
static_assert(Tamp::backup_count == 32);
#endif
static_assert(internal_tamper_flag(2) == 0u && internal_tamper_flag(3) == TAMP_CR1_ITAMP3E);
static_assert(internal_tamper_flag(6) == TAMP_CR1_ITAMP6E && internal_tamper_flag(7) == 0u);
static_assert(tamper_flag(3) == TAMP_CR1_TAMP3E && tamper_flag(4) == 0u);
static_assert(tamper_input_valid({.index = 3}, TamperFilter::edge) && !tamper_input_valid({.index = 4}, TamperFilter::edge));

// ---- the verbs --------------------------------------------------------------

void domain_verbs() {
    RtcDomain::apb_clock(true);
    (void)RtcDomain::apb_clock();
    RtcDomain::unlock(true);
    (void)RtcDomain::unlocked();
    (void)RtcDomain::bdcr();
    RtcDomain::reset();
    (void)RtcDomain::select(RtcClockSource::lse);
    (void)(RtcDomain::selected() == RtcClockSource::none);
    RtcDomain::enable(true);
    (void)RtcDomain::enabled();
    (void)RtcDomain::open(RtcClockSource::lse, true);
}

void driver_verbs() {
    rtc_v2_test::clock_verbs<Rtc>();
    rtc_v2_test::tamper_verbs<Tamp>();
}
