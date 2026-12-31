// RTC family smoke TU: the STM32F4's table for ST's real-time clock
// (stm32f4/rtc.hpp), checked, the driver's every verb
// (test/st/rtc_v2_verbs.hpp) instantiated over it, and the family's own backup
// domain. The table's two facts that no header states - the backup registers
// counted off RTC_TypeDef, the pads keyed on the part class - are held here
// against the driver on every header of the pack.
#include <stdint.h>

#include "stm32f4/rtc.hpp"

#include "../st/rtc_v2_verbs.hpp"

using namespace brio;

// ---- the reserve's own facts --------------------------------------------------

static_assert(RtcV2Chip<Stm32f4Rtc> && !TampG0Chip<Stm32f4Rtc>);
static_assert(!Rtc::one_vector && !Rtc::split_flags && !Rtc::has_binary_mode);
static_assert(rtc_backup_registers() == 20);   // 80 bytes on every header of the pack
static_assert(Rtc::backup_count == rtc_backup_registers());
static_assert(Rtc::tamper_inputs >= 1 && Rtc::tamper_inputs <= 2);
static_assert(Rtc::has_second_pad == rtc_pad_facts().has_af2);
static_assert(!rtc_pad_facts().known || rtc_pad_facts().tamper_inputs >= 1);
static_assert(rtc_af1_port == 'C' && rtc_af1_pin == 13);
static_assert(Rtc::alarm_exti_line == 17 && Rtc::tamper_stamp_exti_line == 21 &&
              Rtc::wakeup_exti_line == 22);

// The second tamper's flag is present exactly where the second input is.
static_assert((RtcFlag::tamper2 != 0u) == (rtc_pad_facts().tamper_inputs >= 2u));
static_assert((RtcFlag::all & RtcFlag::tamper1) != 0u);

// ---- the HSE branch -----------------------------------------------------------

static_assert(rtc_hse_divider_for(25'000'000) == 25);   // the 25 MHz crystal reaches 1 MHz
static_assert(rtc_hse_divider_for(8'000'000) == 8);
static_assert(rtc_hse_divider_for(1'000'000) == 0);     // /1 is "no clock"
static_assert(rtc_hse_divider_for(32'000'000) == 0);    // past the 5-bit field
static_assert(rtc_hse_divider_for(12'288'000) == 0);    // not a whole megahertz

// ---- the verbs --------------------------------------------------------------

void domain_verbs() {
    RtcDomain::pwr_bus_clock(true);
    (void)RtcDomain::pwr_bus_clock();
    (void)RtcDomain::unlock(true);
    (void)RtcDomain::unlocked();
    (void)RtcDomain::bdcr();
    RtcDomain::reset();
    RtcDomain::lse_enable(true);
    (void)RtcDomain::lse_enabled();
    (void)RtcDomain::lse_ready();
    (void)RtcDomain::lse_wait_ready();
    (void)RtcDomain::lse_wait_ready(1000);
    (void)RtcDomain::lse_bypass(true);
    (void)RtcDomain::lse_bypass();
    (void)RtcDomain::has_lse_mode();
    (void)RtcDomain::lse_mode(LseMode::high_drive);
    (void)RtcDomain::lse_mode();
    Rcc::lsi_enable(true);
    (void)Rcc::lsi_enabled();
    (void)Rcc::lsi_ready();
    (void)Rcc::lsi_wait_ready();
    (void)RtcDomain::hse_divider(25);
    (void)RtcDomain::hse_divider();
    (void)RtcDomain::selected();
    (void)RtcDomain::select(RtcClockSource::lse);
    RtcDomain::enable(true);
    (void)RtcDomain::enabled();
    (void)RtcDomain::open(RtcClockSource::lsi);
    (void)RtcDomain::open(RtcClockSource::hse_divided, true);
}

void driver_verbs() {
    static_assert(tamper_input_valid(TamperInput{1}) && !tamper_input_valid(TamperInput{0}));
    rtc_v2_test::clock_verbs<Rtc>();
    rtc_v2_test::version_2_verbs<Rtc>();
}

// The three ISR bodies, as an app binds them.
extern "C" void RTC_Alarm_IRQHandler() { (void)brio::Rtc::alarm_isr(); }
extern "C" void RTC_WKUP_IRQHandler() { (void)brio::Rtc::wakeup_isr(); }
extern "C" void TAMP_STAMP_IRQHandler() { (void)brio::Rtc::tamper_stamp_isr(); }
