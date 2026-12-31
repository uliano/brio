// RTC family smoke TU: the STM32H5's table for ST's real-time clock and its
// TAMP block (stm32h5/rtc.hpp), checked, the drivers' every verb
// (test/st/rtc_v2_verbs.hpp) instantiated over it, and what is this
// family's own: the backup domain and the backup SRAM. Every STM32H5 header
// declares ONE RTC, ONE TAMP with 32 backup registers and a backup SRAM.
#include <type_traits>

#include "stm32h5/clock.hpp"
#include "stm32h5/rtc.hpp"

#include "../st/rtc_v2_verbs.hpp"

using namespace brio;

// ---- the reserve (52.7.19, 6.3.1, 52.7.1, table 157) ------------------------

static_assert(tamp_backup_registers() == 32);
static_assert(Tamp::backup_count == 32);
static_assert(BackupSram::bytes == 2048 || BackupSram::bytes == 4096);
#if defined(STM32H562xx) || defined(STM32H563xx) || defined(STM32H573xx)
static_assert(BackupSram::bytes == 4096 && BackupSram::words == 1024);
#endif
// ITAMP1..9, 11, 12, 13, 15 and no others (52.7.1).
static_assert(internal_tamper_flag(1) == TAMP_CR1_ITAMP1E);
static_assert(internal_tamper_flag(5) == TAMP_CR1_ITAMP5E);
static_assert(internal_tamper_flag(15) == TAMP_CR1_ITAMP15E);
static_assert(internal_tamper_flag(10) == 0 && internal_tamper_flag(14) == 0 && internal_tamper_flag(16) == 0);
static_assert(internal_tamper_flag(0) == 0 && internal_tamper_flag(17) == 0);
static_assert(TampFlag::internal == 0x5DFF0000u);
static_assert(RtcV2Chip<Stm32h5Rtc> && TampG0Chip<Stm32h5Rtc>);
static_assert(Rtc::one_vector && Rtc::has_binary_mode && !Tamp::shared_latched_line);
static_assert(Rtc::irq() == RTC_IRQn && Tamp::irq() == TAMP_IRQn);
static_assert(Rtc::exti_line == 17 && Tamp::exti_line == 19);
// The copies of the calendar are doubted by ES0621 2.12.2 and ES0683 2.10.2.
#if defined(STM32H523xx) || defined(STM32H533xx) || defined(STM32H543xx) || defined(STM32H553xx)
static_assert(!Stm32h5Rtc::rtc_shadow_sound);
#else
static_assert(Stm32h5Rtc::rtc_shadow_sound);
#endif

// ES0565 2.2.14's step 3: reset() waits for the SRAM2 erase, one AHB clock
// a word (RM0481 6.3.4), and its bound in polls covers every word of the
// part's SRAM2 at one clock a poll, twice over.
static_assert(RtcDomain::sram2_erase_spins >= 2u * (SRAM2_SIZE / 4u));
static_assert(std::is_same_v<decltype(RtcDomain::reset()), bool>);
static_assert(std::is_same_v<decltype(RtcDomain::reset_raw()), bool>);

// The HSE as RTCCLK: under 1 MHz and exact (11.8.5's caution).
static_assert(rtc_hse_divider_for(8'000'000) == 10);
static_assert(rtc_hse_divider_for(25'000'000) == 32);
static_assert(rtc_hse_divider_for(100'000'000) == 0);
static_assert(rtc_prescalers_for(800'000).async != 0xFF);

// ---- the verbs --------------------------------------------------------------

void domain_verbs() {
    (void)Rcc::lse_enable(LseDrive::medium_high);
    (void)Rcc::lse_enable_bypass();
    (void)Rcc::lse_ready();
    (void)Rcc::lse_enabled();
    (void)Rcc::lse_drive_code();
    (void)(Rcc::lse_mode() == LseMode::crystal);
    (void)Rcc::rtc_hse_divider(10);
    (void)Rcc::rtc_hse_divider();
    Rcc::lse_disable();
    RtcDomain::apb_clock(true);
    (void)RtcDomain::apb_clock();
    RtcDomain::unlock(true);
    (void)RtcDomain::unlocked();
    (void)RtcDomain::bdcr();
    (void)RtcDomain::reset();
    (void)RtcDomain::reset_raw();
    (void)RtcDomain::sram2_erasing();
    (void)RtcDomain::lse_wait_ready();
    (void)RtcDomain::lsi_wait_ready(100);
    (void)RtcDomain::lse_css(true);
    (void)RtcDomain::lse_css();
    (void)RtcDomain::lse_css_failed();
    (void)RtcDomain::select(RtcClockSource::lse);
    (void)(RtcDomain::selected() == RtcClockSource::lse);
    RtcDomain::enable(true);
    (void)RtcDomain::enabled();
    RtcDomain::lsco(true, true);
    (void)RtcDomain::lsco();
    (void)RtcDomain::open(RtcClockSource::lse, true);
}

void driver_verbs() {
    rtc_v2_test::clock_verbs<Rtc>();
    rtc_v2_test::tamper_verbs<Tamp>();
    (void)Rtc::output2(true, true);
    static_assert(std::is_same_v<RtcFlag, Rtc::Flag> && std::is_same_v<TampFlag, Tamp::Flag>);
}

void backup_sram_verbs() {
    BackupSram::clock(true);
    (void)BackupSram::clock();
    (void)BackupSram::retention(true);
    (void)BackupSram::retained();
    (void)BackupSram::word(0, 0xA5A5A5A5u);
    (void)BackupSram::word(0);
    (void)BackupSram::data();
}
