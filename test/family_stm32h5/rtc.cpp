// RTC family smoke TU: the backup domain, the calendar in its three modes,
// both alarms, the wake-up timer, the smooth calibration, the shift, the
// timestamp, the outputs, TAMP's backup registers and internal tampers,
// and the backup SRAM (stm32h5/rtc.hpp). Every STM32H5 header declares ONE
// RTC, ONE TAMP with 32 backup registers and a backup SRAM, so what this
// TU proves is that the file compiles against each of the twelve, that the
// constexpr arithmetic agrees with RM0481's own numbers, that the facts the
// reserve derives from the header hold, and that every verb instantiates.
#include <type_traits>

#include "stm32h5/clock.hpp"
#include "stm32h5/rtc.hpp"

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
static_assert(Rtc::irq() == RTC_IRQn && Tamp::irq() == TAMP_IRQn);
static_assert(Rtc::exti_line == 17 && Tamp::exti_line == 19);

// ES0565 2.2.14's step 3: reset() waits for the SRAM2 erase, one AHB clock
// a word (RM0481 6.3.4), and its bound in polls covers every word of the
// part's SRAM2 at one clock a poll, twice over.
static_assert(RtcDomain::sram2_erase_spins >= 2u * (SRAM2_SIZE / 4u));
static_assert(std::is_same_v<decltype(RtcDomain::reset()), bool>);
static_assert(std::is_same_v<decltype(RtcDomain::reset_raw()), bool>);

// ---- the prescalers and the modes (51.3.6, 51.6.4, 51.6.5) ------------------

// 51.3.6's own example: 32.768 kHz -> 128 x 256 -> 1 Hz, the reset pair.
static_assert(rtc_prescalers_for(32768).async == 127 && rtc_prescalers_for(32768).sync == 255);
static_assert(rtc_ck_spre_hz(rtc_prescalers_for(32768), 32768) == 1);
static_assert(rtc_ck_apre_hz(rtc_prescalers_for(32768), 32768) == 256);
// 51.3.11: the finest resolution, PREDIV_S 0x7FFF, 30.52 us.
static_assert(rtc_prescalers_for_resolution(32768).async == 0);
static_assert(rtc_prescalers_for_resolution(32768).sync == 0x7FFF);
// An LSI-like 32 kHz has an exact pair too, a 5 MHz RTCCLK none (51.3.6's
// "maximum input frequency of around 4 MHz": 2^22 at most).
static_assert(rtc_prescalers_for(32000).async == 127 && rtc_prescalers_for(32000).sync == 249);
static_assert(rtc_prescalers_for(5'000'000).async == 0xFF);
static_assert(rtc_setup_valid(RtcSetup{}));
static_assert(!rtc_setup_valid(RtcSetup{.prescalers = {.async = 128}}));
static_assert(!rtc_setup_valid(RtcSetup{.prescalers = {.sync = 0x8000}}));
static_assert(!rtc_setup_valid(RtcSetup{.mode = RtcMode::mixed, .bcdu = 8}));
static_assert(rtc_setup_exact(RtcSetup{}, 32768));
static_assert(!rtc_setup_exact(RtcSetup{}, 32000));

// Binary and mixed modes: the second is 2^(8 + BCDU) ck_apre ticks.
constexpr RtcSetup low_power = rtc_binary_setup_for(32768);
constexpr RtcSetup fine = rtc_binary_setup_for(32768, RtcMode::binary, true);
static_assert(low_power.mode == RtcMode::mixed && low_power.prescalers.async == 127 && low_power.bcdu == 0);
static_assert(fine.mode == RtcMode::binary && fine.prescalers.async == 0 && fine.bcdu == 7);
static_assert(rtc_ticks_per_second(fine) == 32768 && rtc_ck_spre_hz(fine, 32768) == 1);
static_assert(rtc_setup_exact(low_power, 32768) && rtc_setup_exact(fine, 32768));
static_assert(rtc_binary_setup_for(32000).prescalers.async == 124);   // 32000 / 125 = 256
static_assert(rtc_binary_setup_for(30000).prescalers.async == 0xFF);
static_assert(rtc_ticks_per_second(RtcSetup{}) == 256);

// The HSE as RTCCLK: under 1 MHz and exact (11.8.5's caution).
static_assert(rtc_hse_divider_for(8'000'000) == 10);
static_assert(rtc_hse_divider_for(25'000'000) == 32);
static_assert(rtc_hse_divider_for(100'000'000) == 0);
static_assert(rtc_prescalers_for(800'000).async != 0xFF);

// 51.3.12's two ratios.
static_assert(rtc_shadow_read_allowed(250'000'000, 32768));
static_assert(!rtc_shadow_read_allowed(4'000'000, 800'000));

// 51.6.3's fraction, at both ends of the counter.
static_assert(rtc_subsecond_ms(255, 255) == 0);
static_assert(rtc_subsecond_ms(0, 255) == 996);
static_assert(rtc_subsecond_ms(300, 255) == 0);

// ---- the calendar (51.6.1, 51.6.2) ------------------------------------------

static_assert(rtc_to_bcd(59) == 0x59 && rtc_from_bcd(0x59) == 59);
static_assert(rtc_from_bcd(rtc_to_bcd(99)) == 99);
static_assert(rtc_days_in_month(2, 24) == 29 && rtc_days_in_month(2, 25) == 28);
static_assert(rtc_days_in_month(2, 0) == 29);   // one century: 00 is a leap year
static_assert(rtc_days_in_month(13, 24) == 0);
static_assert(rtc_datetime_valid(RtcDateTime{}));
static_assert(rtc_datetime_valid({.day = 29, .month = 2, .year = 24}));
static_assert(!rtc_datetime_valid({.day = 29, .month = 2, .year = 25}));
static_assert(!rtc_datetime_valid({.hour = 24}));
static_assert(!rtc_datetime_valid({.weekday = 0}));   // 51.6.2: forbidden
// The domain-reset value of RTC_DR, 0x00002101: Monday 1 January 00.
static_assert(rtc_decode(0, 0x2101u).day == 1 && rtc_decode(0, 0x2101u).month == 1 &&
              rtc_decode(0, 0x2101u).weekday == 1);
constexpr RtcDateTime sample{.hour = 23, .minute = 59, .second = 58, .day = 29, .month = 2, .year = 24,
                             .weekday = 4};
static_assert(rtc_decode(rtc_time_register(sample), rtc_date_register(sample)).hour == 23);
static_assert(rtc_decode(rtc_time_register(sample), rtc_date_register(sample)).second == 58);
static_assert(rtc_decode(rtc_time_register(sample), rtc_date_register(sample)).day == 29);
static_assert(rtc_decode(rtc_time_register(sample), rtc_date_register(sample)).weekday == 4);
static_assert(rtc_decode(rtc_time_register(sample), rtc_date_register(sample)).year == 24);

// ---- the alarms (51.6.16 .. 51.6.19) ----------------------------------------

static_assert(rtc_alarm_valid(RtcAlarm{}));
static_assert(rtc_alarm_valid(RtcAlarm{.subsecond_mask = 63}));
static_assert(!rtc_alarm_valid(RtcAlarm{.subsecond_mask = 64}));
static_assert(!rtc_alarm_valid(RtcAlarm{.second = 60, .mask_seconds = false}));
static_assert(!rtc_alarm_valid(RtcAlarm{.day = 8, .weekday_select = true, .mask_date = false}));
// Mode-dependent: SS 15 bits and no SSCLR in BCD, no SSCLR in mixed, every
// calendar field masked in binary.
static_assert(!rtc_alarm_valid(RtcAlarm{.subsecond = 0x8000}, RtcMode::bcd));
static_assert(rtc_alarm_valid(RtcAlarm{.subsecond = 0x8000}, RtcMode::mixed));
static_assert(!rtc_alarm_valid(RtcAlarm{.reload_counter = true}, RtcMode::bcd));
static_assert(!rtc_alarm_valid(RtcAlarm{.reload_counter = true}, RtcMode::mixed));
static_assert(rtc_alarm_valid(RtcAlarm{.reload_counter = true}, RtcMode::binary));
static_assert(!rtc_alarm_valid(RtcAlarm{.mask_seconds = false}, RtcMode::binary));
static_assert((rtc_alarm_register(RtcAlarm{}) &
               (RTC_ALRMAR_MSK1 | RTC_ALRMAR_MSK2 | RTC_ALRMAR_MSK3 | RTC_ALRMAR_MSK4)) ==
              (RTC_ALRMAR_MSK1 | RTC_ALRMAR_MSK2 | RTC_ALRMAR_MSK3 | RTC_ALRMAR_MSK4));
static_assert(rtc_alarm_subsecond_register(RtcAlarm{.subsecond_mask = 8, .subsecond = 128}) ==
              ((8u << RTC_ALRMASSR_MASKSS_Pos) | 128u));
static_assert((rtc_alarm_subsecond_register(RtcAlarm{.reload_counter = true}) & RTC_ALRMASSR_SSCLR) != 0);

// ---- the wake-up timer (51.6.6) ---------------------------------------------

static_assert(rtc_wakeup_divider(RtcWakeupClock::div16) == 16);
static_assert(rtc_wakeup_divider(RtcWakeupClock::ck_spre) == 0);
static_assert(rtc_wakeup_valid(RtcWakeupClock::div16, 0xFFFF));
static_assert(!rtc_wakeup_valid(RtcWakeupClock::div16, 0x10000));
static_assert(!rtc_wakeup_valid(RtcWakeupClock::div2, 0));     // 51.6.6: forbidden
static_assert(rtc_wakeup_valid(RtcWakeupClock::div4, 0));
static_assert(rtc_wakeup_valid(RtcWakeupClock::div16, 204, 102));
static_assert(!rtc_wakeup_valid(RtcWakeupClock::div16, 204, 205));   // WUTOCLR <= WUT
static_assert(rtc_wakeup_clock_hz(RtcWakeupClock::div16, 32768, RtcSetup{}) == 2048);
static_assert(rtc_wakeup_clock_hz(RtcWakeupClock::ck_spre, 32768, RtcSetup{}) == 1);
static_assert(rtc_wakeup_clock_hz(RtcWakeupClock::ck_spre, 32768, fine) == 1);
static_assert(rtc_wakeup_period(RtcWakeupClock::ck_spre_high, 0) == 0x10001u);

// ---- smooth calibration (51.3.16, 51.6.11) ----------------------------------

static_assert(rtc_calibration_valid(RtcCalibration{}));
static_assert(!rtc_calibration_valid({.minus = 0x200}));
static_assert(!rtc_calibration_valid({.minus = 3, .window = RtcCalibrationWindow::seconds8}));
static_assert(rtc_calibration_valid({.minus = 4, .window = RtcCalibrationWindow::seconds8}));
static_assert(!rtc_calibration_valid({.minus = 1, .window = RtcCalibrationWindow::seconds16}));
// 51.3.16's range: +488.5 and -487.1 ppm; CALM 256 is -244.1 ppm.
static_assert(rtc_calibration_ppb({.plus = true}) == 488'519);
static_assert(rtc_calibration_ppb({.minus = 511}) == -487'090);
static_assert(rtc_calibration_ppb({.minus = 256}) == -244'081);
static_assert(rtc_calibration_ppb({}) == 0);

// ---- the outputs (51.3.18) --------------------------------------------------

static_assert(rtc_calibration_output_hz(false, RtcPrescalers{}, 32768) == 512);
static_assert(rtc_calibration_output_hz(true, RtcPrescalers{}, 32768) == 1);

// ---- the verbs --------------------------------------------------------------

void rtc_verbs() {
    // The domain, and the LSE's verbs in the clock's Rcc.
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

    // Initialization and the modes.
    Rtc::unlock();
    Rtc::lock();
    (void)Rtc::cr();
    (void)Rtc::icsr();
    (void)Rtc::prer();
    (void)Rtc::wutr();
    (void)Rtc::calr();
    (void)Rtc::status();
    (void)Rtc::masked_status();
    (void)Rtc::alarm_register(RtcAlarmId::a);
    (void)Rtc::alarm_subsecond_register(RtcAlarmId::b);
    (void)Rtc::alarm_binary_register(RtcAlarmId::a);
    (void)Rtc::calendar_set();
    (void)Rtc::in_init();
    (void)Rtc::synchronized();
    (void)Rtc::shift_pending();
    (void)Rtc::recalibration_pending();
    (void)Rtc::bypass_shadow();
    (void)(Rtc::mode() == RtcMode::bcd);
    (void)Rtc::bcdu();
    (void)Rtc::enter_init();
    (void)Rtc::set_prescalers(RtcPrescalers{});
    (void)Rtc::set_mode(RtcMode::mixed, 7);
    (void)Rtc::set_calendar(sample);
    (void)Rtc::reference_clock(false);
    (void)Rtc::reference_clock();
    (void)Rtc::exit_init();
    (void)Rtc::wait_sync();
    (void)Rtc::prescalers();
    (void)Rtc::setup();
    (void)Rtc::init(RtcSetup{}, sample);
    (void)Rtc::init(fine);
    (void)Rtc::init<RtcSetup{}>(sample);
    (void)Rtc::init<low_power, sample>();
    Rtc::bypass_shadow(true);

    // Reading, the shift, daylight saving.
    RtcReading r{};
    (void)Rtc::read(r);
    (void)Rtc::subsecond();
    (void)Rtc::shift(true, 100);
    Rtc::shift_hour(true);
    Rtc::daylight_flag(true);
    (void)Rtc::daylight_flag();

    // The alarms and the wake-up timer.
    constexpr RtcAlarm every_250ms{.subsecond_mask = 6};
    (void)Rtc::set_alarm(RtcAlarmId::a, RtcAlarm{.subsecond_mask = 8, .subsecond = 128});
    (void)Rtc::set_alarm<every_250ms>(RtcAlarmId::b, false);
    (void)Rtc::alarm_enabled(RtcAlarmId::a);
    Rtc::clear_alarm(RtcAlarmId::a);
    Rtc::ssr_underflow_interrupt(true);
    (void)Rtc::set_wakeup(RtcWakeupClock::div16, 204, true, 102);
    (void)Rtc::set_wakeup<RtcWakeupClock::ck_spre, 0>();
    (void)Rtc::wakeup_enabled();
    (void)Rtc::wakeup_write_allowed();
    Rtc::clear_wakeup();

    // Calibration, timestamp, outputs, flags, debug.
    (void)Rtc::calibrate(RtcCalibration{.plus = true, .window = RtcCalibrationWindow::seconds8});
    (void)Rtc::calibrate<RtcCalibration{.minus = 256, .window = RtcCalibrationWindow::seconds8}>();
    Rtc::calr_unprotected(0);
    (void)Rtc::calibration();
    (void)Rtc::timestamp_enable(true, true);
    (void)Rtc::timestamp_enabled();
    Rtc::timestamp_interrupt(true);
    Rtc::timestamp_on_tamper(true);
    (void)Rtc::timestamp_on_tamper();
    Rtc::timestamp_internal(true);
    (void)Rtc::timestamp_internal();
    (void)Rtc::timestamp();
    Rtc::alarm_output(RtcAlarmOutput::wakeup, true, true, true, true);
    (void)Rtc::calibration_output(true, true);
    (void)Rtc::calibration_output();
    (void)Rtc::output2(true, true);
    (void)Rtc::flag(RtcFlag::wakeup);
    Rtc::clear_flags(RtcFlag::all);
    (void)Rtc::isr();
    Rtc::debug_freeze(true);
    (void)Rtc::debug_freeze();

    // TAMP.
    (void)Tamp::backup(3);
    (void)Tamp::backup(3, 0x12345678u);
    (void)Tamp::backup<31>();
    Tamp::backup<0>(0xCAFEu);
    (void)Tamp::config1();
    (void)Tamp::config2();
    (void)Tamp::config3();
    (void)Tamp::interrupts();
    (void)Tamp::status();
    (void)Tamp::masked_status();
    (void)Tamp::any_armed();
    (void)Tamp::any_internal_armed();
    (void)Tamp::erase_source_armed();
    Tamp::clear_flags(TampFlag::all);
    (void)Tamp::flag(internal_tamper_flag(5));
    (void)Tamp::internal_armed(5);
    (void)Tamp::internal_tamper(5, true, true, true);
    (void)Tamp::internal_tamper<5>(false);
    Tamp::block(false);
    (void)Tamp::blocked();
    Tamp::erase();
    Tamp::backup_sram_protected(false);
    (void)Tamp::backup_sram_protected();
    (void)Tamp::counter();
    Tamp::counter_increment();
    (void)Tamp::isr();

    // The backup SRAM.
    BackupSram::clock(true);
    (void)BackupSram::clock();
    (void)BackupSram::retention(true);
    (void)BackupSram::retained();
    (void)BackupSram::word(0, 0xA5A5A5A5u);
    (void)BackupSram::word(0);
    (void)BackupSram::data();
}
