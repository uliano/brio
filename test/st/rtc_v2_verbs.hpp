// The half of the RTC's family smoke units that is the same on every
// family: the drivers of ST's real-time clock, versions 2 and 3
// (brio/st/rtc_v2.hpp), and of the TAMP block (brio/st/tamp_g0.hpp) with
// every verb instantiated, and the checks of their pure arithmetic. Each
// family's test/family_<name>/rtc.cpp includes its own RTC header, checks its
// own table and its domain, and instantiates the templates below on its Rtc
// and its Tamp, so that the family's sweep compiles every verb on every
// device header. None of this runs: a unit compiles or it does not.
#pragma once

#include <stdint.h>

#include "st/rtc_v2.hpp"
#include "st/tamp_g0.hpp"

namespace rtc_v2_test {

using namespace brio;

// ---- the prescalers and the modes (RM0481 51.3.6, 51.6.4, 51.6.5) -----------

// 51.3.6's own example: 32.768 kHz over 128 and 256 is 1 Hz, the reset pair.
static_assert(rtc_prescalers_for(32768).async == 127 && rtc_prescalers_for(32768).sync == 255);
static_assert(rtc_ck_spre_hz(rtc_prescalers_for(32768), 32768) == 1);
static_assert(rtc_ck_apre_hz(rtc_prescalers_for(32768), 32768) == 256);
static_assert(rtc_cycles_per_second(RtcPrescalers{127, 255}) == 32768);
static_assert(rtc_prescalers_for(32000).async == 127 && rtc_prescalers_for(32000).sync == 249);
static_assert(rtc_prescalers_for(1'000'000).async == 124 && rtc_prescalers_for(1'000'000).sync == 7999);
// Past 2^22 Hz no pair divides to a second: the answer is a value the 7-bit
// field cannot hold.
static_assert(rtc_prescalers_for(5'000'000).async == 0xFF);
static_assert(rtc_prescalers_for_resolution(5'000'000).async == 0xFF);
// The other split, for a stopwatch: the finest sub-second.
static_assert(rtc_prescalers_for_resolution(32768).async == 0 && rtc_prescalers_for_resolution(32768).sync == 32767);
static_assert(rtc_prescalers_for_resolution(33000).sync + 1 >= 1000);
static_assert(rtc_prescalers_valid(RtcPrescalers{}));
static_assert(!rtc_prescalers_valid(RtcPrescalers{.async = 128}));
static_assert(!rtc_prescalers_valid(RtcPrescalers{.sync = 0x8000}));
static_assert(rtc_setup_valid(RtcSetup{}));
static_assert(!rtc_setup_valid(RtcSetup{.prescalers = {.async = 128}}));
static_assert(!rtc_setup_valid(RtcSetup{.mode = RtcMode::mixed, .bcdu = 8}));
static_assert(rtc_setup_exact(RtcSetup{}, 32768) && !rtc_setup_exact(RtcSetup{}, 32000));

// Binary and mixed modes: the second is 2^(8 + BCDU) ck_apre ticks.
inline constexpr RtcSetup low_power = rtc_binary_setup_for(32768);
inline constexpr RtcSetup fine = rtc_binary_setup_for(32768, RtcMode::binary, true);
static_assert(low_power.mode == RtcMode::mixed && low_power.prescalers.async == 127 && low_power.bcdu == 0);
static_assert(fine.mode == RtcMode::binary && fine.prescalers.async == 0 && fine.bcdu == 7);
static_assert(rtc_ticks_per_second(fine) == 32768 && rtc_ck_spre_hz(fine, 32768) == 1);
static_assert(rtc_setup_exact(low_power, 32768) && rtc_setup_exact(fine, 32768));
static_assert(rtc_binary_setup_for(32000).prescalers.async == 124);   // 32000 / 125 = 256
static_assert(rtc_binary_setup_for(30000).prescalers.async == 0xFF);
static_assert(rtc_ticks_per_second(RtcSetup{}) == 256);

// 51.3.12's ratio of the two clocks, seven.
static_assert(rtc_shadow_read_allowed(100'000'000, 32768));
static_assert(!rtc_shadow_read_allowed(100'000, 32768));

// 51.6.3's fraction, at both ends of the counter and past PREDIV_S.
static_assert(rtc_subsecond_ms(255, 255) == 0 && rtc_subsecond_ms(0, 255) == 996);
static_assert(rtc_subsecond_ms(128, 255) == 496 && rtc_subsecond_ms(300, 255) == 0);

// ---- the calendar (51.6.1, 51.6.2) ------------------------------------------

static_assert(rtc_to_bcd(0) == 0x00 && rtc_to_bcd(10) == 0x10 && rtc_to_bcd(59) == 0x59 && rtc_to_bcd(99) == 0x99);
static_assert(rtc_from_bcd(0x23) == 23 && rtc_from_bcd(rtc_to_bcd(99)) == 99);
static_assert(rtc_days_in_month(1, 24) == 31 && rtc_days_in_month(4, 24) == 30);
static_assert(rtc_days_in_month(2, 24) == 29 && rtc_days_in_month(2, 25) == 28);
static_assert(rtc_days_in_month(2, 0) == 29);   // one century: 00 is a leap year
static_assert(rtc_days_in_month(0, 24) == 0 && rtc_days_in_month(13, 24) == 0);
static_assert(rtc_datetime_valid(RtcDateTime{}) && rtc_datetime_valid({.day = 29, .month = 2, .year = 24}));
static_assert(!rtc_datetime_valid({.day = 29, .month = 2, .year = 25}));
static_assert(!rtc_datetime_valid({.hour = 24}) && !rtc_datetime_valid({.weekday = 0}));   // 0: forbidden
inline constexpr RtcDateTime sample{13, 45, 7, 29, 2, 24, 4};
static_assert(rtc_time_register(sample) == 0x00134507u && rtc_date_register(sample) == 0x00248229u);
static_assert(rtc_decode(rtc_time_register(sample), rtc_date_register(sample)).hour == 13);
static_assert(rtc_decode(rtc_time_register(sample), rtc_date_register(sample)).second == 7);
static_assert(rtc_decode(rtc_time_register(sample), rtc_date_register(sample)).day == 29);
static_assert(rtc_decode(rtc_time_register(sample), rtc_date_register(sample)).weekday == 4);
static_assert(rtc_decode(rtc_time_register(sample), rtc_date_register(sample)).year == 24);
// RTC_DR's domain-reset value: Monday 1 January 00.
static_assert(rtc_decode(0, 0x2101u).day == 1 && rtc_decode(0, 0x2101u).month == 1 &&
              rtc_decode(0, 0x2101u).weekday == 1);

// ---- the alarms (51.6.16 to 51.6.19) ----------------------------------------

static_assert(rtc_alarm_valid(RtcAlarm{}));
static_assert(rtc_alarm_valid(RtcAlarm{.subsecond_mask = 63}) && !rtc_alarm_valid(RtcAlarm{.subsecond_mask = 64}));
static_assert(!rtc_alarm_valid(RtcAlarm{.second = 60, .mask_seconds = false}));
static_assert(rtc_alarm_valid(RtcAlarm{.day = 7, .weekday_select = true, .mask_date = false}));
static_assert(!rtc_alarm_valid(RtcAlarm{.day = 8, .weekday_select = true, .mask_date = false}));
static_assert(!rtc_alarm_valid(RtcAlarm{.subsecond = 0x8000}, RtcMode::bcd));
static_assert(rtc_alarm_valid(RtcAlarm{.subsecond = 0x8000}, RtcMode::mixed));
static_assert(!rtc_alarm_valid(RtcAlarm{.reload_counter = true}, RtcMode::bcd));
static_assert(!rtc_alarm_valid(RtcAlarm{.reload_counter = true}, RtcMode::mixed));
static_assert(rtc_alarm_valid(RtcAlarm{.reload_counter = true}, RtcMode::binary));
static_assert(!rtc_alarm_valid(RtcAlarm{.mask_seconds = false}, RtcMode::binary));
// Every calendar field masked: the four mask bits, and the first of the month.
static_assert(rtc_alarm_register(RtcAlarm{}) == 0x81808080u);
static_assert(rtc_alarm_subsecond_register(RtcAlarm{.subsecond_mask = 8, .subsecond = 128}) == 0x08000080u);
static_assert(rtc_alarm_subsecond_register(RtcAlarm{.reload_counter = true}) == 0x80000000u);

// ---- the wake-up timer (51.6.6) ---------------------------------------------

static_assert(rtc_wakeup_divider(RtcWakeupClock::div16) == 16 && rtc_wakeup_divider(RtcWakeupClock::ck_spre) == 0);
static_assert(rtc_wakeup_valid(RtcWakeupClock::div16, 0xFFFF) && !rtc_wakeup_valid(RtcWakeupClock::div16, 0x10000));
static_assert(!rtc_wakeup_valid(RtcWakeupClock::div2, 0) && rtc_wakeup_valid(RtcWakeupClock::div4, 0));
static_assert(rtc_wakeup_valid(RtcWakeupClock::div16, 204, 102));
static_assert(!rtc_wakeup_valid(RtcWakeupClock::div16, 204, 205));   // WUTOCLR <= WUT
static_assert(rtc_wakeup_clock_hz(RtcWakeupClock::div16, 32768, RtcSetup{}) == 2048);
static_assert(rtc_wakeup_clock_hz(RtcWakeupClock::ck_spre, 32768, RtcSetup{}) == 1);
static_assert(rtc_wakeup_clock_hz(RtcWakeupClock::ck_spre, 32768, fine) == 1);
static_assert(rtc_wakeup_period(RtcWakeupClock::ck_spre_high, 0) == 0x10001u);

// ---- the calibrations (51.3.16, RM0383 17.3.10) -----------------------------

static_assert(rtc_calibration_valid(RtcCalibration{}) && !rtc_calibration_valid({.minus = 0x200}));
static_assert(!rtc_calibration_valid({.minus = 3, .window = RtcCalibrationWindow::seconds8}));
static_assert(rtc_calibration_valid({.minus = 4, .window = RtcCalibrationWindow::seconds8}));
static_assert(!rtc_calibration_valid({.minus = 1, .window = RtcCalibrationWindow::seconds16}));
// The chapter's range, +488.5 and -487.1 ppm: 2^20 over 2^20 - 512, and over
// 2^20 + 511.
static_assert(rtc_calibration_ppb({.plus = true}) == 488'519 && rtc_calibration_ppb({.minus = 511}) == -487'090);
static_assert(rtc_calibration_ppb({.minus = 256}) == -244'081 && rtc_calibration_ppb({}) == 0);
static_assert(rtc_coarse_calibration_valid({false, 31}) && !rtc_coarse_calibration_valid({false, 32}));
static_assert(rtc_coarse_calibration_ppb({false, 31}) == 126'139);
static_assert(rtc_coarse_calibration_ppb({true, 31}) == -63'085);

// ---- the outputs and the tampers' sampling ----------------------------------

static_assert(rtc_calibration_output_hz(false, RtcPrescalers{}, 32768) == 512);
static_assert(rtc_calibration_output_hz(true, RtcPrescalers{}, 32768) == 1);
static_assert(tamper_sampling_divider(TamperSampling::div32768) == 32768);
static_assert(tamper_sampling_divider(TamperSampling::div2048) == 2048);
static_assert(tamper_sampling_hz(TamperSampling::div256, 32768) == 128);

// ---- the clock's verbs ------------------------------------------------------

template <typename Rtc>
void clock_verbs() {
    using Flag = typename Rtc::Flag;

    static_assert(Rtc::alarm_valid(RtcAlarm{.subsecond_mask = 15}));
    static_assert(Rtc::alarm_valid(RtcAlarm{.subsecond_mask = 16}) == Rtc::has_binary_mode);
    static_assert(Rtc::elapsed_ms(3'599'000, 1'000) == 2000 && Rtc::elapsed_ms(1000, 2000) == 1000);

    Rtc::unlock();
    Rtc::lock();
    (void)Rtc::cr();
    (void)Rtc::prer();
    (void)Rtc::wutr();
    (void)Rtc::calr();
    (void)Rtc::alarm_register(RtcAlarmId::a);
    (void)Rtc::alarm_subsecond_register(RtcAlarmId::b);
    (void)Rtc::calendar_set();
    (void)Rtc::in_init();
    (void)Rtc::synchronized();
    (void)Rtc::shift_pending();
    (void)Rtc::recalibration_pending();
    (void)Rtc::bypass_shadow();
    Rtc::bypass_shadow(true);
    (void)(Rtc::mode() == RtcMode::bcd);
    (void)Rtc::enter_init();
    (void)Rtc::set_prescalers(RtcPrescalers{});
    (void)Rtc::template set_prescalers<RtcPrescalers{0, 32767}>();
    (void)Rtc::set_calendar(sample);
    (void)Rtc::exit_init();
    Rtc::exit_init_raw();
    (void)Rtc::wait_sync();
    (void)Rtc::prescalers();
    (void)Rtc::setup();
    (void)Rtc::init(RtcPrescalers{}, sample);
    (void)Rtc::init(RtcSetup{}, sample);
    (void)Rtc::template init<RtcSetup{}>(sample);
    (void)Rtc::template init<RtcSetup{}, sample>();
    (void)Rtc::reference_clock(false);
    (void)Rtc::reference_clock();

    RtcReading r{};
    (void)Rtc::read(r);
    (void)Rtc::subsecond();
    (void)Rtc::time_of_hour_ms();
    (void)Rtc::shift(true, 100);
    Rtc::shift_hour(true);
    Rtc::daylight_flag(true);
    (void)Rtc::daylight_flag();

    (void)Rtc::set_alarm(RtcAlarmId::a, RtcAlarm{.second = 30, .mask_seconds = false});
    (void)Rtc::template set_alarm<RtcAlarm{.subsecond_mask = 6}>(RtcAlarmId::b, false);
    (void)Rtc::alarm_enabled(RtcAlarmId::a);
    (void)Rtc::alarm_enable_bit(RtcAlarmId::b);
    (void)Rtc::alarm_interrupt_bit(RtcAlarmId::b);
    (void)Rtc::alarm_flag(RtcAlarmId::b);
    Rtc::clear_alarm(RtcAlarmId::a);
    (void)Rtc::set_wakeup(RtcWakeupClock::div16, 204);
    (void)Rtc::template set_wakeup<RtcWakeupClock::ck_spre_high, 0>(false);
    (void)Rtc::wakeup_enabled();
    (void)Rtc::wakeup_write_allowed();
    Rtc::clear_wakeup();

    (void)Rtc::calibrate(RtcCalibration{.plus = true});
    (void)Rtc::template calibrate<RtcCalibration{.minus = 256}>();
    (void)Rtc::calibration();
    Rtc::calr_unprotected(0);

    (void)Rtc::timestamp_enable(true, true);
    (void)Rtc::timestamp_enabled();
    Rtc::timestamp_interrupt(true);
    Rtc::timestamp_on_tamper(true);
    (void)Rtc::timestamp_on_tamper();
    (void)Rtc::timestamp();
    (void)Rtc::calibration_output(true, RtcCalibOutput::hz1);
    (void)Rtc::calibration_output();
    (void)Rtc::alarm_output();

    (void)Rtc::status();
    (void)Rtc::masked_status();
    (void)Rtc::flag(Flag::wakeup);
    Rtc::clear_flags(Flag::all);
    Rtc::wake_line_open();
    (void)Rtc::wake_line_is_open(Rtc::wakeup_exti_line);
    (void)Rtc::alarm_irq();
    (void)Rtc::wakeup_irq();
    (void)Rtc::tamper_stamp_irq();
    (void)Rtc::debug_freeze();
    Rtc::debug_freeze(false);

    if constexpr (Rtc::split_flags) {
        (void)Rtc::icsr();
        Rtc::timestamp_internal(true);
        (void)Rtc::timestamp_internal();
        Rtc::alarm_output(RtcOutput::wakeup, true, true, true, true);
        (void)Rtc::output2(true);
    }
    if constexpr (Rtc::one_vector) {
        (void)Rtc::irq();
        (void)Rtc::isr();
    } else {
        (void)Rtc::alarm_isr();
        (void)Rtc::wakeup_isr();
    }
    if constexpr (Rtc::has_binary_mode) {
        (void)Rtc::alarm_binary_register(RtcAlarmId::a);
        (void)Rtc::bcdu();
        (void)Rtc::set_mode(RtcMode::mixed, 7);
        (void)Rtc::init(fine);
        (void)Rtc::template init<low_power, sample>();
        Rtc::ssr_underflow_interrupt(true);
        (void)Rtc::set_wakeup(RtcWakeupClock::div16, 204, true, 102);
    }
}

/// What version 2 has beside: the coarse calibration, the tampers and the
/// backup registers.
template <typename Rtc>
void version_2_verbs() {
    static_assert(Rtc::tamper_input_valid(TamperInput{1}) && !Rtc::tamper_input_valid(TamperInput{0}));
    static_assert(!Rtc::tamper_input_valid(TamperInput{.index = 1, .erase_backups = false}));
    static_assert(Rtc::tamper_input_valid(TamperInput{2}) == (Rtc::tamper_inputs >= 2u));
    static_assert(Rtc::tamper_flag(1) == Rtc::Flag::tamper1 && Rtc::tamper_flag(3) == 0u);

    (void)Rtc::isr();
    (void)Rtc::calibr();
    (void)Rtc::tafcr();
    (void)Rtc::enabled_mask();
    (void)Rtc::coarse_calibrate(true, RtcCoarseCalibration{true, 7});
    (void)Rtc::coarse_calibrate(false);
    (void)Rtc::coarse_calibration_enabled();
    (void)Rtc::coarse_calibration();
    Rtc::alarm_output(RtcOutput::wakeup, true, true);
    (void)Rtc::timestamp_pad(true);
    (void)Rtc::tamper_pad(false);
    (void)Rtc::tamper_armed(1);
    (void)Rtc::any_tamper_armed();
    (void)Rtc::tamper_config(TamperConfig{TamperFilter::samples4, TamperSampling::div1024,
                                          TamperPrecharge::cycles8, false});
    (void)Rtc::tamper_filter();
    (void)Rtc::tamper_arm(TamperInput{1, TamperTrigger::high_level_or_falling_edge});
    (void)Rtc::tamper_disarm(1);
    Rtc::tamper_interrupt(true);
    (void)Rtc::tamper_interrupt();
    (void)Rtc::backup(0);
    (void)Rtc::backup(0, 0x5A5Au);
    (void)Rtc::template backup<Rtc::backup_count - 1u>();
    Rtc::template backup<0>(0x1234u);
    (void)Rtc::tamper_stamp_isr();
}

// ---- the tamper block's verbs -----------------------------------------------

template <typename Tamp>
void tamper_verbs() {
    using Flag = typename Tamp::Flag;
    static_assert(Flag::input(0) == 0u && Flag::internal_source(0) == 0u && Flag::internal_source(17) == 0u);

    (void)Tamp::backup(3);
    (void)Tamp::backup(3, 0x12345678u);
    (void)Tamp::template backup<Tamp::backup_count - 1u>();
    Tamp::template backup<0>(0xCAFEu);
    (void)Tamp::config1();
    (void)Tamp::config2();
    (void)Tamp::filter();
    (void)Tamp::interrupts();
    (void)Tamp::status();
    (void)Tamp::masked_status();
    (void)Tamp::any_armed();
    (void)Tamp::any_internal_armed();
    (void)Tamp::erase_source_armed();
    (void)Tamp::flag(Flag::external);
    Tamp::clear_flags(Flag::all);
    (void)Tamp::filter_config({.filter = TamperFilter::samples8,
                               .sampling = TamperSampling::div256,
                               .precharge = TamperPrecharge::cycles8,
                               .pullup = false});
    (void)Tamp::filter_mode();
    (void)Tamp::armed(1);
    (void)Tamp::internal_armed(5);
    (void)Tamp::internal_tamper(5, true, true);
    (void)Tamp::template internal_tamper<5>(false);
    (void)Tamp::irq();
    Tamp::wake_line_open();
    if constexpr (Tamp::input_count > 0u) {
        (void)Tamp::arm({.index = 1,
                         .trigger = TamperTrigger::high_level_or_falling_edge,
                         .erase_backups = false,
                         .interrupt = true});
        (void)Tamp::disarm(1);
    }
    if constexpr (Tamp::shared_latched_line) {
        (void)Tamp::tamper_stamp_isr();
    } else {
        (void)Tamp::isr();
    }
    if constexpr (Tamp::has_potential_mode) {
        (void)Tamp::config3();
        (void)Tamp::internal_tamper(5, true, true, true);
        Tamp::block(false);
        (void)Tamp::blocked();
        Tamp::erase();
        Tamp::backup_sram_protected(false);
        (void)Tamp::backup_sram_protected();
        (void)Tamp::counter();
        Tamp::counter_increment();
    }
}

} // namespace rtc_v2_test
