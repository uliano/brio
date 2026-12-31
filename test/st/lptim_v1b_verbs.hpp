// Every verb of ST's LPTIM version 1b and of its tasks, instantiated over a
// family's table: the family units test/family_stm32g0/lptim.cpp and
// test/family_stm32g4/lptim.cpp include their family's lptim.hpp first and
// call these. Instantiation only: no main(), no hardware.

#pragma once

#include <stdint.h>

#include "util/pwm_channel.hpp"

namespace lptim_v1b_verbs {

using namespace brio;

// ---- the resource -----------------------------------------------------------
template <uint8_t n>
void exercise_resource() {
    using L = Lptim<n>;
    static_assert(L::instance == n);
    static_assert(L::exti_line == lptim_exti_line(n));
    (void)L::irq();
    (void)&L::regs();

    L::bus_clock(true);
    (void)L::bus_clock();
    L::kernel_clock(LptimClock::lse);
    (void)L::kernel_clock();
    (void)L::kernel_clock_running();
    L::reset();
    L::disable();
    L::init();

    (void)L::configure(LptimConfig{});
    (void)L::template configure<LptimConfig{.prescaler = LptimPrescaler::div16}>();
    (void)L::interrupts(LptimFlag::arrm, true);
    (void)L::interrupts();
    (void)L::config_valid(LptimConfig{});

    L::enable();
    (void)L::enabled();
    (void)L::start_continuous();
    (void)L::start_single();

    (void)L::set_cmp(100);
    (void)L::cmp();
    (void)L::set_arr(200);
    (void)L::arr();
    (void)L::cmp_ok();
    (void)L::arr_ok();
    (void)L::wait_cmp_ok(4);
    (void)L::wait_arr_ok(4);

    (void)L::count();
    (void)L::count_raw();
    (void)L::reset_count();
    (void)L::count_reset_pending();
    (void)L::reset_on_read(true);
    (void)L::reset_on_read();

    (void)L::status();
    (void)L::clear_flags(LptimFlag::cmpm);
    L::clear_flags_raw(LptimFlag::arrm);
    (void)L::isr();

    (void)L::wake_line(true);
    (void)L::wake_line();
    (void)L::pending_wake();
    if constexpr (requires { L::debug_freeze(true); }) {
        L::debug_freeze(true);
        (void)L::debug_freeze();
    }
    L::release();
}

// ---- the tasks -------------------------------------------------------------
template <uint8_t n>
void exercise_tasks() {
    using L = Lptim<n>;

    using Pwm = LptimPwm<L, 999>;
    static_assert(PwmChannel<Pwm>, "what a program writes over PwmChannel runs on it");
    static_assert(Pwm::max == 999);
    (void)Pwm::setup(LptimPrescaler::div8, true);
    Pwm::duty(250);
    (void)Pwm::duty();

    using Tick = LptimPeriodicTick<L>;
    static_assert(Tick::flag == LptimFlag::arrm);
    (void)Tick::setup(LptimPrescaler::div32, 1023);
    (void)Tick::set_period(511);
    Tick::stop();

    using Counter = LptimCounter<L>;
    (void)Counter::setup(LptimPrescaler::div1);
    (void)Counter::count32();
    (void)Counter::count();
    (void)Counter::laps();
    (void)Counter::isr();

    using Pulses = LptimPulseCounter<L>;
    static_assert(Pulses::documented_lost_edges == 5, "26.4.12's own number");
    (void)Pulses::setup_external(LptimClockPolarity::falling);
    (void)Pulses::setup_sampled(LptimClockPolarity::both);
    (void)Pulses::count32();
    (void)Pulses::count();
    (void)Pulses::isr();

    using Timeout = LptimTimeout<L>;
    static_assert(Timeout::flag == LptimFlag::cmpm);
    (void)Timeout::setup(LptimTrigger::rtc_alarm_a, LptimTriggerEdge::rising, 1000);
    (void)Timeout::expired();
    (void)Timeout::isr();
    Timeout::stop();
}

// Where the instance has encoder mode.
template <uint8_t n>
void exercise_encoder() {
    using Enc = LptimEncoder<Lptim<n>>;
    (void)Enc::setup(4095, LptimClockPolarity::both, LptimInput1::pad, LptimInput2::pad, true);
    (void)Enc::position();
    (void)Enc::went_up();
    (void)Enc::went_down();
    (void)Enc::isr();
    Enc::stop();
}

} // namespace lptim_v1b_verbs
