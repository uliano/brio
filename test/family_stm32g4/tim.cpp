// Timer family smoke TU: the table of the STM32G4's timers (its facts), every
// Tim<n> the header declares, its verbs and every task.
#include "stm32g4/clock.hpp"
#include "stm32g4/tim.hpp"

using namespace brio;

// Tables 267, 291 and 307: one list, a slave's own entry reserved.
static_assert(tim_internal_trigger(1, 0) == 0 && tim_internal_trigger(3, 0) == 1 && tim_internal_trigger(3, 2) == 0);
static_assert(tim_internal_trigger(15, 6) == 0 && tim_internal_trigger(2, 6) == 15);
static_assert(tim_trigger_index_for(3, 2) == static_cast<uint8_t>(TimTrigger::itr1));
static_assert(tim_trigger_index_for(3, 15) == static_cast<uint8_t>(TimTrigger::itr6));
static_assert(tim_trigger_index_for(16, 1) == 0xFF && tim_internal_trigger_is_oc1(2, 7));
static_assert(tim_internal_trigger(2, 9) == (tim_present(20) ? 20 : 0));
static_assert(tim_internal_trigger(3, 11) == 0);

static_assert(Tim<1>::channels == 6 && Tim<1>::capture_channels == 4 && Tim<1>::complementary_channels == 4);
static_assert(Tim<2>::counter_bits == 32 && Tim<3>::counter_bits == 16);
static_assert(Tim<6>::channels == 0 && !Tim<6>::has_dma_burst && Tim<6>::has_dma);
static_assert(Tim<15>::repetition_bits == 8 && Tim<1>::repetition_bits == 16 && Tim<15>::has_dtr2);
static_assert(Tim<16>::has_break && !Tim<16>::has_slave_mode);

// The vectors TIM1 shares (RM0440 table 100).
static_assert(Tim<1>::irq(TimVector::brk) == Tim<15>::irq() && Tim<1>::irq(TimVector::up) == Tim<16>::irq());
static_assert(Tim<1>::irq(TimVector::trg_com) == Tim<17>::irq());
static_assert(Tim<1>::vector_flags(TIM1_CC_IRQn) == 0x1Eu && Tim<3>::vector_flags(TIM3_IRQn) == Tim<3>::interrupt_flags);

// Table 93.
static_assert(Tim<1>::dma_compare_request(3) == 45 && Tim<3>::dma_update_request() == 65);
static_assert(Tim<15>::dma_compare_request(0) == 78 && Tim<15>::dma_compare_request(1) == 0);
static_assert(PwmChannel<TimPwm<Tim<3>, 0, 999>>);
static_assert(PwmChannel<TimPairPwm<Tim<1>, 0, 999>>);
#if defined(STM32G474xx)
static_assert(Tim<5>::counter_bits == 32 && Tim<20>::channels == 6 && Tim<20>::break_comparator_inputs == 7);
static_assert(tim_internal_trigger(20, 10) == tim_hrtim_source && tim_internal_trigger(2, 11) == tim_usb_sof_source);
#endif
#if defined(STM32G431xx)
static_assert(!tim_present(5) && !tim_present(20) && Tim<1>::break_comparator_inputs == 4);
static_assert(tim_internal_trigger(2, 10) == 0);
#endif

using Clk = Clock<ClockSource::hsi, 16'000'000>;
constexpr PinSel wave{'A', 0, PinFunction::af1};

template <uint8_t N>
void resource_verbs() {
    using T = Tim<N>;
    T::init();
    (void)T::configure({.prescaler = 1, .period = 999, .auto_reload_preload = true, .dithering = true});
    T::enable(true);
    (void)T::enabled();
    (void)T::count();
    T::set_count(0);
    (void)T::count_update_flag();
    (void)T::direction();
    (void)T::set_period(100);
    T::set_prescaler(2);
    (void)T::set_repetition(1);
    T::update();
    (void)T::trigger_event();
    (void)T::commutation_event();
    (void)T::break_event();
    (void)T::break_event(true);
    (void)T::flags();
    T::clear_flags(T::update_flag | T::index_flag);
    T::interrupts(T::update_interrupt, true);
    (void)T::isr(T::vector_flags(T::irq()));
    (void)T::dma_burst(TimBurstBase::arr, 3);
    T::dma_burst_off();
    (void)T::dmar_address();
    if constexpr (T::channels > 0u) {
        (void)T::capture_compare_event(0);
        (void)T::ccr_address(0);
        (void)T::compare(0);
        (void)T::set_compare(0, 10);
        (void)T::output_channel(0, {.mode = TimOutputMode::pwm1, .compare = 5, .complementary_enable = true});
        (void)T::output_channel(5, {.mode = TimOutputMode::pwm2});
        (void)T::output_mode(0, TimOutputMode::force_active);
        (void)T::output_mode(2, TimOutputMode::pulse_on_compare);
        (void)T::output_mode(0);
        (void)T::capture_channel(1, {.select = TimChannelSelect::indirect, .filter = 3});
        (void)T::channel_enable(0, true);
        (void)T::channel_enabled(0);
    }
    (void)T::complementary_enable(0, true);
    (void)T::group_with_channel5(5);
    (void)T::slave({.mode = TimSlaveMode::gated, .trigger = TimTrigger::itr1, .mode_preload = true});
    (void)T::slave_mode();
    (void)T::slave_trigger();
    (void)T::master(TimMasterMode::oc1ref);
    (void)T::master();
    (void)T::master2(TimMasterMode2::oc5ref);
    (void)T::index({.direction = TimIndexDirection::up, .position = 3});
    (void)T::pulse_generator(2, 10);
    (void)T::break_dead_time({.dead_time = 10, .asymmetric = true, .dead_time_falling = 20,
                              .break_bidirectional = true});
    (void)T::break_inputs({.pad = true}, false);
    (void)T::break_inputs({.comparators = 1});
    (void)T::disarm_break();
    (void)T::disarmed();
    (void)T::main_output(true);
    (void)T::main_output();
    (void)T::lock_level();
    (void)T::dead_time_code();
    (void)T::dead_time_falling_code();
    (void)T::external_trigger({.inverted = true, .prescaler = 1, .filter = 2});
    (void)T::external_trigger_select(TimEtrSource::tim2_lse);
    (void)T::external_trigger_select();
    (void)T::ocref_clear_from_etr(true);
    (void)T::input_select(0, 2);
    (void)T::input_select(0);
    (void)T::input_xor(true);
    (void)T::preload_control(true, true);
    (void)T::clock_ok();
    static_assert(T::clock_hz(Clk{}) == 16'000'000u);
    T::release();
}

void tim_verbs() {
    resource_verbs<1>();
    resource_verbs<2>();
    resource_verbs<3>();
    resource_verbs<4>();
#if defined(TIM5_BASE)
    resource_verbs<5>();
#endif
    resource_verbs<6>();
    resource_verbs<7>();
    resource_verbs<8>();
    resource_verbs<15>();
    resource_verbs<16>();
    resource_verbs<17>();
#if defined(TIM20_BASE)
    resource_verbs<20>();
#endif
    Tim<16>::hse_div32(true);
    TimPad<wave>::claim(PinSpeed::medium);
    TimPad<wave>::claim_input(PinPull::down);
    TimPad<wave>::release();
    using Lamp = TimPwm<Tim<2>, 0, 999>;
    (void)Lamp::setup(24);
    Lamp::duty(250);
    (void)Lamp::duty();
    using Pair = TimPairPwm<Tim<1>, 0, 999>;
    (void)Pair::setup(0, tim_dead_time_code(50), tim_dead_time_code(80));
    Pair::duty(100);
    (void)Pair::dead_time_ticks();
    using Meter = TimPeriodMeter<Tim<15>>;
    (void)Meter::setup();
    (void)Meter::period_ticks();
    (void)Meter::width_ticks();
    using Lse = TimIntervalMeter<Tim<3>, 0>;
    (void)Lse::setup(0, 0, TimCapturePolarity::rising, TimCapturePrescaler::every8);
    (void)Lse::interval();
    Lse::restart();
    (void)TimEventCounter<Tim<3>>::setup(tim_itr(1));
    (void)TimEventCounter<Tim<3>>::count();
    (void)TimGatedCounter<Tim<4>>::setup(tim_itr(1));
    (void)TimPeriodicTick<Tim<6>>::setup(249, 999);
    TimPeriodicTick<Tim<6>>::stop();
    using Shot = TimOnePulse<Tim<15>, 0>;
    (void)Shot::setup(249, 500, 1000);
    (void)Shot::arm(TimTrigger::ti2);
    Shot::fire();
    (void)Shot::busy();
    using Knob = TimEncoder<Tim<3>>;
    (void)Knob::setup({.mode = TimSlaveMode::encoder3, .filter = 4, .invert_b = true});
    (void)Knob::count();
    Knob::set_count(0);
    (void)Knob::reversing();
    (void)Knob::index({});
}

// How far a DMA burst reaches (RM0440 29.6.29 and 31.7.21).
static_assert(Tim<1>::max_burst == 26 && Tim<3>::max_burst == 26);
static_assert(Tim<15>::max_burst == 18 && Tim<16>::max_burst == 18);
