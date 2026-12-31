// Watchdog family smoke TU: the family's table of the two blocks under
// ST's two drivers - what this version has and has not, the arithmetic at
// this family's rates, and every verb. Both blocks are on every part.
#include "ch32x035/pfic.hpp"
#include "ch32x035/watchdog.hpp"

using namespace brio;

// ---- the independent watchdog (RM ch. 5), on the HSI / 1024 --------------------
static_assert(!Iwdg::has_window && !Iwdg::has_early_wakeup && !Iwdg::has_running);
static_assert(iwdg_clock_hz == 46'875);
static_assert(iwdg_nominal_ms(IwdgPrescaler::div32, 1464, iwdg_clock_hz) == 1000);
static_assert(iwdg_nominal_ms(IwdgPrescaler::div4, 0x0FFF, iwdg_clock_hz) == 349);
static_assert(iwdg_nominal_ms(IwdgPrescaler::div256, 0x0FFF, iwdg_clock_hz) == 22369);
static_assert(!iwdg_config_valid(IwdgConfig{.reload = 0x1000}));

// ---- the window watchdog (RM ch. 6), on HCLK -------------------------------------
static_assert(Wwdg::irq() == Irq::wwdg);
static_assert(wwdg_timeout_us(48'000'000, WwdgPrescaler::div1, 0x7F) == 5461);
static_assert(wwdg_timeout_us(48'000'000, WwdgPrescaler::div8, 0x7F) == 43690);
static_assert(!wwdg_config_valid(WwdgConfig{.window = 0x3F}));

// The freeze bits are read and never written on this family.
template <typename W>
concept WritesFreeze = requires { W::debug_freeze(true); };
static_assert(!WritesFreeze<Iwdg> && !WritesFreeze<Wwdg>);

void exercise_iwdg() {
    (void)Iwdg::configure({.prescaler = IwdgPrescaler::div64, .reload = 2000});
    (void)Iwdg::configure<IwdgConfig{.prescaler = IwdgPrescaler::div16, .reload = 100}>();
    (void)Iwdg::arm({.prescaler = IwdgPrescaler::div32, .reload = 249});
    Iwdg::unlock();
    Iwdg::lock();
    Iwdg::refresh();
    Iwdg::start();
    (void)Iwdg::status();
    (void)Iwdg::busy();
    (void)Iwdg::sync();
    (void)Iwdg::prescaler();
    (void)Iwdg::prescaler_bits();
    (void)Iwdg::reload();
    (void)Iwdg::debug_freeze();
    (void)Iwdg::force_reset();
}

void exercise_wwdg() {
    Wwdg::bus_clock(true);
    (void)Wwdg::bus_clock();
    Wwdg::reset_block();
    (void)Wwdg::configure({.prescaler = WwdgPrescaler::div4, .window = 0x5F, .early_wakeup = true});
    (void)Wwdg::configure<WwdgConfig{.window = 0x60}>();
    Wwdg::start(0x7F);
    Wwdg::refresh();
    Wwdg::refresh(0x70);
    (void)Wwdg::cr();
    (void)Wwdg::cfr();
    (void)Wwdg::enabled();
    (void)Wwdg::counter();
    (void)Wwdg::prescaler();
    (void)Wwdg::window();
    (void)Wwdg::early_wakeup_enabled();
    (void)Wwdg::in_window();
    (void)Wwdg::flag();
    Wwdg::clear_flag();
    (void)Wwdg::debug_freeze();
    Wwdg::force_reset();
}

/// The one vector either block has, as an application binds it: a
/// handler with a single step to refresh before the reset.
BRIO_CH32_VECTOR(wwdg_handler) {
    if (Wwdg::isr()) {
        Wwdg::refresh();
    }
}
