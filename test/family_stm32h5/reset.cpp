// Reset family smoke TU: stm32h5/reset.hpp over every header of the pack -
// the reset flags, the two watchdogs' tables under the drivers of brio/st/
// (the IWDG version 3, the WWDG version 2), every verb of theirs, the fault
// switches and the two ways out across a reset.
#include <stdint.h>

#include "kernel/panic.hpp"
#include "stm32h5/platform.hpp"
#include "stm32h5/reset.hpp"

using namespace brio;

static_assert(IwdgV1Chip<Stm32h5Iwdg> && Iwdg::has_window && Iwdg::has_early_wakeup && Iwdg::has_running);
static_assert(WwdgV1Chip<Stm32h5Wwdg>);
static_assert(Iwdg::irq() == IWDG_IRQn && Wwdg::irq() == WWDG_IRQn);
static_assert(iwdg_divider(IwdgPrescaler::div1024) == 1024u);
static_assert(iwdg_nominal_ms(IwdgPrescaler::div4, 0x0FFF) == 512u);          // 16384 / 32 kHz
static_assert(iwdg_nominal_ms(IwdgPrescaler::div1024, 0x0FFF) == 131072u);    // the longest
static_assert(iwdg_config_valid(IwdgConfig{}));
static_assert(iwdg_config_valid(IwdgConfig{.reload = 0x800, .window = 0x400, .early_wakeup = 0x100}));
static_assert(!iwdg_config_valid(IwdgConfig{.window = 1}));
static_assert(!iwdg_config_valid(IwdgConfig{.reload = 1}));
static_assert(!iwdg_config_valid(IwdgConfig{.early_wakeup = 1}));
static_assert(!iwdg_config_valid(IwdgConfig{.reload = 0x100, .early_wakeup = 0x101}));
static_assert(Reset::pin_only(ResetFlag::pin));
static_assert(!Reset::pin_only(ResetFlag::pin | ResetFlag::software));
static_assert(Reset::power_on(ResetFlag::pin | ResetFlag::brownout));
static_assert(wwdg_timeout_us(250'000'000u, WwdgPrescaler::div128, 0x7F) == 134217u);
static_assert(wwdg_timeout_us(1'500'000u, WwdgPrescaler::div1, 0x7F) == 0u);   // not whole megahertz: refused

extern "C" void exercise_reset() {
    volatile uint32_t f = Reset::flags() ^ Reset::take_flags();
    Reset::clear_flags();
    (void)Iwdg::configure<IwdgConfig{.prescaler = IwdgPrescaler::div16, .reload = 0x07CF}>();
    (void)Iwdg::arm(IwdgConfig{});
    Iwdg::refresh();
    f = f ^ static_cast<uint32_t>(Iwdg::running()) ^ Iwdg::status() ^ Iwdg::reload() ^
        Iwdg::window() ^ Iwdg::early_wakeup() ^ static_cast<uint32_t>(Iwdg::prescaler());
    f = f ^ Iwdg::window() ^ static_cast<uint32_t>(Iwdg::busy()) ^ static_cast<uint32_t>(Iwdg::debug_frozen());
    Iwdg::unlock();
    Iwdg::lock();
    (void)Iwdg::isr();
    Iwdg::debug_freeze(Iwdg::debug_freeze());
    Wwdg::bus_clock(true);
    (void)Wwdg::configure<WwdgConfig{.prescaler = WwdgPrescaler::div8, .window = 0x5F}>();
    Wwdg::refresh();
    Wwdg::start(0x7F);
    (void)Wwdg::isr();
    Wwdg::debug_freeze(Wwdg::debug_freeze());
    f = f ^ Wwdg::counter() ^ Wwdg::cr() ^ Wwdg::cfr() ^ Wwdg::window() ^ static_cast<uint32_t>(Wwdg::prescaler()) ^
        static_cast<uint32_t>(Wwdg::enabled()) ^ static_cast<uint32_t>(Wwdg::in_window()) ^
        static_cast<uint32_t>(Wwdg::early_wakeup_enabled()) ^ static_cast<uint32_t>(Wwdg::bus_clock());
    Faults::enable(true, true, true);
    Faults::divide_by_zero_trap(true);
    Faults::unaligned_trap(false);
    const FaultRecord r = Faults::take();
    f = f ^ r.cfsr;
    if (f == 0u) {
        (void)Iwdg::force_reset();
        Wwdg::force_reset();
    }
}

extern "C" void HardFault_Handler() { hard_fault_reset<Stm32h5Platform<>>(); }
[[noreturn]] void exercise_reporter() { panic<Stm32h5Platform<>, ResetReporter>(PanicCode::kernel_fault); }
