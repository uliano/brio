// Reset family smoke TU: stm32g4/reset.hpp over every header of the pack -
// the two watchdogs' tables under the drivers of brio/st/ (both blocks are
// version 2), and every verb of theirs.
#include <stdint.h>

#include "stm32g4/clock.hpp"
#include "stm32g4/platform.hpp"
#include "stm32g4/reset.hpp"

using namespace brio;

static_assert(IwdgV1Chip<Stm32g4Iwdg> && Iwdg::has_window && !Iwdg::has_early_wakeup && !Iwdg::has_running);
static_assert(WwdgV1Chip<Stm32g4Wwdg> && Wwdg::irq() == WWDG_IRQn);
static_assert(iwdg_nominal_ms(IwdgPrescaler::div256, 0x0FFF) == 32768u);
static_assert(iwdg_config_valid(IwdgConfig{}) && !iwdg_config_valid(IwdgConfig{.window = 0}));
// The top rate of the family: 4096 x 128 x 64 cycles of 170 MHz.
static_assert(wwdg_timeout_us(170'000'000UL, WwdgPrescaler::div128, 0x7F) == 197'379u);
static_assert(wwdg_config_valid(WwdgConfig{}) && !wwdg_config_valid(WwdgConfig{.window = 0x3F}));

uint32_t iwdg_verbs() {
    constexpr IwdgConfig cfg{.prescaler = IwdgPrescaler::div16, .reload = 0x07CF, .window = 0x0400};
    uint32_t f = static_cast<uint32_t>(Iwdg::configure<cfg>()) ^ static_cast<uint32_t>(Iwdg::configure(cfg));
    f ^= static_cast<uint32_t>(Iwdg::arm(cfg));
    Iwdg::refresh();
    Iwdg::unlock();
    Iwdg::lock();
    Iwdg::start();
    f ^= Iwdg::status() ^ Iwdg::reload() ^ Iwdg::window() ^ Iwdg::prescaler_bits();
    f ^= static_cast<uint32_t>(Iwdg::prescaler()) ^ static_cast<uint32_t>(Iwdg::busy()) ^
         static_cast<uint32_t>(Iwdg::sync()) ^ static_cast<uint32_t>(Iwdg::debug_frozen());
    Iwdg::debug_freeze(!Iwdg::debug_freeze());
    return f ^ static_cast<uint32_t>(Iwdg::force_reset());
}

uint32_t wwdg_verbs() {
    constexpr WwdgConfig cfg{.prescaler = WwdgPrescaler::div128, .window = 0x60, .early_wakeup = true};
    Wwdg::bus_clock(true);
    uint32_t f = static_cast<uint32_t>(Wwdg::bus_clock()) ^ static_cast<uint32_t>(Wwdg::configure<cfg>()) ^
                 static_cast<uint32_t>(Wwdg::configure(cfg));
    Wwdg::start();
    Wwdg::refresh();
    f ^= Wwdg::cr() ^ Wwdg::cfr() ^ Wwdg::counter() ^ Wwdg::window() ^ static_cast<uint32_t>(Wwdg::prescaler());
    f ^= static_cast<uint32_t>(Wwdg::enabled()) ^ static_cast<uint32_t>(Wwdg::in_window()) ^
         static_cast<uint32_t>(Wwdg::early_wakeup_enabled()) ^ static_cast<uint32_t>(Wwdg::flag());
    Wwdg::clear_flag();
    f ^= static_cast<uint32_t>(Wwdg::isr()) ^ static_cast<uint32_t>(Wwdg::debug_frozen());
    Wwdg::debug_freeze(!Wwdg::debug_freeze());
    Wwdg::force_reset();
    return f;
}
