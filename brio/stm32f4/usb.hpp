/*
 * usb.hpp (stm32f4)
 *
 * The STM32F4's USB OTG cores in device mode at full speed (RM0383 ch. 22,
 * RM0090 ch. 34 and 35, RM0390 ch. 31, RM0386 ch. 35). The block is version
 * 1 of ST's USB OTG and its driver is brio/st/otg_v1.hpp: read its opening
 * comment for the smallest use, the contexts and every rule of calling.
 * This file states what the STM32F4 decides around a core and gives the
 * driver the names a program uses:
 *
 *   UsbFs   the OTG_FS, on PA11 (DM) and PA12 (DP) at AF10
 *   UsbHs   the OTG_HS on its embedded full-speed PHY, on PB14 (DM) and
 *           PB15 (DP) at AF12
 *
 * The vectors are OTG_FS_IRQHandler and OTG_HS_IRQHandler. The family's
 * facts (docs/stm32f4/usb.md; the figures are otg_facts()'s, in
 * stm32f4/device_tables.hpp):
 *
 *  - WHERE THEY ARE. The F410 has neither core, the F401, F411, F412, F413
 *    and F423 have the OTG_FS alone, every other part both. A name is
 *    declared only on the parts that have its core.
 *  - WHICH REVISION. The header tells it by GCCFG's bits: the first on the
 *    F401, F405 class, F411 and F42x/F43x, the newer on the F412, F413/F423,
 *    F446 and F469/F479 (brio/st/regs/otg_v1_f446.hpp).
 *  - THE 48 MHz is the main PLL's Q output, Clock::usb_hz, whose divider is
 *    chosen with the core's rate (stm32f4/clock.hpp): 96 or 168 MHz give it
 *    exactly, 180 MHz gives 45 and is refused.
 *  - THE BUS CLOCK is HCLK; the OTG_FS's gate is AHB2's and the OTG_HS's
 *    AHB1's, where the ULPI transceiver's clock has two bits of its own, for
 *    Run and for Sleep: both cleared, as RM0090 6.3.10 and 6.3.15 ask of an
 *    OTG_HS used at full speed.
 *  - A STOP turns the PLL off, and the bus with it.
 */

#pragma once

#include <stdint.h>

#include <type_traits>

#include "stm32f4xx.h"

#include "stm32f4/device_tables.hpp"

#if defined(USB_OTG_FS_PERIPH_BASE) || defined(USB_OTG_HS_PERIPH_BASE)

#include "st/otg_v1.hpp"
#include "stm32f4/chip.hpp"
#include "stm32f4/clock.hpp"
#include "stm32f4/pin.hpp"
#include "stm32f4/reset.hpp"

namespace brio {

/// One of the family's OTG cores (OtgV1Chip).
template <OtgCore core>
struct Stm32f4Otg : Stm32f4Chip {
    static constexpr OtgFacts facts = otg_facts(core);
    static constexpr bool present = facts.present;

    using Regs = std::conditional_t<otg_vbus_style() == OtgVbusStyle::vbus_detect, OtgV1F446Regs, OtgV1Regs>;
    [[gnu::always_inline]] static OtgV1Regs::Block<Word>& regs() {
        return block_at<OtgV1Regs::Block<Word>>(facts.base);
    }
    static constexpr IRQn_Type irq = otg_irq(core);

    static constexpr bool high_speed_core = facts.phy_select_writable;
    static constexpr uint8_t endpoints = facts.endpoints;
    static constexpr uint16_t fifo_words = facts.fifo_words;

    /// The OTG_HS's opening clears the ULPI clock's two enables first: both
    /// "must be cleared when the OTG_HS is used in FS mode" (RM0090 6.3.10
    /// and 6.3.15, 7.3.10 and 7.3.15), and the one for Sleep is SET at reset,
    /// where the kernel's idle would meet it. RM0390 and RM0386 6.3.15
    /// describe the bit without that sentence; there is no ULPI transceiver to
    /// clock on their parts either. The closing leaves both cleared: they
    /// clock nothing this driver has, and the next opening wants them so.
    static void bus_clock(bool on) {
        if constexpr (facts.gate_on_ahb1) {
            if (on) {
                Rcc::ahb1_clock(facts.ulpi_clock_mask, false);
                Rcc::ahb1_sleep_clock(facts.ulpi_sleep_mask, false);
            }
            Rcc::ahb1_clock(facts.clock_mask, on);
        } else {
            Rcc::ahb2_clock(facts.clock_mask, on);
        }
    }
    static bool bus_clock() {
        if constexpr (facts.gate_on_ahb1) {
            return Rcc::ahb1_clock(facts.clock_mask);
        } else {
            return Rcc::ahb2_clock(facts.clock_mask);
        }
    }
    static void reset() {
        if constexpr (facts.gate_on_ahb1) {
            Rcc::ahb1_reset(facts.reset_mask);
        } else {
            Rcc::ahb2_reset(facts.reset_mask);
        }
    }

    template <typename Clock>
    static consteval bool clock_serves() {
        static_assert(Clock::usb_hz == otg_clock_hz,
                      "brio UsbOtg: this controller needs its 48 MHz from the main PLL's Q output "
                      "(RM0383 6.3.2), and this clock gives another rate - pick a SYSCLK whose ratio "
                      "yields it (Clock::usb_hz says what a rate gives; 180 MHz gives 45 MHz and "
                      "168 or 96 give 48)");
        return true;
    }
    /// HCLK is SYSCLK in this stratum (stm32f4/clock.hpp).
    template <typename Clock>
    static constexpr uint32_t bus_hz = Clock::hz;

    static void pads() {
        constexpr PinFunction function = static_cast<PinFunction>(facts.pad_function);
        constexpr PinConfig config{.pull = PinPull::none, .open_drain = false, .speed = PinSpeed::very_high};
        Pin<facts.dm_port, facts.dm_pin>::function(function, config);
        Pin<facts.dp_port, facts.dp_pin>::function(function, config);
    }

    /// Eight NOPs a turn, a cycle each at the least, so the turns counted
    /// are never too few; no timebase, which a program may not have started.
    [[gnu::noinline]] static void spin(uint32_t cycles) {
        for (uint32_t turns = cycles / 8u + 1u; turns != 0u; --turns) {
            __NOP();
            __NOP();
            __NOP();
            __NOP();
            __NOP();
            __NOP();
            __NOP();
            __NOP();
        }
    }

    static BootCause boot_cause() { return Reset::boot_cause(); }
};

template <OtgCore core>
using UsbOtg = OtgV1<Stm32f4Otg<core>>;

#if defined(USB_OTG_FS_PERIPH_BASE)
/// The full-speed core, on PA11 and PA12.
using UsbFs = UsbOtg<OtgCore::fs>;
static_assert(UsbEndpointController<UsbFs>, "brio UsbFs: this driver no longer realizes UsbEndpointController");
#endif

#if defined(USB_OTG_HS_PERIPH_BASE)
/// The high-speed core driven through its own EMBEDDED full-speed PHY, on
/// PB14 and PB15 - the same programmer's model at another base, and the way
/// out on a part where ES0206 2.2.14 asks for PA12 to be left unconnected.
using UsbHs = UsbOtg<OtgCore::hs>;
static_assert(UsbEndpointController<UsbHs>, "brio UsbHs: this driver no longer realizes UsbEndpointController");
#endif

} // namespace brio

#endif   // the part has an OTG core at all (the F410 has neither)
