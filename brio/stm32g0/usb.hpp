/*
 * usb.hpp (stm32g0)
 *
 * The USB full-speed device of the STM32G0B1 and G0C1 (RM0444 ch. 37). The
 * block is version 4 of ST's design and its driver is brio/st/usb_v4.hpp,
 * which the STM32H5 shares: read its opening comment for the smallest use,
 * the contexts and every rule of calling. This file states what the STM32G0
 * decides around the block and gives the driver the name a program uses,
 * `Usb`: the controller on the HSI48 trimmed by the CRS.
 *
 * The vector is USB_UCPD1_2_IRQHandler, which the two USB Type-C controllers
 * share: a program that uses one of them calls its body there too. The
 * family's facts (docs/stm32g0/usb.md):
 *
 *  - WHERE IT IS. On the G0B1, the G0C1 and the G0B0. The G0B0 has no HSI48
 *    and no CRS, and this stratum's clock task runs no PLL output but the
 *    system clock's, so nothing there gives the block its 48 MHz: the driver
 *    is refused on it by name, as on the parts without the block.
 *  - THE 48 MHz is the HSI48, RCC_CCIPR2.USBSEL's reset value (5.4.22),
 *    trimmed to the host's start-of-frame by the CRS (stm32g0/crs.hpp).
 *    The field's other codes, the HSE and PLLQCLK, are not offered.
 *  - THE BUS CLOCK is PCLK, which must be 12 MHz or more (37.5.2's note).
 *  - THE TRANSCEIVER is supplied by VDDIO2 (DS13560 table 79: 3.0 to 3.6 V),
 *    whose pads PWR_CR2.PVM_VDDIO2 isolates, watches or lets through (4.4.2).
 *    power_up() writes 110, let through with no watch: the one code of the
 *    three that sets the bit the device header calls USV, "VDD USB supply
 *    valid". On a package without the pin VDDIO2 is VDD.
 *  - THE PADS: PA11 is D- and PA12 is D+ as additional functions (DS13560
 *    table 12), so they are in analog mode with the block on as with it off.
 *  - NO CYCLE COUNTER on this core: a wait is a counted loop, and lasts its
 *    whole time (`wait_since()`); a wait of 800 ns is 52 cycles at 64 MHz.
 *  - THE SETTLING of the packet memory after a reception's flag is an erratum
 *    of the STM32H5's sheets, and ES0548 does not list it. The wait is kept
 *    here for the block is the same, until a run on this chip says it is
 *    not needed.
 *  - THE BOOT'S CAUSE cannot be told once a program has read RCC_CSR and
 *    cleared it (stm32g0/reset.hpp), so boot_cause() answers `other` always and
 *    the line is never taken for cold: the first attach waits the minimum
 *    detach, 100 ms, after every boot.
 */

#pragma once

#include <stdint.h>

#include <type_traits>

#include "stm32g0xx.h"

#include "st/usb_v4.hpp"
#include "stm32g0/chip.hpp"
#include "stm32g0/clock.hpp"
#include "stm32g0/crs.hpp"
#include "stm32g0/device_tables.hpp"
#include "stm32g0/pin.hpp"
#include "stm32g0/pwr.hpp"

namespace brio {

/// The source of the block's 48 MHz, RCC_CCIPR2.USBSEL's code (5.4.22).
enum class UsbKernel : uint8_t { hsi48 = 0 };

/// The CRS's table, which stm32g0/crs.hpp defines where the block is.
struct Stm32g0Crs;

/// The STM32G0's one instance of the block (UsbV4Chip). `known` is what the
/// part's tables say, a parameter so that a refusal is a compile error of the
/// program that asks and not of the header.
template <bool known = usb_known>
struct Stm32g0Usb : Stm32g0Chip {
    static constexpr bool present = known;
    using Kernel = UsbKernel;

    [[gnu::always_inline]] static UsbV4Regs::Block<Word>& regs() {
        return block_at<UsbV4Regs::Block<Word>>(usb_base);
    }
    [[gnu::always_inline]] static UsbV4Regs::Pma<Word>& pma() {
        return block_at<UsbV4Regs::Pma<Word>>(usb_pma_base);
    }
    static constexpr IRQn_Type irq = usb_irq;

    [[gnu::always_inline]] static void bus_clock(bool on) { Rcc::apb1_clock(usb_enable_bit, on); }
    [[gnu::always_inline]] static bool bus_clock() { return Rcc::apb1_clock(usb_enable_bit); }
    [[gnu::always_inline]] static void reset() { Rcc::apb1_reset(usb_reset_bit); }
    template <typename Clock>
    static constexpr uint32_t bus_hz = Clock::pclk_hz;

    static void pads(bool) {
        Pin<'A', 11>::analog();
        Pin<'A', 12>::analog();
    }

    /// VDDIO2's pads let through, the HSI48 with the CRS, and USBSEL. A
    /// refusal gives back what it started, and only that: an HSI48 found
    /// running belongs to someone else.
    template <UsbKernel, typename Clock>
    static bool power_up() {
        if constexpr (known) {
            Pwr::bus_clock(true);
            const uint32_t supply_was = pwr_vddio2();
            pwr_vddio2(vddio2_through);
            const bool hsi48_was = Rcc::hsi48_ready();
            Rcc::hsi48_enable(true);
            if (!Rcc::hsi48_wait_ready() || !CrsV1<CrsTable>::start({})) {   // a refused start leaves the CRS untouched
                if (!hsi48_was) {
                    Rcc::hsi48_enable(false);
                }
                pwr_vddio2(supply_was);
                return false;
            }
            return Rcc::kernel_clock2(usb_select_pos, static_cast<uint8_t>(UsbKernel::hsi48));
        }
        return false;
    }

    /// The CRS stopped. The HSI48 and VDDIO2's pads are left as they are: the
    /// RNG may run on the first (a program that wants it off calls
    /// Rcc::hsi48_enable(false)), and other pads may stand on the second.
    static void power_down() {
        if constexpr (known) {
            CrsV1<CrsTable>::stop();
        }
    }

    static BootCause boot_cause() { return BootCause::other; }

    static constexpr uint32_t ctr_settle_ns = 800;
    /// tSTARTUP (DS13560 table 79).
    static constexpr uint32_t startup_ns = 1'000;

    static constexpr uint32_t mark() { return 0; }
    /// SUBS and a taken BHI, 1 + 2 cycles a turn (ARM DDI 0484C table 3-1); the
    /// last branch, not taken, is a cycle short, and one more is counted for
    /// it. Flash wait states and interrupts only lengthen it.
    [[gnu::always_inline]] static void wait_since(uint32_t, uint32_t cycles) {
        uint32_t left = cycles + 1u;
        __asm__ volatile(".syntax unified\n1:\tsubs %0, #3\n\tbhi 1b" : "+l"(left) : : "cc");
    }

    static constexpr bool unaligned_loads = false;

    /// `.ram_text.brio`, noinline and noclone so that the section holds one
    /// copy of the body and it is called there; flatten so that nothing the
    /// body calls is a call into flash.
    template <typename Body>
    [[gnu::section(".ram_text.brio"), gnu::noinline, gnu::noclone, gnu::flatten]]
    static UsbSubmit from_ram(uint8_t what) {
        return Body::run(what);
    }

private:
    /// The same table by a name a part without a CRS may leave undefined.
    using CrsTable = std::conditional_t<known, Stm32g0Crs, void>;
    /// PWR_CR2.PVM_VDDIO2 (4.4.2): monitoring bypassed, the pads enabled.
    static constexpr uint32_t vddio2_through = 0b110;
};

static_assert(UsbV4Chip<Stm32g0Usb<>>);

// ---- the names a program uses ------------------------------------------------------

template <UsbKernel kernel = UsbKernel::hsi48, bool known = usb_known>
using UsbOn = UsbV4<Stm32g0Usb<known>, kernel>;
using Usb = UsbOn<>;

/// The device's controller contract, checked on the declarations alone, which
/// compile on every G0 header.
static_assert(UsbEndpointController<Usb>, "brio Usb: this driver no longer realizes UsbEndpointController");

} // namespace brio
