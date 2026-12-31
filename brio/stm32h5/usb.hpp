/*
 * usb.hpp (stm32h5)
 *
 * The STM32H5's USB full-speed device (RM0481 ch. 61). The block is version
 * 4 of ST's design and its driver is brio/st/usb_v4.hpp, which the STM32G0
 * shares: read its opening comment for the smallest use, the contexts and
 * every rule of calling. This file states what the STM32H5 decides around
 * the block and gives the driver the names a program uses:
 *
 *   Usb                       the controller on the HSI48 trimmed by the CRS
 *   UsbOn<UsbKernel::pll3_q>  the same on a PLL output at 48 MHz (pll1_q too)
 *
 * The vector is USB_DRD_FS_IRQHandler. The family's facts
 * (docs/stm32h5/usb.md):
 *
 *  - WHERE IT IS. On every part class RM0481 covers (the H523/H533, H543/H553
 *    and H562/H563/H573; 61.2). The H5Ex/H5Fx carry an OTG core instead, and
 *    the H503's manual was not read: the driver is refused there by name.
 *  - THE 48 MHz is USB_ker_ck, whose source is RCC_CCIPR4.USBSEL (11.8.43),
 *    `UsbKernel`. The default is the HSI48, trimmed to the host's
 *    start-of-frame by the CRS (stm32h5/crs.hpp): a crystal-less clock that
 *    leaves SYSCLK free. The CRS's tolerance limit is derived from the
 *    HSI48's trimming step, a data-sheet figure read for the STM32H562 and
 *    H563 (DS14258 table 44) and the STM32H523 (DS14540 table 42), so that
 *    path is refused on every other part. The other is PLL1's or PLL3's Q
 *    output at exactly 48 MHz, which the program's Clock type runs
 *    (PllOutputs, stm32h5/clock.hpp) from the HSE: full speed allows the data
 *    rate 0.25 % (USB 2.0 7.1.11), and the HSI (0.47 % at 30 C, then a drift
 *    of -2..+1 % over -40..130 C, DS14258 table 45, DS14540 table 43) and the
 *    CSI (1 % at 30 C, then -11..+7.5 %, tables 46 and 44) cannot promise
 *    that with nothing to trim them, so a PLL on either is refused at compile
 *    time. On that path the CRS is not started and the HSI48 not touched.
 *  - THE SUPPLY. The transceivers are powered from VDDUSB and isolated from
 *    the block until PWR_USBSCR.USB33SV says the supply is valid (10.4.6);
 *    Pwr::usb_supply(true) waits for the level detector.
 *  - THE PADS are PA11 (DM) and PA12 (DP) at AF10 (DS14258 table 16, DS14540
 *    table 15).
 *  - THE PACKET MEMORY'S SETTLING after a reception's flag is an erratum with
 *    its figure, 800 ns: ES0565 2.20.1 for the STM32H562, ES0621 2.19.1 for
 *    the STM32H523. The stopwatch is the DWT cycle counter
 *    (CycleCounter::init() in power_up()).
 *  - THE BUS CLOCK is APB2's, which this stratum keeps at HCLK.
 *  - A STOP turns the HSI48 and the PLLs off (11.4.9), and the bus with them.
 */

#pragma once

#include <stdint.h>

#include "stm32h5xx.h"

#include "st/usb_v4.hpp"
#include "stm32h5/chip.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/crs.hpp"
#include "stm32h5/device_tables.hpp"
#include "stm32h5/dwt.hpp"
#include "stm32h5/pin.hpp"
#include "stm32h5/pwr.hpp"
#include "stm32h5/reset.hpp"

namespace brio {

/// The block's kernel clock (61.4.3).
inline constexpr uint32_t usb_kernel_hz = 48'000'000u;

/// USB_ker_ck's source, RCC_CCIPR4.USBSEL (11.8.43), the enumerator's value
/// the field's code: the HSI48 trimmed by the CRS, or a PLL output at 48 MHz
/// that the program's Clock type runs from the crystal. Code 10 is PLL3's Q
/// output, and PLL2's on the H543/H553, which have no PLL3 and spell it
/// `usb_pll2_q<>`: that name exists there alone, and does not compile on a
/// part whose code 10 is PLL3's Q.
enum class UsbKernel : uint8_t { pll1_q = 1, pll3_q = 2, hsi48 = 3 };
template <bool here = pll2_stands_for_pll3>
    requires here
inline constexpr UsbKernel usb_pll2_q = UsbKernel::pll3_q;

/// The PLL output behind a PLL kernel on this part (code 10: PLL3's Q, or
/// PLL2's where PLL3 is missing); PLL1's P for the HSI48, which names none.
constexpr PllOutput usb_kernel_pll(UsbKernel k) {
    return k == UsbKernel::pll1_q ? PllOutput::pll1_q
                                  : (k == UsbKernel::pll3_q ? (pll3_present ? PllOutput::pll3_q : PllOutput::pll2_q)
                                                            : PllOutput::pll1_p);
}

/// The STM32H5's one instance of the block (UsbV4Chip). `known` is what the
/// part's tables say, a parameter so that a refusal is a compile error of
/// the program that asks and not of the header.
template <bool known = usb_known>
struct Stm32h5Usb : Stm32h5Chip {
    static constexpr bool present = known;
    using Kernel = UsbKernel;

    [[gnu::always_inline]] static UsbV4Regs::Block<Word>& regs() {
        return block_at<UsbV4Regs::Block<Word>>(usb_base);
    }
    [[gnu::always_inline]] static UsbV4Regs::Pma<Word>& pma() {
        return block_at<UsbV4Regs::Pma<Word>>(usb_pma_base);
    }
    static constexpr IRQn_Type irq = usb_irq;

    [[gnu::always_inline]] static void bus_clock(bool on) { Rcc::apb2_clock(usb_enable_bit, on); }
    [[gnu::always_inline]] static bool bus_clock() { return Rcc::apb2_clock(usb_enable_bit); }
    [[gnu::always_inline]] static void reset() { Rcc::apb2_reset(usb_reset_bit); }
    template <typename Clock>
    static constexpr uint32_t bus_hz = apb_hz(Clock{}, ApbBus::apb2);

    static void pads(bool on) {
        if (on) {
            Pin<'A', 11>::function(PinFunction::af10);
            Pin<'A', 12>::function(PinFunction::af10);
        } else {
            Pin<'A', 11>::analog();
            Pin<'A', 12>::analog();
        }
    }

    /// The cycle counter, VDDUSB, the HSI48 with the CRS where the kernel is
    /// the HSI48, and USBSEL. A refusal gives back what it started, and only
    /// that: a supply or an HSI48 found running belongs to someone else (a
    /// previous attach's detector, which power_down() leaves on; the RNG).
    template <UsbKernel kernel, typename Clock>
    static bool power_up() {
        static_assert(!known || kernel != UsbKernel::hsi48 || crs_known,
                      "brio Usb: the 48 MHz is the HSI48 trimmed by the CRS, whose tolerance limit is derived from "
                      "the HSI48's trimming step - read only for the STM32H562/H563 (DS14258 table 44) and the "
                      "STM32H523 (DS14540 table 42)");
        static_assert(kernel == UsbKernel::hsi48 || pll_output_hz<Clock>(usb_kernel_pll(kernel)) == usb_kernel_hz,
                      "brio Usb: the USB's kernel clock is 48 MHz (RM0481 61.4.3) - the Clock type must run this "
                      "PLL output at exactly 48'000'000 Hz (its PllOutputs)");
        static_assert(kernel == UsbKernel::hsi48 || pll_output_root<Clock>(usb_kernel_pll(kernel)) == PllRoot::hse,
                      "brio Usb: a PLL feeding the USB must run from the HSE - full speed allows 0.25 % (USB 2.0 "
                      "7.1.11) and nothing trims a PLL; the HSI48 with the CRS is the crystal-less way");
        if (!CycleCounter::init()) {
            return false;
        }
        const bool supply_was = Pwr::usb_supply_valid();
        if (!Pwr::usb_supply(true)) {
            give_supply_back(supply_was);
            return false;
        }
        if constexpr (kernel == UsbKernel::hsi48) {
            const bool hsi48_was = Rcc::hsi48_ready();
            Rcc::hsi48_enable(true);
            if (!Rcc::hsi48_wait_ready() || !Crs::start({})) {   // a refused start leaves the CRS untouched
                if (!hsi48_was) {
                    Rcc::hsi48_enable(false);
                }
                give_supply_back(supply_was);
                return false;
            }
        }
        (void)Rcc::kernel_clock(4, usb_select_pos, 2, static_cast<uint32_t>(kernel));
        return true;
    }

    /// The CRS stopped where power_up() had started it, USBSEL back at "no
    /// clock", its reset value. What says so is USBSEL itself: code 11, the
    /// HSI48, is the one kernel under which power_up() starts the CRS, and no
    /// other code of this stratum writes the field; a CRS the program started
    /// while the USB ran on a PLL keeps running. The HSI48 and the VDDUSB
    /// detector are left as they are: the RNG may run on the first (a program
    /// that wants it off calls Rcc::hsi48_enable(false)), and the second's
    /// draw was not measured.
    static void power_down() {
        if constexpr (crs_known) {
            if (Rcc::kernel_clock(4, usb_select_pos, 2) == static_cast<uint32_t>(UsbKernel::hsi48)) {
                Crs::stop();
            }
        }
        (void)Rcc::kernel_clock(4, usb_select_pos, 2, 0u);
    }

    static BootCause boot_cause() { return Reset::boot_cause(); }

    static constexpr uint32_t ctr_settle_ns = 800;
    /// tSTARTUP (DS14258 table 118, DS14540 table 112).
    static constexpr uint32_t startup_ns = 1'000;

    [[gnu::always_inline]] static uint32_t mark() { return CycleCounter::now(); }
    [[gnu::always_inline]] static void wait_since(uint32_t mark, uint32_t cycles) {
        while (CycleCounter::now() - mark < cycles) {
        }
    }

    static constexpr bool unaligned_loads = true;

    /// `.ram_text.brio`, noinline and noclone for the COMDAT reasons
    /// stm32h5/pwr.hpp gives for its own sequence; flatten so that nothing
    /// the body calls is a call into flash.
    template <typename Body>
    [[gnu::section(".ram_text.brio"), gnu::noinline, gnu::noclone, gnu::flatten]]
    static UsbSubmit from_ram(uint8_t what) {
        return Body::run(what);
    }

private:
    static void give_supply_back(bool was) {
        if (!was) {
            (void)Pwr::usb_supply(false);
        }
    }
};

static_assert(UsbV4Chip<Stm32h5Usb<>>);

// ---- the names a program uses ------------------------------------------------------

template <UsbKernel kernel = UsbKernel::hsi48, bool known = usb_known>
using UsbOn = UsbV4<Stm32h5Usb<known>, kernel>;
using Usb = UsbOn<>;

/// The claim this driver makes - the device's controller contract -
/// checked on the declarations alone, which compile on every H5 header.
static_assert(UsbEndpointController<Usb>, "brio Usb: this driver no longer realizes UsbEndpointController");

} // namespace brio
