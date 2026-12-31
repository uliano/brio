/*
 * fdcan.hpp (stm32h5)
 *
 * The STM32H5's FD controller area network (RM0481 ch. 60). The block is
 * version 1 of ST's FDCAN and its driver is brio/st/fdcan_v1.hpp, which the
 * STM32G0 and the STM32G4 share: read its opening comment for the types, the
 * smallest use and every rule of calling. This file states what the STM32H5
 * decides around the block and gives the driver's types the names a program
 * uses:
 *
 *   Fdcan<1>, Fdcan<2>   the modules
 *   FdcanPad<sel>        a pad handed to FDCANn_RX or FDCANn_TX
 *
 * The family's facts (docs/stm32h5/fdcan.md):
 *
 *  - One module on the H562, two on the other parts of RM0481. On a part
 *    whose manual was not read Fdcan<n> refuses to compile.
 *  - The kernel clock is never the APB clock: it is the HSE, which the
 *    selector holds after a reset, or a Q output of PLL1 or PLL2 that the
 *    program's Clock declares (PllOutputs, stm32h5/clock.hpp).
 *    kernel_clock() refuses a source that is not running, and
 *    fdcan_kernel_hz<Clock>(source) is its rate at compile time.
 *  - The time quanta clock, the kernel clock divided by CKDIV, is never
 *    faster than PCLK1 (60.3.3). fdcan_kernel_hz() answers 0 where it would
 *    be; kernel_clock() and clock_divider() do not look.
 *  - Two interrupt lines a module, shared with nothing.
 */

#pragma once

#include <stdint.h>

#include "stm32h5xx.h"

#include "st/fdcan_v1.hpp"
#include "stm32h5/chip.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/device_tables.hpp"
#include "stm32h5/pin.hpp"

namespace brio {

/// RCC_CCIPR5.FDCANSEL (11.8.44). Its fourth code stops the kernel clock and
/// is not spelled.
enum class FdcanClock : uint8_t { hse = 0, pll1_q = 1, pll2_q = 2 };

/// The kernel clock's rate under the clock task of type C, before CKDIV:
/// what a bit timing is computed from. 0 for a source that task does not
/// run, and for one that CKDIV at `divider` leaves faster than PCLK1 at any
/// rate of C, which the block forbids (60.3.3). At most HCLK's own ceiling at
/// each voltage scale (DS14540 table 20, the STM32H523).
template <typename C>
constexpr uint32_t fdcan_kernel_hz(FdcanClock c, FdcanClockDivider divider = FdcanClockDivider::div1) {
    const uint32_t hz = c == FdcanClock::hse      ? C::hse_clock_hz
                        : c == FdcanClock::pll1_q ? pll_output_hz<C>(PllOutput::pll1_q)
                                                  : pll_output_hz<C>(PllOutput::pll2_q);
    const uint32_t quanta_hz = hz / fdcan_divider_value(divider);
    return clock_every_rate<C>([quanta_hz]<typename R>() { return quanta_hz <= R::pclk1_hz; }) ? hz : 0u;
}

/// The STM32H5's instances of the block (FdcanV1Chip).
struct Stm32h5Fdcan : Stm32h5Chip {
    using FdcanClock = brio::FdcanClock;
    using PinPull = brio::PinPull;

    template <uint8_t n>
    static constexpr bool present() {
        return fdcan_present(n);
    }
    template <uint8_t n>
    [[gnu::always_inline]] static FdcanV1Regs::Block<Word>& regs() {
        return block_at<FdcanV1Regs::Block<Word>>(fdcan_base(n));
    }
    template <uint8_t n>
    [[gnu::always_inline]] static Word* ram() {
        return reinterpret_cast<Word*>(fdcan_ram_base(n));
    }
    template <uint8_t n>
    static constexpr IRQn_Type irq(uint8_t line) {
        return fdcan_irq(n, line);
    }

    /// RCC_APB1HENR.FDCANEN and RCC_APB1HRSTR.FDCANRST (11.8.30, 11.8.23).
    static void fdcan_clock(bool on) { Rcc::apb1h_clock(fdcan_gate_mask, on); }
    static bool fdcan_clock() { return Rcc::apb1h_clock(fdcan_gate_mask); }
    static void fdcan_reset() { Rcc::apb1h_reset(fdcan_gate_mask); }

    /// Whether the source runs now, by the RCC's own flags.
    static bool runs(FdcanClock c) {
        switch (c) {
            case FdcanClock::hse: return Rcc::hse_ready();
            case FdcanClock::pll1_q: return Rcc::pll_ready(1) && Rcc::pll_config(1).q != 0u;
            case FdcanClock::pll2_q: return Rcc::pll_ready(2) && Rcc::pll_config(2).q != 0u;
        }
        return false;
    }
    static bool kernel_clock(FdcanClock c) {
        return runs(c) &&
               Rcc::kernel_clock(fdcan_clock_select_reg, fdcan_clock_select_pos, 2, static_cast<uint32_t>(c));
    }
    static uint8_t kernel_clock() {
        return static_cast<uint8_t>(Rcc::kernel_clock(fdcan_clock_select_reg, fdcan_clock_select_pos, 2));
    }
};

static_assert(FdcanV1Chip<Stm32h5Fdcan>);
static_assert(!fdcan_present(2) || fdcan_ram_base(2) - fdcan_ram_base(1) == FdcanV1Ram::bytes);

// ---- the names a program uses ------------------------------------------------------

template <uint8_t n>
using Fdcan = FdcanV1<Stm32h5Fdcan, n>;

template <PinSel sel>
using FdcanPad = FdcanV1Pad<Stm32h5Fdcan, sel>;

} // namespace brio
