/*
 * lptim.hpp (stm32h5)
 *
 * The STM32H5's low-power timers (RM0481 ch. 48). The block is version 2a
 * of ST's design and its driver is brio/st/lptim_v2a.hpp: read its opening
 * comment for the types, the smallest use and every rule of calling. This
 * file states what the STM32H5 decides around the block and gives the
 * driver's types the names a program uses:
 *
 *   Lptim<n>        the resource, instance n
 *   LptimPad<sel>   a pad handed to one of its signals (the alternate
 *                   function numbers are DS14258 tables 15 and 16 on the
 *                   STM32H562)
 *   LptimConfig, LptimFlag, LptimClock, LptimTrigger, LptimCapture2Source
 *   LptimPwm, LptimPeriodicTick, LptimCounter, LptimCapture, LptimEncoder
 *
 * The kernel timebase built on one is stm32h5/lptim_ticker.hpp.
 *
 * The family's facts (docs/stm32h5/lptim.md):
 *
 *  - LPTIM1 and LPTIM2 on every class, LPTIM3 to LPTIM6 on the H56x/H57x.
 *    Table 527 gives every instance two channels, capture and the encoder but
 *    LPTIM4, which has one compare value and one output. The driver compiles
 *    on the classes RM0481 describes; the H503's and the H5Ex/H5Fx's manuals
 *    were not read.
 *
 *  - The kernel clock decides what survives a Stop. RCC_CCIPR2's LPTIMnSEL
 *    (11.8.41) offers PCLK (PCLK1 for LPTIM2, PCLK3 for the others), PLL2P,
 *    PLL3R, the LSE, the LSI and per_ck. Only the LSE and the LSI run
 *    through Stop with no condition (11.4.9: every other oscillator and
 *    every PLL stops, the HSI and the CSI only on a kernel-clock request or
 *    with HSIKERON/CSIKERON). PLL2P is not spelled: ES0565 2.11.5 and ES0621
 *    2.10.4, the LPTIM receives no kernel clock from it. PLL3R is offered
 *    where the program's Clock type runs it (PllOutputs, stm32h5/clock.hpp):
 *    kernel_clock<LptimClock::pll3_r>(clock) checks the type at compile time,
 *    and the plain kernel_clock() verb, which cannot know the type, writes the
 *    code as it writes every other. The H543/H553 have no PLL3 and call the
 *    code 010 reserved (11.8.41): the checked form refuses it there.
 *
 *  - Table 157 gives LPTIM1 EXTI line 38, LPTIM2 line 39 and LPTIM3..6 lines
 *    54..57, direct lines whose mask bit is set out of reset (18.7.29).
 *
 *  - With LPTIM2's channel 1 enabled as an output, EXTI line 49 - unmasked
 *    at reset - can hold a wake request that keeps the system out of low
 *    power (ES0565 2.2.32, ES0621 2.2.17): the table's output_enabled() masks
 *    it, the sheets' workaround.
 *
 *  - LPTIM2's internal captures need RCC_CCIPR1.TIMICSEL
 *    (stm32h5/tim.hpp's tim_internal_capture_clocks()).
 *
 * The errata of the block itself - ES0565 2.11.1, 2.11.2 and 2.11.3 on the
 * STM32H562 (revision X), ES0621 2.10.1, 2.10.2 and 2.10.3 on the STM32H523
 * (revision A) - are met by the driver and named there.
 */

#pragma once

#include <stdint.h>

#include "stm32h5xx.h"

#include "st/lptim_v2a.hpp"
#include "stm32h5/chip.hpp"
#include "stm32h5/clock.hpp"
#include "stm32h5/device_tables.hpp"
#include "stm32h5/exti.hpp"
#include "stm32h5/nvic.hpp"
#include "stm32h5/pin.hpp"

namespace brio {

/// RCC_CCIPR2.LPTIMnSEL (11.8.41): which clock the kernel logic counts.
/// The codes are the register's; PLL2P (1) is not spelled.
enum class LptimClock : uint8_t {
    pclk = 0,     ///< PCLK3 (LPTIM2: PCLK1) - stops in Stop
    pll3_r = 2,   ///< PLL3's R output, where the Clock type runs it - stops in Stop
    lse = 3,      ///< runs in Stop
    lsi = 4,      ///< runs in Stop
    per_ck = 5,   ///< RCC's per_ck (CKPERSEL: HSI at reset) - a kernel-clock request in Stop
};

/// Does this kernel clock run through a Stop with no further condition?
constexpr bool lptim_clock_runs_in_stop(LptimClock c) { return c == LptimClock::lse || c == LptimClock::lsi; }

/**
 * CFGR.TRIGSEL (table 532). Rows 0..3 are the same signal on every
 * instance; rows 4 and 5 differ between LPTIM1 and LPTIM2 and are
 * reserved on LPTIM3..6. The LPTIM2 spellings carry a marker bit that
 * lptim_trigger_code() strips and lptim_trigger_valid() reads, so each
 * row is named honestly and refused on the wrong instance.
 */
enum class LptimTrigger : uint8_t {
    etr_pad = 0,            ///< lptim_ext_trig0: the LPTIMx_ETR alternate function
    rtc_alarm_a = 1,
    rtc_alarm_b = 2,
    tamp_trg1 = 3,
    tamp_trg2 = 4,                  ///< LPTIM1 only
    gpdma1_ch1_tc = 5,              ///< LPTIM1 only
    gpdma1_ch0_tc = 4 | 0x80,       ///< LPTIM2 only
    gpdma1_ch4_tc = 5 | 0x80,       ///< LPTIM2 only
};

constexpr uint8_t lptim_trigger_code(LptimTrigger t) {
    return static_cast<uint8_t>(static_cast<uint8_t>(t) & 0x07u);
}
constexpr bool lptim_trigger_valid(uint8_t n, LptimTrigger t) {
    const uint8_t raw = static_cast<uint8_t>(t);
    if (raw <= 3u) {
        return true;
    }
    if (raw == 4u || raw == 5u) {
        return n == 1u;
    }
    return n == 2u;
}

/// CFGR2.IC2SEL (tables 536..538): what feeds input capture 2. The LPTIM1
/// and LPTIM2 rows differ; LPTIM3/5/6 have the pad only.
enum class LptimCapture2Source : uint8_t {
    pad = 0,
    lptim1_lsi = 1, lptim1_lse = 2,
    lptim2_hsi_div1024 = 1 | 0x80, lptim2_csi_div128 = 2 | 0x80, lptim2_hsi_div8 = 3 | 0x80,
};
constexpr bool lptim_capture2_valid(uint8_t n, LptimCapture2Source s) {
    const uint8_t raw = static_cast<uint8_t>(s);
    if (raw == 0u) {
        return true;
    }
    return raw <= 3u ? n == 1u : n == 2u;
}

/// The STM32H5's instances of the block (LptimV2aChip).
struct Stm32h5Lptim : Stm32h5Chip {
    using Regs = LptimV2aRegs;
    using Clock = LptimClock;
    using Trigger = LptimTrigger;
    using Capture2Source = LptimCapture2Source;
    using PinPull = brio::PinPull;

    static constexpr bool present(uint8_t n) { return lptim_known && lptim_present(n); }
    static constexpr uint8_t channels(uint8_t n) { return lptim_channels(n); }
    static constexpr bool has_encoder(uint8_t n) { return lptim_has_encoder(n); }
    static constexpr uint8_t exti_line(uint8_t n) { return lptim_exti_line(n); }
    static constexpr bool trigger_valid(uint8_t n, LptimTrigger t) { return lptim_trigger_valid(n, t); }
    static constexpr uint32_t trigger_bits(LptimTrigger t) { return Regs::Cfgr::trigsel.of(lptim_trigger_code(t)); }
    static constexpr bool capture2_valid(uint8_t n, LptimCapture2Source s) { return lptim_capture2_valid(n, s); }
    static constexpr uint8_t capture2_code(LptimCapture2Source s) {
        return static_cast<uint8_t>(static_cast<uint8_t>(s) & 0x3u);
    }

    /// The handshake waits' bound: 2,000,000 polls, each a peripheral load,
    /// a test, the count and a branch - at least four cycles, so at least
    /// 32 ms at 250 MHz. The slowest handshake measured, DIEROK on the LSE,
    /// is seven and a half kernel clocks (0.23 ms; docs/st/lptim_v2a.md).
    static constexpr uint32_t write_spins = 2'000'000;

    template <uint8_t n>
    [[gnu::always_inline]] static Regs::Block<Word>& regs() {
        return block_at<Regs::Block<Word>>(lptim_base(n));
    }
    template <uint8_t n>
    static constexpr IRQn_Type irq() {
        return lptim_irq(n);
    }

    template <uint8_t n>
    [[gnu::always_inline]] static void bus_clock(bool on) {
        constexpr UsartBusClock bc = lptim_bus_clock(n);
        if constexpr (bc.bus == UsartBus::apb1h) {
            Rcc::apb1h_clock(bc.mask, on);
        } else {
            Rcc::apb3_clock(bc.mask, on);
        }
    }
    template <uint8_t n>
    [[gnu::always_inline]] static bool bus_clock() {
        constexpr UsartBusClock bc = lptim_bus_clock(n);
        if constexpr (bc.bus == UsartBus::apb1h) {
            return Rcc::apb1h_clock(bc.mask);
        } else {
            return Rcc::apb3_clock(bc.mask);
        }
    }
    template <uint8_t n>
    [[gnu::always_inline]] static void reset() {
        constexpr UsartBusClock bc = lptim_bus_clock(n);
        if constexpr (bc.bus == UsartBus::apb1h) {
            Rcc::apb1h_reset(bc.mask);
        } else {
            Rcc::apb3_reset(bc.mask);
        }
    }

    /// RCC_CCIPR2.LPTIMnSEL. Setup's: the field's register is shared.
    template <uint8_t n>
    [[gnu::always_inline]] static void kernel_clock(LptimClock c) {
        (void)Rcc::kernel_clock(2, lptim_clock_select_pos(n), 3, static_cast<uint32_t>(c));
    }
    template <uint8_t n>
    [[gnu::always_inline]] static LptimClock kernel_clock() {
        return static_cast<LptimClock>(Rcc::kernel_clock(2, lptim_clock_select_pos(n), 3));
    }
    /// The selection checked against the program's clock type; the rate of
    /// the clock selected, 0 for the oscillators.
    template <uint8_t n, LptimClock k, typename Program>
    static uint32_t kernel_clock(Program) {
        static_assert(k != LptimClock::pll3_r || Program::pll3_r_hz != 0u,
                      "brio Lptim: the Clock type does not run PLL3's R output - name its rate in the Clock's "
                      "PllOutputs (stm32h5/clock.hpp)");
        static_assert(k != LptimClock::pclk || Program::is_static,
                      "brio Lptim: the bus clock moves with a DynamicClock's rate, and an Lptim follows no "
                      "rate - clock the counter from the LSE, the LSI, per_ck or PLL3's R");
        kernel_clock<n>(k);
        if constexpr (k == LptimClock::pll3_r) {
            return Program::pll3_r_hz;
        } else if constexpr (k == LptimClock::pclk) {
            return Program::hz;
        } else {
            return 0u;
        }
    }
    template <uint8_t n>
    static bool kernel_clock_running() {
        switch (kernel_clock<n>()) {
            case LptimClock::pclk: return true;
            case LptimClock::pll3_r: return Rcc::pll_ready(3);
            case LptimClock::lse: return Rcc::lse_ready();
            case LptimClock::lsi: return (RCC->BDCR & RCC_BDCR_LSIRDY) != 0u;
            case LptimClock::per_ck: return Rcc::hsi_ready();
        }
        return false;
    }

    template <uint8_t n>
    static bool wake_line(bool on) {
        return Exti::interrupt(lptim_exti_line(n), on);
    }
    template <uint8_t n>
    static bool wake_line() {
        return Exti::interrupt(lptim_exti_line(n));
    }

    /// ES0565 2.2.32, ES0621 2.2.17: EXTI line 49 masked before LPTIM2's
    /// channel 1 is enabled as an output.
    template <uint8_t n>
    static void output_enabled(uint8_t ch) {
        if constexpr (n == 2u) {
            if (ch == 0u) {
                (void)Exti::interrupt(49, false);
            }
        }
    }
};

static_assert(LptimV2aChip<Stm32h5Lptim>);

// ---- the names a program uses ------------------------------------------------------

template <uint8_t n>
using Lptim = LptimV2a<Stm32h5Lptim, n>;

template <PinSel sel>
using LptimPad = StLptimPad<Stm32h5Lptim, sel>;

using LptimFlag = LptimV2aFlag;
using LptimConfig = LptimV2aConfig<Stm32h5Lptim>;

constexpr bool lptim_config_valid(uint8_t n, const LptimConfig& c) {
    return lptim_v2a_config_valid<Stm32h5Lptim>(n, c);
}

template <class L, uint8_t ch = 0, uint16_t top = 0xFFFF>
using LptimPwm = LptimV2aPwm<L, ch, top>;
template <class L>
using LptimPeriodicTick = LptimV2aPeriodicTick<L>;
template <class L>
using LptimCounter = LptimV2aCounter<L>;
template <class L, uint8_t ch = 0>
using LptimCapture = LptimV2aCapture<L, ch>;
template <class L>
using LptimEncoder = LptimV2aEncoder<L>;

} // namespace brio
