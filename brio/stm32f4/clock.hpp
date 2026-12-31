/*
 * clock.hpp
 *
 * The STM32F4's clock for a program: the one place the system clock's
 * rate is stated, and the task that brings the chip from its 16 MHz
 * reset state to that rate. A program names its rate as a type and
 * calls init() first thing in main():
 *
 *     using SysClock = brio::Clock<brio::ClockSource::pll_hse, 180'000'000,
 *                                  8'000'000>;      // the PLL on an 8 MHz crystal
 *     constexpr SysClock clock;
 *     const bool clock_ok = SysClock::init();      // false: a root did not come up
 *
 * Every driver then takes `clock` (an empty tag object of the type) in
 * its own init and derives its divisors from the rates the type states -
 * `hz`, `pclk1_hz`, `pclk2_hz`, through `apb_hz(clock, on_apb2)` - and
 * never from the hardware, which is why init() comes first: a driver set
 * up while the chip still runs at 16 MHz is wrong by the ratio of the
 * rates, and nothing refuses it. The model is docs/design/clock.md, the
 * reference docs/stm32f4/clock.md.
 *
 * Who calls what. Clock::init() and DynamicClock's init(), set() and
 * set_index() are main-context verbs: they mask no interrupt, and each
 * of their waits on a ready flag or on SWS is bounded by
 * Rcc::ready_spins (a million polls, hundreds of milliseconds at the
 * reset rate, about 1.5 s for the HSE's, whose polls serve the watchdog -
 * a hardware fault, not a slow start) and turns into a
 * false answer. A set() also asks every listed user first (prepare(),
 * waiting for none: one with work in flight answers busy and nothing
 * moves) and tells each one after the switch (commit()), in list order.
 * DynamicClock::restore() is also legal from an interrupt handler (a
 * sleep site's wake), and Clock::failure_isr() and
 * DynamicClock::failure_isr() are the non-maskable interrupt's bodies. The Rcc
 * verbs are register accessors with no guard of their own: setup verbs,
 * and a read-modify-write of a register another context also writes is
 * the caller's to serialize.
 *
 * The header is the STM32F4 clock tree (RCC, RM0090 ch. 6/7, RM0390
 * ch. 6, RM0383 ch. 6) in the two layers every brio target uses
 * (docs/design/clock.md):
 *
 *  Resources - monostates (all-static types with no instances), thin
 *  typed views with the discipline built in:
 *    Rcc      the reset and clock control block: the HSI root, the HSE
 *             root (crystal or bypass), the main PLL (configure, start,
 *             lock), the SYSCLK switch with its status readback, the
 *             AHB/APB prescalers, the peripheral clock enables (one bit
 *             per peripheral in AHB1ENR/AHB2ENR/AHB3ENR/APB1ENR/APB2ENR)
 *             and resets, the two MCO outputs, and the audio PLL with the
 *             I2S clock selector that is the I2S chapter's kernel clock
 *    (`Pwr` - the regulator scale and the over-drive pair the task
 *    below sequences - lives in stm32f4/pwr.hpp; the flash latency in
 *    stm32f4/flash.hpp. One chapter, one owner.)
 *
 *  Tasks - what an application names:
 *    Clock<source, hz, hse_hz, hse_mode>   the static main clock: one
 *             constexpr truth `hz` every driver derives from (there is
 *             no F_CPU in this build); init() composes the resources
 *             and reports whether the requested root runs.
 *    Rates<R0, R1, ...> + DynamicClock<Rates<...>, Users...>   the
 *             runtime regime: a pack of static Clock tasks, R0 the boot
 *             rate, `set<hz>()`/`set(hz)` fanning the new rate out to the
 *             listed ClockUsers and then switching, `restore()` after a
 *             Stop. Its own header comment carries the ordering rules.
 *
 * The clock model: the STM32G0's, with the prescalers no longer pinned.
 * This family has one SYSCLK, shared prescalers below it (HPRE for AHB,
 * PPRE1 and PPRE2 for the two APBs) and an enable bit per peripheral
 * that gates its bus clock - the STM32G0's model. What the G0 stratum
 * could do and this one cannot is pin every prescaler at 1: the APBs
 * have ceilings (45 and 90 MHz on the F42x/F43x and F446, 42 and 84 on
 * the F405 class, 50 and 100 on the F411 - the reserve's ladder, the
 * reserve being stm32f4/device_tables.hpp, the table of what each part
 * has) and a core at 180 MHz cannot feed them undivided. So `hz` is
 * SYSCLK = HCLK (HPRE stays 1), and beside it the task states
 * `pclk1_hz` and `pclk2_hz`, each the largest power-of-two division of
 * HCLK under its bus's ceiling - and a driver on an APB asks
 * `apb_hz(clock, on_apb2)` for the rate that is really its own (the
 * USART's divisor divides its bus clock, not SYSCLK). What crosses the
 * util contract is unchanged: `clock_hz(clock)` is SYSCLK = HCLK. The
 * timers' kernel clock (twice the APB clock when the APB is divided,
 * RM0090 7.3.3's TIMPRE rule) is the timer chapter's to state.
 *
 * Three things on the way up, in the chapter's order. Raising this
 * family above its 16 MHz reset rate is a sequence the manuals spell
 * out and this task follows literally (RM0090 5.1.4, 3.5.1, 7.3.3):
 *   1. the regulator scale (PWR_CR.VOS) for the target rate, written
 *      while the PLL is off and SYSCLK is HSI or HSE - the reset state;
 *   2. the PLL configured and started; where the rate needs over-drive
 *      (above 168 MHz on the parts that have it, or above 144 at scale 2)
 *      the over-drive pair is sequenced now, between the PLL's start and
 *      the switch to it, with no peripheral clock yet enabled;
 *   3. the flash latency for the target HCLK, read back; the ART
 *      accelerator on; the APB prescalers for the target rate; the PLL
 *      waited for; the switch, and SWS read back.
 * `Clock::init()` itself sequences no fall: it runs once from the reset
 * state, and every rate a program names is a rise from 16 MHz. The fall
 * is `DynamicClock`'s, and on this family it is one move and not a
 * mirror image - a switch parks SYSCLK on the HSI first, because neither
 * the PLL nor the regulator scale nor the over-drive bits may be written
 * with the PLL running; after the park every rate is a rise. Its own
 * header comment says the rest.
 *
 * The PLL ratio is searched at compile time under the chapter's limits
 * (RM0090 7.3.2): the input divided by M must land in 1..2 MHz (2 MHz
 * "to limit PLL jitter" - the search takes the smallest M, which is the
 * largest input the window allows), the VCO in 100..432 MHz, N in
 * 50..432, P in {2, 4, 6, 8}; an exact ratio or a compile error naming
 * the rule. Q, the 48 MHz output for USB OTG FS, SDIO and the RNG, is
 * the smallest divider that keeps VCO / Q at or below 48 MHz, and
 * `usb_hz` says what came out: 48 MHz exactly at 168 or 96 MHz, 45 MHz
 * at 180 (a USB program picks 168; the chapter's own choice).
 *
 * What is built: `hsi` (HSI undivided, 16 MHz - the reset state, the
 * one rate every header runs at with no ladder read), `hse` (the
 * crystal or the bypassed clock undivided), `pll_hsi` and `pll_hse` (the
 * PLL from either root). LSI, LSE and the SAI PLL are not roots this
 * task offers (ClockSource names none of them), and the AHB prescaler is
 * declared and refused: a divided `hsi` does not compile.
 *
 * Neither of the other two PLLs is a SYSCLK root, and neither is
 * therefore a Clock task's business. PLLI2S feeds the I2S kernel clock
 * alone and PLLSAI the display controller's pixel clock (and the audio
 * interface's), both off the same root and the same PLLM the main PLL
 * uses, so their verbs sit on `Rcc` - the block that owns PLLI2SCFGR,
 * PLLSAICFGR and the two selectors in RCC_DCKCFGR. stm32f4/ltdc.hpp
 * calls PLLSAI's; the audio PLL's are called by the program that uses
 * stm32f4/spi.hpp's I2s, which names them (docs/stm32f4/spi.md shows the
 * calls). Where the header declares no PLLI2SON or no PLLSAION that PLL
 * is not there and every one of its verbs answers false; and PLLSAI's R
 * output, the pixel clock's, exists only where a display does.
 *
 * Board facts the apps of this project state: 8 MHz from the ST-LINK's
 * MCO into HSE in bypass on the Nucleo-F446RE (UM1724 7.9.1, board
 * revision C-02 and up), an 8 MHz crystal on HSE on the STM32F429I-DISC1
 * (UM1670 7.12.1: X3 fitted, the MCO route's SB18 open - a bypass there
 * never sees HSERDY, measured), a 25 MHz crystal on the F411 black pill.
 *
 * Facts that shape the code (RM0090 7.2, 7.3; RM0383 6.2, 6.3):
 *  - out of reset the device runs HSI at 16 MHz as SYSCLK = HCLK =
 *    PCLK1 = PCLK2, FLASH_ACR.LATENCY 0, the accelerator off;
 *  - the HSE takes a crystal of 4..26 MHz or a bypassed clock of 1..50
 *    MHz (the datasheets' tables), HSEON then HSERDY; HSEBYP is written
 *    before HSEON;
 *  - PLLCFGR may be written only while the PLL is off (7.3.2); PLLON
 *    then PLLRDY;
 *  - 7.3.3: a SYSCLK switch takes effect only when the target is ready,
 *    and SWS reports which source is in force - init() waits for it;
 *    the APB prescaler cautions are the ceilings above;
 *  - 7.3.10 and its twins: a peripheral's enable bit needs a dummy read
 *    before the peripheral is used (ES0206 2.2.7, "Delay after an RCC
 *    peripheral clock enabling"); every bus-enable verb below reads the
 *    register back, which is that access.
 */
#pragma once

#include <stdint.h>

#include "stm32f4xx.h"

#include "stm32f4/device_tables.hpp"
#include "stm32f4/flash.hpp"
#include "stm32f4/pwr.hpp"
#include "stm32f4/watchdog_wait.hpp"
#include "util/clock.hpp"

namespace brio {

// ---- vocabulary -----------------------------------------------------------------

/// RCC_CFGR.SW / SWS encodings (7.3.3).
enum class SysclkSource : uint8_t { hsi = 0, hse = 1, pll = 2 };

/// The main PLL's fields (7.3.2): the input divider M (2..63), the VCO
/// multiplier N (50..432), the SYSCLK divider P (2, 4, 6, 8) and the
/// 48 MHz-domain divider Q (2..15). `m == 0` means "no configuration".
struct PllConfig {
    uint8_t m = 0;
    uint16_t n = 0;
    uint8_t p = 0;
    uint8_t q = 0;
    bool from_hse = false;
};

inline constexpr uint32_t pll_input_min_hz = 1'000'000u;
inline constexpr uint32_t pll_input_max_hz = 2'000'000u;
inline constexpr uint32_t pll_vco_min_hz = 100'000'000u;
inline constexpr uint32_t pll_vco_max_hz = 432'000'000u;
inline constexpr uint32_t pll_q_domain_max_hz = 48'000'000u;

/// The exact PLL ratio for `out_hz` from a `src_hz` root, or a config
/// with m == 0 when none exists under the limits. Smallest M first
/// (the largest legal input), then P ascending - the first exact N wins.
constexpr PllConfig pll_config_for(uint32_t src_hz, uint32_t out_hz, bool from_hse) {
    for (uint8_t m = 2; m <= 63; ++m) {
        if (src_hz % m != 0u) {
            continue;
        }
        const uint32_t in = src_hz / m;
        if (in < pll_input_min_hz || in > pll_input_max_hz) {
            continue;
        }
        for (uint8_t p = 2; p <= 8; p = static_cast<uint8_t>(p + 2)) {
            const uint32_t vco = out_hz * p;
            if (vco < pll_vco_min_hz || vco > pll_vco_max_hz) {
                continue;
            }
            if (vco % in != 0u) {
                continue;
            }
            const uint32_t n = vco / in;
            if (n < 50u || n > 432u) {
                continue;
            }
            uint8_t q = 2;
            while (q < 15 && vco / q > pll_q_domain_max_hz) {
                ++q;
            }
            return PllConfig{m, static_cast<uint16_t>(n), p, q, from_hse};
        }
    }
    return PllConfig{};
}

/// The audio PLL's fields (RM0090 7.3.23, RM0390 6.3.23, RM0383 6.3.22).
/// `m` is the input divider ON THE PARTS THAT HAVE ONE OF THEIR OWN
/// (`plli2s_has_m()`); where they have not, the audio PLL divides the MAIN
/// PLL's M and this field stays 0. `n` is the VCO multiplier (50..432), `r`
/// the I2S output divider (2..7); `q` (2..15) and `p` (2, 4, 6, 8) are the
/// other two outputs, written only where the header declares the field.
struct PllI2sConfig {
    uint8_t m = 0;
    uint16_t n = 0;
    uint8_t r = 0;
    uint8_t q = 0;
    uint8_t p = 0;
};

inline constexpr uint32_t plli2s_r_min = 2;
inline constexpr uint32_t plli2s_r_max = 7;

/// The R output a configuration produces from a `src_hz` root, with
/// `main_m` the main PLL's input divider for the parts whose audio PLL has
/// no M of its own. 0 when the configuration is empty.
constexpr uint32_t plli2s_r_hz(uint32_t src_hz, const PllI2sConfig& c, uint8_t main_m) {
    const uint8_t m = c.m != 0u ? c.m : main_m;
    if (m == 0u || c.n == 0u || c.r == 0u) {
        return 0u;
    }
    return (src_hz / m) * c.n / c.r;
}

/// The exact audio-PLL ratio for an R output of `out_hz`, under the main
/// PLL's own limits (the input 1..2 MHz, the VCO 100..432 MHz, N 50..432).
/// `m_fixed` names the input divider where the part has no PLLI2SM (pass
/// the main PLL's M); 0 lets the search choose one. `n == 0` when no exact
/// ratio exists - the caller then states a rate this root cannot make.
constexpr PllI2sConfig plli2s_config_for(uint32_t src_hz, uint32_t out_hz, uint8_t m_fixed = 0) {
    const uint8_t m_lo = m_fixed != 0u ? m_fixed : 2u;
    const uint8_t m_hi = m_fixed != 0u ? m_fixed : 63u;
    for (uint8_t m = m_lo; m <= m_hi; ++m) {
        if (m == 0u || src_hz % m != 0u) {
            continue;
        }
        const uint32_t in = src_hz / m;
        if (in < pll_input_min_hz || in > pll_input_max_hz) {
            continue;
        }
        for (uint8_t r = 2; r <= 7; ++r) {
            const uint32_t vco = out_hz * r;
            if (vco < pll_vco_min_hz || vco > pll_vco_max_hz || vco % in != 0u) {
                continue;
            }
            const uint32_t n = vco / in;
            if (n < 50u || n > 432u) {
                continue;
            }
            uint8_t q = 2;
            while (q < 15 && vco / q > pll_q_domain_max_hz) {
                ++q;
            }
            return PllI2sConfig{m_fixed != 0u ? uint8_t{0} : m, static_cast<uint16_t>(n), r, q, 2};
        }
    }
    return PllI2sConfig{};
}

/// The THIRD PLL's fields (RM0090 6.3.24), the one whose R output is the
/// display controller's pixel clock and whose Q output the audio
/// interface's. It has NO input divider of its own on any part of this
/// family: PLLM is the main PLL's, so the VCO input is whatever the
/// system clock already fixed. `n` is the VCO multiplier (50..432), `r`
/// the LCD output divider (2..7) and `q` the SAI one (2..15); `r` is
/// written only where the part declares the field (`pllsai_has_r()`).
struct PllSaiConfig {
    uint16_t n = 0;
    uint8_t q = 0;
    uint8_t r = 0;
};

inline constexpr uint32_t pllsai_r_min = 2;
inline constexpr uint32_t pllsai_r_max = 7;

/// RCC_DCKCFGR.PLLSAIDIVR - what the R output is divided by on its way
/// to LCD_CLK (6.3.25). The enumerator's value IS the divider, and the
/// register code is its log2 minus one.
enum class LcdClockDivider : uint8_t { div2 = 2, div4 = 4, div8 = 8, div16 = 16 };

constexpr uint8_t lcd_divider_code(LcdClockDivider d) {
    switch (d) {
        case LcdClockDivider::div2: return 0;
        case LcdClockDivider::div4: return 1;
        case LcdClockDivider::div8: return 2;
        default: return 3;
    }
}

/// The R output a configuration produces from a `src_hz` root, `main_m`
/// being the main PLL's input divider (this PLL has none of its own).
/// 0 when the configuration is empty.
constexpr uint32_t pllsai_r_hz(uint32_t src_hz, const PllSaiConfig& c, uint8_t main_m) {
    if (main_m == 0u || c.n == 0u || c.r == 0u) {
        return 0u;
    }
    return (src_hz / main_m) * c.n / c.r;
}

/// LCD_CLK: the R output over the DCKCFGR divider.
constexpr uint32_t lcd_clock_hz(uint32_t pllsai_r, LcdClockDivider d) {
    return pllsai_r / static_cast<uint32_t>(d);
}

/// A PLLSAI configuration and an LCD_CLK divider together: what a pixel
/// clock really takes, since the same rate is reachable through several
/// (N, R, divider) triples and only the triple is programmable.
struct LcdClockConfig {
    PllSaiConfig pll{};
    LcdClockDivider divider = LcdClockDivider::div2;
};

/// The exact triple for an LCD_CLK of `lcd_hz` off a `src_hz` root under
/// the main PLL's `main_m`, within the same VCO limits the other two
/// PLLs obey (the input 1..2 MHz, the VCO 100..432 MHz, N 50..432).
/// `pll.n == 0` when no exact triple exists - the caller then states a
/// pixel clock this root cannot make, and the driver refuses it rather
/// than running the panel a few per cent off.
constexpr LcdClockConfig lcd_clock_config_for(uint32_t src_hz, uint32_t lcd_hz, uint8_t main_m) {
    if (main_m == 0u || lcd_hz == 0u || src_hz % main_m != 0u) {
        return LcdClockConfig{};
    }
    const uint32_t in = src_hz / main_m;
    if (in < pll_input_min_hz || in > pll_input_max_hz) {
        return LcdClockConfig{};
    }
    constexpr LcdClockDivider dividers[] = {LcdClockDivider::div2, LcdClockDivider::div4,
                                            LcdClockDivider::div8, LcdClockDivider::div16};
    for (LcdClockDivider d : dividers) {
        const uint32_t r_out = lcd_hz * static_cast<uint32_t>(d);
        for (uint8_t r = 2; r <= 7; ++r) {
            const uint32_t vco = r_out * r;
            if (vco < pll_vco_min_hz || vco > pll_vco_max_hz || vco % in != 0u) {
                continue;
            }
            const uint32_t n = vco / in;
            if (n < 50u || n > 432u) {
                continue;
            }
            uint8_t q = 2;
            while (q < 15 && vco / q > pll_q_domain_max_hz) {
                ++q;
            }
            return LcdClockConfig{PllSaiConfig{static_cast<uint16_t>(n), q, r}, d};
        }
    }
    return LcdClockConfig{};
}

/// What the I2S kernel clock may be taken from. Which of the four a part
/// offers is `i2s_clock_select()`'s (stm32f4/device_tables.hpp): the parts
/// with RCC_CFGR.I2SSRC have the first two, the parts with the
/// RCC_DCKCFGR pair have all four.
enum class I2sSource : uint8_t {
    plli2s_r = 0,   ///< the audio PLL's R output
    ckin = 1,       ///< the I2S_CKIN pad, an external audio clock
    pll_r = 2,      ///< the MAIN PLL's R output
    root = 3,       ///< HSI or HSE, whichever PLLCFGR.PLLSRC names
};

/// The smallest power-of-two APB division (1, 2, 4, 8, 16) that keeps
/// `hclk / div` at or below `ceiling`; 0 when none does.
constexpr uint8_t apb_divider_for(uint32_t hclk, uint32_t ceiling) {
    for (uint8_t div = 1; div <= 16; div = static_cast<uint8_t>(div * 2)) {
        if (hclk / div <= ceiling) {
            return div;
        }
    }
    return 0;
}

/// RCC_CFGR.PPREx encoding of a divider (7.3.3): 0xx for 1, 100 for 2,
/// 101 for 4, 110 for 8, 111 for 16.
constexpr uint8_t ppre_code(uint8_t div) {
    switch (div) {
        case 1: return 0;
        case 2: return 4;
        case 4: return 5;
        case 8: return 6;
        case 16: return 7;
        default: return 0;
    }
}

/// The regulator scale `hclk` needs on this part - the lowest scale
/// whose ceiling covers it, over-drive counted where the part has it -
/// and whether over-drive is needed. `scale == scale3` with `known ==
/// false` means the ladder does not reach it.
struct RateRegime {
    bool known = false;
    VoltageScale scale = VoltageScale::scale3;
    bool over_drive = false;
};

constexpr RateRegime regime_for(uint32_t hclk) {
    constexpr SysclkLadder l = sysclk_ladder();
    RateRegime r{};
    if (!l.known) {
        return r;
    }
    if (l.scale3_hz != 0u && hclk <= l.scale3_hz) {
        return RateRegime{true, VoltageScale::scale3, false};
    }
    if (hclk <= l.scale2_hz) {
        return RateRegime{true, VoltageScale::scale2, false};
    }
    if (hclk <= l.scale1_hz) {
        return RateRegime{true, VoltageScale::scale1, false};
    }
    if (l.od_scale1_hz != 0u && hclk <= l.od_scale1_hz) {
        return RateRegime{true, VoltageScale::scale1, true};
    }
    return r;
}

// ---- the RCC resource -----------------------------------------------------------

/// The reset and clock control block as a monostate resource.
struct Rcc {
    Rcc() = delete;

    /// Bounded waits on a ready flag: the HSI is ready in microseconds,
    /// a crystal in up to a couple of milliseconds, the PLL in hundreds
    /// of microseconds; a million iterations at the 16 MHz reset rate is
    /// hundreds of milliseconds, and about 1.5 s for hse_wait_ready(),
    /// whose polls call the watchdog's serve() (about 25 cycles each) - a
    /// hardware fault, not a slow start.
    static constexpr uint32_t ready_spins = 1'000'000u;

    // ---- HSI (7.3.1) --------------------------------------------------------------
    static void hsi_enable(bool on) { bit(RCC->CR, RCC_CR_HSION, on); }
    static bool hsi_ready() { return (RCC->CR & RCC_CR_HSIRDY) != 0u; }
    static bool hsi_wait_ready() { return wait(RCC->CR, RCC_CR_HSIRDY, true); }

    // ---- HSE (7.3.1): crystal or bypassed clock ---------------------------------
    /// HSEBYP is written before HSEON (7.3.1: bypass "can be written
    /// only if the HSE oscillator is disabled").
    static void hse_enable(bool on, bool bypass) {
        if (on) {
            bit(RCC->CR, RCC_CR_HSEBYP, bypass);
            RCC->CR |= RCC_CR_HSEON;
        } else {
            RCC->CR &= ~RCC_CR_HSEON;
        }
    }
    static bool hse_ready() { return (RCC->CR & RCC_CR_HSERDY) != 0u; }
    /// Bounded wait for HSERDY (ready_spins polls), a running watchdog
    /// served meanwhile (stm32f4/watchdog_wait.hpp): a crystal or a clock
    /// that never comes makes this wait the long one of the clock init.
    /// Ended by `watch` too (Unwatched, stm32f4/pwr.hpp), as pll_wait()
    /// and sysclk_wait() are.
    template <typename Watch = Unwatched>
    static bool hse_wait_ready(Watch watch = {}) {
        if (hse_ready()) {
            return true;
        }
        WatchdogDuringWait w;
        for (uint32_t spins = 0; spins < ready_spins; ++spins) {
            if (hse_ready()) {
                return true;
            }
            if (watch.fell()) {
                return false;
            }
            if (!w.serve()) {
                return false;
            }
        }
        return false;
    }
    static bool hse_bypassed() { return (RCC->CR & RCC_CR_HSEBYP) != 0u; }

    /// The clock security system on the HSE (7.2.7): an HSE failure then
    /// switches SYSCLK to HSI and raises the CSS interrupt on the NMI.
    static void css(bool on) { bit(RCC->CR, RCC_CR_CSSON, on); }
    /// Whether the security system has detected a failure (CIR.CSSF), and
    /// its clear (CIR.CSSC, write 1; the interrupt enables beside it are
    /// written back as they stand and the other clear bits as 0). The NMI
    /// runs again and again until the flag is cleared (7.2.7's note).
    static bool css_failed() { return (RCC->CIR & RCC_CIR_CSSF) != 0u; }
    static void clear_css() { RCC->CIR = (RCC->CIR & css_cir_enables) | RCC_CIR_CSSC; }
    static constexpr uint32_t css_cir_enables = 0x00007F00u;   // the seven ready-interrupt enables

    // ---- LSI (7.2.8, 7.3.21): the low-speed RC, 32 kHz nominal -----------------
    //
    // Not a SYSCLK root and not a Clock task's business: this oscillator
    // is what the independent watchdog counts and what the RTC may run
    // on, so the verbs live here (the block's owner) and the chapters
    // above call them. IT SITS IN RCC_CSR, whose top eight bits are the
    // RESET FLAGS (stm32f4/reset.hpp): every write here is a
    // read-modify-write that leaves them alone, which is safe because
    // RMVF reads as zero and writing zero to it has no effect.
    //
    // LSIRDY is not a witness of LSION alone: a started IWDG forces the
    // oscillator on (7.2.9) and so does an RTC whose clock select names
    // it, and neither sets LSION.
    static void lsi_enable(bool on) { bit(RCC->CSR, RCC_CSR_LSION, on); }
    static bool lsi_enabled() { return (RCC->CSR & RCC_CSR_LSION) != 0u; }
    static bool lsi_ready() { return (RCC->CSR & RCC_CSR_LSIRDY) != 0u; }
    static bool lsi_wait_ready() { return wait(RCC->CSR, RCC_CSR_LSIRDY, true); }

    // ---- the main PLL (7.3.2) -------------------------------------------------------
    static void pll_enable(bool on) { bit(RCC->CR, RCC_CR_PLLON, on); }
    static bool pll_ready() { return (RCC->CR & RCC_CR_PLLRDY) != 0u; }
    template <typename Watch = Unwatched>
    static bool pll_wait(bool ready, Watch watch = {}) { return wait(RCC->CR, RCC_CR_PLLRDY, ready, watch); }

    /// Write PLLCFGR from a configuration. Refused (false, nothing
    /// written) while the PLL is on - 7.3.2 allows the write only then -
    /// or when the config is empty. The R field, where the header has
    /// one (the F446's I2S/SAI/SPDIF divider), is written at its reset
    /// value 2; the reserved top bits elsewhere are kept.
    static bool pll_configure(const PllConfig& c) {
        if (c.m == 0u || (RCC->CR & RCC_CR_PLLON) != 0u) {
            return false;
        }
        uint32_t v = (static_cast<uint32_t>(c.m) << RCC_PLLCFGR_PLLM_Pos) |
                     (static_cast<uint32_t>(c.n) << RCC_PLLCFGR_PLLN_Pos) |
                     (static_cast<uint32_t>((c.p >> 1) - 1u) << RCC_PLLCFGR_PLLP_Pos) |
                     (static_cast<uint32_t>(c.q) << RCC_PLLCFGR_PLLQ_Pos) |
                     (c.from_hse ? RCC_PLLCFGR_PLLSRC_HSE : 0u);
#if defined(RCC_PLLCFGR_PLLR)
        v |= 2u << RCC_PLLCFGR_PLLR_Pos;
#else
        v |= RCC->PLLCFGR & 0xF0000000u;
#endif
        RCC->PLLCFGR = v;
        return true;
    }

    // ---- the audio PLL (7.3.23) and the I2S clock select (7.3.3, 6.3.24) -------------
    //
    // A SECOND PLL off the SAME root as the main one (PLLCFGR.PLLSRC picks
    // HSI or HSE for both), whose R output is what an I2S divides. It is
    // the I2S chapter's clock and nothing else's here, so the verbs sit
    // with the block that owns the registers, and a program using
    // stm32f4/spi.hpp's I2s calls them. Absent on the parts whose header declares no PLLI2SON, where
    // every verb below answers false and writes nothing.
    static void plli2s_enable(bool on) {
#if defined(RCC_CR_PLLI2SON)
        bit(RCC->CR, RCC_CR_PLLI2SON, on);
#else
        (void)on;
#endif
    }
    static bool plli2s_ready() {
#if defined(RCC_CR_PLLI2SRDY)
        return (RCC->CR & RCC_CR_PLLI2SRDY) != 0u;
#else
        return false;
#endif
    }
    static bool plli2s_wait(bool ready) {
#if defined(RCC_CR_PLLI2SRDY)
        return wait(RCC->CR, RCC_CR_PLLI2SRDY, ready);
#else
        return !ready;
#endif
    }

    /// Write PLLI2SCFGR from a configuration. Refused (false, nothing
    /// written) while the audio PLL is on - the chapter allows the write
    /// only then - when the configuration is empty, and when the part has
    /// an input divider of its own but the caller named none. The fields
    /// the header does not declare are not written: on the F42x/F43x class
    /// there is no M (the main PLL's is used) and no P.
    static bool plli2s_configure(const PllI2sConfig& c) {
#if defined(RCC_CR_PLLI2SON)
        if (c.n == 0u || c.r == 0u || (RCC->CR & RCC_CR_PLLI2SON) != 0u) {
            return false;
        }
        if (plli2s_has_m() != (c.m != 0u)) {
            return false;
        }
        uint32_t v = (static_cast<uint32_t>(c.n) << RCC_PLLI2SCFGR_PLLI2SN_Pos) |
                     (static_cast<uint32_t>(c.r) << RCC_PLLI2SCFGR_PLLI2SR_Pos);
#if defined(RCC_PLLI2SCFGR_PLLI2SM_Pos)
        v |= static_cast<uint32_t>(c.m) << RCC_PLLI2SCFGR_PLLI2SM_Pos;
#endif
#if defined(RCC_PLLI2SCFGR_PLLI2SQ_Pos)
        v |= static_cast<uint32_t>(c.q == 0u ? 2u : c.q) << RCC_PLLI2SCFGR_PLLI2SQ_Pos;
#endif
#if defined(RCC_PLLI2SCFGR_PLLI2SP_Pos)
        v |= static_cast<uint32_t>(((c.p == 0u ? 2u : c.p) >> 1) - 1u) << RCC_PLLI2SCFGR_PLLI2SP_Pos;
#endif
        RCC->PLLI2SCFGR = v;
        return true;
#else
        (void)c;
        return false;
#endif
    }

    /// What PLLI2SCFGR holds now (m stays 0 where the part has no PLLI2SM).
    static PllI2sConfig plli2s_config() {
        PllI2sConfig c{};
#if defined(RCC_CR_PLLI2SON)
        const uint32_t v = RCC->PLLI2SCFGR;
        c.n = static_cast<uint16_t>((v & RCC_PLLI2SCFGR_PLLI2SN_Msk) >> RCC_PLLI2SCFGR_PLLI2SN_Pos);
        c.r = static_cast<uint8_t>((v & RCC_PLLI2SCFGR_PLLI2SR_Msk) >> RCC_PLLI2SCFGR_PLLI2SR_Pos);
#if defined(RCC_PLLI2SCFGR_PLLI2SM_Pos)
        c.m = static_cast<uint8_t>((v & RCC_PLLI2SCFGR_PLLI2SM_Msk) >> RCC_PLLI2SCFGR_PLLI2SM_Pos);
#endif
#if defined(RCC_PLLI2SCFGR_PLLI2SQ_Pos)
        c.q = static_cast<uint8_t>((v & RCC_PLLI2SCFGR_PLLI2SQ_Msk) >> RCC_PLLI2SCFGR_PLLI2SQ_Pos);
#endif
#if defined(RCC_PLLI2SCFGR_PLLI2SP_Pos)
        c.p = static_cast<uint8_t>(
            (((v & RCC_PLLI2SCFGR_PLLI2SP_Msk) >> RCC_PLLI2SCFGR_PLLI2SP_Pos) + 1u) * 2u);
#endif
#endif
        return c;
    }

    /// The main PLL's own input divider, for the parts whose audio PLL
    /// shares it.
    static uint8_t pll_m() {
        return static_cast<uint8_t>((RCC->PLLCFGR & RCC_PLLCFGR_PLLM_Msk) >> RCC_PLLCFGR_PLLM_Pos);
    }

    /// Point an I2S kernel clock at a source. `on_apb2` names WHICH
    /// selector on a part with the RCC_DCKCFGR pair, where the numbering
    /// is by BUS: I2S1SRC serves the APB1 instances and I2S2SRC the APB2
    /// ones. On a part with RCC_CFGR.I2SSRC there is one selector for
    /// every instance and the argument is ignored; only `plli2s_r` and
    /// `ckin` exist there, and the other two are refused. Refused whole
    /// where the part's selector is one this stratum has not read
    /// (`I2sClockSelect::dckcfgr_one`, the F410's four codes) or has none.
    static bool i2s_source(I2sSource s, bool on_apb2 = false) {
#if defined(RCC_DCKCFGR_I2S1SRC)
        const uint32_t code = static_cast<uint32_t>(s);
        if (on_apb2) {
            RCC->DCKCFGR = (RCC->DCKCFGR & ~RCC_DCKCFGR_I2S2SRC_Msk) |
                           (code << RCC_DCKCFGR_I2S2SRC_Pos);
        } else {
            RCC->DCKCFGR = (RCC->DCKCFGR & ~RCC_DCKCFGR_I2S1SRC_Msk) |
                           (code << RCC_DCKCFGR_I2S1SRC_Pos);
        }
        return true;
#elif defined(RCC_CFGR_I2SSRC)
        (void)on_apb2;
        if (s != I2sSource::plli2s_r && s != I2sSource::ckin) {
            return false;
        }
        bit(RCC->CFGR, RCC_CFGR_I2SSRC, s == I2sSource::ckin);
        return true;
#else
        (void)s;
        (void)on_apb2;
        return false;
#endif
    }

    static I2sSource i2s_source(bool on_apb2 = false) {
#if defined(RCC_DCKCFGR_I2S1SRC)
        const uint32_t v = RCC->DCKCFGR;
        const uint32_t code = on_apb2 ? ((v & RCC_DCKCFGR_I2S2SRC_Msk) >> RCC_DCKCFGR_I2S2SRC_Pos)
                                      : ((v & RCC_DCKCFGR_I2S1SRC_Msk) >> RCC_DCKCFGR_I2S1SRC_Pos);
        return static_cast<I2sSource>(code);
#elif defined(RCC_CFGR_I2SSRC)
        (void)on_apb2;
        return (RCC->CFGR & RCC_CFGR_I2SSRC) != 0u ? I2sSource::ckin : I2sSource::plli2s_r;
#else
        (void)on_apb2;
        return I2sSource::plli2s_r;
#endif
    }

    // ---- the third PLL and the pixel clock (6.3.24, 6.3.25) --------------------------
    //
    // PLLSAI sits beside the audio PLL on the same root and the same
    // PLLM, and its R output over DCKCFGR.PLLSAIDIVR is LCD_CLK - the
    // one clock the display controller counts pixels on. The verbs sit
    // with the block that owns the registers, as the audio PLL's do, and
    // stm32f4/ltdc.hpp is what calls them. Absent where the header
    // declares no PLLSAION, and the R half absent again on the part that
    // has this PLL for its audio interface alone: every verb below then
    // answers false and writes nothing.
    static void pllsai_enable(bool on) {
#if defined(RCC_CR_PLLSAION)
        bit(RCC->CR, RCC_CR_PLLSAION, on);
#else
        (void)on;
#endif
    }
    static bool pllsai_ready() {
#if defined(RCC_CR_PLLSAIRDY)
        return (RCC->CR & RCC_CR_PLLSAIRDY) != 0u;
#else
        return false;
#endif
    }
    static bool pllsai_wait(bool ready) {
#if defined(RCC_CR_PLLSAIRDY)
        return wait(RCC->CR, RCC_CR_PLLSAIRDY, ready);
#else
        return !ready;
#endif
    }

    /// Write PLLSAICFGR from a configuration. Refused (false, nothing
    /// written) while the PLL is on - 6.3.24 allows the write only then -
    /// when N is out of the chapter's 50..432, and when R is asked for on
    /// a part whose PLL has no R output.
    static bool pllsai_configure(const PllSaiConfig& c) {
#if defined(RCC_CR_PLLSAION)
        if (c.n < 50u || c.n > 432u || (RCC->CR & RCC_CR_PLLSAION) != 0u) {
            return false;
        }
        if (c.r != 0u && (c.r < 2u || c.r > 7u)) {
            return false;
        }
        if (c.r != 0u && !pllsai_has_r()) {
            return false;
        }
        uint32_t v = static_cast<uint32_t>(c.n) << RCC_PLLSAICFGR_PLLSAIN_Pos;
#if defined(RCC_PLLSAICFGR_PLLSAIQ_Pos)
        v |= static_cast<uint32_t>(c.q == 0u ? 2u : c.q) << RCC_PLLSAICFGR_PLLSAIQ_Pos;
#endif
#if defined(RCC_PLLSAICFGR_PLLSAIR_Pos)
        v |= static_cast<uint32_t>(c.r == 0u ? 2u : c.r) << RCC_PLLSAICFGR_PLLSAIR_Pos;
#endif
        RCC->PLLSAICFGR = v;
        return true;
#else
        (void)c;
        return false;
#endif
    }

    /// What PLLSAICFGR holds now (r stays 0 where the part has no R
    /// output).
    static PllSaiConfig pllsai_config() {
        PllSaiConfig c{};
#if defined(RCC_CR_PLLSAION)
        const uint32_t v = RCC->PLLSAICFGR;
        c.n = static_cast<uint16_t>((v & RCC_PLLSAICFGR_PLLSAIN_Msk) >> RCC_PLLSAICFGR_PLLSAIN_Pos);
#if defined(RCC_PLLSAICFGR_PLLSAIQ_Pos)
        c.q = static_cast<uint8_t>((v & RCC_PLLSAICFGR_PLLSAIQ_Msk) >> RCC_PLLSAICFGR_PLLSAIQ_Pos);
#endif
#if defined(RCC_PLLSAICFGR_PLLSAIR_Pos)
        c.r = static_cast<uint8_t>((v & RCC_PLLSAICFGR_PLLSAIR_Msk) >> RCC_PLLSAICFGR_PLLSAIR_Pos);
#endif
#endif
        return c;
    }

    /// RCC_DCKCFGR.PLLSAIDIVR, the last division on the way to LCD_CLK.
    /// 6.3.25 asks for it to be written with the PLL off, which is
    /// refused here rather than trusted.
    static bool lcd_clock_divider(LcdClockDivider d) {
#if defined(RCC_DCKCFGR_PLLSAIDIVR)
        if ((RCC->CR & RCC_CR_PLLSAION) != 0u) {
            return false;
        }
        RCC->DCKCFGR = (RCC->DCKCFGR & ~RCC_DCKCFGR_PLLSAIDIVR_Msk) |
                       (static_cast<uint32_t>(lcd_divider_code(d)) << RCC_DCKCFGR_PLLSAIDIVR_Pos);
        return true;
#else
        (void)d;
        return false;
#endif
    }

    static LcdClockDivider lcd_clock_divider() {
#if defined(RCC_DCKCFGR_PLLSAIDIVR)
        switch ((RCC->DCKCFGR & RCC_DCKCFGR_PLLSAIDIVR_Msk) >> RCC_DCKCFGR_PLLSAIDIVR_Pos) {
            case 0: return LcdClockDivider::div2;
            case 1: return LcdClockDivider::div4;
            case 2: return LcdClockDivider::div8;
            default: return LcdClockDivider::div16;
        }
#else
        return LcdClockDivider::div2;
#endif
    }

    /**
     * The FMPI2C1 kernel-clock multiplexer, on the parts that carry that
     * block: RCC_DCKCFGR2's FMPI2C1SEL (RM0390 6.3.27, where ST spells the
     * field "I2C4 kernel clock source selection" - I2C4 and FMPI2C1 being
     * one peripheral under two names, ES0298 2.12.10).
     *
     * `code` is the field's own: 0 the peripheral's APB clock, 1 SYSCLK, 2
     * the HSI, 3 the APB clock again ("same as 00"). Two bits, so no code
     * is refused here; what a driver may name is its own enum's business
     * (stm32f4/fmpi2c.hpp's FmpI2cClock). False - nothing written - on a
     * part with no such peripheral.
     */
    static bool fmpi2c_kernel_clock(uint8_t code) {
#if defined(RCC_DCKCFGR2_FMPI2C1SEL)
        RCC->DCKCFGR2 = (RCC->DCKCFGR2 & ~RCC_DCKCFGR2_FMPI2C1SEL_Msk) |
                        ((static_cast<uint32_t>(code) & 0x3u) << RCC_DCKCFGR2_FMPI2C1SEL_Pos);
        return true;
#else
        (void)code;
        return false;
#endif
    }

    static uint8_t fmpi2c_kernel_clock() {
#if defined(RCC_DCKCFGR2_FMPI2C1SEL)
        return static_cast<uint8_t>((RCC->DCKCFGR2 & RCC_DCKCFGR2_FMPI2C1SEL_Msk) >>
                                    RCC_DCKCFGR2_FMPI2C1SEL_Pos);
#else
        return 0;
#endif
    }

    // ---- SYSCLK (7.3.3) --------------------------------------------------------------
    static void sysclk_select(SysclkSource s) {
        RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW_Msk) | (static_cast<uint32_t>(s) << RCC_CFGR_SW_Pos);
    }
    static SysclkSource sysclk_status() {
        return static_cast<SysclkSource>((RCC->CFGR & RCC_CFGR_SWS_Msk) >> RCC_CFGR_SWS_Pos);
    }
    template <typename Watch = Unwatched>
    static bool sysclk_wait(SysclkSource s, Watch watch = {}) {
        for (uint32_t spins = 0; spins < ready_spins; ++spins) {
            if (sysclk_status() == s) {
                return true;
            }
            if (watch.fell()) {
                return false;
            }
        }
        return false;
    }

    // ---- the bus prescalers (7.3.3) ----------------------------------------------------
    /// HPRE at 1 (0xxx), PPRE1 and PPRE2 from their dividers. A divider
    /// ppre_code() does not know is written as 1.
    static void bus_prescalers(uint8_t apb1_div, uint8_t apb2_div) {
        RCC->CFGR = (RCC->CFGR & ~(RCC_CFGR_HPRE_Msk | RCC_CFGR_PPRE1_Msk | RCC_CFGR_PPRE2_Msk)) |
                    (static_cast<uint32_t>(ppre_code(apb1_div)) << RCC_CFGR_PPRE1_Pos) |
                    (static_cast<uint32_t>(ppre_code(apb2_div)) << RCC_CFGR_PPRE2_Pos);
    }
    static uint8_t apb1_divider() { return divider_of((RCC->CFGR & RCC_CFGR_PPRE1_Msk) >> RCC_CFGR_PPRE1_Pos); }
    static uint8_t apb2_divider() { return divider_of((RCC->CFGR & RCC_CFGR_PPRE2_Msk) >> RCC_CFGR_PPRE2_Pos); }
    static bool ahb_undivided() { return (RCC->CFGR & RCC_CFGR_HPRE_3) == 0u; }

    // ---- RCC_DCKCFGR.TIMPRE (7.3.24) -----------------------------------------------
    /// THE TIMERS' OWN PRESCALER RULE, and the one thing in this block
    /// that is not the timers' chapter's: a timer counts HCLK when its APB
    /// prescaler is 1, and TWICE its APB clock when it is divided - unless
    /// this bit is set, and then it counts HCLK at a prescaler of 1 OR 2
    /// and four times PCLK beyond. Clear out of reset, and absent
    /// altogether on the F405/F407/F415/F417 headers, where the reader
    /// answers false and the setter writes nothing. What the bit means for
    /// a given instance is stm32f4/tim.hpp's `tim_clock_hz()`.
    static void timpre(bool on) {
#if defined(RCC_DCKCFGR_TIMPRE)
        bit(RCC->DCKCFGR, RCC_DCKCFGR_TIMPRE, on);
#else
        (void)on;
#endif
    }
    static bool timpre() {
#if defined(RCC_DCKCFGR_TIMPRE)
        return (RCC->DCKCFGR & RCC_DCKCFGR_TIMPRE) != 0u;
#else
        return false;
#endif
    }

    // ---- MCO (7.3.3): the two clock outputs -------------------------------------------
    /// MCO1 on PA8: 00 HSI, 01 LSE, 10 HSE, 11 PLL; the prescaler 1..5
    /// (codes 0xx = 1, 100..111 = 2..5). The pad is the caller's.
    static bool mco1(uint8_t source_code, uint8_t div) {
        if (source_code > 3u || div == 0u || div > 5u) {
            return false;
        }
        const uint32_t pre = div == 1u ? 0u : (4u + (div - 2u));
        RCC->CFGR = (RCC->CFGR & ~(RCC_CFGR_MCO1_Msk | RCC_CFGR_MCO1PRE_Msk)) |
                    (static_cast<uint32_t>(source_code) << RCC_CFGR_MCO1_Pos) |
                    (pre << RCC_CFGR_MCO1PRE_Pos);
        return true;
    }
    /// MCO2 on PC9: 00 SYSCLK, 01 PLLI2S, 10 HSE, 11 PLL; the same
    /// prescaler. The F410/F412 class has MCO1 alone, and the header
    /// says so by declaring no MCO2 field.
#if defined(RCC_CFGR_MCO2)
    static bool mco2(uint8_t source_code, uint8_t div) {
        if (source_code > 3u || div == 0u || div > 5u) {
            return false;
        }
        const uint32_t pre = div == 1u ? 0u : (4u + (div - 2u));
        RCC->CFGR = (RCC->CFGR & ~(RCC_CFGR_MCO2_Msk | RCC_CFGR_MCO2PRE_Msk)) |
                    (static_cast<uint32_t>(source_code) << RCC_CFGR_MCO2_Pos) |
                    (pre << RCC_CFGR_MCO2PRE_Pos);
        return true;
    }
#endif
    static constexpr uint8_t mco1_hsi_code = 0;
    static constexpr uint8_t mco1_lse_code = 1;
    static constexpr uint8_t mco1_hse_code = 2;
    static constexpr uint8_t mco1_pll_code = 3;
    static constexpr uint8_t mco2_sysclk_code = 0;
    static constexpr uint8_t mco2_hse_code = 2;
    static constexpr uint8_t mco2_pll_code = 3;

    // ---- peripheral clock enables (7.3.10 .. 7.3.14) and resets (7.3.5 .. 7.3.9) ------
    /// Each enable verb reads its register back: the dummy access ES0206
    /// 2.2.7 asks for between the enable and the first register write.
    static void io_clock(char port, bool on) {
        bit(RCC->AHB1ENR, gpio_port_clock_mask(port), on);
        (void)RCC->AHB1ENR;
    }
    static bool io_clock(char port) {
        const uint32_t m = gpio_port_clock_mask(port);
        return m != 0u && (RCC->AHB1ENR & m) == m;
    }
    static void ahb1_clock(uint32_t mask, bool on) { bit(RCC->AHB1ENR, mask, on); (void)RCC->AHB1ENR; }
    static bool ahb1_clock(uint32_t mask) { return (RCC->AHB1ENR & mask) == mask; }
    /// Whether an AHB1 clock runs while the core sleeps (6.3.15, 7.3.15:
    /// AHB1LPENR, whose bits stand where AHB1ENR's do and are set at reset).
    static void ahb1_sleep_clock(uint32_t mask, bool on) { bit(RCC->AHB1LPENR, mask, on); }
    static bool ahb1_sleep_clock(uint32_t mask) { return (RCC->AHB1LPENR & mask) == mask; }
    // AHB2 and AHB3 exist where the header declares an enable bit on
    // them (the F410 has neither bus; the F401/F411 have AHB2 for the
    // OTG FS alone; AHB3 carries the external memory controller and, on
    // the F446, the QUADSPI): the guards ask the header, as the reserve's
    // rule wants a presence question asked.
#if defined(RCC_AHB2ENR_OTGFSEN) || defined(RCC_AHB2ENR_DCMIEN) || defined(RCC_AHB2ENR_RNGEN)
    static void ahb2_clock(uint32_t mask, bool on) { bit(RCC->AHB2ENR, mask, on); (void)RCC->AHB2ENR; }
    static bool ahb2_clock(uint32_t mask) { return (RCC->AHB2ENR & mask) == mask; }
    static void ahb2_reset(uint32_t mask) { RCC->AHB2RSTR |= mask; RCC->AHB2RSTR &= ~mask; }
#endif
#if defined(RCC_AHB3ENR_FMCEN) || defined(RCC_AHB3ENR_FSMCEN) || defined(RCC_AHB3ENR_QSPIEN)
    static void ahb3_clock(uint32_t mask, bool on) { bit(RCC->AHB3ENR, mask, on); (void)RCC->AHB3ENR; }
    static bool ahb3_clock(uint32_t mask) { return (RCC->AHB3ENR & mask) == mask; }
    static void ahb3_reset(uint32_t mask) { RCC->AHB3RSTR |= mask; RCC->AHB3RSTR &= ~mask; }
#endif
    static void apb1_clock(uint32_t mask, bool on) { bit(RCC->APB1ENR, mask, on); (void)RCC->APB1ENR; }
    static bool apb1_clock(uint32_t mask) { return (RCC->APB1ENR & mask) == mask; }
    static void apb2_clock(uint32_t mask, bool on) { bit(RCC->APB2ENR, mask, on); (void)RCC->APB2ENR; }
    static bool apb2_clock(uint32_t mask) { return (RCC->APB2ENR & mask) == mask; }

    /// Pulse a peripheral's reset line: every register of the block to
    /// its reset value, the bus clock untouched.
    static void ahb1_reset(uint32_t mask) { RCC->AHB1RSTR |= mask; RCC->AHB1RSTR &= ~mask; }
    static void apb1_reset(uint32_t mask) { RCC->APB1RSTR |= mask; RCC->APB1RSTR &= ~mask; }
    static void apb2_reset(uint32_t mask) { RCC->APB2RSTR |= mask; RCC->APB2RSTR &= ~mask; }

private:
    static void bit(volatile uint32_t& r, uint32_t mask, bool on) {
        if (on) {
            r |= mask;
        } else {
            r &= ~mask;
        }
    }
    template <typename Watch = Unwatched>
    static bool wait(volatile uint32_t& r, uint32_t mask, bool set, Watch watch = {}) {
        for (uint32_t spins = 0; spins < ready_spins; ++spins) {
            if (((r & mask) != 0u) == set) {
                return true;
            }
            if (watch.fell()) {
                return false;
            }
        }
        return false;
    }
    static uint8_t divider_of(uint32_t code) {
        return code < 4u ? 1u : static_cast<uint8_t>(2u << (code - 4u));
    }
};

// ---- the clock TASK -------------------------------------------------------------------

/// The root a Clock task runs SYSCLK from.
enum class ClockSource : uint8_t {
    hsi,        ///< HSI undivided: 16 MHz, the reset state
    hse,        ///< the HSE root undivided (crystal or bypass)
    pll_hsi,    ///< the main PLL fed by HSI
    pll_hse,    ///< the main PLL fed by HSE
};

/// How the HSE pins are used: a crystal between OSC_IN and OSC_OUT, or
/// an external clock into OSC_IN (HSEBYP).
enum class HseMode : uint8_t { crystal, bypass };

inline constexpr uint32_t hsi_hz = 16'000'000u;
inline constexpr uint32_t hse_crystal_min_hz = 4'000'000u;
inline constexpr uint32_t hse_crystal_max_hz = 26'000'000u;
inline constexpr uint32_t hse_bypass_min_hz = 1'000'000u;
inline constexpr uint32_t hse_bypass_max_hz = 50'000'000u;

/// THE APB DIVIDER RULE, in one place: the smallest power-of-two division
/// that keeps a bus under its ceiling, and 1 at or below the 16 MHz reset
/// rate (where no ladder is consulted, so a part whose ceilings the
/// reserve does not know still runs). `Clock` folds it into `apb1_div` and
/// `apb2_div`; a driver the dynamic clock below asks and tells calls it
/// with the NEW rate, never reading the RCC (at prepare() it still holds
/// the old divider, and after a crystal's failure it holds the divider of
/// the rate that failed until the forced commit).
constexpr uint8_t apb_divider_at(uint32_t hclk, bool on_apb2) {
    if (hclk <= hsi_hz) {
        return 1;
    }
    constexpr SysclkLadder l = sysclk_ladder();
    return apb_divider_for(hclk, on_apb2 ? l.apb2_max_hz : l.apb1_max_hz);
}

/// The bus rate that follows from it. Zero where no divider keeps the bus
/// in range, which `Clock`'s own static_assert refuses at compile time.
constexpr uint32_t apb_hz_at(uint32_t hclk, bool on_apb2) {
    const uint8_t div = apb_divider_at(hclk, on_apb2);
    return div == 0u ? 0u : hclk / div;
}

/**
 * Clock<source, hz, hse_hz, hse_mode>: the static main clock.
 *
 *   using SysClock = brio::Clock<brio::ClockSource::pll_hse, 180'000'000,
 *                                8'000'000, brio::HseMode::bypass>;
 *   constexpr SysClock clock;
 *   SysClock::init();                 // false: a root did not come up
 *
 * `hz` is SYSCLK = HCLK; `pclk1_hz` and `pclk2_hz` the two APB rates the
 * task derives; `usb_hz` what the PLL's Q output gives (0 without the
 * PLL). All constexpr, so every divisor built from them folds.
 */
template <ClockSource src, uint32_t sys_hz, uint32_t hse_hz = 0, HseMode hse_mode = HseMode::crystal>
struct Clock {
    static constexpr ClockSource source = src;
    static constexpr uint32_t hz = sys_hz;
    static constexpr bool is_static = true;

    static constexpr bool uses_hse = src == ClockSource::hse || src == ClockSource::pll_hse;
    static constexpr bool uses_pll = src == ClockSource::pll_hsi || src == ClockSource::pll_hse;
    static constexpr uint32_t root_hz = uses_hse ? hse_hz : hsi_hz;

    static_assert(!uses_hse || hse_hz != 0u,
                  "brio Clock: an HSE root needs its rate as the third argument");
    static_assert(!uses_hse || hse_mode == HseMode::bypass ||
                      (hse_hz >= hse_crystal_min_hz && hse_hz <= hse_crystal_max_hz),
                  "brio Clock: an HSE crystal is 4..26 MHz on this family (the datasheets)");
    static_assert(!uses_hse || hse_mode == HseMode::crystal ||
                      (hse_hz >= hse_bypass_min_hz && hse_hz <= hse_bypass_max_hz),
                  "brio Clock: a bypassed HSE clock is 1..50 MHz on this family (the datasheets)");
    static_assert(src != ClockSource::hsi || sys_hz == hsi_hz,
                  "brio Clock: the hsi root runs 16 MHz undivided - the AHB prescaler is "
                  "declared and not built");
    static_assert(src != ClockSource::hse || sys_hz == hse_hz,
                  "brio Clock: the hse root runs the HSE rate undivided");

    static constexpr PllConfig pll = uses_pll ? pll_config_for(root_hz, sys_hz, src == ClockSource::pll_hse)
                                              : PllConfig{};
    static_assert(!uses_pll || pll.m != 0u,
                  "brio Clock: no exact PLL ratio for this rate (RM0090 7.3.2: input / M "
                  "in 1..2 MHz, VCO in 100..432 MHz, N in 50..432, P in {2, 4, 6, 8})");

    /// The Q output (USB OTG FS, SDIO, RNG): 48 MHz when the ratio has it.
    static constexpr uint32_t usb_hz = uses_pll ? (root_hz / pll.m) * pll.n / pll.q : 0u;

    /// A rate at or below the 16 MHz reset rate runs as the reset state
    /// does - scale untouched, zero wait states, undivided buses - on any
    /// root and any header; only a rate above it needs the part's ladder.
    static constexpr bool needs_ladder = sys_hz > hsi_hz;

    static constexpr RateRegime regime = regime_for(sys_hz);
    static_assert(!needs_ladder || regime.known,
                  "brio Clock: this rate is above what the reserve's ladder knows for this "
                  "part (stm32f4/device_tables.hpp: the ladders read are the F405, F42x/F43x, "
                  "F446 and F411 classes'), or above the part's ceiling");
    static constexpr uint8_t wait_states = needs_ladder ? flash_wait_states_for(sys_hz) : 0u;
    static_assert(wait_states != 0xFFu, "brio Clock: no wait-state band for this rate");

    static constexpr SysclkLadder ladder = sysclk_ladder();
    static constexpr uint8_t apb1_div = apb_divider_at(sys_hz, false);
    static constexpr uint8_t apb2_div = apb_divider_at(sys_hz, true);
    static_assert(apb1_div != 0u && apb2_div != 0u, "brio Clock: no APB divider keeps the buses in range");

    /// The two APB rates, the ones a peripheral's divisor divides.
    static constexpr uint32_t pclk1_hz = sys_hz / apb1_div;
    static constexpr uint32_t pclk2_hz = sys_hz / apb2_div;

    static constexpr SysclkSource sysclk_source =
        src == ClockSource::hsi ? SysclkSource::hsi
                                : (src == ClockSource::hse ? SysclkSource::hse : SysclkSource::pll);

    /// The clock security system's interrupt body under a fixed clock, for
    /// a program that armed the system (Rcc::css(true)) over an HSE rate:
    /// its NMI handler calls it. False when the security system was not
    /// the reason (its flag down: the caller's to handle). Otherwise the
    /// flag is cleared (7.2.7: the NMI runs again until it is) and
    /// OnFault::fault() runs: the silicon has moved SYSCLK to the HSI at
    /// 16 MHz, nothing in a program with a fixed clock can follow the new
    /// rate, so the default (util/clock.hpp's CrystalFaultPanic) stops the
    /// program on platform P; a program that would rather carry on names a
    /// type of its own with a static fault(). True if fault() returns.
    template <Platform P, class OnFault = CrystalFaultPanic<P>>
    [[gnu::always_inline]] static bool failure_isr() {
        static_assert(uses_hse, "brio Clock: the failure body watches the HSE, and this rate does not use it");
        if (!Rcc::css_failed()) {
            return false;
        }
        Rcc::clear_css();
        OnFault::fault();
        return true;
    }

    /// Bring the tree to the named rate, from the reset state. False, and
    /// the tree left where it stopped, when a root does not come up or a
    /// readback does not agree - the program is then not at the rate this
    /// type states, so the answer is read. Main context, once, first thing
    /// in main() and before any driver's init(clock); it masks nothing,
    /// and every wait is bounded by Rcc::ready_spins.
    static bool init() { return bring_up<Unwatched>(); }

private:
    template <typename RateList, ClockUser... Users>
    friend struct DynamicClock;

    /// init()'s sequence, compiled into init() itself: a fixed clock pays
    /// nothing for the question (Unwatched, stm32f4/pwr.hpp). `Watch::fell()`
    /// is true when the crystal has failed since the sequence began. It is
    /// asked right before SW names a root the crystal feeds, and the root is
    /// then not entered: while SYSCLK is still the HSI, the security system
    /// stops the crystal and leaves the PLL on (RM0090 6.2.7, 7.2.7: the PLL
    /// is disabled when the HSE feeds it and it is the system clock), and
    /// PLLRDY tells nothing of an input that went away.
    ///
    /// It is asked at every turn of the four waits that a dead crystal could
    /// keep waiting, so that none runs its million polls out with the
    /// failure already on record: HSERDY, over-drive, PLLRDY, and SWS after
    /// SW, which the security system moves back to the HSI. The flash
    /// latency's wait reads a register back, and the regulator's scale waits
    /// for nothing.
    template <typename Watch>
    [[gnu::always_inline]] static bool bring_up() {
        if constexpr (uses_hse) {
            Rcc::hse_enable(true, hse_mode == HseMode::bypass);
            if (!Rcc::hse_wait_ready(Watch{})) {
                return false;
            }
        }
        if constexpr (src == ClockSource::hsi) {
            // The reset state: HSI on, SYSCLK = HSI, 0 wait states. The
            // accelerator is switched on all the same: it costs nothing
            // and a program that measures a rate deserves the same flash
            // behaviour at every one.
            FlashAccel::enable_all();
            return Rcc::sysclk_status() == SysclkSource::hsi;
        }
        if constexpr (uses_pll) {
            // 1. the regulator scale, PLL off, SYSCLK on HSI (kept at its
            // reset value for a rate the reset state already serves).
            if constexpr (needs_ladder) {
                if (!Pwr::scale(regime.scale)) {
                    return false;
                }
            }
            // 2. the PLL.
            if (!Rcc::pll_configure(pll)) {
                return false;
            }
            Rcc::pll_enable(true);
            if constexpr (regime.over_drive) {
                if (!Pwr::over_drive_enter(Watch{})) {
                    return false;
                }
            }
        }
        // 3. the flash first, then the buses, then the switch.
        if (!FlashWaitStates::set(wait_states)) {
            return false;
        }
        FlashAccel::enable_all();
        Rcc::bus_prescalers(apb1_div, apb2_div);
        if constexpr (uses_pll) {
            if (!Rcc::pll_wait(true, Watch{})) {
                return false;
            }
        }
        if constexpr (uses_hse) {
            if (Watch::fell()) {
                return false;
            }
        }
        Rcc::sysclk_select(sysclk_source);
        return Rcc::sysclk_wait(sysclk_source, Watch{});
    }
    /// init() under a DynamicClock: the sequence that asks.
    template <typename Watch>
    static bool init_watched() { return bring_up<Watch>(); }
};

/// The rate a peripheral on an APB really runs at: pclk2 for the APB2
/// instances, pclk1 for the rest. Folds for a static clock.
// clock-lint: a rate helper - it answers the clock's APB rate at the call and keeps nothing
template <typename C>
constexpr uint32_t apb_hz(C, bool on_apb2) {
    if constexpr (C::is_static) {
        return on_apb2 ? C::pclk2_hz : C::pclk1_hz;
    } else {
        return on_apb2 ? C::pclk2_hz() : C::pclk1_hz();
    }
}

// ---- the dynamic clock ---------------------------------------------------------------

/// The pack of rates a DynamicClock may run at: static Clock tasks, the
/// FIRST the boot rate. A type list and nothing else - the discrete set on
/// this family is the program's own choice of tuples (below).
template <typename... Rs>
struct Rates {
    static constexpr uint8_t count = sizeof...(Rs);
};

/**
 * The runtime regime: `Rates<R0, R1, ...>` names the rates - each a static
 * `Clock<source, hz, hse_hz, hse_mode>`, R0 the boot rate - and Users the
 * drivers whose divisors follow the rate, each a ClockUser (util/clock.hpp:
 * serves, prepare, commit), checked by the concept where the list is
 * written and their serves() checked here for every rate of the pack.
 *
 * A switch asks, then tells (docs/design/clock.md): prepare(hz) asks every
 * user whether it may move now and answers ready, busy or cannot, waiting
 * for nothing; commit() runs the rate's sequence (below) and then tells
 * every user the rate reached, in list order, each deriving its own bus
 * rate arithmetically from SYSCLK (apb_hz_at()); abandon() drops a
 * prepared switch. set(hz) is the three in one call and answers
 * RateChange: done; busy (a user had work in flight - a byte in a
 * transmitter, a transfer - and nothing moved: ask again later); refused
 * (not a rate of the pack, a user cannot follow it, or the switch is not
 * the caller's: below); failed (a bounded wait of the sequence ran out -
 * the HSE or the PLL did not start - and the clock went back to the rate
 * it left, the users untouched).
 *
 *   using Top  = brio::Clock<brio::ClockSource::pll_hse, 180'000'000,
 *                            8'000'000, brio::HseMode::bypass>;
 *   using Mid  = brio::Clock<brio::ClockSource::pll_hse,  84'000'000,
 *                            8'000'000, brio::HseMode::bypass>;
 *   using Boot = brio::Clock<brio::ClockSource::hsi, 16'000'000>;
 *   using SysClock = brio::DynamicClock<brio::Rates<Top, Mid, Boot>,
 *                                       brio::Ticker, Serial>;
 *   constexpr SysClock clock;
 *   SysClock::init();                  // Top's init: 180 MHz in over-drive
 *   // or SysClock::init<16'000'000>(): start at another rate of the set
 *   ...
 *   // during run(), the one switch: a clock round, through the power
 *   // manager the platform type declares the clock for (util/power.hpp)
 *   brio::post<Pm>(brio::RateRequested{SysClock::rate_hz(1), brio::reply_to<Me, brio::RateOutcome>()});
 *
 * A RATE IS A TUPLE HERE TOO, and on this family it has five members, not
 * the STM32G0's three: the SYSCLK root (with the PLL ratio the search
 * folded), the REGULATOR SCALE and whether the rate needs OVER-DRIVE, the
 * FLASH LATENCY, and THE TWO APB PRESCALERS that keep PCLK1 under 45 MHz
 * and PCLK2 under 90. Every member is a constant of the `Clock` task, so
 * naming the rate names the tuple and nothing has to be repeated.
 *
 * EVERY SWITCH PASSES THROUGH 16 MHz ON THE HSI, and that is not a detour
 * but this family's arithmetic. PLLCFGR "can be written only when the PLL
 * is disabled" (7.3.2), the regulator scale "can be modified only when the
 * PLL is OFF and the HSI or HSE clock source is selected as system clock"
 * (5.1.4), and ODEN and ODSWEN are writable only "when the HSI or HSE is
 * selected as system clock". So a switch between two PLL rates has to park
 * on a root, and the park is what collapses the manuals' two orderings
 * (3.5.1: the flash latency FIRST on the way up, LAST on the way down;
 * 5.1.4: the scale up before the rate and down after it) into ONE order -
 * after the park the machine is at the family's lowest rate, so everything
 * that follows is a RISE and the rising order is the only one needed. The
 * park costs the HSI's own settling and the two switch waits; the suite
 * prints what it costs.
 *
 * The discrete-rate surface (docs/design/clock.md) is the pack's:
 * rate_count, rate_hz(i), rate_index() - what cortexm/delay.hpp dispatches
 * on so that no division runs at wait time. Two rates may share an hz (the
 * same 84 MHz from the HSI's PLL and from the HSE's are different tuples):
 * the crystal is the default, so init(hz), set(hz) and a round asked by
 * hertz take the HSE's rate of such a pair, and set_index<i>() /
 * set_index(i) name either exactly - the HSI's for what it is good at, a
 * fast wake from Stop or energy at a low rate; two HSE rates or two HSI
 * rates at one figure are named by index alone (index_of(hz)).
 *
 * The three situations (util/clock.hpp's ClockState): `boot`, the reset value, where
 * the clock starts at init() or init(hz) and no program code switches it
 * (the unkeyed switch is private: the library's own, refused from
 * `running` on); `running`, from run_begins() on - the call the kernel
 * makes as run() begins where the program declares this clock in its
 * platform type - where the keyed set(RateKey, hz), the power manager's
 * clock round (util/power.hpp), is the one switch; `failed`, after the HSE's clock security system moved
 * SYSCLK to the HSI (failure_isr(), below), until follow_failure() has told
 * every user. Main context only: main(), or an active object's handler.
 *
 * WHAT A STOP DOES TO THIS: the part comes out of Stop on the HSI with the
 * PLL off, the HSE off, the regulator back at scale 3 and over-drive
 * disabled (pwr.hpp fact 2), while the flash latency, the prescalers and
 * every peripheral register survive. restore() re-runs the CURRENT rate's
 * entry and tells nobody - the users were configured for that rate and it
 * is that rate that comes back - and is what stm32f4/sleep.hpp's site
 * calls first thing after a wake; a rate already in force (SWS says so,
 * which is every HSI rate) costs one register read.
 */
template <typename RateList, ClockUser... Users>
struct DynamicClock;

template <typename... Rs, ClockUser... Users>
struct DynamicClock<Rates<Rs...>, Users...> {
    static constexpr bool is_static = false;
    static constexpr uint8_t rate_count = sizeof...(Rs);
    static_assert(rate_count >= 1, "brio DynamicClock: at least the boot rate");
    static_assert(rate_count <= 16, "brio DynamicClock: sixteen rates is more than any program needs");
    static_assert((Rs::is_static && ...), "brio DynamicClock: every rate is a static Clock task");
    static_assert((users_serve<Users...>(Rs::hz) && ...),
                  "brio DynamicClock: a listed user cannot serve one of the pack's rates (its "
                  "serves() says no)");
#if defined(F_CPU)
    static_assert(false, "brio DynamicClock: F_CPU must not be defined with a runtime clock");
#endif

    /// SYSCLK = HCLK now, and the two APB rates beside it - the ones a
    /// peripheral's divisor really divides (`apb_hz(clock, on_apb2)`).
    static uint32_t hz() { return hz_; }
    static uint32_t pclk1_hz() { return rate_pclk1_hz_[idx_]; }
    static uint32_t pclk2_hz() { return rate_pclk2_hz_[idx_]; }
    /// The PLL's Q output at the rate in force; 0 on a rate without a PLL.
    static uint32_t usb_hz() { return rate_usb_hz_[idx_]; }

    /// The discrete-rate surface: the pack, by position.
    static constexpr uint32_t rate_hz(uint8_t i) { return rate_hz_[i]; }
    static uint8_t rate_index() { return idx_; }
    /// How many times the rate record - hz() and rate_index() - has been
    /// written since reset, wrapping at 2^32: by every switch's entry and
    /// by the crystal's failure body. A busy-wait in progress
    /// (cortexm/delay.hpp) compares it at each poll, because the failure
    /// body moves the rate from the non-maskable interrupt, under any wait;
    /// when it moved, the wait starts again at the rate then in force. Any
    /// context; one load.
    [[gnu::always_inline]] static uint32_t rate_changes() { return changes_; }
    /// Whether the rate record names the rate the silicon runs: false from
    /// a switch's first store to its return (init(), commit(), and the
    /// entries of restore() and follow_failure()), and while a Stop the sleep site
    /// armed (stop_armed()) stands, whenever SWS does not report the
    /// record's root - a Stop's wake leaves SYSCLK on the HSI with the
    /// record unchanged, every wake of an armed Stop, the second under one
    /// arm as much as the first. A busy-wait (cortexm/delay.hpp) refuses to
    /// begin while it is false, because the record would count its cycles
    /// at a rate the core is not running. Any context; two loads, and RCC's
    /// CFGR while a Stop's mark stands.
    [[gnu::always_inline]] static bool rate_settled() {
        return !switching_ && (!stopped_ || Rcc::sysclk_status() == rate_source_[idx_]);
    }
    /// The sleep site's call as it arms a Stop (its arm() for the deep
    /// rungs): from here to the site's disarm() the rate reads unsettled
    /// whenever SYSCLK is off the record's root. Main context.
    static void stop_armed() { stopped_ = true; }
    static constexpr uint32_t rate_pclk1_hz(uint8_t i) { return rate_pclk1_hz_[i]; }
    static constexpr uint32_t rate_pclk2_hz(uint8_t i) { return rate_pclk2_hz_[i]; }
    static constexpr SysclkSource rate_source(uint8_t i) { return rate_source_[i]; }
    static constexpr RateRegime rate_regime(uint8_t i) { return rate_regime_[i]; }
    static constexpr uint8_t rate_wait_states(uint8_t i) { return rate_ws_[i]; }

    /// The regulator tuple in force now, by the mirror (the silicon's own
    /// readbacks are Pwr::scale() and Pwr::over_drive_active()).
    static RateRegime regime() { return rate_regime_[idx_]; }

    /// Is U one of the users this clock lists? Drivers assert this in
    /// init(clock) (clock_follows): a clocked driver forgotten in the list
    /// would keep running at the old rate in silence - a compile error
    /// instead.
    template <typename U>
    static constexpr bool lists = (std::same_as<U, Users> || ...);

    /// Whether rate i is fed by the HSE - the board's crystal or external
    /// clock, bare or through the PLL - rather than by the HSI.
    static constexpr bool rate_from_crystal(uint8_t i) { return rate_crystal_[i]; }
    /// The position of the rate `hz` names, or rate_count when it names
    /// none (util/clock.hpp's rate_named_by_hz, docs/design/clock.md "A
    /// rate named by its frequency"): the one rate at `hz`; of an HSE rate
    /// and its HSI twin, the HSE's; none where two HSE rates or two HSI
    /// rates share the figure - those are named by index.
    static constexpr uint8_t index_of(uint32_t hz) {
        if constexpr (!rate_figures_twin(rate_hz_)) {
            for (uint8_t i = 0; i < rate_count; ++i) {
                if (rate_hz_[i] == hz) {
                    return i;
                }
            }
            return rate_count;
        } else {
            return rate_named_by_hz(rate_hz_, rate_crystal_, hz);
        }
    }
    static constexpr bool can_run_at(uint32_t hz) { return index_of(hz) < rate_count; }
    /// Whether every figure of the pack names a rate by that rule: where
    /// one does not, the power manager takes a clock round by index alone.
    static constexpr bool rates_named_by_hz() { return rate_figures_name_rates(rate_hz_, rate_crystal_); }

    /// The boot rate (the pack's first), telling nobody: nothing is
    /// initialized yet. See Clock::init for the return. False too when the
    /// crystal fails inside the call with the security system armed, and
    /// when a failure before it has not been followed: SYSCLK is then the
    /// HSI at 16 MHz, the crystal and the PLL stopped, the record and the
    /// tick at that rate, state() `failed` and follow_failure() owed.
    static bool init() { return boot(0); }

    /// Start at `hz`, a rate of the set, instead of the boot rate: the
    /// boot's own act - starting at a rate is not a change, so nobody is
    /// asked or told (call it before any user's init(), as init()). False
    /// when `hz` names no rate of the set (index_of(hz)), or as init()'s
    /// false - a crystal's failure inside the call among them - and false
    /// with nothing done once the kernel runs (the clock's `running`
    /// state) or after a failure that landed before it. The
    /// template form refuses a rate the set has not got at compile time.
    /// After this, a rate changes only through the power manager's clock
    /// round (util/power.hpp's RateRequested): this clock has no other
    /// public switch.
    static bool init(uint32_t hz) {
        if (state() != ClockState::boot) {
            return false;   // not a boot any more: the rate changes through the manager's round
        }
        const uint8_t i = index_of(hz);
        return i < rate_count && boot(i);
    }
    template <uint32_t hz>
    static bool init() {
        static_assert(can_run_at(hz), "brio DynamicClock: this frequency names no rate of the Rates "
                                      "pack - none runs at it, or two do from the same kind of source "
                                      "(two on the HSE, or two on the HSI), which only an index tells "
                                      "apart; start at the pack's first rate with init()");
        return init(hz);
    }

    // ---- the three situations ----------------------------------------------

    /// The situation a switch is in (util/clock.hpp's ClockState).
    static ClockState state() {
        if (failed_) {
            return ClockState::failed;
        }
        return running_ ? ClockState::running : ClockState::boot;
    }
    /// The program's kernel runs from now on: the one switch is the keyed
    /// one, the power manager's. One store; main context,
    /// called once as run() begins.
    static void run_begins() { running_ = true; }

    // ---- the switch: ask, then tell -----------------------------------------

private:   // the switch is the power manager's: its key below, nothing else (util/clock.hpp)
    /// Ask every user whether the clock may move to the rate `hz` names
    /// (index_of(hz)) now, waiting for nothing: `ready` (the switch is prepared:
    /// commit() makes it), `busy` (a user has work in flight: nothing
    /// prepared, ask again), `cannot` (the pack has no such rate, a user
    /// cannot follow it, or the clock is not in `boot` - see run_begins()
    /// and follow_failure() - so the switch is not this caller's). Main
    /// context.
    static ClockReady prepare(uint32_t hz) { return prepare_index(index_of(hz)); }
    /// The same by position, for a program whose rates share an hz.
    static ClockReady prepare_index(uint8_t i) {
        if (running_ || failed_) {
            pending_ = no_rate;
            return ClockReady::cannot;
        }
        return prepare_rate(i);
    }
    /// The keyed forms, the power manager's (util/clock.hpp's RateKey):
    /// the same question in `boot` or `running`; `cannot` only after a
    /// failure that follow_failure() has not followed yet.
    static ClockReady prepare(RateKey key, uint32_t hz) {
        return prepare_index(key, index_of(hz));
    }
    static ClockReady prepare_index(RateKey, uint8_t i) {
        if (failed_) {
            pending_ = no_rate;
            return ClockReady::cannot;
        }
        return prepare_rate(i);
    }

    /// Make the prepared switch: the clock-tick users' count held, the
    /// rate's sequence, then every user told the rate reached, in list
    /// order. `done`; `failed` (a bounded wait of the sequence ran out: the
    /// clock went back to the rate it left and told nobody but the tick,
    /// restarted there - or, if even that did not take, it landed on the
    /// pack's HSI rate (land()) and told every user that; or the crystal
    /// failed inside the switch with the security system armed: the clock
    /// is then on the HSI at 16 MHz (end_on_hsi()), the tick and the record
    /// at that rate, and the other users are follow_failure()'s); `refused`
    /// when nothing is prepared (no ready prepare() since the last commit or
    /// abandon). Call it right after the prepare() that answered ready, in
    /// the same handler: the users' readiness is a fact of that moment. Main
    /// context; the sequence's own waits are bounded and nothing else waits.
    static RateChange commit() {
        static_assert(fallback_index() < rate_count,
                      "brio DynamicClock: a switch whose rate and whose way back both fail lands on "
                      "the HSI at 16 MHz, and the Rates pack must name that rate (Clock<ClockSource::"
                      "hsi, 16'000'000>) so that the record, delay_us() and restore() name the rate "
                      "the silicon runs and every user's serves() is checked for it");
        if (pending_ >= rate_count) {
            return RateChange::refused;
        }
        const uint8_t i = pending_;
        const uint8_t from = idx_;
        pending_ = no_rate;
        const SwitchWindow window;   // unsettled to the return (rate_settled())
        users_hold_tick<Users...>();
        const bool ok = enter(i);
        if (failed_) {
            // The failure landed inside the switch, before or after the
            // root it was bringing up: the HSI, the record read from it, and
            // the tick the switch held running again at it.
            end_fallen_switch();
            return RateChange::failed;
        }
        if (ok) {
            users_commit<false, Users...>(hz_);
            if constexpr (crystal_in_pack) {
                if (failed_) {
                    // It landed while the users were told: the tick may have
                    // been told the root's rate after the body told it the
                    // fall's.
                    end_on_hsi();
                    return RateChange::failed;
                }
            }
            return RateChange::done;
        }
        const bool back = enter(from);
        if (failed_) {
            end_fallen_switch();
            return RateChange::failed;
        }
        if (back) {
            users_commit_tick<Users...>(hz_);   // the held count restarted at the rate left
            if constexpr (crystal_in_pack) {
                if (failed_) {
                    end_on_hsi();   // it landed while the tick was told, as above
                }
            }
            return RateChange::failed;
        }
        land();
        users_commit<false, Users...>(hz_);
        return RateChange::failed;
    }
    /// Drop a prepared switch: nothing moves.
    static void abandon() { pending_ = no_rate; }

    /// Switch to a rate known at compile time (checked: a rate the pack
    /// does not name does not compile): prepare, then commit, the answers
    /// of set(hz).
    template <uint32_t hz>
    static RateChange set() {
        static_assert(can_run_at(hz), "brio DynamicClock: this frequency names no rate of the Rates "
                                      "pack - none runs at it, or two do from the same kind of source "
                                      "(two on the HSE, or two on the HSI): set_index<i>()");
        return finish(prepare_index(index_of(hz)));
    }
    /// Switch to a rate chosen at run time: prepare, then commit, in one
    /// call. `done`; `busy` (a user had work in flight, nothing moved);
    /// `refused` (the pack has no such rate, a user cannot follow it, or
    /// the clock is not in `boot`); `failed` (commit()'s). Main context.
    static RateChange set(uint32_t hz) { return finish(prepare(hz)); }
    /// The same by position, for a program whose rates share an hz.
    template <uint8_t i>
    static RateChange set_index() {
        static_assert(i < rate_count, "brio DynamicClock: no such rate");
        return finish(prepare_index(i));
    }
    static RateChange set_index(uint8_t i) { return finish(prepare_index(i)); }
public:
    /// The keyed switch, the power manager's (util/clock.hpp's RateKey).
    static RateChange set(RateKey key, uint32_t hz) { return finish(prepare(key, hz)); }
    /// The keyed switch to the rate at index `i` of the pack, named exactly
    /// (two rates may share a hertz figure: 48 MHz from the HSI's PLL and
    /// from a crystal's) - the power manager's (util/power.hpp's
    /// RateIndexRequested).
    static RateChange set_index(RateKey key, uint8_t i) { return finish(prepare_index(key, i)); }
    /// The index of rate R in the pack, from its type; a rate the pack has
    /// not got does not compile.
    template <class R>
    static constexpr uint8_t index_of() {
        constexpr uint8_t i = [] {
            uint8_t k = 0;
            uint8_t found = rate_count;
            ((found == rate_count && std::same_as<R, Rs> ? void(found = k) : void(), ++k), ...);
            return found;
        }();
        static_assert(i < rate_count, "brio DynamicClock: this rate is not in the Rates pack");
        return i;
    }

    /// Put the CURRENT rate back after a Stop dropped SYSCLK to the HSI -
    /// telling nobody (the users hold the divisors for exactly this rate).
    /// True at once when SWS already reports the rate's root, and true with
    /// nothing done while a commit() is in progress in thread mode (this
    /// verb is legal from an ISR - the wake's own, if a program wants the
    /// rate back before the first AO runs - and a switch parks SYSCLK on
    /// the HSI for a moment on its way to the PLL).
    ///
    /// A CRYSTAL'S FAILURE ENDS IT WHERE THE SILICON IS, AND TRUE: the
    /// program goes on at the rate on record until follow_failure().
    ///  - A failure not followed yet (state() failed): no root is entered.
    ///    The record is read against the silicon once more (SWS, the PLL's
    ///    figures, HPRE) and written again where they differ: a SYSCLK the
    ///    failure had left running, on the PLL over the HSI, is on the HSI
    ///    after a Stop's wake.
    ///  - One that lands inside: the entry ends on the HSI (end_on_hsi()).
    /// False is left to a root that did not come back with no failure
    /// raised - a crystal that never reports ready: the security system
    /// watches from HSERDY on (7.2.7) - and the sleep site then calls its
    /// OnClockFault (stm32f4/sleep.hpp).
    static bool restore() {
        if (switching_) {
            return true;
        }
        if constexpr (crystal_in_pack) {
            if (failed_) {
                if (tree_hclk() != hz_) {
                    record_fall();
                    users_commit_tick<Users...>(hz_);
                }
                drop_stop_mark();
                return true;
            }
            if (Rcc::sysclk_status() != rate_source_[idx_]) {
                const SwitchWindow window;   // unsettled to the return (rate_settled())
                const bool ok = enter(idx_);
                if (failed_) {
                    end_on_hsi();
                } else if (!ok) {
                    return false;
                }
            }
            drop_stop_mark();
            return true;
        }
        if (Rcc::sysclk_status() == rate_source_[idx_] || enter(idx_)) {
            drop_stop_mark();
            return true;
        }
        return false;
    }
    /// A switch is in progress: commit() from its first store to its
    /// return, or an entry's sequence (init(), restore(),
    /// follow_failure()).
    static bool switching() { return switching_; }

    // ---- the failure of the crystal -----------------------------------------

    /// The position of the rate the clock security system falls to - the
    /// HSI at 16 MHz - in the pack, or rate_count when the pack does not
    /// name it.
    static constexpr uint8_t fallback_index() {
        for (uint8_t i = 0; i < rate_count; ++i) {
            if (rate_source_[i] == SysclkSource::hsi && rate_hz_[i] == hsi_hz) {
                return i;
            }
        }
        return rate_count;
    }

    /**
     * The clock security system's interrupt body: the program's NMI
     * handler calls it, for a program that armed the system
     * (Rcc::css(true)) over an HSE rate. True when the security system
     * was the reason - its flag stood and is cleared (7.2.7: the NMI runs
     * again until it is) - and false otherwise, the caller's to handle.
     *
     * By the time it runs the silicon has already moved a SYSCLK fed by
     * the HSE to the HSI and stopped the HSE and the PLL on it (7.2.7),
     * the prescalers and the flash latency as they were; a SYSCLK on a PLL
     * fed by the HSI keeps running. The body reads which (record_fall())
     * and records it - the state `failed`, HCLK as the silicon holds it,
     * the index of the pack's smallest rate at or above it; the pack must
     * name the HSI rate the forced commit enters (checked) - and reloads the kernel tick where it
     * rides the core clock (the users marked `clock_tick`, two stores),
     * so that kernel time neither races nor crawls until the rest is
     * done. The record moves rate_changes(), so a delay_us() the handler
     * interrupted starts its wait again at the rate fallen to
     * (cortexm/delay.hpp). Everything else is follow_failure()'s, in main
     * context: a non-maskable handler can cut a register sequence inside a
     * masked section, so it touches nothing a driver's sequence could own.
     *
     * `Css` is where the security system's flag is read and cleared: Rcc,
     * the silicon's CSSF and CSSC, in every program. A suite that stages a
     * fall by hand - SYSCLK moved to the HSI and the crystal and the PLL
     * stopped, as 7.2.7 does, with no failure to raise the flag - names a
     * type whose css_failed() answers true and whose clear_css() clears
     * nothing, and so runs this body whole (test_stm32f4_power's letter j).
     */
    template <typename Css = Rcc>
    [[gnu::always_inline]] static bool failure_isr() {
        static_assert(crystal_in_pack,
                      "brio DynamicClock: the failure body watches the HSE, and no rate of the pack runs it");
        static_assert(fallback_index() < rate_count,
                      "brio DynamicClock: the clock security system falls to the HSI at 16 MHz, "
                      "and the Rates pack must name that rate (Clock<ClockSource::hsi, "
                      "16'000'000>) for the clock to know where it is after a failure");
        if (!Css::css_failed()) {
            return false;
        }
        Css::clear_css();
        failed_ = true;
        record_fall();
        users_commit_tick<Users...>(hz_);
        return true;
    }

    /// The forced commit after a failure, in main context: the pack's HSI
    /// rate entered (the prescalers and the flash latency made its own,
    /// the park finding SYSCLK there already), then every user moved to
    /// the rate in force with no prepare() (util/clock.hpp's
    /// users_fail_over(): a user's fail_over() where it has one, ending
    /// what it had in flight - a host's transfer owed clock_lost_status -
    /// its commit() otherwise; the tick users told again, so the tick runs
    /// at the HSI rate entered whatever happened since the body); the state
    /// back to what it was before the fall.
    /// `done` when every user follows the HSI's rate; `failed` when one
    /// cannot (a port whose baud the HSI cannot make, left as it was);
    /// `refused`, nothing done, when there was no failure to follow. A
    /// program calls it from the active object its failure body posted
    /// to; a declaring program's power manager calls it from its next
    /// dispatch (util/power.hpp). The HSE
    /// stays off: starting it again is a switch, which the pack's other
    /// rates still are.
    static RateChange follow_failure() {
        if (!failed_) {
            return RateChange::refused;
        }
        pending_ = no_rate;
        (void)enter(fallback_index());
        const bool all = users_fail_over<false, Users...>(hz_);
        failed_ = false;
        return all ? RateChange::done : RateChange::failed;
    }

private:
    static constexpr uint8_t no_rate = 0xFFu;
    static constexpr uint32_t rate_hz_[rate_count] = {Rs::hz...};
    static constexpr bool rate_crystal_[rate_count] = {Rs::uses_hse...};
    /// Whether a rate of the pack runs on the HSE. Without one no entry
    /// starts it, so no failure can land inside an entry, and the code that
    /// answers one is not compiled.
    static constexpr bool crystal_in_pack = (Rs::uses_hse || ...);
    /// The crystal or external clock the pack's rates name, 0 when none
    /// does: one board, one HSE, asserted.
    static constexpr uint32_t hse_hz_ = [] {
        uint32_t h = 0u;
        ((h = Rs::uses_hse ? Rs::root_hz : h), ...);
        return h;
    }();
    static_assert(((!Rs::uses_hse || Rs::root_hz == hse_hz_) && ...),
                  "brio DynamicClock: every rate on the HSE names the same HSE rate");
    static constexpr uint32_t rate_pclk1_hz_[rate_count] = {Rs::pclk1_hz...};
    static constexpr uint32_t rate_pclk2_hz_[rate_count] = {Rs::pclk2_hz...};
    static constexpr uint32_t rate_usb_hz_[rate_count] = {Rs::usb_hz...};
    static constexpr SysclkSource rate_source_[rate_count] = {Rs::sysclk_source...};
    static constexpr RateRegime rate_regime_[rate_count] = {Rs::regime...};
    static constexpr uint8_t rate_ws_[rate_count] = {Rs::wait_states...};


    /// Where a switch lands when neither the rate asked nor the rate left
    /// would take: the pack's HSI rate at 16 MHz (fallback_index(); commit()
    /// refuses to compile without one), whose entry is the park every
    /// switch begins with and then its own latency and prescalers - it
    /// waits for nothing but the HSI, which the security system also falls
    /// to and nothing here stops. The record names that rate whatever the
    /// entry answers: SW is written to the HSI first, so SYSCLK is there or
    /// goes there the moment the switch completes, and the index the clock
    /// keeps - what restore() puts back, what the way back of the next
    /// commit() enters and what delay_us() dispatches on - is the rate the
    /// silicon runs.
    static void land() { (void)enter(fallback_index()); }


    /// The position whose rate is the smallest at or above `hz`, or the
    /// fastest when none is: what delay_us() dispatches on after a fall, so
    /// a delay waits as long as asked or longer, never shorter.
    static constexpr uint8_t index_at_or_above(uint32_t hz) {
        uint8_t best = rate_count;
        uint8_t fastest = 0;
        for (uint8_t i = 0; i < rate_count; ++i) {
            if (rate_hz_[i] >= hz && (best == rate_count || rate_hz_[i] < rate_hz_[best])) {
                best = i;
            }
            if (rate_hz_[i] > rate_hz_[fastest]) {
                fastest = i;
            }
        }
        return best < rate_count ? best : fastest;
    }

    /// HCLK as the tree holds it: SWS, decoded whole - the HSI, the HSE at
    /// the pack's rate, the PLL from either source over M, times N, over P
    /// (or over R, SWS 11, where the part has that output) (7.3.2, 7.3.3) -
    /// then HPRE, whether the security system's switch, a switch
    /// interrupted by it, or an enter() that found the HSE recovered left
    /// it there. Reads alone.
    [[gnu::always_inline]] static uint32_t tree_hclk() {
        const uint32_t cfgr = RCC->CFGR;
        const uint32_t sws = cfgr & RCC_CFGR_SWS;
        uint32_t sysclk = hsi_hz;
        if (sws == RCC_CFGR_SWS_HSE) {
            sysclk = hse_hz_ != 0u ? hse_hz_ : hsi_hz;   // no HSE in the pack: not this clock's switch
        } else {
            // The PLL's P output, or its R output where the part has one
            // (pll_r_facts()): the input is PLLSRC's, over M, times N. SWS
            // 11 on a part without R is reserved and reads as the HSI.
            constexpr PllRFacts r = pll_r_facts();
            const bool on_r = r.mask != 0u && sws == r.sws;
            if (sws == RCC_CFGR_SWS_PLL || on_r) {
                const uint32_t pllcfgr = RCC->PLLCFGR;
                const uint32_t in = (pllcfgr & RCC_PLLCFGR_PLLSRC) != 0u ? hse_hz_ : hsi_hz;
                const uint32_t m = (pllcfgr & RCC_PLLCFGR_PLLM) >> RCC_PLLCFGR_PLLM_Pos;
                const uint32_t n = (pllcfgr & RCC_PLLCFGR_PLLN) >> RCC_PLLCFGR_PLLN_Pos;
                const uint32_t div = on_r ? (pllcfgr & r.mask) >> r.pos
                                          : 2u * (((pllcfgr & RCC_PLLCFGR_PLLP) >> RCC_PLLCFGR_PLLP_Pos) + 1u);
                if (m != 0u && div != 0u && in != 0u) {
                    sysclk = (in / m) * n / div;
                }
            }
        }
        static constexpr uint16_t hpre_div[8] = {2u, 4u, 8u, 16u, 64u, 128u, 256u, 512u};
        const uint32_t hpre = (cfgr & RCC_CFGR_HPRE) >> RCC_CFGR_HPRE_Pos;
        return (hpre & 0x8u) != 0u ? sysclk / hpre_div[hpre & 0x7u] : sysclk;
    }
    /// The fall's record: that HCLK, and index_at_or_above()'s index for
    /// it. Legal in the NMI: reads and three stores of the clock's own.
    static void record_fall() {
        const uint32_t hclk = tree_hclk();
        hz_ = hclk;
        idx_ = index_at_or_above(hclk);
        changes_ = changes_ + 1u;
    }

    /// Whether the failure body has run and is not followed: what the rate's
    /// sequence asks before it enters a root the crystal feeds
    /// (Clock::init_watched()). The body is the NMI's, so it has run whole
    /// before the instruction after the failure.
    struct FailureWatch {
        static bool fell() { return failed_; }
    };

    /// The last act of init(), init(hz), commit() and restore() when the
    /// failure body ran inside them: the HSI as SYSCLK, the crystal and what
    /// it feeds stopped, then the record read again from the silicon, and
    /// the tick told. Needed because a sequence goes on after the failure,
    /// and the security system moves SYSCLK and stops the PLL only where the
    /// HSE already fed the system clock (RM0090 6.2.7, 7.2.7; RM0383 and
    /// RM0390 6.2.7). One that lands ahead of the sequence's HSEON is
    /// answered by a crystal started again and its root entered behind the
    /// failure; one that lands while the PLL locks leaves PLLON set, its
    /// input gone, and SW may name it by then.
    ///
    /// PLLI2S and PLLSAI take the main PLL's source (7.3.2: PLLSRC), so
    /// where that is the HSE they have lost their input too and are stopped;
    /// on the HSI they run on. The HSE is stopped last, once nothing uses it
    /// (7.3.1: HSEON "cannot be reset if the HSE oscillator is used directly
    /// or indirectly as the system clock"); with it stopped the detector has
    /// nothing left to fail, so the record read after it stands.
    ///
    /// Left as the sequence had them, until follow_failure() enters the HSI
    /// rate: the flash latency, the regulator scale, over-drive and the bus
    /// prescalers. Each is the rate left's, the rate asked's or the reset
    /// state's, the latency never under what the fastest clock of the moment
    /// needs, and any of them serves 16 MHz; none is computed from the
    /// record, which the body may have written in between. Main context, or
    /// the handler that called restore(), with failed_ set; the wait is
    /// bounded.
    static void end_on_hsi() {
        Rcc::sysclk_select(SysclkSource::hsi);
        (void)Rcc::sysclk_wait(SysclkSource::hsi);
        Rcc::pll_enable(false);
        if ((RCC->PLLCFGR & RCC_PLLCFGR_PLLSRC) != 0u) {
            Rcc::plli2s_enable(false);
            Rcc::pllsai_enable(false);
        }
        Rcc::hse_enable(false, false);
        record_fall();
        users_commit_tick<Users...>(hz_);
    }
    /// commit()'s end over a failure: end_on_hsi(). A pack no rate of which
    /// runs the HSE never comes here - failure_isr(), which alone records
    /// one, refuses to compile - and its branch keeps end_on_hsi() out of
    /// its image.
    [[gnu::always_inline]] static void end_fallen_switch() {
        if constexpr (crystal_in_pack) {
            end_on_hsi();
        } else {
            record_fall();
            users_commit_tick<Users...>(hz_);
        }
    }

    /// The boot's entry, init()'s and init(hz)'s: no root entered over a
    /// failure nobody has followed, and the failure asked after the entry,
    /// whose record the body may have written before or after the entry's.
    static bool boot(uint8_t i) {
        if constexpr (crystal_in_pack) {
            const SwitchWindow window;   // unsettled to the return (rate_settled())
            const bool ok = !failed_ && enter(i);
            if (failed_) {
                end_on_hsi();
                return false;
            }
            return ok;
        } else {
            return enter(i);
        }
    }

    static ClockReady prepare_rate(uint8_t i) {
        pending_ = no_rate;
        if (i >= rate_count || !users_serve<Users...>(rate_hz_[i])) {
            return ClockReady::cannot;
        }
        const ClockReady r = users_prepare<Users...>(rate_hz_[i]);
        if (r == ClockReady::ready) {
            pending_ = i;
        }
        return r;
    }

    static RateChange finish(ClockReady r) {
        if (r == ClockReady::ready) {
            return commit();
        }
        return r == ClockReady::busy ? RateChange::busy : RateChange::refused;
    }

    /**
     * The switch, for one rate of the pack, in the order the file header
     * states. The mirror is written BEFORE the rate's init() so that a
     * delay_us dispatching on the index agrees from the first instruction
     * after the switch; a failed init() returns false and the mirror then
     * names what was ASKED, which is Clock::init's own contract. The users
     * are told after it, by commit(), each deriving its bus rate from
     * SYSCLK by apb_hz_at() - the one statement of the prescaler rule -
     * and never by reading the RCC back.
     */
    template <typename R>
    static bool enter_rate(uint8_t i) {
        const bool outer = switching_;   // commit()'s window, kept
        switching_ = true;
        hz_ = R::hz;
        idx_ = i;
        changes_ = changes_ + 1u;

        // THE PARK: the HSI as SYSCLK, the PLL off, over-drive left. Every
        // store that follows is refused by the silicon without it (the file
        // header), and after it the machine is at 16 MHz - so the rest is a
        // rise whichever direction the caller asked for.
        Rcc::hsi_enable(true);
        bool ok = Rcc::hsi_wait_ready();
        Rcc::sysclk_select(SysclkSource::hsi);
        ok = Rcc::sysclk_wait(SysclkSource::hsi) && ok;
        Rcc::pll_enable(false);
        ok = Rcc::pll_wait(false) && ok;
        ok = Pwr::over_drive_exit() && ok;

        if constexpr (R::uses_hse) {
            ok = R::template init_watched<FailureWatch>() && ok;
        } else {
            ok = R::init() && ok;
        }

        if constexpr (R::source == ClockSource::hsi) {
            // The HSI rate's own init() is a readback and the accelerator:
            // it has no reason to touch the flash or the buses, because a
            // STATIC Clock at 16 MHz starts from a machine that is already
            // there. Coming DOWN to it, both are still set for the rate
            // left behind - and the prescalers matter, because the users
            // are told this rate on the arithmetic of apb_hz_at().
            ok = FlashWaitStates::set(R::wait_states) && ok;
            Rcc::bus_prescalers(R::apb1_div, R::apb2_div);
        }
        switching_ = outer;
        return ok;
    }

    /// Dispatch by position: a fold over the pack that stops at the i-th
    /// member (no table, no RAM).
    static bool enter(uint8_t i) {
        bool ok = false;
        uint8_t k = 0;
        ((k == i ? (ok = enter_rate<Rs>(k), true) : (++k, false)) || ...);
        return ok;
    }

    /// The rate record, hz() and rate_index(): written by every switch's
    /// entry and by the crystal's failure body, which runs from the
    /// non-maskable interrupt and so lands between any two instructions
    /// of main context or of a handler. Volatile, so that every read is
    /// a load of the word as it stands: a plain word lets the compiler
    /// keep a load made before the body wrote it. Each is one aligned
    /// access, so a load sees one side of a store; a reader that needs
    /// the two of one moment reads them between two reads of
    /// rate_changes(), as cortexm/delay.hpp's wait does.
    static inline volatile uint32_t hz_ = rate_hz_[0];
    static inline volatile uint8_t idx_ = 0;
    /// rate_changes(): moved with every write of hz_ and idx_. Volatile, so
    /// that a wait's poll loads it each turn; one word, so a load sees
    /// either side of a store. The failure body's increment can cut a
    /// switch's in main context and be lost in it, which no reader minds:
    /// a wait compares the count with the value it read itself, and every
    /// context that moves the rate under a wait finishes its increment
    /// before the wait polls again.
    static inline volatile uint32_t changes_ = 0;
    static inline uint8_t pending_ = no_rate;
    /// The state, one byte per fact: the failure body runs as the NMI
    /// handler (7.2.7), which no critical section keeps out, so neither
    /// side read-modify-writes a byte the other writes, and main context
    /// stores over the body's byte only where the body cannot be writing
    /// it. running_ is main context's alone. failed_ is set by the body
    /// and cleared by follow_failure(), with the HSE stopped by then - by
    /// the security system (7.2.7), or by end_on_hsi() where an entry had
    /// started it again - so the detector has nothing to fail.
    static inline volatile bool running_ = false;
    static inline volatile bool failed_ = false;
    static inline volatile bool switching_ = false;
    /// A Stop armed and not yet disarmed: set by stop_armed() in main
    /// context (the site's arm()), dropped by a restore() made with no Stop
    /// armed (drop_stop_mark()) - plain stores on both sides, no
    /// read-modify-write.
    static inline volatile bool stopped_ = false;
    /// The rate is back; the Stop's mark goes with the Stop alone. While
    /// SLEEPDEEP still stands - a handler's restore() under an armed Stop,
    /// the site not yet disarmed - the kernel may idle into that Stop
    /// again, and its wake leaves SYSCLK off the record once more: the
    /// mark stays, and rate_settled() keeps judging the rate by SWS. The
    /// site's disarm() drops SLEEPDEEP before it restores, so its
    /// restore() ends the mark.
    static void drop_stop_mark() {
        if (!Pwr::deep_sleep()) {
            stopped_ = false;
        }
    }
    /// A commit()'s, a boot's or a restore()'s window: switching_ from its first store to whichever
    /// return it takes, so the record is never read as settled between a
    /// failed entry and the way back, or before the landing.
    struct SwitchWindow {
        SwitchWindow() { switching_ = true; }
        ~SwitchWindow() { switching_ = false; }
        SwitchWindow(const SwitchWindow&) = delete;
        SwitchWindow& operator=(const SwitchWindow&) = delete;
    };
};

} // namespace brio
