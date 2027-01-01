/*
 * fmpi2c.hpp (stm32f4)
 *
 * The STM32F4's Fast-mode Plus I2C (RM0390 ch. 23), the FMPI2C1 of the F410,
 * F412, F413/F423 and F446: a block of another design than the three of
 * stm32f4/i2c.hpp, and the one to choose for a 1 MHz bus or for a rate held
 * through a change of the core's clock. It is version 2 of ST's I2C, whose
 * driver is brio/st/i2c_v2.hpp - the resource FmpI2c<1>, the transfer task
 * FmpI2cHost, the bus target FmpI2cClient, the timing arithmetic: read its
 * opening comment for every rule of calling, and docs/st/i2c_v2.md for the
 * smallest use. This file is what the driver needs to know of this chip, with
 * the names a program uses. They carry the Fmp prefix because I2cHost, I2cSpeed and the rest are
 * the other block's here, and a program may use both at once; the Request's
 * fields are the arbiter's, the same for both.
 *
 * What is this chip's:
 *
 *  - One instance, and two interrupt lines, the events' and the errors'
 *    (table 142), so a host has two bodies to bind:
 *
 *        extern "C" void FMPI2C1_EV_IRQHandler() {
 *            if (Bus::isr()) { brio::post<Sensors>(brio::TransferDone{Bus::status()}); }
 *        }
 *        extern "C" void FMPI2C1_ER_IRQHandler() {
 *            if (Bus::error_isr()) { brio::post<Sensors>(brio::TransferDone{Bus::status()}); }
 *        }
 *
 *  - The kernel clock is a selector of three (RCC_DCKCFGR2.FMPI2C1SEL,
 *    6.3.27, which calls it I2C4's; ES0298 2.12.10): the APB1 clock, the
 *    default, SYSCLK and the HSI. The first two move with the core; the HSI
 *    stands at 16 MHz, which is below what 1 MHz asks (20 MHz, ES0298
 *    2.12.2).
 *
 *  - No wake from Stop (table 127's dash; CR1's bit 18 is reserved, 23.7.1):
 *    wake_from_stop() answers false. The SMBus half is the F446's row of
 *    table 127; the manuals of the other parts were not read, and timeouts()
 *    and pec_byte() answer false there.
 *
 *  - The 20 mA drive is SYSCFG_CFGR's, one bit a signal: whichever pad
 *    carries it has it.
 *
 *  - A DMA engine is one of the two streams the request map wires to the
 *    block (table 28): DMA1 stream 5 channel 2 to transmit, stream 2 channel
 *    2 to receive, on the F446 alone.
 *
 * The vocabulary and the arithmetic compile on every part; FmpI2c<n> and the
 * two tasks are refused where the device header declares no FMPI2C1.
 *
 * docs/st/i2c_v2.md describes the block, docs/stm32f4/fmpi2c.md this chip.
 */

#pragma once

#include <stdint.h>

#include "stm32f4xx.h"

#include "st/i2c_v2.hpp"
#include "stm32f4/chip.hpp"
#include "stm32f4/clock.hpp"
#include "stm32f4/device_tables.hpp"
#include "stm32f4/dma_engine.hpp"
#include "stm32f4/pin.hpp"
#include "stm32f4/syscfg.hpp"

namespace brio {

// ---- the vocabulary and the arithmetic, by this block's names here -----------------

using FmpI2cSpeed = StI2cSpeed;
using FmpI2cAddressMode = StI2cAddressMode;
using FmpI2cOa2Mask = StI2cOa2Mask;
using FmpI2cFlag = StI2cFlag;
using FmpI2cClear = StI2cClear;
using FmpI2cInterrupt = StI2cInterrupt;
using FmpI2cFilters = StI2cFilters;
using FmpI2cBusTiming = StI2cBusTiming;
using FmpI2cTiming = StI2cTiming;
using FmpI2cConfig = StI2cConfig;
using FmpI2cAddressConfig = StI2cAddressConfig;
using FmpI2cClientEvent = StI2cClientEvent;

/// 23.4.3 gives the filter's delay a maximum of 260 ns, and DS10693 no
/// minimum (its table 62 states the spikes suppressed, not the delay): the
/// least is taken as nothing, which asks for the longer hold delay.
inline constexpr StI2cAnalogFilter fmpi2c_analog_filter{0, 260};

inline constexpr uint8_t fmpi2c_speed_count = 3;
inline constexpr uint8_t fmpi2c_dma_fault = st_i2c_dma_fault;
inline constexpr auto& fmpi2c_speed_hz = st_i2c_speed_hz;
inline constexpr auto& fmpi2c_oa2_mask_valid = st_i2c_oa2_mask_valid;
inline constexpr auto& fmpi2c_oa2_compared_bits = st_i2c_oa2_compared_bits;
inline constexpr auto& fmpi2c_filters_valid = st_i2c_filters_valid;
inline constexpr auto& fmpi2c_bus_timing = st_i2c_bus_timing;
inline constexpr auto& fmpi2c_min_kernel_hz = st_i2c_min_kernel_hz;
inline constexpr auto& fmpi2c_timing_valid = st_i2c_timing_valid;
inline constexpr auto& fmpi2c_timingr = st_i2c_timingr;
inline constexpr auto& fmpi2c_timing_of = st_i2c_timing_of;
inline constexpr auto& fmpi2c_scll_cycles = st_i2c_scll_cycles;
inline constexpr auto& fmpi2c_sclh_cycles = st_i2c_sclh_cycles;
inline constexpr auto& fmpi2c_scldel_cycles = st_i2c_scldel_cycles;
inline constexpr auto& fmpi2c_sdadel_cycles = st_i2c_sdadel_cycles;
inline constexpr auto& fmpi2c_min_stretch_cycles = st_i2c_min_stretch_cycles;
inline constexpr auto& fmpi2c_setup_ok = st_i2c_setup_ok;
inline constexpr auto& fmpi2c_timeout_code_for = st_i2c_timeout_code_for;
inline constexpr auto& fmpi2c_timeout_us = st_i2c_timeout_us;
inline constexpr auto& fmpi2c_transmit_stall_risk = st_i2c_transmit_stall_risk;
inline constexpr auto& fmpi2c_config_valid = st_i2c_config_valid;
inline constexpr auto& fmpi2c_cr1 = st_i2c_cr1;
inline constexpr auto& fmpi2c_address_valid = st_i2c_address_valid;
inline constexpr auto& fmpi2c_address_config_valid = st_i2c_address_config_valid;

constexpr bool fmpi2c_clock_requirements_met(uint32_t kernel_hz, FmpI2cSpeed s, const FmpI2cFilters& f) {
    return st_i2c_clock_requirements_met(fmpi2c_analog_filter, kernel_hz, s, f);
}
constexpr uint32_t fmpi2c_scl_hz(uint32_t kernel_hz, const FmpI2cTiming& t, uint32_t sync_ns) {
    return st_i2c_scl_hz(kernel_hz, t, sync_ns);
}
constexpr uint32_t fmpi2c_scl_hz(uint32_t kernel_hz, const FmpI2cTiming& t, const FmpI2cFilters& f,
                                 const FmpI2cBusTiming& bus) {
    return st_i2c_scl_hz(fmpi2c_analog_filter, kernel_hz, t, f, bus);
}
constexpr std::optional<FmpI2cTiming> fmpi2c_timing_for(uint32_t kernel_hz, FmpI2cSpeed s, const FmpI2cFilters& f,
                                                        const FmpI2cBusTiming& bus) {
    return st_i2c_timing_for(fmpi2c_analog_filter, kernel_hz, s, f, bus);
}
constexpr std::optional<FmpI2cTiming> fmpi2c_timing_for(uint32_t kernel_hz, FmpI2cSpeed s, const FmpI2cFilters& f = {}) {
    return st_i2c_timing_for(fmpi2c_analog_filter, kernel_hz, s, f);
}
constexpr bool fmpi2c_hold_ok(uint32_t kernel_hz, const FmpI2cTiming& t, const FmpI2cFilters& f,
                              const FmpI2cBusTiming& bus) {
    return st_i2c_hold_ok(fmpi2c_analog_filter, kernel_hz, t, f, bus);
}
constexpr bool fmpi2c_hold_upper_ok(uint32_t kernel_hz, const FmpI2cTiming& t, const FmpI2cFilters& f,
                                    const FmpI2cBusTiming& bus, FmpI2cSpeed s) {
    return st_i2c_hold_upper_ok(fmpi2c_analog_filter, kernel_hz, t, f, bus, s);
}

/// RCC_DCKCFGR2's FMPI2C1SEL (6.3.27), the enumerator's value the field's
/// code; code 3 is reserved.
enum class FmpI2cClock : uint8_t {
    pclk = 0,     ///< APB1, 45 MHz at the most
    sysclk = 1,
    hsi = 2,      ///< 16 MHz, whatever the core is doing
};

constexpr bool fmpi2c_clock_valid(FmpI2cClock c) {
    return c == FmpI2cClock::pclk || c == FmpI2cClock::sysclk || c == FmpI2cClock::hsi;
}

/// The STM32F4's instance of the block (I2cV2Chip).
struct Stm32f4FmpI2c : Stm32f4Chip {
    using Regs = I2cV2Regs;
    using KernelClock = FmpI2cClock;
    using PinPull = brio::PinPull;

    static constexpr StI2cAnalogFilter analog_filter = fmpi2c_analog_filter;

    template <uint8_t n>
    static constexpr bool present() {
        return n == 1u && fmpi2c_present();
    }
    template <uint8_t n>
    [[gnu::always_inline]] static Regs::Block<Word>& regs() {
        return block_at<Regs::Block<Word>>(fmpi2c_base());
    }
    template <uint8_t n>
    static constexpr IRQn_Type event_irq() {
        return fmpi2c_event_irq();
    }
    template <uint8_t n>
    static constexpr IRQn_Type error_irq() {
        return fmpi2c_error_irq();
    }

    template <uint8_t>
    static void bus_clock(bool on) {
        Rcc::apb1_clock(fmpi2c_clock_mask(), on);
    }
    template <uint8_t>
    static bool bus_clock() {
        return Rcc::apb1_clock(fmpi2c_clock_mask());
    }
    template <uint8_t>
    static void reset() {
        Rcc::apb1_reset(fmpi2c_clock_mask());
    }
    static constexpr uint32_t bus_hz(uint32_t core_hz) { return apb_hz_at(core_hz, false); }

    static constexpr FmpI2cClock kernel_default = FmpI2cClock::pclk;
    template <uint8_t>
    static bool kernel_clock(FmpI2cClock k) {
        return fmpi2c_clock_valid(k) && Rcc::fmpi2c_kernel_clock(static_cast<uint8_t>(k));
    }
    template <uint8_t>
    static FmpI2cClock kernel_clock() {
        return static_cast<FmpI2cClock>(Rcc::fmpi2c_kernel_clock());
    }
    static constexpr bool kernel_moves(FmpI2cClock k) { return k != FmpI2cClock::hsi; }
    static constexpr uint32_t kernel_hz_at(FmpI2cClock k, uint32_t core_hz) {
        return k == FmpI2cClock::hsi ? 0u : k == FmpI2cClock::sysclk ? core_hz : bus_hz(core_hz);
    }
    static constexpr bool kernel_wakes(FmpI2cClock) { return false; }
    // clock-lint: the tasks' init() asserts clock_follows before it asks
    template <uint8_t, typename Clock>
    static uint32_t kernel_begin(Clock clock, FmpI2cClock k) {
        switch (k) {
            case FmpI2cClock::pclk: return apb_hz(clock, false);
            case FmpI2cClock::sysclk: return clock_hz(clock);
            case FmpI2cClock::hsi: return Rcc::hsi_ready() ? hsi_hz : 0u;
            default: return 0u;
        }
    }

    template <uint8_t>
    static constexpr bool smbus() {
        return fmpi2c_smbus_claimed();
    }
    template <uint8_t>
    static constexpr bool wakes() {
        return false;
    }
    template <uint8_t>
    static constexpr uint8_t exti_line() {
        return 0xFF;
    }
    template <uint8_t>
    static void wake_line(bool) {}

    static constexpr bool pad_carries(uint8_t, StI2cSignal, const PinSel& p) { return p.valid(); }
    static constexpr bool pad_fast_plus(uint8_t, const PinSel&) { return Syscfg::has_fast_mode_plus(); }
    template <uint8_t, PinSel, PinSel>
    static void fast_plus(bool on) {
        (void)Syscfg::fast_mode_plus(on, on);
    }
    template <uint8_t, PinSel, PinSel>
    static bool fast_plus() {
        return Syscfg::fast_mode_plus_scl() && Syscfg::fast_mode_plus_sda();
    }

    /// A stream's request is a wire of table 28, checked by engine_carries().
    static constexpr DmaPeriph dma_periph = DmaPeriph::fmpi2c;
    template <uint8_t>
    static constexpr uint8_t dma_rx_request() {
        return 0;
    }
    template <uint8_t>
    static constexpr uint8_t dma_tx_request() {
        return 0;
    }
    template <typename Engine, bool transmit>
    static constexpr bool engine_carries() {
        return sizeof(typename Engine::element) == 1u &&
               fmpi2c_dma_placement_valid(transmit, Engine::controller, Engine::stream, Engine::channel);
    }
    template <typename Tx>
    [[gnu::always_inline]] static void engine_start(std::span<const uint8_t> run) {
        Tx::mark_busy();
        (void)Tx::start_claimed(run);
    }
    /// SxNDTR falls as a beat is stored into the data register or read from
    /// it (9.3.3), not when direct mode reads ahead from memory (9.3.13).
    template <typename Tx>
    static uint16_t engine_unsent() {
        return Tx::progress().remaining;
    }
    /// EN falls when the block's last beat is done.
    template <typename Rx>
    static bool engine_done() {
        return Rx::idle();
    }
    template <typename Rx>
    static uint16_t engine_unread() {
        return static_cast<uint16_t>(Rx::remaining());
    }
    /// In direct mode a byte read is stored at once, and stop() reads EN back
    /// clear, which it is once the beat under way is done (9.3.15).
    template <typename Rx>
    static bool engine_drained(uint16_t, uint32_t) {
        return true;
    }
};

static_assert(I2cV2Chip<Stm32f4FmpI2c>);

// ---- the names a program uses ------------------------------------------------------

using FmpI2cPins = StI2cPins<PinSel, PinSpeed>;
using FmpI2cHostConfig = StI2cSetup<Stm32f4FmpI2c>;

constexpr bool fmpi2c_pins_valid(const FmpI2cPins& p) { return st_i2c_pins_valid<Stm32f4FmpI2c>(1, p); }

template <uint8_t n>
using FmpI2c = I2cV2<Stm32f4FmpI2c, n>;

template <uint8_t n, FmpI2cPins pins, typename TxEngine = NoDmaEngine, typename RxEngine = NoDmaEngine>
using FmpI2cHost = I2cV2Host<Stm32f4FmpI2c, n, pins, TxEngine, RxEngine>;

template <uint8_t n, FmpI2cPins pins>
using FmpI2cClient = I2cV2Client<Stm32f4FmpI2c, n, pins>;

} // namespace brio
