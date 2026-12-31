/*
 * i2c.hpp (stm32f4)
 *
 * The I2C of the STM32F4, I2C1 to I2C3 (RM0090 ch. 27, RM0390 ch. 24,
 * RM0383 ch. 18, RM0386 ch. 29): a bus for a program - a sensor, a touch
 * controller or a converter on two wires, this chip the controller, or this
 * chip answering as a target. The block is ST's I2C version 1 and its driver
 * is brio/st/i2c_v1.hpp, where each verb says what it does, from where it is
 * called and what it waits for; this file is the chip's table and the names a
 * program uses:
 *
 *   I2c<n>                the resource, the registers as verbs;
 *   I2cHost<n, pins, ...> the engine util/i2c_bus.hpp's I2cBus drives;
 *   I2cClient<n, pins>    the target side.
 *
 * Some parts carry a fourth I2C of another design, stm32f4/fmpi2c.hpp's.
 *
 * The smallest use, a bus with one device driven from the loop:
 *
 *     constexpr brio::I2cPins pins{.scl = {'A', 8, brio::PinFunction::af4},
 *                                  .sda = {'C', 9, brio::PinFunction::af4}};
 *     using Bus = brio::I2cHost<3, pins>;
 *     Bus::init(clock);   // after the clock task: both speeds solved for APB1
 *     extern "C" void I2C3_EV_IRQHandler() { if (Bus::isr()) { done = true; } }
 *     extern "C" void I2C3_ER_IRQHandler() { if (Bus::error_isr()) { done = true; } }
 *     ...
 *     // r: one Request. True: already complete, read Bus::status(), no vector follows.
 *     // False: r's buffers lent until done.
 *     if (Bus::start(r)) { done = true; }
 *
 * and under the arbiter the vectors post the completion instead:
 * `if (Bus::isr()) { post<Arb>(TransferDone{Bus::status()}); }`. With DMA
 * engines in the two slots (stm32f4/dma.hpp's DmaTxEngine and DmaRxEngine)
 * both streams' vectors call dma_isr() in the same way.
 *
 * What this chip decides:
 *
 *  - Every I2C is on APB1, whose rate the timing registers divide: the core's
 *    rate through APB1's prescaler, 45 MHz at the most (50 on the F411), 42 on
 *    the F405 class.
 *  - The noise filters' register is on every part but the F405 class, whose
 *    device header has none (stm32f4/device_tables.hpp's i2c_has_filter()): a
 *    filter asked for there is refused.
 *  - A DMA request is wired to one, two or three cells (controller, stream,
 *    channel), all on DMA1: an engine anywhere else does not compile, nor on a
 *    part class whose manual was not read.
 *  - The device header carries no pin table, so nothing here can check an
 *    alternate function: AF4 is the I2C's on most pads and AF9 on a few, by
 *    the part's data sheet.
 *
 * docs/stm32f4/i2c.md has the facts and the measurements of this chip,
 * docs/st/i2c_v1.md the block.
 */

#pragma once

#include <stdint.h>

#include <optional>
#include <span>

#include "stm32f4xx.h"

#include "st/i2c_v1.hpp"
#include "stm32f4/chip.hpp"
#include "stm32f4/clock.hpp"
#include "stm32f4/device_tables.hpp"
#include "stm32f4/dma_engine.hpp"
#include "stm32f4/pin.hpp"

namespace brio {

// ---- the vocabulary and the arithmetic, by the names a program uses -----------------

using I2cFlag = I2cV1Flag;
using I2cSpeed = I2cV1Speed;
using I2cDuty = I2cV1Duty;
using I2cTiming = I2cV1Timing;
using I2cFilter = I2cV1Filter;
using I2cAddressConfig = I2cV1AddressConfig;
using I2cSmbusConfig = I2cV1SmbusConfig;
using I2cHostConfig = I2cV1HostConfig;
using I2cClientConfig = I2cV1ClientConfig;
using I2cClientEvent = I2cV1ClientEvent;

inline constexpr uint32_t i2c_pe_settings = i2c_v1_pe_settings;
inline constexpr uint8_t i2c_speed_count = i2c_v1_speed_count;
inline constexpr uint32_t i2c_min_pclk_hz = i2c_v1_min_pclk_hz;
inline constexpr uint32_t i2c_min_fast_pclk_hz = i2c_v1_min_fast_pclk_hz;
inline constexpr uint32_t i2c_max_pclk_hz = i2c_v1_max_pclk_hz;
inline constexpr uint16_t i2c_ccr_mask = i2c_v1_ccr_mask;
inline constexpr uint16_t i2c_ccr_min_standard = i2c_v1_ccr_min_standard;
inline constexpr uint16_t i2c_ccr_min_fast = i2c_v1_ccr_min_fast;
inline constexpr uint8_t i2c_trise_mask = i2c_v1_trise_mask;
inline constexpr uint16_t i2c_standard_rise_ns = i2c_v1_standard_rise_ns;
inline constexpr uint16_t i2c_fast_rise_ns = i2c_v1_fast_rise_ns;
inline constexpr uint8_t i2c_dma_fault = i2c_v1_dma_fault;

inline constexpr auto& i2c_speed_hz = i2c_v1_speed_hz;
inline constexpr auto& i2c_scl_hz = i2c_v1_scl_hz;
inline constexpr auto& i2c_repeated_start_at_risk = i2c_v1_repeated_start_at_risk;
inline constexpr auto& i2c_digital_filter_max = i2c_v1_digital_filter_max;
inline constexpr auto& i2c_address_config_valid = i2c_v1_address_config_valid;

constexpr std::optional<I2cTiming> i2c_timing_for(uint32_t pclk, I2cSpeed speed, I2cDuty duty = I2cDuty::ratio_2,
                                                  uint16_t rise_ns = 0) {
    return i2c_v1_timing_for(pclk, speed, duty, rise_ns);
}

template <typename Tx, typename Rx>
constexpr bool i2c_engines_distinct() {
    return i2c_v1_engines_distinct<Tx, Rx>();
}

/// Whether an engine sits on a cell of the request mapping that carries
/// instance `n`'s transmit (or receive) request. True for an absent engine,
/// and FALSE on a part class whose table was not read: a refusal, never a guess.
template <uint8_t n, typename E, bool transmit>
constexpr bool i2c_engine_placed() {
    if constexpr (!E::present) {
        return true;
    } else {
        return i2c_dma_placement_valid(n, transmit, E::controller, E::stream, E::channel);
    }
}

// ---- the chip's table ----------------------------------------------------------------

/// The STM32F4's instances of the block (I2cV1Chip).
struct Stm32f4I2c : Stm32f4Chip {
    using Regs = I2cV1Regs;
    using PinPull = brio::PinPull;

    static constexpr bool has_filter = i2c_has_filter();

    template <uint8_t n>
    static constexpr bool present() {
        return i2c_present(n);
    }
    template <uint8_t n>
    [[gnu::always_inline]] static Regs::Block<Word>& regs() {
        return block_at<Regs::Block<Word>>(i2c_base(n));
    }
    template <uint8_t n>
    static constexpr IRQn_Type event_irq() {
        return i2c_event_irq(n);
    }
    template <uint8_t n>
    static constexpr IRQn_Type error_irq() {
        return i2c_error_irq(n);
    }

    static_assert(!i2c_on_apb2(1) && !i2c_on_apb2(2) && !i2c_on_apb2(3), "every I2C of this family is on APB1");
    template <uint8_t n>
    static void bus_clock(bool on) {
        Rcc::apb1_clock(i2c_clock_mask(n), on);
    }
    template <uint8_t n>
    static bool bus_clock() {
        return Rcc::apb1_clock(i2c_clock_mask(n));
    }
    template <uint8_t n>
    static void reset() {
        Rcc::apb1_reset(i2c_clock_mask(n));
    }
    /// Derived from the core's rate by the prescaler's one rule
    /// (stm32f4/clock.hpp), never read back from the RCC, which inside a switch
    /// may still hold the rate being left.
    static constexpr uint32_t bus_hz(uint32_t core_hz) { return apb_hz_at(core_hz, false); }

    static constexpr bool pad_carries(uint8_t, I2cV1Signal, const PinSel& p) { return p.valid(); }

    /// A stream's request is a wire of the request mapping, checked by
    /// engine_carries(): it has no number.
    template <uint8_t>
    static constexpr uint8_t dma_rx_request() {
        return 0;
    }
    template <uint8_t>
    static constexpr uint8_t dma_tx_request() {
        return 0;
    }
    template <uint8_t n, typename Engine, bool transmit>
    static constexpr bool engine_carries() {
        return sizeof(typename Engine::element) == 1u && i2c_engine_placed<n, Engine, transmit>();
    }
    template <typename Tx>
    [[gnu::always_inline]] static void engine_start(std::span<const uint8_t> run) {
        Tx::mark_busy();
        (void)Tx::start_claimed(run);
    }
};

static_assert(I2cV1Chip<Stm32f4I2c>);

// ---- the names a program uses ------------------------------------------------------

/// The pads an I2C link claims, each with the alternate function the data
/// sheet gives that signal on that pad, and the slew class of the falling edge.
using I2cPins = I2cV1Pins<PinSel, PinSpeed>;

constexpr bool i2c_pins_valid(const I2cPins& p) { return i2c_v1_pins_valid<Stm32f4I2c>(1, p); }

template <uint8_t n>
using I2c = I2cV1<Stm32f4I2c, n>;

template <uint8_t n, I2cPins pins, typename TxEngine = NoDmaEngine, typename RxEngine = NoDmaEngine>
using I2cHost = I2cV1Host<Stm32f4I2c, n, pins, TxEngine, RxEngine>;

template <uint8_t n, I2cPins pins>
using I2cClient = I2cV1Client<Stm32f4I2c, n, pins>;

} // namespace brio
