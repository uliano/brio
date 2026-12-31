/*
 * chip.hpp (stm32h5)
 *
 * Stm32h5Chip: what the drivers of brio/st/ ask of a chip, answered for
 * the STM32H5 (brio/st/chip.hpp says what each member is for). A program
 * never names it: the family's own headers bind it to a driver, with the
 * table of the peripheral's instances, a type derived from this one.
 *
 * Everything here is a name or a constant, but for hold(), beat_aligned()
 * and arm_engine(): the first two a few instructions callable from any
 * context, the third a setup verb.
 */

#pragma once

#include <stdint.h>

#include "stm32h5xx.h"

#include "st/chip.hpp"
#include "stm32h5/delay.hpp"
#include "stm32h5/dma_engine.hpp"
#include "stm32h5/nvic.hpp"
#include "stm32h5/pin.hpp"
#include "stm32h5/platform.hpp"
#include "util/register.hpp"

namespace brio {

struct Stm32h5Chip {
    Stm32h5Chip() = delete;

    using Chip = Stm32h5Chip;
    using Word = MmioWord;
    using Platform = Stm32h5Platform<>;
    using Guard = InterruptGuard;
    using Irq = IRQn_Type;
    using Interrupts = Nvic;

    using PinSel = brio::PinSel;
    using PinSpeed = brio::PinSpeed;
    using PinRef = brio::PinRef;
    template <brio::PinSel sel>
    using Pad = Pin<sel.port, sel.pin>;

    using NoEngine = NoDmaEngine;
    using DmaPriority = brio::DmaPriority;
    using DmaIrq = brio::DmaIrq;
    template <typename Engine, typename Owner>
    static consteval bool engine_claimed() {
        return dma_engine_claim<Engine, Owner>();
    }
    /// RM0481 16.4.10: the addresses of a burst "must be aligned with the
    /// respective data width".
    static bool beat_aligned(const volatile void* at, uint8_t bytes) {
        return (reinterpret_cast<uintptr_t>(at) & static_cast<uintptr_t>(bytes - 1u)) == 0u;
    }

    /// The levels and the interrupts by meaning (stm32h5/dma_engine.hpp).
    static constexpr DmaPriority dma_level_loses = DmaPriority::high;
    static constexpr DmaPriority dma_level_waits = DmaPriority::low_weight_high;
    static constexpr DmaPriority dma_level_copy = DmaPriority::low_weight_low;
    static constexpr DmaIrq dma_irq_end = DmaIrq::complete_and_error;
    static constexpr DmaIrq dma_irq_error = DmaIrq::error_only;
    template <typename Engine>
    static void arm_engine(volatile void* data, uint8_t request, DmaPriority level, DmaIrq irq) {
        Engine::arm(data, request, level, irq);
    }

    template <typename Clock>
    static constexpr DelayBound delay_bound = &brio::delay_bound<Clock>;

    /// A load, two tests, the decrement and a branch back are five
    /// instructions. ARM publishes no cycle table for the Cortex-M33, which can
    /// issue two of them at once, so the least is counted as three.
    static constexpr uint32_t poll_turn_cycles = 3;

    /// The pointer in any core register the compiler picks: a Cortex-M33
    /// load takes its base from the high registers as from the low ones.
    template <typename T>
    [[gnu::always_inline]] static void hold(T*& base) {
        __asm__("" : "+r"(base));
    }
};

static_assert(StChip<Stm32h5Chip>);

} // namespace brio
