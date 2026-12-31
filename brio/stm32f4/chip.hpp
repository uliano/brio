/*
 * chip.hpp (stm32f4)
 *
 * Stm32f4Chip: what the drivers of brio/st/ ask of a chip, answered for
 * the STM32F4 (brio/st/chip.hpp says what each member is for). A program
 * never names it: the family's own headers bind it to a driver, with the
 * table of the peripheral's instances, a type derived from this one.
 *
 * Everything here is a name or a constant, but for hold(), beat_aligned()
 * and arm_engine(): the first two a few instructions callable from any
 * context, the third a setup verb.
 */

#pragma once

#include <stdint.h>

#include "stm32f4xx.h"

#include "st/chip.hpp"
#include "stm32f4/delay.hpp"
#include "stm32f4/dma_engine.hpp"
#include "stm32f4/nvic.hpp"
#include "stm32f4/pin.hpp"
#include "stm32f4/platform.hpp"
#include "util/register.hpp"

namespace brio {

struct Stm32f4Chip {
    Stm32f4Chip() = delete;

    using Chip = Stm32f4Chip;
    using Word = MmioWord;
    using Platform = Stm32f4Platform<>;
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
    using DmaIrq = brio::DmaInterrupts;
    template <typename Engine, typename Owner>
    static consteval bool engine_claimed() {
        return dma_engine_claim<Engine, Owner>();
    }
    /// RM0090 10.3.6: under a half-word or word width the address "has to be
    /// aligned" on that boundary.
    static bool beat_aligned(const volatile void* at, uint8_t bytes) {
        return (reinterpret_cast<uintptr_t>(at) & static_cast<uintptr_t>(bytes - 1u)) == 0u;
    }

    /// The levels and the interrupts by meaning (stm32f4/dma_engine.hpp).
    static constexpr DmaPriority dma_level_loses = DmaPriority::very_high;
    static constexpr DmaPriority dma_level_waits = DmaPriority::high;
    static constexpr DmaPriority dma_level_copy = DmaPriority::low;
    static constexpr DmaIrq dma_irq_end = DmaIrq::completion;
    static constexpr DmaIrq dma_irq_error = DmaIrq::errors_only;
    /// The request is part of an engine's type here, its stream and channel
    /// (RM0090 10.3.3), so its number is not used: a peripheral's table says
    /// which engines carry its requests.
    template <typename Engine>
    static void arm_engine(volatile void* data, uint8_t, DmaPriority level, DmaIrq irq) {
        Engine::arm(data, level, irq);
    }

    template <typename Clock>
    static constexpr DelayBound delay_bound = &brio::delay_bound<Clock>;

    /// A load, a test, an exit branch not taken, the decrement and a taken
    /// branch back: 2 + 1 + 1 + 1 + 2 cycles on the Cortex-M4 (ARM DDI 0439B
    /// 3.3.1, table 3-1, whose taken branch is one cycle and a pipeline
    /// refill of one to three: the least is counted).
    static constexpr uint32_t poll_turn_cycles = 7;

    /// The pointer in any core register the compiler picks: a Cortex-M4 load
    /// takes its base from the high registers as from the low ones.
    template <typename T>
    [[gnu::always_inline]] static void hold(T*& base) {
        __asm__("" : "+r"(base));
    }
};

static_assert(StChip<Stm32f4Chip>);

} // namespace brio
