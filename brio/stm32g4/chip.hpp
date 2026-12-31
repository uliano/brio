/*
 * chip.hpp (stm32g4)
 *
 * Stm32g4Chip: what the drivers of brio/st/ ask of a chip, answered for
 * the STM32G4 (brio/st/chip.hpp says what each member is for). A program
 * never names it: the family's own headers bind it to a driver
 * (brio/stm32g4/spi.hpp is one), with the table of the peripheral's
 * instances, a type derived from this one.
 *
 * Everything here is a name or a constant, but for hold() and
 * beat_aligned(), a few instructions callable from any context.
 */

#pragma once

#include <stdint.h>

#include "stm32g4xx.h"

#include "st/chip.hpp"
#include "stm32g4/delay.hpp"
#include "stm32g4/dma_engine.hpp"
#include "stm32g4/nvic.hpp"
#include "stm32g4/pin.hpp"
#include "stm32g4/platform.hpp"
#include "util/register.hpp"

namespace brio {

struct Stm32g4Chip {
    Stm32g4Chip() = delete;

    using Chip = Stm32g4Chip;
    using Word = MmioWord;
    using Platform = Stm32g4Platform<>;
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
    static bool beat_aligned(const volatile void* at, uint8_t bytes) { return dma_beat_aligned(at, bytes); }

    /// The levels and the interrupts by meaning (stm32g4/dma_engine.hpp).
    static constexpr DmaPriority dma_level_loses = DmaPriority::very_high;
    static constexpr DmaPriority dma_level_waits = DmaPriority::high;
    static constexpr DmaPriority dma_level_copy = DmaPriority::low;
    static constexpr DmaIrq dma_irq_end = DmaIrq::complete_and_error;
    static constexpr DmaIrq dma_irq_error = DmaIrq::error_only;
    template <typename Engine>
    static void arm_engine(volatile void* data, uint8_t request, DmaPriority level, DmaIrq irq) {
        Engine::arm(data, request, level, irq);
    }

    template <typename Clock>
    static constexpr DelayBound delay_bound = &brio::delay_bound<Clock>;

    /// A load, a test, an exit branch not taken, the decrement and a taken
    /// branch back: 2 + 1 + 1 + 1 + 2 cycles on the Cortex-M4 (ARM DDI 0439B
    /// 3.3.1, table 3-1, whose taken branch is one cycle and a pipeline
    /// refill of one to three: the least is counted). The load is not one of
    /// the pipelined pairs of 3.3.2: a test follows it.
    static constexpr uint32_t poll_turn_cycles = 7;

    /// The pointer in any core register the compiler picks: a Cortex-M4 load
    /// takes its base from the high registers as from the low ones.
    template <typename T>
    [[gnu::always_inline]] static void hold(T*& base) {
        __asm__("" : "+r"(base));
    }
};

static_assert(StChip<Stm32g4Chip>);

} // namespace brio
