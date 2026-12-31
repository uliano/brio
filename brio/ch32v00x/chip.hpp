/*
 * chip.hpp (ch32v00x)
 *
 * The CH32V00x's answers to what every driver of brio/st/ asks of a chip
 * (st/chip.hpp, StChip): the register word, the critical section, the
 * interrupt controller, the pads, the DMA's words, the wait. The part every
 * peripheral's table shares; a peripheral's own table derives from it and
 * adds its instances.
 *
 * Three of the answers are of a kind an STM32 has not. A pad has no function
 * number: a whole column of pads is chosen for an instance in the AFIO
 * (ch32v00x/afio.hpp), so Pad<sel>'s function() takes no code. A DMA channel is
 * wired to its requests, so arm_engine() has no use for a request's number,
 * and the check that an engine sits on the channel its request is wired to is
 * made where the engine is named. And the engines of ch32v00x/dma.hpp claim
 * their channel when they are armed unless they are told that somebody has:
 * arm_engine() tells them, for a driver of brio/st/ claims by
 * engine_claimed().
 */

#pragma once

#include <stdint.h>

#include "ch32v00x/delay.hpp"
#include "ch32v00x/dma_engine.hpp"
#include "ch32v00x/pfic.hpp"
#include "ch32v00x/pin.hpp"
#include "ch32v00x/platform.hpp"
#include "st/chip.hpp"
#include "util/dma_owner.hpp"
#include "util/register.hpp"

namespace brio {

struct Ch32v00xChip {
    Ch32v00xChip() = delete;

    using Chip = Ch32v00xChip;
    using Word = MmioWord;
    using Platform = Ch32v00xPlatform<>;
    using Guard = InterruptGuard;
    using Irq = brio::Irq;
    using Interrupts = Pfic;

    using PinSel = brio::Pad;
    /// An output of this family has one speed: the word is here for the drivers
    /// that carry one, and changes nothing.
    enum class PinSpeed : uint8_t { fast };
    using PinRef = brio::PinRef;
    template <brio::Pad sel>
    using Pad = Pin<sel.port, sel.pin>;

    /// A pad has no function number here: an instance's signals move between
    /// pads as a column of the AFIO, so the table of every block with pads has
    /// a route() (st_route(), st/chip.hpp).
    static constexpr bool pads_by_column = true;

    using NoEngine = NoDmaEngine;
    using DmaPriority = brio::DmaPriority;
    /// Which of a channel's events interrupt.
    enum class DmaIrq : uint8_t { complete_and_error, error_only };
    template <typename Engine, typename Owner>
    static consteval bool engine_claimed() {
        if constexpr (Engine::present) {
            return dma_claim<DmaSlotId<1, Engine::channel>, Owner>;
        } else {
            return true;
        }
    }
    /// Whether an address is aligned for a bus access of `bytes`.
    [[gnu::always_inline]] static bool beat_aligned(const volatile void* at, uint8_t bytes) {
        return (reinterpret_cast<uintptr_t>(at) & (bytes - 1u)) == 0u;
    }

    static constexpr DmaPriority dma_level_loses = DmaPriority::very_high;
    static constexpr DmaPriority dma_level_waits = DmaPriority::high;
    static constexpr DmaPriority dma_level_copy = DmaPriority::low;
    static constexpr DmaIrq dma_irq_end = DmaIrq::complete_and_error;
    static constexpr DmaIrq dma_irq_error = DmaIrq::error_only;
    template <typename Engine>
    static void arm_engine(volatile void* data, uint8_t request, DmaPriority level, DmaIrq irq) {
        (void)request;
        (void)Engine::template arm<void>(
            data, irq == dma_irq_error ? Engine::flag_error : Engine::flag_complete | Engine::flag_error, level);
    }

    template <typename Clock>
    static constexpr DelayBound delay_bound = &brio::delay_bound<Clock>;

    /// A load, a test, a branch not taken, the decrement and the branch back:
    /// five instructions, none of them less than a cycle.
    static constexpr uint32_t poll_turn_cycles = 5;

    /// The pointer in any core register the compiler picks.
    template <typename T>
    [[gnu::always_inline]] static void hold(T*& base) {
        __asm__("" : "+r"(base));
    }
};

static_assert(StChip<Ch32v00xChip>);

} // namespace brio
