/*
 * dma_engine.hpp
 *
 * What a driver with an optional DMA engine slot names without the DMA
 * controller itself: the empty engine every slot of this stratum holds
 * today (NoDmaEngine: the Uart's two), the level an engine would arm at
 * (DmaPriority) and the claim that gives an engine's channel to one
 * owner. A program meets it as a default template argument it never
 * spells: `Uart<2, console_pins>` has `NoDmaEngine` in both slots.
 *
 * Nothing here runs code: these are types and constants, read at compile
 * time. This stratum has no DMA driver yet (the STM32G4's DMA1, DMA2 and
 * DMAMUX: docs/stm32g4/README.md, "What is not in this stratum, and
 * why"), so no engine exists
 * to put in a slot; the vocabulary is the controller's own, so that the
 * driver, when it is written, fills the slots without a change to a task.
 */

#pragma once

#include <stdint.h>

#include "util/dma_owner.hpp"

namespace brio {

/// The empty engine slot: a task whose slot holds it moves that direction
/// in its own interrupt handler (the slot's `present` is all a task asks).
struct NoDmaEngine {
    NoDmaEngine() = delete;
    static constexpr bool present = false;
};

/// DMA_CCRx.PL (RM0440 12.6.3), the enumerator's value the register's.
enum class DmaPriority : uint8_t {
    low = 0,
    medium = 1,
    high = 2,
    very_high = 3,
};

/// The claim a transport makes in its class body for each engine slot:
/// the engine's channel given to `Owner`; nothing for an empty slot. A
/// compile-time constant, true where it compiles.
template <typename Engine, typename Owner>
consteval bool dma_engine_claim() {
    if constexpr (Engine::present) {
        return dma_claim<DmaSlotId<Engine::controller, Engine::channel>, Owner>;
    } else {
        return true;
    }
}

} // namespace brio
