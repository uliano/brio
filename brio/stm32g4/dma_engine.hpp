/*
 * dma_engine.hpp
 *
 * What a driver with an optional DMA engine slot names without the DMA
 * controller itself: the empty engine every slot of this stratum holds
 * today (NoDmaEngine: the Uart's two, the SpiHost's two), the level an
 * engine would arm at (DmaPriority), which of a channel's events would
 * interrupt (DmaIrq), whether a buffer is aligned for a beat of a given
 * width (dma_beat_aligned) and the claim that gives an engine's channel to
 * one owner. A program meets it as a default template argument it never
 * spells: `Uart<2, console_pins>` has `NoDmaEngine` in both slots.
 *
 * These are types and constants, read at compile time, but for
 * dma_beat_aligned(), a test of an address callable from any context,
 * which waits for nothing and masks nothing. This stratum has no DMA driver yet (the STM32G4's DMA1, DMA2 and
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

/**
 * Which of a channel's events an engine takes an interrupt on (RM0440
 * 12.5: TCIE and TEIE). A TRANSFER ERROR IS ALWAYS ARMED: it disables the
 * channel in hardware (12.4.7), and its interrupt is how the owner learns
 * that a block died. The COMPLETION is armed unless the owner holds another
 * edge that proves it: an SPI host's transmit block is proved complete by
 * the receive block's completion, every frame that came back having been
 * clocked out first, so a transaction costs one interrupt and not two.
 */
enum class DmaIrq : uint8_t {
    complete_and_error = 0,
    error_only = 1,
};

/// Is `p` aligned for a beat of `bytes` (1, 2 or 4)? RM0440 12.4.3's note:
/// "The AHB master bus source/destination address must be aligned with the
/// programmed size of the transferred single data to the
/// source/destination." A null pointer is aligned: the test is about
/// addresses, the null is the caller's.
inline bool dma_beat_aligned(const volatile void* p, uint8_t bytes) {
    return (reinterpret_cast<uintptr_t>(p) & static_cast<uintptr_t>(bytes - 1u)) == 0u;
}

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
