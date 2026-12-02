/*
 * dma_engine.hpp
 *
 * What a driver with an optional DMA engine slot names without the GPDMA
 * itself: the empty engine every slot of this stratum defaults to
 * (NoDmaEngine: the Uart's two), and the vocabulary an owner speaks to its
 * engines - the level an engine arms at (DmaPriority), which of a
 * channel's events interrupt (DmaIrq), the longest block (dma_max_bytes),
 * and the claim that gives an engine's channel to one owner. A program
 * meets it as a default template argument it never spells: `Uart<1,
 * console_pins>` has `NoDmaEngine` in both slots, and naming
 * stm32h5/dma.hpp's `DmaTxEngine` / `DmaRxEngine` there instead is what
 * puts a transport on the GPDMA (docs/stm32h5/dma.md).
 *
 * Nothing here runs code: these are types and constants, read at compile
 * time. It is a file of its own, and not a part of stm32h5/dma.hpp,
 * because a driver with an optional slot must not include the controller,
 * or every program with a console would carry it; `present` is the only
 * thing a task asks of a slot, with `if constexpr`, so every engine branch
 * disappears from a driver whose slots stay empty.
 */

#pragma once

#include <stdint.h>

#include "util/dma_owner.hpp"

namespace brio {

/// The empty engine slot: a task whose slot holds it moves that direction
/// in its own interrupt handler, a byte or a FIFO's worth an entry (the
/// slot's `present` is all a task asks).
struct NoDmaEngine {
    NoDmaEngine() = delete;
    static constexpr bool present = false;
};

/**
 * GPDMA_CxCR.PRIO (RM0481 16.8.9), the enumerator's value the register's.
 * The arbiter (16.4.11, figure 93) is two-tiered: `high` is the
 * time-sensitive class, served by FIXED priority ahead of every lower
 * level and round robin among the channels that share it; the three
 * `low_weight_*` levels share what `high` leaves, round robin with a
 * weight. There are three low queues: a request at `low_weight_low` sits
 * in queue 0, one at `low_weight_mid` in queues 0 and 1, one at
 * `low_weight_high` in queues 0, 1 and 2; each queue grants its requests in
 * turn, and a second round robin alternates between the queues that hold
 * one. Against one `low_weight_low` request, a `low_weight_mid` one takes
 * all of queue 1's grants and half of queue 0's - three quarters to one
 * quarter, three times its share - and a `low_weight_high` one all of
 * queues 1 and 2 and half of 0 - five sixths to one sixth, five times
 * (16.4.11, figure 93 and its example 1). Each master port is arbitrated
 * apart, and the arbiter decides again after every single or burst it
 * grants.
 *
 * The level is the peripheral's (docs/design/dma.md): an engine whose
 * peripheral overruns when starved - a receive ring, an SPI host's receive
 * - arms at `high`, the class nothing below can delay past one burst; a
 * transmit or a paced output at `low_weight_high`, first among the
 * channels that only slow down when starved; a memory-to-memory copy at
 * `low_weight_low`. The engines' defaults are those three by direction
 * (stm32h5/dma.hpp), a driver names its own at the call.
 */
enum class DmaPriority : uint8_t {
    low_weight_low = 0,
    low_weight_mid = 1,
    low_weight_high = 2,
    high = 3,
};

/**
 * Which of a channel's events an engine takes an interrupt on (16.7). A
 * transfer error - a bus error on a data or a link transfer, or a setting
 * the channel refused - is armed by `complete_and_error` and by
 * `error_only`: each one disables the channel in hardware (16.4.17), and
 * its interrupt is the only way an owner that does not poll learns that a
 * block died. The completion is armed by `complete_and_error` alone, for
 * an owner that holds no other proof of it. `none` arms nothing, not even
 * the errors, for an owner that polls the channel itself.
 */
enum class DmaIrq : uint8_t {
    complete_and_error = 0,
    error_only = 1,
    none = 2,
};

/// The most bytes one block carries: GPDMA_CxBR1.BNDT is sixteen bits of
/// BYTES (16.8.12), whatever the beat - so a block of half-words holds
/// 32767 of them and one of words 16383. Here and not in dma.hpp, because
/// a driver with an engine slot cuts its runs to it without including the
/// controller.
inline constexpr uint32_t dma_max_bytes = 0xFFFFu;

/// The claim a transport makes in its class body for each engine slot:
/// the engine's channel, `DmaSlotId<controller, channel>`, given to
/// `Owner`, the request the transport routes to it through REQSEL
/// (16.3.4: any request on any channel, and 16.8.11's caution against one
/// request on two channels at once); nothing for an empty slot. A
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
