/*
 * dma_engine.hpp
 *
 * The engine slots' vocabulary for the STM32H5's drivers, ahead of the
 * GPDMA driver itself: the empty engine every transport takes by default,
 * the GPDMA's priority levels a driver states its engines' rank in, and
 * the claim that will give a channel to one owner. A program names
 * `NoDmaEngine` only where it spells a task's engine slots out; nothing
 * here runs, everything is compile-time vocabulary.
 *
 * The GPDMA (RM0481 ch. 16) has no driver in this stratum yet: every
 * task here runs on its interrupt engine and every slot is
 * `NoDmaEngine`, and a program that names any other engine is refused
 * at compile time (the claim below). What the GPDMA's channels will be is its chapter's; the two facts
 * that the drivers need already are here:
 *  - a level per channel, GPDMA_CxCR.PRIO (16.8.9): low priority with a
 *    low, middle or high weight, or high priority - four codes, the
 *    enumerator's value the register's;
 *  - one owner per channel (docs/design/dma.md, util/dma_owner.hpp): the
 *    claim below is true for the empty engine, and the GPDMA's engines
 *    will claim their channel through util/dma_owner.hpp the way every
 *    family's do.
 */

#pragma once

#include <stdint.h>

#include "util/dma_owner.hpp"

namespace brio {

/// The empty engine slot: a task whose slot holds it runs on its
/// interrupt engine (the slot's `present` is all a task asks).
struct NoDmaEngine {
    NoDmaEngine() = delete;
    static constexpr bool present = false;
};

/// GPDMA_CxCR.PRIO (RM0481 16.8.9).
enum class DmaPriority : uint8_t {
    low_weight_low = 0,
    low_weight_mid = 1,
    low_weight_high = 2,
    high = 3,
};

/// The claim of an engine's channel for its owner: true for the empty
/// engine, which has no channel. The GPDMA's engines are the GPDMA
/// chapter's, and with them the claim of a real channel.
template <typename Engine, typename Owner>
consteval bool dma_engine_claim() {
    static_assert(!Engine::present,
                  "brio stm32h5: the GPDMA driver is not written yet - every engine slot is NoDmaEngine");
    return true;
}

} // namespace brio
