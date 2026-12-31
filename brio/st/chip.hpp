/*
 * chip.hpp (st)
 *
 * What a driver of this stratum asks of the chip it runs on.
 *
 * brio/st/ holds one driver per VERSION of a peripheral ST builds: the SPI
 * of the STM32G0 and of the STM32G4 is one design, so it is one driver
 * (brio/st/spi_v3.hpp), and so on for each block. A version's driver knows
 * the block and nothing around it. Where an instance sits, which bit opens
 * its clock, which interrupt line and which DMA request are its own, how a
 * pad is handed to it: those are the chip's, and a driver takes them from
 * a type it is a template over, the chip's TABLE.
 *
 * A table has two layers. The first is the same for every peripheral of a
 * chip and is StChip below: the register word, the critical section, the
 * interrupt controller, the pads, the DMA's words, the wait. A family writes
 * it once (brio/stm32g0/chip.hpp, brio/stm32g4/chip.hpp), and the host's
 * model of a chip writes it for a PC (brio/host/sim_chip.hpp). The second
 * layer is one block's instances, a type derived from the first, and each
 * driver states its own part of the contract beside itself (SpiV3Chip in
 * brio/st/spi_v3.hpp).
 *
 * A program never names a table. It includes its family's header for the
 * peripheral, which binds the two and gives the types the names every brio
 * target uses (brio/stm32g0/spi.hpp: Spi<n>, SpiHost<...>, SpiClient<...>).
 *
 * StLine, the second thing here, is what two drivers on one interrupt line
 * share: the count that keeps the line enabled until the last of them lets
 * it go. st_route(), the third, is for a chip that moves an instance's
 * signals between pads as a set.
 */

#pragma once

#include <stdint.h>

#include <concepts>

#include "kernel/platform.hpp"
#include "util/delay_rate.hpp"
#include "util/dma_owner.hpp"

namespace brio {

/**
 * The part of a chip's table every driver of the stratum reads. Each
 * member is here because a driver needs it; the types are the family's
 * own, and the drivers use no other name of the family.
 */
template <typename C>
concept StChip =
    requires {
        /// The table's first layer itself, whichever block's table C is:
        /// the key of what is shared between blocks (StLine).
        typename C::Chip;
        /// One register: MmioWord on a chip, the model's word on a PC.
        typename C::Word;
        /// The kernel's Platform and the critical section of a few
        /// instructions (the RAII guard) a driver decides under.
        typename C::Platform;
        typename C::Guard;
        /// What the interrupt controller calls a line, and its verbs on
        /// one: Interrupts::enable(line), Interrupts::disable(line).
        typename C::Irq;
        typename C::Interrupts;
        /// A pad with the alternate function that routes a signal to it, the
        /// slew class of an output, and an output line a request carries by
        /// value (a chip select). `C::template Pad<sel>` is the pad's own
        /// type: function(code[, {.speed = ...}]), read(), release().
        typename C::PinSel;
        typename C::PinSpeed;
        typename C::PinRef;
        /// The DMA's words: the empty engine slot, a channel's level, which
        /// of a channel's events interrupt. Each controller has names of its
        /// own for the last two, so a driver takes them by meaning.
        typename C::NoEngine;
        typename C::DmaPriority;
        typename C::DmaIrq;
        { C::NoEngine::present } -> std::convertible_to<bool>;
        /// The level of an engine whose peripheral LOSES data while it waits
        /// (a receiver that overruns), of one whose peripheral only waits with
        /// it (a transmitter, a stretched clock), and of a copy
        /// (docs/design/dma.md).
        { C::dma_level_loses } -> std::convertible_to<typename C::DmaPriority>;
        { C::dma_level_waits } -> std::convertible_to<typename C::DmaPriority>;
        { C::dma_level_copy } -> std::convertible_to<typename C::DmaPriority>;
        /// An interrupt at the end of a block and at an error, or at an error
        /// alone, for a block whose end another edge proves.
        { C::dma_irq_end } -> std::convertible_to<typename C::DmaIrq>;
        { C::dma_irq_error } -> std::convertible_to<typename C::DmaIrq>;
        /// The least core cycles one turn of a polling loop costs - a load
        /// from the peripheral, a test, a counter down, a branch back - which
        /// turns a time into a count of turns that is never too short.
        { C::poll_turn_cycles } -> std::convertible_to<uint32_t>;
        /// Whether an engine's channel is claimed for this owner
        /// (util/dma_owner.hpp), a constant that compiles or refuses.
        { C::template engine_claimed<typename C::NoEngine, DmaOwner<DmaPeriph::spi, 1, DmaSignal::tx>>() }
            -> std::same_as<bool>;
    } &&
    Platform<typename C::Platform> &&
    requires(typename C::Irq line, const typename C::PinSel sel, typename C::PinRef pad, const volatile void* at,
             uint8_t bytes, typename C::Word* base) {
        C::Interrupts::enable(line);
        C::Interrupts::disable(line);
        { sel.valid() } -> std::same_as<bool>;
        { sel.port == sel.port && sel.pin == sel.pin } -> std::convertible_to<bool>;
        pad.set();
        pad.clear();
        /// Whether an address is aligned for a DMA beat of `bytes`.
        { C::beat_aligned(at, bytes) } -> std::same_as<bool>;
        /// One more, checked where a driver names an engine and not here, for
        /// an empty slot has nothing to arm:
        ///     C::template arm_engine<Engine>(data, request, level, irq)
        /// binds the engine to a data register and to the request that paces
        /// it, whatever its controller calls the operation.
        /// Keep a block's base in a register for as long as the pointer is
        /// used, so that a tight loop reaches every register as an offset from
        /// it: one empty instruction to the compiler, none to the chip.
        C::hold(base);
    };

/// The half of the contract that is a template over the program's clock,
/// checked where a clock is in hand: the busy-wait a driver binds at init()
/// (util/delay_rate.hpp's DelayBound).
template <typename C, typename Clock>
concept StChipClock = requires {
    { C::template delay_bound<Clock> } -> std::convertible_to<DelayBound>;
};

/**
 * st_route<C, n>(column): choose the set of pads instance `n` speaks on.
 *
 * An STM32 gives each pad a function number, and a pad's function() is all a
 * driver calls. A CH32 has one field of its AFIO per instance instead, whose
 * value moves all its signals together, a COLUMN of the manual's remap table
 * (CH32FV2x_V3xRM 10.2.11). The table C of a block on such a chip has
 *
 *     template <uint8_t n> static bool route(uint8_t column);
 *
 * which writes that field, the AFIO's bus clock seen to, and answers false
 * for a column the instance has not. A driver calls st_route() once, in
 * init(), before the pads' function(), so that no pad drives while the signal
 * behind it is still another's, and gives up its init() on a false.
 *
 * The first layer of such a chip's tables says `pads_by_column = true`, and
 * then a table without a route() of this shape - forgotten, misspelt, or of
 * another argument - does not compile. On a chip that says nothing there is no
 * column to choose: 0 is `true` and no instruction, any other is false.
 */
template <typename C, uint8_t n>
[[gnu::always_inline]] inline bool st_route(uint8_t column) {
    if constexpr (requires { C::template route<n>(column); }) {
        return C::template route<n>(column);
    } else {
        static_assert(!requires { requires C::pads_by_column; },
                      "brio st_route: this chip moves an instance's pads as a column of its AFIO, and "
                      "the block's table has no `template <uint8_t n> static bool route(uint8_t column)`");
        return column == 0u;
    }
}

/**
 * StLine<Chip, line>: the drivers' hold on one interrupt line.
 *
 * Several instances may sit on one line (SPI2 and SPI3 on an STM32G0B1),
 * so the line is enabled when its first user takes it and disabled when the
 * last gives it back, never under another user. A user keeps a flag of its
 * own and hands it to both verbs: a second take() or a give() without a
 * take() changes nothing, so an init() repeated without a release() counts
 * once. Called by the drivers' init() and release() alone, setup verbs; the
 * count's test and change sit under one guard, a few instructions, so that
 * two active objects of a preemptive kernel cannot both read the same
 * count.
 */
template <typename Chip, typename Chip::Irq line>
struct StLine {
    StLine() = delete;

    static void take(bool& held) {
        typename Chip::Guard guard;   // the decision: the count's test and change
        if (held) {
            return;
        }
        held = true;
        if (users_++ == 0u) {
            Chip::Interrupts::enable(line);
        }
    }

    static void give(bool& held) {
        typename Chip::Guard guard;
        if (!held) {
            return;
        }
        held = false;
        if (--users_ == 0u) {
            Chip::Interrupts::disable(line);
        }
    }

    /// How many users hold the line now.
    static uint8_t users() { return users_; }

private:
    static inline uint8_t users_ = 0;
};

} // namespace brio
