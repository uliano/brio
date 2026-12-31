/*
 * sim_wwdg_v1.hpp
 *
 * ST's system window watchdog, versions 1 and 2, made of RAM: the
 * peripheral that brio/st/wwdg_v1.hpp drives, counting the simulated bus
 * clock. Beside it SimWwdg, the chip's table that puts the driver on it.
 *
 *     using Table = brio::SimWwdg<brio::WwdgV2Regs>;
 *     using Wwdg = brio::WwdgV1<Table>;
 *     Table::reset({.access = 8}, {.phase = 3000});     // the machine at time zero
 *     Wwdg::start(0x7F);
 *     brio::SimBus::advance(...);
 *     Table::block.resets();                            // did it bite, when, and why
 *
 * The model is written from the manual (RM0444 Rev 6 chapter 29, whose
 * rules are RM0440's chapter 36, RM0481's chapter 50 and RM0090's chapter
 * 22) over the register description the driver uses, and from what was
 * measured on silicon where the manual is silent (docs/st/wwdg_v1.md).
 *
 * TIME. The bus clock is the core's over `bus_divider`. A first divider
 * counts 4096 bus cycles, a second one 2^WDGTB of those, and the counter
 * steps when both have wrapped. Neither starts afresh at a write of CR: the
 * first step after one comes after anything from nothing to a whole step
 * ("the unknown status of the prescaler", 29.3.3), and `phase` is where in
 * it the machine wakes. The second divider is one free-running count, whose
 * low bits WDGTB selects; with `finishes` it is, as was measured on the
 * STM32H562RG, a count that goes on to its last wrap of 128 after a change
 * to a shorter one.
 *
 * A COUNTER THAT STANDS. With `stands` the counter does not move until WDGA is
 * set and its dividers start from nothing with it, as was measured on WCH's
 * parts (docs/st/wwdg_v1.md), and the block has the reset line they stop it
 * with, reset_line().
 *
 * WHAT IT REPORTS as a breach, beside what the registers' description
 * forbids (brio/host/sim_registers.hpp): an access with the clock gate
 * closed, which reads 0 and writes nothing; CR written with T6 clear and
 * the watchdog neither started nor starting, which 29.3.4 warns about and
 * no verb needs.
 *
 * WHAT IT DOES NOT DO: the hardware mode of the option bytes; the
 * debugger's freeze, a bit it only keeps.
 *
 * A RESET is an event: its cause and its instant are kept, the block goes
 * back to its reset state, its clock gate closed, and `on_reset`, if a test
 * gave one, is called. It may throw, which is how a test takes the program
 * under it away, as a reset does.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <vector>

#include "host/sim_bus.hpp"
#include "host/sim_chip.hpp"
#include "host/sim_registers.hpp"
#include "st/wwdg_v1.hpp"

namespace brio {

enum class SimWwdgCause : uint8_t {
    timeout,   ///< T6 fell
    window,    ///< a refresh above the window
    asked,     ///< CR written with WDGA set and T6 clear
};

struct SimWwdgReset {
    SimWwdgCause cause;
    uint64_t at;   ///< SimBus::now() at the reset
};

/// What a test may set of the watchdog's clock.
struct SimWwdgPace {
    uint32_t bus_divider = 1;   ///< core cycles to a bus cycle
    uint32_t phase = 0;         ///< bus cycles already counted by the dividers when the machine wakes
    bool finishes = false;      ///< a shorter step waits for the second divider's last wrap
    bool stands = false;        ///< the counter waits for WDGA
};

template <typename Regs>
class SimWwdgV1 {
public:
    typename Regs::template Block<SimWord> block{};

    /// Power on: the pace, no reset on record, no hook.
    void power(const SimWwdgPace& pace) {
        pace_ = pace;
        resets_.clear();
        on_reset = nullptr;
        first_ = pace.phase % 4096u;
        second_ = pace.phase / 4096u % 128u;
        at_ = SimBus::now();
        system_reset();
    }

    /// Any reset of the system.
    void system_reset() {
        gate(false);
        regs_.reset();
        finishing_ = false;
    }

    /// The block's own reset line: its registers, and not the gate.
    void reset_line() {
        regs_.reset();
        finishing_ = false;
    }

    void (*on_reset)(const SimWwdgReset&) = nullptr;
    const std::vector<SimWwdgReset>& resets() const { return resets_; }

    /// The clock gate: closed, the counter stands still.
    void gate(bool open) {
        at_ = SimBus::now();
        open_ = open;
    }
    bool gate() const { return open_; }

    /// The interrupt output. The manual gives EWI alone; with WDGA clear the
    /// request was measured not to come (29.2: "if enabled and the watchdog
    /// activated").
    bool raised() const {
        return regs_.has(Regs::Sr::reg, Regs::Sr::ewif) && regs_.has(Regs::Cfr::reg, Regs::Cfr::ewi) &&
               regs_.has(Regs::Cr::reg, Regs::Cr::wdga);
    }

    // ---- SimDevice ------------------------------------------------------------

    uint32_t read(uint32_t offset, uint8_t) {
        if (closed("read")) {
            return 0;
        }
        return regs_.software_read(offset);
    }

    void write(uint32_t offset, uint32_t value, uint8_t bytes) {
        if (closed("written")) {
            return;
        }
        const bool was_enabled = regs_.has(Regs::Cr::reg, Regs::Cr::wdga);
        const uint32_t counter = regs_.get(Regs::Cr::reg, Regs::Cr::t);
        const uint32_t steps = divisor();
        regs_.software_write(offset, value, bytes);
        if (offset == Regs::Cfr::reg.offset && pace_.finishes && divisor() < steps) {
            finishing_ = true;
        }
        if (offset != Regs::Cr::reg.offset) {
            return;
        }
        if (pace_.stands && !was_enabled) {
            at_ = SimBus::now();
            first_ = 0;
            second_ = 0;
        }
        if (was_enabled && counter > regs_.get(Regs::Cfr::reg, Regs::Cfr::w)) {
            bite(SimWwdgCause::window);
        } else if ((value & Regs::Cr::t6) == 0u) {
            if (regs_.has(Regs::Cr::reg, Regs::Cr::wdga)) {
                bite(SimWwdgCause::asked);
            } else {
                regs_.breach("CR written with T6 clear");
            }
        }
    }

    uint64_t next() const {
        const bool runs = open_ && (!pace_.stands || regs_.has(Regs::Cr::reg, Regs::Cr::wdga));
        return runs ? at_ + static_cast<uint64_t>(4096u - first_) * pace_.bus_divider : SimBus::never;
    }

    /// The first divider wraps.
    void run() {
        at_ = SimBus::now();
        first_ = 0;
        second_ = (second_ + 1u) % 128u;
        if (finishing_) {
            if (second_ != 0u) {
                return;
            }
            finishing_ = false;
        }
        if (second_ % divisor() != 0u) {
            return;
        }
        const uint32_t counter = regs_.get(Regs::Cr::reg, Regs::Cr::t);
        regs_.set(Regs::Cr::reg, Regs::Cr::t, (counter - 1u) & 0x7Fu);
        if (counter == 0x41u) {
            regs_.set(Regs::Sr::reg, Regs::Sr::ewif, 1);
        }
        if (counter == 0x40u && regs_.has(Regs::Cr::reg, Regs::Cr::wdga)) {
            bite(SimWwdgCause::timeout);
        }
    }

private:
    uint32_t divisor() const { return 1u << regs_.get(Regs::Cfr::reg, Regs::Cfr::wdgtb); }

    bool closed(const char* what) const {
        if (!open_) {
            regs_.breach(std::string(what) + " with its clock gate closed");
        }
        return !open_;
    }

    void bite(SimWwdgCause cause) {
        const SimWwdgReset r{cause, SimBus::now()};
        resets_.push_back(r);
        system_reset();
        if (on_reset != nullptr) {
            on_reset(r);
        }
    }

    SimRegisters regs_{Regs::block, "WWDG"};
    SimWwdgPace pace_{};
    std::vector<SimWwdgReset> resets_{};
    bool open_ = false;
    bool finishing_ = false;
    uint32_t first_ = 0;    // bus cycles in the first divider at `at_`
    uint32_t second_ = 0;
    uint64_t at_ = 0;
};

/// The table: one window watchdog of the version `R` on the simulated chip,
/// its early interrupt on line 0. `closes` is whether software can close the
/// clock gate, or a reset alone does; `stands`, a counter that waits for the
/// start on a block with a reset line.
template <typename R, bool closes = true, bool stands = false>
struct SimWwdg : SimChip {
    using Regs = R;
    static constexpr bool gate_closes = closes;
    static constexpr bool counts_unstarted = !stands;

    static inline SimWwdgV1<R> block{};

    static auto& regs() { return block.block; }
    static constexpr uint8_t irq() { return 0; }

    static void bus_clock(bool on) {
        SimBus::idle();
        if (on || closes) {
            block.gate(on);
        }
    }
    static bool bus_clock() {
        SimBus::idle();
        return block.gate();
    }

    static void block_reset()
        requires stands
    {
        SimBus::idle();
        block.reset_line();
    }

    static bool debug_freeze() { return frozen; }
    static void debug_freeze(bool on) { frozen = on; }
    static inline bool frozen = false;

    static void reset(const SimPace& pace = {}, SimWwdgPace watchdog = {}) {
        SimChip::reset(pace);
        watchdog.stands = stands;
        block.power(watchdog);
        SimBus::attach(block, &block.block, sizeof block.block);
        SimBus::wire(irq(), [](const void* m) { return static_cast<const SimWwdgV1<R>*>(m)->raised(); }, &block);
        frozen = false;
    }
};

static_assert(SimDevice<SimWwdgV1<WwdgV1Regs>> && SimDevice<SimWwdgV1<WwdgV2Regs>>);
static_assert(WwdgV1Chip<SimWwdg<WwdgV1Regs>> && WwdgV1Chip<SimWwdg<WwdgV2Regs>>);

} // namespace brio
