/*
 * tamp_g0.hpp
 *
 * ST's tamper and backup block, TAMP, in the versions that stand beside the
 * real-time clock of version 3: the STM32G0's and the STM32G4's
 * (brio/st/regs/tamp_g0.hpp) and the STM32H5's (brio/st/regs/tamp_h5.hpp).
 * Two things in one block: some 32-bit registers that keep their words
 * through every system reset, Stop, Standby and, on a battery, without VDD;
 * and detectors, on pads and inside the chip, that erase those words when
 * something they watch happens. On the version 2 of the clock (STM32F4)
 * both are in the clock's own block, and brio/st/rtc_v2.hpp has them.
 *
 * TampG0<Table> is a template over the chip's table, the same one its
 * RtcV2 takes, with the members TampG0Chip adds. A program includes its
 * family's rtc.hpp, which binds the table and calls the type Tamp:
 *
 *     Tamp::backup(0, 0xCAFE);                    // after RtcDomain::open()
 *     const uint32_t note = Tamp::backup(0);      // after the next reset
 *
 * The power control's DBP bit gates every store, the family's RtcDomain
 * opens it, and the clock's keys do not reach here (RM0444 31.3.3). A store
 * made with the gate shut is dropped, and reading back is how a program
 * learns it.
 *
 * No verb waits and none masks interrupts. The arming ones are
 * read-modify-writes of CR1, CR2 and IER, for setup or an active object's
 * handler; a backup register is one access, from any context, and so are
 * flag() and clear_flags().
 *
 * What a program keeping words here must know: ANY armed tamper erases
 * them, the internal ones are armed out of a domain reset on the STM32G0
 * and the STM32G4 (31.6.1: CR1 resets to 0xFFFF0000), and while a tamper's
 * flag stands the registers read 0 and take nothing. erase_source_armed()
 * answers the first question, clear_flags() ends the second.
 *
 * What the block has and the driver does not offer is docs/st/rtc_v2.md's
 * list.
 */

#pragma once

#include <stdint.h>

#include <concepts>

#include "st/regs/tamp_g0.hpp"
#include "st/regs/tamp_h5.hpp"
#include "st/rtc_v2.hpp"

namespace brio {

/// What TampG0 asks of a chip's table beside RtcV2Chip.
template <typename C>
concept TampG0Chip = RtcV2Chip<C> && requires {
    /// The description the chip's block follows, and the block.
    typename C::TampRegs;
    { C::tamp_regs() } -> std::same_as<typename C::TampRegs::template Block<typename C::Word>&>;
    { C::tamp_irq } -> std::convertible_to<typename C::Irq>;
    { C::tamp_line } -> std::convertible_to<uint8_t>;
    /// How many inputs the driver offers and which internal tampers the
    /// chip has, as CR1's mask; how many backup registers.
    { C::tamp_inputs } -> std::convertible_to<uint8_t>;
    { C::tamp_internal } -> std::convertible_to<uint32_t>;
    { C::tamp_backup_count } -> std::convertible_to<uint8_t>;
};

/**
 * The block's flags, one bit each: input n at bit n - 1, internal tamper n
 * at bit 15 + n, in the status, the masked status and the clear register,
 * and in the enables. A tamper the chip has not is 0 here.
 */
template <typename C>
struct TampG0Flags {
    static constexpr uint32_t input(uint8_t index) {
        return index >= 1u && index <= C::tamp_inputs ? 1u << (index - 1u) : 0u;
    }
    static constexpr uint32_t internal_source(uint8_t y) {
        return y >= 1u && y <= 16u ? (1u << (15u + y)) & C::tamp_internal : 0u;
    }
    static constexpr uint32_t tamper1 = input(1);
    static constexpr uint32_t tamper2 = input(2);
    static constexpr uint32_t tamper3 = input(3);
    static constexpr uint32_t lse_monitor = internal_source(3);
    static constexpr uint32_t hse_monitor = internal_source(4);
    static constexpr uint32_t calendar_overflow = internal_source(5);
    static constexpr uint32_t manufacturer_readout = internal_source(6);
    /// Every input the version has, armed by this driver or by another program.
    static constexpr uint32_t external = C::TampRegs::Sr::reg.defined() & 0xFFFFu;
    static constexpr uint32_t internal = C::tamp_internal;
    static constexpr uint32_t all = external | internal;
};

/// The tamper and backup block of the chip `C` describes, a monostate.
template <TampG0Chip C>
struct TampG0 {
    TampG0() = delete;

    using Regs = typename C::TampRegs;
    using Flag = TampG0Flags<C>;
    using Rtc = RtcV2<C>;

    /// The STM32H5's has a mode that blocks instead of erasing, an erase
    /// and a block by command, and a counter.
    static constexpr bool has_potential_mode = requires { typename Regs::Cr3; };
    /// Whether the clock's timestamp and the tampers come through one EXTI
    /// line that latches: they are served together then.
    static constexpr bool shared_latched_line = C::rtc_line_latched && C::tamp_line == C::rtc_stamp_line;

    static constexpr uint8_t backup_count = C::tamp_backup_count;
    static constexpr uint8_t input_count = C::tamp_inputs;
    static constexpr uint32_t internal_present = C::tamp_internal;
    static constexpr bool has_internal_tampers = internal_present != 0u;
    static constexpr uint8_t exti_line = C::tamp_line;
    static constexpr typename C::Irq irq() { return C::tamp_irq; }

    [[gnu::always_inline]] static auto& regs() { return C::tamp_regs(); }

    // ---- the backup registers ----------------------------------------------

    /// Register `n`; 0 past the end, and for all of them while a tamper flag
    /// stands.
    static uint32_t backup(uint8_t n) { return n < backup_count ? uint32_t{regs().BKPR[n]} : 0u; }
    /// Write one. False past the end alone: a store that the domain's gate
    /// or a standing flag dropped is seen by reading back.
    static bool backup(uint8_t n, uint32_t value) {
        if (n >= backup_count) {
            return false;
        }
        regs().BKPR[n] = value;
        return true;
    }
    template <uint8_t n>
    static uint32_t backup() {
        static_assert(n < backup_count, "brio Tamp: this chip has no backup register n");
        return regs().BKPR[n];
    }
    template <uint8_t n>
    static void backup(uint32_t value) {
        static_assert(n < backup_count, "brio Tamp: this chip has no backup register n");
        regs().BKPR[n] = value;
    }

    // ---- the registers as they are -----------------------------------------

    static uint32_t config1() { return regs().CR1; }
    static uint32_t config2() { return regs().CR2; }
    static uint32_t config3() requires has_potential_mode { return regs().CR3; }
    static uint32_t filter() { return regs().FLTCR; }
    static uint32_t interrupts() { return regs().IER; }
    static uint32_t status() { return regs().SR; }
    static uint32_t masked_status() { return regs().MISR; }

    static bool any_armed() { return (regs().CR1 & Flag::external) != 0u; }
    static bool any_internal_armed() { return (regs().CR1 & Flag::internal) != 0u; }
    /// Whether anything is armed that would erase or block the registers.
    static bool erase_source_armed() { return (regs().CR1 & Flag::all) != 0u; }

    static bool flag(uint32_t mask) { return (regs().SR & mask) != 0u; }
    /// Clear flags: what lets the same tamper be seen again, gives the
    /// backup registers back, and lets the chip enter Standby. The domain is
    /// open first: with its write protection on (DBP clear) the store is lost,
    /// and on an STM32H543 or H553 it hangs the chip until a system reset
    /// (ES0683 2.10.3).
    static void clear_flags(uint32_t mask) { regs().SCR = mask & Flag::all; }

    // ---- the inputs --------------------------------------------------------

    /// Whether an input can be armed so with the filter `f`: the mask is
    /// for the filtered detection and excludes the interrupt (31.3.4).
    static constexpr bool input_valid(const TamperInput& t, TamperFilter f) {
        return Flag::input(t.index) != 0u && !(t.masked && (t.interrupt || f == TamperFilter::edge));
    }

    /// The detection every input shares. False, nothing written, while one
    /// is armed: it "must be configured before enabling" them (31.6.1).
    static bool filter_config(const TamperConfig& c) {
        if (any_armed()) {
            return false;
        }
        using F = typename Regs::Fltcr;
        regs().FLTCR = F::tampfreq.of(static_cast<uint32_t>(c.sampling)) | F::tampflt.of(static_cast<uint32_t>(c.filter)) |
                       F::tampprch.of(static_cast<uint32_t>(c.precharge)) | (c.pullup ? 0u : uint32_t{F::tamppudis});
        return true;
    }
    static TamperFilter filter_mode() { return static_cast<TamperFilter>(Regs::Fltcr::tampflt.in(regs().FLTCR)); }

    static bool armed(uint8_t index) { return (regs().CR1 & Flag::input(index)) != 0u; }

    /**
     * Arm one input: the trigger, what it does to the backup registers and
     * its interrupt, then its enable. A pad already at the active level is a
     * tamper at once in the edge mode (31.3.4's caution). False, nothing
     * written, for an input that input_valid() refuses or one already armed:
     * the configuration of a live input is not changed.
     */
    static bool arm(const TamperInput& t) requires(input_count > 0u) {
        if (!input_valid(t, filter_mode()) || armed(t.index)) {
            return false;
        }
        const uint32_t bit = Flag::input(t.index);
        // CR2 has the three bits of an input at n - 1, 15 + n and 23 + n.
        cr2_change(bit | (bit << 16) | (bit << 24),
                   (t.erase_backups ? 0u : bit) | (t.masked ? bit << 16 : 0u) |
                       (t.trigger == TamperTrigger::high_level_or_falling_edge ? bit << 24 : 0u));
        enable(bit, t.interrupt);
        return true;
    }
    /// Disarm one, its interrupt with it. False for an input the chip has not.
    static bool disarm(uint8_t index) requires(input_count > 0u) {
        const uint32_t bit = Flag::input(index);
        if (bit == 0u) {
            return false;
        }
        disable(bit);
        return true;
    }

    // ---- the internal tampers ----------------------------------------------

    static bool internal_armed(uint8_t y) { return (regs().CR1 & Flag::internal_source(y)) != 0u; }

    /**
     * Arm or disarm internal tamper `y`, by the manual's number: 5 is the
     * calendar's overflow in every version, and the others are the family's
     * table (docs/<family>/rtc.md). An event erases the backup registers.
     * False, nothing written, for a tamper the chip has not.
     */
    static bool internal_tamper(uint8_t y, bool on, bool interrupt = false) requires(!has_potential_mode) {
        const uint32_t bit = Flag::internal_source(y);
        if (bit == 0u) {
            return false;
        }
        on ? enable(bit, interrupt) : disable(bit);
        return true;
    }
    /// The STM32H5's: `potential` blocks the secrets until the flag is
    /// cleared and leaves their erase to erase(); without it the event
    /// erases them - the backup registers, SRAM2 and the rest of
    /// RM0481 Table 569.
    static bool internal_tamper(uint8_t y, bool on, bool interrupt = false, bool potential = false)
        requires has_potential_mode
    {
        const uint32_t bit = Flag::internal_source(y);
        if (bit == 0u) {
            return false;
        }
        if (on) {
            const uint32_t mode = bit >> 16;
            regs().CR3 = potential ? (regs().CR3 | mode) : (regs().CR3 & ~mode);
            enable(bit, interrupt);
        } else {
            disable(bit);
        }
        return true;
    }
    template <uint8_t y>
    static bool internal_tamper(bool on, bool interrupt = false, bool potential = false) {
        static_assert(Flag::internal_source(y) != 0u, "brio Tamp: this chip has no internal tamper y");
        if constexpr (has_potential_mode) {
            return internal_tamper(y, on, interrupt, potential);
        } else {
            return internal_tamper(y, on, interrupt);
        }
    }

    // ---- the secrets, on the STM32H5 (RM0481 52.4.10) ----------------------

    /// Refuse the backup registers to the program: they read 0 and take
    /// nothing until this is off again.
    static void block(bool on) requires has_potential_mode {
        cr2_change(Regs::Cr2::bkblock, on ? uint32_t{Regs::Cr2::bkblock} : 0u);
    }
    static bool blocked() requires has_potential_mode { return (regs().CR2 & Regs::Cr2::bkblock) != 0u; }

    /// Erase all that a tamper would, SRAM2 with it: a program with
    /// variables there loses them. The erase runs on after the call, one AHB
    /// clock a word of SRAM2 (RM0481 6.3.4), and blocks the access to the
    /// backup registers meanwhile (its table 569): a word stored right after
    /// it may be lost, so the program waits for RtcDomain::sram2_erasing() to
    /// be false, as after a tamper in the confirmed mode. The domain is open
    /// first: an STM32H543 or H553 hangs on this store with DBP clear
    /// (ES0683 2.10.3).
    static void erase() requires has_potential_mode { cr2_change(0, Regs::Cr2::bkerase); }

    /// Whether the backup SRAM is among what a tamper erases.
    static void backup_sram_protected(bool on) requires has_potential_mode {
        regs().RPCFGR = on ? uint32_t{Regs::Rpcfgr::rpcfg0} : 0u;
    }
    static bool backup_sram_protected() requires has_potential_mode {
        return (regs().RPCFGR & Regs::Rpcfgr::rpcfg0) != 0u;
    }

    /// The counter that only goes up, by one a call, and stops at its top
    /// (52.7.16).
    static uint32_t counter() requires has_potential_mode { return regs().COUNT1R; }
    static void counter_increment() requires has_potential_mode { regs().COUNT1R = 0u; }

    // ---- the interrupt -----------------------------------------------------

    /// Open the EXTI line; a program that arms a tamper with its interrupt
    /// calls it once.
    static void wake_line_open() { C::rtc_line_open(exti_line); }

    /**
     * The handler body: the tamper flags that stand with their interrupt
     * enabled, cleared and returned. One load, and one store when there is
     * one. On the STM32H5, with a timestamp asked of the tamper, the clear
     * within three ck_apre of the event loses the timestamp (RM0481 51.6.20).
     */
    [[gnu::always_inline]] static uint32_t isr() requires(!shared_latched_line) {
        const uint32_t served = regs().MISR & Flag::all;
        if (served != 0u) {
            regs().SCR = served;
        }
        return served;
    }

    /// What tamper_stamp_isr() served: this block's flags, and the clock's.
    struct Served {
        uint32_t tamper = 0;
        uint32_t stamp = 0;
    };
    /**
     * The handler body where the tampers and the timestamp share a line that
     * latches: an event of the one that comes while the other's flag stands
     * makes no edge on the line, so both are looked at until neither has a
     * flag, three times at most.
     */
    [[gnu::always_inline]] static Served tamper_stamp_isr() requires shared_latched_line {
        Served served{};
        C::rtc_line_clear(exti_line);
        for (uint8_t pass = 0; pass < 3u; ++pass) {
            const uint32_t tamper = regs().MISR & Flag::all;
            const uint32_t stamp = Rtc::masked_status() & Rtc::stamp_flags;
            if ((tamper | stamp) == 0u) {
                break;
            }
            regs().SCR = tamper;
            Rtc::regs().SCR = stamp;
            served.tamper |= tamper;
            served.stamp |= stamp;
            for (uint32_t i = 0; i < 64u && (flag(tamper) || Rtc::flag(stamp)); ++i) {
            }
        }
        return served;
    }

private:
    static void cr2_change(uint32_t clear, uint32_t set) { regs().CR2 = (regs().CR2 & ~clear) | set; }
    static void enable(uint32_t bit, bool interrupt) {
        regs().IER = interrupt ? (regs().IER | bit) : (regs().IER & ~bit);
        regs().CR1 = regs().CR1 | bit;
    }
    static void disable(uint32_t bit) {
        regs().CR1 = regs().CR1 & ~bit;
        regs().IER = regs().IER & ~bit;
    }
};

} // namespace brio
