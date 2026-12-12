/*
 * sim_clock.hpp
 *
 * A dynamic clock made of RAM: the contract every family's DynamicClock
 * keeps (util/clock.hpp, docs/design/clock.md "A rate change asks, then
 * tells" and "Three situations"), over a tree that is a variable, so the
 * host suites can drive real users - a simulated PL011 or ST USART, a
 * test's own ticker - through a switch, a refused switch, a failed one
 * and a crystal's failure, with no chip anywhere. It is what the power
 * manager's clock round is proved on before any board (test/test_power_round).
 *
 * The smallest use, as test/test_clock spells it:
 *
 *     using Clock = SimDynamicClock<SimRates<48'000'000, 24'000'000, 8'000'000>, Port, Tick>;
 *     Clock::init();                              // the first rate, telling nobody
 *     if (SimClockBench::set<Clock>(24'000'000) == RateChange::busy) {
 *         // a user had work in flight: nothing moved (the bench's port: a
 *         // program switches through the power manager's round)
 *     }
 *     SimClockBench::fail_next = true;            // the next switch's root does not start
 *     SimClockBench::crystal_fails();             // the security system's fall to the fallback
 *     (void)Clock::failure_isr();                 // the body a family's NMI handler calls
 *     (void)Clock::follow_failure();              // the forced commit, main context: done, or failed
 *
 * A pack whose rates are all on an internal oscillator is SimRates<hz...>;
 * SimCrystalRates<mask, hz...> marks the rates a simulated crystal feeds,
 * bit i for rate i, so a frequency two rates share resolves as on a family
 * (index_of(hz), docs/design/clock.md "A rate named by its frequency").
 *
 * The tree has one fact, the rate in force (SimClockBench::hz), and the
 * faults a test arms: `fail_next`, a switch whose root never starts (the
 * clock goes back to the rate it left), `fail_return` beside it, the rate
 * left not coming back either (the clock lands on the fallback and tells
 * every user), `fall_inside`, the crystal stopping in the middle of a
 * switch (the failure's body runs there and its record wins), and a
 * crystal failure, which moves the tree to the fallback - the LAST rate of
 * the pack, which a test names as the internal oscillator's - and raises
 * the flag failure_isr() reads. The
 * clock's members are the families' own, one for one: the state byte,
 * prepare(), commit(), abandon(), set(), the keyed forms, run_begins(),
 * failure_isr() and follow_failure(). Single-threaded, as the host is;
 * nothing waits.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>
#include <concepts>
#include <utility>

#include "util/clock.hpp"

namespace brio {

/// The simulated tree: the rate in force and the two faults.
struct SimClockBench {
    SimClockBench() = delete;
    static inline uint32_t hz = 0;            ///< the rate the tree runs at
    static inline bool fail_next = false;     ///< the next switch's root never starts
    static inline bool fail_return = false;   ///< ... and the rate it left does not come back either
    static inline bool fall_inside = false;   ///< the crystal stops in the middle of the next switch
    static inline bool css_flag = false;      ///< the security system's flag
    static inline uint32_t fallback_hz = 0;   ///< where a crystal's failure lands
    static inline uint32_t switches = 0;      ///< hardware switches made

    static void reset() {
        hz = 0;
        fail_next = false;
        fail_return = false;
        fall_inside = false;
        css_flag = false;
        fallback_hz = 0;
        switches = 0;
    }
    /// The crystal stops: the tree falls to the fallback and the flag rises.
    static void crystal_fails() {
        hz = fallback_hz;
        css_flag = true;
    }

    /// The bench's own port into a simulated clock's unkeyed switch, which
    /// a program cannot reach (the switch is the power manager's): what
    /// test/test_clock drives the users' contract through, one verb each.
    template <class C>
    static RateChange set(uint32_t rate) { return C::set(rate); }
    template <class C>
    static ClockReady prepare(uint32_t rate) { return C::prepare(rate); }
    template <class C>
    static RateChange commit() { return C::commit(); }
    template <class C>
    static void abandon() { C::abandon(); }
};

/// The pack of rates, in hertz, the first the boot rate and the last the
/// fallback a crystal's failure lands on; bit i of `crystal_mask` set says
/// rate i is fed by the simulated crystal, clear by an internal RC
/// oscillator - what a figure two rates share resolves by
/// (docs/design/clock.md, "A rate named by its frequency").
template <uint32_t crystal_mask, uint32_t... Hz>
struct SimCrystalRates {
    static_assert(sizeof...(Hz) <= 32u, "SimCrystalRates: a bit of the mask per rate");
};
/// A pack whose every rate is fed by an internal RC oscillator.
template <uint32_t... Hz>
using SimRates = SimCrystalRates<0u, Hz...>;

template <typename RateList, ClockUser... Users>
struct SimDynamicClock;

template <uint32_t crystal_mask, uint32_t... Hz, ClockUser... Users>
struct SimDynamicClock<SimCrystalRates<crystal_mask, Hz...>, Users...> {
    static constexpr bool is_static = false;
    static constexpr uint8_t rate_count = sizeof...(Hz);
    static_assert(rate_count >= 1, "SimDynamicClock: at least the boot rate");
    static_assert((users_serve<Users...>(Hz) && ...),
                  "SimDynamicClock: a listed user cannot serve one of the pack's rates");

    static uint32_t hz() { return hz_; }
    static constexpr uint32_t rate_hz(uint8_t i) { return rates_[i]; }
    static uint8_t rate_index() { return idx_; }
    template <typename U>
    static constexpr bool lists = (std::same_as<U, Users> || ...);

    friend struct SimClockBench;

    /// Whether rate i is fed by the simulated crystal.
    static constexpr bool rate_from_crystal(uint8_t i) { return crystal_[i]; }
    /// The rate `hz` names by the families' rule (util/clock.hpp's
    /// rate_named_by_hz): the one at `hz`, the crystal's of a crystal rate
    /// and its RC twin, rate_count for none or for twins fed alike.
    static constexpr uint8_t index_of(uint32_t hz) {
        if constexpr (!rate_figures_twin(rates_)) {
            for (uint8_t i = 0; i < rate_count; ++i) {
                if (rates_[i] == hz) {
                    return i;
                }
            }
            return rate_count;
        } else {
            return rate_named_by_hz(rates_, crystal_, hz);
        }
    }
    /// Whether every figure of the pack names a rate by that rule.
    static constexpr bool rates_named_by_hz() { return rate_figures_name_rates(rates_, crystal_); }

    /// The boot rate, telling nobody; the bench's fallback set to the
    /// pack's last rate. The state back to `boot`.
    static bool init() {
        running_ = false;
        failed_ = false;
        pending_ = no_rate;
        SimClockBench::fallback_hz = rates_[rate_count - 1u];
        SimClockBench::hz = rates_[0];
        hz_ = rates_[0];
        idx_ = 0;
        return true;
    }
    /// Start at `hz`, a rate of the pack, telling nobody (a family's
    /// init(hz)). False when the pack has no such rate.
    static bool init(uint32_t hz) {
        if (state() != ClockState::boot) {
            return false;   // not a boot any more: the rate changes through the manager's round
        }
        const uint8_t i = index_of(hz);
        if (i >= rate_count) {
            return false;
        }
        (void)init();
        SimClockBench::hz = rates_[i];
        hz_ = rates_[i];
        idx_ = i;
        return true;
    }

    static ClockState state() {
        if (failed_) {
            return ClockState::failed;
        }
        return running_ ? ClockState::running : ClockState::boot;
    }
    static void run_begins() { running_ = true; }

private:   // the switch is the power manager's: its key below, nothing else (util/clock.hpp)
    static ClockReady prepare(uint32_t hz) {
        if (running_ || failed_) {
            pending_ = no_rate;
            return ClockReady::cannot;
        }
        return prepare_rate(index_of(hz));
    }
    static ClockReady prepare(RateKey, uint32_t hz) {
        if (failed_) {
            pending_ = no_rate;
            return ClockReady::cannot;
        }
        return prepare_rate(index_of(hz));
    }

    static RateChange commit() {
        if (pending_ >= rate_count) {
            return RateChange::refused;
        }
        const uint8_t i = pending_;
        pending_ = no_rate;
        users_hold_tick<Users...>();
        if (SimClockBench::fall_inside) {
            // The crystal stops while the switch runs: the body runs there,
            // and its record wins over the switch in progress.
            SimClockBench::fall_inside = false;
            SimClockBench::crystal_fails();
            (void)failure_isr();
        }
        if (failed_) {
            users_commit_tick<Users...>(hz_);   // the held tick runs at the record
            return RateChange::failed;
        }
        if (SimClockBench::fail_next) {
            SimClockBench::fail_next = false;
            if (!SimClockBench::fail_return) {
                // The root never started: back on the rate it left, only
                // the held tick told (restarted there).
                users_commit_tick<Users...>(hz_);
                return RateChange::failed;
            }
            // Neither came back: the clock lands on the fallback and tells
            // every user the rate the silicon is at.
            SimClockBench::fail_return = false;
            SimClockBench::hz = SimClockBench::fallback_hz;
            idx_ = static_cast<uint8_t>(rate_count - 1u);
            hz_ = rates_[idx_];
            users_commit<false, Users...>(hz_);
            return RateChange::failed;
        }
        SimClockBench::hz = rates_[i];
        SimClockBench::switches = SimClockBench::switches + 1u;
        hz_ = rates_[i];
        idx_ = i;
        users_commit<false, Users...>(hz_);
        return RateChange::done;
    }
    static void abandon() { pending_ = no_rate; }

    static RateChange set(uint32_t hz) { return finish(prepare(hz)); }
public:
    static RateChange set(RateKey key, uint32_t hz) { return finish(prepare(key, hz)); }
    /// The keyed switch to the rate at index `i`, named exactly (the pack
    /// may hold two rates at one figure, as a family's pack may).
    static RateChange set_index(RateKey, uint8_t i) {
        if (failed_) {
            pending_ = no_rate;
            return RateChange::refused;
        }
        return finish(prepare_rate(i));
    }

    /// The security system's body: the flag read and cleared, the state
    /// `failed`, the rate the fallback's, the tick users told at once.
    static bool failure_isr() {
        if (!SimClockBench::css_flag) {
            return false;
        }
        SimClockBench::css_flag = false;
        failed_ = true;
        idx_ = static_cast<uint8_t>(rate_count - 1u);
        hz_ = rates_[idx_];
        users_commit_tick<Users...>(hz_);
        return true;
    }
    /// The forced commit: every user moved to the fallback by
    /// users_fail_over(), the ticks too, no prepare(), the state back to what it was
    /// before the fall; done, failed (a user cannot follow) or refused (no
    /// failure).
    static RateChange follow_failure() {
        if (!failed_) {
            return RateChange::refused;
        }
        pending_ = no_rate;
        const bool all = users_fail_over<false, Users...>(hz_);
        failed_ = false;
        return all ? RateChange::done : RateChange::failed;
    }

private:
    static constexpr uint8_t no_rate = 0xFFu;
    static constexpr uint32_t rates_[rate_count] = {Hz...};
    template <typename Seq>
    struct CrystalBits;
    template <size_t... I>
    struct CrystalBits<std::index_sequence<I...>> {
        static constexpr bool bits[sizeof...(I)] = {(((crystal_mask >> I) & 1u) != 0u)...};
    };
    static constexpr const bool (&crystal_)[rate_count] = CrystalBits<std::make_index_sequence<rate_count>>::bits;

    static ClockReady prepare_rate(uint8_t i) {
        pending_ = no_rate;
        if (i >= rate_count || !users_serve<Users...>(rates_[i])) {
            return ClockReady::cannot;
        }
        const ClockReady r = users_prepare<Users...>(rates_[i]);
        if (r == ClockReady::ready) {
            pending_ = i;
        }
        return r;
    }
    static RateChange finish(ClockReady r) {
        if (r == ClockReady::ready) {
            return commit();
        }
        return r == ClockReady::busy ? RateChange::busy : RateChange::refused;
    }

    static inline uint32_t hz_ = rates_[0];
    static inline uint8_t idx_ = 0;
    static inline uint8_t pending_ = no_rate;
    /// The state as the families keep it: one byte per fact, no byte
    /// read-modify-written by one side and written by the other (running_
    /// main context's, failed_ set by the failure body and cleared by
    /// follow_failure() and init()).
    static inline bool running_ = false;
    static inline bool failed_ = false;
};

}  // namespace brio
