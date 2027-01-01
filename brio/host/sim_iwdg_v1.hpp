/*
 * sim_iwdg_v1.hpp
 *
 * ST's independent watchdog, versions 1, 2 and 3, made of RAM: the
 * peripheral that brio/st/iwdg_v1.hpp drives, counting down on a slow clock
 * of its own beside the simulated core. Beside it SimIwdg, the chip's table
 * that puts the driver on it.
 *
 *     using Table = brio::SimIwdg<brio::IwdgV2Regs>;
 *     using Iwdg = brio::IwdgV1<Table>;
 *     Table::reset({.access = 8}, {.lsi_hz = 30'100});  // the machine at time zero
 *     Iwdg::arm({.prescaler = Iwdg::Prescaler::div8, .reload = 100});
 *     brio::SimBus::advance(...);
 *     Table::block.resets();                            // did it bite, when, and why
 *
 * The model is written from the manuals (RM0090 Rev 22 chapter 21, RM0444
 * Rev 6 chapter 28, RM0481 Rev 5 chapter 49) over the register description
 * the driver uses, and from what was measured on silicon where a manual is
 * silent (docs/st/iwdg_v1.md). It is meant to be no kinder than the
 * silicon: where neither says when something happens, it happens at the
 * worst moment for the program.
 *
 * TIME. The core runs at SimIwdg::core_hz and the LSI at the rate a test
 * gives, which is not its nominal one. The LSI's periods are counted from
 * the instant it runs, its start-up after the start key; every `divider`
 * periods the counter steps.
 *
 *   an update of   version 1      version 2        version 3
 *   PR             5 periods      6 periods        6 periods
 *   RLR            5 periods      6 steps          6 periods
 *   WINR           -              6 steps          6 periods, then the
 *   EWCR           -              -                next step
 *   a refresh      3 periods, then the next step   2 periods, then the
 *                  (v2: the 4th step)              next step
 *
 * The reset comes reload + 1 steps after a refresh lands. Version 2's
 * reload by a write of WINR lands at the third step; version 3's reloads by
 * a write of WINR or EWCR land at the step after their update bit falls,
 * and carry the reload value that had crossed when the register was
 * written. Table 546 gives those two bits 6 periods and no step: that they
 * wait for one, 32 ms at /1024, was measured on the STM32H562RG
 * (docs/st/iwdg_v1.md). So was it that version 3's steps are the wraps of one
 * count of periods that goes on through a change of prescaler: the first step
 * of a slower one may be short.
 *
 * On a stopped watchdog nothing crosses on versions 1 and 2; on version 3
 * PR and RLR do, while the LSI runs (`lsi_runs`), and WINR and EWCR do not.
 * On version 1 a reload written before the LSI's first period is what the
 * start itself loads. On WCH's build of version 1 it is the clock and not the
 * start that a crossing waits for (docs/st/iwdg_v1.md): `clocked` has it run
 * from the reset, oscillator_on() from that instant. And CH32X035RM 5.3.4
 * gives an update "up to 5 HSI cycles", the core's own clock there and not the
 * one the counter takes (5.2.1): `at_core_rate` has PR and RLR cross in five
 * core cycles, so that their bits may be down before the next instruction.
 *
 * WHAT IT REPORTS as a breach, beside what the registers' description
 * forbids (brio/host/sim_registers.hpp, the update bits' locks among it): a
 * register written while the key has not opened it, which is lost; a
 * register read while its update stands, which gives an old value.
 *
 * WHAT IT DOES NOT DO: the hardware modes and the low-power behaviour of
 * the option bytes; the debugger's freeze, a bit it only keeps.
 *
 * A RESET is an event: its cause and its instant are kept, the block goes
 * back to its reset state, and `on_reset`, if a test gave one, is called.
 * It may throw, which is how a test takes the program under it away, as a
 * reset does.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <algorithm>
#include <concepts>
#include <string>
#include <vector>

#include "host/sim_bus.hpp"
#include "host/sim_chip.hpp"
#include "host/sim_registers.hpp"
#include "st/iwdg_v1.hpp"

namespace brio {

enum class SimIwdgCause : uint8_t {
    timeout,   ///< the counter reached its end
    window,    ///< a refresh above the window
};

struct SimIwdgReset {
    SimIwdgCause cause;
    uint64_t at;   ///< SimBus::now() at the reset
};

/// What a test may set of the watchdog's clock.
struct SimIwdgPace {
    uint32_t lsi_hz = 31'700;
    uint32_t start_us = 120;   ///< from the start key to the LSI's first period
    bool lsi_runs = true;      ///< version 3: the LSI on before the start, for something else
    bool clocked = false;      ///< version 1: the clock runs before the start, and updates cross
    bool at_core_rate = false; ///< version 1: an update takes five cycles of the core's clock
};

template <typename Regs>
class SimIwdgV1 {
public:
    static constexpr bool has_window = IwdgHasWindow<Regs>;
    static constexpr bool has_early_wakeup = IwdgHasEarlyWakeup<Regs>;
    static constexpr bool v1 = !has_window;
    static constexpr bool v2 = has_window && !has_early_wakeup;
    static constexpr bool v3 = has_early_wakeup;

    typename Regs::template Block<SimWord> block{};

    explicit SimIwdgV1(uint32_t core_hz) : core_hz_(core_hz) {}

    /// Power on: the pace, no reset on record, no hook.
    void power(const SimIwdgPace& pace) {
        pace_ = pace;
        resets_.clear();
        on_reset = nullptr;
        system_reset();
    }

    /// Any reset of the system: the watchdog stops and its registers take
    /// their reset values.
    void system_reset() {
        regs_.reset();
        open_ = false;
        started_ = false;
        clocked_ = false;
        loaded_ = false;
        phase_ = 0;
        divider_ = next_divider_ = 4;
        counter_ = 0x0FFF;
        violated_ = false;
        pr_ = rlr_ = winr_ = ewcr_ = {};
        refresh_ = {};
        if ((v3 && pace_.lsi_runs) || (v1 && pace_.clocked)) {
            clock_from(SimBus::now());
        }
    }

    /// Version 1: the oscillator started for something else.
    void oscillator_on() {
        if (!clocked_) {
            clock_from(SimBus::now());
        }
    }

    void (*on_reset)(const SimIwdgReset&) = nullptr;
    const std::vector<SimIwdgReset>& resets() const { return resets_; }

    // ---- the model's inside, for a test ---------------------------------------

    bool started() const { return started_; }
    uint32_t counter() const { return counter_; }
    uint32_t divider() const { return divider_; }
    /// The interrupt output.
    bool raised() const {
        if constexpr (v3) {
            return regs_.has(Regs::Sr::reg, Regs::Sr::ewif) && regs_.has(Regs::Ewcr::reg, Regs::Ewcr::ewie);
        } else {
            return false;
        }
    }

    // ---- SimDevice ------------------------------------------------------------

    uint32_t read(uint32_t offset, uint8_t) {
        if (offset == Regs::Pr::reg.offset) {
            stale(pr_, "PR");
        } else if (offset == Regs::Rlr::reg.offset) {
            stale(rlr_, "RLR");
        }
        if constexpr (has_window) {
            if (offset == Regs::Winr::reg.offset) {
                stale(winr_, "WINR");
            }
        }
        if constexpr (has_early_wakeup) {
            if (offset == Regs::Ewcr::reg.offset) {
                stale(ewcr_, "EWCR");
            }
        }
        return regs_.software_read(offset);
    }

    void write(uint32_t offset, uint32_t value, uint8_t bytes) {
        if (offset == Regs::Kr::reg.offset) {
            regs_.software_write(offset, value, bytes);
            key(value);
            return;
        }
        if (offset == Regs::Sr::reg.offset) {
            regs_.software_write(offset, value, bytes);
            return;
        }
        if constexpr (has_early_wakeup) {
            if (offset == Regs::Ewcr::reg.offset && (value & Regs::Ewcr::ewic) != 0u) {
                regs_.set(Regs::Sr::reg, Regs::Sr::ewif, 0);   // measured: with the key or without it
                if (!open_) {
                    return;
                }
            }
        }
        if (!open_) {
            regs_.breach("offset " + std::to_string(offset) + " written with the registers locked: the write is lost");
            return;
        }
        if (offset == Regs::Pr::reg.offset) {
            start_update(pr_, Regs::Pr::reg, Regs::Sr::pvu, value, bytes);
        } else if (offset == Regs::Rlr::reg.offset) {
            start_update(rlr_, Regs::Rlr::reg, Regs::Sr::rvu, value, bytes);
            rlr_.before_clock = !clocked_ || edges_ == 0u;
        }
        if constexpr (has_window) {
            if (offset == Regs::Winr::reg.offset) {
                // The reload of version 2 needs the other updates done
                // (28.3.2's note); version 3's takes what has crossed.
                winr_.reloads = value != regs_.get(Regs::Winr::reg) &&
                                (v3 || (regs_.get(Regs::Sr::reg) & (Regs::Sr::pvu.mask | Regs::Sr::rvu.mask)) == 0u);
                start_update(winr_, Regs::Winr::reg, Regs::Sr::wvu, value, bytes);
                winr_.reload = regs_.get(Regs::Rlr::reg);
            }
        }
        if constexpr (has_early_wakeup) {
            if (offset == Regs::Ewcr::reg.offset) {
                start_update(ewcr_, Regs::Ewcr::reg, Regs::Sr::ewu, value, bytes);
                ewcr_.reloads = true;   // 49.6
                ewcr_.reload = regs_.get(Regs::Rlr::reg);
            }
        }
    }

    uint64_t next() const {
        const uint64_t edge = clocked_ ? edge_ : SimBus::never;
        return std::min({edge, pr_.standing ? pr_.due : SimBus::never, rlr_.standing ? rlr_.due : SimBus::never});
    }

    void run() {
        const uint64_t now = SimBus::now();
        if (pr_.standing && pr_.due <= now) {
            finish_pr();
        }
        if (rlr_.standing && rlr_.due <= now) {
            finish(rlr_, Regs::Rlr::reg, Regs::Sr::rvu);
        }
        if (!clocked_ || edge_ > now) {
            return;
        }
        ++edges_;
        edge_ = origin_ + (edges_ + 1u) * core_hz_ / pace_.lsi_hz;
        period();
    }

private:
    /// A register's value on its way, and the reload that comes with it.
    struct Update {
        bool standing = false;
        uint32_t value = 0;
        uint32_t gone = 0;       ///< periods or steps since the store
        uint64_t due = SimBus::never;   ///< at_core_rate: when it lands, whatever the periods
        bool before_clock = false;
        bool reloads = false;
        bool ignored = false;    ///< version 3: its refresh met another on its way
        uint32_t reload = 0;
    };
    /// A reload of the counter on its way.
    struct Reload {
        bool standing = false;
        bool by_key = false;     ///< a refresh, which the window judges
        bool loads = true;       ///< false: it occupies the path and changes nothing
        uint32_t value = 0;
        uint32_t gone = 0;       ///< periods (version 2: steps) since it was asked
    };

    static constexpr uint32_t update_periods = v1 ? 5u : 6u;
    static constexpr uint32_t update_steps = 6u;           // version 2's RLR and WINR
    static constexpr uint32_t window_reload_step = 3u;     // version 2
    static constexpr uint32_t refresh_steps = 4u;          // version 2
    static constexpr uint32_t refresh_periods = v1 ? 3u : 2u;

    void stale(const Update& u, const char* name) const {
        if (u.standing) {
            regs_.breach(std::string(name) + " read while its update stands: an old value");
        }
    }

    void clock_from(uint64_t at) {
        clocked_ = true;
        origin_ = at;
        edges_ = 0;
        edge_ = origin_ + core_hz_ / pace_.lsi_hz;
    }

    void key(uint32_t value) {
        open_ = value == Regs::Kr::unlock;
        if (value == Regs::Kr::start && !started_) {
            started_ = true;
            loaded_ = false;
            if (!clocked_) {
                clock_from(SimBus::now() + static_cast<uint64_t>(pace_.start_us) * core_hz_ / 1'000'000u);
            }
            if constexpr (v3) {
                regs_.set(Regs::Sr::reg, Regs::Sr::onf, 1);
            }
        }
        if (value == Regs::Kr::refresh && started_) {
            if (refresh_.standing) {
                return;     // version 3: "this last refresh command is ignored" (49.4.4); the others: one is on its way
            }
            if constexpr (v3) {
                if (winr_.standing || ewcr_.standing) {
                    return; // their own refresh is not completed
                }
            }
            refresh_ = {.standing = true, .by_key = true};
        }
    }

    /// The write judged by the description, and its value held back until
    /// it has crossed: a read gives the old one meanwhile.
    void start_update(Update& u, const Register& r, const Field& bit, uint32_t value, uint8_t bytes) {
        const uint32_t old = regs_.get(r);
        regs_.software_write(r.offset, value, bytes);
        regs_.put(r, old);
        u.standing = true;
        u.value = value & r.bits(Access::rw);
        u.gone = 0;
        u.due = v1 && pace_.at_core_rate ? SimBus::now() + 5u : SimBus::never;
        u.before_clock = u.ignored = false;
        regs_.set(Regs::Sr::reg, bit, 1);
    }
    void finish_pr() {
        finish(pr_, Regs::Pr::reg, Regs::Sr::pvu);
        next_divider_ = 4u << (pr_.value > most_code ? most_code : pr_.value);
        if (!started_) {
            divider_ = next_divider_;
        }
    }
    void finish(Update& u, const Register& r, const Field& bit) {
        u.standing = false;
        regs_.put(r, u.value);
        regs_.set(Regs::Sr::reg, bit, 0);
    }

    /// One period of the LSI.
    void period() {
        [[maybe_unused]] bool stepped = false;
        if (started_ && !loaded_) {
            // The start's own load: the reset value, but for version 1 a
            // reload already waiting for the first period.
            loaded_ = true;
            phase_ = 0;
            counter_ = v1 && rlr_.standing && rlr_.before_clock ? rlr_.value : 0x0FFFu;
            divider_ = next_divider_;
        } else if (started_ && ++phase_ % divider_ == 0u) {
            if constexpr (!v3) {
                phase_ = 0;
            }
            divider_ = next_divider_;   // "effective when the current division sequence is completed" (49.4.4)
            if (!step()) {
                return;                 // it reset
            }
            stepped = true;
        }
        if (!v2 && refresh_.standing) {
            ++refresh_.gone;
        }
        if (pr_.standing && ++pr_.gone >= update_periods) {
            finish_pr();
        }
        if constexpr (!v2) {
            if (rlr_.standing && ++rlr_.gone >= update_periods) {
                finish(rlr_, Regs::Rlr::reg, Regs::Sr::rvu);
            }
        }
        if constexpr (v3) {
            if (!started_) {
                return;
            }
            // The early interrupt's reload before the window's: the later
            // one is ignored while the first is on its way.
            if (crossed(ewcr_) && stepped) {
                finish(ewcr_, Regs::Ewcr::reg, Regs::Sr::ewu);
                follow(ewcr_);
            }
            if (crossed(winr_) && stepped) {
                finish(winr_, Regs::Winr::reg, Regs::Sr::wvu);
                follow(winr_);
            }
        }
    }

    /// Version 3: one period more of a write of WINR or EWCR; whether its value
    /// has crossed, and it waits for a step alone. As it crosses it asks for
    /// its refresh, which is ignored while another is on its way, the other
    /// register's included.
    bool crossed(Update& u) {
        if (!u.standing) {
            return false;
        }
        if (++u.gone == update_periods) {
            u.ignored = refresh_.standing || (&u == &winr_ && ewcr_.standing);
        }
        return u.gone >= update_periods;
    }

    /// That refresh, once the update bit has fallen. A window written
    /// unchanged reloads nothing.
    void follow(const Update& u) {
        if (!u.ignored) {
            refresh_ = {.standing = true, .loads = u.reloads, .value = u.reload, .gone = refresh_periods};
        }
    }

    /// One step of the counter; false when it was the reset.
    bool step() {
        if (counter_ == 0u) {
            return bite(SimIwdgCause::timeout);
        }
        if (violated_) {
            return bite(SimIwdgCause::window);   // version 3: one step after the refresh (49.4.4)
        }
        if constexpr (v2) {
            bool reloaded = false;
            if (rlr_.standing && ++rlr_.gone >= update_steps) {
                finish(rlr_, Regs::Rlr::reg, Regs::Sr::rvu);
            }
            if (winr_.standing && ++winr_.gone == window_reload_step) {
                regs_.put(Regs::Winr::reg, winr_.value);
                if (winr_.reloads) {
                    counter_ = winr_.reload;
                    reloaded = true;
                }
            }
            if (winr_.standing && winr_.gone >= update_steps) {
                finish(winr_, Regs::Winr::reg, Regs::Sr::wvu);
            }
            if (refresh_.standing && ++refresh_.gone >= refresh_steps) {
                return land();
            }
            return reloaded || count();
        } else {
            return refresh_.standing && refresh_.gone >= refresh_periods ? land() : count();
        }
    }

    /// A refresh reaches the counter; false when it was the reset.
    bool land() {
        const Reload r = refresh_;
        refresh_ = {};
        if constexpr (has_window) {
            if (r.by_key && counter_ > regs_.get(Regs::Winr::reg)) {
                if constexpr (v2) {
                    return bite(SimIwdgCause::window);
                }
                violated_ = true;
                return true;
            }
        }
        if (!r.loads || (v3 && counter_ <= 1u)) {
            return count();    // 49.4.3: a refresh "before the IWDCNT down-counter reaches 1"
        }
        counter_ = r.by_key ? regs_.get(Regs::Rlr::reg) : r.value;
        early();
        return true;
    }

    bool count() {
        --counter_;
        early();
        return true;
    }
    void early() {
        if constexpr (v3) {
            const uint32_t at = regs_.get(Regs::Ewcr::reg, Regs::Ewcr::ewit);
            if (regs_.has(Regs::Ewcr::reg, Regs::Ewcr::ewie) && counter_ + 1u == at) {
                regs_.set(Regs::Sr::reg, Regs::Sr::ewif, 1);
            }
        }
    }

    bool bite(SimIwdgCause cause) {
        const SimIwdgReset r{cause, SimBus::now()};
        resets_.push_back(r);
        system_reset();
        if (on_reset != nullptr) {
            on_reset(r);
        }
        return false;
    }

    static constexpr uint32_t most_code = v3 ? 8u : 6u;

    SimRegisters regs_{Regs::block, "IWDG"};
    SimIwdgPace pace_{};
    uint32_t core_hz_;
    std::vector<SimIwdgReset> resets_{};

    bool open_ = false;        // the key 0x5555 was the last one
    bool started_ = false;
    bool loaded_ = false;      // the start has reached the counter
    bool clocked_ = false;
    uint64_t origin_ = 0;
    uint64_t edges_ = 0;
    uint64_t edge_ = 0;
    uint32_t phase_ = 0;
    uint32_t divider_ = 4;
    uint32_t next_divider_ = 4;
    uint32_t counter_ = 0x0FFF;
    bool violated_ = false;
    Update pr_{};
    Update rlr_{};
    Update winr_{};
    Update ewcr_{};
    Reload refresh_{};
};

/// The table: one independent watchdog of the version `R` on the simulated
/// chip, its early interrupt on line 1. `clocked` is the word of a table whose
/// watchdog counts a clock that runs before the start.
template <typename R, bool clocked = false>
struct SimIwdg : SimChip {
    using Regs = R;
    static constexpr bool clocked_unstarted = clocked;

    /// Slow for a core, so that a time-out of a second is a test of
    /// milliseconds: some 126 cycles to a period of the LSI.
    static constexpr uint32_t core_hz = 4'000'000;
    static inline SimIwdgV1<R> block{core_hz};

    static auto& regs() { return block.block; }
    static constexpr uint8_t irq() { return 1; }

    /// Versions 1 and 2: six steps at /256 and the lowest rate below are
    /// 209'000 cycles, and a turn of a polling loop is at least one: twice that.
    static constexpr uint32_t sync_turns = 420'000;
    static constexpr uint32_t lsi_min_hz = 29'400;
    static void spin_us(uint32_t us) { SimBus::advance(static_cast<uint64_t>(us) * (core_hz / 1'000'000u)); }

    /// Version 1: the witness a family may offer, the LSI on for the
    /// watchdog alone.
    static bool started()
        requires(!IwdgHasWindow<R>)
    {
        SimBus::idle();
        return block.started();
    }

    static bool debug_freeze() { return frozen; }
    static void debug_freeze(bool on) { frozen = on; }
    static inline bool frozen = false;

    static void reset(const SimPace& pace = {}, const SimIwdgPace& watchdog = {}) {
        SimChip::reset(pace);
        block.power(watchdog);
        SimBus::attach(block, &block.block, sizeof block.block);
        SimBus::wire(irq(), [](const void* m) { return static_cast<const SimIwdgV1<R>*>(m)->raised(); }, &block);
        frozen = false;
    }
};

static_assert(SimDevice<SimIwdgV1<IwdgV1Regs>> && SimDevice<SimIwdgV1<IwdgV2Regs>> &&
              SimDevice<SimIwdgV1<IwdgV3Regs>>);
static_assert(IwdgV1Chip<SimIwdg<IwdgV1Regs>> && IwdgV1Chip<SimIwdg<IwdgV2Regs>> && IwdgV1Chip<SimIwdg<IwdgV3Regs>>);

} // namespace brio
