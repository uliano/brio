/*
 * sim_rtc_v2.hpp
 *
 * ST's real-time clock made of RAM, in the three versions that
 * brio/st/rtc_v2.hpp drives: a template over the version's description, so
 * the offsets, the reset values and the access rules are the description's,
 * and what differs between the versions is asked of it. The tables that put
 * the driver on it, one machine per family, are in
 * brio/host/sim_tamp_g0.hpp, beside the model of the TAMP block.
 *
 *     brio::SimRtcV2<brio::RtcV3Regs> rtc{"RTC"};
 *     rtc.power_on(8'000'000);                     // the core's hertz; RTCCLK is 32768
 *     brio::SimBus::attach(rtc, &rtc.block, sizeof rtc.block);
 *     rtc.gate(true);                              // the power control's DBP
 *
 * The model is written from the manuals: RM0383 chapter 17 (version 2),
 * RM0444 chapter 30 (version 3), RM0481 chapter 51 (the STM32H5's); the
 * sections below are RM0444's where no manual is named. It is meant to be
 * no kinder than the silicon: where the manual says "around" or "up to",
 * the model takes the latest instant, and where it is silent, the one that
 * hurts the driver.
 *
 * TIME is RTCCLK's, beside the core's: the model acts at RTCCLK's edges,
 * core_hz / 32768 cycles of the core apart, and at each one it runs, in
 * this order, the synchronizers, the prescalers and the calendar, the
 * alarms, the wake-up timer, the timestamp, and last the copy into the
 * shadow registers.
 *
 *   INITF rises at the second edge after INIT is set; the calendar starts
 *   again at the fourth after INIT is cleared, from a full synchronous
 *   prescaler. A store to CR acts at the second edge after it. WUTWF and
 *   the alarms' write flags follow the enables through the same two edges,
 *   on the STM32H5 WUTWF one tick of the timer's clock more. The output's
 *   choice and its polarity act through the same two edges. RECALPF stands
 *   for three ck_apre. A shift is made, and SHPF falls, at the twelfth
 *   ck_apre after the store: the manual gives no time, and that was measured
 *   on an STM32G0 (docs/stm32g0/rtc.md, 46970 us with a ck_apre of 3.9 ms).
 *   A flag cleared by software reads as standing for four more cycles of the
 *   bus.
 *
 *   On version 3 the calendar stops at the last second of the year 99: "the
 *   calendar is then frozen and cannot overflow" (RM0481 51.3.2; RM0444
 *   31.6.1 and RM0440 38.6.1 say it of the overflow's tamper, and the model
 *   does it with that tamper off too). A new calendar frees it. Version 2
 *   goes on to the year 0: RM0383 has no such sentence.
 *
 *   The copy into SSR, TR and DR is taken at every edge and sets RSF. The
 *   read of SSR holds TR and DR, the read of TR holds DR, until DR is read,
 *   and what is held skips the copies that fall meanwhile. With BYPSHAD set
 *   a register read within two cycles of an edge gives bits of both values.
 *
 * WHAT IT REPORTS as a breach, beside what the description forbids
 * (brio/host/sim_registers.hpp): an access with the bus clock off; TR, DR,
 * PRER, FMT, REFCKON or the binary fields written outside the
 * initialization mode; PRER left after one store; the wake-up timer or an
 * alarm written before its write flag; WUT = 0 on RTCCLK / 2; CALR written
 * with RECALPF standing, CALP with PREDIV_A under 3, a smooth calibration
 * beside version 2's coarse one; a shift beside the reference clock, over a
 * pending one, or with the counter's top bit set; the initialization mode
 * entered again before the calendar started, which corrupts it (ES0287
 * 2.8.4), or on the STM32H5 with TAMPTS set (RM0481 51.6.7); a masked
 * tamper with its interrupt.
 *
 * WHAT IT DOES NOT DO: the 12-hour format (a breach, once the calendar
 * runs in it); the reference clock's effect; the coarse calibration's; the
 * outputs' pads, whose level a test asks of output(); RTC_SECCFGR and
 * RTC_PRIVCFGR.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <algorithm>
#include <array>
#include <string>

#include "host/sim_bus.hpp"
#include "host/sim_pads.hpp"
#include "host/sim_registers.hpp"
#include "st/regs/rtc_v2.hpp"
#include "st/regs/rtc_v3.hpp"
#include "st/regs/rtc_v3_h5.hpp"

namespace brio {

/// What the clock tells the tamper detection, which runs on RTCCLK too.
struct SimRtcPeer {
    virtual ~SimRtcPeer() = default;
    virtual void rtcclk_edge() {}
    virtual void ck_apre_tick() {}
    virtual void calendar_overflow() {}
};

/// One tamper input's detector (RM0444 31.3.4, RM0383 17.3.13): told of the
/// pad at every edge of RTCCLK, it says when a tamper is there.
struct SimTamperInput {
    SimPadName pad{};

    void disable() {
        armed_ = false;
        run_ = 0;
    }
    /// `filter` TAMPFLT, `freq` TAMPFREQ, `pull_up` the precharge, `trigger`
    /// TAMPxTRG, `edge` the number of the RTCCLK edge.
    bool edge(uint32_t filter, uint32_t freq, bool pull_up, bool trigger, uint64_t edge) {
        if (filter == 0u) {
            const bool active = SimPads::level(pad) != trigger;   // 0: rising and high; 1: falling and low
            const bool fired = active && (!armed_ || !was_active_);
            armed_ = true;
            was_active_ = active;
            return fired;
        }
        if (edge % (32768u >> freq) != 0u) {
            return false;
        }
        const bool level = pull_up ? SimPads::pulled_up_level(pad) : SimPads::level(pad);
        run_ = level == trigger ? static_cast<uint8_t>(run_ + 1u) : uint8_t{0};   // 0: low; 1: high
        if (run_ < (1u << filter)) {
            return false;
        }
        run_ = 0;
        return true;
    }

private:
    bool armed_ = false;
    bool was_active_ = false;
    uint8_t run_ = 0;
};

/// The calendar's counters, in plain numbers.
struct SimCalendar {
    uint8_t second = 0, minute = 0, hour = 0, day = 1, month = 1, year = 0, weekday = 1;

    /// One second more; whether the century ended.
    bool step() {
        if (++second < 60u) {
            return false;
        }
        second = 0;
        if (++minute < 60u) {
            return false;
        }
        minute = 0;
        return step_hour();
    }
    bool step_hour() {
        if (++hour < 24u) {
            return false;
        }
        hour = 0;
        weekday = static_cast<uint8_t>(weekday % 7u + 1u);
        if (++day <= days()) {
            return false;
        }
        day = 1;
        if (++month <= 12u) {
            return false;
        }
        month = 1;
        if (++year < 100u) {
            return false;
        }
        year = 0;
        return true;
    }
    uint8_t days() const {
        static constexpr uint8_t n[]{31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
        return static_cast<uint8_t>(n[(month - 1u) % 12u] + (month == 2u && year % 4u == 0u ? 1u : 0u));
    }

    static uint32_t bcd(uint32_t v) { return ((v / 10u) << 4) | (v % 10u); }
    static uint8_t binary(uint32_t v) { return static_cast<uint8_t>((v >> 4) * 10u + (v & 0xFu)); }
    uint32_t tr() const { return (bcd(hour) << 16) | (bcd(minute) << 8) | bcd(second); }
    uint32_t dr() const {
        return (bcd(year) << 16) | (static_cast<uint32_t>(weekday) << 13) | (bcd(month) << 8) | bcd(day);
    }
    void set_tr(uint32_t v) {
        hour = binary((v >> 16) & 0x3Fu);
        minute = binary((v >> 8) & 0x7Fu);
        second = binary(v & 0x7Fu);
    }
    void set_dr(uint32_t v) {
        year = binary((v >> 16) & 0xFFu);
        weekday = static_cast<uint8_t>((v >> 13) & 7u);
        month = binary((v >> 8) & 0x1Fu);
        day = binary(v & 0x3Fu);
    }
};

template <typename R>
class SimRtcV2 {
public:
    using Regs = R;
    using Cr = typename R::Cr;
    using Prer = typename R::Prer;
    using Calr = typename R::Calr;
    using Ma = typename R::Alrmar;
    static constexpr bool split = requires { typename R::Scr; };
    static constexpr bool h5 = requires { typename R::Alrabinr; };

    explicit SimRtcV2(const char* name) : regs_(R::block, name) {}
    SimRtcV2(const SimRtcV2&) = delete;
    SimRtcV2& operator=(const SimRtcV2&) = delete;

    /// The registers as the driver sees them.
    typename R::template Block<SimWord> block{};

    /// The pad of the timestamp input, the pads of version 2's two tampers,
    /// and the block that has them in version 3.
    SimPadName stamp_pad{'C', 13};
    std::array<SimTamperInput, 2> tamper{};
    SimRtcPeer* peer = nullptr;

    static constexpr uint32_t rtcclk_hz = 32768;

    /// The machine at time zero, the backup domain just powered, RTCCLK on.
    void power_on(uint32_t core_hz) {
        core_hz_ = core_hz;
        start_ = SimBus::now();
        edges_ = 0;
        gate_ = false;
        bus_ = true;
        ticking_ = true;
        domain_reset();
    }
    /// The backup domain's reset: every register, the counters, the lock.
    void domain_reset() {
        regs_.reset();
        regs_.put(State::reg, 0);   // what its reset value shows is state()'s to say
        live_ = {};
        key_ = 0;
        seen_cr_ = {};
        init_age_ = 0;
        restart_ = 0;
        prer_stores_ = 0;
        ck_a_ = 0;
        ssr_ = prediv_s();
        held_tr_ = held_dr_ = false;
        shown_ssr_ = shown_tr_ = 0;
        shown_dr_ = R::Dr::reg.reset;
        write_flags_ = 7u;
        wut_age_ = 0;
        shift_ = 0;
        shift_pending_ = false;
        recal_ = 0;
        cal_count_ = 0;
        wake_ = 0;
        wake_run_ = false;
        falling_ = 0;
        falling_at_ = SimBus::never;
        stamp_ = {};
        for (SimTamperInput& t : tamper) {
            t.disable();
        }
    }
    /// A system reset: the copies, INIT, RSF and the power control's gate;
    /// the rest of the block lives on (30.3.10).
    void system_reset() {
        gate_ = false;
        shown_ssr_ = shown_tr_ = 0;
        shown_dr_ = R::Dr::reg.reset;
        held_tr_ = held_dr_ = false;
        const uint32_t s = regs_.get(State::reg);
        if ((s & State::init) != 0u) {
            leave_init();
        }
        regs_.put(State::reg, s & ~(State::init | State::rsf));
    }

    /// The power control's DBP, the bus clock, and RTCCLK itself.
    void gate(bool on) { gate_ = on; }
    bool gate() const { return gate_; }
    void bus_clock(bool on) { bus_ = on; }
    /// RTCCLK stopped or running: the edges go on being counted, and nothing
    /// happens at them.
    void clock(bool on) { ticking_ = on; }

    /// The switch of the domain's supply to VBAT, which nothing on a PC has.
    void vbat_switch() {
        if constexpr (split) {
            if (cr(Cr::itse)) {
                stamp_event(true, 2);
            }
        }
    }
    /// A tamper happened, here or in the TAMP block: what TAMPTS makes of it.
    void tamper_event() {
        if (tampts()) {
            stamp_event(false, 3);
        }
    }
    bool tampts() const {
        if constexpr (split) {
            return cr(Cr::tampts);
        } else {
            return regs_.has(R::Tafcr::reg, R::Tafcr::tampts);
        }
    }

    // ---- what a test looks at ----------------------------------------------

    /// The calendar as it is, whatever the shadows say.
    const SimCalendar& calendar() const { return live_; }
    bool key_open() const { return key_ == 2u; }
    uint64_t edges() const { return edges_; }
    /// The flags, laid out as version 3's SR, those of version 2 too (its
    /// two tampers at 6 and 7).
    uint32_t flags() const {
        if constexpr (split) {
            return regs_.get(R::Sr::reg);
        } else {
            return (regs_.get(R::Isr::reg) >> 8) & 0x7Fu;
        }
    }
    /// The flags whose interrupt is enabled.
    uint32_t raised() const {
        uint32_t m = 0;
        const uint32_t c = regs_.get(Cr::reg);
        m |= (c & Cr::alraie) != 0u ? 1u : 0u;
        m |= (c & Cr::alrbie) != 0u ? 2u : 0u;
        m |= (c & Cr::wutie) != 0u ? 4u : 0u;
        m |= (c & Cr::tsie) != 0u ? 0x18u : 0u;
        if constexpr (split) {
            m |= (c & Cr::tsie) != 0u ? 0x20u : 0u;
        } else {
            m |= regs_.has(R::Tafcr::reg, R::Tafcr::tampie) ? 0x60u : 0u;
        }
        if constexpr (h5) {
            m |= (c & Cr::ssruie) != 0u ? 0x40u : 0u;
        }
        return flags() & m;
    }
    /// The level of the alarm output, 30.3.16: the flag OSEL names, inverted
    /// by POL, both two edges after their store ("around 2 RTCCLK clock
    /// cycles", 30.3.8's note); and of the calibration output's 1 Hz or 512
    /// Hz (30.3.15).
    bool alarm_output() const {
        const uint32_t sel = Cr::osel.in(seen_cr_[1]);
        const bool up = sel != 0u && (flags() & (1u << (sel - 1u))) != 0u;
        return up != acting(Cr::pol);
    }
    bool calibration_output() const {
        if (!acting(Cr::coe)) {
            return false;
        }
        const uint32_t count = cr(Cr::cosel) ? (ssr_ & 0xFFu) * (prediv_a() + 1u) : edges_ % 64u;
        return cr(Cr::cosel) ? count >= 128u * (prediv_a() + 1u) : count >= 32u;
    }

    /// The one output a test looks at: the calibration's where COE is set,
    /// the alarm's otherwise.
    bool output() const { return acting(Cr::coe) ? calibration_output() : alarm_output(); }

    // ---- the bus's ends -----------------------------------------------------

    uint32_t read(uint32_t offset, uint8_t) {
        if (!bus_) {
            regs_.breach("read with the bus clock off");
            return 0;
        }
        if (offset == R::Ssr::reg.offset) {
            return read_calendar(ssr_, before_ssr_, shown_ssr_, [this] { held_tr_ = held_dr_ = true; });
        }
        if (offset == R::Tr::reg.offset) {
            return read_calendar(live_.tr(), before_tr_, shown_tr_, [this] { held_dr_ = true; });
        }
        if (offset == R::Dr::reg.offset) {
            return read_calendar(live_.dr(), before_dr_, shown_dr_, [this] { held_tr_ = held_dr_ = false; });
        }
        if (offset == State::reg.offset) {
            return state();
        }
        if constexpr (split) {
            if (offset == R::Misr::reg.offset) {
                return raised();
            }
        } else {
            if (is_backup(offset) && (flags() & 0x60u) != 0u) {
                return 0;   // "reset ... as long as TAMPxF=1", 17.6.20
            }
        }
        return regs_.software_read(offset);
    }

    void write(uint32_t offset, uint32_t value, uint8_t bytes) {
        if (!bus_) {
            regs_.breach("written with the bus clock off");
            return;
        }
        if (offset == R::Wpr::reg.offset) {
            key_ = value == 0xCAu ? 1u : (value == 0x53u && key_ == 1u ? 2u : 0u);
            return;
        }
        if (!gate_) {
            return;
        }
        if (offset == State::reg.offset) {
            write_state(value, bytes);
            return;
        }
        if constexpr (split) {
            if (offset == R::Scr::reg.offset) {
                regs_.software_write(offset, value, bytes);
                clear(value & R::Sr::reg.defined());
                return;
            }
        } else {
            if (is_backup(offset)) {
                if ((flags() & 0x60u) == 0u) {
                    regs_.software_write(offset, value, bytes);
                }
                return;
            }
            if (offset == R::Tafcr::reg.offset) {
                regs_.software_write(offset, value, bytes);
                return;
            }
        }
        if (offset == Cr::reg.offset) {
            write_cr(value, bytes);
            return;
        }
        if (covered(offset) && key_ != 2u) {
            return;   // the store is lost: 30.3.8
        }
        if (offset == R::Tr::reg.offset || offset == R::Dr::reg.offset || offset == Prer::reg.offset) {
            if (!initf()) {
                regs_.breach("TR, DR or PRER written outside the initialization mode");
                return;
            }
            regs_.software_write(offset, value, bytes);
            if (offset == R::Tr::reg.offset) {
                live_.set_tr(value);
            } else if (offset == R::Dr::reg.offset) {
                live_.set_dr(value);
            } else {
                ++prer_stores_;
            }
            return;
        }
        if constexpr (!split) {
            if (offset == R::Calibr::reg.offset && !initf()) {
                regs_.breach("CALIBR written outside the initialization mode");
                return;
            }
        }
        if (offset == R::Wutr::reg.offset) {
            if ((write_flags_ & 4u) == 0u && !initf()) {
                regs_.breach("WUTR written with WUTWF clear");
                return;
            }
        }
        if (alarm_of(offset) != 0u && !h5 && (write_flags_ & alarm_of(offset)) == 0u && !initf()) {
            regs_.breach("an alarm written with its write flag clear");
            return;
        }
        if (offset == Calr::reg.offset) {
            write_calr(value, bytes);
            return;
        }
        if (offset == R::Shiftr::reg.offset) {
            write_shift(value, bytes);
            return;
        }
        regs_.software_write(offset, value, bytes);
    }

    uint64_t next() const { return std::min(edge_at(edges_ + 1u), falling_at_); }

    void run() {
        if (falling_at_ <= SimBus::now()) {
            falling_at_ = SimBus::never;
            drop(std::exchange(falling_, 0u));
        }
        if (edge_at(edges_ + 1u) <= SimBus::now()) {
            ++edges_;
            if (ticking_) {
                edge();
            }
        }
    }

private:
    template <typename X>
    static consteval auto state_of() {
        if constexpr (split) {
            return typename X::Icsr{};
        } else {
            return typename X::Isr{};
        }
    }
    using State = decltype(state_of<R>());

    struct Stamp {
        uint8_t due = 0;        ///< ck_apre to go before the flag
        bool internal = false;
        uint32_t tr = 0, dr = 0, ss = 0;
        bool level = false;     ///< the pad, last seen
        bool overflow = false;
        bool stray = false;
        bool edge_seen = false;
    };

    bool cr(uint32_t bit) const { return (regs_.get(Cr::reg) & bit) != 0u; }
    /// CR as the block acts on it, two edges late.
    bool acting(uint32_t bit) const { return (seen_cr_[1] & bit) != 0u; }
    bool initf() const { return (regs_.get(State::reg) & State::initf) != 0u; }
    bool in_init() const { return (regs_.get(State::reg) & State::init) != 0u; }
    uint32_t prediv_a() const { return regs_.get(Prer::reg, Prer::prediv_a); }
    uint32_t prediv_s() const { return regs_.get(Prer::reg, Prer::prediv_s); }
    /// 0 the calendar alone, 1 the counter alone, 2 both; and the counter's
    /// bits under a mixed second.
    uint32_t mode() const {
        if constexpr (h5) {
            const uint32_t bin = regs_.get(State::reg, State::bin);
            return bin == 3u ? 2u : bin;
        } else {
            return 0;
        }
    }
    uint32_t second_mask() const {
        if constexpr (h5) {
            return (1u << (8u + regs_.get(State::reg, State::bcdu))) - 1u;
        } else {
            return 0;
        }
    }

    uint64_t edge_at(uint64_t n) const { return start_ + n * core_hz_ / rtcclk_hz; }

    static constexpr bool is_backup(uint32_t offset) {
        if constexpr (split) {
            return false;
        } else {
            return offset >= R::Bkpr::reg.offset;
        }
    }
    /// The registers that the keys guard: all of them, or, in the STM32H5's
    /// version, those of the initialization and of the calibration
    /// (RM0481 51.3.11). CR and ICSR are judged field by field.
    static constexpr bool covered(uint32_t offset) {
        return R::key_covers_all || offset == R::Tr::reg.offset || offset == R::Dr::reg.offset ||
               offset == Prer::reg.offset || offset == Calr::reg.offset || offset == R::Shiftr::reg.offset;
    }
    static constexpr uint32_t alarm_of(uint32_t offset) {
        if (offset == R::Alrmar::reg.offset || offset == R::Alrmassr::reg.offset) {
            return 1;
        }
        return offset == R::Alrmbr::reg.offset || offset == R::Alrmbssr::reg.offset ? 2u : 0u;
    }

    // ---- reads --------------------------------------------------------------

    template <typename Hold>
    uint32_t read_calendar(uint32_t live, uint32_t before, uint32_t shown, Hold hold) {
        if (initf()) {
            return live;
        }
        if (cr(Cr::bypshad)) {
            const bool torn = SimBus::now() - edge_at(edges_) < 2u;
            return torn ? (live & before) : live;
        }
        hold();
        return shown;
    }
    uint32_t state() const {
        uint32_t v = regs_.get(State::reg);
        if constexpr (requires { State::alrawf; }) {
            v |= write_flags_ & 3u;
        }
        v |= (write_flags_ & 4u) != 0u ? uint32_t{State::wutwf} : 0u;
        v |= shift_pending_ ? uint32_t{State::shpf} : 0u;
        v |= live_.year != 0u ? uint32_t{State::inits} : 0u;
        v |= State::reg.reset & ~State::reg.defined();   // reserved bits that read 1
        v |= recal_ != 0u ? uint32_t{State::recalpf} : 0u;
        return v;
    }

    // ---- writes -------------------------------------------------------------

    void write_state(uint32_t value, uint8_t bytes) {
        const uint32_t before = regs_.get(State::reg);
        if (key_ != 2u) {
            // Version 2's flags are outside the lock (17.3.5).
            if constexpr (!split) {
                clear(~(value >> 8) & 0x7Fu);
            }
            return;
        }
        regs_.software_write(State::reg.offset, value, bytes);
        uint32_t now = regs_.get(State::reg);
        if constexpr (!split) {
            // The flags fall some cycles later, not with the store.
            now |= before & 0x7F00u;
        }
        const bool was = (before & State::init) != 0u;
        const bool is = (now & State::init) != 0u;
        if constexpr (h5) {
            const uint32_t clocks = State::bin | State::bcdu;
            if (((before ^ now) & clocks) != 0u && (before & State::initf) == 0u) {
                regs_.breach("BIN or BCDU written outside the initialization mode");
                now = (now & ~clocks) | (before & clocks);
            }
        }
        if (!was && is) {
            if (restart_ != 0u) {
                regs_.breach("the initialization mode entered again before the calendar started");
                live_.day = 31;
                live_.month = 2;
            }
            if constexpr (h5) {
                if (cr(Cr::tampts)) {
                    regs_.breach("the initialization mode entered with TAMPTS set");
                }
            }
            init_age_ = 0;
            prer_stores_ = 0;
            now &= ~State::rsf;
        }
        regs_.put(State::reg, now);
        if constexpr (!split) {
            clear(~(value >> 8) & 0x7Fu);
        }
        if (was && !is) {
            leave_init();
        }
    }
    void leave_init() {
        regs_.put(State::reg, regs_.get(State::reg) & ~State::initf);
        if (prer_stores_ == 1u) {
            regs_.breach("PRER written in one store");
        }
        if (cr(Cr::fmt)) {
            regs_.breach("a calendar of 12 hours, which this model has not");
        }
        restart_ = 4;
    }

    void write_cr(uint32_t value, uint8_t bytes) {
        const uint32_t before = regs_.get(Cr::reg);
        if (key_ != 2u) {
            if (R::key_covers_all) {
                return;
            }
            const uint32_t guarded = Cr::fmt | Cr::add1h | Cr::sub1h | Cr::refckon;
            value = (value & ~guarded) | (before & guarded);
        }
        uint32_t in_init_only = Cr::fmt | Cr::refckon;
        if constexpr (!split) {
            in_init_only |= Cr::dce;
        }
        if (((value ^ before) & in_init_only) != 0u && !initf()) {
            regs_.breach("FMT, REFCKON or DCE changed outside the initialization mode");
            value = (value & ~in_init_only) | (before & in_init_only);
        }
        if (((value ^ before) & Cr::wucksel) != 0u && (write_flags_ & 4u) == 0u && !initf()) {
            regs_.breach("WUCKSEL changed with WUTWF clear");
        }
        regs_.software_write(Cr::reg.offset, value, bytes);
        uint32_t now = regs_.get(Cr::reg);
        if ((now & Cr::wute) != 0u && Cr::wucksel.in(now) == 3u && regs_.get(R::Wutr::reg, R::Wutr::wut) == 0u) {
            regs_.breach("WUT = 0 on RTCCLK / 2");
        }
        hour_ += (now & Cr::sub1h) != 0u ? -1 : ((now & Cr::add1h) != 0u ? 1 : 0);
        now &= ~(Cr::add1h | Cr::sub1h);
        if ((now & Cr::bypshad) != 0u) {
            regs_.put(State::reg, regs_.get(State::reg) & ~State::rsf);
        }
        if constexpr (h5) {
            // The stray flag of ES0621 2.12.3.
            const uint32_t both = Cr::tse | Cr::tsedge;
            if ((before & both) == both && (now & Cr::tse) == 0u && !stamp_.edge_seen && stamp_.due == 0u) {
                stamp_.stray = true;
                stamp_.due = 2;
            }
        }
        if ((before & Cr::tse) == 0u && (now & Cr::tse) != 0u) {
            stamp_.level = SimPads::level(stamp_pad);
            stamp_.edge_seen = false;
        }
        regs_.put(Cr::reg, now);
    }

    void write_calr(uint32_t value, uint8_t bytes) {
        if (recal_ != 0u) {
            regs_.breach("CALR written with RECALPF standing");
            return;
        }
        if ((value & Calr::calp) != 0u && prediv_a() < 3u) {
            regs_.breach("CALP set with PREDIV_A under 3");
        }
        if constexpr (!split) {
            if (value != 0u && cr(Cr::dce)) {
                regs_.breach("the smooth calibration beside the coarse one");
            }
        }
        // CALM's low bits "are stuck at 00" in the short windows (30.6.9).
        if ((value & Calr::calw8) != 0u) {
            value &= ~3u;
        } else if ((value & Calr::calw16) != 0u) {
            value &= ~1u;
        }
        regs_.software_write(Calr::reg.offset, value, bytes);
        recal_ = 3;
    }
    void write_shift(uint32_t value, uint8_t bytes) {
        if (shift_pending_) {
            regs_.breach("SHIFTR written over a pending shift");
            return;
        }
        if (cr(Cr::refckon)) {
            regs_.breach("SHIFTR written beside the reference clock");
            return;
        }
        if (mode() == 0u && (ssr_ & 0x8000u) != 0u) {
            regs_.breach("SHIFTR written with the counter's top bit set");
        }
        if (mode() == 2u && ((ssr_ & (second_mask() + 1u)) != 0u || (value & 0x7FFFu) > second_mask())) {
            regs_.breach("SHIFTR written with the top bit of a mixed second set, or past it");
        }
        regs_.software_write(R::Shiftr::reg.offset, value, bytes);
        shift_ = value;
        shift_pending_ = true;
        shift_due_ = shift_ck_apre;
        regs_.put(State::reg, regs_.get(State::reg) & ~State::rsf);
    }

    // ---- the flags ----------------------------------------------------------

    void raise(uint32_t bits) {
        falling_ &= ~bits;
        if constexpr (split) {
            regs_.put(R::Sr::reg, regs_.get(R::Sr::reg) | bits);
        } else {
            regs_.put(R::Isr::reg, regs_.get(R::Isr::reg) | (bits << 8));
        }
    }
    void clear(uint32_t bits) {
        bits &= flags();
        if (bits != 0u) {
            falling_ |= bits;
            falling_at_ = SimBus::now() + 4u;
        }
    }
    void drop(uint32_t bits) {
        if constexpr (split) {
            regs_.put(R::Sr::reg, regs_.get(R::Sr::reg) & ~bits);
        } else {
            regs_.put(R::Isr::reg, regs_.get(R::Isr::reg) & ~(bits << 8));
        }
        if ((bits & stamp_flag) != 0u) {
            regs_.put(R::Tstr::reg, 0);
            regs_.put(R::Tsdr::reg, 0);
            regs_.put(R::Tsssr::reg, 0);
        }
    }

    static constexpr uint32_t stamp_flag = 8u;
    static constexpr uint32_t overflow_flag = 16u;
    static constexpr uint32_t internal_flag = 32u;

    /// An event to stamp: the calendar is taken now, the flag comes `delay`
    /// ck_apre later. With the flag up, or an event on its way, only the
    /// overflow follows (30.3.14).
    void stamp_event(bool internal, uint8_t delay) {
        if ((flags() & stamp_flag) != 0u || (stamp_.due != 0u && !stamp_.stray)) {
            stamp_.overflow = true;
            if (stamp_.due == 0u) {
                stamp_.due = delay;
            }
            return;
        }
        stamp_.stray = false;
        stamp_.internal = internal;
        stamp_.tr = live_.tr();
        stamp_.dr = live_.dr() & 0xFFFFu;
        stamp_.ss = ssr_;
        stamp_.due = delay;
    }
    void stamp_tick() {
        if (stamp_.due == 0u || --stamp_.due != 0u) {
            return;
        }
        if ((flags() & stamp_flag) == 0u) {
            raise(stamp_flag | (stamp_.internal ? internal_flag : 0u));
            if (!stamp_.stray) {
                regs_.put(R::Tstr::reg, stamp_.tr);
                regs_.put(R::Tsdr::reg, stamp_.dr);
                regs_.put(R::Tsssr::reg, stamp_.ss);
            }
        }
        if (stamp_.overflow) {
            raise(overflow_flag);
        }
        stamp_.stray = stamp_.overflow = stamp_.internal = false;
    }

    // ---- an edge of RTCCLK ---------------------------------------------------

    void edge() {
        before_ssr_ = ssr_;
        before_tr_ = live_.tr();
        before_dr_ = live_.dr();
        // The synchronizers.
        seen_cr_[1] = seen_cr_[0];
        seen_cr_[0] = regs_.get(Cr::reg);
        if (in_init()) {
            if (init_age_ < 2u && ++init_age_ == 2u) {
                regs_.put(State::reg, regs_.get(State::reg) | State::initf);
            }
        } else if (restart_ != 0u) {
            if (--restart_ == 0u) {
                ck_a_ = 0;
                ssr_ = mode() == 0u ? prediv_s() : 0xFFFF'FFFFu;
            }
        } else {
            for (uint32_t pulses = calibrated(); pulses != 0u; --pulses) {
                if (ck_a_++ == prediv_a()) {
                    ck_a_ = 0;
                    ck_apre();
                }
            }
        }
        write_flags();
        wakeup();
        if (acting(Cr::tse) && cr(Cr::tse)) {
            const bool level = SimPads::level(stamp_pad);
            if (level != stamp_.level && level != cr(Cr::tsedge)) {
                stamp_.edge_seen = true;
                stamp_event(false, 2);
            }
            stamp_.level = level;
        }
        if constexpr (!split) {
            tampers();
        }
        if (peer != nullptr) {
            peer->rtcclk_edge();
        }
        copy();
    }

    void copy() {
        if (in_init() || restart_ != 0u || shift_pending_ || cr(Cr::bypshad)) {
            return;
        }
        shown_ssr_ = ssr_;
        if (!held_tr_) {
            shown_tr_ = live_.tr();
        }
        if (!held_dr_) {
            shown_dr_ = live_.dr();
        }
        regs_.put(State::reg, regs_.get(State::reg) | State::rsf);
    }

    /// How many pulses of RTCCLK the prescaler sees at this edge (30.3.13):
    /// one, none where CALM leaves one out, two where CALP puts one in.
    uint32_t calibrated() {
        const uint32_t c = regs_.get(Calr::reg);
        const uint32_t n = cal_count_++ & 0xF'FFFFu;
        uint32_t pulses = 1;
        // CALM[k] leaves out 2^k pulses of the 2^20, evenly spaced. The short
        // windows need nothing: their stuck low bits do it.
        for (uint32_t k = 0; k < 9u; ++k) {
            if (((c >> k) & 1u) != 0u && (n & ((0x10'0000u >> k) - 1u)) == (0x8'0000u >> k)) {
                pulses = 0;
            }
        }
        if ((c & Calr::calp) != 0u && (n & 0x7FFu) == 0x7FFu) {
            pulses = 2;
        }
        return pulses;
    }

    void ck_apre() {
        bool second = false;
        const bool top = mode() == 0u ? ssr_ == 0u : (ssr_ & second_mask()) == 0u;
        if (mode() == 0u) {
            ssr_ = top ? prediv_s() : ssr_ - 1u;
            second = top;
        } else {
            const bool wrapped = ssr_ == 0u;
            --ssr_;
            if (reload_) {
                ssr_ = 0xFFFF'FFFFu;
            } else if (wrapped) {
                raise(64u);
            }
            reload_ = false;
            second = mode() == 2u && top;
        }
        if (second) {
            step();
        }
        if (shift_pending_ && --shift_due_ == 0u) {
            shift_pending_ = false;
            ssr_ += shift_ & 0x7FFFu;
            if ((shift_ >> 31) != 0u && mode() != 1u) {
                step();
                second = true;
            }
        }
        if (recal_ != 0u) {
            --recal_;
        }
        alarm(0, second);
        alarm(1, second);
        stamp_tick();
        if constexpr (!split) {
            for (uint8_t i = 0; i < 2u; ++i) {
                if (tamper_due_[i] != 0u && --tamper_due_[i] == 0u) {
                    raise(32u << i);
                    erase();
                }
            }
        }
        if (peer != nullptr) {
            peer->ck_apre_tick();
        }
        if (second && acting(Cr::wucksel.of(4))) {
            wake_tick();
        }
    }
    void step() {
        if (split && at_the_end()) {
            hour_ = 0;
            return;   // frozen
        }
        const bool over = live_.step();
        if (hour_ > 0) {
            (void)live_.step_hour();
        } else if (hour_ < 0 && live_.hour != 0u) {
            --live_.hour;
        }
        hour_ = 0;
        // The overflow's signal comes as the calendar reaches its maximum.
        if ((split ? at_the_end() : over) && peer != nullptr) {
            peer->calendar_overflow();
        }
    }
    bool at_the_end() const { return live_.tr() == 0x23'5959u && (live_.dr() & ~0xE000u) == 0x99'1231u; }

    // ---- the alarms ----------------------------------------------------------

    void alarm(uint8_t which, bool second) {
        const uint32_t bit = 1u << which;
        if ((auto_clear_ & bit) != 0u) {
            auto_clear_ &= ~bit;
            drop(bit);
        }
        if (!acting(which == 0u ? uint32_t{Cr::alrae} : uint32_t{Cr::alrbe}) ||
            !cr(which == 0u ? uint32_t{Cr::alrae} : uint32_t{Cr::alrbe})) {
            return;
        }
        const uint32_t a = regs_.get(which == 0u ? R::Alrmar::reg : R::Alrmbr::reg);
        const uint32_t sub = regs_.get(which == 0u ? R::Alrmassr::reg : R::Alrmbssr::reg);
        const uint32_t width = R::Alrmassr::maskss.in(sub);
        if (width == 0u && !second) {
            return;   // the seconds' step is what is compared then
        }
        uint32_t against = sub & 0x7FFFu;
        if constexpr (h5) {
            if (mode() != 0u) {
                against = regs_.get(which == 0u ? R::Alrabinr::reg : R::Alrbbinr::reg);
            }
        }
        const uint32_t most = mode() == 0u ? 15u : 32u;
        const uint32_t bits = std::min(width, most);
        const uint32_t mask = bits >= 32u ? 0xFFFF'FFFFu : (1u << bits) - 1u;
        if (((ssr_ ^ against) & mask) != 0u) {
            return;
        }
        if (mode() != 1u) {
            const uint32_t t = live_.tr();
            const uint32_t d = live_.dr();
            if ((a & Ma::msk1) == 0u && ((a ^ t) & 0x7Fu) != 0u) {
                return;
            }
            if ((a & Ma::msk2) == 0u && ((a ^ t) & 0x7F00u) != 0u) {
                return;
            }
            if ((a & Ma::msk3) == 0u && ((a ^ t) & 0x7F'0000u) != 0u) {
                return;
            }
            if ((a & Ma::msk4) == 0u) {
                const uint32_t want = (a >> 24) & 0x3Fu;
                if (want != ((a & Ma::wdsel) != 0u ? (d >> 13) & 7u : d & 0x3Fu)) {
                    return;
                }
            }
        }
        raise(bit);
        if constexpr (h5) {
            if (cr(which == 0u ? uint32_t{Cr::alrafclr} : uint32_t{Cr::alrbfclr})) {
                auto_clear_ |= bit;
            }
            if (which == 0u && mode() == 1u && (sub & R::Alrmassr::ssclr) != 0u) {
                reload_ = true;
            }
        }
    }

    // ---- the write flags and the wake-up timer --------------------------------

    void write_flags() {
        write_flags_ &= 4u;
        write_flags_ |= acting(Cr::alrae) || in_init() ? 0u : 1u;
        write_flags_ |= acting(Cr::alrbe) || in_init() ? 0u : 2u;
        const bool running = acting(Cr::wute);
        uint32_t late = 0;
        if constexpr (h5) {
            // "Around 1 ck_wut + 1 RTCCLK", or "up to 1 ck_apre + 1 RTCCLK".
            const uint32_t sel = regs_.get(Cr::reg, Cr::wucksel);
            late = sel >= 4u ? prediv_a() + 1u : 16u >> sel;
        }
        wut_age_ = running == wut_was_ ? wut_age_ + 1u : 0u;
        wut_was_ = running;
        if (wut_age_ >= late) {
            write_flags_ = (write_flags_ & 3u) | (running ? 0u : 4u);
        }
    }

    void wakeup() {
        const bool on = acting(Cr::wute) && cr(Cr::wute);
        if (on && !wake_run_) {
            // The first flag comes after WUT + 1 ticks in version 2, up to
            // that in version 3, up to WUT + 2 in the STM32H5's by its
            // manual, and from WUT + 1.5 to WUT + 2.5 measured on an
            // STM32H562 (docs/stm32h5/rtc.md): half a tick more here.
            wake_ = wake_reload() + (h5 ? 1u : 0u);
            wake_phase_ = 0;
            wake_hold_ = h5 && regs_.get(Cr::reg, Cr::wucksel) < 4u ? 8u >> regs_.get(Cr::reg, Cr::wucksel) : 0u;
        }
        wake_run_ = on;
        const uint32_t sel = regs_.get(Cr::reg, Cr::wucksel);
        // Version 2's divider starts with the timer, the others' runs free.
        wake_phase_ = split ? static_cast<uint32_t>(edges_) : wake_phase_ + 1u;
        if (wake_hold_ != 0u) {
            --wake_hold_;
        } else if (on && sel < 4u && wake_phase_ % (16u >> sel) == 0u) {
            wake_tick();
        }
    }
    uint32_t wake_reload() const {
        return regs_.get(R::Wutr::reg, R::Wutr::wut) + (regs_.get(Cr::reg, Cr::wucksel) >= 6u ? 0x1'0000u : 0u);
    }
    void wake_tick() {
        if (!wake_run_) {
            return;
        }
        if (wake_ == 0u) {
            raise(4u);
            wake_ = wake_reload();
        } else {
            --wake_;
        }
        if constexpr (h5) {
            const uint32_t out = regs_.get(R::Wutr::reg, R::Wutr::wutoclr);
            if (out != 0u && wake_ == out && (flags() & 4u) != 0u) {
                drop(4u);
            }
        }
    }

    // ---- version 2's tampers ---------------------------------------------------

    void tampers() requires(!split) {
        using T = typename R::Tafcr;
        const uint32_t t = regs_.get(T::reg);
        for (uint8_t i = 0; i < 2u; ++i) {
            const uint32_t on = i == 0u ? uint32_t{T::tamp1e} : uint32_t{T::tamp2e};
            if ((t & on) == 0u) {
                tamper[i].disable();
                tamper_due_[i] = 0;
                continue;
            }
            if (!tamper[i].edge(T::tampflt.in(t), T::tampfreq.in(t), (t & T::tamppudis) == 0u, (t & (on << 1)) != 0u,
                                edges_) ||
                (flags() & (32u << i)) != 0u || tamper_due_[i] != 0u) {
                continue;
            }
            tamper_event();
            if (T::tampflt.in(t) == 0u && !tampts()) {
                raise(32u << i);
                erase();
            } else {
                tamper_due_[i] = 3;
            }
        }
    }
    void erase() {
        if constexpr (!split) {
            for (uint8_t n = 0; n < R::Bkpr::reg.repeat.count; ++n) {
                regs_.put(R::Bkpr::reg, 0, n);
            }
        }
    }

    SimRegisters regs_;
    uint64_t start_ = 0;
    uint64_t edges_ = 0;
    uint32_t core_hz_ = 8'000'000;
    bool gate_ = false;
    bool bus_ = true;
    bool ticking_ = true;
    uint8_t key_ = 0;                     ///< 1 after the first key, 2 open
    std::array<uint32_t, 2> seen_cr_{};

    SimCalendar live_{};
    uint32_t ssr_ = 0;
    uint32_t ck_a_ = 0;
    uint32_t before_ssr_ = 0, before_tr_ = 0, before_dr_ = 0;
    uint32_t shown_ssr_ = 0, shown_tr_ = 0, shown_dr_ = 0;
    bool held_tr_ = false, held_dr_ = false;
    int hour_ = 0;

    uint8_t init_age_ = 0;
    uint8_t restart_ = 0;
    uint8_t prer_stores_ = 0;
    uint32_t write_flags_ = 7;            ///< ALRAWF, ALRBWF, WUTWF
    uint32_t wut_age_ = 0;
    bool wut_was_ = false;

    uint32_t shift_ = 0;
    bool shift_pending_ = false;
    static constexpr uint8_t shift_ck_apre = 12;
    uint8_t shift_due_ = 0;
    uint8_t recal_ = 0;
    uint32_t cal_count_ = 0;

    bool reload_ = false;
    uint32_t auto_clear_ = 0;
    uint32_t wake_ = 0;
    uint32_t wake_phase_ = 0;
    uint32_t wake_hold_ = 0;
    bool wake_run_ = false;

    uint32_t falling_ = 0;                ///< flags cleared by software, on their way down
    uint64_t falling_at_ = SimBus::never;
    Stamp stamp_{};
    std::array<uint8_t, 2> tamper_due_{};
};

} // namespace brio
