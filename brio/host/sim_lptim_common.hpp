/*
 * sim_lptim_common.hpp
 *
 * ST's low-power timer as a peripheral made of RAM, for the tests of the
 * drivers of versions 1b and 2a on a PC. It is written from the reference
 * manuals (RM0444 ch. 26, RM0440 ch. 33, RM0481 ch. 48) and from the
 * registers' descriptions (brio/st/regs/), never from the drivers. The two
 * versions are one counter with different registers around it, so SimLptim
 * is one template over the description: what version 2a adds - the channels,
 * the captures, the repetition counter, an interrupt enable that crosses
 * into the kernel clock's domain - is there when the description has it.
 * The chip's side, SimLptimTable's instances and pads, comes with each version
 * (brio/host/sim_lptim_v1b.hpp, brio/host/sim_lptim_v2a.hpp).
 *
 * TIME. The block lives in two domains. The registers answer in the core's
 * cycles (brio/host/sim_bus.hpp); the counter, the filters and the writes that
 * cross live in the kernel clock's own, a tick of it every core_hz /
 * kernel_hz cycles, as real a ratio as a 32.768 kHz crystal's against 64 MHz.
 * "Three kernel clocks" in the manual are three whole ones here: the fourth
 * edge after the store. With Input1 as the clock the kernel logic has no other
 * (26.4.12, 48.4.12): a write lands, and a start is taken, on the input's
 * active edges, and never while the input stands still.
 *
 * What is modelled:
 *  - ENABLE and its two counter clocks, before which no write lands; CNTSTRT and SNGSTRT, three kernel
 *    clocks to the start, discarded while disabled; switching between them
 *    on the fly; the stop at the update event;
 *  - ARR, CMP or CCRx, RCR and DIER written through the bus and landing in the
 *    kernel domain with their flag; PRELOAD; the output assigned again by a
 *    compare that lands under way with PRELOAD = 0 (48.4.19);
 *  - the prescaler, the count of 0..ARR, the flags and the output one counter
 *    clock after their event; CMPM on a compare equal to ARR, whose output
 *    stays low;
 *  - the trigger with its edges, its filter, its two counter clocks, ignored
 *    while the counter runs and a reset of it under TIMOUT;
 *  - Input1 as the clock, with its five edges lost, or sampled; the filters;
 *    the encoder's table; the inputs' multiplexers;
 *  - COUNTRST and RSTARE; a count read across a change of an asynchronous
 *    counter, whose bits are some old and some new;
 *  - the captures: edge, prescaler, filter, table 541's delay, the
 *    overcapture;
 *  - the interrupt, which a flag asserts only if its enable stood when the
 *    flag rose (the note of 26.6 and 48.6).
 *
 * A BREACH (SimBus::breach) is a write the manual forbids or an erratum
 * warns of: a register of the enabled side written while disabled, or the
 * other way round; a second write before the first has landed; ENABLE
 * cleared by a store; COUNTRST written over a pending one or beside RSTARE;
 * a filter with no kernel clock; a register touched with the bus clock
 * closed; and each version's own.
 *
 * Not modelled: the DMA requests, the debug freeze, the Stop.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <array>
#include <string>
#include <vector>

#include "host/sim_bus.hpp"
#include "host/sim_chip.hpp"
#include "host/sim_pads.hpp"
#include "host/sim_registers.hpp"
#include "util/register.hpp"

namespace brio {

/// What an instance has.
struct SimLptimShape {
    const char* name;
    uint8_t outputs;        ///< 1, or the channels of version 2a
    bool channels;          ///< CCMR1 rules the outputs, and there are captures
    bool encoder;
};

template <typename Regs>
class SimLptim {
public:
    static constexpr bool v2 = requires { typename Regs::Ccmr1; };
    static constexpr uint64_t core_hz = 64'000'000;

    typename Regs::template Block<SimWord> block{};

    explicit SimLptim(const SimLptimShape& shape) : shape_(shape), regs_(Regs::block, shape.name) {
        for (Input* i : {&in1, &in2, &etr}) {
            i->signal.self = this;
            i->signal.moved = &moved;
        }
        for (Channel& c : channel) {
            c.signal.self = this;
            c.signal.moved = &moved;
        }
    }

    // ---- the pads' ends -------------------------------------------------------------

    /// One input behind its filter: the raw level, what the filter lets
    /// through, how many equal samples it has seen.
    struct Input {
        SimSignal signal{};
        bool accepted = false;
        bool last = false;
        uint8_t same = 0;
    };
    struct Channel {
        SimSignal signal{};          ///< the output, or the capture's input
        bool accepted = false;
        bool last = false;
        uint8_t same = 0;
        uint16_t active = 0;         ///< the compare value the counter sees
        bool high = false;           ///< the reference output
        uint8_t skipped = 0;         ///< edges since the last capture
        std::vector<uint8_t> due{};  ///< captures under way, in counter clocks
    };
    Input in1{}, in2{}, etr{};
    std::array<Channel, 2> channel{};

    // ---- what the chip around it does ------------------------------------------------

    void power_on() {
        clocked_ = false;
        kernel_hz_ = core_hz;
        internal_ = {};
        clear();
    }
    void bus_clock(bool on) { clocked_ = on; }
    bool bus_clock() const { return clocked_; }
    /// The RCC's reset pulse.
    void reset() {
        clear();
        drive();
    }
    /// The kernel clock from now on; 0 is a clock that stands still.
    void kernel_clock(uint32_t hz) {
        sync();
        kernel_hz_ = hz;
        base_ = SimBus::now();
        ticks_ = 0;
        plan();
    }
    /// A level inside the chip that a multiplexer may choose: a comparator.
    void internal_input(uint8_t code, bool level) {
        sync();
        internal_.at(code) = level;
        disturbed();
    }
    /// An edge on an internal trigger row.
    void trigger(uint8_t row, bool rising) {
        sync();
        if (row == trigger_row()) {
            trigger_edge(rising);
        }
        plan();
    }
    /// Input capture 2 from a clock inside the chip, by IC2SEL's code.
    std::array<uint32_t, 4> capture2_hz{};

    bool raised() const { return asserted_ != 0u; }

    /// For a test that compares the driver's answer with the truth.
    uint16_t count() {
        sync();
        return cnt_;
    }
    bool running() const { return running_; }

    // ---- the bus's side (SimDevice) ----------------------------------------------------

    uint32_t read(uint32_t offset, uint8_t) {
        sync();
        if (!clocked_) {
            regs_.breach("a register read with the bus clock closed");
            return 0;
        }
        if (offset == Regs::Cnt::reg.offset) {
            return read_count();
        }
        if constexpr (v2) {
            for (uint8_t c = 0; c < 2u; ++c) {
                if (offset == compare_reg(c).offset && captures(c)) {
                    lower(match_flag(c));     // 48.4.18: reading the capture clears its flag
                }
            }
        }
        return regs_.software_read(offset);
    }

    void write(uint32_t offset, uint32_t value, uint8_t bytes) {
        sync();
        if (!clocked_) {
            regs_.breach("a register written with the bus clock closed");
            return;
        }
        const bool was_on = enabled();
        for (const uint16_t side : Regs::needs_enable) {
            if (offset == side && !was_on) {
                regs_.breach("a register of the enabled side written while disabled");
                return;
            }
        }
        if (offset == Regs::Cr::reg.offset) {
            write_control(value, bytes);
        } else if (offset == Regs::Icr::reg.offset) {
            judge_clear(value);
            regs_.software_write(offset, value, bytes);
            regs_.put(Regs::Icr::reg, 0);
            lower(value);
        } else if (offset == Regs::Arr::reg.offset) {
            regs_.software_write(offset, value, bytes);
            cross(arr_, static_cast<uint16_t>(value), "ARR");
            if constexpr (v2) {
                lower(Regs::Isr::ue);
            }
        } else if (offset == compare_reg(0).offset) {
            write_compare(0, value, bytes);
        } else {
            write_own(offset, value, bytes);
        }
        drive();
        plan();
    }

    uint64_t next() const { return due_; }

    void run() {
        const uint64_t tick = ticks_at(SimBus::now());
        if (tick > ticks_) {
            bulk(tick - ticks_ - 1u);
            kernel_tick();
        }
        drive();
        plan();
    }

private:
    using Cfgr = typename Regs::Cfgr;
    using Isr = typename Regs::Isr;
    using Cr = typename Regs::Cr;

    /// A value on its way from the bus's side to the counter's.
    struct Crossing {
        uint32_t value = 0;
        uint8_t kernel = 0;     ///< kernel clocks still to come
        uint8_t counts = 0;     ///< and counter clocks
        uint16_t active = 0;    ///< what the counter compares with
        bool waiting = false;   ///< landed, and held for the update event by PRELOAD
        bool busy() const { return kernel != 0u || counts != 0u; }
    };

    static constexpr const Register& compare_reg(uint8_t c) {
        if constexpr (v2) {
            return c == 0u ? Regs::Ccr1::reg : Regs::Ccr2::reg;
        } else {
            return Regs::Cmp::reg;
        }
    }
    static constexpr const Register& enable_reg() {
        if constexpr (v2) {
            return Regs::Dier::reg;
        } else {
            return Regs::Ier::reg;
        }
    }
    static constexpr uint32_t match_flag(uint8_t c) {
        if constexpr (v2) {
            return c == 0u ? Isr::cc1if.mask : Isr::cc2if.mask;
        } else {
            return Isr::cmpm;
        }
    }
    static constexpr uint32_t compare_ok_flag(uint8_t c) {
        if constexpr (v2) {
            return c == 0u ? Isr::cmp1ok.mask : Isr::cmp2ok.mask;
        } else {
            return Isr::cmpok;
        }
    }

    bool enabled() const { return regs_.has(Regs::Cr::reg, Cr::enable); }
    bool cfg(const Field& f) const { return regs_.has(Cfgr::reg, f); }
    uint32_t code(const Field& f) const { return regs_.get(Cfgr::reg, f); }
    bool external_clock() const { return cfg(Cfgr::cksel); }
    uint32_t divider() const { return 1u << code(Cfgr::presc); }
    uint8_t trigger_row() const {
        uint8_t row = static_cast<uint8_t>(code(Cfgr::trigsel));
        if constexpr (requires { Cfgr::trigsel_3; }) {
            row = static_cast<uint8_t>(row | (code(Cfgr::trigsel_3) << 3));
        }
        return row;
    }
    bool captures(uint8_t c) const {
        if constexpr (v2) {
            return shape_.channels && regs_.has(Regs::Ccmr1::reg, c == 0u ? Regs::Ccmr1::cc1sel : Regs::Ccmr1::cc2sel);
        } else {
            (void)c;
            return false;
        }
    }
    uint32_t mode(uint8_t c, const Field& of_channel_1) const {
        if constexpr (v2) {
            return of_channel_1.in(regs_.get(Regs::Ccmr1::reg) >> (16u * c));
        } else {
            (void)c;
            (void)of_channel_1;
            return 0u;
        }
    }

    void clear() {
        regs_.reset();
        cnt_ = 0;
        phase_ = 0;
        running_ = armed_ = single_ = once_done_ = false;
        start_kernel_ = start_counts_ = warm_counts_ = 0;
        want_single_ = false;
        reset_left_ = 0;
        restart_counts_ = 0;
        lost_ = 0;
        repeat_ = 0;
        up_ = true;
        fresh_ = false;
        asserted_ = 0;
        enables_ = 0;
        settling_ = 0;
        mode_written_ = 0;
        arr_ = Crossing{.active = 1};
        rcr_ = ier_ = Crossing{};
        cmp_ = {};
        for (Channel& c : channel) {
            c.high = false;
            c.skipped = 0;
            c.due.clear();
        }
        base_ = SimBus::now();
        ticks_ = 0;
        due_ = SimBus::never;
    }

    // ---- the kernel clock --------------------------------------------------------------

    uint64_t ticks_at(uint64_t now) const { return kernel_hz_ == 0u ? 0u : (now - base_) * kernel_hz_ / core_hz; }
    uint64_t time_of(uint64_t tick) const { return base_ + (tick * core_hz + kernel_hz_ - 1u) / kernel_hz_; }

    /// Kernel ticks that do nothing but count, performed at once.
    void bulk(uint64_t n) {
        ticks_ += n;
        if (counts_by_itself()) {
            const uint64_t phase = phase_ + n;
            const uint64_t steps = phase / divider();
            if (steps != 0u) {
                fresh_ = true;
                before_ = static_cast<uint16_t>(cnt_ + steps - 1u);
            }
            cnt_ = static_cast<uint16_t>(cnt_ + steps);
            phase_ = static_cast<uint32_t>(phase % divider());
        }
    }
    void sync() {
        const uint64_t tick = ticks_at(SimBus::now());
        if (tick > ticks_) {
            bulk(tick - ticks_);
        }
    }

    bool counts_by_itself() const {
        return enabled() && running_ && !external_clock() && !cfg(Cfgr::countmode) && !cfg(Cfgr::enc);
    }
    bool watched() const {
        if (settling_ != 0u) {
            return true;
        }
        if (!external_clock() &&
            (arr_.busy() || cmp_[0].busy() || cmp_[1].busy() || rcr_.busy() || ier_.busy() || start_kernel_ != 0u ||
             start_counts_ != 0u || warm_counts_ != 0u || reset_left_ != 0u || restart_counts_ != 0u)) {
            return true;
        }
        for (uint8_t c = 0; c < shape_.outputs; ++c) {
            if (!channel[c].due.empty() || clock_captured(c)) {
                return true;
            }
        }
        return false;
    }
    /// The next kernel tick at which something other than counting happens.
    void plan() {
        due_ = SimBus::never;
        if (!enabled() || kernel_hz_ == 0u) {
            return;
        }
        uint64_t ahead = 0;
        if (watched()) {
            ahead = 1;
        } else if (counts_by_itself()) {
            uint32_t steps = uint32_t{static_cast<uint16_t>(arr_.active - cnt_)} + 1u;
            for (uint8_t c = 0; c < shape_.outputs; ++c) {
                const uint32_t to = uint32_t{static_cast<uint16_t>(cmp_[c].active - cnt_)} + 1u;
                steps = to < steps ? to : steps;
            }
            ahead = uint64_t{steps} * divider() - phase_;
        } else {
            return;
        }
        due_ = time_of(ticks_ + ahead);
    }

    void kernel_tick() {
        ++ticks_;
        if (!enabled()) {
            return;
        }
        if (external_clock()) {
            sample();   // the filters' clock, and nothing else's
            return;
        }
        const bool counter_clock = ++phase_ >= divider();
        if (counter_clock) {
            phase_ = 0;
        }
        if (warm_counts_ == 0u) {
            land(counter_clock);
        }
        sample();
        if (counter_clock) {
            counter_pipes();
            if (running_ && !cfg(Cfgr::countmode) && !cfg(Cfgr::enc)) {
                step();
            }
        }
        if (start_kernel_ != 0u && warm_counts_ == 0u && --start_kernel_ == 0u) {
            started();
        }
    }

    // ---- what crosses into the kernel domain -----------------------------------------------

    static constexpr uint8_t whole_three = 4;   ///< the edge that ends three whole kernel clocks

    void cross(Crossing& c, uint16_t value, const char* name) {
        if (c.busy()) {
            regs_.breach(std::string(name) + " written before its last write landed");
        }
        c.value = value;
        c.kernel = whole_three;
        // On version 1b a write was measured to take two to three clocks of
        // the counter, prescaled as it is, on an internal clock.
        c.counts = !v2 && !external_clock() && divider() > 1u ? 3 : 0;
    }
    /// One kernel clock less to go: whether it lands on this one.
    static bool nearer(Crossing& c, bool counter_clock) {
        if (!c.busy()) {
            return false;
        }
        c.kernel = static_cast<uint8_t>(c.kernel - (c.kernel != 0u));
        c.counts = static_cast<uint8_t>(c.counts - (c.counts != 0u && counter_clock));
        return !c.busy();
    }
    void land(bool counter_clock) {
        if (nearer(arr_, counter_clock)) {
            settle(arr_);
            raise(Isr::arrok);
        }
        for (uint8_t c = 0; c < shape_.outputs; ++c) {
            if (nearer(cmp_[c], counter_clock)) {
                settle(cmp_[c]);
                if (running_ && !cfg(Cfgr::preload)) {
                    channel[c].high = cnt_ > cmp_[c].active;
                }
                raise(compare_ok_flag(c));
            }
        }
        if constexpr (v2) {
            if (nearer(rcr_, counter_clock)) {
                settle(rcr_);
                raise(Isr::repok);
            }
            if (nearer(ier_, counter_clock)) {
                // ES0565 2.11.3, ES0621 2.10.3: an enable that changes clears
                // its flag.
                const uint32_t changed = enables_ ^ ier_.value;
                enables_ = ier_.value;
                lower(changed & Isr::reg.defined());
                raise(Isr::dierok);
            }
        }
        if (reset_left_ != 0u && --reset_left_ == 0u) {
            cnt_ = 0;
            regs_.set(Regs::Cr::reg, Cr::countrst, 0);
        }
    }
    void settle(Crossing& c) {
        if (running_ && cfg(Cfgr::preload)) {
            c.waiting = true;
        } else {
            c.active = static_cast<uint16_t>(c.value);
            c.waiting = false;
        }
    }
    void update() {
        for (Crossing* c : {&arr_, &cmp_[0], &cmp_[1], &rcr_}) {
            if (c->waiting) {
                c->active = static_cast<uint16_t>(c->value);
                c->waiting = false;
            }
        }
        repeat_ = static_cast<uint8_t>(rcr_.active);
    }

    // ---- start, stop and the counter ----------------------------------------------------------

    void write_control(uint32_t value, uint8_t bytes) {
        const bool was_on = enabled();
        const uint32_t starts = value & (Cr::sngstrt | Cr::cntstrt | Cr::countrst | Cr::rstare);
        if (!was_on && starts != 0u) {
            regs_.breach("CR: a bit that needs ENABLE written without it, which the hardware discards");
            value &= ~starts;
        }
        if (was_on && (value & Cr::enable) == 0u) {
            regs_.breach("ENABLE cleared by a store: the errata want the RCC's reset (ES0548 2.8.1, ES0565 2.11.1)");
            clear();
            return;
        }
        const bool pending = regs_.has(Regs::Cr::reg, Cr::countrst);
        if ((value & Cr::countrst) != 0u) {
            if (pending) {
                regs_.breach("COUNTRST written while the last one is pending");
            }
            if ((value & Cr::rstare) != 0u) {
                regs_.breach("COUNTRST and RSTARE together");
            }
            reset_left_ = whole_three;
        }
        regs_.software_write(Regs::Cr::reg.offset, value, bytes);
        if (!was_on && enabled()) {
            if ((code(Cfgr::ckflt) != 0u || code(Cfgr::trgflt) != 0u) && kernel_hz_ == 0u) {
                regs_.breach("a glitch filter with no kernel clock");
            }
            warm_counts_ = external_clock() ? 0 : 2;
            phase_ = 0;
            for (Input* i : {&in1, &in2, &etr}) {
                i->accepted = i->last = level(*i);
                i->same = 0;
            }
        }
        if ((value & (Cr::sngstrt | Cr::cntstrt)) != 0u && enabled()) {
            want_single_ = (value & Cr::sngstrt) != 0u;
            start_kernel_ = whole_three;
        }
    }

    void started() {
        regs_.set(Regs::Cr::reg, Cr::sngstrt, 0);
        regs_.set(Regs::Cr::reg, Cr::cntstrt, 0);
        single_ = want_single_;
        if (code(Cfgr::trigen) != 0u) {
            armed_ = true;
        } else {
            begin();
        }
    }
    void begin() {
        if (running_) {
            return;
        }
        update();
        running_ = true;
        phase_ = 0;
        repeat_ = static_cast<uint8_t>(rcr_.active);
    }

    /// One clock of the counter, which counts up.
    void step() {
        const uint16_t was = cnt_;
        before_ = was;
        fresh_ = true;
        cnt_ = was == arr_.active ? uint16_t{0} : static_cast<uint16_t>(was + 1u);
        for (uint8_t c = 0; c < shape_.outputs; ++c) {
            if (was == cmp_[c].active && !captures(c)) {
                channel[c].high = true;
                raise(match_flag(c));
            }
        }
        if (was == arr_.active) {
            if (!cfg(Cfgr::wave)) {
                for (Channel& c : channel) {
                    c.high = false;
                }
            } else {
                for (uint8_t c = 0; c < shape_.outputs; ++c) {
                    channel[c].high = channel[c].high && cmp_[c].active < arr_.active;
                }
            }
            raise(Isr::arrm);
            overflow();
        }
    }
    void overflow() {
        if (repeat_ != 0u) {
            --repeat_;
            return;
        }
        update();
        if constexpr (v2) {
            raise(Isr::ue);
        }
        if (single_) {
            running_ = false;
            once_done_ = cfg(Cfgr::wave);
        }
    }

    /// What counts in clocks of the counter.
    void counter_pipes() {
        if (warm_counts_ != 0u) {
            --warm_counts_;
        }
        if (start_counts_ != 0u && --start_counts_ == 0u) {
            begin();
        }
        if (restart_counts_ != 0u && --restart_counts_ == 0u) {
            cnt_ = 0;
            repeat_ = static_cast<uint8_t>(rcr_.active);
        }
        if constexpr (v2) {
            for (uint8_t c = 0; c < shape_.outputs; ++c) {
                for (uint8_t& d : channel[c].due) {
                    --d;
                }
                while (!channel[c].due.empty() && channel[c].due.front() == 0u) {
                    channel[c].due.erase(channel[c].due.begin());
                    capture(c);
                }
            }
        }
    }

    // ---- the inputs -------------------------------------------------------------------------------

    static void moved(void* self) {
        SimLptim& t = *static_cast<SimLptim*>(self);
        t.sync();
        t.disturbed();
    }
    /// An input has moved: the filters are looked at until they are quiet,
    /// and an input that is the clock without a filter counts at once.
    void disturbed() {
        if (!enabled()) {
            return;
        }
        settling_ = 12;
        if (external_clock() && code(Cfgr::ckflt) == 0u) {
            const bool now = level(in1);
            if (now != in1.accepted) {
                in1.accepted = in1.last = now;
                clock_edge(now);
            }
        }
        drive();
        plan();
    }

    bool level(const Input& i) const {
        if (&i == &etr) {
            return trigger_row() == 0u && i.signal.seen;
        }
        const uint8_t source = input_source(&i == &in1);
        return source == 0u ? i.signal.seen : internal_.at(source);
    }
    /// 0 for the pad, or the code of a source inside the chip.
    uint8_t input_source(bool first) const {
        if constexpr (requires { typename Regs::Or; }) {
            using Or = typename Regs::Or;
            const uint32_t w = regs_.get(Or::reg);
            const bool inside = (w & (first ? Or::in1_0.mask : Or::in2_0.mask)) != 0u;
            return inside ? static_cast<uint8_t>(1u + (first ? Or::in1_2_1.in(w) : Or::in2_2_1.in(w))) : uint8_t{0};
        } else {
            using Cfgr2 = typename Regs::Cfgr2;
            return static_cast<uint8_t>(regs_.get(Cfgr2::reg, first ? Cfgr2::in1sel : Cfgr2::in2sel));
        }
    }

    /// One sample of an input: whether what the filter lets through changed.
    template <typename I>
    static bool sampled(I& i, bool now, uint32_t filter) {
        const uint8_t needed = static_cast<uint8_t>(1u << filter);
        i.same = now == i.last ? static_cast<uint8_t>(i.same + (i.same < 200u)) : uint8_t{1};
        i.last = now;
        if (now == i.accepted || i.same < needed) {
            return false;
        }
        i.accepted = now;
        return true;
    }

    void sample() {
        if (settling_ != 0u) {
            --settling_;
        }
        const bool a = sampled(in1, level(in1), code(Cfgr::ckflt));
        const bool b = sampled(in2, level(in2), code(Cfgr::ckflt));
        if (cfg(Cfgr::enc)) {
            if (a) {
                encoder_edge(in1.accepted, in2.accepted, false);
            }
            if (b) {
                encoder_edge(in2.accepted, in1.accepted, true);
            }
        } else if (a && external_clock()) {
            clock_edge(in1.accepted);
        } else if (a && cfg(Cfgr::countmode) && active(in1.accepted, code(Cfgr::ckpol)) && running_) {
            step();
        }
        if (sampled(etr, level(etr), code(Cfgr::trgflt))) {
            trigger_edge(etr.accepted);
        }
        if constexpr (v2) {
            for (uint8_t c = 0; c < shape_.outputs; ++c) {
                sample_capture(c);
            }
        }
    }
    /// CKPOL: 0 the rising edge, 1 the falling one, 2 both.
    static bool active(bool rising, uint32_t ckpol) { return ckpol == 2u || rising == (ckpol == 0u); }

    /// An edge of the input that is the counter's clock.
    void clock_edge(bool rising) {
        if (!active(rising, code(Cfgr::ckpol))) {
            return;
        }
        // The edge clocks the kernel logic, the five that are not counted too.
        land(false);
        if (lost_ < 5u) {
            ++lost_;
        } else if (++phase_ >= divider()) {
            phase_ = 0;
            counter_pipes();
            if (running_) {
                step();
            }
        }
        if (start_kernel_ != 0u && --start_kernel_ == 0u) {
            started();
        }
    }

    void encoder_edge(bool rising, bool opposite_high, bool second) {
        if (!running_ || !active(rising, code(Cfgr::ckpol))) {
            return;
        }
        // Table 144 (RM0444), table 540 (RM0481): a rising Input1 with Input2
        // high counts down; the edge, the opposite level and the input each
        // turn it over.
        const bool up = (rising != opposite_high) != second;
        if (up != up_) {
            up_ = up;
            raise(up ? Isr::up.mask : Isr::down.mask);
        }
        const uint16_t was = cnt_;
        before_ = was;
        fresh_ = true;
        if (up) {
            cnt_ = was == arr_.active ? uint16_t{0} : static_cast<uint16_t>(was + 1u);
        } else {
            cnt_ = was == 0u ? arr_.active : static_cast<uint16_t>(was - 1u);
        }
        if (up ? was == arr_.active : was == 0u) {
            raise(Isr::arrm);
        }
    }

    void trigger_edge(bool rising) {
        const uint32_t trigen = code(Cfgr::trigen);
        const bool valid = trigen == 3u || (rising ? trigen == 1u : trigen == 2u);
        if (!enabled() || !armed_ || !valid) {
            return;
        }
        if (running_ || start_counts_ != 0u) {
            if (cfg(Cfgr::timout)) {
                raise(Isr::exttrig);
                restart_counts_ = 2;
            }
            return;
        }
        // Set-once, after its pulse: version 1b was measured to start the
        // counter again, and version 2a's chapter says the trigger is discarded.
        if (v2 && once_done_) {
            return;
        }
        raise(Isr::exttrig);
        start_counts_ = 2;
    }

    // ---- the captures ----------------------------------------------------------------------------------

    bool clock_captured(uint8_t c) const {
        if constexpr (v2) {
            return c == 1u && captures(1) && mode(1, Regs::Ccmr1::cc1e) != 0u &&
                   regs_.get(Regs::Cfgr2::reg, Regs::Cfgr2::ic2sel) != 0u;
        } else {
            (void)c;
            return false;
        }
    }
    void sample_capture(uint8_t c) {
        using Ccmr1 = typename Regs::Ccmr1;
        if (!captures(c) || mode(c, Ccmr1::cc1e) == 0u) {
            return;
        }
        const uint32_t edge = mode(c, Ccmr1::cc1p);
        if (clock_captured(c)) {
            const uint64_t hz = capture2_hz[regs_.get(Regs::Cfgr2::reg, Regs::Cfgr2::ic2sel)];
            const uint64_t half = SimBus::now() * hz * 2u / core_hz;
            for (; clock_half_ < half; ++clock_half_) {
                const bool rising = (clock_half_ & 1u) != 0u;
                if (edge == 3u || rising == (edge == 0u)) {
                    capture_edge(c);
                }
            }
            return;
        }
        Channel& ch = channel[c];
        if (sampled(ch, ch.signal.seen, mode(c, Ccmr1::ic1f)) && (edge == 3u || ch.accepted == (edge == 0u))) {
            capture_edge(c);
        }
    }
    void capture_edge(uint8_t c) {
        using Ccmr1 = typename Regs::Ccmr1;
        Channel& ch = channel[c];
        if (++ch.skipped < (1u << mode(c, Ccmr1::ic1psc))) {
            return;
        }
        ch.skipped = 0;
        // Table 541, in counter clocks. The samples a filter takes are part of
        // it and have gone by.
        static constexpr uint8_t table[4][4] = {{2, 7, 9, 13}, {3, 5, 6, 8}, {2, 3, 4, 5}, {2, 2, 3, 3}};
        const uint32_t filter = mode(c, Ccmr1::ic1f);
        const uint32_t presc = code(Cfgr::presc);
        const uint32_t offset = presc < 4u ? table[presc][filter] : 2u;
        const uint32_t gone = ((1u << filter) - 1u) / divider();
        ch.due.push_back(static_cast<uint8_t>(offset > gone ? offset - gone : 1u));
    }
    void capture(uint8_t c) {
        if constexpr (v2) {
            // The counter's clock that latches it counts too: the value is the
            // one after this step.
            const uint16_t value = !running_ ? cnt_ : cnt_ == arr_.active ? uint16_t{0} : static_cast<uint16_t>(cnt_ + 1u);
            regs_.put(compare_reg(c), value);
            if ((regs_.get(Isr::reg) & match_flag(c)) != 0u) {
                raise(c == 0u ? Isr::cc1of.mask : Isr::cc2of.mask);
            }
            raise(match_flag(c));
        }
    }

    // ---- the registers each version has ---------------------------------------------------------------------

    void write_compare(uint8_t c, uint32_t value, uint8_t bytes) {
        if (captures(c)) {
            regs_.breach("a capture register written");
            return;
        }
        regs_.software_write(compare_reg(c).offset, value, bytes);
        cross(cmp_[c], static_cast<uint16_t>(value), "the compare value");
    }

    void write_own(uint32_t offset, uint32_t value, uint8_t bytes) {
        if constexpr (v2) {
            if (offset == Regs::Ccr2::reg.offset) {
                if (shape_.outputs < 2u) {
                    regs_.breach("CCR2 of an instance without a second channel");
                    return;
                }
                write_compare(1, value, bytes);
                return;
            }
            if (offset == Regs::Rcr::reg.offset) {
                regs_.software_write(offset, value, bytes);
                cross(rcr_, static_cast<uint16_t>(value), "RCR");
                return;
            }
            if (offset == Regs::Dier::reg.offset) {
                regs_.software_write(offset, value, bytes);
                if (ier_.busy()) {
                    regs_.breach("DIER written before its last write landed");
                }
                if ((value & (Regs::Dier::cc1de | Regs::Dier::cc2de | Regs::Dier::uede)) != 0u) {
                    regs_.breach("a DMA request, which this model has not got");
                }
                ier_.value = value;
                // Measured between six and a half and seven and a half after
                // the store that follows ENABLE, whose two clocks are in it.
                ier_.kernel = 5;
                return;
            }
            if (offset == Regs::Ccmr1::reg.offset) {
                if (!shape_.channels) {
                    regs_.breach("CCMR1 of an instance without channels");
                    return;
                }
                // 48.7.17: PRESC x 3 kernel clocks between two writes.
                if (enabled() && mode_written_ != 0u && ticks_ - (mode_written_ - 1u) < uint64_t{3} * divider()) {
                    regs_.breach("CCMR1 written again too soon");
                }
                regs_.software_write(offset, value, bytes);
                mode_written_ = ticks_ + 1u;
                clock_half_ = SimBus::now() * capture2_hz[regs_.get(Regs::Cfgr2::reg, Regs::Cfgr2::ic2sel)] * 2u / core_hz;
                for (uint8_t c = 0; c < shape_.outputs; ++c) {
                    channel[c].accepted = channel[c].last = channel[c].signal.seen;
                }
                return;
            }
        }
        if (offset == Cfgr::reg.offset) {
            judge_config(value);
        }
        regs_.software_write(offset, value, bytes);
        if (offset == enable_reg().offset) {
            enables_ = regs_.get(enable_reg());
        }
    }

    /// What a configuration may not ask, by the chapter's own cautions.
    void judge_config(uint32_t w) {
        const uint32_t presc = Cfgr::presc.in(w);
        if (Cfgr::ckpol.in(w) == 3u) {
            regs_.breach("CKPOL = 11, which is not allowed");
        }
        if ((w & Cfgr::enc) != 0u && (!shape_.encoder || (w & Cfgr::cksel) != 0u || presc != 0u)) {
            regs_.breach("the encoder on an instance without one, or with an external or a divided clock");
        }
        if ((w & Cfgr::cksel) != 0u && Cfgr::ckpol.in(w) == 2u) {
            regs_.breach("both edges of an external clock");
        }
        if ((w & Cfgr::cksel) == 0u && (w & Cfgr::countmode) != 0u && presc != 0u) {
            regs_.breach("COUNTMODE with a divided clock");
        }
        if (shape_.channels && (w & Cfgr::wavpol) != 0u) {
            regs_.breach("WAVPOL of an instance with channels");
        }
    }

    /// ES0548 2.8.2, of version 1b: with an interrupt enabled a flag is
    /// cleared in the handler, the flags whose interrupt is not enabled first.
    void judge_clear(uint32_t mask) {
        if constexpr (!v2) {
            const uint32_t standing = regs_.get(Isr::reg);
            if (enables_ == 0u) {
                return;
            }
            if (!HostPlatform::in_isr) {
                regs_.breach("a flag cleared outside the handler with an interrupt enabled (ES0548 2.8.2)");
            } else if ((mask & enables_ & standing) != 0u && (standing & ~enables_) != 0u) {
                regs_.breach("an enabled flag cleared before the others (ES0548 2.8.2)");
            }
        } else {
            (void)mask;
        }
    }

    uint32_t read_count() {
        const bool torn = fresh_ && kernel_hz_ != core_hz && !external_clock() && enabled();
        fresh_ = false;
        uint16_t seen = cnt_;
        if (torn) {
            const uint16_t mix = static_cast<uint16_t>(SimBus::draw(0xFFFFu));
            seen = static_cast<uint16_t>((cnt_ & mix) | (before_ & ~mix));
        }
        if (regs_.has(Regs::Cr::reg, Cr::rstare)) {
            seen = cnt_;
            cnt_ = 0;
            plan();
        }
        return seen;
    }

    // ---- the flags and the outputs ----------------------------------------------------------------------------

    void raise(uint32_t flag) {
        const uint32_t held = regs_.get(Isr::reg);
        if ((held & flag) == 0u) {
            asserted_ |= flag & enables_;
        }
        regs_.put(Isr::reg, held | flag);
    }
    void lower(uint32_t flags) {
        regs_.put(Isr::reg, regs_.get(Isr::reg) & ~flags);
        asserted_ &= ~flags;
    }

    void drive() {
        for (uint8_t c = 0; c < shape_.outputs; ++c) {
            bool on = clocked_;
            bool low_active = cfg(Cfgr::wavpol);
            if constexpr (v2) {
                if (shape_.channels) {
                    on = on && !captures(c) && mode(c, Regs::Ccmr1::cc1e) != 0u;
                    low_active = (mode(c, Regs::Ccmr1::cc1p) & 1u) != 0u;
                }
            }
            SimPads::update(channel[c].signal, on, on && channel[c].high != low_active);
        }
    }

    SimLptimShape shape_;
    SimRegisters regs_;
    bool clocked_ = false;
    uint32_t kernel_hz_ = core_hz;
    std::array<bool, 8> internal_{};

    uint64_t base_ = 0;          ///< when kernel tick 0 was
    uint64_t ticks_ = 0;
    uint64_t due_ = SimBus::never;

    uint16_t cnt_ = 0;
    uint16_t before_ = 0;        ///< what CNT was before its last change
    bool fresh_ = false;         ///< CNT changed since it was last read
    uint32_t phase_ = 0;
    bool running_ = false;
    bool armed_ = false;         ///< a start bit written, the trigger awaited
    bool single_ = false;
    bool want_single_ = false;
    bool once_done_ = false;
    uint8_t start_kernel_ = 0;
    uint8_t start_counts_ = 0;
    uint8_t warm_counts_ = 0;
    uint8_t reset_left_ = 0;
    uint8_t restart_counts_ = 0;
    uint8_t lost_ = 0;
    uint8_t settling_ = 0;
    uint8_t repeat_ = 0;
    bool up_ = true;

    Crossing arr_{}, rcr_{}, ier_{};
    std::array<Crossing, 2> cmp_{};
    uint64_t mode_written_ = 0;  ///< the kernel tick of CCMR1's last write, plus one
    uint64_t clock_half_ = 0;    ///< half periods seen of the clock captured

    uint32_t enables_ = 0;       ///< the interrupt enables the kernel domain knows
    uint32_t asserted_ = 0;
};

/// The kernel clocks of the simulated chip: the bus's, a crystal, an RC of
/// 32 kHz, one that stands still, and an RC of 16 MHz.
enum class SimLptimClock : uint8_t { pclk = 0, lse = 1, lsi = 2, stopped = 3, hsi16 = 4 };
constexpr uint32_t sim_lptim_hz(SimLptimClock c) {
    switch (c) {
        case SimLptimClock::pclk: return 64'000'000;
        case SimLptimClock::lse: return 32'768;
        case SimLptimClock::lsi: return 32'000;
        case SimLptimClock::stopped: return 0;
        case SimLptimClock::hsi16: return 16'000'000;
    }
    return 0;
}

/// The part of a chip's table every version's asks (StLptimChip), over the
/// instances `T::models()` keeps.
template <typename T, typename R>
struct SimLptimTable : SimChip {
    using Regs = R;
    using PinPull = SimPull;
    using Clock = SimLptimClock;
    using Model = SimLptim<R>;

    template <uint8_t n>
    static Model& model() {
        return T::models()[n - 1u];
    }
    static constexpr uint32_t write_spins = 60'000;   // of one cycle at the fastest: some thirty clocks of the LSE

    template <uint8_t n>
    static typename Regs::template Block<SimWord>& regs() {
        return model<n>().block;
    }
    template <uint8_t n>
    static constexpr uint8_t irq() {
        return static_cast<uint8_t>(16u + n);
    }
    static constexpr uint8_t exti_line(uint8_t n) { return static_cast<uint8_t>(28u + n); }

    template <uint8_t n>
    static void bus_clock(bool on) {
        SimBus::idle();
        model<n>().bus_clock(on);
    }
    template <uint8_t n>
    static bool bus_clock() {
        SimBus::idle();
        return model<n>().bus_clock();
    }
    template <uint8_t n>
    static void reset() {
        SimBus::idle();
        model<n>().reset();
    }
    template <uint8_t n>
    static void kernel_clock(Clock c) {
        SimBus::idle();
        selected_[n] = c;
        model<n>().kernel_clock(sim_lptim_hz(c));
    }
    template <uint8_t n>
    static Clock kernel_clock() {
        SimBus::idle();
        return selected_[n];
    }
    template <uint8_t n>
    static bool kernel_clock_running() {
        return kernel_clock<n>() != Clock::stopped;
    }
    template <uint8_t n>
    static bool wake_line(bool on) {
        SimBus::idle();
        wake_[n] = on;
        return true;
    }
    template <uint8_t n>
    static bool wake_line() {
        SimBus::idle();
        return wake_[n];
    }

protected:
    template <uint8_t n>
    static void join() {
        Model& m = model<n>();
        m.power_on();
        selected_[n] = Clock::pclk;
        wake_[n] = false;
        SimBus::attach(m, &m.block, sizeof m.block);
        SimBus::wire(irq<n>(), [](const void* self) { return static_cast<const Model*>(self)->raised(); }, &m);
    }

    static inline std::array<Clock, 8> selected_{};
    static inline std::array<bool, 8> wake_{};
};

} // namespace brio
