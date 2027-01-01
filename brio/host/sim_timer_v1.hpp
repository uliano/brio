/*
 * sim_timer_v1.hpp
 *
 * A model of ST's general timer, versions 1, 2 and 3, on the simulated bus,
 * for the tests of its driver (brio/st/timer_v1.hpp) on a PC. It is written
 * from the manual, not from the driver: RM0481 ch. 43 to 47 (version 2, the
 * whole line's), with RM0090 ch. 17 to 20 and RM0444 ch. 21 to 25 for what
 * versions 1 and 3 do not have. The section numbers below are RM0481's.
 *
 * Time is the timer's own clock: a cycle of SimBus is one clock of every
 * timer. What is modelled:
 *
 *  - the time base (43.3.3 to 43.3.5): prescaler and auto-reload with their
 *    shadows, the counter up, down and centre-aligned, update events by
 *    overflow, by EGR.UG and by the slave controller, UDIS, URS, OPM, the
 *    repetition counter, UIFREMAP, dithering;
 *  - the outputs (43.3.12 to 43.3.24): every OCxM as a reference level, the
 *    preloads, the pads with polarity, complement, dead time (one or two),
 *    MOE, OSSI, OSSR and the idle levels, both breaks with their filter,
 *    AOE, the commutation preload, the pulse on compare, OCREF_CLR from ETR;
 *  - the inputs (43.3.8 to 43.3.10): resynchronization, filter, polarity,
 *    prescaler, capture and overcapture, TISEL, the XOR, ETR's conditioning;
 *  - the slave controller, the links between timers, TRGO (43.3.30), the
 *    encoder's modes, its direction, index and errors (43.3.25, 43.3.26);
 *  - the interrupts and the DMA requests, one register or a burst (43.3.32);
 *  - LOCK, which keeps the bits of its level (43.6.20), and BDTR read back
 *    old for the clock after its store (43.3.18);
 *  - the rules: a register reached with the clock gate closed, a bit written
 *    that this instance has not got, a field changed while another freezes
 *    it, CMS left edge-aligned while counting.
 *
 * Not modelled: TRGO2 (it goes to the converters alone), OCxFE, a
 * bidirectional break driving its pad, the comparators and the other sources
 * of the multiplexers than a timer's channel, the system break, IERRF counting
 * down.
 *
 * Where the manual gives no figure the model picks one: an input is seen two
 * clocks after its edge and an internal trigger one, and the slave controller
 * acts one clock later. A suite allows for the few clocks a chip may differ.
 * An event by software is late too, as the STM32H562 was measured to make it
 * (docs/st/timer_v1.md, "Bench findings"): after a store of EGR's UG, CCxG or
 * COMG the next access still finds the timer as it was, and the one after it
 * the event done. Two clocks here, which a core that takes one to an access
 * sees and a slower one does not. So a store of SR or of CNT straight after UG
 * comes first, and the update then raises UIF and restarts the count over it;
 * a store of SR straight after CCxG or COMG clears their flags all the same.
 * TG, BG and B2G are done at once. What was not measured: a store of PSC, ARR
 * or CCRx straight after UG, which the update takes here.
 * And where it leaves a behaviour open: an index that rises while the encoder
 * stands in the state IPOS names resets at once counting up and is kept for
 * the step out counting down, as the STM32H562 was measured to do
 * (docs/st/timer_v1.md, "Bench findings"), and the gated and reset mode's reset is an update event like the others.
 *
 * THE CH32'S HABITS. WCH's build of version 1 has the same registers and was
 * measured to behave otherwise in four places its manuals do not tell
 * (docs/st/timer_v1.md, "On a CH32"). SimTimerHabits names them, all off for
 * ST's; SimTimers<TimerV1Regs, true> is a chip that has them all. One more
 * is the STM32G4's: RM0440 29.3.13 says that ARR and CCRx are "updated
 * automatically if the DITHEN bit is set / reset", which RM0481 does not say
 * and the STM32H562 does not do.
 */

#pragma once

#include <stdint.h>

#include <algorithm>
#include <array>
#include <string>
#include <utility>
#include <vector>

#include "host/sim_bus.hpp"
#include "host/sim_chip.hpp"
#include "host/sim_dma.hpp"
#include "host/sim_pads.hpp"
#include "host/sim_registers.hpp"
#include "st/timer_v1.hpp"

namespace brio {

/// Where a build of the block departs from ST's manual.
struct SimTimerHabits {
    bool outputs_wait = false;        ///< an output's reference moves only while the counter runs, low until it first has
    bool stopped_count_stays = false; ///< EGR.UG loads the shadows of a stopped timer and leaves its count
    bool compare_by_match = false;    ///< EGR.CCxG does nothing to a channel that is an output
    uint32_t cr1_kept = 0;            ///< bits of CR1 the description has not got: set by a reset, written and kept
    bool dithering_converts = false;  ///< DITHEN set or reset shifts ARR and CCR1 to CCR4 by the four bits of the fraction
};

template <typename Regs>
class SimTimerV1 {
    using Cr1 = typename Regs::Cr1;
    using Cr2 = typename Regs::Cr2;
    using Smcr = typename Regs::Smcr;
    using Dier = typename Regs::Dier;
    using Sr = typename Regs::Sr;
    using Egr = typename Regs::Egr;
    using Ccer = typename Regs::Ccer;
    using Bdtr = typename Regs::Bdtr;

    static constexpr bool wide_modes = requires { Smcr::sms_3; };
    static constexpr bool v2 = requires { typename Regs::Ecr; };

public:
    /// What a DMA request is raised by.
    enum Request : uint8_t { update_request, cc1_request, cc2_request, cc3_request, cc4_request, trigger_request,
                             com_request, requests };

    explicit SimTimerV1(std::string name) : regs_(Regs::block, std::move(name)) {
        const auto name_signals = [this](SimSignal& s, const char* what, void (*moved)(void*)) {
            s.name = what;
            s.moved = moved;
            s.self = this;
        };
        for (SimSignal& s : ch) {
            name_signals(s, "CH", [](void* t) { static_cast<SimTimerV1*>(t)->pads_moved(); });
        }
        for (SimSignal& s : chn) {
            name_signals(s, "CHN", nullptr);
        }
        name_signals(etr, "ETR", [](void* t) { static_cast<SimTimerV1*>(t)->pads_moved(); });
        for (SimSignal& s : bkin) {
            name_signals(s, "BKIN", [](void* t) { static_cast<SimTimerV1*>(t)->pads_moved(); });
        }
    }
    SimTimerV1(const SimTimerV1&) = delete;
    SimTimerV1& operator=(const SimTimerV1&) = delete;

    typename Regs::template Block<SimWord> block{};

    std::array<SimSignal, 4> ch{};
    std::array<SimSignal, 4> chn{};
    std::array<SimSignal, 2> bkin{};
    SimSignal etr{};

    // ---- the chip around it ---------------------------------------------------

    /// Out of nothing: the row given, no link, the gate closed.
    void power_on(const TimerV1Features& row, const SimTimerHabits& habits = {}) {
        row_ = row;
        habits_ = habits;
        gate_ = false;
        slaves_.clear();
        watchers_.clear();
        source_ = {};
        reset();
    }
    /// Internal trigger k of `slave` is this timer's TRGO, or its channel 1.
    void drives(SimTimerV1& slave, uint8_t k, bool channel1 = false) { slaves_.push_back({&slave, k, channel1}); }
    /// Code `code` of input `to` of `reader` is this timer's channel `from`.
    void feeds(uint8_t from, SimTimerV1& reader, uint8_t to, uint8_t code) {
        watchers_.push_back({&reader, from, to, code});
    }

    void bus_clock(bool on) {
        catch_up();
        gate_ = on;
        base_ = SimBus::now();
        for (Input& i : in_) {
            i.serial++;
        }
        if (on) {
            pads_moved();
        }
    }
    bool bus_clock() const { return gate_; }

    void reset() {
        regs_.reset();
        // The description's reset value is a 32-bit counter's.
        regs_.put(Regs::Arr::reg, row_.counter_bits == 32u ? 0xFFFF'FFFFu : 0xFFFFu);
        // BKINE stands in the reset value of the timers with a break alone.
        if constexpr (wide_modes) {
            for (const Register* r : {&Regs::Af1::reg, &Regs::Af2::reg}) {
                regs_.put(*r, r->reset & timer_v1_bits<Regs>(row_, r->offset));
            }
        }
        cr1_beyond_ = habits_.cr1_kept;
        cnt_ = 0;
        down_ = false;
        phase_ = 0;
        prescale_ = 0;
        repeat_ = 0;
        dither_ = 0;
        base_ = SimBus::now();
        arr_ = regs_.get(Regs::Arr::reg);
        ccr_ = {};
        ccer_ = 0;
        mode_ = {};
        ref_ = {};
        shown_ = {};
        held_low_ = {};
        fired_ = false;
        pulse_until_ = {};
        stage_ = {};
        idle_due_ = SimBus::never;
        idle_ = true;
        idle_shown_ = true;
        divided_ = {};
        etr_divided_ = 0;
        locked_ = false;
        second_alone_ = false;
        bdtr_settles_ = 0;
        gate_open_ = false;
        trgi_ = false;
        sms_ = 0;
        trigger_held_ = 0;
        dtg_ = {};
        indexed_ = false;
        unindexed_ = false;
        index_kept_ = false;
        etrf_ = false;
        trgo_ = false;
        pending_ = {};
        burst_left_ = 0;
        burst_at_ = 0;
        events_.clear();
        for (Input& i : in_) {
            i = Input{};
        }
        outputs();
        publish();
        pads_moved();
    }

    /// Whether the vector for these flags is raised.
    bool raised(uint32_t mask) const {
        if (!gate_) {
            return false;
        }
        const uint32_t dier = regs_.get(Dier::reg);
        uint32_t on = dier & (Sr::uif | Sr::cc1if | Sr::cc2if | Sr::cc3if | Sr::cc4if | Sr::comif | Sr::tif | Sr::bif);
        if constexpr (v2) {
            on |= dier & (Sr::idxf | Sr::dirf | Sr::ierrf | Sr::terrf);
        }
        if constexpr (wide_modes) {
            on |= (dier & Dier::bie) != 0u ? uint32_t{Sr::b2if} : 0u;
        }
        return (regs_.get(Sr::reg) & on & mask) != 0u;
    }
    bool dma_wanted(Request r) const { return gate_ && pending_[r]; }
    /// A beat of request `r` was made: a burst's request stands until its
    /// last transfer (43.6.29).
    void dma_taken(Request r) {
        if (burst_left_ != 0u) {
            return;
        }
        pending_[r] = false;
    }

    // ---- the bus -----------------------------------------------------------------

    uint32_t read(uint32_t offset, uint8_t) {
        if (!gate_) {
            regs_.breach("read with its clock gate closed");
            return 0;
        }
        catch_up();
        if (offset == Regs::Dmar::reg.offset) {
            return row_.dma_burst ? burst(0, false) : 0u;
        }
        return read_register(offset);
    }

    void write(uint32_t offset, uint32_t value, uint8_t bytes) {
        if (!gate_) {
            regs_.breach("written with its clock gate closed");
            return;
        }
        catch_up();
        const bool narrow = bytes == 2u;
        if (narrow) {
            value |= value << 16u;   // the bridge repeats a half-word on the 32 bits of the bus (2.1)
        } else if (bytes != 4u) {
            regs_.breach("written a byte wide");
        }
        if (offset == Regs::Dmar::reg.offset && row_.dma_burst) {
            const uint32_t to = burst_offset();
            (void)burst(narrow ? value & timer_v1_bits<Regs>(row_, to) : value, true);
            return;
        }
        write_register(offset, narrow ? value & timer_v1_bits<Regs>(row_, offset) : value);
    }

    uint64_t next() const {
        uint64_t at = SimBus::never;
        if (!gate_) {
            return at;
        }
        for (const Event& e : events_) {
            at = std::min(at, e.at);
        }
        for (const Stage& s : stage_) {
            at = std::min(at, s.due);
        }
        for (const uint64_t p : pulse_until_) {
            at = std::min(at, p == 0u ? SimBus::never : p);
        }
        at = std::min(at, idle_due_);
        if (free_running()) {
            const uint64_t d = distance();
            if (d != SimBus::never) {
                at = std::min(at, base_ + (prescale_ + uint64_t{1} - phase_) + (d - 1u) * (prescale_ + uint64_t{1}));
            }
        }
        return at;
    }

    void run() {
        const uint64_t now = SimBus::now();
        catch_up();
        for (size_t i = 0; i < events_.size();) {
            if (events_[i].at <= now) {
                const Event e = events_[i];
                events_.erase(events_.begin() + static_cast<std::ptrdiff_t>(i));
                happen(e);
                i = 0;
            } else {
                ++i;
            }
        }
        bool moved = false;
        for (uint8_t c = 0; c < 4u; ++c) {
            if (pulse_until_[c] != 0u && pulse_until_[c] <= now) {
                pulse_until_[c] = 0;
                moved = true;
            }
        }
        if (moved) {
            references();
        }
        outputs();
    }

private:
    struct Link {
        SimTimerV1* slave;
        uint8_t k;
        bool channel1;
    };
    struct Watch {
        SimTimerV1* reader;
        uint8_t from;
        uint8_t to;
        uint8_t code;
    };
    enum class Kind : uint8_t { input, trigger, trgo_falls, generated };
    struct Event {
        uint64_t at;
        Kind kind;
        uint8_t which = 0;       ///< an input, or the bits of EGR
        bool level = false;      ///< the input's or the trigger's; of EGR.UG, whether UDIS stood at its store
        uint32_t serial = 0;
    };
    /// One conditioned input: TI1 to TI4, ETR, BKIN, BKIN2.
    struct Input {
        bool raw = false;
        bool level = false;      ///< after the resynchronization and the filter
        uint32_t serial = 0;     ///< the change under way; an older event is void
        uint64_t moved = SimBus::never;
    };
    static constexpr uint8_t etr_input = 4;
    static constexpr uint8_t break_input = 5;

    /// One channel's output stage: what the dead-time generator holds.
    struct Stage {
        uint8_t side = 0;                  ///< 0 neither, 1 OCx active, 2 OCxN active
        uint8_t wanted = 0;
        uint64_t due = SimBus::never;
    };

    // ---- registers -----------------------------------------------------------------

    uint32_t read_register(uint32_t offset) {
        if (offset == Regs::Cnt::reg.offset) {
            uint32_t v = cnt_;
            if constexpr (requires { Cr1::uifremap; }) {
                if (regs_.has(Cr1::reg, Cr1::uifremap)) {
                    v = (v & 0x7FFF'FFFFu) | (regs_.has(Sr::reg, Sr::uif) ? 0x8000'0000u : 0u);
                }
            }
            return v;
        }
        if constexpr (requires { Bdtr::bkdsrm; }) {
            if (offset == Bdtr::reg.offset) {
                // The disarm bits fall once no break is active (43.6.20).
                if (!break_active(0)) regs_.set(Bdtr::reg, Bdtr::bkdsrm, 0);
                if (!break_active(1)) regs_.set(Bdtr::reg, Bdtr::bk2dsrm, 0);
            }
        }
        const uint32_t v = offset == Bdtr::reg.offset ? bdtr_read()
                           : offset == Cr1::reg.offset ? regs_.software_read(offset) | cr1_beyond_
                                                       : regs_.software_read(offset);
        const uint8_t c = ccr_channel(offset);
        if (c < 4u && is_input(c)) {
            regs_.put(Sr::reg, regs_.get(Sr::reg) & ~(Sr::cc1if << c));
        }
        return v;
    }

    void write_register(uint32_t offset, uint32_t value) {
        if (offset == Sr::reg.offset) {
            // The flags of CCxG and COMG are there to be cleared, UG's is not.
            for (Event& e : events_) {
                if (e.kind == Kind::generated) {
                    done(e.which & ~uint32_t{Egr::ug}, e.level);
                    e.which &= static_cast<uint8_t>(Egr::ug);
                }
            }
            regs_.software_write(offset, value & Sr::reg.defined(), 4);
            // A break still active raises its flag again (43.6.5).
            if (break_active(0)) raise(Sr::bif);
            if constexpr (wide_modes) {
                if (break_active(1)) raise(Sr::b2if);
            }
            return;
        }
        if (offset == Cr1::reg.offset) {
            cr1_beyond_ = value & habits_.cr1_kept;
            value &= ~habits_.cr1_kept;
        }
        const uint32_t has = timer_v1_bits<Regs>(row_, offset);
        if ((value & ~has) != 0u) {
            regs_.breach("offset " + std::to_string(offset) + " written with a bit this timer has not got");
            value &= has;
        }
        if (offset == Regs::Cnt::reg.offset) {
            cnt_ = value;
            references();
            return;
        }
        if (offset == Cr1::reg.offset) {
            write_cr1(value);
        } else if (offset == Egr::reg.offset) {
            generate(value);
        } else if (offset == Bdtr::reg.offset) {
            write_bdtr(value);
        } else {
            const uint32_t kept = locked_bits(offset);
            regs_.software_write(offset, (value & ~kept) | (regs_.software_read(offset) & kept), 4);
            if (offset == Regs::Arr::reg.offset) {
                if (!regs_.has(Cr1::reg, Cr1::arpe)) {
                    arr_ = value;
                }
            } else if (const uint8_t c = ccr_channel(offset); c < 6u) {
                if (is_input(c)) {
                    regs_.breach("CCR of an input channel written");
                } else if (!preloaded(c)) {
                    ccr_[c] = ccr_register(c);
                }
            } else if (offset == Ccer::reg.offset || is_mode_register(offset)) {
                if (!regs_.has(Cr2::reg, Cr2::ccpc)) {
                    take_controls();
                }
                pads_moved();
            } else if (offset == Smcr::reg.offset) {
                slave_changed();
            } else if (offset == Regs::Dcr::reg.offset) {
                burst_left_ = 0;
                burst_at_ = 0;
            } else if (offset == Dier::reg.offset) {
                forget_requests();
            }
            if constexpr (requires { typename Regs::Dtr2; }) {
                if (offset == Regs::Dtr2::reg.offset && !regs_.has(Regs::Dtr2::reg, Regs::Dtr2::dtpe)) {
                    take_dead_time();
                }
            }
            if constexpr (v2) {
                if (offset == Regs::Ecr::reg.offset && (value & Regs::Ecr::fidx) == 0u) {
                    indexed_ = false;   // armed again (43.3.25)
                }
            }
            if constexpr (wide_modes) {
                if (offset == Regs::Tisel::reg.offset || offset == Regs::Af1::reg.offset ||
                    offset == Regs::Af2::reg.offset) {
                    pads_moved();
                }
            }
            if (offset == Cr2::reg.offset) {
                publish_level(false);
                if (!regs_.has(Cr2::reg, Cr2::ccpc)) {
                    take_controls();
                }
                pads_moved();
            }
        }
        references();
    }

    void write_cr1(uint32_t value) {
        const uint32_t held = regs_.get(Cr1::reg);
        const bool was_on = (held & Cr1::cen) != 0u;
        if (was_on && Cr1::cms.in(held) == 0u && Cr1::cms.in(value) != 0u) {
            regs_.breach("CMS moved from edge-aligned with the counter enabled");
        }
        if constexpr (requires { Cr1::dithen; }) {
            if (was_on && ((value ^ held) & Cr1::dithen) != 0u) {
                regs_.breach("DITHEN changed with the counter enabled");
            }
            // The order the manual gives for leaving it (43.3.13; RM0440
            // 29.3.13 has the fraction's line besides).
            if ((held & ~value & Cr1::dithen) != 0u) {
                if (((held | value) & Cr1::arpe) != 0u) {
                    regs_.breach("DITHEN reset with ARPE set");
                }
                if ((regs_.get(Regs::Arr::reg) & 15u) != 0u) {
                    regs_.breach("DITHEN reset with a fraction left in ARR");
                }
            }
            if (habits_.dithering_converts && ((value ^ held) & Cr1::dithen) != 0u) {
                convert((value & Cr1::dithen) != 0u);
            }
        }
        if ((value & Cr1::ckd) == Cr1::ckd) {
            regs_.breach("CKD given its reserved code");
        }
        regs_.software_write(Cr1::reg.offset, value, 4);
        if (!read_only_direction()) {
            down_ = (value & Cr1::dir) != 0u;
        }
        show_direction();
        if (!regs_.has(Cr1::reg, Cr1::arpe)) {
            arr_ = regs_.get(Regs::Arr::reg);
        }
        if (!was_on && (value & Cr1::cen) != 0u) {
            start();
        }
    }

    /// ARR and the compare values turned into sixteenths, or back.
    void convert(bool finer) {
        const auto turn = [this, finer](const Register& r, uint8_t copy) {
            const uint32_t v = regs_.get(r, copy);
            regs_.put(r, finer ? v << 4u : v >> 4u, copy);
        };
        turn(Regs::Arr::reg, 0);
        for (uint8_t c = 0; c < 4u && c < row_.channels; ++c) {
            turn(Regs::Ccr::reg, c);
        }
    }

    void write_bdtr(uint32_t value) {
        const uint32_t kept = locked_bits(Bdtr::reg.offset);
        value = (value & ~kept) | (regs_.get(Bdtr::reg) & kept);
        bdtr_changes();
        regs_.software_write(Bdtr::reg.offset, value, 4);
        locked_ = true;
        if constexpr (requires { typename Regs::Dtr2; }) {
            if (!regs_.has(Regs::Dtr2::reg, Regs::Dtr2::dtpe)) {
                take_dead_time();
            }
        } else {
            take_dead_time();
        }
        if constexpr (wide_modes) {
            if ((value & Bdtr::bk2e) != 0u && (value & (Bdtr::ossi | Bdtr::ossr)) != (Bdtr::ossi | Bdtr::ossr)) {
                regs_.breach("BK2E set without OSSI and OSSR");
            }
        }
        pads_moved();
        check_breaks();
    }

    /// A store of EGR: UG, CCxG and COMG two clocks later, the others now.
    void generate(uint32_t value) {
        if (const uint32_t late = value & 0x3Fu; late != 0u) {
            events_.push_back({SimBus::now() + 2u, Kind::generated, static_cast<uint8_t>(late),
                               regs_.has(Cr1::reg, Cr1::udis), 0});
        }
        if ((value & Egr::tg) != 0u) {
            raise(Sr::tif);
            want(trigger_request, Dier::tde);
        }
        if ((value & Egr::bg) != 0u) {
            brake(Sr::bif);
        }
        if constexpr (wide_modes) {
            if ((value & Egr::b2g) != 0u) {
                brake(Sr::b2if);
            }
        }
    }
    void done(uint32_t value, bool update_disabled) {
        if ((value & Egr::ug) != 0u) {
            reinitialize(update_disabled);
        }
        for (uint8_t c = 0; c < 4u; ++c) {
            if ((value & (Egr::cc1g << c)) != 0u) {
                if (is_input(c)) {
                    capture(c);
                } else if (!habits_.compare_by_match) {
                    flag_channel(c);
                }
            }
        }
        if ((value & Egr::comg) != 0u) {
            commutate();
        }
    }

    static constexpr uint8_t ccr_channel(uint32_t offset) {
        if (offset >= Regs::Ccr::reg.offset && offset < Regs::Ccr::reg.offset + 16u) {
            return static_cast<uint8_t>((offset - Regs::Ccr::reg.offset) / 4u);
        }
        if constexpr (wide_modes) {
            if (offset == Regs::Ccr5::reg.offset) return 4;
            if (offset == Regs::Ccr6::reg.offset) return 5;
        }
        return 0xFF;
    }
    static constexpr bool is_mode_register(uint32_t offset) {
        if constexpr (wide_modes) {
            if (offset == Regs::Ccmr3::reg.offset) return true;
        }
        return offset == Regs::Ccmr1::reg.offset || offset == Regs::Ccmr2::reg.offset;
    }
    uint32_t channel_mode_byte(uint8_t c) const {
        uint32_t word = 0;
        if (c < 4u) {
            word = c < 2u ? regs_.get(Regs::Ccmr1::reg) : regs_.get(Regs::Ccmr2::reg);
        } else if constexpr (wide_modes) {
            word = regs_.get(Regs::Ccmr3::reg);
        }
        return word >> (8u * (c & 1u));
    }
    bool is_input(uint8_t c) const { return c < row_.capture_channels && (channel_mode_byte(c) & 3u) != 0u; }
    bool preloaded(uint8_t c) const { return (channel_mode_byte(c) & Regs::Ccmr1::oc1pe) != 0u; }
    uint32_t ccr_register(uint8_t c) const {
        if (c < 4u) {
            return regs_.get(Regs::Ccr::reg, c);
        }
        if constexpr (wide_modes) {
            return c == 4u ? regs_.get(Regs::Ccr5::reg, Regs::Ccr5::ccr5) : regs_.get(Regs::Ccr6::reg);
        }
        return 0;
    }

    /// The bits of a register that LOCK keeps as they are (43.6.20): what the
    /// description marks with level 1 and level 2 - a polarity while its
    /// channel is an output - and at level 3 OCxM and OCxPE of the outputs.
    /// LOCK itself takes one write of its register.
    uint32_t locked_bits(uint32_t offset) const {
        const uint32_t level = row_.break_unit ? regs_.get(Bdtr::reg) & Bdtr::lock : 0u;
        uint32_t m = offset == Bdtr::reg.offset && locked_ ? uint32_t{Bdtr::lock} : 0u;
        for (const Register& r : Regs::registers) {
            for (uint8_t i = 0; r.offset == offset && i < r.field_count; ++i) {
                const Lock* const l = r.fields[i].lock;
                if (l != nullptr && l->offset == Bdtr::reg.offset && (level & l->mask) != 0u) {
                    m |= r.fields[i].mask;
                }
            }
        }
        for (uint8_t c = 0; c < row_.channels; ++c) {
            if (offset == Ccer::reg.offset && is_input(c)) {
                m &= ~(0xFu << (4u * c));
            } else if (level == Bdtr::lock && offset == mode_register(c) && !is_input(c)) {
                m |= 0x0001'0078u << (8u * (c & 1u));
            }
        }
        return m;
    }
    static constexpr uint32_t mode_register(uint8_t c) {
        if constexpr (wide_modes) {
            if (c >= 4u) return Regs::Ccmr3::reg.offset;
        }
        return c < 2u ? Regs::Ccmr1::reg.offset : Regs::Ccmr2::reg.offset;
    }

    /// The enables and polarities of the breaks and MOE read back as they
    /// were for one clock after they change (43.3.18, 43.6.20's notes).
    static constexpr uint32_t late_bits = [] {
        uint32_t m = Bdtr::moe | Bdtr::bke | Bdtr::bkp;
        if constexpr (wide_modes) {
            m |= Bdtr::bk2e | Bdtr::bk2p | Bdtr::bkbid | Bdtr::bk2bid | Bdtr::bkdsrm | Bdtr::bk2dsrm;
        }
        return m;
    }();
    uint32_t bdtr_read() const {
        const uint32_t v = regs_.software_read(Bdtr::reg.offset);
        return SimBus::now() < bdtr_settles_ ? (v & ~late_bits) | (bdtr_was_ & late_bits) : v;
    }
    /// Said before BDTR changes, by software or by a break.
    void bdtr_changes() {
        bdtr_was_ = bdtr_read();
        bdtr_settles_ = SimBus::now() + 2u;   // the clock after the store still sees the old
    }
    void main_output(bool on) {
        if (regs_.has(Bdtr::reg, Bdtr::moe) != on) {
            bdtr_changes();
            regs_.set(Bdtr::reg, Bdtr::moe, on ? 1u : 0u);
        }
    }
    void raise(uint32_t flags) {
        regs_.put(Sr::reg, regs_.get(Sr::reg) | (flags & timer_v1_bits<Regs>(row_, Sr::reg.offset)));
    }

    // ---- the counter ------------------------------------------------------------------

    bool enabled() const { return regs_.has(Cr1::reg, Cr1::cen); }
    uint8_t alignment() const { return static_cast<uint8_t>(regs_.get(Cr1::reg, Cr1::cms)); }
    bool encoding() const { return row_.encoder && tim_slave_mode_is_encoder(static_cast<TimSlaveMode>(sms_)); }
    bool external() const { return sms_ == 7u || encoding() || regs_.has(Smcr::reg, Smcr::ece); }
    bool gated() const { return sms_ == 5u || sms_ == 9u; }
    bool read_only_direction() const { return alignment() != 0u || encoding(); }
    bool dithered() const {
        if constexpr (requires { Cr1::dithen; }) return regs_.has(Cr1::reg, Cr1::dithen);
        return false;
    }
    uint32_t top() const { return row_.counter_bits == 32u ? 0xFFFF'FFFFu : 0xFFFFu; }
    bool free_running() const { return enabled() && !external() && (!gated() || gate_open_) && reload() != 0u; }
    void show_direction() { regs_.set(Cr1::reg, Cr1::dir, down_ && row_.direction ? 1u : 0u); }

    /// The value with its fraction spread over the sixteen periods, eight
    /// centre-aligned (43.3.13, the dithering patterns).
    uint32_t spread(uint32_t v) const {
        if (!dithered()) {
            return row_.counter_bits == 32u ? v : v & 0xFFFFu;
        }
        const uint32_t k = alignment() == 0u ? dither_ & 15u : (dither_ & 7u) << 1u;
        const uint32_t turned = ((k & 1u) << 3u) | ((k & 2u) << 1u) | ((k & 4u) >> 1u) | (k >> 3u);
        return (v >> 4u) + (turned < (v & 15u) ? 1u : 0u);
    }
    uint32_t reload() const { return spread(arr_); }
    uint32_t threshold(uint8_t c) const { return spread(ccr_[c]); }

    void start() {
        base_ = SimBus::now() + 1u;
        phase_ = 0;
        dither_ = 0;
    }

    /// Counts up to the next one that has an effect, that one included.
    uint64_t distance() const {
        const uint64_t cnt = cnt_;
        const uint64_t arr = reload();
        const uint64_t end = uint64_t{top()} + 1u;
        const bool centred = alignment() != 0u;
        uint64_t best = 0;
        if (!down_) {
            best = cnt > arr ? end - cnt : centred ? (cnt == arr ? 1u : arr - cnt) : arr - cnt + 1u;
        } else {
            best = centred ? std::max<uint64_t>(cnt, 1u) : cnt + 1u;
        }
        for (uint8_t c = 0; c < row_.channels; ++c) {
            if (is_input(c)) {
                continue;
            }
            for (const uint64_t t : {uint64_t{threshold(c)}, uint64_t{threshold(c ^ 1u)}}) {
                if (!down_ && t > cnt) {
                    best = std::min(best, t - cnt);
                } else if (down_ && t < cnt) {
                    best = std::min(best, cnt - t);
                }
            }
        }
        return best;
    }

    /// Bring the counter to now: the clocks since base_, through the
    /// prescaler, the counts with no effect in one step.
    void catch_up() {
        const uint64_t now = SimBus::now();
        if (!gate_ || !free_running()) {
            base_ = std::max(base_, now);
            return;
        }
        while (free_running() && now > base_) {
            const uint64_t clocks = phase_ + (now - base_);
            const uint64_t each = uint64_t{prescale_} + 1u;
            const uint64_t ticks = clocks / each;
            if (ticks == 0u) {
                phase_ = static_cast<uint32_t>(clocks);
                base_ = now;
                return;
            }
            const uint64_t quiet = distance() - 1u;
            if (ticks <= quiet) {
                step_quietly(ticks);
                phase_ = static_cast<uint32_t>(clocks % each);
                base_ = now;
                return;
            }
            step_quietly(quiet);
            base_ += (quiet + 1u) * each - phase_;
            phase_ = 0;
            tick();
        }
    }
    void step_quietly(uint64_t n) {
        cnt_ = down_ ? static_cast<uint32_t>(cnt_ - n) : static_cast<uint32_t>(cnt_ + n);
    }

    /// One edge of a clock that is not the timer's own.
    void clock_edge() {
        if (!enabled() || reload() == 0u) {
            return;
        }
        if (++phase_ > prescale_) {
            phase_ = 0;
            tick();
        }
    }

    /// One count, and what it brings.
    void tick() {
        const uint32_t arr = reload();
        const bool centred = alignment() != 0u;
        bool wrapped = false;
        const bool was_down = down_;
        if (!down_) {
            if (cnt_ == arr && !centred) {
                cnt_ = 0;
                wrapped = true;
            } else if (cnt_ == arr) {   // started at the top of a centre-aligned count
                down_ = true;
                --cnt_;
            } else {
                cnt_ = (cnt_ + 1u) & top();
                if (centred && cnt_ == arr) {
                    down_ = true;
                    wrapped = true;
                }
            }
        } else {
            if (cnt_ == 0u) {
                if (centred) {
                    down_ = false;
                    cnt_ = 1;
                } else {
                    cnt_ = arr;
                    wrapped = true;
                }
            } else {
                --cnt_;
                if (centred && cnt_ == 0u) {
                    down_ = false;
                    wrapped = true;
                }
            }
        }
        show_direction();
        if (wrapped) {
            for (uint8_t c = 0; c < row_.channels; ++c) {
                // A compare value the counter never reaches: the flag comes
                // with the end of the count (43.6.5).
                if (!is_input(c) && threshold(c) > arr && (!centred || !was_down)) {
                    flag_channel(c);
                }
            }
            if (!centred || !down_) {
                ++dither_;
            }
            if (repeat_ != 0u) {
                --repeat_;
            } else {
                update_event(true, regs_.has(Cr1::reg, Cr1::udis));
            }
        }
        for (uint8_t c = 0; c < row_.channels; ++c) {
            if (!is_input(c) && threshold(c) == cnt_) {
                match(c, was_down);
            }
        }
        references(true);
    }

    /// The update event (43.3.4, 43.3.5): the shadows, and by a count the
    /// flag whatever URS says.
    void update_event(bool counted, bool disabled) {
        repeat_ = regs_.get(Regs::Rcr::reg);
        if (disabled) {
            return;
        }
        prescale_ = regs_.get(Regs::Psc::reg);
        arr_ = regs_.get(Regs::Arr::reg);
        for (uint8_t c = 0; c < row_.channels; ++c) {
            if (!is_input(c)) {
                ccr_[c] = ccr_register(c);
            }
        }
        held_low_ = {};
        fired_ = false;
        if constexpr (requires { typename Regs::Dtr2; }) {
            take_dead_time();
        }
        if (counted || !regs_.has(Cr1::reg, Cr1::urs)) {
            raise(Sr::uif);
            want(update_request, Dier::ude);
        }
        if (regs_.has(Cr2::reg, Cr2::ccds)) {
            for (uint8_t c = 0; c < row_.dma_channels; ++c) {
                want(static_cast<Request>(cc1_request + c), Dier::cc1de << c);
            }
        }
        if (regs_.has(Cr1::reg, Cr1::opm)) {
            regs_.set(Cr1::reg, Cr1::cen, 0);
        }
        if constexpr (requires { Smcr::smspe; }) {
            if (regs_.has(Smcr::reg, Smcr::smspe) && !regs_.has(Smcr::reg, Smcr::smsps)) {
                take_slave_mode();
            }
        }
        if (row_.break_unit && regs_.has(Bdtr::reg, Bdtr::aoe) && !break_active(0) && !break_active(1)) {
            main_output(true);
        }
        if (master_mode() == 2u) {
            trgo_pulse();
        }
    }

    /// UG, and the slave controller's reset: the counter and the prescaler
    /// from their start (43.6.6).
    void reinitialize(bool update_disabled) {
        phase_ = 0;
        base_ = std::max(base_, SimBus::now());
        if (alignment() != 0u) {
            down_ = false;
        }
        update_event(false, update_disabled);
        if (enabled() || !habits_.stopped_count_stays) {
            cnt_ = down_ && !encoding() ? reload() : 0u;
        }
        dither_ = 0;
        show_direction();
        if (master_mode() == 0u) {
            trgo_pulse();
        }
        for (uint8_t c = 0; c < row_.channels; ++c) {
            if (!is_input(c) && threshold(c) == cnt_ && enabled()) {
                match(c, down_);
            }
        }
        references();
    }

    // ---- compare ----------------------------------------------------------------------

    void flag_channel(uint8_t c) {
        if (c < 4u) {
            raise(Sr::cc1if << c);
            if (c < row_.dma_channels && !regs_.has(Cr2::reg, Cr2::ccds)) {
                want(static_cast<Request>(cc1_request + c), Dier::cc1de << c);
            }
            if (c == 0u && master_mode() == 3u) {
                trgo_pulse();
            }
        } else {
            raise(0x1'0000u << (c - 4u));
        }
    }

    void match(uint8_t c, bool going_down) {
        const uint8_t cms = alignment();
        if (cms == 0u || c >= 4u || (going_down ? (cms & 1u) != 0u : (cms & 2u) != 0u)) {
            flag_channel(c);
        }
        switch (mode_[c]) {
            case 1: ref_[c] = true; break;
            case 2: ref_[c] = false; break;
            case 3: ref_[c] = !ref_[c]; break;
            case 10:
                if constexpr (v2) {
                    using Ecr = typename Regs::Ecr;
                    if (c < 4u) {
                        const uint64_t width = uint64_t{regs_.get(Ecr::reg, Ecr::pw)}
                                               << regs_.get(Ecr::reg, Ecr::pwprsc);
                        pulse_until_[c] = width == 0u ? 0u : SimBus::now() + width;
                    }
                }
                break;
            default: break;
        }
    }

    /// PWM mode 1 of channel c against the compare value given (43.3.12).
    bool below(uint32_t compare) const { return down_ ? cnt_ <= compare : cnt_ < compare; }

    /// Each mode of 43.6.8 beside its sentence there: what the combined and
    /// the asymmetric ones do with the partner's reference is references()'s.
    bool plain_reference(uint8_t c) const {
        switch (mode_[c]) {
            case 4: return false;
            case 5: return true;
            case 6:
            case 12:
            case 14: return below(threshold(c));
            case 7:
            case 13:
            case 15: return !below(threshold(c));
            // Active counting up, inactive counting down, "until a trigger
            // event is detected", then the comparison of PWM mode 1; and
            // the opposite.
            case 8: return fired_ ? below(threshold(c)) : !down_;
            case 9: return fired_ ? !below(threshold(c)) : down_;
            case 10: return c < 4u && pulse_until_[c] != 0u;
            case 11: return down_;
            default: return ref_[c];
        }
    }

    /// OCxREF of every output channel as the counter stands (43.6.8), then
    /// what hangs on them. `counted` is said by a count, the last one of a
    /// single pulse too, which has just stopped the counter.
    void references(bool counted = false) {
        if (habits_.outputs_wait && !counted && !enabled()) {
            outputs();
            publish();
            return;
        }
        std::array<bool, 6> plain{};
        for (uint8_t c = 0; c < row_.channels; ++c) {
            plain[c] = plain_reference(c) && !held_low_[c];
        }
        for (uint8_t c = 0; c < row_.channels; ++c) {
            if (is_input(c)) {
                ref_[c] = false;
                continue;
            }
            bool level = plain[c];
            const uint8_t partner = c ^ 1u;
            if (partner < row_.channels) {
                if (mode_[c] == 12u) level = level || plain[partner];
                if (mode_[c] == 13u) level = level && plain[partner];
                // "outputs tim_oc1ref when the counter is counting up,
                // tim_oc2ref when it is counting down"
                if (mode_[c] >= 14u && down_) level = plain[partner];
            }
            if (mode_[c] > 3u) {
                ref_[c] = level;
            } else if (held_low_[c]) {
                ref_[c] = false;
            }
        }
        shown_ = ref_;
        if constexpr (wide_modes) {
            if (row_.channels >= 5u) {
                const uint32_t group = regs_.get(Regs::Ccr5::reg) >> Regs::Ccr5::gc5c1.pos;
                for (uint8_t c = 0; c < 3u; ++c) {
                    if (((group >> c) & 1u) != 0u) {
                        shown_[c] = shown_[c] && ref_[4];
                    }
                }
            }
        }
        outputs();
        publish();
    }

    /// CCxE, CCxNE, OCxM as they are in force: at once, or at the commutation
    /// event with CCPC set (43.6.2). The polarities are not preloaded.
    void take_controls() {
        ccer_ = regs_.get(Ccer::reg);
        for (uint8_t c = 0; c < row_.channels; ++c) {
            const uint32_t byte = channel_mode_byte(c);
            uint32_t m = is_input(c) ? 0u : Regs::Ccmr1::oc1m.in(byte);
            if constexpr (wide_modes) {
                m |= is_input(c) ? 0u : Regs::Ccmr1::oc1m_3.in(byte) << 3u;
            }
            mode_[c] = static_cast<uint8_t>(m);
        }
    }
    void commutate() {
        take_controls();
        raise(Sr::comif);
        want(com_request, Dier::comde);
        references();
    }

    // ---- the output stage (43.3.17, 43.6.11's table) ------------------------------------

    void take_dead_time() {
        const uint32_t rising = regs_.get(Bdtr::reg, Bdtr::dtg);
        uint32_t falling = rising;
        if constexpr (requires { typename Regs::Dtr2; }) {
            if (regs_.has(Regs::Dtr2::reg, Regs::Dtr2::dtae)) {
                falling = regs_.get(Regs::Dtr2::reg, Regs::Dtr2::dtgf);
            }
        }
        const uint32_t division = 1u << regs_.get(Cr1::reg, Cr1::ckd);
        dtg_ = {dead_clocks(rising) * division, dead_clocks(falling) * division};
    }
    /// DTG's four ranges (43.6.20).
    static constexpr uint32_t dead_clocks(uint32_t dtg) {
        if (dtg < 0x80u) return dtg;
        if (dtg < 0xC0u) return (64u + (dtg & 0x3Fu)) * 2u;
        if (dtg < 0xE0u) return (32u + (dtg & 0x1Fu)) * 8u;
        return (32u + (dtg & 0x1Fu)) * 16u;
    }

    void outputs() {
        const uint64_t now = SimBus::now();
        const uint32_t polarity = regs_.get(Ccer::reg);
        const bool moe = !row_.break_unit || regs_.has(Bdtr::reg, Bdtr::moe);
        const bool ossi = regs_.has(Bdtr::reg, Bdtr::ossi);
        const bool ossr = regs_.has(Bdtr::reg, Bdtr::ossr);
        if (moe) {
            second_alone_ = false;
            idle_ = false;
            idle_shown_ = false;
            idle_due_ = SimBus::never;
        } else {
            // First the inactive levels, and after a dead time the idle ones;
            // not after the second break, which "can only disable" (43.3.18).
            if (!idle_) {
                idle_ = true;
                idle_due_ = second_alone_ ? SimBus::never : now + std::max(dtg_[0], dtg_[1]);
            }
            if (idle_due_ <= now) {
                idle_shown_ = true;
                idle_due_ = SimBus::never;
            }
        }
        const uint32_t cr2 = regs_.get(Cr2::reg);
        for (uint8_t c = 0; c < std::min<uint8_t>(row_.channels, 4u); ++c) {
            const bool e = (ccer_ & (Ccer::cc1e << (4u * c))) != 0u && !is_input(c);
            const bool ne = c < row_.complementary_channels && (ccer_ & (Ccer::cc1ne << (4u * c))) != 0u;
            const bool p = (polarity & (Ccer::cc1p << (4u * c))) != 0u;
            const bool np = (polarity & (Ccer::cc1np << (4u * c))) != 0u;
            Stage& s = stage_[c];
            bool drive = e;
            bool level = shown_[c] != p;
            bool drive_n = ne;
            bool level_n = shown_[c] != np;
            if (!moe) {
                s = Stage{};
                const bool holds = ossi && (e || ne);
                drive = drive_n = holds;
                level = idle_shown_ ? (cr2 & (Cr2::ois1 << (2u * c))) != 0u : p;
                level_n = idle_shown_ ? (cr2 & (Cr2::ois1n << (2u * c))) != 0u : np;
            } else if (e && ne) {
                const uint8_t want_side = shown_[c] ? 1u : 2u;
                if (s.wanted != want_side) {
                    s.wanted = want_side;
                    s.side = 0;
                    s.due = now + (want_side == 1u ? dtg_[0] : dtg_[1]);
                }
                if (s.due <= now) {
                    s.side = s.wanted;
                    s.due = SimBus::never;
                }
                level = (s.side == 1u) != p;
                level_n = (s.side == 2u) != np;
            } else {
                s = Stage{};
                if (row_.break_unit && ossr && (e || ne)) {
                    if (!e) level = p;
                    if (!ne) level_n = np;
                    drive = drive_n = true;
                }
            }
            drive_n = drive_n && c < row_.complementary_channels;
            const bool before = ch[c].level;
            SimPads::update(ch[c], drive, drive && level);
            if (drive_n || chn[c].drives) {
                SimPads::update(chn[c], drive_n, drive_n && level_n);
            }
            if (c == 0u && before != ch[0].level) {
                for (const Link& l : slaves_) {
                    if (l.channel1) {
                        l.slave->internal_trigger(l.k, ch[0].level);
                    }
                }
            }
        }
    }

    // ---- break (43.3.18) ------------------------------------------------------------------

    bool break_active(uint8_t which) const {
        const bool level = in_[break_input + which].level;
        if (!row_.break_unit) {
            return false;
        }
        if (which == 0u) {
            return regs_.has(Bdtr::reg, Bdtr::bke) && level == regs_.has(Bdtr::reg, Bdtr::bkp);
        }
        if constexpr (wide_modes) {
            return row_.break2 && regs_.has(Bdtr::reg, Bdtr::bk2e) && level == regs_.has(Bdtr::reg, Bdtr::bk2p);
        }
        return false;
    }
    void brake(uint32_t flag) {
        raise(flag);
        if (flag != Sr::bif && regs_.has(Bdtr::reg, Bdtr::moe)) {
            second_alone_ = true;
        } else if (flag == Sr::bif && second_alone_) {
            second_alone_ = idle_ = false;   // the first one leads on to the idle levels
        }
        main_output(false);
        references();
    }
    void check_breaks() {
        if (break_active(0)) {
            brake(Sr::bif);
        }
        if constexpr (wide_modes) {
            if (break_active(1)) {
                brake(Sr::b2if);
            }
        }
    }

    // ---- the inputs (43.3.8, 43.3.9) ---------------------------------------------------------

    uint8_t selected(uint8_t c) const {
        if constexpr (wide_modes) {
            return row_.input_select ? static_cast<uint8_t>((regs_.get(Regs::Tisel::reg) >> (8u * c)) & 15u) : uint8_t{0};
        }
        return 0;
    }
    /// The level on input c: its pad's, or another timer's channel.
    bool input_level(uint8_t c) const {
        const uint8_t code = selected(c);
        return code == 0u ? ch[c].seen : code < 16u && source_[c][code];
    }

    /// Every input looked at again, after a pad, a multiplexer or a
    /// polarity moved.
    void pads_moved() {
        if (!gate_) {
            return;
        }
        for (uint8_t c = 0; c < row_.capture_channels; ++c) {
            bool level = input_level(c);
            if (c == 0u && regs_.has(Cr2::reg, Cr2::ti1s)) {
                level = level != input_level(1);
                level = row_.capture_channels > 2u ? level != input_level(2) : level;
            }
            condition(c, level, filter_code(c));
        }
        if (row_.external_trigger) {
            condition(etr_input, etr.seen, static_cast<uint8_t>(regs_.get(Smcr::reg, Smcr::etf)));
        }
        if (row_.break_unit) {
            bool level = bkin[0].seen;
            if constexpr (wide_modes) {
                using Af1 = typename Regs::Af1;
                level = regs_.has(Af1::reg, Af1::bkine) ? level != regs_.has(Af1::reg, Af1::bkinp)
                                                        : !regs_.has(Bdtr::reg, Bdtr::bkp);
                condition(break_input, level, static_cast<uint8_t>(regs_.get(Bdtr::reg, Bdtr::bkf)));
                if (row_.break2) {
                    condition(break_input + 1u, bkin[1].seen, static_cast<uint8_t>(regs_.get(Bdtr::reg, Bdtr::bk2f)));
                }
            } else {
                condition(break_input, level, 0);
            }
        }
        for (const Watch& w : watchers_) {
            // What another timer's channel shows is its pad's level.
            const bool level = ch[w.from].seen || (ch[w.from].pads.empty() && ch[w.from].level);
            if (w.reader->source_[w.to][w.code] != level) {
                w.reader->source_[w.to][w.code] = level;
                w.reader->pads_moved();
            }
        }
    }
    uint8_t filter_code(uint8_t c) const {
        return is_input(c) ? static_cast<uint8_t>((channel_mode_byte(c) >> 4u) & 15u) : uint8_t{0};
    }

    /// One input through its resynchronization and filter: the level after
    /// it moves once the raw one has stood for the filter's samples.
    void condition(uint8_t which, bool level, uint8_t filter) {
        Input& i = in_[which];
        if (i.raw == level) {
            return;
        }
        i.raw = level;
        ++i.serial;
        if (i.level == level) {
            return;   // back before the filter agreed
        }
        const uint32_t division = 1u << regs_.get(Cr1::reg, Cr1::ckd);
        struct Sampling {
            uint32_t every;
            uint32_t times;
        };
        Sampling s{0, 0};
        if (filter != 0u) {
            if (filter < 4u) {
                s = {1u, 1u << filter};
            } else if (filter < 10u) {
                s = {division * (filter < 6u ? 2u : filter < 8u ? 4u : 8u), (filter & 1u) != 0u ? 8u : 6u};
            } else {
                const uint32_t k = (filter - 10u) % 3u;
                s = {division * (filter < 13u ? 16u : 32u), k == 0u ? 5u : k == 1u ? 6u : 8u};
            }
        }
        const uint64_t now = SimBus::now();
        const uint64_t first = s.every == 0u ? now : (now / s.every + 1u) * s.every;
        const uint64_t at = first + (s.times == 0u ? 0u : uint64_t{s.times - 1u} * s.every) + (which >= break_input ? 1u : 2u);
        events_.push_back({at, Kind::input, which, level, i.serial});
    }

    void happen(const Event& e) {
        switch (e.kind) {
            case Kind::input: {
                Input& i = in_[e.which];
                if (i.serial == e.serial) {
                    i.level = e.level;
                    i.moved = SimBus::now();
                    input_moved(e.which);
                }
                break;
            }
            case Kind::trigger: trigger(e.level); break;
            case Kind::generated: done(e.which, e.level); break;
            case Kind::trgo_falls:
                publish_level(false);
                publish();
                break;
        }
    }

    bool inverted(uint8_t c) const {
        const uint32_t bits = regs_.get(Ccer::reg) >> (4u * c);
        return (bits & (Ccer::cc1p | Ccer::cc1np)) == Ccer::cc1p;
    }
    /// TIxFPx, a level.
    bool conditioned(uint8_t c) const { return in_[c].level != inverted(c); }

    /// Whether this edge of a direct or indirect input is the one channel
    /// `c` captures.
    bool edge_of(uint8_t c, bool rose) const {
        const uint32_t bits = (regs_.get(Ccer::reg) >> (4u * c)) & (Ccer::cc1p | Ccer::cc1np);
        return bits == 0u ? rose : bits == Ccer::cc1p ? !rose : bits == (Ccer::cc1p | Ccer::cc1np);
    }

    void input_moved(uint8_t which) {
        const bool rose = in_[which].level;
        if (which >= break_input) {
            check_breaks();
            return;
        }
        if (which == etr_input) {
            etr_moved();
            return;
        }
        // Direct for its own channel, indirect for the other of the pair.
        if ((channel_mode_byte(which) & 3u) == 1u && edge_of(which, rose)) {
            captured_edge(which);
        }
        const uint8_t partner = which ^ 1u;
        if (partner < row_.capture_channels && (channel_mode_byte(partner) & 3u) == 2u && edge_of(partner, rose)) {
            captured_edge(partner);
        }
        const uint8_t ts = trigger_code();
        if (which == 0u && ts == 4u) {
            feed_trigger(true);
            feed_trigger(false, 2);
        } else if ((which == 0u && ts == 5u) || (which == 1u && ts == 6u)) {
            feed_trigger(conditioned(which));
        }
        if (which < 2u && encoding()) {
            encode(which, conditioned(which));
        }
    }

    void etr_moved() {
        const bool level = in_[etr_input].level != regs_.has(Smcr::reg, Smcr::etp);
        const uint32_t divide = 1u << regs_.get(Smcr::reg, Smcr::etps);
        bool out = level;
        if (divide != 1u) {
            if (!level) {
                return;
            }
            out = ++etr_divided_ % divide == 0u;
            if (!out) {
                return;
            }
        }
        etrf_ = out;
        if constexpr (v2) {
            // At rest in the index's state.
            if (out && enabled() && encoding() && tim_slave_mode_is_quadrature(static_cast<TimSlaveMode>(sms_)) &&
                (conditioned(0) ? 2u : 0u) + (conditioned(1) ? 1u : 0u) == regs_.get(Regs::Ecr::reg, Regs::Ecr::ipos)) {
                if (down_) {
                    index_kept_ = true;
                } else {
                    take_index();
                }
            }
        }
        if (out && regs_.has(Smcr::reg, Smcr::ece) && !encoding()) {
            clock_edge();
        }
        if (trigger_code() == 7u) {
            feed_trigger(out);
            if (divide != 1u) {
                feed_trigger(false, 2);
            }
        }
        const bool clears = [this] {
            if constexpr (wide_modes) return regs_.has(Smcr::reg, Smcr::occs);
            return true;
        }();
        if (row_.ocref_clear && clears && out) {
            for (uint8_t c = 0; c < row_.channels; ++c) {
                if (!is_input(c) && (channel_mode_byte(c) & Regs::Ccmr1::oc1ce) != 0u) {
                    held_low_[c] = true;
                }
            }
            references();
        }
    }

    void captured_edge(uint8_t c) {
        if ((regs_.get(Ccer::reg) & (Ccer::cc1e << (4u * c))) == 0u) {
            divided_[c] = 0;
            return;
        }
        const uint8_t every = static_cast<uint8_t>(1u << ((channel_mode_byte(c) >> 2u) & 3u));
        if (++divided_[c] >= every) {
            divided_[c] = 0;
            capture(c);
        }
    }
    void capture(uint8_t c) {
        if ((regs_.get(Sr::reg) & (Sr::cc1if << c)) != 0u) {
            raise(Sr::cc1of << c);
        }
        regs_.put(Regs::Ccr::reg, dithered() ? cnt_ << 4u : cnt_, c);
        flag_channel(c);
    }

    // ---- the slave controller (43.6.3, 43.3.30) ---------------------------------------------

    uint8_t trigger_code() const {
        if (!row_.slave) {
            return 0xFF;
        }
        uint32_t ts = regs_.get(Smcr::reg, Smcr::ts);
        if constexpr (wide_modes) {
            ts |= regs_.get(Smcr::reg, Smcr::ts_3) << 3u;
        }
        return static_cast<uint8_t>(ts);
    }
    uint8_t slave_mode() const {
        uint32_t m = regs_.get(Smcr::reg, Smcr::sms);
        if constexpr (wide_modes) {
            m |= regs_.get(Smcr::reg, Smcr::sms_3) << 3u;
        }
        return static_cast<uint8_t>(m);
    }
    void take_slave_mode() {
        sms_ = slave_mode();
        gate_open_ = gated() && trgi_;
    }
    void slave_changed() {
        const bool was_external = external();
        bool waits = false;
        if constexpr (requires { Smcr::smspe; }) {
            waits = regs_.has(Smcr::reg, Smcr::smspe) && enabled();
        }
        const uint8_t code = trigger_code();
        // The description freezes TS by SMS as written; a preloaded mode is
        // still in force after a 0 was written over it.
        if (code != trigger_held_ && sms_ != 0u) {
            regs_.breach("TS changed with a slave mode in force");
        }
        trigger_held_ = code;
        if (regs_.get(Smcr::reg, Smcr::etps) == 0u) {
            etrf_ = row_.external_trigger && in_[etr_input].level != regs_.has(Smcr::reg, Smcr::etp);
        }
        trgi_ = code == 5u ? conditioned(0) : code == 6u ? conditioned(1) : code == 7u ? etrf_ : internal_level(code);
        std::erase_if(events_, [](const Event& e) { return e.kind == Kind::trigger; });
        if (!waits) {
            take_slave_mode();
        }
        if (was_external && !external()) {
            base_ = SimBus::now();
        }
        pads_moved();
    }
    bool internal_level(uint8_t code) const {
        const uint8_t k = tim_itr_index(static_cast<TimTrigger>(code));
        return k < 16u && itr_[k];
    }
    void internal_trigger(uint8_t k, bool level) {
        if (itr_[k] == level) {
            return;
        }
        itr_[k] = level;
        if (gate_ && tim_itr_index(static_cast<TimTrigger>(trigger_code())) == k) {
            feed_trigger(level);
        }
    }
    void feed_trigger(bool level, uint32_t after = 1) {
        events_.push_back({SimBus::now() + after, Kind::trigger, 0, level, 0});
    }

    void trigger(bool level) {
        const bool rose = level && !trgi_;
        const bool moved = level != trgi_;
        trgi_ = level;
        if (!moved) {
            return;
        }
        const uint8_t code = trigger_code();
        if (rose && (code == 4u || tim_itr_index(static_cast<TimTrigger>(code)) < 16u)) {
            for (uint8_t c = 0; c < row_.capture_channels; ++c) {
                if ((channel_mode_byte(c) & 3u) == 3u) {
                    captured_edge(c);   // TRC
                }
            }
        }
        if (rose && regs_.has(Cr2::reg, Cr2::ccus) && row_.break_unit) {
            commutate();
        }
        if (sms_ == 0u || encoding()) {
            return;
        }
        if (rose || gated()) {
            raise(Sr::tif);
            want(trigger_request, Dier::tde);
        }
        if (gated()) {
            gate_open_ = level;
            base_ = SimBus::now();
            if (!rose && sms_ == 9u) {
                reinitialize(regs_.has(Cr1::reg, Cr1::udis));   // "stops and is reset as soon as the trigger becomes low"
            }
            publish();
            return;
        }
        if (!rose) {
            return;
        }
        if (sms_ == 4u || sms_ == 8u) {
            reinitialize(regs_.has(Cr1::reg, Cr1::udis));
        }
        if (sms_ == 6u || sms_ == 8u) {
            fired_ = sms_ == 8u;   // the retriggerable pulse asks for this mode (43.3.23)
            if (!enabled()) {
                regs_.set(Cr1::reg, Cr1::cen, 1);
                start();
            }
            references();
        }
        if (sms_ == 7u) {
            clock_edge();
        }
    }

    // ---- TRGO -------------------------------------------------------------------------------

    uint8_t master_mode() const {
        if (!row_.master) {
            return 0xFF;
        }
        uint32_t m = regs_.get(Cr2::reg, Cr2::mms);
        if constexpr (requires { Cr2::mms_3; }) {
            m |= regs_.get(Cr2::reg, Cr2::mms_3) << 3u;
        }
        return static_cast<uint8_t>(m);
    }
    /// The modes that are a level: the enable and the references.
    void publish() {
        const uint8_t m = master_mode();
        if (m == 1u) {
            publish_level(enabled() && (!gated() || gate_open_));
        } else if (m >= 4u && m <= 7u) {
            publish_level(shown_[m - 4u]);
        }
    }
    void publish_level(bool level) {
        if (trgo_ == level) {
            return;
        }
        trgo_ = level;
        for (const Link& l : slaves_) {
            if (!l.channel1) {
                l.slave->internal_trigger(l.k, level);
            }
        }
    }
    void trgo_pulse() {
        publish_level(true);
        events_.push_back({SimBus::now() + 1u, Kind::trgo_falls, 0, false, 0});
    }

    // ---- the encoder (43.3.25, 43.3.26) --------------------------------------------------------

    /// An edge of input `which`: the count of tables 466 and 467, then the
    /// index.
    void encode(uint8_t which, bool rose) {
        const bool a = conditioned(0);
        const bool b = conditioned(1);
        const bool other = which == 0u ? b : a;
        const bool quadrature = tim_slave_mode_is_quadrature(static_cast<TimSlaveMode>(sms_));
        if (quadrature && in_[which ^ 1u].moved == SimBus::now()) {
            if constexpr (v2) {
                raise(Sr::terrf);
            }
        }
        // Table 466: TI1 rising counts up with TI2 low, TI2 rising with TI1
        // high; falling, the opposite.
        bool up = which == 0u ? rose != b : rose == a;
        bool counts = false;
        switch (sms_) {
            case 1: counts = which == 0u; break;
            case 2: counts = which == 1u; break;
            case 3: counts = true; break;
            case 10: counts = which == 1u; up = a; break;
            case 11: counts = which == 1u && rose; up = a; break;
            // Table 467: only while the other line stands at its idle level,
            // which the polarities make high; TI2 counts up, TI1 down.
            case 12: counts = other; up = which == 1u; break;
            case 13: counts = other && !rose; up = which == 1u; break;
            case 14: counts = which == 0u && b; break;
            case 15: counts = which == 1u && a; break;
            default: break;
        }
        if (!enabled()) {
            return;
        }
        // "The DIR bit is calculated at each transition on any input",
        // whatever the counter is counting on.
        if ((counts || quadrature) && up == down_) {
            down_ = !up;
            show_direction();
            if constexpr (v2) {
                raise(Sr::dirf);
            }
        }
        if (counts) {
            // From ARR to 0 with no index is an error, told at the step
            // from 0 to 1 unless an index came in between.
            if (up && cnt_ == 0u && unindexed_ && index_enabled()) {
                if constexpr (v2) {
                    raise(Sr::ierrf);
                }
            }
            const bool at_end = cnt_ == reload();
            clock_edge();
            unindexed_ = up && at_end && cnt_ == 0u;
            if (master_mode() == 8u) {
                trgo_pulse();
            }
        }
        // Where the index looks: at the AB state IPOS names in the
        // quadrature modes, at the clock's level in the others.
        if constexpr (v2) {
            const uint32_t position = regs_.get(Regs::Ecr::reg, Regs::Ecr::ipos);
            bool there = false;
            bool was_there = false;
            if (quadrature) {
                const uint32_t state = (a ? 2u : 0u) + (b ? 1u : 0u);
                there = state == position;
                was_there = (state ^ (which == 0u ? 2u : 1u)) == position;
            } else if (sms_ < 12u ? which == 1u : other) {
                there = rose == ((position & 1u) != 0u);
                was_there = !there;
            }
            // "Counter set to 0 when encoder state is 11, when up-counting",
            // "set to TIMx_ARR when exiting the 11 state, when down-counting".
            if (up ? etrf_ && there && !was_there : (etrf_ || index_kept_) && was_there && !there) {
                take_index();
            }
            index_kept_ = index_kept_ && there;
        }
    }
    bool index_enabled() const {
        if constexpr (v2) {
            return regs_.has(Regs::Ecr::reg, Regs::Ecr::ie);
        }
        return false;
    }
    void take_index() {
        if constexpr (v2) {
            using Ecr = typename Regs::Ecr;
            const uint32_t direction = regs_.get(Ecr::reg, Ecr::idir);
            const uint32_t blank = regs_.get(Ecr::reg, Ecr::iblk);
            const bool first_only = regs_.has(Ecr::reg, Ecr::fidx);
            if (!index_enabled() || (direction == 1u && down_) || (direction == 2u && !down_) ||
                (blank != 0u && conditioned(static_cast<uint8_t>(1u + blank))) || (first_only && indexed_)) {
                return;
            }
            indexed_ = first_only;
            unindexed_ = false;
            raise(Sr::idxf);
            cnt_ = down_ ? reload() : 0u;
            if (regs_.has(Smcr::reg, Smcr::smspe) && regs_.has(Smcr::reg, Smcr::smsps)) {
                take_slave_mode();
            }
            references();
        }
    }

    // ---- DMA (43.6.4, 43.6.29, 43.6.30) ---------------------------------------------------------

    void want(Request r, uint32_t enable) {
        if ((regs_.get(Dier::reg) & enable) == 0u) {
            return;
        }
        pending_[r] = true;
    }
    void forget_requests() {
        const uint32_t dier = regs_.get(Dier::reg);
        for (uint8_t c = 0; c < 4u; ++c) {
            pending_[cc1_request + c] = pending_[cc1_request + c] && (dier & (Dier::cc1de << c)) != 0u;
        }
        pending_[update_request] = pending_[update_request] && (dier & Dier::ude) != 0u;
        pending_[trigger_request] = pending_[trigger_request] && (dier & Dier::tde) != 0u;
        pending_[com_request] = pending_[com_request] && (dier & Dier::comde) != 0u;
    }
    /// The register the burst engine stands at.
    uint32_t burst_offset() const {
        return 4u * (regs_.get(Regs::Dcr::reg, Regs::Dcr::dba) + burst_at_);
    }
    uint32_t burst(uint32_t value, bool writing) {
        if (burst_left_ == 0u) {
            burst_left_ = regs_.get(Regs::Dcr::reg, Regs::Dcr::dbl) + 1u;
        }
        const uint32_t to = burst_offset();
        uint32_t given = 0;
        if (writing) {
            write_register(to, value);
        } else {
            given = read_register(to);
        }
        ++burst_at_;
        if (--burst_left_ == 0u) {
            burst_at_ = 0;
        }
        return given;
    }

    SimRegisters regs_;
    TimerV1Features row_{};
    SimTimerHabits habits_{};
    uint32_t cr1_beyond_ = 0;    ///< CR1's bits the description has not got, as they stand
    bool gate_ = false;

    // the counter
    uint32_t cnt_ = 0;
    bool down_ = false;
    uint32_t prescale_ = 0;      ///< PSC in force
    uint32_t phase_ = 0;         ///< clocks the prescaler has counted at base_
    uint64_t base_ = 0;          ///< up to where the clocks are counted
    uint32_t arr_ = 0;           ///< ARR in force, its fraction with it
    uint32_t repeat_ = 0;
    uint32_t dither_ = 0;        ///< which of the sixteen periods

    // the channels
    std::array<uint32_t, 6> ccr_{};
    std::array<uint8_t, 6> mode_{};
    std::array<bool, 6> ref_{};
    std::array<bool, 6> shown_{};      ///< the references as the output stage has them
    std::array<bool, 6> held_low_{};   ///< by OCREF_CLR, to the next update
    std::array<uint64_t, 4> pulse_until_{};
    std::array<uint8_t, 4> divided_{};
    uint32_t ccer_ = 0;
    bool fired_ = false;

    // the output stage
    std::array<Stage, 4> stage_{};
    std::array<uint32_t, 2> dtg_{};
    bool idle_ = true;
    bool idle_shown_ = true;     ///< the idle levels, no longer the inactive ones
    uint64_t idle_due_ = SimBus::never;
    bool second_alone_ = false;  ///< switched off by the second break and nothing else
    bool locked_ = false;        ///< BDTR was written since the reset
    uint32_t bdtr_was_ = 0;      ///< what its late bits still read,
    uint64_t bdtr_settles_ = 0;  ///< up to this clock

    // the inputs and the slave controller
    std::array<Input, 7> in_{};
    std::array<std::array<bool, 16>, 4> source_{};
    std::array<bool, 16> itr_{};
    uint32_t etr_divided_ = 0;
    bool etrf_ = false;
    uint8_t sms_ = 0;            ///< SMS in force
    uint8_t trigger_held_ = 0;   ///< TS as it was last written
    bool trgi_ = false;
    bool gate_open_ = false;
    bool indexed_ = false;       ///< the first index has come, with FIDX set
    bool unindexed_ = false;     ///< from ARR to 0 with no index
    bool index_kept_ = false;    ///< one came in its state, counting down: taken at the step out

    // what goes out
    bool trgo_ = false;
    std::vector<Link> slaves_{};
    std::vector<Watch> watchers_{};
    std::vector<Event> events_{};
    std::array<bool, requests> pending_{};
    uint32_t burst_left_ = 0;
    uint32_t burst_at_ = 0;
};

// =============================================================================
// The chip around it
// =============================================================================

/**
 * A chip of timers of one version. The instances carry the numbers the
 * families give them, with the sizes the version comes in:
 *
 *   1, 8  the advanced timers     2  four channels, 32 bits
 *   3     four channels, 16 bits  6  basic: a counter and TRGO
 *   12    two channels, a slave   14 one channel
 *   15    two channels, one complementary, a break (not on version 1)
 *
 * and these links: internal trigger k of timers 1, 2, 3, 8, 12 and 15 is the
 * k-th of 1, 2, 3, 8 (none of itself), and k = 4, where the version has five,
 * is channel 1 of timer 14.
 *
 * With `ch32`, a chip of WCH's: timers 1, 2, 3, 6 and 8 of version 1, every
 * counter 16 bits, a capture at one edge only, and the habits.
 */
template <typename R, bool ch32 = false>
struct SimTimers : SimChip {
    using Regs = R;
    using PinPull = SimPull;

    static constexpr bool version1 = !requires { typename R::Ccmr3; };
    static constexpr bool version2 = requires { typename R::Ecr; };
    static constexpr bool ocref_clear_in_combined_modes = true;
    static_assert(!ch32 || version1);

    /// The habits of the CH32 (bit 13 of CR1 is the CH32X035's).
    static constexpr SimTimerHabits habits =
        ch32 ? SimTimerHabits{.outputs_wait = true, .stopped_count_stays = true, .compare_by_match = true,
                              .cr1_kept = 1u << 13}
             : SimTimerHabits{};

    static constexpr std::array<uint8_t, 8> instances{1, 2, 3, 6, 8, 12, 14, 15};

    static constexpr TimerV1Features features(uint8_t n) {
        constexpr TimerV1Features one{.channels = 1, .capture_channels = 1, .input_select = !version1,
                                      .clock_division = true};
        constexpr TimerV1Features general{
            .channels = 4, .capture_channels = 4, .dma_channels = 4, .slave = true, .master = true,
            .direction = true, .encoder = true, .external_trigger = true, .input_select = !version1,
            .input_xor = true, .clock_division = true, .dma = true, .dma_burst = true, .burst_source = version2,
            .index_blanking = version2, .ocref_clear = true, .ocref_select = !version1, .one_edge_captures = ch32};
        TimerV1Features f{};
        switch (n) {
            case 1:
            case 8:
                f = general;
                f.channels = version1 ? 4 : 6;
                f.complementary_channels = version2 ? 4 : 3;
                f.repetition_bits = version1 ? 8 : 16;
                f.break_unit = true;
                f.break2 = f.trgo2 = !version1;
                f.falling_dead_time = version2;
                return f;
            case 2: f = general; f.counter_bits = ch32 ? 16 : 32; return f;
            case 3: return general;
            case 6: f.master = f.dma = true; return f;
            case 12:
                if (ch32) {
                    return timer_v1_absent;
                }
                f = one;
                f.channels = f.capture_channels = 2;
                f.slave = true;
                return f;
            case 14: return ch32 ? timer_v1_absent : one;
            case 15:
                if (version1) {
                    return timer_v1_absent;
                }
                f = one;
                f.channels = f.capture_channels = 2;
                f.complementary_channels = 1;
                f.dma_channels = 1;
                f.repetition_bits = 8;
                f.slave = f.master = f.break_unit = f.dma = f.dma_burst = true;
                f.falling_dead_time = f.burst_source = version2;
                f.input_xor = true;
                return f;
            default: return timer_v1_absent;
        }
    }

    template <uint8_t n>
    static SimTimerV1<R>& model() {
        static SimTimerV1<R> timer("TIM" + std::to_string(n));
        return timer;
    }
    template <uint8_t n>
    static typename R::template Block<SimWord>& regs() {
        return model<n>().block;
    }

    /// The advanced timers have four lines, 6 and 14 share one.
    template <uint8_t n>
    static constexpr uint8_t irq(TimerV1Line line) {
        if (n == 1u || n == 8u) {
            return static_cast<uint8_t>((n == 1u ? 40u : 50u) + static_cast<uint8_t>(line));
        }
        return n == 6u || n == 14u ? 60u : 60u + n;
    }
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

    /// The timer whose TRGO is internal trigger k of timer n, 0 for none.
    static constexpr uint8_t master_of(uint8_t n, uint8_t k) {
        constexpr std::array<uint8_t, 5> masters{1, 2, 3, 8, 14};
        if (!features(n).slave || k >= (version1 ? 4u : 5u) || masters[k] == n) {
            return 0;
        }
        return masters[k];
    }
    static constexpr bool internal_trigger(uint8_t n, uint8_t k) { return master_of(n, k) != 0u; }

    template <uint8_t n>
    static constexpr uint8_t dma_request(typename SimTimerV1<R>::Request r) {
        return static_cast<uint8_t>(8u * n + r);
    }

    /// The machine at time zero: every timer on its bus, linked, its lines
    /// and requests wired. The pads are the test's to route.
    static void reset(const SimPace& pace = {}, const SimDmaPace& dma = {}) {
        SimChip::reset(pace, dma);
        each([]<uint8_t n>() {
            SimTimerV1<R>& m = model<n>();
            m.power_on(features(n), habits);
            SimBus::attach(m, &m.block, sizeof m.block);
            wire<n, TimerV1Line::update>();
            if (irq<n>(TimerV1Line::update) != irq<n>(TimerV1Line::compare)) {
                wire<n, TimerV1Line::compare>();
                wire<n, TimerV1Line::trigger>();
                wire<n, TimerV1Line::break_>();
            }
            [&m]<size_t... r>(std::index_sequence<r...>) {
                (request<n, static_cast<typename SimTimerV1<R>::Request>(r)>(m), ...);
            }(std::make_index_sequence<SimTimerV1<R>::requests>{});
        });
        each([]<uint8_t n>() {
            for (uint8_t k = 0; k < 5u; ++k) {
                switch (master_of(n, k)) {
                    case 1: model<1>().drives(model<n>(), k); break;
                    case 2: model<2>().drives(model<n>(), k); break;
                    case 3: model<3>().drives(model<n>(), k); break;
                    case 8: model<8>().drives(model<n>(), k); break;
                    case 14: model<14>().drives(model<n>(), k, true); break;
                    default: break;
                }
            }
        });
    }

private:
    template <typename F>
    static void each(F f) {
        [&f]<size_t... i>(std::index_sequence<i...>) {
            (f.template operator()<instances[i]>(), ...);
        }(std::make_index_sequence<instances.size() - (ch32 ? 3u : version1 ? 1u : 0u)>{});
    }
    /// The flags each line answers for, as the vector table shares them out.
    template <uint8_t n, TimerV1Line line>
    static void wire() {
        SimBus::wire(irq<n>(line), [](const void* self) {
            constexpr bool split = n == 1u || n == 8u;
            constexpr uint32_t groups[] = {0x0000'0001u, 0x0000'001Eu, 0x0030'0060u, 0x00C0'2180u};
            return static_cast<const SimTimerV1<R>*>(self)->raised(split ? groups[static_cast<uint8_t>(line)]
                                                                         : ~uint32_t{0});
        }, &model<n>());
    }
    template <uint8_t n, typename SimTimerV1<R>::Request r>
    static void request(SimTimerV1<R>& m) {
        SimDma::request(dma_request<n>(r), [](const void* self) {
            return static_cast<const SimTimerV1<R>*>(self)->dma_wanted(r);
        }, &m);
        SimDma::taken(dma_request<n>(r), [](const void* self) {
            const_cast<SimTimerV1<R>*>(static_cast<const SimTimerV1<R>*>(self))->dma_taken(r);
        });
    }
};

static_assert(TimerV1Chip<SimTimers<TimerV1Regs>>);
static_assert(TimerV1Chip<SimTimers<TimerV2Regs>>);
static_assert(TimerV1Chip<SimTimers<TimerV3Regs>>);
static_assert(TimerV1Chip<SimTimers<TimerV1Regs, true>>);

} // namespace brio
