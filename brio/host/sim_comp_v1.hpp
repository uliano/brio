/*
 * sim_comp_v1.hpp
 *
 * ST's analog comparator, versions 1 and 2, made of RAM: the block that
 * brio/st/comp_v1.hpp drives, over voltages a test sets. Beside it SimComp,
 * the chip's table that puts the driver on it.
 *
 *     using Table = brio::SimComp<brio::CompV1Regs, 1>;
 *     using Comp = brio::CompV1<Table>;
 *     brio::SimCompGroup<brio::CompV1Regs>::reset({.access = 8});   // the machine at time zero
 *     Comp::init();
 *     ...
 *     brio::SimCompWorld::volts({'A', 1}, 900);                     // a source on PA1, millivolts
 *     brio::SimCompWorld::dac[0] = 1000;                            // the DAC's first channel
 *
 * The model is written from the manuals over the register descriptions the
 * driver uses (RM0444 Rev 6 chapter 18 for version 1, RM0440 Rev 9 chapter
 * 24 for version 2). Beside each rule in the code stands the manual's
 * sentence.
 *
 * VOLTAGES. A pad is at the voltage a test puts on it, else at the rail its
 * wire is at (brio/host/sim_pads.hpp), which it keeps when nothing drives it:
 * so a pad driven to a rail and then made analog holds that rail, as a real
 * one does for a while. The three comparators see their inputs every sixteen
 * cycles, not at once, which stands for the propagation delay.
 *
 * WHAT IT REPORTS as a breach, beside what the registers' description
 * forbids (brio/host/sim_registers.hpp, a write to a locked register among
 * it): an access with the clock gate closed, which reads 0 and writes
 * nothing; a running comparator read while a selected pad is not in analog
 * mode; a part of VREFINT chosen with version 2's scaler off.
 *
 * An output read before the comparator or the reference's divider has
 * started is the wrong one, and no breach: a program may look, and learns
 * nothing.
 *
 * WHAT IT DOES NOT DO: noise, the speeds, the leakage that moves a floating
 * pad.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <array>
#include <map>
#include <string>

#include "host/sim_bus.hpp"
#include "host/sim_chip.hpp"
#include "host/sim_registers.hpp"
#include "st/comp_v1.hpp"

namespace brio {

/// How fast the analog side is, in core cycles, and its imperfections.
struct SimCompPace {
    uint32_t start = 300;            ///< from EN to an output that means something
    uint32_t scaler = 5000;          ///< from the first use of the reference's divider to its taps standing
    int32_t vref = 1212;             ///< VREFINT, millivolts
    int32_t offset = 4;              ///< of every comparator, millivolts
};

/// What surrounds the comparators.
struct SimCompWorld {
    SimCompWorld() = delete;

    static constexpr int32_t supply = 3300;

    /// The two DAC channels at the minus inputs, in millivolts.
    static inline std::array<int32_t, 2> dac{};
    /// The timers' blanking signals now, a bit each: version 1's by the bit of
    /// BLANKSEL, version 2's by its code.
    static inline uint32_t blanking = 0;

    /// A voltage source on a pad.
    static void volts(SimPadName pad, int32_t mv) { source_[pad.index()] = mv; }
    static void let_go(SimPadName pad) { source_.erase(pad.index()); }
    static int32_t at(SimPadName pad) {
        const auto s = source_.find(pad.index());
        return s != source_.end() ? s->second : SimPads::level(pad) ? supply : 0;
    }
    static void reset() {
        dac = {};
        blanking = 0;
        source_.clear();
    }

private:
    static inline std::map<uint8_t, int32_t> source_{};
};

template <typename Regs>
class SimCompV1 {
    using Csr = typename Regs::Csr;
    static constexpr bool has_window = CompHasWindow<Regs>;
    static constexpr bool has_scaler = CompHasScaler<Regs>;

public:
    typename Regs::template Block<SimWord> block{};

    /// The instance's pads by code (an invalid name for none), and whose plus
    /// input it may borrow, set once by the table.
    std::array<SimPadName, 4> plus{};
    std::array<SimPadName, 9> minus{};
    SimCompV1* partner = nullptr;

    /// COMPx_OUT, for a pad (SimPads::route), and its edges, which is what an
    /// EXTI line counts.
    SimSignal out{.name = "COMP_OUT"};
    uint32_t rises = 0;
    uint32_t falls = 0;

    void power(const SimCompPace& pace) {
        pace_ = pace;
        regs_.reset();
        above_ = false;
        ready_ = 0;
        taps_ = SimBus::never;
        look_ = SimBus::never;
        rises = falls = 0;
        out.level = false;
    }

    // ---- the bus's side ---------------------------------------------------------

    uint32_t read(uint32_t offset, uint8_t) {
        if (closed("read")) {
            return 0;
        }
        look();
        const uint32_t csr = regs_.get(Csr::reg);
        if ((csr & Csr::en) != 0u) {
            // 18.3.2, 24.3.2: "The I/Os used as comparators inputs must be
            // configured in analog mode in the GPIOs registers."
            if (started()) {
                analog(input());
                analog(minus[Csr::inmsel.in(csr)]);
            }
            regs_.set(Csr::reg, Csr::value, value() ? 1u : 0u);
        } else {
            regs_.set(Csr::reg, Csr::value, 0);
        }
        return regs_.software_read(offset);
    }

    void write(uint32_t offset, uint32_t value, uint8_t bytes) {
        if (closed("written")) {
            return;
        }
        look();
        const uint32_t before = regs_.get(Csr::reg);
        regs_.software_write(offset, value, bytes);
        // 18.3.4, 24.3.4: "This causes the whole register to become read-only,
        // including the COMPx LOCK bit."
        if ((before & Csr::lock) != 0u) {
            regs_.put(Csr::reg, before);
            return;
        }
        const uint32_t now = regs_.get(Csr::reg);
        if ((now & Csr::en) == 0u) {
            look_ = SimBus::never;
            above_ = false;
        } else if ((before & Csr::en) == 0u) {
            ready_ = SimBus::now() + pace_.start;
            look_ = SimBus::now() + step;
        }
        if (!wants_reference(now)) {
            taps_ = SimBus::never;
        } else if (!wants_reference(before)) {
            taps_ = SimBus::now() + pace_.scaler;
        }
        drive();
    }

    uint64_t next() const { return look_; }
    void run() {
        look_ = SimBus::now() + step;
        look();
        drive();
    }

    /// The gate SYSCFG and the comparators share.
    static inline bool open = false;

private:
    static constexpr uint64_t step = 16;

    bool closed(const char* what) const {
        if (!open) {
            regs_.breach(std::string(what) + " with its clock gate closed");
        }
        return !open;
    }
    void analog(SimPadName pad) const {
        if (pad.valid() && SimPads::mode(pad) != SimPadMode::analog) {
            regs_.breach("its output read with an input pad not in analog mode");
        }
    }

    /// Whether the setting keeps the reference's divider powered: SCALEN on
    /// version 2, a running comparator on version 1, which has no bit for it
    /// (codes 0 to 3, and "Other: 1/4 VREFINT").
    static bool wants_reference(uint32_t csr) {
        const uint32_t code = Csr::inmsel.in(csr);
        if constexpr (has_scaler) {
            return (csr & Csr::scalen) != 0u && code <= 3u;
        }
        return (csr & Csr::en) != 0u && (code <= 3u || code > 8u);
    }

    /// The plus input's pad. 18.6.1: WINMODE's 1 is "COMP2_INP signal of the
    /// comparator 2", the partner's own choice of pad.
    SimPadName input() const {
        if constexpr (has_window) {
            if (regs_.has(Csr::reg, Csr::winmode) && partner != nullptr) {
                return partner->plus[Csr::inpsel.in(partner->regs_.get(Csr::reg))];
            }
        }
        return plus[Csr::inpsel.in(regs_.get(Csr::reg))];
    }

    int32_t threshold() const {
        const uint32_t csr = regs_.get(Csr::reg);
        uint32_t code = Csr::inmsel.in(csr);
        if constexpr (has_scaler) {
            if (code <= 3u && (csr & Csr::scalen) == 0u) {
                // 24.6.1: "When the VREFINT scaler is disabled, the 1/4 VREFINT,
                // 1/2 VREFINT, 3/4 VREFINT and VREFINT inputs of the multiplexer
                // should not be selected."
                regs_.breach("VREFINT chosen with SCALEN clear");
            }
            if (code < 3u && (csr & Csr::brgen) == 0u) {
                // "When the resistor bridge is disabled, the 1/4 VREFINT, 1/2
                // VREFINT, and 3/4 VREFINT inputs of the input selector receive
                // VREFINT voltage."
                code = 3;
            }
        } else if (code > 8u) {
            code = 0;
        }
        if (code <= 3u) {
            return pace_.vref * static_cast<int32_t>(code + 1u) / 4;
        }
        return code <= 5u ? SimCompWorld::dac[code - 4u] : SimCompWorld::at(minus[code]);
    }

    /// The nominal width: DS13560 table 68's typical 10, 20 and 30 mV,
    /// 24.6.1's 10 to 70 mV.
    int32_t hysteresis() const { return 10 * static_cast<int32_t>(regs_.get(Csr::reg, Csr::hyst)); }

    /// The comparison. Figures 70 and 169: the output rises when the input
    /// passes INM and falls when it passes INM - Vhyst ("only acting to falling
    /// edge", 24.3.5).
    void look() {
        if (!regs_.has(Csr::reg, Csr::en)) {
            return;
        }
        const SimPadName pad = input();
        const int32_t mv = (pad.valid() ? SimCompWorld::at(pad) : 0) + pace_.offset;
        const int32_t inm = threshold();
        above_ = above_ ? mv >= inm - hysteresis() : mv > inm;
    }
    bool started() const {
        return SimBus::now() >= ready_ && (!wants_reference(regs_.get(Csr::reg)) || SimBus::now() >= taps_);
    }
    bool raw() const { return started() ? above_ : !above_; }

    bool blanked() const {
        const uint32_t source = regs_.get(Csr::reg, Csr::blanksel);
        if constexpr (has_window) {
            return (source & SimCompWorld::blanking) != 0u;     // 18.6.1: "xxxx1: TIM1 OC4", a bit a source
        } else {
            return source != 0u && (SimCompWorld::blanking >> source & 1u) != 0u;
        }
    }
    /// 18.3.7: "the complementary of the blanking signal is ANDed with the
    /// comparator output"; 24.3.6 says the same. Figures 68 and 168 put the
    /// polarity's selector before it.
    bool output() const { return (raw() != regs_.has(Csr::reg, Csr::polarity)) && !blanked(); }
    /// 18.6.1, VALUE: "the comparator 1 output after the polarity selector and
    /// blanking". 24.6.1: "before the polarity selector and blanking".
    bool value() const { return has_window ? output() : raw(); }

    /// COMPx_OUT. 18.6.1, WINOUT's 1: "COMP1_VALUE XOR COMP2_VALUE".
    void drive() {
        bool level = regs_.has(Csr::reg, Csr::en) && output();
        if constexpr (has_window) {
            if (regs_.has(Csr::reg, Csr::winout) && partner != nullptr && regs_.has(Csr::reg, Csr::en)) {
                level = level != (partner->regs_.has(Csr::reg, Csr::en) && partner->output());
            }
        }
        if (level != out.level) {
            ++(level ? rises : falls);
        }
        SimPads::update(out, true, level);
    }

    SimRegisters regs_{Regs::block, "COMP"};
    SimCompPace pace_{};
    bool above_ = false;
    uint64_t ready_ = 0;
    uint64_t taps_ = SimBus::never;
    uint64_t look_ = SimBus::never;
};

/// The model's blanking signals, by meaning: version 1 takes a mask of them,
/// version 2 one, of which a comparator has some.
enum class SimCompBlank : uint8_t { none, first, last, absent };

/// The table: comparator n, 1 to 3, of the version `R` on the simulated chip.
/// The pads are the STM32G0's.
template <typename R, uint8_t n>
struct SimComp : SimChip {
    using Regs = R;
    static constexpr bool mask = CompHasWindow<R>;
    using Blanking = std::conditional_t<mask, uint8_t, SimCompBlank>;
    using Words = detail::CompWords<R, Blanking>;

    static constexpr uint8_t instance = n;
    static constexpr bool present() { return n >= 1u && n <= 3u; }
    static constexpr bool known() { return true; }

    static inline SimCompV1<R> block{};

    static auto& regs() { return block.block; }
    static void bus_clock(bool on) {
        SimBus::idle();
        SimCompV1<R>::open = on;
    }
    static bool bus_clock() {
        SimBus::idle();
        return SimCompV1<R>::open;
    }
    static constexpr uint8_t irq() { return 0; }
    static constexpr uint8_t exti_line = 16u + n;
    static constexpr uint8_t window_partner = mask ? (n == 2u ? 1u : 2u) : 0u;

    static constexpr CompPad positive_pin(typename Words::Positive s) {
        constexpr CompPad pad[3][3] = {
            {{'C', 5, true}, {'B', 2, true}, {'A', 1, true}},
            {{'B', 4, true}, {'B', 6, true}, {'A', 3, true}},
            {{'B', 0, true}, {'C', 1, true}, {'E', 7, false}},
        };
        const uint8_t i = static_cast<uint8_t>(s);
        return i < 3u ? pad[n - 1u][i] : CompPad{};
    }
    static constexpr CompPad negative_pin(typename Words::Negative s) {
        constexpr CompPad pad[3][3] = {
            {{'B', 1, true}, {'C', 4, true}, {'A', 0, true}},
            {{'B', 3, true}, {'B', 7, true}, {'A', 2, true}},
            {{'C', 2, true}, {'C', 0, true}, {'E', 8, false}},
        };
        const uint8_t i = static_cast<uint8_t>(s);
        return i >= 6u && i <= 8u ? pad[n - 1u][i - 6u] : CompPad{};
    }
    static constexpr bool negative_present(typename Words::Negative s) {
        const uint8_t i = static_cast<uint8_t>(s);
        return i < 6u || negative_pin(s).valid;
    }

    static constexpr bool blanking_valid(Blanking b) {
        if constexpr (mask) {
            return b < 0x20u;
        } else {
            return b < SimCompBlank::absent;
        }
    }
    static constexpr uint32_t blanking_code(Blanking b) {
        if constexpr (mask) {
            return b;
        } else {
            return b == SimCompBlank::first ? 1u : b == SimCompBlank::last ? 7u : 0u;
        }
    }
    static constexpr Blanking blanking_from(uint32_t code) {
        if constexpr (mask) {
            return static_cast<uint8_t>(code);
        } else {
            return code == 1u ? SimCompBlank::first : code == 7u ? SimCompBlank::last : SimCompBlank::none;
        }
    }

    static void analog_pad(const CompPad& p) {
        SimBus::idle();
        if (!p.valid) {
            SimBus::breach("COMP: an analog pad asked for an input that reaches none");
            return;
        }
        SimPads::configure({p.port, p.pin}, SimPadMode::analog, SimPull::none, false, 0);
    }

    /// In microseconds of the test's clock: a test gives the model a pace of
    /// that length.
    static constexpr uint32_t start_us = 15;
    static constexpr uint32_t scaler_start_us = 200;

    static void power(const SimCompPace& pace) {
        for (uint8_t i = 0; i < 3u; ++i) {
            const CompPad p = positive_pin(static_cast<typename Words::Positive>(i));
            const CompPad m = negative_pin(static_cast<typename Words::Negative>(6u + i));
            block.plus[i] = p.valid ? SimPadName{p.port, p.pin} : SimPadName{};
            block.minus[6u + i] = m.valid ? SimPadName{m.port, m.pin} : SimPadName{};
        }
        if constexpr (mask) {
            block.partner = &SimComp<R, window_partner>::block;
        }
        block.power(pace);
        SimBus::attach(block, &block.block, sizeof block.block);
    }
};

/// The three comparators of a chip, and their machine at time zero.
template <typename R>
struct SimCompGroup {
    SimCompGroup() = delete;

    static void reset(const SimPace& pace, const SimCompPace& analog = {}) {
        SimChip::reset(pace);
        SimCompWorld::reset();
        SimCompV1<R>::open = false;
        SimComp<R, 1>::power(analog);
        SimComp<R, 2>::power(analog);
        SimComp<R, 3>::power(analog);
    }
};

static_assert(SimDevice<SimCompV1<CompV1Regs>> && SimDevice<SimCompV1<CompV2Regs>>);
static_assert(CompV1Chip<SimComp<CompV1Regs, 1>> && CompV1Chip<SimComp<CompV2Regs, 3>>);

} // namespace brio
