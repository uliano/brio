/*
 * sim_vrefbuf_v1.hpp
 *
 * ST's voltage reference buffer made of RAM, in its three forms (versions 1, 2b
 * and 2a2): the peripheral that brio/st/vrefbuf_v1.hpp drives. Beside it
 * SimVref, the chip's table that puts the driver on it.
 *
 *     using Vref = brio::VrefbufV1<brio::SimVrefbuf>;
 *     brio::SimVrefbuf::power({.access = 2});           // the machine at time zero
 *     Vref::init();                                     // the driver, unchanged
 *     Vref::enable<brio::VrefPlus::free>(brio::SimVrefbuf::Scale::second);
 *     brio::SimVrefbuf::model().pin_mv();               // what stands on VREF+
 *
 * The model is written from RM0444 ch. 17, RM0440 ch. 23 and RM0481 ch. 31: the
 * four modes of the buffer, VRR once the output is there, kept as it was in hold
 * mode; TRIM loaded from the factory's values at reset and, where the scale has
 * more than one bit, at each change of it until software writes TRIM.
 *
 * WHAT A TEST CAN BREAK. tied(true) is a board that ties VREF+ to VDDA;
 * never_ready(true) an output that does not reach its level.
 *
 * WHAT IT REPORTS as a breach, beside what the registers' description forbids
 * (VRS changed under ENVR among it): a write with the clock gate closed; ENVR set
 * on a board that ties the pin, in either of its modes, where the buffer "must be
 * kept disabled"; the pin pulled down to VSSA, on any board, which the driver
 * promises never to do; a reserved code of VRS. A read with the gate closed gives
 * 0, as a chip does.
 */

#pragma once

#include <stdint.h>

#include <array>
#include <string>

#include "host/sim_bus.hpp"
#include "host/sim_chip.hpp"
#include "host/sim_registers.hpp"
#include "st/regs/vrefbuf_v1.hpp"
#include "st/vrefbuf_v1.hpp"

namespace brio {

template <typename R>
class SimVrefbufV1 {
public:
    using Regs = R;
    using Csr = typename Regs::Csr;
    using Ccr = typename Regs::Ccr;

    static constexpr uint8_t scales = Csr::vrs.mask == Csr::vrs.of(1) ? 2 : 3;
    static inline const bool reloads = Csr::vrs.lock != nullptr;   // 2b and 2a2: a new scale loads TRIM
    static constexpr uint16_t rail_mv = 3300;

    /// `mv` and `trims`: each scale's level and its factory trim.
    SimVrefbufV1(const char* name, std::array<uint16_t, 3> mv, std::array<uint8_t, 3> trims, uint32_t start)
        : mv_(mv), trims_(trims), start_(start), regs_(Regs::block, name) {
        power_on();
    }
    SimVrefbufV1(const SimVrefbufV1&) = delete;
    SimVrefbufV1& operator=(const SimVrefbufV1&) = delete;

    /// The registers as the driver sees them.
    typename Regs::template Block<SimWord> block{};

    void bus_clock(bool on) { gate_ = on; }
    bool bus_clock() const { return gate_; }
    void power_on() {
        gate_ = tied_ = never_ready_ = trimmed_ = false;
        due_ = SimBus::never;
        held_mv_ = 0;
        regs_.reset();
        regs_.set(Ccr::reg, Ccr::trim, trims_[0]);
    }

    void tied(bool on) { tied_ = on; }
    void never_ready(bool on) { never_ready_ = on; }

    /// What stands on VREF+: the buffer's level, the capacitor's in hold mode,
    /// else the board's rail, which a free pin has not.
    uint16_t pin_mv() const {
        if (tied_) {
            return rail_mv;
        }
        return regs_.has(Csr::reg, Csr::envr) ? held_mv_ : uint16_t{0};
    }

    uint32_t read(uint32_t offset, uint8_t) { return gate_ ? regs_.software_read(offset) : 0u; }

    void write(uint32_t offset, uint32_t value, uint8_t bytes) {
        if (!gate_) {
            regs_.breach("written with the clock gate closed");
            return;
        }
        const uint32_t was = regs_.get(Csr::reg);
        regs_.software_write(offset, value, bytes);
        if (offset == Ccr::reg.offset) {
            trimmed_ = true;
            return;
        }
        const uint32_t now = regs_.get(Csr::reg);
        const uint32_t code = Csr::vrs.in(now);
        if (code >= scales) {
            regs_.breach("VRS written with a reserved code");
        } else if (reloads && !trimmed_ && code != Csr::vrs.in(was)) {
            regs_.set(Ccr::reg, Ccr::trim, trims_[code]);
        }
        const bool on = (now & Csr::envr) != 0u;
        const bool open = (now & Csr::hiz) != 0u;
        if (on && tied_) {
            regs_.breach("the buffer enabled where VREF+ is tied to VDDA");
        }
        if (!on && !open) {
            regs_.breach("VREF+ pulled down to VSSA");
        }
        if (on && !open) {
            if (!regs_.has(Csr::reg, Csr::vrr) && due_ == SimBus::never && !never_ready_) {
                due_ = SimBus::now() + start_;
            }
        } else {
            due_ = SimBus::never;
            if (!on) {
                regs_.set(Csr::reg, Csr::vrr, 0);
                held_mv_ = 0;
            }
        }
    }

    uint64_t next() const { return due_; }
    void run() {
        due_ = SimBus::never;
        regs_.set(Csr::reg, Csr::vrr, 1);
        held_mv_ = mv_[regs_.get(Csr::reg, Csr::vrs) % 3u];
    }

private:
    const std::array<uint16_t, 3> mv_;
    const std::array<uint8_t, 3> trims_;
    const uint32_t start_;
    SimRegisters regs_;
    bool gate_ = false;
    bool tied_ = false;
    bool never_ready_ = false;
    bool trimmed_ = false;   // TRIM written by software: VRS no longer loads it
    uint64_t due_ = SimBus::never;
    uint16_t held_mv_ = 0;
};

/// A chip with one such buffer (VrefbufV1Chip), its registers of the form `R`.
/// The output takes 0.5 ms.
template <typename R>
struct SimVrefbufOf : SimChip {
    using Regs = R;
    using Model = SimVrefbufV1<R>;
    enum class Scale : uint8_t { first = 0, second = 1, third = 2 };
    enum class Reference : uint8_t { external = 0, first = 1, second = 2, third = 3 };

    static constexpr uint32_t hclk_hz = 64'000'000;
    static constexpr uint8_t scales = Model::scales;
    static constexpr bool pin = true;
    static constexpr uint32_t ready_spins = 0xFFFFu;

    static Model& model() { return model_; }

    static typename Regs::template Block<SimWord>& regs() { return model_.block; }
    static void bus_clock(bool on) {
        SimBus::idle();
        model_.bus_clock(on);
    }
    static bool bus_clock() {
        SimBus::idle();
        return model_.bus_clock();
    }

    /// The machine at time zero, the block on its bus.
    static void power(const SimPace& pace = {}) {
        SimChip::reset(pace);
        model_.power_on();
        SimBus::attach(model_, &model_.block, sizeof model_.block);
    }

private:
    static inline Model model_{"VREFBUF", {2048, 2500, 2900}, {0x1D, 0x22, 0x31}, hclk_hz / 2000u};
};

using SimVrefbuf = SimVrefbufOf<VrefbufV1Regs>;

static_assert(VrefbufV1Chip<SimVrefbuf>);

} // namespace brio
