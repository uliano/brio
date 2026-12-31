/*
 * sim_lptim_v1b.hpp
 *
 * The simulated chips' low-power timers of version 1b: the table a driver
 * written over LptimV1bChip (brio/st/lptim_v1b.hpp) takes, over the model of
 * brio/host/sim_lptim_common.hpp, which says what is modelled. The version has
 * two register descriptions, so there are two chips:
 *
 *   SimLptimV1b      the inputs' source in CFGR2, eight triggers, two
 *                    instances: LPTIM1 whole, LPTIM2 without the encoder and
 *                    without Input2, as on the STM32G0;
 *   SimLptimV1bG4    the inputs' source in OR, a fourth bit of the trigger's
 *                    selection, one instance, as on the STM32G4.
 *
 *     using L1 = brio::LptimV1b<brio::SimLptimV1b, 1>;
 *     brio::SimLptimV1b::reset({.access = 8, .jitter = 3});     // the machine at time zero
 *     L1::init();
 *     ...
 *     CHECK(brio::SimBus::breaches().empty());
 */

#pragma once

#include <stdint.h>

#include <array>
#include <concepts>

#include "host/platform.hpp"
#include "host/sim_lptim_common.hpp"
#include "st/lptim_v1b.hpp"

namespace brio {

/// The trigger rows: the pad and an alarm on every instance, one that
/// instance 2 has not got, and one that takes the fourth bit.
enum class SimLptimV1bTrigger : uint8_t { etr_pad = 0, alarm = 1, only_first = 4, high = 9 };

/// The inputs' sources: the pad, or a level inside the chip
/// (SimLptim::internal_input(), by these codes). `far` is instance 1's.
enum class SimLptimV1bInput : uint8_t { pad = 0, inner = 1, far = 3 };

template <typename R>
struct SimLptimV1bOn : SimLptimTable<SimLptimV1bOn<R>, R> {
    using Table = SimLptimTable<SimLptimV1bOn<R>, R>;
    using Regs = R;
    using typename Table::Clock;
    using typename Table::Model;
    using Trigger = SimLptimV1bTrigger;
    using Input1 = SimLptimV1bInput;
    using Input2 = SimLptimV1bInput;

    /// Polls of one cycle at the fastest: more than four counts of the crystal
    /// over 128, the longest a write takes on this version.
    static constexpr uint32_t write_spins = 1'200'000;

    static constexpr bool in_or = std::same_as<R, LptimV1bG4Regs>;
    static constexpr uint8_t instances = in_or ? 1 : 2;
    static constexpr bool present(uint8_t n) { return n >= 1u && n <= instances; }
    static constexpr bool has_encoder(uint8_t n) { return n == 1u; }
    static constexpr bool has_input2(uint8_t n) { return n == 1u; }
    static constexpr bool trigger_valid(uint8_t n, Trigger t) {
        return t == Trigger::high ? in_or : t != Trigger::only_first || n == 1u;
    }
    static constexpr uint32_t trigger_bits(Trigger t) {
        const uint32_t row = static_cast<uint32_t>(t);
        if constexpr (in_or) {
            return R::Cfgr::trigsel.of(row & 7u) | R::Cfgr::trigsel_3.of(row >> 3);
        } else {
            return R::Cfgr::trigsel.of(row);
        }
    }
    static constexpr bool input1_valid(uint8_t n, Input1 s) { return s != Input1::far || n == 1u; }
    static constexpr bool input2_valid(uint8_t n, Input2 s) { return s == Input2::pad || has_input2(n); }
    static constexpr uint32_t input_bits(Input1 a, Input2 b) {
        const uint32_t s1 = static_cast<uint32_t>(a);
        const uint32_t s2 = static_cast<uint32_t>(b);
        if constexpr (in_or) {
            return (s1 != 0u ? R::Or::in1_0.of(1) | R::Or::in1_2_1.of(s1 - 1u) : 0u) |
                   (s2 != 0u ? R::Or::in2_0.of(1) | R::Or::in2_2_1.of(s2 - 1u) : 0u);
        } else {
            return R::Cfgr2::in1sel.of(s1) | R::Cfgr2::in2sel.of(s2);
        }
    }
    static bool in_handler() { return HostPlatform::in_isr; }

    using Table::reset;

    /// The machine at time zero, the instances on its bus, its pads
    /// (alternate function 1) and its lines.
    static void reset(const SimPace& pace = {}) {
        SimChip::reset(pace);
        route<1>('A');
        if constexpr (instances == 2u) {
            route<2>('B');
        }
    }

    static std::array<Model, instances>& models() {
        if constexpr (instances == 2u) {
            static std::array<Model, 2> both{Model{{"LPTIM1", 1, false, true}}, Model{{"LPTIM2", 1, false, false}}};
            return both;
        } else {
            static std::array<Model, 1> one{Model{{"LPTIM1", 1, false, true}}};
            return one;
        }
    }

private:
    /// Pads 0 to 3 of a port: IN1, IN2, ETR, OUT.
    template <uint8_t n>
    static void route(char port) {
        Model& m = Table::template model<n>();
        SimPads::route({port, 0}, 1, m.in1.signal);
        if (has_input2(n)) {
            SimPads::route({port, 1}, 1, m.in2.signal);
        }
        SimPads::route({port, 2}, 1, m.etr.signal);
        SimPads::route({port, 3}, 1, m.channel[0].signal);
        Table::template join<n>();
    }
};

using SimLptimV1b = SimLptimV1bOn<LptimV1bRegs>;
using SimLptimV1bG4 = SimLptimV1bOn<LptimV1bG4Regs>;

static_assert(LptimV1bChip<SimLptimV1b> && LptimV1bChip<SimLptimV1bG4>);

} // namespace brio
