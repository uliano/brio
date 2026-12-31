/*
 * sim_lptim_v2a.hpp
 *
 * The simulated chip's low-power timers of version 2a: the table a driver
 * written over LptimV2aChip (brio/st/lptim_v2a.hpp) takes, over the model of
 * brio/host/sim_lptim_common.hpp, which says what is modelled. Three
 * instances: LPTIM1 and LPTIM2 with two channels and the encoder, LPTIM3
 * with one compare value and one output, as the STM32H562's LPTIM4 is.
 *
 *     using L1 = brio::LptimV2a<brio::SimLptimV2a, 1>;
 *     brio::SimLptimV2a::reset({.access = 8, .jitter = 3});     // the machine at time zero
 *     L1::init();
 *     ...
 *     CHECK(brio::SimBus::breaches().empty());
 */

#pragma once

#include <stdint.h>

#include <array>

#include "host/sim_lptim_common.hpp"
#include "st/lptim_v2a.hpp"

namespace brio {

/// The trigger rows: the pad on every instance, an alarm on every instance,
/// and one row that instance 2 has not got.
enum class SimLptimTrigger : uint8_t { etr_pad = 0, alarm = 1, only_first = 4 };

/// Input capture 2's sources: the pad, and on instance 1 the two slow
/// oscillators.
enum class SimLptimCapture2 : uint8_t { pad = 0, lsi = 1, lse = 2 };

struct SimLptimV2a : SimLptimTable<SimLptimV2a, LptimV2aRegs> {
    using Trigger = SimLptimTrigger;
    using Capture2Source = SimLptimCapture2;

    static constexpr uint8_t instances = 3;
    static constexpr bool present(uint8_t n) { return n >= 1u && n <= instances; }
    static constexpr uint8_t channels(uint8_t n) { return n <= 2u ? 2u : 0u; }
    static constexpr bool has_encoder(uint8_t n) { return n <= 2u; }
    static constexpr bool trigger_valid(uint8_t n, Trigger t) { return t != Trigger::only_first || n == 1u; }
    static constexpr uint32_t trigger_bits(Trigger t) { return Regs::Cfgr::trigsel.of(static_cast<uint32_t>(t)); }
    static constexpr bool capture2_valid(uint8_t n, Capture2Source s) { return s == Capture2Source::pad || n == 1u; }
    static constexpr uint8_t capture2_code(Capture2Source s) { return static_cast<uint8_t>(s); }

    /// How often a channel was announced before it drove its pad.
    static inline std::array<uint8_t, 2> announced{};
    template <uint8_t n>
    static void output_enabled(uint8_t ch) {
        if (n == 1u) {
            ++announced[ch];
        }
    }

    template <uint8_t n, Clock k, typename Program>
    static uint32_t kernel_clock(Program) {
        SimLptimTable::kernel_clock<n>(k);
        return k == Clock::pclk ? Program::hz : 0u;
    }
    using SimLptimTable::kernel_clock;
    using SimLptimTable::reset;

    /// The machine at time zero, the three instances on its bus, its pads
    /// (alternate function 1) and its lines.
    static void reset(const SimPace& pace = {}) {
        SimChip::reset(pace);
        announced = {};
        route<1>({'A', 0}, {'A', 1}, {'A', 2}, {'A', 3}, {'A', 4});
        route<2>({'B', 0}, {'B', 1}, {'B', 2}, {'B', 3}, {'B', 4});
        route<3>({'C', 0}, {'C', 1}, {'C', 2}, {'C', 3}, {'C', 4});
        model<1>().capture2_hz = {0, sim_lptim_hz(Clock::lsi), sim_lptim_hz(Clock::lse), 0};
    }

    static std::array<Model, instances>& models() {
        static std::array<Model, instances> all{Model{{"LPTIM1", 2, true, true}}, Model{{"LPTIM2", 2, true, true}},
                                                Model{{"LPTIM3", 1, false, false}}};
        return all;
    }

private:
    template <uint8_t n>
    static void route(SimPadName in1, SimPadName in2, SimPadName etr, SimPadName ch1, SimPadName ch2) {
        Model& m = model<n>();
        SimPads::route(in1, 1, m.in1.signal);
        SimPads::route(in2, 1, m.in2.signal);
        SimPads::route(etr, 1, m.etr.signal);
        SimPads::route(ch1, 1, m.channel[0].signal);
        if (channels(n) == 2u) {
            SimPads::route(ch2, 1, m.channel[1].signal);
        }
        join<n>();
    }
};

static_assert(LptimV2aChip<SimLptimV2a>);

} // namespace brio
