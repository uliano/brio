/*
 * dac_v2_edges.hpp
 *
 * The hardware triggers a board's desk gives the converter's suite
 * (test/st/dac_v2_suite.hpp, DacEdge) out of the family's timers: the event
 * a program would use, one at a time, from the timer driver's public verbs.
 *
 * The family's tim.hpp comes before it: it names TimMasterMode.
 */

#pragma once

#include "dac_v2_suite.hpp"

namespace brio {

/// A timer's TRGO: its update event, made by software with the counter still,
/// is one pulse of it. `T` is the family's Tim<n>.
template <typename T, typename Trigger>
constexpr DacEdge<Trigger> dac_timer_edge(const char* name, Trigger trigger) {
    return {name, trigger,
            [] {
                T::init();
                return T::configure({.prescaler = 0, .period = 0xFFFFu}) && T::master(TimMasterMode::update);
            },
            [] { T::update(); }, [] { T::release(); }};
}

} // namespace brio
