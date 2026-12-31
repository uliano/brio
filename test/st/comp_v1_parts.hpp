/*
 * comp_v1_parts.hpp
 *
 * What a board's desk gives the comparators' suite (comp_v1_suite.hpp) out
 * of the family's other drivers, by their public verbs: a blanking signal
 * made by a timer, and a channel of the DAC as a threshold or as the source
 * at the far end of the wire.
 *
 * The family's tim.hpp and dac.hpp come before it: they name TimOutputMode
 * and DacChannelConfig.
 */

#pragma once

#include <stdint.h>

#include "comp_v1_suite.hpp"

namespace brio {

/// The output compare signal of channel `ch`, from 0, of timer T, forced
/// high or low with no counting and no pad. `kept` is true for a timer the
/// desk itself uses: it stays as it is but for that channel.
template <typename T, uint8_t ch, bool kept = false, typename Blanking>
constexpr CompBlankSource<Blanking> comp_timer_blank(const char* name, Blanking source) {
    return {name, source,
            [] {
                bool ok = true;
                if constexpr (!kept) {
                    T::init();
                    ok = T::configure({.prescaler = 0, .period = 999});
                }
                ok = ok && T::output_channel(ch, {.mode = TimOutputMode::force_inactive, .enable = true});
                if constexpr (T::has_break) {
                    (void)T::main_output(true);
                }
                if constexpr (!kept) {
                    T::enable(true);
                }
                return ok;
            },
            [](bool up) {
                (void)T::output_channel(ch, {.mode = up ? TimOutputMode::force_active : TimOutputMode::force_inactive,
                                             .enable = true});
            },
            [] {
                if constexpr (kept) {
                    (void)T::output_channel(ch, {.mode = TimOutputMode::frozen, .enable = false});
                } else {
                    T::release();
                }
            }};
}

/// Channel `ch` of a converter, `D` the family's Dac<n>. set() brings it up
/// at the first code; drop() turns it off, and the converter with its last
/// channel.
template <typename Desk, typename D, uint8_t ch, auto mode, bool pad>
struct CompDacChannel {
    static bool set(uint16_t code) {
        bool ok = true;
        if (!D::bus_clock()) {
            ok = D::init(Desk::clock);
        }
        if (!D::enabled(ch)) {
            if constexpr (pad) {
                ok = ok && D::claim_pad(ch);
            }
            ok = ok && D::configure(ch, {.mode = mode}) && D::enable(ch, true);
        }
        return ok && D::write(ch, code);
    }
    static void drop() {
        if (!D::bus_clock()) {
            return;
        }
        (void)D::enable(ch, false);
        bool last = true;
        for (uint8_t other = 0; other < D::channels; ++other) {
            last = last && !D::enabled(other);
        }
        if (last) {
            D::release();
        }
    }
};

} // namespace brio
