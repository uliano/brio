/*
 * sim_i2c_input.hpp
 *
 * One line of an I2C bus as an instance made of RAM sees it: the wire
 * (brio/host/sim_pads.hpp), the noise filters, then the synchronizer. The
 * models of ST's I2C blocks share it (sim_i2c_v1.hpp, sim_i2c_v2.hpp); each
 * says how long its own filters and its own synchronizer are.
 */

#pragma once

#include <stdint.h>

#include <algorithm>
#include <deque>

#include "host/sim_bus.hpp"

namespace brio {

/// One line as an instance sees it: the wire, the filters, the
/// synchronizer.
struct SimI2cInput {
    struct Edge {
        uint64_t at;
        bool level;
    };
    bool raw = true;
    bool filtered = true;
    bool level = true;                  ///< what the state machines see
    uint64_t settles = SimBus::never;   ///< when a change has outlived the filters
    std::deque<Edge> coming{};

    /// Both ends agree, nothing under way: what PE clear leaves.
    void settle(bool wire) {
        raw = filtered = level = wire;
        settles = SimBus::never;
        coming.clear();
    }
    void wire(bool now_level, uint32_t filter) {
        raw = now_level;
        settles = raw == filtered ? SimBus::never : SimBus::now() + filter;
    }
    uint64_t next() const { return std::min(settles, coming.empty() ? SimBus::never : coming.front().at); }
};

} // namespace brio
