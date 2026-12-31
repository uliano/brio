// The LEVEL: one net driven, pulled, let go of or read by the partner's
// processor. It takes nothing of a PIO block, and it is no program: each
// verb acts at once, on the instant of the call.

#pragma once

#include <stdint.h>

#include "nets.hpp"

namespace partner {

template <Chip C>
struct Level {
    Level() = delete;
    static constexpr uint8_t who = 0xF0;   ///< past every machine's number in Nets

    /// The net at a level until let_go(); false when a program drives it.
    static bool drive(Net net, bool level) {
        if (!Nets<C>::claim(bit_of(net), who)) {
            return false;
        }
        C::drive(pad_of(net), level);
        return true;
    }
    /// The pad's own pull on the net, 32 to 86 kilohms up and 36 to 113 down
    /// at 3.3 V (the data sheet's electrical characteristics, 14.9): enough
    /// for a net nobody drives, too weak for a bus.
    static bool pull(Net net, bool up) {
        if (!Nets<C>::claim(bit_of(net), who)) {
            return false;
        }
        C::input(pad_of(net), up ? Pull::up : Pull::down);
        return true;
    }
    /// Neither driven nor pulled; another role may take it.
    static bool let_go(Net net) {
        if (!Nets<C>::claim(bit_of(net), who)) {
            return false;
        }
        Nets<C>::let_go(net);
        return true;
    }
    static bool read(Net net) { return Nets<C>::read(net); }
    /// Every net this role holds.
    static void release() { Nets<C>::give_back(who); }
};

} // namespace partner
