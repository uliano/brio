/*
 * sim_pads.hpp
 *
 * The pads of a simulated chip and the wires between them: where a
 * driver's pad verbs act, and what carries a signal from one simulated
 * peripheral to another. It is the bench's jumpers on a PC.
 *
 *     brio::SimPads::reset();
 *     brio::SimPads::route('B', 3, 0, spi1.sck);      // AF0 on PB3 is SPI1's clock (the chip's table)
 *     brio::SimPads::route('B', 10, 5, spi2.sck);
 *     brio::SimPads::join({'B', 3}, {'B', 10});       // the jumper
 *
 * A pad is analog, an input, an output or handed to a peripheral by an
 * alternate function number; the pads joined together are one net. The
 * net's level is what a strong output says; with none, what a resistor off
 * the chip says (lean()); with none, what a pad's pull says;
 * with neither it floats, and here it keeps the level it had. Two outputs
 * that disagree are a breach (brio/host/sim_bus.hpp). A peripheral's end of
 * a pad is a SimSignal: the peripheral says whether it drives and at what
 * level, and is told when the level it sees moves. A signal no pad is
 * handed to reads low, which is what the STM32's inputs do (measured on the
 * SPI's NSS).
 *
 * A level changes at the instant the peripheral that drives it changes it:
 * no slew, no delay. A chip's pad types (brio/host/sim_chip.hpp) put the
 * cost of a register access on every verb; the test's own hands on a wire,
 * drive() and let_go(), take no time.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <algorithm>
#include <array>
#include <string>
#include <vector>

#include "host/sim_bus.hpp"

namespace brio {

/// A pad by its port's letter and its number.
struct SimPadName {
    char port = 0;
    uint8_t pin = 0;

    constexpr bool valid() const { return port >= 'A' && port <= 'P' && pin < 16u; }
    constexpr uint8_t index() const { return static_cast<uint8_t>((port - 'A') * 16 + pin); }
};

enum class SimPadMode : uint8_t { analog, input, output, function };
enum class SimPull : uint8_t { none, up, down };

/// A peripheral's end of one of its signals. The peripheral changes
/// `drives` and `level` through SimPads::update(); `seen` is what the wire
/// says to it, and `moved` is called when that changes.
struct SimSignal {
    const char* name = "";
    bool drives = false;
    bool level = false;
    bool seen = false;
    void (*moved)(void*) = nullptr;
    void* self = nullptr;
    std::vector<uint8_t> pads{};    ///< the pads handed to it now (SimPads keeps it)
};

namespace sim_detail {

struct Pad {
    SimPadMode mode = SimPadMode::analog;
    SimPull pull = SimPull::none;
    bool open_drain = false;
    bool out = false;
    bool held = false;          ///< by the test
    bool held_level = false;
    SimPull leans = SimPull::none;   ///< a resistor off the chip
    uint8_t net = 0;
    SimSignal* signal = nullptr;
};
/// Pads joined by jumpers, one level for all.
struct Net {
    std::vector<uint8_t> pads{};
    bool level = false;
    bool fighting = false;
    uint32_t rises = 0;
    uint32_t falls = 0;
};
struct Route {
    uint8_t pad;
    uint8_t function;
    SimSignal* signal;
};

} // namespace sim_detail

struct SimPads {
    SimPads() = delete;

    static constexpr size_t count = 256;

    /// Every pad analog and on a wire of its own, no signal routed.
    static void reset() {
        for (size_t i = 0; i < count; ++i) {
            pad_[i] = Pad{};
            net_[i] = Net{};
            net_[i].pads.push_back(static_cast<uint8_t>(i));
            pad_[i].net = static_cast<uint8_t>(i);
        }
        routes_.clear();
    }

    /// The chip's table: alternate function `function` on this pad is this
    /// signal.
    static void route(SimPadName at, uint8_t function, SimSignal& signal) {
        signal.pads.clear();
        signal.drives = signal.level = signal.seen = false;
        routes_.push_back({at.index(), function, &signal});
    }

    /// A jumper between two pads.
    static void join(SimPadName a, SimPadName b) {
        const uint8_t to = pad_[a.index()].net;
        const uint8_t from = pad_[b.index()].net;
        if (to == from) {
            return;
        }
        for (const uint8_t p : net_[from].pads) {
            pad_[p].net = to;
            net_[to].pads.push_back(p);
        }
        net_[from].pads.clear();
        settle(to);
    }

    // ---- what a pad's registers do ------------------------------------------

    static void configure(SimPadName at, SimPadMode mode, SimPull pull, bool open_drain, uint8_t function) {
        const uint8_t i = at.index();
        Pad& p = pad_[i];
        SimSignal* const before = p.signal;
        p.mode = mode;
        p.pull = pull;
        p.open_drain = open_drain;
        p.signal = mode == SimPadMode::function ? routed(i, function) : nullptr;
        if (mode == SimPadMode::function && p.signal == nullptr) {
            SimBus::breach("no signal of the model on " + name(i) + " at alternate function " +
                           std::to_string(function));
        }
        if (before != p.signal) {
            if (before != nullptr) {
                std::erase(before->pads, i);
                if (before->pads.empty()) {
                    see(*before, false);
                }
            }
            if (p.signal != nullptr) {
                p.signal->pads.push_back(i);
            }
        }
        settle(p.net);
        if (p.signal != nullptr) {
            see(*p.signal, net_[p.net].level);
        }
    }
    static void output_level(SimPadName at, bool level) {
        pad_[at.index()].out = level;
        settle(pad_[at.index()].net);
    }
    static bool output_level(SimPadName at) { return pad_[at.index()].out; }
    static SimPadMode mode(SimPadName at) { return pad_[at.index()].mode; }
    static bool level(SimPadName at) { return net_[pad_[at.index()].net].level; }
    /// What the pad would read under a pull-up of the peripheral's own (a
    /// tamper input's precharge): high, unless something drives it low.
    static bool pulled_up_level(SimPadName at) {
        for (const uint8_t i : net_[pad_[at.index()].net].pads) {
            const Pad& p = pad_[i];
            if ((p.held && !p.held_level) || (p.mode == SimPadMode::output && !p.out) ||
                (p.mode == SimPadMode::function && p.signal != nullptr && p.signal->drives && !p.signal->level)) {
                return false;
            }
        }
        return true;
    }

    // ---- what the test does to a wire ---------------------------------------

    /// Hold the pad's wire at a level, as a strong output of something off
    /// the chip.
    static void drive(SimPadName at, bool level) {
        Pad& p = pad_[at.index()];
        p.held = true;
        p.held_level = level;
        settle(p.net);
    }
    static void let_go(SimPadName at) {
        pad_[at.index()].held = false;
        settle(pad_[at.index()].net);
    }
    /// A resistor off the chip that pulls the pad's wire: stronger than any
    /// pad's own pull, weaker than any output.
    static void lean(SimPadName at, SimPull to) {
        pad_[at.index()].leans = to;
        settle(pad_[at.index()].net);
    }
    /// How many times the pad's wire went up and went down since reset().
    static uint32_t rises(SimPadName at) { return net_[pad_[at.index()].net].rises; }
    static uint32_t falls(SimPadName at) { return net_[pad_[at.index()].net].falls; }

    // ---- what a peripheral does ---------------------------------------------

    static void update(SimSignal& signal, bool drives, bool level) {
        if (signal.drives == drives && signal.level == level) {
            return;
        }
        signal.drives = drives;
        signal.level = level;
        for (size_t i = 0; i < signal.pads.size(); ++i) {
            settle(pad_[signal.pads[i]].net);
        }
    }

private:
    using Pad = sim_detail::Pad;
    using Net = sim_detail::Net;
    using Route = sim_detail::Route;

    static std::string name(uint8_t pad) {
        return std::string("P") + static_cast<char>('A' + pad / 16u) + std::to_string(pad % 16u);
    }
    static SimSignal* routed(uint8_t pad, uint8_t function) {
        for (const Route& r : routes_) {
            if (r.pad == pad && r.function == function) {
                return r.signal;
            }
        }
        return nullptr;
    }
    static void see(SimSignal& signal, bool level) {
        if (signal.seen != level) {
            signal.seen = level;
            if (signal.moved != nullptr) {
                signal.moved(signal.self);
            }
        }
    }

    /// What an open drain never says is "high".
    static void say(const Pad& p, bool level, bool& low, bool& high) {
        if (!level) {
            low = true;
        } else if (!p.open_drain) {
            high = true;
        }
    }
    static void settle(uint8_t which) {
        Net& net = net_[which];
        bool low = false;
        bool high = false;
        bool up = false;
        bool down = false;
        SimPull leans = SimPull::none;
        for (const uint8_t i : net.pads) {
            const Pad& p = pad_[i];
            if (p.mode == SimPadMode::output) {
                say(p, p.out, low, high);
            } else if (p.mode == SimPadMode::function && p.signal != nullptr && p.signal->drives) {
                say(p, p.signal->level, low, high);
            }
            if (p.held) {
                (p.held_level ? high : low) = true;
            }
            up = up || (p.mode != SimPadMode::analog && p.pull == SimPull::up);
            down = down || (p.mode != SimPadMode::analog && p.pull == SimPull::down);
            leans = p.leans != SimPull::none ? p.leans : leans;
        }
        if (leans != SimPull::none) {
            up = leans == SimPull::up;
            down = !up;
        }
        if (low && high) {
            if (!net.fighting) {
                net.fighting = true;
                SimBus::breach("two outputs disagree on the wire of " + name(net.pads.front()));
            }
        } else {
            net.fighting = false;
        }
        const bool level = low ? false : high ? true : up != down ? up : net.level;
        if (level == net.level) {
            return;
        }
        net.level = level;
        ++(level ? net.rises : net.falls);
        for (size_t k = 0; k < net.pads.size(); ++k) {
            const Pad& p = pad_[net.pads[k]];
            if (p.signal != nullptr) {
                see(*p.signal, net.level);
            }
        }
    }

    static inline std::array<Pad, count> pad_{};
    static inline std::array<Net, count> net_{};
    static inline std::vector<Route> routes_{};
};

} // namespace brio
