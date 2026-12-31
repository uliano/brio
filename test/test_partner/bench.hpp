// The PC's harness for test_partner: the partner's model on its ten nets,
// a pad of the board under test on every net, and the counting of cycles.

#pragma once

#include <doctest.h>

#include <stdint.h>

#include <initializer_list>
#include <string>
#include <vector>

#include "host/sim_bus.hpp"
#include "host/sim_pads.hpp"
#include "partner/fault.hpp"
#include "partner/i2c.hpp"
#include "partner/level.hpp"
#include "partner/recorder.hpp"
#include "partner/sim_chip.hpp"
#include "partner/spi.hpp"
#include "partner/uart.hpp"
#include "partner/wave.hpp"

using Board = partner::SimBoard;

// The roles where the partner puts them: PIO0 the instruments, PIO1 the ends
// of the links, PIO2 the I2C's. The ear has the quadrature's place, and the
// I2C's target the whole block the controller has a part of.
using R = partner::Recorder<Board, 0, 0, 0>;
using F = partner::Fault<Board, 0, 1>;
using W = partner::Wave<Board, 0, 2>;
using Q = partner::Quadrature<Board, 0, 3, 1>;
using UT = partner::UartTx<Board, 1, 0, 2>;
using UR = partner::UartRx<Board, 1, 1, 3>;
using SC = partner::SpiClient<Board, 1, 2, 4, 5>;
using SH = partner::SpiHost<Board, 1, 3, 6, 7>;
using IE = partner::I2cEar<Board, 0, 3, 1>;
using IT = partner::I2cTarget<Board, 2, 8, 9>;
using IH = partner::I2cHost<Board, 2, 3, 10, 11>;
using L = partner::Level<Board>;

inline void release_all() {
    R::release();
    F::release();
    W::release();
    Q::release();
    UT::release();
    UR::release();
    SC::release();
    SH::release();
    IE::release();
    IT::release();
    IH::release();
    L::release();
}

/// The bus at sixteen cycles to one of the partner's.
inline constexpr brio::SimPioPace fine{.sys_hz = Board::sys_hz, .bus_hz = 16u * Board::sys_hz};

/// The pads' time is one figure that no document gives and the model takes from
/// measurements of other chips on other wires (sim_pio_measured_pads_ps, 14
/// ns). So every case that has it runs with these three, and its verdicts are
/// taken far enough from a ceiling that none turns on which one is right.
inline constexpr uint32_t pads_times[]{12'000, brio::sim_pio_measured_pads_ps, 16'000};
/// What a client may take besides, from its clock to its output, where a
/// verdict of "wrong" needs one that is not instant.
inline constexpr uint32_t slow_client_ps = 10'000;

inline bool powered = false;

inline void forget_traces();

/// Everything of the test before put away, then the partner at power-on
/// beside whatever `others` attaches.
template <typename Others>
void power_with(const brio::SimPioPace& pace, Others others) {
    if (powered) {
        release_all();
    }
    others();
    forget_traces();
    brio::SimPio::reset(pace);
    powered = true;
    partner::Nets<Board>::open();
}
inline void power(const brio::SimPioPace& pace = {}) {
    power_with(pace, [] {
        brio::SimBus::reset();
        brio::SimPads::reset();
    });
}

inline void clean() {
    for (const std::string& b : brio::SimBus::take_breaches()) {
        FAIL_CHECK(b);
    }
}

// ---- the board's side of a net -----------------------------------------------

/// The board's pad on a net when no ST instance is there: port 'M'.
inline brio::SimPadName board_pad(partner::Net n) {
    const brio::SimPadName pad{'M', partner::number(n)};
    brio::SimPads::join(brio::SimPio::pad(partner::pad_of(n)), pad);
    return pad;
}
inline void board(partner::Net n, bool level) { brio::SimPads::drive(board_pad(n), level); }
inline void unboard(partner::Net n) { brio::SimPads::let_go(board_pad(n)); }
inline void pulled(partner::Net n, bool up) {
    brio::SimPads::configure(board_pad(n), brio::SimPadMode::input, up ? brio::SimPull::up : brio::SimPull::down, false, 0);
}
inline bool wire(partner::Net n) { return brio::SimPads::level(brio::SimPio::pad(partner::pad_of(n))); }

/// Nothing of the partner drives or pulls any net: a weak pull of the
/// board's moves each both ways.
inline bool let_go() {
    for (uint8_t i = 0; i < partner::net_count; ++i) {
        const partner::Net n = static_cast<partner::Net>(i);
        for (const bool up : {true, false}) {
            pulled(n, up);
            if (wire(n) != up) {
                return false;
            }
        }
        brio::SimPads::configure(board_pad(n), brio::SimPadMode::analog, brio::SimPull::none, false, 0);
    }
    return true;
}

// ---- time ---------------------------------------------------------------------

inline void cycles(uint64_t n) { brio::SimPio::run(n); }
/// The bus cycle at which the net has this level, looked for at every one for
/// `most` cycles of the partner.
inline uint64_t when(partner::Net n, bool level, uint32_t most) {
    const uint64_t until = brio::SimPio::edges() + most;
    while (wire(n) != level) {
        if (brio::SimPio::edges() > until) {
            FAIL_CHECK("the net never went to that level");
            return 0;
        }
        brio::SimBus::advance(1);
    }
    return brio::SimBus::now();
}
/// The net's level at each cycle of the partner, the bus in step with it.
inline std::string levels(partner::Net n, uint32_t count) {
    std::string s;
    while (count-- != 0u) {
        s += wire(n) ? '1' : '0';
        cycles(1);
    }
    return s;
}

inline std::vector<uint32_t> frames(std::initializer_list<uint32_t> v) { return v; }
inline std::vector<uint16_t> chars(std::initializer_list<uint16_t> v) { return v; }

// ---- a wire written down -------------------------------------------------------

/// The changes of one net from its making on, each at its bus cycle, kept by
/// the wire itself: what the role's verbs cost while they are asked does not
/// move them. One at a time, on a pad of its own, port 'L'.
struct Trace {
    bool first = false;
    std::vector<uint64_t> at{};

    explicit Trace(partner::Net n) : first(wire(n)) {
        const brio::SimPadName pad{'L', ++taken_};
        brio::SimPads::route(pad, 1, signal_);
        signal_.seen = first;
        signal_.self = this;
        signal_.moved = [](void* self) { static_cast<Trace*>(self)->at.push_back(brio::SimBus::now()); };
        brio::SimPads::join(brio::SimPio::pad(partner::pad_of(n)), pad);
        brio::SimPads::configure(pad, brio::SimPadMode::function, brio::SimPull::none, false, 1);
        at.clear();
    }
    ~Trace() { signal_.moved = nullptr; }
    Trace(const Trace&) = delete;
    Trace& operator=(const Trace&) = delete;

    /// The level just before bus cycle `t`.
    bool level(double t) const {
        bool l = first;
        for (const uint64_t e : at) {
            if (static_cast<double>(e) >= t) {
                break;
            }
            l = !l;
        }
        return l;
    }
    static void forget() { taken_ = 0; }

private:
    static inline uint8_t taken_ = 0;       // pads of 'L' used since power()
    static inline brio::SimSignal signal_{};
};
/// The partner runs until this is so, `most` cycles at the longest.
template <typename Until>
void run_until(uint32_t most, Until until) {
    const uint64_t end = brio::SimPio::edges() + most;
    while (!until()) {
        if (brio::SimPio::edges() > end) {
            FAIL_CHECK("what was waited for never came");
            return;
        }
    }
}
inline void forget_traces() { Trace::forget(); }
