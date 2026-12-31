/*
 * usb_v4_sim_desk.hpp
 *
 * The desk of the USB suite of version 4 (usb_v4_suite.hpp) on a PC: the
 * block's model and the simulated host at the other end of its cable
 * (brio/host/sim_usb_v4.hpp), which carries out the suite's orders
 * (usb_sim_orders.hpp).
 */

#pragma once

#include <stdint.h>

#include "host/sim_usb_v4.hpp"

#include "sim_bench.hpp"
#include "usb_sim_orders.hpp"

namespace brio {

/// The suite's orders, carried out by this block's host.
using SimUsbOrders = SimUsbOrdersOf<SimUsbMachine>;

/// The desk. `tag` makes one of its own, its driver's static state fresh.
template <int tag = 0, bool words = true>
struct SimUsbDesk {
    using Chip = SimUsb<tag, words>;
    static constexpr SimUsbKernel source = SimUsbKernel::hsi48;
    using Clock = SimClock<48'000'000>;
    static constexpr Clock clock{};

    static uint32_t cycles() { return static_cast<uint32_t>(SimBus::now()); }
    /// Nobody waits for less than a microsecond.
    static void idle() {
        SimBus::advance(Clock::hz / 1'000'000u);
        SimUsbOrders::turn();
        if (loading && SimBus::now() >= steals_at) {
            SimUsbMachine::model().overruns = 1;
            steals_at = SimBus::now() + Clock::hz / 2'000u + SimBus::draw(Clock::hz / 1'000u);
            ++blocks;
        }
    }

    /// The load: other masters keep the packet memory from the block now and
    /// then, a packet in some twenty. Never within half a millisecond of the
    /// last time, some ten packets, so that the packet lost has gone through
    /// before the next is: a host gives a transfer up at the third loss in a
    /// row (USB 2.0 10.2.6), and rightly.
    static bool load(bool on) {
        loading = on;
        blocks = on ? 0u : blocks;
        steals_at = SimBus::now();
        if (!on) {
            SimUsbMachine::model().overruns = 0;   // one not met yet is not the next letter's
        }
        return true;
    }
    static uint32_t load_blocks() { return blocks; }

    using Host = SimUsbOrders;
    using Console = SimConsole;
    static inline bool loading = false;
    static inline uint32_t blocks = 0;
    static inline uint64_t steals_at = 0;
    static inline SimBench bench{};
    static inline SimTick tick{};

    /// The machine at time zero, the vector bound, the kernel begun.
    template <typename Suite>
    static void power(const SimPace& pace) {
        SimUsbMachine::reset(Clock::hz, pace);
        SimUsbOrders::reset();
        loading = false;
        tick.start(Clock::hz);
        SimBus::handler(Chip::irq, [] { Suite::isr(); });
        Suite::begin();
    }
};

} // namespace brio
