/*
 * otg_v1_sim_desk.hpp
 *
 * The desk of the OTG core's suite (otg_v1_suite.hpp) on a PC: the core's
 * model and the simulated host at the other end of its cable
 * (brio/host/sim_otg_v1.hpp), which carries out the suite's orders
 * (usb_sim_orders.hpp).
 */

#pragma once

#include <stdint.h>

#include "host/sim_otg_v1.hpp"

#include "sim_bench.hpp"
#include "usb_sim_orders.hpp"

namespace brio {

/// The suite's orders, carried out by this core's host.
using SimOtgOrders = SimUsbOrdersOf<SimOtgMachine>;

/// The desk: a core of `kind` under an AHB at `rate`. `tag` makes one of its
/// own, its driver's static state fresh.
template <int tag = 0, SimOtgKind kind = sim_otg_fs, uint32_t rate = 96'000'000>
struct SimOtgDesk {
    using Chip = SimOtg<tag, kind>;
    using Clock = SimClock<rate>;
    static constexpr Clock clock{};

    static uint32_t cycles() { return static_cast<uint32_t>(SimBus::now()); }
    /// Nobody waits for less than a microsecond.
    static void idle() {
        SimBus::advance(rate / 1'000'000u);
        SimOtgOrders::turn();
        if (loading && SimBus::now() >= steals_at) {
            const bool was = Chip::Interrupts::enabled(Chip::irq);
            SimBus::disable(Chip::irq);
            SimBus::advance(SimBus::draw(rate / 1'000'000u * 600u));
            if (was) {
                SimBus::enable(Chip::irq);
            }
            steals_at = SimBus::now() + SimBus::draw(rate / 5'000u);
            ++blocks;
        }
    }

    /// The load: something else keeps the core from the vector, for up to
    /// 600 us at a time and most of the time. Eight packets take some 400 on
    /// the wire, so the receptions armed run out now and then.
    static bool load(bool on) {
        loading = on;
        blocks = on ? 0u : blocks;
        steals_at = SimBus::now();
        return true;
    }
    static uint32_t load_blocks() { return blocks; }

    /// The processor asleep until the core's line is pending or the
    /// millisecond comes. With `core_sleeps` the core has no clock meanwhile,
    /// as a chip's table may leave it.
    static void sleep() {
        const uint32_t tick = HostPlatform::ticks;
        SimOtgMachine::model().deaf(core_sleeps);
        while (!Chip::Interrupts::pending(Chip::irq) && HostPlatform::ticks == tick) {
            SimBus::advance(rate / 1'000'000u);
            SimOtgOrders::turn();
        }
        SimOtgMachine::model().deaf(false);
    }
    static inline bool core_sleeps = false;

    using Host = SimOtgOrders;
    using Console = SimConsole;
    static inline bool loading = false;
    static inline uint32_t blocks = 0;
    static inline uint64_t steals_at = 0;
    static inline SimBench bench{};
    static inline SimTick tick{};

    /// The machine at time zero, the vector bound, the kernel begun.
    template <typename Suite>
    static void power(const SimPace& pace) {
        SimOtgMachine::reset(rate, kind, pace);
        SimOtgOrders::reset();
        loading = false;
        tick.start(rate);
        SimBus::handler(Chip::irq, [] { Suite::isr(); });
        Suite::begin();
    }
};

} // namespace brio
