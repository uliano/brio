/*
 * usb_v4_sim_desk.hpp
 *
 * The desk of the USB suite of version 4 (usb_v4_suite.hpp) on a PC: the
 * block's model and the simulated host at the other end of its cable
 * (brio/host/sim_usb_v4.hpp), which carries out the suite's orders
 * (usb_v4_host.hpp) as test/st/usb_v4_host.py does on a computer.
 */

#pragma once

#include <stdint.h>

#include <algorithm>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "host/sim_usb_v4.hpp"

#include "sim_bench.hpp"
#include "usb_v4_host.hpp"

namespace brio {

/// The platform's millisecond, a device of the bus with no register.
struct SimTick {
    uint64_t every = 0;
    uint64_t at = SimBus::never;

    uint32_t read(uint32_t, uint8_t) { return 0; }
    void write(uint32_t, uint32_t, uint8_t) {}
    uint64_t next() const { return at; }
    void run() {
        at += every;
        ++HostPlatform::ticks;
    }
    void start(uint32_t hz) {
        every = hz / HostPlatform::ticks_per_second;
        at = every;
        SimBus::attach(*this);
    }
};

/// An echo under way.
struct SimUsbEcho {
    uint32_t bytes = 0;
    uint32_t size = 0;
    uint32_t seed = 0;
    uint32_t back = 0;
    UsbAnswer::Status status = UsbAnswer::Status::ok;
};

/// The suite's orders, carried out by the simulated host.
struct SimUsbOrders {
    using Status = UsbAnswer::Status;

    static SimUsbHost& host() { return SimUsbMachine::host(); }

    static std::vector<uint8_t> bytes(uint32_t seed, uint32_t n) {
        std::vector<uint8_t> v(n);
        for (uint32_t i = 0; i < n; ++i) {
            v[i] = UsbPattern::byte(seed, i);
        }
        return v;
    }
    static void done(Status status, uint32_t value = 0) { answer_ = UsbAnswer{status, value}; }
    static Status status(const SimUsbTransfer& t) {
        return t.end == SimUsbEnd::done ? Status::ok : t.end == SimUsbEnd::stalled ? Status::stalled : Status::failed;
    }
    /// A transfer's own end, and for bytes that came, whether they are
    /// `want`.
    static void judge(const SimUsbTransfer& t, const std::vector<uint8_t>& want) {
        if (t.end != SimUsbEnd::done) {
            done(status(t));
        } else if (t.in != want) {
            const auto at = std::mismatch(t.in.begin(), t.in.end(), want.begin(), want.end()).first - t.in.begin();
            done(Status::wrong, static_cast<uint32_t>(at));
        } else {
            done(Status::ok, static_cast<uint32_t>(want.size()));
        }
    }
    static void finish(SimUsbTransfer& t) { done(status(t), static_cast<uint32_t>(t.sent)); }

    static void order(UsbOrder what, uint32_t a = 0, uint32_t b = 0, uint32_t c = 0, uint32_t d = 0) {
        answer_.reset();
        waits_for_ = Waits::nothing;
        const auto endpoint = static_cast<uint8_t>(a & 15u);
        switch (what) {
            case UsbOrder::hello:
                done(Status::ok);
                break;
            case UsbOrder::open:
                waits_for_ = Waits::configured;
                break;
            case UsbOrder::out:
                host().out(endpoint, bytes(c, b), finish, d != 0u);
                break;
            case UsbOrder::in:
                host().in(endpoint, b + d, [want = bytes(c, b)](SimUsbTransfer& t) { judge(t, want); });
                break;
            case UsbOrder::echo:
                echo_ = {.bytes = b, .size = d, .seed = c, .back = 0, .status = Status::ok};
                for (uint32_t at = 0; at < b; at += d) {
                    std::vector<uint8_t> part(std::min(d, b - at));
                    for (uint32_t i = 0; i < part.size(); ++i) {
                        part[i] = UsbPattern::byte(c, at + i);
                    }
                    host().out(endpoint, part, nullptr);
                    host().in(static_cast<uint8_t>(a >> 4), part.size(), [part](SimUsbTransfer& t) {
                        if (echo_.status == Status::ok && (t.end != SimUsbEnd::done || t.in != part)) {
                            echo_.status = t.end != SimUsbEnd::done ? status(t) : Status::wrong;
                        }
                        echo_.back += static_cast<uint32_t>(part.size());
                        if (echo_.back >= echo_.bytes) {
                            done(echo_.status, echo_.back);
                        }
                    });
                }
                break;
            case UsbOrder::read:
                host().control({.request_type = 0xC1, .request = 1, .value = static_cast<uint16_t>(c), .index = 0,
                                .length = static_cast<uint16_t>(a)},
                               {}, [want = bytes(c, b)](SimUsbTransfer& t) { judge(t, want); });
                break;
            case UsbOrder::write:
                host().control({.request_type = 0x41, .request = 2, .value = static_cast<uint16_t>(c), .index = 0,
                                .length = static_cast<uint16_t>(a)},
                               bytes(c, a), finish);
                break;
            case UsbOrder::refuse:
                host().control({.request_type = 0xC1, .request = 99, .value = 0, .index = 0, .length = 8}, {}, finish);
                break;
            case UsbOrder::halt:
                host().control({.request_type = 0x02, .request = UsbRequest::set_feature, .value = 0,
                                .index = static_cast<uint16_t>(a), .length = 0},
                               {}, finish);
                break;
            case UsbOrder::clear:
                host().clear_halt(static_cast<uint8_t>(a), finish);
                break;
            case UsbOrder::configure:
                host().configure(static_cast<uint8_t>(a), finish);
                break;
            case UsbOrder::reset:
                host().reset_bus();
                waits_for_ = Waits::configured;
                break;
            case UsbOrder::suspend:
                // The host arms the device's wake-up first, and tells of the
                // order before the bus is silent.
                host().control({.request_type = 0x00, .request = UsbRequest::set_feature, .value = 1, .index = 0, .length = 0},
                               {}, [a](SimUsbTransfer& t) {
                                   host().suspend();
                                   wakes_at_ = a != 0u ? HostPlatform::ticks + a : 0u;
                                   finish(t);
                               });
                break;
        }
    }
    static std::optional<UsbAnswer> answer() {
        if (wakes_at_ != 0u && HostPlatform::ticks >= wakes_at_) {
            wakes_at_ = 0;
            host().resume();
        }
        if (waits_for_ == Waits::configured && host().configured()) {
            waits_for_ = Waits::nothing;
            done(Status::ok);
        }
        return std::exchange(answer_, std::nullopt);
    }
    /// A computer's own time goes by while the suite asks for nothing.
    static void turn() {
        if (wakes_at_ != 0u && HostPlatform::ticks >= wakes_at_) {
            wakes_at_ = 0;
            host().resume();
        }
    }
    static void reset() {
        answer_.reset();
        waits_for_ = Waits::nothing;
        wakes_at_ = 0;
    }

private:
    enum class Waits : uint8_t { nothing, configured };
    static inline std::optional<UsbAnswer> answer_{};
    static inline Waits waits_for_ = Waits::nothing;
    static inline uint32_t wakes_at_ = 0;
    static inline SimUsbEcho echo_{};
};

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
