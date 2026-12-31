/*
 * usb_sim_orders.hpp
 *
 * The orders of a USB suite (usb_host.hpp) carried out by the simulated host
 * (brio/host/sim_usb_host.hpp), as test/st/usb_host.py carries them out on a
 * computer; and the platform's millisecond on the simulated bus.
 */

#pragma once

#include <stdint.h>

#include <algorithm>
#include <optional>
#include <utility>
#include <vector>

#include "host/sim_bus.hpp"
#include "host/sim_usb_host.hpp"

#include "sim_bench.hpp"
#include "usb_host.hpp"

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

/// The suite's orders, carried out by the host of a simulated machine:
/// `Machine::host()`, a SimUsbHostOf<> its block.
template <typename Machine>
struct SimUsbOrdersOf {
    using Status = UsbAnswer::Status;

    static auto& host() { return Machine::host(); }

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

} // namespace brio
