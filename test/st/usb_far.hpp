/*
 * usb_far.hpp
 *
 * The USB class the suites of ST's USB device blocks (usb_v4_suite.hpp,
 * otg_v1_suite.hpp) put on the bus: one vendor's interface with an endpoint
 * of every kind the drivers claim, so that each way a packet can travel
 * through a block has a pipe of its own.
 *
 *     1 OUT, bulk
 *     2 IN, bulk
 *     3 OUT and IN, bulk
 *     `slow_in` IN, interrupt     packets of 16
 *     `slow_out` OUT, interrupt   packets of 32
 *
 * The two interrupt endpoints' numbers are the block's to choose: 4 and 5
 * where an IN and an OUT of one number share a register, so that 1 and 2 stay
 * alone on theirs (version 4); 1 and 2 where a block has four numbers in all
 * (the OTG core).
 *
 * An OUT pipe checks its bytes against a seed's (UsbPattern) or sends each
 * packet back on an IN pipe; an IN pipe sends a seed's bytes. Its half that
 * runs in the vector is this class's own; the letters set it up from the
 * main context with the controller's line off (UsbFar::Hold), which
 * is what keeps the two apart.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <array>
#include <span>

#include "util/usb/device.hpp"
#include "util/usb/usb_device.hpp"

#include "usb_host.hpp"

namespace brio {

template <typename Controller, typename P, uint8_t slow_in_number, uint8_t slow_out_number>
struct UsbFar {
    using Platform = P;
    using Hold = typename Controller::LineGuard;

    static constexpr uint8_t interface = 0;
    static constexpr uint8_t slow_in = slow_in_number;
    static constexpr uint8_t slow_out = slow_out_number;
    static constexpr uint8_t numbers = 6;
    static_assert(slow_in < numbers && slow_out < numbers && slow_in != 2u && slow_in != 3u && slow_out != 1u && slow_out != 3u);
    static constexpr uint16_t interrupt_in = 16;
    static constexpr uint16_t interrupt_out = 32;

    static constexpr auto descriptors = usb_concat(
        usb_interface_descriptor(interface, 6, 0xFF, 0, 0),
        usb_endpoint_descriptor(usb_ep_out(1), UsbEndpointType::bulk, 64),
        usb_endpoint_descriptor(usb_ep_in(2), UsbEndpointType::bulk, 64),
        usb_endpoint_descriptor(usb_ep_out(3), UsbEndpointType::bulk, 64),
        usb_endpoint_descriptor(usb_ep_in(3), UsbEndpointType::bulk, 64),
        usb_endpoint_descriptor(usb_ep_in(slow_in), UsbEndpointType::interrupt, interrupt_in, 1),
        usb_endpoint_descriptor(usb_ep_out(slow_out), UsbEndpointType::interrupt, interrupt_out, 1));

    // ---- an OUT pipe ------------------------------------------------------------
    struct Out {
        uint32_t seed = 0;
        uint32_t bytes = 0;       ///< received
        uint32_t packets = 0;
        uint32_t empty = 0;       ///< packets with nothing in them
        uint32_t wrong = 0;       ///< bytes that are not the seed's
        uint8_t armed = 0;        ///< receptions the controller holds
        uint8_t held = 0;         ///< of them, those it said it holds behind a halt
        uint8_t refused = 0;
        bool closed = false;      ///< no reception is armed any more
        uint32_t halt_at = 0;     ///< the packet at which the device halts the endpoint itself, or 0
        uint8_t back = 0;         ///< the IN pipe each packet goes back on, or 0
        // packets on their way back
        std::array<std::array<uint8_t, 64>, Controller::out_slots> kept{};
        std::array<uint8_t, Controller::out_slots> length{};
        uint8_t first = 0;
        uint8_t waiting = 0;
    };
    // ---- an IN pipe -------------------------------------------------------------
    struct In {
        uint32_t seed = 0;
        uint32_t at = 0;
        uint32_t bytes = 0;       ///< to send
        uint32_t packets = 0;     ///< the host took
        uint8_t refused = 0;
        uint8_t held = 0;
        bool zero = false;        ///< whole packets closed by an empty one
        bool busy = false;
        uint8_t from = 0;         ///< the OUT pipe whose packets it returns, or 0
    };

    static Out& out(uint8_t n) { return out_[n]; }
    static In& in(uint8_t n) { return in_[n]; }

    /// A letter's orders to a pipe, inside a Hold. With `halt_at` the
    /// device halts the endpoint in the vector that takes that packet.
    static void expect(uint8_t n, uint32_t seed, uint32_t halt_at = 0) {
        const uint8_t armed = out_[n].armed;
        const bool closed = out_[n].closed;
        out_[n] = {};
        out_[n].seed = seed;
        out_[n].armed = armed;
        out_[n].closed = closed;
        out_[n].halt_at = halt_at;
    }
    /// One reception on a closed pipe that has none.
    static void arm_one(uint8_t n) { submit_one(n); }
    /// No reception armed past the ones that stand; and again.
    static void close_pipe(uint8_t n, bool closed) {
        out_[n].closed = closed;
        arm(n);
    }
    static void send(uint8_t n, uint32_t bytes, uint32_t seed, bool zero = false) {
        in_[n] = {};
        in_[n].seed = seed;
        in_[n].bytes = bytes;
        in_[n].zero = zero;
        next(n);
    }
    static void send_back(uint8_t from, uint8_t on) {
        expect(from, 0);
        out_[from].back = on;
        in_[on] = {};
        in_[on].from = from;
    }

    // ---- the control half, the device's dispatch ---------------------------------
    static constexpr uint8_t request_read = 1;     ///< wValue bytes of the seed wValue
    static constexpr uint8_t request_write = 2;    ///< bytes of the seed wValue
    static inline uint32_t writes = 0;
    static inline uint32_t write_bytes = 0;
    static inline uint32_t write_wrong = 0;

    static bool owns_interface(uint8_t i) { return i == interface; }
    static bool owns_endpoint(uint8_t address) {
        return address == 0x01u || address == 0x82u || address == 0x03u || address == 0x83u ||
               address == usb_ep_in(slow_in) || address == usb_ep_out(slow_out);
    }
    static UsbControlAnswer control(const UsbSetup& s) {
        if (s.request == request_read && s.device_to_host() && s.value <= answer_.size()) {
            for (uint32_t i = 0; i < s.value; ++i) {
                answer_[i] = UsbPattern::byte(s.value, i);
            }
            return UsbControlAnswer::send({answer_.data(), s.value});
        }
        if (s.request == request_write && !s.device_to_host()) {
            if (s.length == 0u) {
                ++writes;
                return UsbControlAnswer::ack();
            }
            return UsbControlAnswer::receive(s.length);
        }
        return UsbControlAnswer::stall();
    }
    static UsbControlAnswer control_data(const UsbSetup& s, std::span<const uint8_t> data) {
        ++writes;
        write_bytes += static_cast<uint32_t>(data.size());
        for (uint32_t i = 0; i < data.size(); ++i) {
            write_wrong += data[i] != UsbPattern::byte(s.value, i) ? 1u : 0u;
        }
        return UsbControlAnswer::ack();
    }
    static void control_reset() {}
    static void close() {}

    // ---- the data half, the vector ------------------------------------------------
    static bool configure() {
        const bool claimed = Controller::configure_endpoint(usb_ep_out(1), UsbEndpointType::bulk, 64) &&
                             Controller::configure_endpoint(usb_ep_in(2), UsbEndpointType::bulk, 64) &&
                             Controller::configure_endpoint(usb_ep_out(3), UsbEndpointType::bulk, 64) &&
                             Controller::configure_endpoint(usb_ep_in(3), UsbEndpointType::bulk, 64) &&
                             Controller::configure_endpoint(usb_ep_in(slow_in), UsbEndpointType::interrupt, interrupt_in) &&
                             Controller::configure_endpoint(usb_ep_out(slow_out), UsbEndpointType::interrupt, interrupt_out);
        if (claimed) {
            for (const uint8_t n : {uint8_t{1}, uint8_t{3}, slow_out}) {
                arm(n);
            }
        }
        return claimed;
    }
    static void reset() {
        out_ = {};
        in_ = {};
        suspended = false;
    }
    static void suspend(bool on) { suspended = on; }
    static inline bool suspended = false;

    static void in_done(uint8_t n) {
        In& p = in_[n];
        ++p.packets;
        p.busy = false;
        if (p.from != 0u) {
            Out& o = out_[p.from];
            o.first = slot(o.first + 1u);
            --o.waiting;
            give_back(p.from);
            arm(p.from);
        } else {
            next(n);
        }
    }
    static void out_done(uint8_t n, std::span<const uint8_t> data) {
        Out& p = out_[n];
        --p.armed;
        ++p.packets;
        p.empty += data.empty() ? 1u : 0u;
        if (p.back != 0u) {
            if (p.waiting >= p.kept.size()) {
                ++p.wrong;   // a packet more than was armed for
                return;
            }
            const uint8_t to = slot(p.first + p.waiting);
            memcpy(p.kept[to].data(), data.data(), data.size());
            p.length[to] = static_cast<uint8_t>(data.size());
            ++p.waiting;
            p.bytes += static_cast<uint32_t>(data.size());
            give_back(n);
        } else {
            for (const uint8_t b : data) {
                p.wrong += b != UsbPattern::byte(p.seed, p.bytes) ? 1u : 0u;
                ++p.bytes;
            }
        }
        if (p.halt_at != 0u && p.packets == p.halt_at) {
            Controller::stall(usb_ep_out(n), true);
        }
        arm(n);
    }
    static void out_lost(uint8_t) {}
    static void serve() {}

private:
    static constexpr uint16_t most_out(uint8_t n) { return n == slow_out ? interrupt_out : uint16_t{64}; }
    static constexpr uint16_t most_in(uint8_t n) { return n == slow_in ? interrupt_in : uint16_t{64}; }
    static constexpr uint8_t slot(uint32_t n) { return static_cast<uint8_t>(n % Controller::out_slots); }

    static void arm(uint8_t n) {
        Out& p = out_[n];
        while (!p.closed && p.armed + p.waiting < Controller::out_slots) {
            if (!submit_one(n)) {
                return;
            }
        }
    }
    static bool submit_one(uint8_t n) {
        Out& p = out_[n];
        const UsbSubmit s = Controller::submit_out(n, most_out(n));
        if (s == UsbSubmit::refused) {
            ++p.refused;
            return false;
        }
        p.held = static_cast<uint8_t>(p.held + (s == UsbSubmit::held ? 1u : 0u));
        ++p.armed;
        return true;
    }
    static void next(uint8_t n) {
        In& p = in_[n];
        if (p.busy) {
            return;
        }
        const uint32_t left = p.bytes - p.at;
        if (left == 0u && !p.zero) {
            return;
        }
        const uint32_t size = left < most_in(n) ? left : most_in(n);
        if (size < most_in(n)) {
            p.zero = false;   // a short packet ends the run by itself
        }
        std::array<uint8_t, 64> packet;
        for (uint32_t i = 0; i < size; ++i) {
            packet[i] = UsbPattern::byte(p.seed, p.at + i);
        }
        submit(n, {packet.data(), size});
        p.at += size;
    }
    static void give_back(uint8_t from) {
        Out& o = out_[from];
        if (o.waiting != 0u && !in_[o.back].busy) {
            submit(o.back, {o.kept[o.first].data(), o.length[o.first]});
        }
    }
    static void submit(uint8_t n, std::span<const uint8_t> packet) {
        In& p = in_[n];
        p.busy = true;
        const UsbSubmit s = Controller::submit_in(n, packet);
        p.held = static_cast<uint8_t>(p.held + (s == UsbSubmit::held ? 1u : 0u));
        p.refused = static_cast<uint8_t>(p.refused + (s == UsbSubmit::refused ? 1u : 0u));
    }

    static inline std::array<Out, numbers> out_{};
    static inline std::array<In, numbers> in_{};
    static inline std::array<uint8_t, 256> answer_{};
};

} // namespace brio
