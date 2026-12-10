/*
 * sim_usb.hpp
 *
 * A UsbController (util/usb/device.hpp: the concept a USB device
 * controller meets for brio's device stack) made of RAM: the host tests
 * play the host against it, one packet at a time, and read back what
 * the device answered (docs/design/usb.md). It models what a controller
 * shows the stack - one packet offered per endpoint and direction, the
 * setup packet, the reset, the address, the stall bits, the completion
 * events - and nothing of the wire.
 *
 * The smallest use, as test/test_usb spells it: the stack named over
 * SimUsb, then a control read played packet by packet, the stack's
 * isr() run after each as the vector would:
 *
 *     using Cdc = UsbCdcAcm<SimUsb, HostPlatform, 0, 1, 2, 256, 256>;
 *     using Device = UsbDevice<SimUsb, Descriptors, Cdc>;
 *
 *     SimUsb::host_setup(s);              // the setup stage
 *     Device::isr();
 *     const auto packet = SimUsb::host_in(0);   // an IN token; empty = NAK
 *     Device::isr();
 *     (void)SimUsb::host_out(0, {});      // the status stage
 *     Device::isr();
 *
 * Contexts: a single-threaded test, which is the host on the bus and the
 * core that takes the controller's interrupt at once. Nothing waits;
 * every packet is a copy into or out of the controller's own buffers.
 *
 * The test's verbs (the host's side): `host_setup(packet)` delivers a
 * setup packet (the controller marks the event); `host_in(number)`
 * takes the packet the device offered on an IN endpoint, if any
 * (empty optional = NAK: nothing was offered); `host_out(number,
 * bytes)` delivers a packet on an OUT endpoint if one was armed
 * (false = NAK); `host_reset()`. After each, the test runs the
 * stack's isr() as the vector would. A control transfer is then a
 * script of these: setup, a few host_in, a host_out of zero bytes as
 * the status stage. `overwrites` chooses what a second submit_in() over
 * a packet the host has not taken does: refused (the default), or the
 * packet replaced. `keeps_offers` chooses what a setup packet does to what
 * endpoint zero had offered: withdrawn (the default), or left standing, as
 * the RP2040's and the RP2350's do.
 */

#pragma once

#include <stdint.h>
#include <string.h>

#include <array>
#include <optional>
#include <span>
#include <vector>

#include "util/usb/device.hpp"

namespace brio {

struct SimUsb {
    SimUsb() = delete;

    static constexpr uint8_t endpoint_count = 16;

    struct Endpoint {
        bool configured = false;
        UsbEndpointType type = UsbEndpointType::control;
        uint16_t max = 64;
        bool stalled = false;
        bool offered = false;       // IN: a packet waits for the host; OUT: armed for the host's packet
        std::vector<uint8_t> data;  // IN: the offered packet; OUT: the received one
        uint16_t out_max = 0;
    };

    // ---- the UsbController contract ---------------------------------------------------
    static void connect(bool on) { pulled_up = on; }
    static void set_address(uint8_t a) { address = a; }
    /// A claim allocates as the STM32F4's OTG core does: an IN claim takes a
    /// FIFO slice of its own whether or not the endpoint was claimed already
    /// (stm32f4/usb.hpp's configure_endpoint()), refused once
    /// `in_slice_budget` slices are taken, and only deconfigure_endpoints()
    /// gives them back. A claim over a live endpoint is counted.
    static bool configure_endpoint(uint8_t addr, UsbEndpointType type, uint16_t max) {
        const uint8_t n = usb_ep_number(addr);
        if (n == 0u || n >= endpoint_count || max > 64u || refuse_configure) {
            return false;
        }
        if (usb_ep_is_in(addr)) {
            if (in_slices >= in_slice_budget) {
                return false;
            }
            ++in_slices;
        }
        Endpoint& e = ep(addr);
        if (e.configured) {
            ++claims_over_live;
        }
        e = Endpoint{};
        e.configured = true;
        e.type = type;
        e.max = max;
        ++configured_count;
        return true;
    }
    static void deconfigure_endpoints() {
        for (uint8_t n = 1; n < endpoint_count; ++n) {
            in_[n] = Endpoint{};
            out_[n] = Endpoint{};
        }
        in_slices = 0;
        ++deconfigures;
    }
    static void stall(uint8_t addr, bool on) {
        ep(addr).stalled = on;
        if (on) {
            ++stalls;
        }
    }
    static bool stalled(uint8_t addr) { return ep(addr).stalled; }
    static bool submit_in(uint8_t n, std::span<const uint8_t> data) {
        if (n >= endpoint_count || (n != 0u && !in_[n].configured) || data.size() > 64u) {
            return false;
        }
        Endpoint& e = in_[n];
        if (e.offered) {
            ++double_submits;
            if (!overwrites) {
                return false;
            }
        }
        e.data.assign(data.begin(), data.end());
        e.offered = true;
        return true;
    }
    static bool submit_out(uint8_t n, uint16_t max) {
        if (n >= endpoint_count || (n != 0u && !out_[n].configured) || max > 64u) {
            return false;
        }
        Endpoint& e = out_[n];
        if (e.offered) {
            ++double_submits;
            return false;
        }
        e.offered = true;
        e.out_max = max;
        return true;
    }
    static std::span<const uint8_t> out_data(uint8_t n) { return {out_[n].data.data(), out_[n].data.size()}; }
    static void copy_out_data(uint8_t* to, const uint8_t* from, size_t n) { memcpy(to, from, n); }
    static UsbSetup setup() { return last_setup; }
    static UsbEvents take_events() {
        const UsbEvents ev = pending;
        pending = UsbEvents{};
        return ev;
    }

    // ---- the host's side ---------------------------------------------------------------
    static void host_reset() {
        pending.reset = true;
        for (uint8_t n = 0; n < endpoint_count; ++n) {
            in_[n].offered = false;
            out_[n].offered = false;
        }
    }
    static void host_setup(const UsbSetup& s) {
        last_setup = s;
        pending.setup = true;
        if (!keeps_offers) {
            in_[0].offered = false;   // a setup packet closes what was pending on endpoint zero
            out_[0].offered = false;
        }
        in_[0].stalled = false;
        out_[0].stalled = false;
    }
    /// The host sends an IN token: the offered packet, or nothing (a NAK).
    static std::optional<std::vector<uint8_t>> host_in(uint8_t n) {
        Endpoint& e = in_[n];
        if (e.stalled) {
            ++host_saw_stalls;
            return std::nullopt;
        }
        if (!e.offered) {
            ++naks;
            return std::nullopt;
        }
        e.offered = false;
        pending.in_done |= static_cast<uint16_t>(1u << n);
        return e.data;
    }
    /// The host sends an OUT packet: taken when the endpoint is armed.
    static bool host_out(uint8_t n, std::span<const uint8_t> bytes) {
        Endpoint& e = out_[n];
        if (e.stalled) {
            ++host_saw_stalls;
            return false;
        }
        if (!e.offered || bytes.size() > e.out_max) {
            ++naks;
            return false;
        }
        e.offered = false;
        e.data.assign(bytes.begin(), bytes.end());
        pending.out_done |= static_cast<uint16_t>(1u << n);
        return true;
    }
    static void host_suspend() { pending.suspend = true; }
    static void host_resume() { pending.resume = true; }

    static Endpoint& ep(uint8_t addr) { return usb_ep_is_in(addr) ? in_[usb_ep_number(addr)] : out_[usb_ep_number(addr)]; }
    static bool in_offered(uint8_t n) { return in_[n].offered; }
    static bool out_armed(uint8_t n) { return out_[n].offered; }

    static void clear() {
        for (uint8_t n = 0; n < endpoint_count; ++n) {
            in_[n] = Endpoint{};
            out_[n] = Endpoint{};
        }
        pending = UsbEvents{};
        pulled_up = false;
        address = 0;
        stalls = naks = host_saw_stalls = double_submits = configured_count = deconfigures = 0;
        in_slices = 0;
        claims_over_live = 0;
        refuse_configure = false;
        overwrites = false;
        keeps_offers = false;
    }

    static Endpoint in_[endpoint_count];
    static Endpoint out_[endpoint_count];
    static inline UsbEvents pending{};
    static inline UsbSetup last_setup{};
    static inline bool pulled_up = false;
    static inline uint8_t address = 0;
    static inline uint32_t stalls = 0;
    static inline uint32_t naks = 0;
    static inline uint32_t host_saw_stalls = 0;
    static inline uint32_t double_submits = 0;
    static inline uint32_t configured_count = 0;
    static inline uint32_t deconfigures = 0;
    /// The IN FIFO slices a controller like the STM32F4's has after
    /// endpoint zero's: two configurations of the CDC class's two IN
    /// endpoints (configure_endpoint()).
    static constexpr uint8_t in_slice_budget = 4;
    static inline uint8_t in_slices = 0;
    static inline uint32_t claims_over_live = 0;
    static inline bool refuse_configure = false;
    /// An IN already offered is replaced by the next submit_in() instead of
    /// refusing it, as the silicon's controllers do: the packet in it is
    /// lost, and double_submits counts it either way. A test that wants the
    /// stack's own mistakes to cost what they cost on a chip sets it.
    static inline bool overwrites = false;
    static inline bool keeps_offers = false;   // the setup packet leaves endpoint zero's offers standing
};

inline SimUsb::Endpoint SimUsb::in_[SimUsb::endpoint_count]{};
inline SimUsb::Endpoint SimUsb::out_[SimUsb::endpoint_count]{};

static_assert(UsbController<SimUsb>);

} // namespace brio
