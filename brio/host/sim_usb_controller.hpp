/*
 * sim_usb_controller.hpp
 *
 * A UsbEndpointController (util/usb/usb_device.hpp: the contract a USB
 * device controller meets for the active-object device) made of RAM:
 * the host tests play the host against it one packet at a time and run
 * the controller's vector, the device's dispatch and the kernel's turns
 * themselves (test/test_usb_device). It models what a controller shows
 * the stack - the packets offered and armed per endpoint and direction
 * with their credits, the halt that holds them, the setup packet, the
 * bus events, the cable's supply, a fault, a packet lost after the host
 * was told it arrived, a report of one completion per endpoint with
 * `more` - and nothing of the wire. util/usb/device.hpp's stack keeps its
 * own scripted controller (host/sim_usb.hpp).
 *
 *     using Sim = brio::SimUsbController<P, brio::SimUsbShape{.out_slots = 2}>;
 *     Sim::host_setup(s);        // the setup stage; the line is raised
 *     ... run the vector and the kernel until quiet ...
 *     const auto packet = Sim::host_in(0);   // an IN token; empty = NAK or STALL
 *
 * The shape is a template argument, so the two opposite engines of the
 * gate are two types: ONE-DEEP (one reception per endpoint, the address
 * written after the status stage, one completion per report, a
 * controller that clears its endpoints' offers by itself at a setup
 * packet and at a bus reset) and DEEP (eight receptions, the address
 * written before the status stage, a queue of completions per endpoint
 * with `more`, and endpoint zero as the RP2040's and the RP2350's
 * silicon has it: a setup packet clears only the stall (RP2040 datasheet
 * 4.1.2.8.1, RP2350 12.7.3.8.1) and a bus reset nothing in the buffers,
 * so an offer stands until the stack withdraws it). A third shape the
 * tests name is the STM32H5's block: `withdraws_itself`, a controller
 * whose own withdraw verbs do nothing because the block NAKs both of
 * endpoint zero's directions when it takes a setup packet and disables
 * every endpoint at a bus reset (RM0481 61.5.2) - so an offer falls with
 * the setup packet's arrival and nothing is left for the stack to take
 * back.
 *
 * Endpoint zero's hand-overs, in every shape, are the controllers'
 * sequence step by step, so that a test can land a setup packet between
 * the steps as the silicon can: submit_in() copies the packet (`step` =
 * copying, an interleave point: the copy takes long enough for the host's
 * next token to follow a setup packet that lands inside it), reads the
 * setup flag, reaches a point between that read and the store (`step` =
 * reading: a setup packet landing there is taken by the block, which on a
 * `withdraws_itself` controller withdraws what stood, and then the store
 * computed from the read made before it offers - the STM32H5's toggle
 * fields, which invert what they read, and the RP pair's AVAILABLE
 * store alike), offers, reaches a second point (`step` = handed_over),
 * reads the flag again and takes the offer back if it rose; submit_out()
 * and stall_control() the same without the copy. `overtaken` when the
 * flag stood at either read. `skip_second_read`, a test's switch, plays
 * a controller without the second read, to show a case catches its
 * absence. `hold_next`, another, makes endpoint zero's next IN packet
 * with bytes held: answered `offered`, not offered to the host, the vector
 * pended, and offered at the vector's next entry unless a setup packet or
 * a bus reset came first - the CH32's USBFS with its engine busy at the
 * look (ch32vx03/usbfs.hpp). withdraw_if_overtaken() withdraws only while a setup packet
 * stands unreported. The points are the platform's interleave_point()
 * (the explorer of test/test_shared), on endpoint zero alone - and one
 * more at the head of pend(), before the line is raised.
 *
 * The drop instant. connect(false), release() and line_down() stamp the
 * platform's tick in `dropped`; init() stamps it too when the line was
 * not known down (`line_safe`, false at the start: the RP controllers'
 * rule for a block a warm reset may have left with its pull-up on);
 * connect(true) stamps `raised_tick`. cold_line() is `boot` cold and no
 * connect(true) since clear(): the controller's, shared by every control
 * plane over it.
 *
 * The context checks. The device's dispatch alone may call init(),
 * release() and connect() (the kernel's dispatching<P> is read), and
 * connect() only inside a LineGuard; line_down() main context outside the
 * vector (the device's init(), before the kernel dispatches); the
 * vector's verbs only inside the simulated vector (`in_vector`, which the
 * test's harness raises around the device's isr()). Each breach is
 * counted in `violations`, which a test expects to read zero. pend() and
 * the bus events make the line pending; `line_enabled` is the core's
 * enable, which init() sets last, release() and quiet() clear and a
 * LineGuard holds off.
 *
 * Contexts: a single-threaded test. Nothing waits.
 */

#pragma once

#include <stdint.h>
#include <string.h>

#include <deque>
#include <optional>
#include <span>
#include <vector>

#include "kernel/active_object.hpp"
#include "util/power.hpp"
#include "util/reset_cause.hpp"
#include "util/usb/usb_device.hpp"

namespace brio {

/// What kind of controller the simulation plays (the header).
struct SimUsbShape {
    uint8_t out_slots = 1;
    uint8_t out_slots_shared = 0;   ///< receptions on a number with an IN too; 0: out_slots
    bool address_before_status = false;
    bool keeps_offers = false;   ///< endpoint zero as the RP silicon: offers stand over a setup and a reset
    bool withdraws_itself = false;   ///< the STM32H5's block: withdraw_control() and withdraw_if_overtaken() do nothing
    bool queues = false;         ///< completions queue per endpoint and a report sets `more`
    uint32_t memory = 1024;      ///< bytes of endpoint buffers fits() allows, 64 an endpoint
    /// A reception past out_slots_shared on a number with an IN too is
    /// answered `offered` and NOT armed - the credit parked, the host held
    /// at NAK - as the CH32's USBFS silicon would with a second buffer it
    /// cannot place there; a class that counts it waits for ever.
    bool parks_shared = false;
};

template <typename P, SimUsbShape shape = SimUsbShape{}>
struct SimUsbController {
    SimUsbController() = delete;

    static constexpr uint8_t endpoint_count = 16;
    static constexpr uint8_t out_slots = shape.out_slots;
    static constexpr uint8_t out_slots_shared = shape.out_slots_shared != 0u ? shape.out_slots_shared : shape.out_slots;
    /// The shape's own withdraw (the header): a test asks it.
    static constexpr bool withdraws_itself = shape.withdraws_itself;
    static constexpr uint8_t in_slots = 1;
    static constexpr bool address_before_status = shape.address_before_status;
    static constexpr uint16_t min_detach_ms = 100;
    static constexpr SleepDepth attached_ceiling = SleepDepth::light;
    static constexpr SleepDepth suspended_ceiling = SleepDepth::standby;

    struct In {
        bool configured = false;
        bool stalled = false;
        bool offered = false;
        bool held = false;                 // submitted while halted, or withdrawn by the halt
        std::vector<uint8_t> data;
        uint16_t max = 64;
    };
    struct Out {
        bool configured = false;
        bool stalled = false;
        uint8_t armed = 0;
        uint8_t held = 0;
        uint16_t max = 64;
        std::deque<std::vector<uint8_t>> done;   // completed, not reported yet
        uint8_t lost = 0;                         // losses not reported yet
        std::vector<uint8_t> last;                // out_data(): the packet last reported
    };

    /// The configuration descriptor's endpoints, each a number 1..15 and
    /// 64 bytes of `shape.memory`.
    static constexpr bool fits(std::span<const uint8_t> configuration) {
        uint32_t bytes = 0;
        size_t at = 0;
        while (at + 1u < configuration.size()) {
            const uint8_t length = configuration[at];
            if (length == 0u) {
                return false;
            }
            if (configuration[at + 1u] == UsbDescriptorType::endpoint && at + 2u < configuration.size()) {
                const uint8_t number = static_cast<uint8_t>(configuration[at + 2u] & 0x0Fu);
                if (number == 0u) {
                    return false;
                }
                bytes += 64u;
            }
            at += length;
        }
        return bytes <= shape.memory;
    }

    // ---- the dispatch's verbs ---------------------------------------------------
    template <typename Platform, typename Clock>
    static bool init(Clock) {
        check_dispatch();
        ++inits;
        if (refuse_init) {
            return false;
        }
        reset_block();
        if (!line_safe) {
            dropped = Platform::now();   // a block whose line nobody vouched for: its reset is a drop
            line_safe = true;
        }
        block_up = true;
        line_enabled = true;   // last
        return true;
    }
    template <typename Platform>
    static void release() {
        check_dispatch();
        ++releases;
        line_enabled = false;
        pulled_up = false;
        if (!line_safe) {
            dropped = Platform::now();
            line_safe = true;
        }
        reset_block();
        block_up = false;
    }
    template <typename Platform>
    static void connect(bool on) {
        check_dispatch();
        if (guard_depth == 0u) {
            ++violations;
        }
        pulled_up = on;
        ++connects;
        if (on) {
            raised_tick = Platform::now();
            line_safe = false;
            raised_since_boot = true;
        } else {
            dropped = Platform::now();
            line_safe = true;
        }
    }
    template <typename Platform, typename Clock>
    static bool line_down(Clock) {
        if (in_vector) {
            ++violations;
        }
        ++line_downs;
        line_enabled = false;
        pulled_up = false;
        reset_block();
        block_up = false;
        dropped = Platform::now();
        line_safe = true;
        return true;
    }
    static uint32_t dropped_at() { return dropped; }
    static uint32_t raised_at() { return raised_tick; }
    class LineGuard {
    public:
        LineGuard() : was_(line_enabled) {
            line_enabled = false;
            ++guard_depth;
        }
        ~LineGuard() {
            --guard_depth;
            line_enabled = was_;
        }
        LineGuard(const LineGuard&) = delete;
        LineGuard& operator=(const LineGuard&) = delete;

    private:
        bool was_;
    };
    static BootCause boot_cause() { return boot; }
    static bool cold_line() { return cold(boot) && !raised_since_boot; }
    /// The line raised; an interleave point first, so that a test can run
    /// the vector between the caller's last store and the pend (a port's
    /// epoch stepped and the vector not yet pending).
    static void pend() {
        point();
        pended = true;
        ++pends;
    }

    // ---- the vector's verbs ---------------------------------------------------------
    static void quiet() {
        check_vector();
        line_enabled = false;
    }
    /// Endpoint zero's offers taken back, both directions, and its stall;
    /// the bytes of a reception already made (`out_[0].last`) kept.
    static void withdraw_control() {
        check_vector();
        ++withdraws;
        held0_ = false;
        if constexpr (shape.withdraws_itself) {
            return;   // the block did it at the setup packet or the bus reset (the header)
        }
        in_[0].offered = false;
        in_[0].stalled = false;
        out_[0].armed = 0;
        out_[0].stalled = false;
    }
    /// withdraw_control() while a setup packet stands unreported.
    static bool withdraw_if_overtaken() {
        check_vector();
        ++rechecks;
        if (shape.withdraws_itself || !flags.has(UsbEvent::setup)) {
            return false;
        }
        withdraw_control();
        return true;
    }
    /// Endpoint zero stalled both ways, or `overtaken` (the header's steps).
    static UsbSubmit stall_control() {
        check_vector();
        held0_ = false;
        if (flags.has(UsbEvent::setup)) {
            ++overtaken;
            return UsbSubmit::overtaken;
        }
        reading_point();
        in_[0].stalled = true;
        out_[0].stalled = true;
        step = SimStep::handed_over;
        point();
        step = SimStep::none;
        if (!skip_second_read && flags.has(UsbEvent::setup)) {
            in_[0].stalled = false;
            out_[0].stalled = false;
            ++overtaken;
            return UsbSubmit::overtaken;
        }
        ++control_stalls;
        return UsbSubmit::offered;
    }
    static void set_address(uint8_t a) {
        check_vector();
        address = a;
        ++address_writes;
    }
    static bool configure_endpoint(uint8_t addr, UsbEndpointType type, uint16_t max) {
        check_vector();
        (void)type;
        const uint8_t n = usb_ep_number(addr);
        if (n == 0u || max > 64u || refuse_configure) {
            return false;
        }
        if (usb_ep_is_in(addr)) {
            in_[n] = In{};
            in_[n].configured = true;
            in_[n].max = max;
        } else {
            out_[n] = Out{};
            out_[n].configured = true;
            out_[n].max = max;
        }
        return true;
    }
    static void deconfigure_endpoints() {
        check_vector();
        for (uint8_t n = 1; n < endpoint_count; ++n) {
            in_[n] = In{};
            out_[n] = Out{};
            in_pending_[n] = 0;
        }
        ++deconfigures;
    }
    static void stall(uint8_t addr, bool on) {
        check_vector();
        const uint8_t n = usb_ep_number(addr);
        stall_calls.push_back(addr);
        if (usb_ep_is_in(addr)) {
            In& e = in_[n];
            if (on) {
                if (n != 0u && e.offered) {
                    e.offered = false;
                    e.held = true;
                }
                e.stalled = true;
            } else {
                e.stalled = false;
                if (n != 0u) {
                    ++cleared_to_data0;
                    if (e.held) {
                        e.held = false;
                        e.offered = true;
                    }
                }
            }
        } else {
            Out& e = out_[n];
            if (on) {
                if (n != 0u) {
                    e.held = static_cast<uint8_t>(e.held + e.armed);
                    e.armed = 0;
                }
                e.stalled = true;
            } else {
                e.stalled = false;
                if (n != 0u) {
                    ++cleared_to_data0;
                    e.armed = static_cast<uint8_t>(e.armed + e.held);
                    e.held = 0;
                }
            }
        }
    }
    static bool stalled(uint8_t addr) {
        check_vector();
        const uint8_t n = usb_ep_number(addr);
        return usb_ep_is_in(addr) ? in_[n].stalled : out_[n].stalled;
    }
    static UsbSubmit submit_in(uint8_t n, std::span<const uint8_t> data) {
        check_vector();
        In& e = in_[n];
        // Endpoint zero's standing offer is overwritten where a setup packet
        // leaves it standing (the RP pair's buffer is simply offered again).
        const bool busy = (e.offered && !(n == 0u && shape.keeps_offers)) || e.held;
        if (n >= endpoint_count || (n != 0u && !e.configured) || data.size() > e.max || busy) {
            ++refusals;
            return UsbSubmit::refused;
        }
        if (n == 0u && hold_next && !data.empty() && !flags.has(UsbEvent::setup)) {
            hold_next = false;
            ++holds;
            e.data.assign(data.begin(), data.end());
            held0_ = true;
            pended = true;
            return UsbSubmit::offered;
        }
        if (n == 0u) {
            step = SimStep::copying;   // the copy, before the first read (the header)
            point();
            step = SimStep::none;
        }
        e.data.assign(data.begin(), data.end());
        if (n == 0u && flags.has(UsbEvent::setup)) {
            ++overtaken;
            return UsbSubmit::overtaken;
        }
        if (n != 0u && e.stalled) {
            e.held = true;
            return UsbSubmit::held;
        }
        if (n == 0u) {
            reading_point();
        }
        e.offered = true;
        if (n == 0u && second_read_overtaken()) {
            e.offered = false;
            return UsbSubmit::overtaken;
        }
        return UsbSubmit::offered;
    }
    static UsbSubmit submit_out(uint8_t n, uint16_t max) {
        check_vector();
        if (n == 0u && flags.has(UsbEvent::setup)) {
            ++overtaken;
            return UsbSubmit::overtaken;
        }
        Out& e = out_[n];
        const uint8_t slots = n == 0u ? 1u : (in_[n].configured ? out_slots_shared : out_slots);
        if (n == 0u) {
            reading_point();
        }
        if (n == 0u && shape.keeps_offers && e.armed != 0u) {
            if (second_read_overtaken()) {
                e.armed = 0;
                return UsbSubmit::overtaken;
            }
            return UsbSubmit::offered;   // the standing buffer offered again
        }
        if (shape.parks_shared && n != 0u && in_[n].configured && e.configured && max <= 64u &&
            static_cast<uint8_t>(e.armed + e.held + e.done.size()) >= slots &&
            static_cast<uint8_t>(e.armed + e.held + e.done.size()) < out_slots) {
            ++parked;
            return UsbSubmit::offered;   // parked: never armed
        }
        if (n >= endpoint_count || (n != 0u && !e.configured) || max > 64u ||
            static_cast<uint8_t>(e.armed + e.held + e.done.size()) >= slots) {
            ++refusals;
            return UsbSubmit::refused;
        }
        if (n != 0u && e.stalled) {
            ++e.held;
            return UsbSubmit::held;
        }
        ++e.armed;
        if (n == 0u && second_read_overtaken()) {
            e.armed = 0;
            return UsbSubmit::overtaken;
        }
        return UsbSubmit::offered;
    }
    static std::span<const uint8_t> out_data(uint8_t n) {
        check_vector();
        return {out_[n].last.data(), out_[n].last.size()};
    }
    static void copy_out_data(uint8_t* to, const uint8_t* from, size_t n) { memcpy(to, from, n); }
    static UsbSetup setup() {
        check_vector();
        return last_setup;
    }
    static UsbReport take_events() {
        check_vector();
        ++reports;
        if (held0_) {   // the held packet: offered now, at the vector's next entry
            held0_ = false;
            if (!flags.has(UsbEvent::setup) && !flags.has(UsbEvent::reset)) {
                in_[0].offered = true;
            }
        }
        UsbReport r = flags;
        flags = UsbReport{};
        bool more = false;
        for (uint8_t n = 0; n < endpoint_count; ++n) {
            if (in_pending_[n] != 0u) {
                --in_pending_[n];
                r.in_done = static_cast<uint16_t>(r.in_done | (1u << n));
                more = more || in_pending_[n] != 0u;
            }
            Out& e = out_[n];
            if (e.lost != 0u) {
                --e.lost;
                r.out_lost = static_cast<uint16_t>(r.out_lost | (1u << n));
            } else if (!e.done.empty()) {
                e.last = e.done.front();
                e.done.pop_front();
                r.out_done = static_cast<uint16_t>(r.out_done | (1u << n));
            }
            more = more || !e.done.empty() || e.lost != 0u;
        }
        if (shape.queues && more) {
            r.raise(UsbEvent::more);
        }
        return r;
    }

    // ---- the host's side ----------------------------------------------------------
    /// A bus reset: the one-deep controller clears its endpoints' offers
    /// itself; the deep one, as the RP silicon, touches no buffer (the
    /// stack withdraws them).
    static void host_reset() {
        flags.raise(UsbEvent::reset);
        if (!shape.keeps_offers) {
            for (uint8_t n = 0; n < endpoint_count; ++n) {
                in_[n].offered = false;
                out_[n].armed = 0;
            }
        }
    }
    static void host_setup(const UsbSetup& s) {
        last_setup = s;
        flags.raise(UsbEvent::setup);
        if (!shape.keeps_offers) {
            in_[0].offered = false;
            out_[0].armed = 0;
        }
        in_[0].stalled = false;
        out_[0].stalled = false;
        setup_tick = P::now();
    }
    /// An IN token: the offered packet, or nothing (a NAK, or a STALL counted).
    static std::optional<std::vector<uint8_t>> host_in(uint8_t n) {
        In& e = in_[n];
        if (e.stalled) {
            ++host_saw_stalls;
            return std::nullopt;
        }
        if (!e.offered) {
            ++naks;
            return std::nullopt;
        }
        e.offered = false;
        ++in_pending_[n];
        return e.data;
    }
    /// An OUT packet: taken when a reception is armed.
    static bool host_out(uint8_t n, std::span<const uint8_t> bytes) {
        Out& e = out_[n];
        if (e.stalled) {
            ++host_saw_stalls;
            return false;
        }
        if (e.armed == 0u || bytes.size() > e.max) {
            ++naks;
            return false;
        }
        --e.armed;
        if (lose_next_out[n]) {
            lose_next_out[n] = false;
            ++e.lost;
            return true;   // acknowledged to the host, then dropped
        }
        e.done.emplace_back(bytes.begin(), bytes.end());
        return true;
    }
    static void host_suspend() { flags.raise(UsbEvent::suspend); }
    static void host_resume() { flags.raise(UsbEvent::resume); }
    static void supply_lost() { flags.raise(UsbEvent::supply_lost); }
    static void supply_back() { flags.raise(UsbEvent::supply_back); }
    static void fault() { flags.raise(UsbEvent::fault); }

    /// Whether the block raises its line: an event or a completion stands.
    static bool raised() {
        if (!block_up) {
            return false;
        }
        if ((flags.events & UsbReport::rare) != 0u) {
            return true;
        }
        for (uint8_t n = 0; n < endpoint_count; ++n) {
            if (in_pending_[n] != 0u || !out_[n].done.empty() || out_[n].lost != 0u) {
                return true;
            }
        }
        return false;
    }
    /// Whether the vector would run now: the line enabled and pending.
    static bool would_run() { return line_enabled && (pended || raised()); }

    static bool in_offered(uint8_t n) { return in_[n].offered; }
    static uint8_t out_armed(uint8_t n) { return out_[n].armed; }
    static bool in_held(uint8_t n) { return in_[n].held; }
    static uint8_t out_held(uint8_t n) { return out_[n].held; }
    static bool ep0_stalled() { return in_[0].stalled || out_[0].stalled; }

    static void clear() {
        step = SimStep::none;
        raised_since_boot = false;
        rechecks = control_stalls = 0;
        reset_block();
        block_up = false;
        line_enabled = false;
        pended = false;
        pulled_up = false;
        in_vector = false;
        guard_depth = 0;
        violations = inits = releases = connects = pends = refusals = reports = naks = host_saw_stalls = 0;
        deconfigures = address_writes = cleared_to_data0 = withdraws = overtaken = line_downs = 0;
        dropped = raised_tick = 0;
        line_safe = false;
        refuse_init = refuse_configure = skip_second_read = hold_next = held0_ = false;
        holds = parked = 0;
        boot = BootCause::power_on;
        stall_calls.clear();
        for (bool& l : lose_next_out) {
            l = false;
        }
    }

    static inline In in_[endpoint_count]{};
    static inline Out out_[endpoint_count]{};
    static inline uint8_t in_pending_[endpoint_count]{};
    static inline UsbReport flags{};
    static inline UsbSetup last_setup{};
    static inline bool block_up = false;
    static inline bool line_enabled = false;
    static inline bool pended = false;
    static inline bool pulled_up = false;
    static inline bool in_vector = false;
    static inline uint8_t guard_depth = 0;
    static inline uint8_t address = 0;
    static inline uint32_t violations = 0;
    static inline uint32_t inits = 0;
    static inline uint32_t releases = 0;
    static inline uint32_t connects = 0;
    static inline uint32_t pends = 0;
    static inline uint32_t refusals = 0;
    static inline uint32_t reports = 0;
    static inline uint32_t naks = 0;
    static inline uint32_t host_saw_stalls = 0;
    static inline uint32_t deconfigures = 0;
    static inline uint32_t address_writes = 0;
    static inline uint32_t cleared_to_data0 = 0;
    static inline uint32_t setup_tick = 0;
    static inline uint32_t withdraws = 0;
    static inline uint32_t overtaken = 0;
    static inline bool hold_next = false;
    static inline uint32_t parked = 0;
    static inline uint32_t holds = 0;
    static inline uint32_t line_downs = 0;
    static inline uint32_t dropped = 0;
    static inline uint32_t raised_tick = 0;
    static inline bool line_safe = false;
    static inline bool raised_since_boot = false;
    /// Where an endpoint-zero hand-over stands at an interleave point (the
    /// header): inside the copy, between the first read and the store, or
    /// between the hand-over and the second read.
    enum class SimStep : uint8_t { none, copying, reading, handed_over };
    static inline SimStep step = SimStep::none;
    static inline uint32_t rechecks = 0;
    static inline uint32_t control_stalls = 0;
    static inline bool refuse_init = false;
    static inline bool refuse_configure = false;
    static inline bool skip_second_read = false;   // a controller without the second read (the header)
    static inline BootCause boot = BootCause::power_on;
    static inline std::vector<uint8_t> stall_calls{};
    static inline bool lose_next_out[endpoint_count]{};

private:
    /// The platform's interleave point, where it offers one.
    static void point() {
        if constexpr (requires { P::interleave_point(); }) {
            P::interleave_point();
        }
    }
    /// The point between the first read and the store (the header).
    static void reading_point() {
        step = SimStep::reading;
        point();
        step = SimStep::none;
    }
    static inline bool held0_ = false;   // endpoint zero's held packet (`hold_next`)
    /// The point between a hand-over and the second read, then the read.
    static bool second_read_overtaken() {
        step = SimStep::handed_over;
        point();
        step = SimStep::none;
        if (!skip_second_read && flags.has(UsbEvent::setup)) {
            ++overtaken;
            return true;
        }
        return false;
    }
    static void reset_block() {
        for (uint8_t n = 0; n < endpoint_count; ++n) {
            in_[n] = In{};
            out_[n] = Out{};
            in_pending_[n] = 0;
        }
        in_[0].configured = true;
        out_[0].configured = true;
        flags = UsbReport{};
        address = 0;
    }
    static void check_dispatch() {
        if (dispatching<P> == no_dispatch || in_vector) {
            ++violations;
        }
    }
    static void check_vector() {
        if (!in_vector) {
            ++violations;
        }
    }
};

} // namespace brio
