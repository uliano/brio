/*
 * usb_suite_parts.hpp
 *
 * What the suites of ST's USB device blocks (usb_v4_suite.hpp,
 * otg_v1_suite.hpp) have in common, a private base of each: the device - the
 * real one, `UsbControlPlane` in a `Tenuto` kernel, over the vendor's class of
 * usb_far.hpp, 1209:0001 - the kernel turned until something comes, the
 * device on and off the bus, the orders to the host, and the letters in which
 * no register is read, so that one text judges every block:
 *
 *     lifecycle     attach and detach: the replies, the least time down
 *     control       control transfers both ways, and one refused
 *     interrupts    the interrupt endpoints
 *     starts_over   a configuration set again, and a bus reset
 *
 * `Usb` is the driver, `C` its table, `Far` the class and `Name::product` the
 * string descriptor by which test/st/usb_host.py finds the suite's device.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <optional>
#include <span>

#include "kernel/event_queue.hpp"
#include "kernel/fsm.hpp"
#include "kernel/post.hpp"
#include "kernel/tenuto.hpp"
#include "kernel/time_event.hpp"
#include "util/print.hpp"
#include "util/usb/device.hpp"
#include "util/usb/usb_device.hpp"

#include "suite_tools.hpp"
#include "usb_far.hpp"
#include "usb_host.hpp"

namespace brio {

template <typename Desk, typename Usb, typename Far, typename Name>
class UsbSuiteParts : SuiteTools<Desk> {
    using Tools = SuiteTools<Desk>;
    using C = typename Desk::Chip;
    using P = typename C::Platform;
    using Clock = typename Desk::Clock;

public:
    struct Descriptors {
        static constexpr auto device = usb_device_descriptor({.vendor_id = 0x1209, .product_id = 0x0001});
        static constexpr auto configuration =
            usb_concat(usb_configuration_head(9 + Far::descriptors.size(), 1, false, true), Far::descriptors);
        static constexpr auto language = usb_language_descriptor();
        static constexpr auto manufacturer = usb_string_descriptor("brio");
        static constexpr auto product = Name::product;
        static constexpr auto serial = usb_string_descriptor("1");
        static std::span<const uint8_t> string(uint8_t index) {
            switch (index) {
                case 0: return language;
                case 1: return manufacturer;
                case 2: return product;
                case 3: return serial;
                default: return {};
            }
        }
    };
    using Device = UsbControlPlane<Usb, P, Clock, Descriptors, Far>;

    /// What takes the device's replies.
    struct Probe : Fsm<Probe, UsbAttachReply, UsbDetached> {
        using Base = Fsm<Probe, UsbAttachReply, UsbDetached>;
        using Event = typename Base::Event;
        static inline EventQueue<Event, 4, P> queue;
        static inline UsbAttachResult last = UsbAttachResult::refused;
        static inline uint8_t attach_replies = 0;
        static inline uint8_t detach_replies = 0;
        static void init() {
            attach_replies = detach_replies = 0;
            Base::start(&running);
        }
        static typename Base::Status running(const Event& e) {
            return brio::match(
                e,
                [](const UsbAttachReply& r) {
                    last = r.result;
                    ++attach_replies;
                    return Base::handled();
                },
                [](const UsbDetached&) {
                    ++detach_replies;
                    return Base::handled();
                },
                [](auto) { return Base::unhandled(); });
        }
    };
    using Kernel = Tenuto<P, Device, Probe>;

    /// The kernel's objects at their first state: once, before the first
    /// letter.
    static void begin() { Kernel::init_all(); }

    [[gnu::always_inline]] static void isr() { Device::isr_without_edges(); }

    // ---- turning the kernel --------------------------------------------------------

    static void turn() {
        (void)TimeEvents<P>::process();
        while (Kernel::step()) {
        }
        if constexpr (requires { Desk::sleep(); }) {
            if (dozes && doze()) {
                return;
            }
        }
        Desk::idle();
    }
    /// With `dozes` a turn ends in the processor's sleep, as the kernel's own
    /// loop does, on a desk that has one: `Desk::sleep()`, called masked,
    /// comes back masked with an interrupt pending. An event posted between
    /// the last step and the mask waits for the next tick at the worst.
    static inline bool dozes = false;
    static inline uint32_t sleeps = 0;
    static inline uint32_t woken = 0;   ///< of them, those the block's line was pending after
    /// Whether it slept: not over the block's own interrupt.
    static bool doze() {
        const typename C::Guard masked;
        if (C::Interrupts::pending(C::irq)) {
            return false;
        }
        Desk::sleep();
        ++sleeps;
        woken += C::Interrupts::pending(C::irq) ? 1u : 0u;
        return true;
    }
    /// The kernel turned until `cond`, for `ms` ticks at most: whether it came.
    template <typename Cond>
    static bool turn_until(Cond cond, uint32_t ms) {
        const uint32_t t0 = P::now();
        while (!cond()) {
            if (static_cast<uint32_t>(P::now() - t0) > ms) {
                return cond();
            }
            turn();
        }
        return true;
    }
    static void turn_for(uint32_t ms) {
        (void)turn_until([] { return false; }, ms);
    }

    // ---- the device on and off the bus -----------------------------------------------

    static bool attach() {
        const uint8_t before = Probe::attach_replies;
        (void)post<Device>(UsbAttach{reply_to<Probe, UsbAttachReply>()});
        return turn_until([before] { return Probe::attach_replies != before; }, 300) &&
               Probe::last == UsbAttachResult::attached;
    }
    static bool detach() {
        const uint8_t before = Probe::detach_replies;
        (void)post<Device>(UsbDetach{reply_to<Probe, UsbDetached>()});
        return turn_until([before] { return Probe::detach_replies != before; }, 300);
    }
    static bool configured() { return Device::state().state == UsbBusState::configured; }

    /// An order to the host, and its answer.
    static UsbAnswer ask(UsbOrder what, uint32_t a = 0, uint32_t b = 0, uint32_t c = 0, uint32_t d = 0,
                         uint32_t ms = 5'000) {
        Desk::Host::order(what, a, b, c, d);
        return answer(ms);
    }
    static UsbAnswer answer(uint32_t ms = 5'000) {
        std::optional<UsbAnswer> got;
        (void)turn_until([&got] { return (got = Desk::Host::answer()).has_value(); }, ms);
        return got.value_or(UsbAnswer{});
    }

protected:
    using Tools::say;
    using Tools::us;

    /// The device enumerated by a host that takes orders, and off the bus at
    /// the end; `on` is false, and a letter over, when there is none.
    class Session {
    public:
        Session() {
            if (!ask(UsbOrder::hello, 0, 0, 0, 0, 1'500).ok()) {
                Desk::bench.skip("no host answers: run test/st/usb_host.py on the computer the USB goes to");
                return;
            }
            begun_ = true;
            const bool attached = attach();
            // A computer debounces, resets, reads the descriptors and may
            // look for a driver: seconds.
            const bool found = attached && ask(UsbOrder::open, 0, 0, 0, 0, 20'000).ok();
            on = found && turn_until(configured, 2'000);
            if (!on) {
                Desk::bench.verdict("the host enumerates the device to CONFIGURED", false);
                say("attached ", attached, ", found by the host ", found, ", state ",
                    static_cast<uint8_t>(Device::state().state));
            }
        }
        /// The detach is judged where the driver counts the waits of its
        /// releases that ran to their bound.
        ~Session() {
            const bool off = detach();
            if constexpr (counts_waits) {
                if (begun_) {
                    Desk::bench.verdict("detached at the end, no wait of the session's releases at its bound",
                                        off && runouts() == runouts_);
                }
            }
        }
        Session(const Session&) = delete;
        Session& operator=(const Session&) = delete;
        bool on = false;

    private:
        static constexpr bool counts_waits = requires { Usb::disable_runouts(); };
        static uint32_t runouts() {
            if constexpr (counts_waits) {
                return Usb::disable_runouts();
            } else {
                return 0;
            }
        }
        const uint32_t runouts_ = runouts();
        bool begun_ = false;
    };

    static void expect(uint8_t n, uint32_t seed, uint32_t halt_at = 0) {
        const typename Far::Hold hold;
        Far::expect(n, seed, halt_at);
    }
    /// The host has a packet before the vector hears that it does: a few
    /// milliseconds for the last run's end before a new one begins.
    static bool rests(uint8_t n) {
        return turn_until([n] { return !Far::in(n).busy; }, 10);
    }
    static void send(uint8_t n, uint32_t bytes, uint32_t seed, bool zero = false) {
        (void)rests(n);
        const typename Far::Hold hold;
        Far::send(n, bytes, seed, zero);
    }
    /// Everything sound on an OUT pipe: `bytes` of them, in `packets`. The
    /// host has its last acknowledge before the vector has the packet, so a
    /// few milliseconds are given.
    static bool got(uint8_t n, uint32_t bytes, uint32_t packets) {
        (void)turn_until([n, packets] { return Far::out(n).packets >= packets; }, 10);
        const typename Far::Hold hold;
        const auto& p = Far::out(n);
        const bool ok = p.bytes == bytes && p.packets == packets && p.wrong == 0u && p.refused == 0u;
        if (!ok) {
            say("endpoint ", n, ": ", p.bytes, " bytes of ", bytes, " in ", p.packets, " packets of ", packets, ", ",
                p.wrong, " wrong, ", p.refused, " refused");
        }
        return ok;
    }

    /// `f` timed by itself, 32 times, each after an untimed `before`.
    template <typename F, typename B>
    static void cost(const char* what, F f, B before) {
        uint32_t least = ~0u;
        uint32_t most = 0;
        for (uint8_t i = 0; i < 32u; ++i) {
            before();
            const uint32_t t0 = Desk::cycles();
            f();
            const uint32_t took = Desk::cycles() - t0;
            least = took < least ? took : least;
            most = took > most ? took : most;
        }
        say(what, ": ", least, " to ", most, " cycles");
    }
    template <typename F>
    static void cost(const char* what, F f) {
        cost(what, f, [] {});
    }

    /// Runs around a packet's size, and a long one.
    static constexpr uint32_t runs[] = {1, 63, 64, 65, 127, 128, 129, 1000, 16'384};

    // =========================================================================
    // g - attach and detach
    // =========================================================================
    static void lifecycle() {
        auto& b = Desk::bench;
        b.verdict("a detach of a detached device is answered",
                  detach() && Device::state().state == UsbBusState::detached);
        b.verdict("attached", attach() && Usb::pulled_up());
        b.verdict("a second attach is answered the same, and changes nothing",
                  attach() && Usb::pulled_up() && Device::state().state != UsbBusState::attaching);
        // Down and up at once: the device waits, so that the host sees it go.
        const uint32_t from = Desk::cycles();
        (void)post<Device>(UsbDetach{reply_to<Probe, UsbDetached>()});
        (void)post<Device>(UsbAttach{reply_to<Probe, UsbAttachReply>()});
        const bool fell = turn_until([] { return !Usb::clocked() || !Usb::pulled_up(); }, 50);
        const bool rose = turn_until([] { return Usb::clocked() && Usb::pulled_up(); }, 300);
        const uint32_t down = Desk::cycles() - from;
        // From the order to the raise, the drop a detach's dispatch after the
        // order. The device counts 101 ticks from it, so 100 ms at least and
        // 101 at most, and the dispatch and the raise's reading are on top.
        b.verdict("a detach and an attach together", fell && rose);
        b.within("the pull-up stays down its hundred milliseconds", down, us(100'000), us(103'000), "cycles");
        b.verdict("the block is off and closed after the last detach",
                  detach() && !Usb::clocked() && !C::Interrupts::enabled(C::irq) &&
                      Device::state().state == UsbBusState::detached);
    }

    // =========================================================================
    // j - control transfers
    // =========================================================================
    static void control() {
        auto& b = Desk::bench;
        const Session s;
        if (!s.on) {
            return;
        }
        // Around the packet's 64 bytes; a run of whole packets shorter than
        // was asked for ends with an empty one (USB 2.0 8.5.3.2).
        struct Read {
            uint16_t asked;
            uint16_t given;
        };
        static constexpr Read reads[] = {{1, 1}, {63, 63}, {64, 64}, {65, 65}, {255, 64}, {255, 128}, {128, 128}, {200, 200}, {10, 100}};
        bool all = true;
        for (const Read& r : reads) {
            const UsbAnswer a = ask(UsbOrder::read, r.asked, r.given < r.asked ? r.given : r.asked, r.given);
            all = all && a.ok();
            if (!a.ok()) {
                say("asked ", r.asked, ", of ", r.given, ": status ", static_cast<uint8_t>(a.status), " value ", a.value);
            }
        }
        b.verdict("control reads of 1 to 200 bytes, asked for in more and in less", all);
        Far::writes = Far::write_bytes = Far::write_wrong = 0;
        all = true;
        uint32_t sum = 0;
        uint32_t sent = 0;
        for (const uint16_t n : {0, 1, 7, 8, 63, 64}) {
            all = all && ask(UsbOrder::write, n, 0, 40u + n).ok();
            sum += n;
            ++sent;
        }
        b.verdict("control writes of 0 to 64 bytes, each byte in its place",
                  all && Far::writes == sent && Far::write_bytes == sum && Far::write_wrong == 0u);
        const UsbDeviceTallies t0 = Device::tallies();
        b.verdict("a request nobody knows is stalled", ask(UsbOrder::refuse).status == UsbAnswer::Status::stalled);
        b.verdict("and the next one is answered", ask(UsbOrder::read, 20, 20, 20).ok());
        b.verdict("one stall counted, and no answer out of its time",
                  since(Device::tallies().stalls, t0.stalls) == 1u && since(Device::tallies().stale_answers, t0.stale_answers) == 0u);
    }

    // =========================================================================
    // p - the interrupt endpoints
    // =========================================================================
    static void interrupts() {
        auto& b = Desk::bench;
        const Session s;
        if (!s.on) {
            return;
        }
        // One packet a frame at most, so runs of a few.
        send(Far::slow_in, 100, 5);
        const UsbAnswer in = ask(UsbOrder::in, Far::slow_in, 100, 5);
        b.verdict("an interrupt IN of 16 bytes a packet: 100 bytes in seven",
                  in.ok() && turn_until([] { return Far::in(Far::slow_in).packets == 7u; }, 10));
        expect(Far::slow_out, 6);
        b.verdict("an interrupt OUT of 32: 100 bytes in four",
                  ask(UsbOrder::out, Far::slow_out, 100, 6).ok() && got(Far::slow_out, 100, 4));
    }

    // =========================================================================
    // q - a configuration set again, and a bus reset
    // =========================================================================
    static bool both_ways(uint32_t seed) {
        expect(1, seed);
        const bool out = ask(UsbOrder::out, 1, 700, seed).ok() && got(1, 700, 11);
        send(3, 700, seed);
        return out && ask(UsbOrder::in, 3, 700, seed).ok();
    }
    static void starts_over() {
        auto& b = Desk::bench;
        const Session s;
        if (!s.on) {
            return;
        }
        expect(1, 80);
        send(2, 64, 80);   // offered and never asked for: gone with the configuration
        const bool odd = ask(UsbOrder::out, 1, 64, 80).ok() && Far::in(2).busy;
        const UsbAnswer set = ask(UsbOrder::configure, 1);
        // No wait here, the bound is zero: a device carries a request out
        // before it answers the status stage, SET_ADDRESS alone excepted
        // (USB 2.0 9.4.6), and the host's answer comes after that stage. A
        // packet still offered means that no request came.
        const bool gone = !Far::in(2).busy;
        if (set.status == UsbAnswer::Status::cannot) {
            Desk::bench.skip("this host does not set a configuration again");
        } else {
            b.verdict("the same configuration set again: the endpoints new, both ways sound",
                      odd && set.ok() && gone && turn_until(configured, 100) && both_ways(81));
        }
        const UsbDeviceTallies t0 = Device::tallies();
        send(2, 64, 82);
        const UsbAnswer reset = ask(UsbOrder::reset, 0, 0, 0, 0, 20'000);
        if (reset.status == UsbAnswer::Status::cannot) {
            Desk::bench.skip("this host does not reset the bus");
            return;
        }
        b.verdict("a bus reset and a new enumeration: configured, both ways sound",
                  reset.ok() && since(Device::tallies().resets, t0.resets) >= 1u &&
                      turn_until(configured, 2'000) && both_ways(83));
    }
};

} // namespace brio
