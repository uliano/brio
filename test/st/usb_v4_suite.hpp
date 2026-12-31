/*
 * usb_v4_suite.hpp
 *
 * The test suite of ST's USB full-speed device block, version 4
 * (brio/st/usb_v4.hpp): one set of letters for every chip that carries the
 * block, and for its model on a PC. It judges the driver against the
 * block's description, the manual's (RM0481 chapter 61, RM0444 chapter 37,
 * the same text) and the registers' (brio/st/regs/usb_v4.hpp), and nothing
 * else: not the core that runs it, not its compiler, not the family's other
 * drivers. So a chip runs it once for the version, and a second chip with
 * the same block needs it only to prove its table.
 *
 * TWO HALVES. Letters a to h ask nothing of a host: the block is brought up
 * with its pull-up down, or the bus is judged in the hundred milliseconds
 * a host lets go by before it touches a device it has seen appear. Letters
 * i to s need one that takes orders (usb_v4_host.hpp): the simulated host
 * on a PC, a computer running test/st/usb_v4_host.py beside a board. Without
 * it they skip, and say so. Every letter takes the device off the bus when
 * it ends, so each begins with an enumeration of its own.
 *
 * THE DEVICE is the real one, `UsbControlPlane` in a `Tenuto` kernel, over a
 * vendor's class with a pipe of every kind (usb_v4_far.hpp). It identifies
 * itself as 1209:0001.
 *
 * THE DESK is the type the suite is a template over, everything that is not
 * the block:
 *
 *     struct Desk {
 *         using Chip = ...;                  // the chip's table of the block (UsbV4Chip)
 *         static constexpr auto source = Chip::Kernel::...;            // of its 48 MHz
 *         using Clock = ...;                 // the program's clock, running, and
 *         static constexpr Clock clock{};    // one object of it
 *         static uint32_t cycles();          // a counter at Clock::hz, 32 bits
 *         static void idle();                // one turn of a wait with no register in it
 *         using Host = ...;                  // order() and answer(), as UsbHostOnConsole has them
 *         using Console = ...;               // where print() goes
 *         static inline ... bench;           // a TestBench, or anything with its verdicts' verbs
 *         static bool load(bool on);         // if it has one: other masters on the packet memory's bus,
 *         static uint32_t load_blocks();     //   on, and off with whether their own work was sound; and
 *                                            //   how many blocks they moved
 *     };
 *     using Suite = brio::UsbV4Suite<Desk>;
 *
 * The program binds Suite::isr() to the block's vector, runs the platform's
 * 1 ms tick, calls Suite::letters() once and drives the bench's menu.
 *
 * HOW A VERDICT STAYS INDEPENDENT OF THE CORE. A device may answer "not now"
 * for as long as it likes, so bytes, order and flags hold at any speed. The
 * times judged are the bus's and the block's own (the suspend's three
 * milliseconds, the frames, the detach's hundred), and what the core costs
 * is printed and fails nothing.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <array>
#include <optional>
#include <span>

#include "kernel/event_queue.hpp"
#include "kernel/fsm.hpp"
#include "kernel/post.hpp"
#include "kernel/tenuto.hpp"
#include "kernel/time_event.hpp"
#include "st/usb_v4.hpp"
#include "util/print.hpp"
#include "util/usb/device.hpp"
#include "util/usb/usb_device.hpp"

#include "suite_tools.hpp"
#include "usb_v4_far.hpp"
#include "usb_v4_host.hpp"

namespace brio {

template <typename Desk>
class UsbV4Suite : SuiteTools<Desk> {
    using Tools = SuiteTools<Desk>;
    using Tools::say;
    using Tools::us;

    using C = typename Desk::Chip;
    using P = typename C::Platform;
    using Clock = typename Desk::Clock;
    using Regs = UsbV4Regs;
    using Chepr = Regs::Chepr;
    using Stat = Regs::Stat;
    using Type = Regs::Type;
    using Cntr = Regs::Cntr;
    using Istr = Regs::Istr;
    using Fnr = Regs::Fnr;
    using Daddr = Regs::Daddr;
    using Bcdr = Regs::Bcdr;
    using Chep = UsbV4Chep;

public:
    using Usb = UsbV4<C, Desk::source>;
    using Far = UsbV4Far<Usb, P>;

    struct Descriptors {
        static constexpr auto device = usb_device_descriptor({.vendor_id = 0x1209, .product_id = 0x0001});
        static constexpr auto configuration =
            usb_concat(usb_configuration_head(9 + Far::descriptors.size(), 1, false, true), Far::descriptors);
        static constexpr auto language = usb_language_descriptor();
        static constexpr auto manufacturer = usb_string_descriptor("brio");
        static constexpr auto product = usb_string_descriptor("usb_v4 suite");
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

    UsbV4Suite() = delete;

    /// The kernel's objects at their first state: once, before the first
    /// letter.
    static void begin() { Kernel::init_all(); }

    static void letters() {
        auto& b = Desk::bench;
        b.letter('a', "the block brought up, and given back", bring_up);
        b.letter('b', "the packet memory, whole, and a packet's two copies", packet_memory);
        b.letter('c', "what a store does to an endpoint register", endpoint_register);
        b.letter('d', "the claims, those refused, and the drain", claims);
        b.letter('e', "offers, credits and halts, no host", offers);
        b.letter('f', "a bus nobody talks on: the pull-up, the suspend", silence);
        b.letter('g', "attach and detach: the replies, the least time down", lifecycle);
        b.letter('h', "what the core pays (printed)", costs);
        b.letter('i', "a host's enumeration, and its frames", enumeration);
        b.letter('j', "control transfers both ways, and one refused", control);
        b.letter('k', "bulk OUT, two buffers", bulk_out);
        b.letter('l', "bulk IN, and the empty packet that closes a run", bulk_in);
        b.letter('m', "bulk both ways at once, two buffers and one", echo);
        b.letter('n', "a device that stops taking packets", flow);
        b.letter('o', "endpoints halted and cleared by the host", halts);
        b.letter('p', "the interrupt endpoints", interrupts);
        b.letter('q', "a configuration set again, and a bus reset", starts_over);
        b.letter('r', "the host's suspend, and the device's wake-up", suspends);
        b.letter('s', "bulk both ways while other masters hold the buses", loaded);
    }

    [[gnu::always_inline]] static void isr() { Device::isr_without_edges(); }

    // ---- turning the kernel --------------------------------------------------------

    static void turn() {
        (void)TimeEvents<P>::process();
        while (Kernel::step()) {
        }
        Desk::idle();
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

private:
    [[gnu::always_inline]] static Regs::Block<typename C::Word>& regs() { return C::regs(); }

    /// The block up with the pull-up down and its line off, for a letter
    /// that calls the vector's verbs itself.
    class ByHand {
    public:
        ByHand() {
            up = Usb::template init<P>(Desk::clock);
            C::Interrupts::disable(C::irq);
        }
        ~ByHand() { Usb::template release<P>(); }
        ByHand(const ByHand&) = delete;
        ByHand& operator=(const ByHand&) = delete;
        bool up = false;
    };

    /// The device enumerated by a host that takes orders, and off the bus at
    /// the end; `on` is false, and a letter over, when there is none.
    class Session {
    public:
        Session() {
            if (!ask(UsbOrder::hello, 0, 0, 0, 0, 1'500).ok()) {
                Desk::bench.skip("no host answers: run test/st/usb_v4_host.py on the computer the USB goes to");
                return;
            }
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
        ~Session() { (void)detach(); }
        Session(const Session&) = delete;
        Session& operator=(const Session&) = delete;
        bool on = false;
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

    // =========================================================================
    // a - the block brought up, and given back
    // =========================================================================
    static constexpr uint32_t watched = Cntr::ctrm.mask | Cntr::rst_dconm.mask | Cntr::suspm.mask | Cntr::wkupm.mask |
                                        Cntr::errm.mask | Cntr::pmaovrm.mask;

    static void bring_up() {
        auto& b = Desk::bench;
        b.verdict("at rest the block's bus clock is off and its interrupt line too",
                  !C::bus_clock() && !C::Interrupts::enabled(C::irq));
        for (uint8_t round = 0; round < 2u; ++round) {
            const bool up = Usb::template init<P>(Desk::clock);
            const bool line = C::Interrupts::enabled(C::irq);
            C::Interrupts::disable(C::irq);
            b.verdict("init() answers true, the clock open and the line on", up && line && Usb::clocked());
            b.verdict("CNTR: out of reset and of power-down, six events enabled and no other bit",
                      regs().CNTR == watched);
            b.verdict("no event stands in ISTR", (regs().ISTR & (Istr::cleared_by_zero | Istr::ctr.mask) & watched) == 0u);
            b.verdict("the function answers at address zero, the pull-up down",
                      regs().DADDR == Daddr::ef.mask && !Usb::pulled_up() && regs().BCDR == 0u);
            // 61.5.2: a control endpoint 0, a setup packet welcome, an IN
            // not yet.
            const uint32_t want = Chepr::utype.of(Type::control) | Chepr::stattx.of(Stat::nak) | Chepr::statrx.of(Stat::valid);
            bool others = true;
            for (uint8_t r = 1; r < Regs::endpoints; ++r) {
                others = others && Usb::chep(r) == 0u;
            }
            b.verdict("CHEP0R: control, number 0, IN at NAK, OUT at VALID, both toggles 0", Usb::chep(0) == want);
            b.verdict("the other seven registers hold nothing", others && Usb::registers_used() == 1u);
            const uint32_t tx = C::pma().word[0];
            const uint32_t rx = C::pma().word[1];
            b.verdict("its descriptors name two buffers past the table, the second of 64 bytes",
                      Regs::TxBd::addr.in(tx) >= Regs::pma_table_bytes &&
                          Regs::RxBd::addr.in(rx) >= Regs::TxBd::addr.in(tx) + 64u && Regs::RxBd::capacity(rx) == 64u &&
                          Regs::RxBd::addr.in(rx) + 64u <= Regs::pma_bytes);
            Usb::template release<P>();
            b.verdict("release() closes the clock and leaves the line off",
                      !Usb::clocked() && !C::Interrupts::enabled(C::irq));
        }
    }

    // =========================================================================
    // b - the packet memory
    // =========================================================================
    static void packet_memory() {
        auto& b = Desk::bench;
        const ByHand hand;
        // Endpoint zero off, its descriptors about to be written over.
        const uint32_t c = regs().CHEPR[0];
        regs().CHEPR[0] = Chep::same(c) | (c & (Chepr::stattx.mask | Chepr::statrx.mask));
        b.verdict("a disabled endpoint zero, by one store", (Usb::chep(0) & (Chepr::stattx.mask | Chepr::statrx.mask)) == 0u);
        auto& pma = C::pma().word;
        for (const uint32_t flip : {0u, 0xFFFF'FFFFu}) {
            for (uint32_t i = 0; i < Regs::pma_words; ++i) {
                pma[i] = Tools::word(i) ^ flip;
            }
            uint32_t wrong = 0;
            for (uint32_t i = 0; i < Regs::pma_words; ++i) {
                wrong += pma[i] != (Tools::word(i) ^ flip) ? 1u : 0u;
            }
            b.equals(flip == 0u ? "2048 bytes keep what was stored, words wrong" : "and its complement, words wrong",
                     wrong, 0u);
        }

        // A packet into the packet memory, of every length and from every
        // address within a word; the words around it keep theirs.
        constexpr uint16_t at = 1024;
        alignas(4) std::array<uint8_t, 68> bytes;
        for (uint32_t i = 0; i < bytes.size(); ++i) {
            bytes[i] = UsbPattern::byte(1, i);
        }
        constexpr uint32_t mark = 0x5AC3'96F0u;
        uint32_t wrong_bytes = 0;
        uint32_t wrong_around = 0;
        for (uint32_t skew = 0; skew < 4u; ++skew) {
            for (uint32_t n = 0; n <= 64u; ++n) {
                for (uint32_t i = 0; i < 18u; ++i) {
                    pma[at / 4u - 1u + i] = mark;
                }
                Usb::pma_write(at, bytes.data() + skew, n);
                for (uint32_t w = 0; w < 18u; ++w) {
                    const uint32_t held = pma[at / 4u - 1u + w];
                    const uint32_t first = 4u * w - 4u;   // of the packet's bytes; past n for w == 0
                    if (w == 0u || first >= n) {
                        wrong_around += held != mark ? 1u : 0u;
                        continue;
                    }
                    for (uint32_t k = 0; k < 4u; ++k) {
                        const uint8_t want = first + k < n ? bytes[skew + first + k] : uint8_t{0};
                        wrong_bytes += static_cast<uint8_t>(held >> (8u * k)) != want ? 1u : 0u;
                    }
                }
            }
        }
        b.equals("a packet's bytes in, 0 to 64 of them from four alignments, bytes wrong", wrong_bytes, 0u);
        b.equals("the words before it and after it, changed", wrong_around, 0u);

        for (uint32_t i = 0; i < 17u; ++i) {
            pma[at / 4u + i] = Tools::word(i);
        }
        uint32_t wrong_words = 0;
        uint32_t past = 0;
        for (uint32_t n = 0; n <= 64u; ++n) {
            std::array<uint32_t, 17> to;
            to.fill(mark);
            Usb::pma_read(at, to.data(), n);
            for (uint32_t w = 0; w < to.size(); ++w) {
                if (4u * w < n) {
                    wrong_words += to[w] != Tools::word(w) ? 1u : 0u;
                } else {
                    past += to[w] != mark ? 1u : 0u;
                }
            }
        }
        b.equals("a packet's words out, words wrong", wrong_words, 0u);
        b.equals("words written past its end", past, 0u);
    }

    // =========================================================================
    // c - what a store does to an endpoint register
    // =========================================================================
    static void endpoint_register() {
        auto& b = Desk::bench;
        const ByHand hand;
        // Register 7 on a number nothing else has: no host is there to move
        // it, so what it holds after a store is the store's doing alone.
        constexpr uint8_t r = 7;
        constexpr uint32_t fixed = Chepr::ea.of(13) | Chepr::utype.of(Type::bulk);
        regs().CHEPR[r] = fixed | Chepr::cleared_by_zero;
        b.verdict("plain fields take what is stored, and no other bit moves", regs().CHEPR[r] == fixed);
        uint32_t wrong = 0;
        for (uint32_t bits = 0; bits < 64u; ++bits) {
            // Two statuses and two toggles, inverted by a 1 (61.6.7).
            const uint32_t t = Chepr::stattx.of(bits & 3u) | Chepr::statrx.of((bits >> 2) & 3u) |
                               Chepr::dtogtx.of((bits >> 4) & 1u) | Chepr::dtogrx.of(bits >> 5);
            const uint32_t was = regs().CHEPR[r];
            const uint32_t store = Chep::same(was) | t;
            regs().CHEPR[r] = store;
            const uint32_t now = regs().CHEPR[r];
            wrong += now != (was ^ t) || now != Chep::stored(was, store) ? 1u : 0u;
        }
        b.equals("the statuses and the toggles are inverted by a 1 and kept by a 0, stores wrong", wrong, 0u);
        const uint32_t was = regs().CHEPR[r];
        regs().CHEPR[r] = Chep::same(was);
        b.verdict("the store that changes nothing changes nothing", regs().CHEPR[r] == was);
        regs().CHEPR[r] = Chep::same(was) | (was & Chepr::inverted_by_one);
        regs().CHEPR[r] = Chepr::cleared_by_zero;
        b.verdict("and the register goes back to zero", regs().CHEPR[r] == 0u);
    }

    // =========================================================================
    // d - the claims, those refused, and the drain
    // =========================================================================
    static uint32_t low(uint8_t address) { return Usb::chep(Usb::register_of(address)) & 0xFFFFu; }

    static void claims() {
        auto& b = Desk::bench;
        const ByHand hand;
        constexpr auto bulk = UsbEndpointType::bulk;
        constexpr auto interrupt = UsbEndpointType::interrupt;
        b.verdict("refused: endpoint zero, another control endpoint, an isochronous one",
                  !Usb::configure_endpoint(usb_ep_in(0), bulk, 64) && !Usb::configure_endpoint(usb_ep_out(0), bulk, 64) &&
                      !Usb::configure_endpoint(usb_ep_in(1), UsbEndpointType::control, 64) &&
                      !Usb::configure_endpoint(usb_ep_in(1), UsbEndpointType::isochronous, 64));
        b.verdict("refused: a packet of 0 bytes, or of 65",
                  !Usb::configure_endpoint(usb_ep_in(1), bulk, 0) && !Usb::configure_endpoint(usb_ep_in(1), bulk, 65));
        b.verdict("and none of them took a register", Usb::registers_used() == 1u);

        // A bulk OUT with its number to itself (61.5.3): DBL_BUF, one
        // direction, NAK until a packet is granted.
        const bool out5 = Usb::configure_endpoint(usb_ep_out(5), bulk, 64);
        b.verdict("a bulk OUT alone on its number has two buffers",
                  out5 && Usb::double_buffered(usb_ep_out(5)) &&
                      low(usb_ep_out(5)) == (5u | Chepr::epkind.mask | Chepr::statrx.of(Stat::nak)));
        const uint32_t first = C::pma().word[2u * Usb::register_of(usb_ep_out(5))];
        const uint32_t second = C::pma().word[2u * Usb::register_of(usb_ep_out(5)) + 1u];
        const uint32_t first_at = Regs::RxBd::addr.in(first);
        const uint32_t second_at = Regs::RxBd::addr.in(second);
        b.verdict("both its descriptors receive, 64 bytes each, apart",
                  Regs::RxBd::capacity(first) == 64u && Regs::RxBd::capacity(second) == 64u &&
                      (first_at + 64u <= second_at || second_at + 64u <= first_at));
        b.verdict("refused: the same direction again, a twin of another type",
                  !Usb::configure_endpoint(usb_ep_out(5), bulk, 64) &&
                      !Usb::configure_endpoint(usb_ep_in(5), interrupt, 8));
        const bool in5 = Usb::configure_endpoint(usb_ep_in(5), bulk, 64);
        b.verdict("its IN twin folds the two into one register with a buffer each way",
                  in5 && !Usb::double_buffered(usb_ep_out(5)) &&
                      Usb::register_of(usb_ep_in(5)) == Usb::register_of(usb_ep_out(5)) &&
                      low(usb_ep_in(5)) == (5u | Chepr::stattx.of(Stat::nak) | Chepr::statrx.of(Stat::nak)));
        // An IN first, its OUT after it: one register from the start.
        const bool pair = Usb::configure_endpoint(usb_ep_in(15), interrupt, 64) &&
                          Usb::configure_endpoint(usb_ep_out(15), interrupt, 64);
        b.verdict("an IN's OUT twin joins its register",
                  pair && Usb::register_of(usb_ep_in(15)) == Usb::register_of(usb_ep_out(15)) &&
                      low(usb_ep_in(15)) == (15u | Chepr::utype.of(Type::interrupt) | Chepr::stattx.of(Stat::nak) |
                                             Chepr::statrx.of(Stat::nak)));
        const bool out6 = Usb::configure_endpoint(usb_ep_out(6), bulk, 64);
        const bool armed = Usb::submit_out(6, 64) == UsbSubmit::offered;
        b.verdict("refused: the twin of a double buffer already armed",
                  out6 && armed && !Usb::configure_endpoint(usb_ep_in(6), bulk, 64) && Usb::double_buffered(usb_ep_out(6)));
        uint8_t taken = 0;
        for (uint8_t n = 8; n < 12u; ++n) {
            taken = static_cast<uint8_t>(taken + (Usb::configure_endpoint(usb_ep_in(n), interrupt, 8) ? 1u : 0u));
        }
        b.verdict("seven numbers fill the block, and an eighth is refused",
                  taken == 4u && Usb::registers_used() == 8u && !Usb::configure_endpoint(usb_ep_in(12), bulk, 64));
        bool apart = true;
        for (uint8_t r = 0; r < Regs::endpoints; ++r) {
            for (uint8_t o = 0; o < r; ++o) {
                apart = apart && Chepr::ea.in(Usb::chep(r)) != Chepr::ea.in(Usb::chep(o));
            }
        }
        b.verdict("no two registers answer one number", apart);

        // 61.6.7 wants one enabled register a number, and a transaction may
        // still run on a register just disabled: its fields stay until the
        // longest one is over.
        const uint32_t t0 = Desk::cycles();
        Usb::deconfigure_endpoints();
        bool off = true;
        bool kept = true;
        for (uint8_t r = 1; r < Regs::endpoints; ++r) {
            off = off && (Usb::chep(r) & (Chepr::statrx.mask | Chepr::stattx.mask)) == 0u;
            kept = kept && Chepr::ea.in(Usb::chep(r)) != 0u;
        }
        b.verdict("deconfigured, every register is disabled at once and keeps its number while it drains", off && kept);
        b.verdict("and none is claimed", Usb::registers_used() == 1u && Usb::register_of(usb_ep_in(5)) == 0xFFu);
        const bool again = Usb::configure_endpoint(usb_ep_in(1), interrupt, 8);
        const uint32_t waited = Desk::cycles() - t0;
        bool zero = true;
        for (uint8_t r = 2; r < Regs::endpoints; ++r) {
            zero = zero && Usb::chep(r) == 0u;
        }
        // The longest transaction is 62 us (usb_v4_transaction_ns), and the
        // counter read before and after is the clock the driver counts with.
        b.at_least("the next claim waits for the longest transaction to be over", waited, us(62), "cycles");
        b.verdict("then every register but its own holds nothing",
                  again && zero && low(usb_ep_in(1)) == (1u | Chepr::utype.of(Type::interrupt) | Chepr::stattx.of(Stat::nak)));
        Usb::deconfigure_endpoints();
    }

    // =========================================================================
    // e - offers, credits and halts, no host
    // =========================================================================
    static uint32_t stat_in(uint8_t n) { return Chepr::stattx.in(Usb::chep(Usb::register_of(usb_ep_in(n)))); }
    static uint32_t stat_out(uint8_t n) { return Chepr::statrx.in(Usb::chep(Usb::register_of(usb_ep_out(n)))); }
    /// A toggle brought to DATA1 by hand, as an odd number of packets does.
    static void toggle(uint8_t address, const Field& f) {
        auto& chepr = regs().CHEPR[Usb::register_of(address)];
        chepr = Chep::same(chepr) | f.mask;
    }

    static void offers() {
        auto& b = Desk::bench;
        const ByHand hand;
        constexpr auto bulk = UsbEndpointType::bulk;
        const bool claimed = Usb::configure_endpoint(usb_ep_out(1), bulk, 64) &&
                             Usb::configure_endpoint(usb_ep_in(2), bulk, 64) &&
                             Usb::configure_endpoint(usb_ep_out(3), bulk, 64) &&
                             Usb::configure_endpoint(usb_ep_in(3), bulk, 64);
        b.verdict("three numbers claimed, each direction at rest",
                  claimed && stat_out(1) == Stat::nak && stat_in(2) == Stat::nak && stat_in(3) == Stat::nak &&
                      stat_out(3) == Stat::nak);
        std::array<uint8_t, 65> bytes;
        for (uint32_t i = 0; i < bytes.size(); ++i) {
            bytes[i] = UsbPattern::byte(2, i);
        }
        const std::span<const uint8_t> packet{bytes};

        b.verdict("a packet for a number nobody claimed, or of 65 bytes, is refused",
                  Usb::submit_in(4, packet.first(1)) == UsbSubmit::refused &&
                      Usb::submit_in(16, packet.first(1)) == UsbSubmit::refused &&
                      Usb::submit_in(2, packet) == UsbSubmit::refused && Usb::submit_out(2, 64) == UsbSubmit::refused &&
                      Usb::submit_out(1, 65) == UsbSubmit::refused && stat_in(2) == Stat::nak);
        const uint8_t r2 = Usb::register_of(usb_ep_in(2));
        const UsbSubmit offered = Usb::submit_in(2, packet.first(23));
        const uint32_t d2 = C::pma().word[2u * r2];
        b.verdict("a packet of 23 bytes offered: its count in the descriptor, the status VALID",
                  offered == UsbSubmit::offered && Regs::TxBd::count.in(d2) == 23u && stat_in(2) == Stat::valid);

        // The halt (USB 2.0 9.4.5): it keeps what was armed, and its release
        // starts the toggle over.
        toggle(usb_ep_in(2), Chepr::dtogtx);
        Usb::stall(usb_ep_in(2), true);
        b.verdict("halted: STALL, and it says so", stat_in(2) == Stat::stall && Usb::stalled(usb_ep_in(2)));
        Usb::stall(usb_ep_in(2), true);   // a host may set a halt that stands
        Usb::stall(usb_ep_in(2), false);
        b.verdict("halted again and released once: the packet offered again, as DATA0",
                  stat_in(2) == Stat::valid && !Usb::stalled(usb_ep_in(2)) &&
                      (Usb::chep(r2) & Chepr::dtogtx.mask) == 0u);
        Usb::stall(usb_ep_in(3), true);
        b.verdict("a halt is one direction's", !Usb::stalled(usb_ep_out(3)) && stat_out(3) == Stat::nak);
        b.verdict("a packet for a halted endpoint is held, STALL standing",
                  Usb::submit_in(3, packet.first(8)) == UsbSubmit::held && stat_in(3) == Stat::stall);
        Usb::stall(usb_ep_in(3), false);
        b.verdict("and offered by the release", stat_in(3) == Stat::valid);
        toggle(usb_ep_out(3), Chepr::dtogrx);
        Usb::stall(usb_ep_out(3), true);
        Usb::stall(usb_ep_out(3), false);
        b.verdict("a release with nothing armed leaves NAK, and DATA0",
                  stat_out(3) == Stat::nak &&
                      (Usb::chep(Usb::register_of(usb_ep_out(3))) & Chepr::dtogrx.mask) == 0u);
        toggle(usb_ep_out(3), Chepr::dtogrx);
        Usb::stall(usb_ep_out(3), false);
        b.verdict("a release of an endpoint not halted moves its toggle alone",
                  stat_out(3) == Stat::nak && stat_in(3) == Stat::valid &&
                      (Usb::chep(Usb::register_of(usb_ep_out(3))) & Chepr::dtogrx.mask) == 0u);

        // Credits: two on every bulk OUT.
        for (const uint8_t n : {uint8_t{1}, uint8_t{3}}) {
            const uint8_t r = Usb::register_of(usb_ep_out(n));
            b.verdict("two receptions are taken and a third refused, on endpoint ", n == 1u ? "1" : "3",
                      Usb::submit_out(n, 64) == UsbSubmit::offered && stat_out(n) == Stat::valid &&
                          Usb::submit_out(n, 64) == UsbSubmit::offered && Usb::submit_out(n, 64) == UsbSubmit::refused &&
                          Usb::out_armed(n) == 2u);
            const bool two = Usb::double_buffered(usb_ep_out(n));
            b.verdict(two ? "its two buffers are two parties': DTOGRX and SW_BUF differ" : "its register has one buffer a direction",
                      two == (n == 1u) && (!two || !Chep::conflict(Usb::chep(r))));
            toggle(usb_ep_out(n), Chepr::dtogrx);
            Usb::stall(usb_ep_out(n), true);
            b.verdict("halted with both armed", stat_out(n) == Stat::stall && Usb::stalled(usb_ep_out(n)));
            Usb::stall(usb_ep_out(n), false);
            b.verdict("released: VALID again, DATA0, nothing in the way",
                      stat_out(n) == Stat::valid && (Usb::chep(r) & Chepr::dtogrx.mask) == 0u &&
                          (!two || !Chep::conflict(Usb::chep(r))) && Usb::out_armed(n) == 2u);
        }

        // Endpoint zero through its hand-over.
        b.verdict("endpoint zero: a packet offered, a reception armed",
                  Usb::submit_in(0, packet.first(64)) == UsbSubmit::offered && Chepr::stattx.in(Usb::chep(0)) == Stat::valid &&
                      Regs::TxBd::count.in(C::pma().word[0]) == 64u && Usb::submit_out(0, 64) == UsbSubmit::offered &&
                      Usb::out_armed(0) == 1u);
        b.verdict("and its stall on both directions",
                  Usb::stall_control() == UsbSubmit::offered && Usb::stalled(usb_ep_in(0)) && Usb::stalled(usb_ep_out(0)));
        Usb::set_address(0x5A);
        b.verdict("an address set, the function still enabled",
                  Usb::address() == 0x5Au && regs().DADDR == (Daddr::ef.mask | 0x5Au));
        Usb::deconfigure_endpoints();
        b.verdict("deconfigured, no halt and no claim is left",
                  !Usb::stalled(usb_ep_in(2)) && Usb::out_armed(1) == 0u &&
                      Usb::submit_in(2, packet.first(1)) == UsbSubmit::refused);
    }

    // =========================================================================
    // f - a bus nobody talks on
    // =========================================================================
    static void silence() {
        auto& b = Desk::bench;
        const UsbDeviceTallies t0 = Device::tallies();
        const uint8_t before = Probe::attach_replies;
        (void)post<Device>(UsbAttach{reply_to<Probe, UsbAttachReply>()});
        const bool raised = turn_until([] { return Usb::clocked() && Usb::pulled_up(); }, 300);
        const uint32_t up_at = Desk::cycles();
        const bool suspended = raised && turn_until([] { return Device::state().suspended; }, 50);
        const uint32_t waited = Desk::cycles() - up_at;
        b.verdict("the pull-up rises, and the attach is answered",
                  raised && Probe::attach_replies != before && Probe::last == UsbAttachResult::attached);
        b.verdict("the lines read J, the idle of a full-speed bus", Usb::line_state() == 0b10u);
        // A host waits 100 ms before it touches a device it sees appear (USB
        // 2.0 7.1.7.3), and 3 ms with no traffic are a suspend (61.5.7). They
        // are counted on the 48 MHz, which with no frames to trim it is
        // within 4.5 % on the bench's chips: 2.86 to 3.14 ms, the raise and
        // the suspend each read one turn of the kernel late.
        b.verdict("a suspend is seen", suspended && since(Device::tallies().suspends, t0.suspends) == 1u);
        b.within("three milliseconds after the raise", waited, us(2'850), us(3'250), "cycles");
        b.verdict("the block is suspended, and its transceiver has confirmed it",
                  turn_until([] { return Usb::suspend_effective(); }, 5) && Usb::suspended());
        b.verdict("no frame has been seen", !Usb::locked());
        b.verdict("the device keeps its own state", Device::state().state == UsbBusState::powered && Device::address() == 0u);
        b.verdict("and off again", detach() && !Usb::clocked());
    }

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
        (void)post<Device>(UsbDetach{reply_to<Probe, UsbDetached>()});
        (void)post<Device>(UsbAttach{reply_to<Probe, UsbAttachReply>()});
        const bool fell = turn_until([] { return !Usb::clocked() || !Usb::pulled_up(); }, 50);
        const uint32_t down_at = Desk::cycles();
        const bool rose = turn_until([] { return Usb::clocked() && Usb::pulled_up(); }, 300);
        const uint32_t down = Desk::cycles() - down_at;
        // The kernel's rule is at least the whole number of ticks after the
        // drop, and the drop was read one turn late: a tick below.
        b.verdict("a detach and an attach together", fell && rose);
        b.within("the pull-up stays down its hundred milliseconds", down, us(99'000), us(103'000), "cycles");
        b.verdict("the block is off and closed after the last detach",
                  detach() && !Usb::clocked() && !C::Interrupts::enabled(C::irq) &&
                      Device::state().state == UsbBusState::detached);
    }

    // =========================================================================
    // h - what the core pays
    // =========================================================================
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

    static void costs() {
        const ByHand hand;
        alignas(4) std::array<uint8_t, 64> bytes{};
        alignas(4) std::array<uint32_t, 16> words{};
        (void)Usb::configure_endpoint(usb_ep_in(2), UsbEndpointType::bulk, 64);
        // The whole of a figure: two readings of the counter are in it.
        cost("the counter read twice", [] {});
        cost("64 bytes into the packet memory", [&] { Usb::pma_write(1024, bytes.data(), 64); });
        cost("64 bytes out of it", [&] { Usb::pma_read(1024, words.data(), 64); });
        cost("a register read", [] { (void)Usb::chep(1); });
        cost("a halt and its release", [] {
            Usb::stall(usb_ep_in(2), true);
            Usb::stall(usb_ep_in(2), false);
        });
        // Each from the status the other leaves: a packet is laid down only
        // while the block does not hold the buffer.
        cost("endpoint zero's empty packet, its hand-over in it", [] { (void)Usb::submit_in(0, {}); },
             [] { (void)Usb::stall_control(); });
        cost("endpoint zero's stall", [] { (void)Usb::stall_control(); });
        say("the packet memory settles in ", Usb::settle_cycles(), " cycles, the longest transaction drains in ",
            Usb::drain_cycles());
        say("the hand-over's race is closed while it takes less than ",
            static_cast<uint32_t>(uint64_t{Clock::hz} * usb_host_gap_ns / 1'000'000'000u), " cycles");
        Desk::bench.verdict("the block is as it was", Usb::registers_used() == 2u && Usb::stalled(usb_ep_in(0)));
    }

    // =========================================================================
    // i - a host's enumeration, and its frames
    // =========================================================================
    static void enumeration() {
        auto& b = Desk::bench;
        const UsbDeviceTallies t0 = Device::tallies();
        const UsbBlockTallies e0 = Usb::tallies();
        const Session s;
        if (!s.on) {
            return;
        }
        const UsbDeviceTallies t1 = Device::tallies();
        const uint8_t given = Device::address();
        b.verdict("the host reset the bus, gave an address and configured the device",
                  since(t1.resets, t0.resets) >= 1u && given != 0u && Usb::address() == given);
        b.verdict("no answer came late, none was refused, nothing failed",
                  since(t1.stale_answers, t0.stale_answers) == 0u && since(t1.refusals, t0.refusals) == 0u &&
                      since(t1.faults, t0.faults) == 0u);
        b.verdict("the device is awake", !Device::state().suspended && !Usb::suspended());
        b.verdict("the class has its five registers and the OUT alone its two buffers",
                  Usb::registers_used() == 6u && Usb::double_buffered(usb_ep_out(1)) &&
                      !Usb::double_buffered(usb_ep_out(3)));
        b.verdict("with both receptions armed on each bulk OUT", Usb::out_armed(1) == 2u && Usb::out_armed(3) == 2u);
        b.verdict("the frame timer is locked", turn_until(&Usb::locked, 10));
        const uint32_t from = Desk::cycles();
        const uint16_t f0 = Usb::frame();
        while (Desk::cycles() - from < us(100'000)) {
            turn();
        }
        const auto frames = static_cast<uint16_t>((Usb::frame() - f0) & Fnr::fn.mask);
        // One a millisecond: a hundred, one more or fewer as the ends fall.
        b.within("frames in a hundred milliseconds", frames, 99u, 101u);
        const UsbBlockTallies e1 = Usb::tallies();
        b.verdict("the packet memory kept up", since(e1.overruns, e0.overruns) == 0u);
        say("address ", given, ", ", since(t1.setups, t0.setups), " requests, the slowest answered in ",
            t1.worst_answer_ticks, " ms, bus errors ", since(e1.errors, e0.errors));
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
    // k, l, m, p - data
    // =========================================================================
    /// Runs around a packet's size, and a long one.
    static constexpr uint32_t runs[] = {1, 63, 64, 65, 127, 128, 129, 1000, 16'384};

    static void bulk_out() {
        auto& b = Desk::bench;
        const Session s;
        if (!s.on) {
            return;
        }
        for (const uint8_t n : {uint8_t{1}, uint8_t{3}}) {
            bool all = true;
            for (const uint32_t bytes : runs) {
                expect(n, bytes);
                all = all && ask(UsbOrder::out, n, bytes, bytes).ok() && got(n, bytes, (bytes + 63u) / 64u);
            }
            b.verdict(n == 1u ? "two buffers: runs of 1 to 16384 bytes, whole and in order"
                              : "one buffer, its register shared: the same",
                      all);
        }
        expect(1, 9);
        const bool zero = ask(UsbOrder::out, 1, 128, 9, 1).ok();
        b.verdict("a run closed by an empty packet: three packets, the last of nothing",
                  zero && got(1, 128, 3) && Far::out(1).empty == 1u);
    }

    static void bulk_in() {
        auto& b = Desk::bench;
        const Session s;
        if (!s.on) {
            return;
        }
        for (const uint8_t n : {uint8_t{2}, uint8_t{3}}) {
            bool all = true;
            for (const uint32_t bytes : runs) {
                send(n, bytes, bytes);
                const UsbAnswer a = ask(UsbOrder::in, n, bytes, bytes);
                // The last packet's flag comes with the host's ACK, and the
                // host may be done before the vector is.
                all = all && a.ok() &&
                      turn_until([n, bytes] { return Far::in(n).packets == (bytes + 63u) / 64u; }, 10) &&
                      Far::in(n).refused == 0u;
                if (!a.ok()) {
                    say("endpoint ", n, ", ", bytes, " bytes: status ", static_cast<uint8_t>(a.status), " value ", a.value);
                }
            }
            b.verdict(n == 2u ? "an IN with its register to itself: runs of 1 to 16384 bytes, whole and in order"
                              : "one that shares it: the same",
                      all);
        }
        // The host asks for more than comes: only a short packet can end it.
        send(2, 256, 12, true);
        const UsbAnswer a = ask(UsbOrder::in, 2, 256, 12, 64);
        b.verdict("whole packets closed by an empty one end the host's longer read",
                  a.ok() && a.value == 256u && turn_until([] { return Far::in(2).packets == 5u; }, 10));
    }

    static void echo() {
        auto& b = Desk::bench;
        const Session s;
        if (!s.on) {
            return;
        }
        const UsbBlockTallies e0 = Usb::tallies();
        for (const uint8_t pair : {uint8_t{0x21}, uint8_t{0x33}}) {
            for (const uint32_t size : {uint32_t{61}, uint32_t{64}, uint32_t{512}}) {
                {
                    const typename Far::Hold hold;
                    Far::send_back(pair & 15u, static_cast<uint8_t>(pair >> 4));
                }
                const UsbAnswer a = ask(UsbOrder::echo, pair, 32u * size, 70u + size, size, 8'000);
                (void)rests(static_cast<uint8_t>(pair >> 4));
                const typename Far::Hold hold;
                const bool ok = a.ok() && Far::out(pair & 15u).wrong == 0u;
                b.verdict(pair == 0x21u ? "echo over 1 and 2, whole and in order, transfers of "
                                        : "echo over 3, whole and in order, transfers of ",
                          size == 61u ? "61" : size == 64u ? "64" : "512", ok);
                if (!ok) {
                    say("status ", static_cast<uint8_t>(a.status), " value ", a.value);
                }
            }
        }
        b.verdict("the packet memory kept up", since(Usb::tallies().overruns, e0.overruns) == 0u);
    }

    static void interrupts() {
        auto& b = Desk::bench;
        const Session s;
        if (!s.on) {
            return;
        }
        // One packet a frame at most, so runs of a few.
        send(4, 100, 5);
        const UsbAnswer in = ask(UsbOrder::in, 4, 100, 5);
        b.verdict("an interrupt IN of 16 bytes a packet: 100 bytes in seven",
                  in.ok() && turn_until([] { return Far::in(4).packets == 7u; }, 10));
        expect(5, 6);
        b.verdict("an interrupt OUT of 32: 100 bytes in four", ask(UsbOrder::out, 5, 100, 6).ok() && got(5, 100, 4));
    }

    // =========================================================================
    // n - a device that stops taking packets
    // =========================================================================
    static void flow() {
        auto& b = Desk::bench;
        const Session s;
        if (!s.on) {
            return;
        }
        for (const uint8_t n : {uint8_t{1}, uint8_t{3}}) {
            {
                const typename Far::Hold hold;
                Far::expect(n, 30u + n);
                Far::close_pipe(n, true);
            }
            Desk::Host::order(UsbOrder::out, n, 1'000, 30u + n);
            // The two armed receptions are filled, and nothing after them.
            const bool two = turn_until([n] { return Far::out(n).packets == 2u; }, 2'000);
            turn_for(20);
            b.verdict("two receptions armed: two packets taken, and then none, on endpoint ", n == 1u ? "1" : "3",
                      two && Far::out(n).packets == 2u && Usb::out_armed(n) == 0u && !Desk::Host::answer().has_value());
            bool stands = false;
            {
                // The vector late: one reception armed, its packet landed
                // and nobody there to read it, and only then the second one.
                // That one must wait for the first to be read. The host is
                // trying already, so whatever the block let in now would
                // lie over the first within a frame.
                const typename Far::Hold hold;
                Far::arm_one(n);
                stands = turn_until([n] { return (Usb::chep(Usb::register_of(n)) & Chepr::vtrx.mask) != 0u; }, 2'000);
                Far::close_pipe(n, false);
                turn_for(1);
            }
            b.verdict("a second reception armed over a packet not yet read: the rest comes whole",
                      stands && answer().ok() && got(n, 1'000, 16));
        }
        // The other way: the host asks and there is nothing yet.
        Desk::Host::order(UsbOrder::in, 2, 300, 33, 0);
        turn_for(20);
        const bool waits = !Desk::Host::answer().has_value();
        send(2, 300, 33);
        b.verdict("a host's read waits for the device to have something", waits && answer().ok());
    }

    // =========================================================================
    // o - endpoints halted and cleared by the host
    // =========================================================================
    static void halts() {
        auto& b = Desk::bench;
        const Session s;
        if (!s.on) {
            return;
        }
        for (const uint8_t n : {uint8_t{1}, uint8_t{3}}) {
            // An odd number of packets first, so that the toggle has to be
            // brought back for the bytes after the halt to be taken.
            expect(n, 50);
            const bool before = ask(UsbOrder::out, n, 65, 50).ok() && ask(UsbOrder::out, n, 30, 0).ok();
            const bool halted = ask(UsbOrder::halt, n).ok() && Device::halted(n) && Usb::stalled(n);
            const uint32_t packets = Far::out(n).packets;
            const UsbAnswer a = ask(UsbOrder::out, n, 100, 51);
            b.verdict("halted, an OUT endpoint stalls the host's packets and takes none, endpoint ", n == 1u ? "1" : "3",
                      before && halted && a.status == UsbAnswer::Status::stalled && Far::out(n).packets == packets);
            const bool cleared = ask(UsbOrder::clear, n).ok() && !Device::halted(n) && !Usb::stalled(n);
            expect(n, 52);
            b.verdict("cleared, the next bytes are all there", cleared && ask(UsbOrder::out, n, 1'000, 52).ok() && got(n, 1'000, 16));
        }
        // The device's own halt, in the vector that takes a run's third
        // packet, the host in the middle of the other sixty-one. A
        // transaction the block took before the halt's store may still end,
        // one packet; every later one is answered STALL. So three packets
        // or four, at any speed of the core.
        expect(3, 53, 3);
        const UsbAnswer cut = ask(UsbOrder::out, 3, 4'096, 53);
        const bool halted = Usb::stalled(3);
        const bool cleared = ask(UsbOrder::clear, 3).ok() && !Usb::stalled(3);
        uint32_t taken = 0;
        bool sound = false;
        {
            const typename Far::Hold hold;
            const auto& p = Far::out(3);
            taken = p.packets;
            sound = p.bytes == 64u * taken && p.wrong == 0u && p.refused == 0u;
        }
        b.verdict("halted by the device in the middle of a run: the host is stalled, one more packet at most",
                  cut.status == UsbAnswer::Status::stalled && halted && sound && (taken == 3u || taken == 4u));
        expect(3, 54);
        b.verdict("cleared, a new run is all there", cleared && ask(UsbOrder::out, 3, 1'000, 54).ok() && got(3, 1'000, 16));
        for (const uint8_t n : {uint8_t{2}, uint8_t{3}}) {
            const uint8_t address = usb_ep_in(n);
            send(n, 64, 60);
            const bool before = ask(UsbOrder::in, n, 64, 60).ok();
            const bool halted = ask(UsbOrder::halt, address).ok() && Device::halted(address);
            // A run begun while it is halted waits behind the halt.
            send(n, 500, 61);
            const UsbAnswer a = ask(UsbOrder::in, n, 500, 61);
            b.verdict("halted, an IN endpoint stalls the host's read, endpoint ", n == 2u ? "2" : "3",
                      before && halted && a.status == UsbAnswer::Status::stalled && Far::in(n).held == 1u);
            b.verdict("cleared, what waited behind the halt comes whole",
                      ask(UsbOrder::clear, address).ok() && ask(UsbOrder::in, n, 500, 61).ok());
        }
        // Not halted: the host clears a pipe it opens, and only the toggle
        // starts over. An odd packet first on each, or the toggle would be
        // where the clear puts it already.
        send(2, 64, 62);
        expect(1, 65);
        const bool odd = ask(UsbOrder::in, 2, 64, 62).ok() && ask(UsbOrder::out, 1, 64, 65).ok() && got(1, 64, 1);
        const bool started_over = ask(UsbOrder::clear, usb_ep_in(2)).ok() && ask(UsbOrder::clear, 1).ok();
        send(2, 200, 63);
        expect(1, 64);
        b.verdict("a clear with no halt starts the toggles over and loses nothing",
                  odd && started_over && ask(UsbOrder::in, 2, 200, 63).ok() && ask(UsbOrder::out, 1, 200, 64).ok() &&
                      got(1, 200, 4));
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

    // =========================================================================
    // r - the host's suspend, and the device's wake-up
    // =========================================================================
    static void suspends() {
        auto& b = Desk::bench;
        const Session s;
        if (!s.on) {
            return;
        }
        for (const uint32_t host_wakes : {40u, 0u}) {
            const UsbDeviceTallies t0 = Device::tallies();
            const UsbAnswer a = ask(UsbOrder::suspend, host_wakes);
            if (a.status == UsbAnswer::Status::cannot) {
                b.skip("this host does not suspend the bus when told to");
                return;
            }
            const bool seen = a.ok() && turn_until([] { return Device::state().suspended; }, 20);
            const uint16_t frame = Usb::frame();
            const bool still = turn_until([] { return Usb::suspend_effective(); }, 5) && Usb::suspended() && Far::suspended;
            b.verdict("the bus falls silent: suspended, the block and the class with it", seen && still);
            if (host_wakes == 0u) {
                turn_for(10);
                b.verdict("no frame passes", Usb::frame() == frame);
                // 61.6.1: from 1 to 15 ms.
                Usb::remote_wakeup(true);
                turn_for(5);
                Usb::remote_wakeup(false);
            }
            const bool woke = turn_until([] { return !Device::state().suspended && Usb::locked(); }, 500);
            const UsbDeviceTallies t1 = Device::tallies();
            b.verdict(host_wakes != 0u ? "the host resumes it: awake, frames again, still configured"
                                       : "the device's signalling wakes the host: the same",
                      woke && configured() && !Usb::suspended() && since(t1.resumes, t0.resumes) == 1u &&
                          since(t1.suspends, t0.suspends) == 1u);
            b.verdict("and the bytes go both ways", both_ways(90));
        }
    }

    // =========================================================================
    // s - bulk both ways under load
    // =========================================================================
    static void loaded() {
        auto& b = Desk::bench;
        if constexpr (requires { Desk::load(true); }) {
            const Session s;
            if (!s.on) {
                return;
            }
            const UsbBlockTallies e0 = Usb::tallies();
            (void)Desk::load(true);
            bool all = true;
            for (const uint8_t pair : {uint8_t{0x21}, uint8_t{0x33}}) {
                {
                    const typename Far::Hold hold;
                    Far::send_back(pair & 15u, static_cast<uint8_t>(pair >> 4));
                }
                const UsbAnswer a = ask(UsbOrder::echo, pair, 32u * 512u, 140u + pair, 512, 20'000);
                (void)rests(static_cast<uint8_t>(pair >> 4));
                const typename Far::Hold hold;
                all = all && a.ok() && Far::out(pair & 15u).wrong == 0u;
            }
            const uint32_t blocks = Desk::load_blocks();
            const bool sound = Desk::load(false);
            b.verdict("32 KB echoed under load, two buffers and one, whole and in order", all);
            b.verdict("the load ran, and its own bytes are sound", blocks > 0u && sound);
            const UsbBlockTallies e1 = Usb::tallies();
            // A packet the memory did not serve in time gets no handshake and
            // comes again (61.6.2): it costs time, and no byte.
            say(blocks, " blocks moved, packets the memory missed ", since(e1.overruns, e0.overruns), ", bus errors ",
                since(e1.errors, e0.errors));
        } else {
            b.skip("this desk has no load");
        }
    }
};

} // namespace brio
