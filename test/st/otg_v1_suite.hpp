/*
 * otg_v1_suite.hpp
 *
 * The test suite of ST's USB OTG core, version 1, as a full-speed device
 * (brio/st/otg_v1.hpp): one set of letters for every chip that carries the
 * core, in either size and either revision, and for its model on a PC. It
 * judges the driver against the core's description, the manual's (RM0383
 * chapter 22, RM0090 chapters 34 and 35, RM0390 chapter 31) and the
 * registers' (brio/st/regs/otg_v1.hpp), and nothing else: not the processor
 * that runs it, not its compiler, not the family's other drivers. So a chip
 * runs it once for the version, and a second chip with the same core needs
 * it only to prove its table.
 *
 * TWO HALVES. Letters a to h ask nothing of a host: the core is brought up
 * with its pull-up down, or the bus is judged in the hundred milliseconds
 * a host lets go by before it touches a device it has seen appear. Letters
 * i to u need one that takes orders (usb_host.hpp): the simulated host
 * on a PC, a computer running test/st/usb_host.py beside a board. Without
 * it they skip, and say so. Every letter takes the device off the bus when
 * it ends, so each begins with an enumeration of its own.
 *
 * THE DEVICE is the real one, `UsbControlPlane` in a `Tenuto` kernel, over a
 * vendor's class with a pipe of every kind (usb_far.hpp): endpoint 1 is a
 * bulk OUT and an interrupt IN, 2 a bulk IN and an interrupt OUT, 3 bulk both
 * ways, which is every number the smallest core has. It identifies itself as
 * 1209:0001. It and the letters g, j, p and q, which read no register, are
 * usb_suite_parts.hpp's.
 *
 * THE DESK is the type the suite is a template over, everything that is not
 * the core:
 *
 *     struct Desk {
 *         using Chip = ...;                  // the chip's table of the core (OtgV1Chip)
 *         using Clock = ...;                 // the program's clock, running, and
 *         static constexpr Clock clock{};    // one object of it
 *         static uint32_t cycles();          // a counter at Clock::hz, 32 bits
 *         static void idle();                // one turn of a wait with no register in it
 *         using Host = ...;                  // order() and answer(), as UsbHostOnConsole has them
 *         using Console = ...;               // where print() goes
 *         static inline ... bench;           // a TestBench, or anything with its verdicts' verbs
 *         static bool load(bool on);         // if it has one: what keeps the vector waiting, on, and off
 *         static uint32_t load_blocks();     //   with whether its own work was sound; and how often it did
 *         static void sleep();               // if it has one: the processor asleep until an interrupt is
 *                                            //   pending, called and left with interrupts masked
 *     };
 *     using Suite = brio::OtgV1Suite<Desk>;
 *
 * The program binds Suite::isr() to the core's vector, runs the platform's
 * 1 ms tick, calls Suite::letters() once and drives the bench's menu.
 *
 * HOW A VERDICT STAYS INDEPENDENT OF THE PROCESSOR. A device may answer "not
 * now" for as long as it likes, so bytes, order and flags hold at any speed.
 * The times judged are the bus's and the core's own (the suspend's six
 * milliseconds, the frames, the detach's hundred), and what the processor
 * pays is printed and fails nothing.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <array>
#include <span>

#include "kernel/post.hpp"
#include "st/otg_v1.hpp"
#include "util/print.hpp"
#include "util/usb/device.hpp"
#include "util/usb/usb_device.hpp"

#include "suite_tools.hpp"
#include "usb_far.hpp"
#include "usb_host.hpp"
#include "usb_suite_parts.hpp"

namespace brio {

/// What UsbSuiteParts is told of this suite: the driver, the class, the name.
template <typename Desk>
struct OtgV1SuiteOf {
    using P = typename Desk::Chip::Platform;
    using Usb = OtgV1<typename Desk::Chip>;
    using Far = UsbFar<Usb, P, 1, 2>;
    struct Name {
        static constexpr auto product = usb_string_descriptor("otg_v1 suite");
    };
    using Parts = UsbSuiteParts<Desk, Usb, Far, Name>;
};

template <typename Desk>
class OtgV1Suite : public OtgV1SuiteOf<Desk>::Parts {
    using Tools = SuiteTools<Desk>;
    using Parts = typename OtgV1SuiteOf<Desk>::Parts;

    using C = typename Desk::Chip;
    using P = typename C::Platform;
    using Clock = typename Desk::Clock;

public:
    using Usb = typename OtgV1SuiteOf<Desk>::Usb;
    using Far = typename OtgV1SuiteOf<Desk>::Far;
    using typename Parts::Device;
    using typename Parts::Probe;
    using Parts::answer;
    using Parts::ask;
    using Parts::configured;
    using Parts::detach;
    using Parts::turn;
    using Parts::turn_for;
    using Parts::turn_until;

    OtgV1Suite() = delete;

    /// The vector's body. While a letter holds the core with no device above
    /// it, the entry of the session init() begins has nobody to serve it: it
    /// is noted, and the line taken off.
    [[gnu::always_inline]] static void isr() {
        if (by_hand_) [[unlikely]] {
            entered_ = true;
            Usb::quiet();
            return;
        }
        Parts::isr();
    }

    static void letters() {
        auto& b = Desk::bench;
        b.letter('a', "the core brought up, and given back", bring_up);
        b.letter('b', "the FIFOs in the core's RAM, and a packet in one", fifo_map);
        b.letter('c', "what a store does: flags, toggles, NAKs", stores);
        b.letter('d', "the claims, and those refused", claims);
        b.letter('e', "offers, credits, halts and their release, no host", offers);
        b.letter('f', "a bus nobody talks on: the suspend, the clocks", silence);
        b.letter('g', "attach and detach: the replies, the least time down", lifecycle);
        b.letter('h', "what the processor pays (printed)", costs);
        b.letter('i', "a host's enumeration, and its frames", enumeration);
        b.letter('j', "control transfers both ways, and one refused", control);
        b.letter('k', "bulk OUT, eight receptions armed", bulk_out);
        b.letter('l', "bulk IN, and the empty packet that closes a run", bulk_in);
        b.letter('m', "bulk both ways at once", echo);
        b.letter('n', "a device that stops taking packets", flow);
        b.letter('o', "endpoints halted and cleared by the host", halts);
        b.letter('p', "the interrupt endpoints", interrupts);
        b.letter('q', "a configuration set again, and a bus reset", starts_over);
        b.letter('r', "the host's suspend, and the device's wake-up", suspends);
        b.letter('s', "bulk both ways with the vector kept waiting", loaded);
        b.letter('t', "a detach in the middle of a long bulk OUT", cut_short);
        b.letter('u', "bulk both ways with the processor asleep in between", asleep);
    }

private:
    using Regs = typename C::Regs;
    using Gotgctl = typename Regs::Gotgctl;
    using Gahbcfg = typename Regs::Gahbcfg;
    using Gusbcfg = typename Regs::Gusbcfg;
    using Gintsts = typename Regs::Gintsts;
    using Gintmsk = typename Regs::Gintmsk;
    using Grxsts = typename Regs::Grxsts;
    using Pktsts = typename Regs::Pktsts;
    using Dieptxf = typename Regs::Dieptxf;
    using Gccfg = typename Regs::Gccfg;
    using Dcfg = typename Regs::Dcfg;
    using Dctl = typename Regs::Dctl;
    using Diepctl = typename Regs::Diepctl;
    using Doepctl = typename Regs::Doepctl;
    using Type = typename Regs::Type;
    using Dieptsiz = typename Regs::Dieptsiz;
    using Doeptsiz = typename Regs::Doeptsiz;
    using Doeptsiz0 = typename Regs::Doeptsiz0;
    using Pcgcctl = typename Regs::Pcgcctl;

    using typename Parts::Session;
    using Parts::both_ways;
    using Parts::control;
    using Parts::cost;
    using Parts::expect;
    using Parts::got;
    using Parts::interrupts;
    using Parts::lifecycle;
    using Parts::rests;
    using Parts::runs;
    using Parts::say;
    using Parts::send;
    using Parts::starts_over;
    using Parts::us;

    static constexpr auto bulk = UsbEndpointType::bulk;
    static constexpr auto interrupt = UsbEndpointType::interrupt;
    static constexpr uint8_t numbers = C::endpoints;
    /// The receptions a class may hold armed on one endpoint.
    static constexpr uint8_t credits = 8;

    [[gnu::always_inline]] static OtgV1Regs::Block<typename C::Word>& regs() { return C::regs(); }
    static uint32_t in_ctl(uint8_t n) { return regs().IN[n].CTL; }
    static uint32_t out_ctl(uint8_t n) { return regs().OUT[n].CTL; }

    /// The core up with the pull-up down and its line off, for a letter
    /// that calls the vector's verbs itself.
    class ByHand {
    public:
        ByHand() {
            by_hand_ = true;
            entered_ = false;
            up = Usb::template init<P>(Desk::clock);
            line = C::Interrupts::enabled(C::irq) || entered_;
            C::Interrupts::disable(C::irq);
            runouts = Usb::disable_runouts();
        }
        ~ByHand() {
            Usb::template release<P>();
            by_hand_ = false;
        }
        ByHand(const ByHand&) = delete;
        ByHand& operator=(const ByHand&) = delete;
        bool up = false;
        bool line = false;   ///< init() left the interrupt line on
        uint32_t runouts = 0;
    };
    static inline volatile bool by_hand_ = false;
    static inline volatile bool entered_ = false;

    // =========================================================================
    // a - the core brought up, and given back
    // =========================================================================
    /// The least turnaround for the AHB's rate: RM0383 table 132's, and on
    /// the OTG_HS, where RM0090 table 213 has one of its own, no less than
    /// that. Its one row begins at 30 MHz.
    static constexpr uint32_t turnaround() {
        struct Row {
            uint32_t from;
            uint32_t code;
        };
        constexpr Row own{30'000'000, 0x9};
        constexpr uint32_t floor = C::high_speed_core && C::template bus_hz<Clock> >= own.from ? own.code : 0u;
        constexpr Row rows[] = {{32'000'000, 0x6}, {27'500'000, 0x7}, {24'000'000, 0x8}, {21'800'000, 0x9}, {20'000'000, 0xA},
                                {18'500'000, 0xB}, {17'200'000, 0xC}, {16'000'000, 0xD}, {15'000'000, 0xE}, {14'200'000, 0xF}};
        for (const Row& r : rows) {
            if (C::template bus_hz<Clock> >= r.from) {
                return r.code > floor ? r.code : floor;
            }
        }
        return 0;
    }
    static constexpr uint32_t heard = Gintmsk::usbrst.mask | Gintmsk::enumdnem.mask | Gintmsk::esuspm.mask |
                                      Gintmsk::usbsuspm.mask | Gintmsk::wuim.mask | Gintmsk::rxflvlm.mask |
                                      Gintmsk::iepint.mask | Gintmsk::oepint.mask | Gintmsk::srqim.mask |
                                      Gintmsk::otgint.mask | Gintmsk::mmism.mask;

    static void bring_up() {
        auto& b = Desk::bench;
        b.verdict("at rest the core's bus clock is off and its interrupt line too",
                  !C::bus_clock() && !C::Interrupts::enabled(C::irq));
        for (uint8_t round = 0; round < 2u; ++round) {
            {
                const ByHand hand;
                b.verdict("init() answers true, the clock open and the line on", hand.up && hand.line && Usb::clocked());
                b.verdict("the pull-up is down, by the soft disconnect", (regs().DCTL & Dctl::sdis.mask) != 0u && !Usb::pulled_up());
                const uint32_t usb = regs().GUSBCFG;
                b.verdict("device mode is forced, and in force", (usb & Gusbcfg::fdmod.mask) != 0u &&
                                                                     (usb & Gusbcfg::fhmod.mask) == 0u && Usb::in_device_mode());
                b.equals("the turnaround is the manual's least for this core and this AHB", Gusbcfg::trdt.in(usb), turnaround());
                b.verdict("the internal transceiver is chosen and powered",
                          (usb & Gusbcfg::physel.mask) != 0u && (regs().GCCFG & Gccfg::pwrdwn.mask) != 0u);
                bool given = false;
                if constexpr (requires { Gccfg::vbden; }) {
                    constexpr uint32_t by_hand = Gotgctl::bvaloen.mask | Gotgctl::bvaloval.mask;
                    given = (regs().GCCFG & Gccfg::vbden.mask) == 0u && (regs().GOTGCTL & by_hand) == by_hand;
                } else {
                    given = (regs().GCCFG & Gccfg::novbussens.mask) != 0u;
                }
                b.verdict("the VBUS pad is not asked, and the session is valid", given && Usb::session_valid());
                b.verdict("full speed on the internal PHY, the clocks running",
                          Dcfg::dspd.in(regs().DCFG) == Regs::dspd_full_speed_internal_phy &&
                              (regs().PCGCCTL & (Pcgcctl::stppclk.mask | Pcgcctl::gatehclk.mask)) == 0u);
                b.verdict("eleven events are heard and no other, the gate open, a FIFO's level is wholly empty",
                          regs().GINTMSK == heard && regs().GAHBCFG == (Gahbcfg::gintmsk.mask | Gahbcfg::txfelvl.mask));
                // The session began when the pad was given away: that event alone
                // may stand before a host has said anything.
                b.verdict("no event stands but the session's", (regs().GINTSTS & heard & ~Gintsts::srqint.mask) == 0u);
                bool rest = true;
                for (uint8_t n = 0; n < numbers; ++n) {
                    rest = rest && ((in_ctl(n) | out_ctl(n)) & Diepctl::epena.mask) == 0u;
                }
                b.verdict("no endpoint is enabled, and endpoint zero takes three setup packets",
                          rest && Usb::setup_count() == 3u);
            }
            b.verdict("release() closes the clock and leaves the line off",
                      !Usb::clocked() && !C::Interrupts::enabled(C::irq));
        }
    }

    // =========================================================================
    // b - the FIFOs in the core's RAM
    // =========================================================================
    struct Range {
        uint32_t from;
        uint32_t to;
    };
    static Range fifo(uint8_t f) {
        const uint32_t w = f == 0u ? regs().DIEPTXF0 : regs().DIEPTXF[f - 1u];
        const uint32_t from = Dieptxf::ineptxsa.in(w);
        return {from, from + Dieptxf::ineptxfd.in(w)};
    }
    /// Free words in an IN endpoint's transmit FIFO.
    static uint32_t room(uint8_t n) { return regs().IN[n].DTXFSTS & 0xFFFFu; }

    static void fifo_map() {
        auto& b = Desk::bench;
        const ByHand hand;
        // 22.13.1: ten words for setup packets, one for the global OUT NAK,
        // one an OUT endpoint for its transfer's end, and a packet with its
        // status for each of eight receptions.
        constexpr uint32_t least = 10u + 1u + numbers + 8u * (64u / 4u + 1u);
        const uint32_t rx = regs().GRXFSIZ;
        b.at_least("the receive FIFO holds all that may stand in it", rx, least, "words");
        b.verdict("endpoint zero's FIFO holds a packet, after the receive FIFO",
                  fifo(0).from >= rx && fifo(0).to - fifo(0).from >= 16u);
        bool claimed = true;
        for (uint8_t n = 1; n < numbers; ++n) {
            claimed = claimed && Usb::configure_endpoint(usb_ep_in(n), bulk, n == 1u ? 8 : 64);
        }
        bool sound = true;
        for (uint8_t n = 0; n < numbers; ++n) {
            const Range r = fifo(n);
            sound = sound && r.from >= rx && r.to <= C::fifo_words && r.to - r.from >= 16u && room(n) == r.to - r.from &&
                    (n == 0u || Diepctl::txfnum.in(in_ctl(n)) == n);
            for (uint8_t o = 0; o < n; ++o) {
                sound = sound && (r.to <= fifo(o).from || fifo(o).to <= r.from);
            }
        }
        b.verdict("every IN endpoint has one of its own, empty, inside the RAM, none over another", claimed && sound);

        // A packet's words go in and stay: no host asks for them.
        std::array<uint8_t, 68> bytes;
        for (uint32_t i = 0; i < bytes.size(); ++i) {
            bytes[i] = UsbPattern::byte(1, i);
        }
        uint32_t wrong = 0;
        for (uint32_t n = 0; n <= 64u; ++n) {
            const uint32_t free = room(2);
            const bool offered = Usb::submit_in(2, {bytes.data() + (n & 3u), n}) == UsbSubmit::offered;
            wrong += offered && free - room(2) == (n + 3u) / 4u ? 0u : 1u;
            Usb::deconfigure_endpoints();
            const bool again = Usb::configure_endpoint(usb_ep_in(2), bulk, 64);
            wrong += again && room(2) == fifo(2).to - fifo(2).from ? 0u : 1u;
        }
        b.equals("packets of 0 to 64 bytes: as many words as they fill, and none after a release, wrong", wrong, 0u);
        b.verdict("each disabled at once, no wait at its bound", Usb::disable_runouts() == hand.runouts);
    }

    // =========================================================================
    // c - what a store does
    // =========================================================================
    static void stores() {
        auto& b = Desk::bench;
        const ByHand hand;
        // The session's event, which letter a found standing or gone: a flag
        // to try the acknowledge on when it stands.
        const bool stood = (regs().GINTSTS & Gintsts::srqint.mask) != 0u;
        regs().GINTSTS = 0;
        const bool kept = ((regs().GINTSTS & Gintsts::srqint.mask) != 0u) == stood;
        regs().GINTSTS = Gintsts::srqint.mask;
        b.verdict("an event is kept by a 0 and cleared by a 1", kept && (regs().GINTSTS & Gintsts::srqint.mask) == 0u);
        say("the session's event stood after init(): ", stood);

        const bool claimed = Usb::configure_endpoint(usb_ep_in(1), bulk, 64) && Usb::configure_endpoint(usb_ep_out(1), bulk, 64);
        auto& in = regs().IN[1].CTL;
        auto& out = regs().OUT[1].CTL;
        constexpr uint32_t dpid = Diepctl::eonum.mask;
        b.verdict("a claimed direction starts at DATA0", claimed && (in & dpid) == 0u && (out & dpid) == 0u);
        in = in | Diepctl::soddfrm.mask;
        const bool in_only = (in & dpid) != 0u && (out & dpid) == 0u;
        out = out | Doepctl::sd1pid.mask;
        const bool both = (in & dpid) != 0u && (out & dpid) != 0u;
        in = in | Diepctl::sd0pid.mask;
        const bool out_only = (in & dpid) == 0u && (out & dpid) != 0u;
        out = out | Doepctl::sd0pid.mask;
        b.verdict("each direction's toggle is set and cleared by itself", in_only && both && out_only && (out & dpid) == 0u);
        in = in | Diepctl::stall.mask;
        const bool halted = (in & Diepctl::stall.mask) != 0u && (out & Doepctl::stall.mask) == 0u;
        in = in & ~Diepctl::stall.mask;
        b.verdict("a data endpoint's STALL is software's to set and to clear", halted && (in & Diepctl::stall.mask) == 0u);

        // 22.17.6: the pattern goes through the receive FIFO, and the NAK is
        // in effect once it is popped.
        regs().DCTL |= Dctl::sgonak.mask;
        const bool came = Tools::wait([] { return (regs().GINTSTS & Gintsts::rxflvl.mask) != 0u; }, us(1'000));
        const bool before = (regs().GINTSTS & Gintsts::gonakeff.mask) != 0u;
        const uint32_t entry = came ? static_cast<uint32_t>(regs().GRXSTSP) : 0u;
        const bool effective = Tools::wait([] { return (regs().GINTSTS & Gintsts::gonakeff.mask) != 0u; }, us(1'000));
        b.verdict("the global OUT NAK puts its pattern in the receive FIFO, and holds once that is popped",
                  came && Grxsts::pktsts.in(entry) == Pktsts::global_out_nak && Grxsts::bcnt.in(entry) == 0u && effective);
        say("in effect before the pop: ", before);
        regs().DCTL |= Dctl::cgonak.mask;
        b.verdict("and is cleared by its own bit",
                  Tools::wait([] { return (regs().GINTSTS & Gintsts::gonakeff.mask) == 0u; }, us(1'000)) &&
                      (regs().GINTSTS & Gintsts::rxflvl.mask) == 0u);
        Usb::deconfigure_endpoints();
    }

    // =========================================================================
    // d - the claims, and those refused
    // =========================================================================
    static constexpr uint32_t plain = Diepctl::mpsiz.mask | Diepctl::usbaep.mask | Diepctl::eonum.mask | Diepctl::eptyp.mask |
                                      Diepctl::stall.mask | Diepctl::epdis.mask | Diepctl::epena.mask;

    static void claims() {
        auto& b = Desk::bench;
        const ByHand hand;
        const uint16_t at_rest = Usb::fifo_words_used();
        b.verdict("refused: endpoint zero, another control endpoint, an isochronous one",
                  !Usb::configure_endpoint(usb_ep_in(0), bulk, 64) && !Usb::configure_endpoint(usb_ep_out(0), bulk, 64) &&
                      !Usb::configure_endpoint(usb_ep_in(1), UsbEndpointType::control, 64) &&
                      !Usb::configure_endpoint(usb_ep_in(1), UsbEndpointType::isochronous, 64));
        b.verdict("refused: a packet of 0 bytes, or of 65; a number past the core's",
                  !Usb::configure_endpoint(usb_ep_in(1), bulk, 0) && !Usb::configure_endpoint(usb_ep_out(1), bulk, 65) &&
                      !Usb::configure_endpoint(usb_ep_in(numbers), bulk, 64) &&
                      !Usb::configure_endpoint(usb_ep_out(numbers), bulk, 64));
        b.verdict("and none of them took anything", Usb::fifo_words_used() == at_rest && (in_ctl(1) | out_ctl(1)) == 0u);

        const bool four = Usb::configure_endpoint(usb_ep_out(1), bulk, 64) && Usb::configure_endpoint(usb_ep_in(1), interrupt, 16) &&
                          Usb::configure_endpoint(usb_ep_in(3), bulk, 64) && Usb::configure_endpoint(usb_ep_out(3), interrupt, 32);
        b.verdict("a bulk OUT and an interrupt IN share a number, each with its own register",
                  four && (out_ctl(1) & plain) == (64u | Doepctl::usbaep.mask | Doepctl::eptyp.of(Type::bulk)) &&
                      (in_ctl(1) & plain) == (16u | Diepctl::usbaep.mask | Diepctl::eptyp.of(Type::interrupt)));
        b.verdict("a bulk IN and an interrupt OUT the same",
                  (in_ctl(3) & plain) == (64u | Diepctl::usbaep.mask | Diepctl::eptyp.of(Type::bulk)) &&
                      (out_ctl(3) & plain) == (32u | Doepctl::usbaep.mask | Doepctl::eptyp.of(Type::interrupt)));
        Tools::settle();   // a NAK asked for is the core's to put in force
        b.verdict("both answer NAK until a packet is offered or a reception armed",
                  ((in_ctl(3) & out_ctl(3) & in_ctl(1) & out_ctl(1)) & Diepctl::naksts.mask) != 0u);
        b.verdict("refused: either direction again",
                  !Usb::configure_endpoint(usb_ep_out(1), bulk, 64) && !Usb::configure_endpoint(usb_ep_in(1), bulk, 64));
        const uint32_t heard_ends = regs().DAINTMSK;
        b.verdict("the four are heard, and no other", (heard_ends & ~0x0001'0001u) == 0x000A'000Au);

        Usb::deconfigure_endpoints();
        bool off = true;
        for (uint8_t n = 1; n < numbers; ++n) {
            off = off && ((in_ctl(n) | out_ctl(n)) & plain) == 0u;
        }
        b.verdict("deconfigured, every register is at rest, the RAM free, nothing heard",
                  off && Usb::fifo_words_used() == at_rest && (regs().DAINTMSK & ~0x0001'0001u) == 0u &&
                      Usb::submit_in(3, {}) == UsbSubmit::refused && Usb::submit_out(1, 64) == UsbSubmit::refused);
        b.verdict("and the same numbers can be claimed again, the other way about",
                  Usb::configure_endpoint(usb_ep_out(1), interrupt, 8) && Usb::configure_endpoint(usb_ep_in(1), bulk, 64) &&
                      fifo(1).from == at_rest);
        Usb::deconfigure_endpoints();
    }

    // =========================================================================
    // e - offers, credits, halts and their release, no host
    // =========================================================================
    static bool enabled(uint32_t ctl) { return (ctl & Diepctl::epena.mask) != 0u; }
    static bool naks(uint32_t ctl) { return (ctl & Diepctl::naksts.mask) != 0u; }
    static bool data1(uint32_t ctl) { return (ctl & Diepctl::eonum.mask) != 0u; }
    /// A toggle brought to DATA1 by hand, as an odd number of packets does.
    static void odd_in(uint8_t n) { regs().IN[n].CTL = (in_ctl(n) & ~(Diepctl::epena.mask | Diepctl::epdis.mask)) | Diepctl::soddfrm.mask; }
    static void odd_out(uint8_t n) { regs().OUT[n].CTL = (out_ctl(n) & ~(Doepctl::epena.mask | Doepctl::epdis.mask)) | Doepctl::sd1pid.mask; }

    static void offers() {
        auto& b = Desk::bench;
        const ByHand hand;
        const bool claimed = Usb::configure_endpoint(usb_ep_out(1), bulk, 64) && Usb::configure_endpoint(usb_ep_in(2), bulk, 64) &&
                             Usb::configure_endpoint(usb_ep_out(3), bulk, 64) && Usb::configure_endpoint(usb_ep_in(3), bulk, 64);
        std::array<uint8_t, 65> bytes;
        for (uint32_t i = 0; i < bytes.size(); ++i) {
            bytes[i] = UsbPattern::byte(2, i);
        }
        const std::span<const uint8_t> packet{bytes};
        b.verdict("a packet for a number nobody claimed, or of 65 bytes, is refused",
                  claimed && Usb::submit_in(1, packet.first(1)) == UsbSubmit::refused &&
                      Usb::submit_in(numbers, packet.first(1)) == UsbSubmit::refused &&
                      Usb::submit_in(2, packet) == UsbSubmit::refused && Usb::submit_out(2, 64) == UsbSubmit::refused &&
                      Usb::submit_out(1, 65) == UsbSubmit::refused && !enabled(in_ctl(2)));
        const uint32_t free = room(2);
        const UsbSubmit offered = Usb::submit_in(2, packet.first(23));
        b.verdict("a packet of 23 bytes offered: one packet, six words, the endpoint enabled and its NAK lifted",
                  offered == UsbSubmit::offered && Dieptsiz::pktcnt.in(regs().IN[2].TSIZ) == 1u && free - room(2) == 6u &&
                      enabled(in_ctl(2)) && !naks(in_ctl(2)));

        // The halt (USB 2.0 9.4.5): it keeps what was armed, and its release
        // starts the toggle over.
        odd_in(2);
        Usb::stall(usb_ep_in(2), true);
        b.verdict("halted: STALL over its NAK, and it says so, the packet still in its FIFO",
                  Usb::stalled(usb_ep_in(2)) && naks(in_ctl(2)) && enabled(in_ctl(2)) && free - room(2) == 6u &&
                      data1(in_ctl(2)));
        Usb::stall(usb_ep_in(2), true);   // a host may set a halt that stands
        Usb::stall(usb_ep_in(2), false);
        b.verdict("halted again and released once: the packet offered again, as DATA0",
                  !Usb::stalled(usb_ep_in(2)) && enabled(in_ctl(2)) && !naks(in_ctl(2)) && !data1(in_ctl(2)) &&
                      free - room(2) == 6u);
        Usb::stall(usb_ep_in(3), true);
        b.verdict("a halt is one direction's", !Usb::stalled(usb_ep_out(3)));
        Usb::stall(usb_ep_in(3), false);
        b.verdict("released with nothing offered: it answers NAK as before",
                  !Usb::stalled(usb_ep_in(3)) && !enabled(in_ctl(3)) && naks(in_ctl(3)));
        Usb::stall(usb_ep_in(3), true);
        b.verdict("a packet for a halted endpoint is held, STALL standing",
                  Usb::submit_in(3, packet.first(8)) == UsbSubmit::held && Usb::stalled(usb_ep_in(3)));
        Usb::stall(usb_ep_in(3), false);
        b.verdict("and offered by the release", enabled(in_ctl(3)) && !naks(in_ctl(3)) && !Usb::stalled(usb_ep_in(3)));
        odd_out(3);
        Usb::stall(usb_ep_out(3), false);
        b.verdict("a release of an endpoint not halted moves its toggle alone",
                  !data1(out_ctl(3)) && !enabled(out_ctl(3)) && naks(out_ctl(3)) && !Usb::stalled(usb_ep_out(3)) &&
                      enabled(in_ctl(3)));

        // Credits: eight on every OUT endpoint, its transfer programmed by the
        // vector's next entry, which this letter makes itself.
        for (const uint8_t n : {uint8_t{1}, uint8_t{3}}) {
            uint8_t taken = 0;
            while (taken < 100u && Usb::submit_out(n, 64) == UsbSubmit::offered) {
                ++taken;
            }
            const bool pended = C::Interrupts::pending(C::irq);
            const bool idle = !enabled(out_ctl(n));
            C::Interrupts::clear_pending(C::irq);
            (void)Usb::take_events();
            const uint32_t size = regs().OUT[n].TSIZ;
            b.verdict("eight receptions are taken and a ninth refused, the vector asked for once they are, on endpoint ",
                      n == 1u ? "1" : "3", taken == credits && pended && idle && Usb::out_credits(n) == credits);
            b.verdict("one transfer of eight packets, whole: enabled, its NAK lifted, on endpoint ", n == 1u ? "1" : "3",
                      Usb::out_armed(n) == credits && enabled(out_ctl(n)) && !naks(out_ctl(n)) &&
                          Doeptsiz::pktcnt.in(size) == credits && Doeptsiz::xfrsiz.in(size) == credits * 64u);
            odd_out(n);
            Usb::stall(usb_ep_out(n), true);
            const bool halted = Usb::stalled(usb_ep_out(n)) && enabled(out_ctl(n));
            Usb::stall(usb_ep_out(n), false);
            b.verdict("halted and released: the eight still armed, DATA0, on endpoint ", n == 1u ? "1" : "3",
                      halted && !Usb::stalled(usb_ep_out(n)) && enabled(out_ctl(n)) && !naks(out_ctl(n)) && !data1(out_ctl(n)) &&
                          Usb::out_armed(n) == credits);
        }

        // Endpoint zero through its hand-over.
        const uint32_t zero = room(0);
        b.verdict("endpoint zero: a packet offered, a reception armed",
                  Usb::submit_in(0, packet.first(64)) == UsbSubmit::offered && enabled(in_ctl(0)) && zero - room(0) == 16u &&
                      Usb::submit_out(0, 64) == UsbSubmit::offered && enabled(out_ctl(0)) && Usb::setup_count() == 3u);
        const uint32_t stale = Usb::stale_answers();
        Usb::withdraw_control();
        b.verdict("both withdrawn, as at a setup packet: nothing left to send, and counted",
                  !enabled(in_ctl(0)) && room(0) == zero && naks(out_ctl(0)) && Usb::stale_answers() - stale == 1u);
        Usb::withdraw_control();
        b.verdict("withdrawn again with nothing there: not counted", Usb::stale_answers() - stale == 1u);
        b.verdict("and its stall on both directions",
                  Usb::stall_control() == UsbSubmit::offered && Usb::stalled(usb_ep_in(0)) && Usb::stalled(usb_ep_out(0)));
        // ES0287 2.12.6: the address and the frame interval read wrong just
        // after a store, so what the second one reads it must not put back.
        Usb::set_address(0x25);
        Usb::set_address(0x5A);
        Tools::settle();
        b.verdict("an address set over another at once: the second, and nothing else of the register moved",
                  Usb::address() == 0x5Au && Dcfg::dad.in(regs().DCFG) == 0x5Au && Dcfg::pfivl.in(regs().DCFG) == 0u);

        Usb::deconfigure_endpoints();
        bool off = true;
        for (uint8_t n = 1; n < numbers; ++n) {
            off = off && ((in_ctl(n) | out_ctl(n)) & (Diepctl::epena.mask | Diepctl::stall.mask)) == 0u;
        }
        b.verdict("deconfigured, no transfer, no halt and no claim is left",
                  off && Usb::out_armed(1) == 0u && Usb::out_credits(3) == 0u &&
                      Usb::submit_in(2, packet.first(1)) == UsbSubmit::refused);
        b.equals("waits of the release at their bound", Usb::disable_runouts() - hand.runouts, 0u);
        b.verdict("the global OUT NAK is lifted", (regs().GINTSTS & Gintsts::gonakeff.mask) == 0u);
    }

    // =========================================================================
    // f - a bus nobody talks on
    // =========================================================================
    static void silence() {
        auto& b = Desk::bench;
        const UsbDeviceTallies t0 = Device::tallies();
        const uint32_t early = Usb::early_suspends();
        const uint32_t sessions = Usb::sessions();
        const uint32_t runouts = Usb::disable_runouts();
        const uint8_t before = Probe::attach_replies;
        (void)post<Device>(UsbAttach{reply_to<Probe, UsbAttachReply>()});
        const bool raised = turn_until([] { return Usb::clocked() && Usb::pulled_up(); }, 300);
        const uint32_t up_at = Desk::cycles();
        const bool suspended = raised && turn_until([] { return Device::state().suspended; }, 50);
        const uint32_t waited = Desk::cycles() - up_at;
        b.verdict("the pull-up rises, and the attach is answered",
                  raised && Probe::attach_replies != before && Probe::last == UsbAttachResult::attached);
        // The manual ties SRQINT to VBUS in range (22.16.2) and does not say
        // what it does where VBUS is not sensed.
        say("sessions the core reported: ", Usb::sessions() - sessions, " (the model: 1)");
        // A host waits 100 ms before it touches a device it sees appear (USB
        // 2.0 7.1.7.3). 22.5.2: 3 ms with no traffic are an early suspend,
        // and the suspend is confirmed 3 ms after it (the register's own
        // text, "USBSUSP", says 3 ms in all, which no bench has seen). They
        // are counted on the core's 48 MHz, a crystal's, within 0.25 % at the
        // worst USB allows, 15 us; the raise and the suspend are each read
        // one turn of the kernel late.
        b.verdict("a suspend is seen, an early one before it",
                  suspended && since(Device::tallies().suspends, t0.suspends) == 1u && Usb::early_suspends() - early == 1u);
        b.within("six milliseconds after the raise", waited, us(5'900), us(6'250), "cycles");
        b.verdict("the core says so too", Usb::suspended() && !Usb::erratic_error());
        b.verdict("the device keeps its own state", Device::state().state == UsbBusState::powered && Device::address() == 0u);
        // 22.8: the PHY's clock and HCLK may stop on a suspended bus.
        Usb::gate_clocks(true);
        b.verdict("its clocks stopped, the PHY is suspended",
                  Tools::wait([] { return Usb::phy_suspended(); }, us(100)));
        // The release starts them again first: under a stopped clock no flush
        // ends, and one waited for to its bound is 200000 polls, 1.2 ms at
        // the least a poll can take at 168 MHz, a cycle.
        const uint32_t t1 = Desk::cycles();
        const bool left = detach();
        b.at_most("a detach with them stopped is answered at once", Desk::cycles() - t1, us(1'100), "cycles");
        b.verdict("and off again, every wait answered", left && !Usb::clocked() && Usb::disable_runouts() == runouts);
    }

    // =========================================================================
    // h - what the processor pays
    // =========================================================================
    static void costs() {
        const ByHand hand;
        alignas(4) std::array<uint8_t, 64> bytes{};
        (void)Usb::configure_endpoint(usb_ep_in(2), bulk, 64);
        // The whole of a figure: two readings of the counter are in it.
        cost("the counter read twice", [] {});
        cost("a register read", [] { (void)Usb::setup_count(); });
        cost("an entry of the vector's with nothing to report", [] { (void)Usb::take_events(); });
        cost("64 bytes offered on endpoint zero, its hand-over in it", [&] { (void)Usb::submit_in(0, bytes); },
             [] { Usb::withdraw_control(); });
        cost("an empty packet offered, its hand-over in it", [] { (void)Usb::submit_in(0, {}); },
             [] { Usb::withdraw_control(); });
        cost("an answer nobody took withdrawn", [] { Usb::withdraw_control(); }, [&] {
            Usb::withdraw_control();
            (void)Usb::submit_in(0, bytes);
        });
        cost("a halt and its release", [] {
            Usb::stall(usb_ep_in(2), true);
            Usb::stall(usb_ep_in(2), false);
        });
        cost("a release with one packet offered", [] { Usb::deconfigure_endpoints(); }, [&] {
            (void)Usb::configure_endpoint(usb_ep_in(2), bulk, 64);
            (void)Usb::submit_in(2, bytes);
        });
        say("the hand-over's race is closed while it takes less than ",
            static_cast<uint32_t>(uint64_t{Clock::hz} * usb_host_gap_ns / 1'000'000'000u), " cycles");
        Desk::bench.verdict("no wait of a release at its bound", Usb::disable_runouts() == hand.runouts);
    }

    // =========================================================================
    // i - a host's enumeration, and its frames
    // =========================================================================
    static void enumeration() {
        auto& b = Desk::bench;
        const UsbDeviceTallies t0 = Device::tallies();
        const uint32_t ends = Usb::enumerations();
        const uint32_t runouts = Usb::disable_runouts();
        const uint32_t mismatches = Usb::mode_mismatches();
        const Session s;
        if (!s.on) {
            return;
        }
        const UsbDeviceTallies t1 = Device::tallies();
        const uint8_t given = Device::address();
        b.verdict("the host reset the bus, gave an address and configured the device",
                  since(t1.resets, t0.resets) >= 1u && given != 0u && Usb::address() == given);
        b.verdict("the core reported each reset's end, at full speed",
                  Usb::enumerations() - ends >= 1u && Usb::enumerations() - ends <= since(t1.resets, t0.resets) &&
                      Usb::enumerated_speed() == 3u);
        b.verdict("no answer came late, none was refused, nothing failed",
                  since(t1.stale_answers, t0.stale_answers) == 0u && since(t1.refusals, t0.refusals) == 0u &&
                      since(t1.faults, t0.faults) == 0u && Usb::mode_mismatches() == mismatches &&
                      Usb::disable_runouts() == runouts);
        b.verdict("the device is awake", !Device::state().suspended && !Usb::suspended());
        b.verdict("the class's three IN endpoints have a FIFO each",
                  Usb::fifo_words_used() == Usb::rx_words + Usb::ep0_tx_words + 3u * 16u);
        b.verdict("eight receptions are armed on each OUT endpoint, under its number shared or not",
                  Usb::out_armed(1) == credits && Usb::out_armed(2) == credits && Usb::out_armed(3) == credits);
        const uint16_t first = Usb::frame();
        b.verdict("the frame number moves", turn_until([first] { return Usb::frame() != first; }, 10));
        const uint32_t from = Desk::cycles();
        const uint16_t f0 = Usb::frame();
        while (Desk::cycles() - from < us(100'000)) {
            turn();
        }
        const auto frames = static_cast<uint16_t>((Usb::frame() - f0) & 0x7FFu);
        // One a millisecond: a hundred, one more or fewer as the ends fall.
        b.within("frames in a hundred milliseconds", frames, 99u, 101u);
        say("address ", given, ", ", since(t1.setups, t0.setups), " requests, the slowest answered in ",
            t1.worst_answer_ticks, " ms; setup packets left to take ", Usb::setup_count());
    }

    // =========================================================================
    // k, l, m - data
    // =========================================================================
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
            b.verdict("runs of 1 to 16384 bytes, whole and in order, on endpoint ", n == 1u ? "1" : "3", all);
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
            b.verdict("runs of 1 to 16384 bytes, whole and in order, on endpoint ", n == 2u ? "2" : "3", all);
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
            // The eight armed receptions are filled, and nothing after them.
            const bool eight = turn_until([n] { return Far::out(n).packets == credits; }, 2'000);
            turn_for(20);
            b.verdict("eight receptions armed: eight packets taken, and then none, on endpoint ", n == 1u ? "1" : "3",
                      eight && Far::out(n).packets == credits && Usb::out_armed(n) == 0u && Usb::out_credits(n) == 0u &&
                          !Desk::Host::answer().has_value());
            {
                const typename Far::Hold hold;
                Far::arm_one(n);
            }
            const bool one = turn_until([n] { return Far::out(n).packets == credits + 1u; }, 2'000);
            turn_for(5);
            b.verdict("one more armed: one more taken, on endpoint ", n == 1u ? "1" : "3",
                      one && Far::out(n).packets == credits + 1u);
            {
                const typename Far::Hold hold;
                Far::close_pipe(n, false);
            }
            b.verdict("all of them again: the rest comes whole, on endpoint ", n == 1u ? "1" : "3",
                      answer().ok() && got(n, 1'000, 16));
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
        // packet, the host in the middle of the other sixty-one. The core
        // takes packets ahead of the vector while its transfer has room, and
        // the third lies in a transfer of eight at most: seven more may be in
        // the receive FIFO already, at any speed of the processor.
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
        b.verdict("halted by the device in the middle of a run: the host is stalled, seven more packets at most",
                  cut.status == UsbAnswer::Status::stalled && halted && sound && taken >= 3u && taken <= 10u);
        say(taken, " packets taken");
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
            // A packet already offered when the halt comes stands behind it.
            send(n, 100, 66);
            const bool over = ask(UsbOrder::halt, address).ok() && Far::in(n).held == 0u;
            const UsbAnswer c = ask(UsbOrder::in, n, 100, 66);
            b.verdict("halted over a packet offered, the packet comes after the clear",
                      over && c.status == UsbAnswer::Status::stalled && ask(UsbOrder::clear, address).ok() &&
                          ask(UsbOrder::in, n, 100, 66).ok());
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
            b.verdict("the bus falls silent: suspended, the core and the class with it",
                      seen && Usb::suspended() && Far::suspended);
            if (host_wakes != 0u) {
                // 22.8: the core starts its clocks itself at the resume.
                Usb::gate_clocks(true);
                b.verdict("its clocks stopped meanwhile", Tools::wait([] { return Usb::phy_suspended(); }, us(100)));
            } else {
                turn_for(10);
                b.verdict("no frame passes", Usb::frame() == frame);
                // 22.16.4, RWUSIG: from 1 to 15 ms.
                Usb::remote_wakeup(true);
                turn_for(5);
                Usb::remote_wakeup(false);
            }
            const bool woke = turn_until([frame] { return !Device::state().suspended && Usb::frame() != frame; }, 500);
            const UsbDeviceTallies t1 = Device::tallies();
            b.verdict(host_wakes != 0u ? "the host resumes it: awake, frames again, still configured"
                                       : "the device's signalling wakes the host: the same",
                      woke && configured() && !Usb::suspended() && !Usb::phy_suspended() &&
                          since(t1.resumes, t0.resumes) == 1u && since(t1.suspends, t0.suspends) == 1u);
            b.verdict("and the bytes go both ways", both_ways(90));
        }
    }

    // =========================================================================
    // s - bulk both ways with the vector kept waiting
    // =========================================================================
    static void loaded() {
        auto& b = Desk::bench;
        if constexpr (requires { Desk::load(true); }) {
            const Session s;
            if (!s.on) {
                return;
            }
            const uint32_t runouts = Usb::disable_runouts();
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
            const bool again = ask(UsbOrder::configure, 1).ok() && both_ways(150);
            const uint32_t blocks = Desk::load_blocks();
            const bool sound = Desk::load(false);
            b.verdict("32 KB echoed under load, whole and in order", all);
            b.verdict("a configuration set again under it, both ways sound", again && Usb::disable_runouts() == runouts);
            b.verdict("the load ran, and its own work is sound", blocks > 0u && sound);
        } else {
            b.skip("this desk has no load");
        }
    }

    // =========================================================================
    // t - a detach in the middle of a long bulk OUT
    // =========================================================================
    static void cut_short() {
        auto& b = Desk::bench;
        // A packet takes the wire some 50 us, token to handshake (35 + 35 +
        // 512 + 19 bit times and the gaps), and the host sends them back to
        // back. The detach comes a quarter of that later each time, so that
        // its release meets the packet under way and not the gap after it.
        for (const uint32_t late : {0u, 13u, 26u, 39u}) {
            const Session s;
            if (!s.on) {
                return;
            }
            const uint32_t runouts = Usb::disable_runouts();
            const uint8_t before = Probe::detach_replies;
            expect(1, 170);
            Desk::Host::order(UsbOrder::out, 1, 65'536, 170);
            const bool running = turn_until([] { return Far::out(1).packets >= 20u; }, 2'000);
            const uint32_t from = Desk::cycles();
            while (Desk::cycles() - from < us(late)) {
                Desk::idle();
            }
            // A detach puts the class at rest, so its count is read first.
            bool sound = false;
            {
                const typename Far::Hold hold;
                const auto& p = Far::out(1);
                sound = p.packets < 1'024u && p.bytes == 64u * p.packets && p.wrong == 0u && p.refused == 0u;
            }
            // The release waits for the end of the packet under way at most;
            // one wait to its bound is 200000 polls, 1.2 ms at the least a
            // poll can take at 168 MHz, a cycle.
            const uint32_t t0 = Desk::cycles();
            (void)post<Device>(UsbDetach{reply_to<Probe, UsbDetached>()});
            const bool left = turn_until([before] { return Probe::detach_replies != before; }, 300);
            b.at_most("detached in the middle of the run, in", Desk::cycles() - t0, us(1'000), "cycles");
            const bool closed = !Usb::clocked();
            b.verdict("the run was under way, what had come of it is sound, the core is off",
                      running && sound && left && closed);
            b.equals("waits of the release at their bound", Usb::disable_runouts() - runouts, 0u);
            // The computer's transfer has four seconds before it is given up.
            const UsbAnswer a = answer(6'000);
            b.verdict("the host's transfer ends in an error",
                      a.status != UsbAnswer::Status::silent && !a.ok());
        }
    }

    // =========================================================================
    // u - bulk both ways with the processor asleep in between
    // =========================================================================
    static void asleep() {
        auto& b = Desk::bench;
        if constexpr (requires { Desk::sleep(); }) {
            const Session s;
            if (!s.on) {
                return;
            }
            {
                const typename Far::Hold hold;
                Far::send_back(1, 2);
            }
            // Asleep from the order to the answer. No time is judged, for the
            // desk's counter may stop with the processor. A computer gives
            // each transfer four seconds, and an echo that fails takes two of
            // them, one each way, before it answers.
            Parts::sleeps = Parts::woken = 0;
            Parts::dozes = true;
            const UsbAnswer a = ask(UsbOrder::echo, 0x21, 32u * 512u, 180, 512, 10'000);
            Parts::dozes = false;
            (void)rests(2);
            const typename Far::Hold hold;
            b.verdict("16 KB echoed, whole and in order, the processor asleep whenever it has nothing to do",
                      a.ok() && Far::out(1).wrong == 0u);
            b.verdict("the core's interrupt ends its sleep", Parts::woken != 0u);
            say(Parts::sleeps, " sleeps, ", Parts::woken, " ended by the core; the echo's status ",
                static_cast<uint8_t>(a.status), ", ", a.value, " bytes");
            if (!a.ok() || Parts::woken == 0u) {
                say("and letter m passes: the core has no clock while the processor sleeps. See what the chip's "
                    "table does in bus_clock() to the core's enables in Sleep");
            }
        } else {
            b.skip("this desk does not sleep");
        }
    }
};

} // namespace brio
