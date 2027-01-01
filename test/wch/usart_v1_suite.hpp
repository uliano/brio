/*
 * usart_v1_suite.hpp
 *
 * The test suite of WCH's USART, version 1 (brio/wch/usart_v1.hpp): one set of
 * letters for every chip that carries the block, and for its model on a PC. It
 * judges the driver against the block's description, the manual's
 * (CH32FV2x_V3xRM chapter 18, whose section numbers the comments give) and the
 * registers' (brio/wch/regs/usart_v1.hpp), and it judges nothing else: not the
 * core that runs it, not its compiler, not the family's other drivers.
 *
 * THE LINK is one instance and ONE WIRE, from its own TX pad to its own RX pad.
 * What it sends it receives. Two ends that share a mistake understand each
 * other, so the program's own hand is the second instrument: it reads a frame
 * off the wire bit by bit, and with the TX pad taken back as a plain output it
 * makes the frames no transmitter would - a wrong parity, a missing stop bit, a
 * glitch, a break of any length, an infrared pulse. In the one-wire modes the
 * block leaves its RX pad alone, and the hand on it is the wire's other end.
 * Where a second wire joins RTS to CTS, and where the CK pad is brought out, two
 * letters more have something to look at.
 *
 * THE DESK is the type the suite is a template over, everything that is not the
 * block:
 *
 *     struct Desk {
 *         using Chip = ...;                  // the chip's table of its USARTs (WchUsartV1Chip)
 *         using Clock = ...;                 // the program's clock, running, and
 *         static constexpr Clock clock{};    // one object of it
 *         using Pull = ...;                  // the family's names for a pad's pull: none, up, down
 *         static constexpr uint8_t port = 2, code = 0;       // the instance, and its pads' column
 *         static constexpr bool open_drain = true;           // the TX pad can be one
 *         static constexpr bool flow_joined = true;          // RTS wired to CTS
 *         static constexpr bool clock_pad = true;            // CK brought out, and nobody on it
 *         static void hand_clock_over();                     // its pad to the block (optional)
 *         static void tx_listens();          // the TX pad heard by the block and driven by nobody
 *         using TxEngine = ..., RxEngine = ...;              // DMA engines, or Chip::NoEngine
 *         using Placement = InRam;           // optional: a second place for the hot paths
 *         static void rx_fails();            // optional: RxEngine's next beat ends in a transfer
 *                                            // error, staged under the running engine
 *         template <typename F> static void against_the_rules(F f);   // optional: a model's breaches
 *         static uint32_t cycles();          // a counter at Clock::hz, 32 bits
 *                                            // (the kernel tick's will do: masked_limit)
 *         static void idle();                // one turn of a wait with no register in it
 *         using Console = ...;               // where print() goes
 *         static inline ... bench;           // a TestBench, or anything with its verdicts' verbs
 *     };
 *     using Suite = brio::WchUsartV1Suite<Desk>;
 *
 * The program binds Suite::isr() to the instance's vector and Suite::dma_isr()
 * to each engine's, calls Suite::letters() once and drives the bench's menu. A
 * mode the instance has not got, or whose pad the desk does not name, is skipped
 * with its reason.
 *
 * TIME is counted in cycles of the desk's counter, and a bit time is given in
 * them; the instance may sit on a slower bus, and WchUsartV1Tools::divisor()
 * turns a bit into its divisor.
 *
 * HOW A VERDICT STAYS INDEPENDENT OF THE CORE. The core is slower than the wire
 * in some images, so no letter needs it to be quick:
 *
 *  - frames go one at a time, the next one written when the last has been read;
 *  - a TIME is known between two looks at the counter, and the verdict asks
 *    whether the manual's figure lies between them. A core whose looks are too
 *    far apart says so and judges nothing;
 *  - the hand's bits last 16384 cycles, and its edges are counted from the
 *    first, so that a look or an interrupt's body moves one and not the next;
 *  - a STREAM through the transport runs at a rate at which a frame is
 *    thousands of cycles, and what is judged is bytes and counts;
 *  - what the core costs is printed and fails nothing.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <array>
#include <bit>
#include <span>

#include "util/clock.hpp"
#include "util/placement.hpp"
#include "util/print.hpp"
#include "wch/usart_v1.hpp"

#include "usart_v1_tools.hpp"

namespace brio {

template <typename Desk>
class WchUsartV1Suite : WchUsartV1Tools<Desk> {
    using Tools = WchUsartV1Tools<Desk>;
    using typename Tools::FarEnd;
    using typename Tools::Flow;
    using typename Tools::Got;
    using typename Tools::Instant;
    using typename Tools::Lapse;
    using typename Tools::Sender;
    using Tools::brings;
    using Tools::bus;
    using Tools::byte;
    using Tools::close;
    using Tools::divisor;
    using Tools::errors;
    using Tools::framed;
    using Tools::get;
    using Tools::grain;
    using Tools::hz;
    using Tools::lapse;
    using Tools::off_the_wire;
    using Tools::open;
    using Tools::open_quiet;
    using Tools::patience;
    using Tools::pause;
    using Tools::put;
    using Tools::quiet;
    using Tools::rise;
    using Tools::say;
    using Tools::settle;
    using Tools::timed;
    using Tools::until;
    using Tools::us;
    using Tools::wait;
    using Tools::word;

    using C = typename Desk::Chip;
    using R = typename Tools::R;
    using Tx = typename Tools::Tx;
    using Rx = typename Tools::Rx;
    using Pull = typename Desk::Pull;
    using Regs = WchUsartV1Regs;
    using Ctlr1 = Regs::Ctlr1;
    using Ctlr2 = Regs::Ctlr2;
    using Ctlr3 = Regs::Ctlr3;
    using Gpr = Regs::Gpr;
    using Bits = WchUsartV1Bits;
    using Parity = WchUsartV1Parity;
    using Stop = WchUsartV1Stop;
    using Format = WchUsartV1Format;
    using Wake = WchUsartV1Wake;
    using Flag = WchUsartV1Flag;
    using NoEngine = typename C::NoEngine;

    static constexpr bool engines = Desk::TxEngine::present;
    static_assert(engines == Desk::RxEngine::present, "the desk names both DMA engines or neither");

    /// A bit time for frames read one by one, one for a stream through the
    /// transport, one for what is watched on a pad and one for what a hand makes:
    /// in cycles.
    static constexpr uint32_t stepped = 512;
    static constexpr uint32_t streamed = 1024;
    static constexpr uint32_t watched = 4096;
    static constexpr uint32_t by_the_hand = 16384;
    static constexpr uint32_t frame_limit = 40u * watched + us(200);
    /// The longest the guard may be held here: under one tick, a millisecond. A
    /// desk's counter may be the kernel tick's, whose timer starts again by itself
    /// and keeps one flag of it: with every interrupt masked for longer, the periods
    /// past the first are lost, and a wait that looks at it ends at once or never.
    /// What takes longer holds off the port's own lines and leaves the tick alive.
    static constexpr uint32_t masked_limit = hz / 1000u;
    /// The port's vector and its receive channel's, held off and let go: what came
    /// meanwhile is taken then.
    static void vectors_off() {
        C::Interrupts::disable(R::irq);
        C::Interrupts::disable(Desk::RxEngine::irq_line);
    }
    static void vectors_on() {
        C::Interrupts::enable(Desk::RxEngine::irq_line);
        C::Interrupts::enable(R::irq);
    }

public:
    WchUsartV1Suite() = delete;

    static void letters() {
        auto& b = Desk::bench;
        b.letter('a', "the registers after a reset, and what each verb writes", registers);
        b.letter('b', "what is refused: a mode beside another, a value the block has not", refusals);
        b.letter('c', "the divisor, timed", rates);
        b.letter('d', "frames: every length, parity and stop, round the loop and on the wire", formats);
        b.letter('e', "the receiver's errors, each beside its character, and a break", receive_errors);
        b.letter('f', "one register each way: overrun, TXE and TC, and what clears them", one_register);
        b.letter('g', "silence: the idle line", silence);
        b.letter('h', "mute mode, out by an idle line and by an address", mute);
        b.letter('i', "LIN: the break and its detector", lin);
        b.letter('j', "RTS and CTS", flow_control);
        b.letter('k', "the synchronous master, its clock read on the pad", synchronous);
        b.letter('l', "IrDA: the encoder's pulses and the decoder", infrared);
        b.letter('m', "a smartcard: guard time, a NACK each way, its clock", smartcard);
        b.letter('n', "one wire", single_wire);
        b.letter('o', "the interrupts, each by its own flag", interrupts);
        b.letter('p', "the registers of a later lot", later_lot);
        b.letter('q', "the transport: a stream, its edges and its end", stream_letter);
        b.letter('r', "the transport in its other shapes", shapes);
        b.letter('s', "the transport's losses: a consumer that stops, a late vector, bad frames", losses);
        b.letter('t', "the transport on the DMA engines", on_engines);
        b.letter('u', "bad frames under the receive engine, and vectors held off", under_the_engine);
        b.letter('v', "a rate changed under the transport", rate_changes);
        b.letter('w', "release(): what it leaves behind", releases);
        b.letter('x', "a receive engine stopped by a transfer error", failed_engine);
    }

    // ---- what the vectors run ------------------------------------------------------

    static void isr() {
        entries_ = entries_ + 1u;
        body_();
    }
    static void dma_isr() {
        dma_entries_ = dma_entries_ + 1u;
        dma_body_();
    }

private:
    static void nothing() {}
    static inline void (*volatile body_)() = nothing;
    static inline void (*volatile dma_body_)() = nothing;
    static inline volatile uint32_t entries_ = 0;
    static inline volatile uint32_t dma_entries_ = 0;
    static inline volatile bool edge_ = false;

    static void verdict(const char* name, bool ok) { Desk::bench.verdict(name, ok); }
    static void verdict(const char* name, const char* more, bool ok) { Desk::bench.verdict(name, more, ok); }
    static bool nothing_more() { return true; }

    /// A word round the loop, with the flags it came with.
    static Got cross(uint16_t v, uint32_t limit = frame_limit) { return put(v, limit) ? get(limit) : Got{}; }
    static constexpr Got clean_got(uint32_t v) { return {static_cast<uint16_t>(v), 0u, true}; }
    /// Every character out, and told by the receiver. The two are not one instant:
    /// the manual says of RXNE and of TC only that they come with the end of the
    /// frame. So a look at the receiver waits a while after TC.
    static bool sent_all(uint32_t limit = 12u * frame_limit) {
        const bool sent = wait([] { return R::flag(Flag::tc); }, limit);
        pause(streamed);
        return sent;
    }
    /// The hand on the wire of a loop: the TX pad is the program's until
    /// Sender::give_back() or close().
    static void hand_takes_over() {
        Sender::take();
        settle();
    }
    /// One frame from the hand on the loop's wire, and the time in which it is told.
    static void hand_sends(uint32_t w, uint32_t width = 8, bool stop = true, uint32_t bit = by_the_hand) {
        Tools::template by_hand<Sender>(1, width + 2u, bit, [=](uint32_t) { return framed(w, width, stop); });
        pause(bit / 2u);
    }

    /// Behind an SBK break the CH32V203C8T6's transmitter sends the character it
    /// sent last once more, of which the manual says nothing: whatever comes there
    /// is said and taken, and the next character is judged on a quiet line.
    static void behind_a_break(uint32_t bit) {
        pause(14u * bit);
        if (R::flag(Flag::rxne)) {
            say("behind the break, unasked: ", hex(get(bit).word));
        }
    }

    // =============================================================================
    // a - the registers
    // =============================================================================

    /// The registers a driver configures, as they stand.
    struct Words {
        uint32_t ctlr1, ctlr2, ctlr3, brr, gpr;
        bool operator==(const Words&) const = default;
    };
    static constexpr Words reset_words{Ctlr1::reg.reset, Ctlr2::reg.reset, Ctlr3::reg.reset, Regs::Brr::reg.reset,
                                       Gpr::reg.reset};
    static Words words() {
        auto& r = R::regs();
        const uint32_t c1 = r.CTLR1, c2 = r.CTLR2, c3 = r.CTLR3, brr = r.BRR, gpr = r.GPR;
        return {c1, c2, c3, brr, gpr};
    }
    static void wrote(const char* what, const Words& expected) {
        const Words w = words();
        verdict(what, w == expected);
        if (!(w == expected)) {
            say("CTLR1 ", hex(w.ctlr1), " CTLR2 ", hex(w.ctlr2), " CTLR3 ", hex(w.ctlr3), " BRR ", hex(w.brr), " GPR ",
                hex(w.gpr));
        }
    }
    static void fresh() {
        R::bus_clock(true);
        R::reset();
    }

    static void registers() {
        fresh();
        wrote("after a reset pulse every control register holds its reset value", reset_words);
        // CTS may have been told of its pad's level.
        verdict("and the status says an empty transmitter and an empty receiver",
                (R::status() & ~Flag::cts) == Regs::Statr::reg.reset && R::tx_empty() && R::tx_complete() && !R::rx_ready());

        bool ok = R::configure({.bits = Bits::eight, .parity = Parity::odd, .stop = Stop::two}, 0x1234);
        Words w = reset_words;
        w.ctlr1 = Ctlr1::m | Ctlr1::pce | Ctlr1::ps;
        w.ctlr2 = Ctlr2::stop.of(2);
        w.brr = 0x1234;
        wrote("configure(): 8 bits, odd parity, 2 stop bits", w);
        ok = R::configure({.bits = Bits::seven, .parity = Parity::even}, 0xFEDC) && ok;
        w.ctlr1 = Ctlr1::pce;
        w.ctlr2 = 0;
        w.brr = 0xFEDC;
        wrote("configure(): 7 bits, even parity, 1 stop bit, nothing left of the frame before", w);
        ok = R::configure({.bits = Bits::nine}, 0x0100) && ok;
        w.ctlr1 = Ctlr1::m;
        w.brr = 0x0100;
        wrote("configure(): 9 bits", w);

        ok = R::mute_mode({.wake = Wake::address_mark, .address = 0x0A}) && R::set_brr(0x0205) && R::brr() == 0x0205u && ok;
        R::transmitter(true);
        R::receiver(true);
        w.ctlr1 |= Ctlr1::wake | Ctlr1::te | Ctlr1::re;
        w.ctlr2 = Ctlr2::add.of(0x0A);
        w.brr = 0x0205;
        wrote("mute mode with its address, the divisor alone, TE and RE", w);
        ok = R::configure({.parity = Parity::even}, 0x0205) && ok;
        w.ctlr1 |= Ctlr1::pce;
        wrote("a frame configured later leaves them", w);
        ok = R::mute() && R::muted() && ok;
        w.ctlr1 |= Ctlr1::rwu;
        wrote("the receiver asleep", w);
        R::unmute();
        ok = !R::muted() && R::mute_mode({.address = 0x05}) && ok;
        R::transmitter(false);
        R::receiver(false);
        w.ctlr1 = Ctlr1::m | Ctlr1::pce;
        w.ctlr2 = Ctlr2::add.of(0x05);
        wrote("and awake, a second address over the first, TE and RE down", w);
        ok = R::stop_bits(Stop::half) && Ctlr2::stop.in(R::regs().CTLR2) == 1u && R::stop_bits(Stop::one_and_half) &&
             Ctlr2::stop.in(R::regs().CTLR2) == 3u && R::stop_bits(Stop::two) && Ctlr2::stop.in(R::regs().CTLR2) == 2u &&
             R::stop_bits(Stop::one) && ok;
        wrote("the four stop codes, and the address beside them", w);

        if constexpr (R::has.flow_control) {
            ok = R::flow_control(true, false) && R::rts_enabled() && !R::cts_enabled() && ok;
            ok = R::flow_control(false, true) && !R::rts_enabled() && R::cts_enabled() && ok;
            ok = R::flow_control(true, true) && ok;
            w.ctlr3 = Ctlr3::rtse | Ctlr3::ctse;
            wrote("RTS and CTS", w);
            ok = R::flow_control(false, false) && ok;
            w.ctlr3 = 0;
            wrote("and neither", w);
        }

        fresh();
        ok = R::configure({}, 0x0100) && R::mute_mode({.address = 0x03}) && ok;
        w = reset_words;
        w.brr = 0x0100;
        ok = R::lin({.break_11bit = true, .break_interrupt = true}) && R::lin_enabled() && ok;
        w.ctlr2 = Ctlr2::add.of(3) | Ctlr2::linen | Ctlr2::lbdl | Ctlr2::lbdie;
        wrote("LIN", w);
        ok = R::lin({}) && ok;
        w.ctlr2 = Ctlr2::add.of(3) | Ctlr2::linen;
        wrote("LIN again, its two choices the other way", w);
        R::lin_off();
        w.ctlr2 = Ctlr2::add.of(3);
        verdict("and off", !R::lin_enabled() && R::regs().CTLR2 == w.ctlr2);
        if constexpr (R::has.synchronous) {
            ok = R::synchronous({.clock_idle_high = true, .capture_second_edge = true, .last_bit_clock = true}) &&
                 R::synchronous_enabled() && ok;
            w.ctlr2 |= Ctlr2::clken | Ctlr2::cpol | Ctlr2::cpha | Ctlr2::lbcl;
            wrote("the synchronous master", w);
            ok = R::synchronous({}) && ok;
            w.ctlr2 = Ctlr2::add.of(3) | Ctlr2::clken;
            wrote("again, its three choices the other way", w);
            ok = R::synchronous({.clock_idle_high = true, .capture_second_edge = true, .last_bit_clock = true}) &&
                 R::synchronous_off() && !R::synchronous_enabled() && ok;
            w.ctlr2 = Ctlr2::add.of(3);
            wrote("the clock off, nothing left of it", w);
        } else {
            verdict("no synchronous clock is one that is off", !R::synchronous_enabled());
        }
        ok = R::irda({.low_power = true, .prescaler = 0x9C}) && R::irda_enabled() && R::prescaler() == 0x9Cu && ok;
        w.ctlr3 = Ctlr3::iren | Ctlr3::irlp;
        w.gpr = 0x9C;
        wrote("IrDA in low power", w);
        ok = R::irda({}) && ok;
        w.ctlr3 = Ctlr3::iren;
        w.gpr = 1;
        wrote("and in its normal mode", w);
        R::irda_off();
        ok = !R::irda_enabled() && R::half_duplex(true) && R::half_duplex() && ok;
        w.ctlr3 = Ctlr3::hdsel;
        wrote("the single wire", w);
        ok = R::half_duplex(false) && !R::half_duplex() && ok;
        w.ctlr3 = 0;
        if constexpr (R::has.smartcard) {
            ok = R::smartcard({.nack = true, .guard_time = 0x21, .clock_prescaler = 19}) && R::smartcard_enabled() &&
                 R::guard_time() == 0x21u && ok;
            w.ctlr2 |= Ctlr2::stop.of(3) | Ctlr2::clken;
            w.ctlr3 = Ctlr3::scen | Ctlr3::nack;
            w.gpr = Gpr::gt.of(0x21) | 19u;
            wrote("the smartcard", w);
            ok = R::smartcard({.nack = false, .guard_time = 0x12, .clock_prescaler = 6}) && ok;
            w.ctlr3 = Ctlr3::scen;
            w.gpr = Gpr::gt.of(0x12) | 6u;
            wrote("again, nothing left of the first", w);
            R::smartcard_off();
            w.ctlr3 = 0;
            wrote("off, its stop bits and its clock kept", w);
            // GPR holds the card's guard time beside the prescaler (18.10.7).
            if constexpr (R::has.synchronous) {
                ok = R::stop_bits(Stop::one) && R::synchronous_off() && R::irda({}) && ok;
                w.ctlr2 &= ~(Ctlr2::stop | Ctlr2::clken);
                w.ctlr3 = Ctlr3::iren;
                w.gpr = Gpr::gt.of(0x12) | 1u;
                wrote("IrDA behind it, the guard time kept", w);
                R::irda_off();
            }
        }
        verdict("no smartcard reads back as one", !R::smartcard_enabled());

        fresh();
        R::interrupts(Ctlr1::idleie | Ctlr1::rxneie | Ctlr1::peie, true);
        w = reset_words;
        w.ctlr1 = Ctlr1::idleie | Ctlr1::rxneie | Ctlr1::peie;
        wrote("interrupt enables, more than one at once", w);
        R::interrupts(Ctlr1::rxneie, false);
        w.ctlr1 = Ctlr1::idleie | Ctlr1::peie;
        wrote("and one of them back", w);
        R::interrupts(Ctlr1::idleie | Ctlr1::peie, false);
        struct One {
            void (*set)(bool);
            uint32_t ctlr1, ctlr2, ctlr3;
        };
        constexpr One ones[] = {
            {R::rxne_interrupt, Ctlr1::rxneie, 0, 0}, {[](bool on) { R::txe_interrupt(on); }, Ctlr1::txeie, 0, 0},
            {R::tc_interrupt, Ctlr1::tcie, 0, 0},     {R::idle_interrupt, Ctlr1::idleie, 0, 0},
            {R::parity_interrupt, Ctlr1::peie, 0, 0}, {R::break_interrupt, 0, Ctlr2::lbdie, 0},
            {R::error_interrupt, 0, 0, Ctlr3::eie},   {R::dma_transmit, 0, 0, Ctlr3::dmat},
            {R::dma_receive, 0, 0, Ctlr3::dmar},
        };
        uint32_t right = 0;
        for (const One& one : ones) {
            one.set(true);
            Words x = reset_words;
            x.ctlr1 = one.ctlr1;
            x.ctlr2 = one.ctlr2;
            x.ctlr3 = one.ctlr3;
            right += words() == x;
            one.set(false);
            right += words() == reset_words;
        }
        if constexpr (R::has.flow_control) {
            R::cts_interrupt(true);
            right += R::regs().CTLR3 == Ctlr3::ctsie;
            R::cts_interrupt(false);
            right += R::regs().CTLR3 == 0u;
        } else {
            right += 2u;
        }
        R::txe_interrupt(true);
        right += R::txe_interrupt();
        R::txe_interrupt(false);
        right += !R::txe_interrupt();
        Desk::bench.equals("each enable and each DMA request, alone, on and off", right, 22u);
        verdict("no verb refused", ok);
        // The bits of a mode the chip's table says the instance has not got are
        // reserved there and hold nothing.
        if constexpr (!R::has.synchronous) {
            on_purpose([] { R::regs().CTLR2 = Ctlr2::clken | Ctlr2::cpol | Ctlr2::cpha | Ctlr2::lbcl; });
            verdict("no clock: its four bits hold nothing", R::regs().CTLR2 == 0u);
        }
        if constexpr (!R::has.smartcard) {
            on_purpose([] { R::regs().CTLR3 = Ctlr3::scen | Ctlr3::nack; });
            verdict("no smartcard: its two bits hold nothing", R::regs().CTLR3 == 0u);
        }
        R::reset();
        R::bus_clock(false);
        verdict("the clock gate reads back", !R::bus_clock());
    }

    // =============================================================================
    // b - the refusals
    // =============================================================================

    static void refusals() {
        fresh();
        // The modes the manual keeps apart (18.4 to 18.7).
        bool kept = true;
        const auto apart = [&](const char* what, auto first, auto then) {
            R::reset();
            bool ok = R::configure({}, 0x0200) && first();
            const Words before = words();
            ok = ok && !then() && words() == before;
            kept = kept && ok;
            if (!ok) {
                say("not kept apart, or written: ", what);
            }
        };
        const auto lin = [] { return R::lin({}); };
        const auto wire = [] { return R::half_duplex(true); };
        const auto irda = [] { return R::irda({}); };
        apart("LIN, one wire", wire, lin);
        apart("LIN, IrDA", irda, lin);
        apart("one wire, LIN", lin, wire);
        apart("one wire, IrDA", irda, wire);
        apart("IrDA, LIN", lin, irda);
        apart("IrDA, one wire", wire, irda);
        apart("IrDA on 2 stops", [] { return R::stop_bits(Stop::two); }, irda);
        apart("2 stops, IrDA", irda, [] { return R::stop_bits(Stop::two); });
        if constexpr (R::has.synchronous) {
            const auto clock = [] { return R::synchronous({}); };
            const auto off = [] { return R::synchronous_off(); };
            apart("LIN, the clock", clock, lin);
            apart("one wire, the clock", clock, wire);
            apart("IrDA, the clock", clock, irda);
            apart("the clock, LIN", lin, clock);
            apart("the clock, one wire", wire, clock);
            apart("the clock, IrDA", irda, clock);
            apart("the clock with TE set", [] { R::transmitter(true); return true; }, clock);
            apart("the clock with RE set", [] { R::receiver(true); return true; }, clock);
            apart("the clock taken away with TE set", [] { const bool ok = R::synchronous({}); R::transmitter(true); return ok; }, off);
            apart("the clock taken away with RE set", [] { const bool ok = R::synchronous({}); R::receiver(true); return ok; }, off);
        }
        if constexpr (R::has.smartcard) {
            const auto card = [] { return R::smartcard({}); };
            // With its stop bits and its clock taken away, only SCEN is left to say no.
            const auto bare = [] { const bool ok = R::smartcard({}); R::regs().CTLR2 = 0; return ok; };
            apart("LIN, a smartcard", bare, lin);
            apart("one wire, a smartcard", bare, wire);
            apart("IrDA, a smartcard", bare, irda);
            if constexpr (R::has.synchronous) {
                apart("the clock, a smartcard", bare, [] { return R::synchronous({}); });
            }
            apart("a smartcard, LIN", lin, card);
            apart("a smartcard, one wire", wire, card);
            apart("a smartcard, IrDA", irda, card);
            apart("a card's clock with no prescaler", nothing_more, [] { return R::smartcard({.clock_prescaler = 0}); });
            apart("or one past five bits", nothing_more, [] { return R::smartcard({.clock_prescaler = 32}); });
        }
        verdict("a mode beside one the manual keeps from it is refused in either order, and writes nothing", kept);

        kept = true;
        apart("7 bits without parity", nothing_more, [] { return R::configure({.bits = Bits::seven}, 512); });
        apart("9 bits with parity", nothing_more, [] { return R::configure({.bits = Bits::nine, .parity = Parity::even}, 512); });
        apart("a USARTDIV below 1", nothing_more, [] { return R::set_brr(15) || R::configure({}, 15); });
        apart("one past the register", nothing_more, [] { return R::set_brr(0x1'0000) || R::configure({}, 0x1'0000); });
        apart("an address past four bits", nothing_more, [] { return R::mute_mode({.address = 16}); });
        apart("IrDA with a prescaler of 0", nothing_more,
              [] { return R::irda({.prescaler = 0}) || R::irda({.low_power = true, .prescaler = 0}); });
        apart("IrDA's normal mode with one past 1", nothing_more, [] { return R::irda({.prescaler = 2}); });
        verdict("a value the block does not have is refused, and writes nothing", kept);
        verdict("the smallest divisor and the largest are taken",
                R::set_brr(16) && R::brr() == 16u && R::set_brr(0xFFFF) && R::brr() == 0xFFFFu);
        verdict("the rate it gives", R::actual_baud(65'535'000) == 1000u);
        R::reset();
        R::bus_clock(false);

        // The arithmetic of 18.3: the rate is the clock over the whole register.
        verdict("115200 baud from 72 MHz is 39 and a sixteenth, 9600 is 468.75",
                wch_usart_v1_divisor(72'000'000, 115'200) == 0x271u && wch_usart_v1_divisor(72'000'000, 9600) == 0x1D4Cu);
        verdict("the divisor is rounded to the nearest, and what it gives reads back",
                wch_usart_v1_divisor(48'000'000, 115'200) == 417u && wch_usart_v1_actual_baud(48'000'000, 417) == 115'107u &&
                    wch_usart_v1_divisor(48'000'000, 0) == 0u && wch_usart_v1_actual_baud(48'000'000, 0) == 0u &&
                    wch_usart_v1_min_hz(9600) == 153'600u);
        verdict("it runs from 16 to 65535",
                !wch_usart_v1_divisor_valid(15) && wch_usart_v1_divisor_valid(16) && wch_usart_v1_divisor_valid(0xFFFF) &&
                    !wch_usart_v1_divisor_valid(0x1'0000));
    }

    // =============================================================================
    // c - the baud generator, timed
    // =============================================================================

    /// Eight frames end to end, from the start of the second to the end of the
    /// ninth: from TXE's rise, when a frame leaves DATAR for the shift register,
    /// to TC. The core feeds one character a frame, and a time in which it did not
    /// is no measure of the divisor: a character written less than a frame after
    /// the last look before its predecessor's start was in time.
    static bool eight_frames(const Format& f, uint32_t brr, uint32_t frame, Lapse& t) {
        bool ok = open({.format = f}, [brr] { return R::set_brr(brr); });
        pause(3u * frame);                   // the idle frame of the bring-up
        Instant second{}, end{};
        uint32_t from = Desk::cycles();
        for (uint32_t i = 0; i < 9u; ++i) {
            Instant at{from, Desk::cycles()};
            const bool seen = rise(Flag::txe, at, 3u * frame + us(50));
            if (i == 2u) {
                second = at;
                ok = ok && seen;
            }
            const uint32_t before = Desk::cycles();
            R::write_data(static_cast<uint8_t>(i * 37u));
            ok = ok && (i < 2u || Desk::cycles() - (seen ? at.before : from) < frame);
            from = before;
        }
        ok = rise(Flag::tc, end, 12u * frame + us(50)) && ok;
        close();
        t = lapse(second, end);
        return ok;
    }

    static void rates() {
        struct Rate {
            const char* name;
            uint16_t brr;            ///< a bit, in periods of the bus clock
            uint8_t halves = 20;     ///< the frame, in half bits
            Format format{};
        };
        constexpr Rate table[] = {
            {"USARTDIV 1, the smallest", 0x0010},
            {"USARTDIV 13", 0x00D0},
            {"USARTDIV 52.0625", 0x0341},
            {"USARTDIV 576.0625", 0x2401},
            {"two stop bits", 0x0341, 22, {.stop = Stop::two}},
            {"half a stop bit", 0x0341, 19, {.stop = Stop::half}},
            {"one and a half", 0x0341, 21, {.stop = Stop::one_and_half}},
            {"a word of nine", 0x0341, 22, {.bits = Bits::nine}},
            {"eight bits, parity and two stop bits", 0x0341, 24, {.parity = Parity::even, .stop = Stop::two}},
            {"seven bits and a parity", 0x0341, 20, {.bits = Bits::seven, .parity = Parity::odd}},
        };
        uint32_t judged = 0;
        for (const Rate& r : table) {
            const uint32_t two_frames = r.halves * uint32_t{r.brr} * bus;
            Lapse t;
            if (!eight_frames(r.format, r.brr, two_frames / 2u, t)) {
                say(r.name, ": this core does not feed the wire");
                continue;
            }
            // 18.10.5 has a half and a one and a half. A CH32V203 was measured to
            // send them as one and two, a CH32V006 and a CH32X035 as they are
            // written: each is a right answer, and which one it was is said. Eight
            // frames of the two are four bits apart.
            const bool broken = r.format.stop == Stop::half || r.format.stop == Stop::one_and_half;
            const uint32_t four_bits = 8u * uint32_t{r.brr} * bus / 2u;
            const bool rounded = broken && t.least > 4u * two_frames + four_bits / 2u;
            if (broken) {
                say(r.name, rounded ? ": sent as the next whole number" : ": sent as it is written");
            }
            const uint32_t expected = 4u * two_frames + (rounded ? four_bits : 0u);
            timed(r.name, t, expected - grain, expected + grain);
            ++judged;
        }
        // Those of 833 and of 9217 periods a bit: frames of more than 7000 cycles.
        Desk::bench.at_least("rates slow enough for this core", judged, 7u);
    }

    // =============================================================================
    // d - the frames
    // =============================================================================

    static constexpr Format frames[] = {
        {Bits::eight}, {Bits::eight, Parity::even}, {Bits::eight, Parity::odd},
        {Bits::nine},  {Bits::seven, Parity::even}, {Bits::seven, Parity::odd},
    };
    /// The word on the wire, the parity bit included (18.2).
    static constexpr uint32_t width(const Format& f) { return (usart_ctlr1_format(f) & Ctlr1::m) != 0u ? 9u : 8u; }
    /// What DATAR shows for a word written: the check bit in the word's last place
    /// (18.2), so that the count of ones with it is even, or odd (18.10.4, PS).
    static constexpr uint16_t received(uint32_t v, const Format& f) {
        const uint32_t n = width(f);
        if (f.parity == Parity::none) {
            return static_cast<uint16_t>(v & ((1u << n) - 1u));
        }
        const uint32_t data = v & ((1u << (n - 1u)) - 1u);
        const bool odd = (std::popcount(data) & 1) != 0;
        return static_cast<uint16_t>(data | (odd != (f.parity == Parity::odd) ? 1u << (n - 1u) : 0u));
    }
    /// Words of which the first two are all zeros and all ones.
    static uint16_t sample(uint32_t i) {
        return i == 0u ? uint16_t{0} : i == 1u ? uint16_t{0x1FF} : static_cast<uint16_t>(word(i) & 0x1FFu);
    }
    static uint32_t crossed(const Format& f, bool judge_flags) {
        uint32_t right = 0;
        for (uint32_t i = 0; i < 8u; ++i) {
            const uint16_t v = sample(i);
            const Got g = cross(v);
            const bool ok = g.came && g.word == received(v, f) && (g.flags == 0u || !judge_flags);
            right += ok;
            if (!ok || g.flags != 0u) {
                say("sent ", hex(v), ", got ", hex(g.word), " flags ", hex(g.flags), g.came ? "" : ", nothing came");
            }
        }
        return right;
    }

    static void formats() {
        for (Format f : frames) {
            for (const Stop stop : {Stop::one, Stop::two, Stop::half, Stop::one_and_half}) {
                f.stop = stop;
                const bool ok = open_quiet({.format = f, .bit = stepped});
                // The two broken stop bits are a card's (18.6): whether a plain
                // receiver of its own finds them whole, no sentence says.
                const uint32_t right = crossed(f, stop == Stop::one || stop == Stop::two);
                verdict(right == 8u ? "frames whole" : "frames NOT whole", ok && right == 8u);
                say(static_cast<uint32_t>(f.bits), " bits, parity ", static_cast<uint32_t>(f.parity), ", stop code ",
                    static_cast<uint32_t>(stop));
                close();
            }
        }
        // The loop's two ends would agree on a frame laid out wrong. Read off the
        // wire: the start bit, the word from its lowest bit up, the check bit last,
        // the line high again.
        uint32_t right = 0;
        for (const Format& f : frames) {
            const bool ok = open_quiet({.format = f, .bit = watched});
            for (const uint16_t v : {uint16_t{0x0A6}, uint16_t{0x131}}) {
                (void)R::status();
                const uint32_t seen = off_the_wire(width(f) + 2u, watched, [v] { R::write_word(v); });
                const uint32_t expected = framed(received(v, f), width(f));
                right += ok && seen == expected;
                if (seen != expected) {
                    say("sent ", hex(v), ", on the wire ", hex(seen), ", expected ", hex(expected));
                }
                (void)get(frame_limit);
            }
            close();
        }
        Desk::bench.equals("frames laid out on the wire as 18.2 has them", right, 12u);
        // And one from the hand in each.
        right = 0;
        for (const Format& f : frames) {
            const bool ok = open_quiet({.format = f, .bit = by_the_hand});
            hand_takes_over();
            for (const uint16_t v : {uint16_t{0x0A6}, uint16_t{0x131}}) {
                const uint16_t w = received(v, f);
                hand_sends(w, width(f));
                const Got g = get(by_the_hand);
                right += ok && g == clean_got(w);
                if (!(g == clean_got(w))) {
                    say("by hand ", hex(w), ", got ", hex(g.word), " flags ", hex(g.flags));
                }
            }
            Sender::give_back();
            close();
        }
        Desk::bench.equals("frames made by hand, received", right, 12u);
        // A sender three in a hundred off, either way (18.3: the receiver's
        // tolerance is not less).
        const bool ok = open_quiet({.bit = by_the_hand});
        hand_takes_over();
        right = 0;
        for (const uint32_t bit : {by_the_hand - by_the_hand * 3u / 100u, by_the_hand + by_the_hand * 3u / 100u}) {
            for (const uint8_t v : {uint8_t{0x00}, uint8_t{0xFF}, uint8_t{0x55}}) {
                hand_sends(v, 8, true, bit);
                right += get(by_the_hand) == clean_got(v);
            }
        }
        verdict("a sender 3 % quick and one 3 % slow are understood", ok && right == 6u);
        Sender::give_back();
        close();
    }

    // =============================================================================
    // e - the receiver's errors
    // =============================================================================

    static constexpr Format even_parity{.parity = Parity::even};
    /// Eight bits and their even check bit, or the other one.
    static constexpr uint32_t checked(uint32_t v, bool good) { return received(v, even_parity) ^ (good ? 0u : 0x100u); }

    static void receive_errors() {
        constexpr uint32_t bit = by_the_hand;
        constexpr uint8_t bad = 0b0011'0100;   // which of eight frames are spoiled
        for (const bool framing : {false, true}) {
            const bool ok = open_quiet({.format = framing ? Format{} : even_parity, .bit = bit});
            hand_takes_over();
            uint32_t right = 0;
            for (uint32_t i = 0; i < 8u; ++i) {
                const bool good = ((bad >> i) & 1u) == 0u;
                const uint32_t w = framing ? byte(i) : checked(byte(i), good);
                hand_sends(w, framing ? 8u : 9u, !framing || good);
                pause(2u * bit);             // a line that was low where a stop bit was due, up again
                const Got g = get(bit);
                right += g == Got{static_cast<uint16_t>(w), good ? 0u : framing ? Flag::fe : Flag::pe, true};
                right += (R::status() & (errors | Flag::rxne)) == 0u;
            }
            verdict(framing ? "a stop bit at zero is FE" : "a wrong parity is PE",
                    ", beside its character, and gone with the read of STATR and of DATAR", ok && right == 16u);
            Sender::give_back();
            close();
        }

        // A glitch in the middle of a data bit. The three samples lie a sixteenth
        // of a bit apart, the first between 46 and 56 128ths of it (measured on a
        // CH32V006K8U6, and within that on a CH32V203C8T6): from the 60th to the
        // 74th it covers the third, perhaps the second and never the first, so NE
        // is raised (18.10.1) whichever way the bit then goes.
        bool ok = open_quiet({.bit = bit});
        hand_takes_over();
        uint32_t right = 0;
        bool sharp = true;
        for (uint32_t i = 0; i < 4u; ++i) {
            const uint32_t t0 = Desk::cycles();
            Sender::clear();
            until(t0, bit);
            Sender::set();                   // eight ones, the third with the glitch
            until(t0, 3u * bit + bit * 30u / 64u);
            const uint32_t fell = Desk::cycles();
            Sender::clear();
            until(t0, 3u * bit + bit * 37u / 64u);
            Sender::set();
            sharp = sharp && Desk::cycles() - fell < bit / 8u;
            until(t0, 11u * bit);
            const Got g = get(bit);
            right += g.came && (g.flags & ~Flag::fe) == Flag::ne;
        }
        if (sharp) {
            verdict("a glitch among a bit's samples is NE", ok && right == 4u);
        } else {
            say("this core's hand is too slow for a glitch");
        }
        // PE beside a transmitter at work: a write of DATAR does not take it.
        Sender::give_back();
        close();
        ok = open_quiet({.format = even_parity, .bit = bit});
        hand_takes_over();
        hand_sends(checked(0x5B, false), 9);
        const bool stood = (R::status() & Flag::pe) != 0u;
        R::write_data(0x21);
        const bool stands = (R::status() & Flag::pe) != 0u;
        verdict("a character written behind a read of STATR leaves PE standing", ok && stood && stands &&
                    get(bit) == Got{static_cast<uint16_t>(checked(0x5B, false)), Flag::pe, true});
        (void)sent_all();
        Sender::give_back();
        close();

        ok = open_quiet({.bit = stepped});
        R::send_break();
        // No sentence says SBK reads back at the first look: a bit's time.
        const bool standing = wait([] { return R::break_pending(); }, stepped);
        verdict("a break is a character of zeros with FE", ok && standing && get(frame_limit) == Got{0, Flag::fe, true});
        verdict("the block takes the request back when it is over", wait([] { return !R::break_pending(); }, 8u * stepped + us(20)));
        behind_a_break(stepped);
        verdict("and the frame after it is whole", cross(0x69) == clean_got(0x69));
        // Asked for with a character on its way, the break goes after it (18.2).
        (void)put(0x11, frame_limit);
        (void)wait([] { return R::tx_empty(); }, frame_limit);
        R::send_break();
        const Got first = get(frame_limit), second = get(frame_limit);
        verdict("a break asked for under a character comes after it", first == clean_got(0x11) && second == Got{0, Flag::fe, true});
        behind_a_break(stepped);
        close();
    }

    // =============================================================================
    // f - one register each way
    // =============================================================================

    static void one_register() {
        // The hand sends, so that nothing reads STATR meanwhile: a read of it is
        // half of a clear.
        constexpr uint32_t bit = by_the_hand;
        const auto three = [](uint32_t salt) {
            Tools::template by_hand<Sender>(3, 10, bit, [salt](uint32_t i) { return framed(byte(salt + i)); });
            pause(bit / 2u);
        };
        bool ok = open_quiet({.bit = bit});
        hand_takes_over();
        three(0);
        // DATAR read with no read of STATR before it: ORE is not cleared by that
        // (18.10.1), and the character is the one that was there first.
        const uint16_t first = R::read_word();
        const uint32_t left = R::status() & (Flag::rxne | errors);
        verdict("three characters and nobody reads: the first is kept, ORE told", ok && first == byte(0) && left == Flag::ore);
        verdict("take_errors() says so and clears it", R::take_errors() == Flag::ore && (R::status() & (Flag::rxne | errors)) == 0u);
        verdict("and with none to take answers none", R::take_errors() == 0u);
        hand_sends(0x3C);
        verdict("the next one is whole", get(bit) == clean_got(0x3C));
        three(10);
        const uint32_t both = R::status() & (Flag::rxne | errors);
        const uint16_t kept = R::read_word();
        verdict("read in their order, both go at once",
                both == (Flag::rxne | Flag::ore) && kept == byte(10) && (R::status() & (Flag::rxne | errors)) == 0u);
        // RXNE by a written 0, which reads no character.
        hand_sends(0x5A);
        const bool there = R::rx_ready();
        R::clear_flags(Flag::rxne);
        const bool dropped = there && !R::rx_ready();
        hand_sends(0xA7);
        verdict("RXNE written 0 makes room for the next character", dropped && get(bit) == clean_got(0xA7));
        // A flag that rose between the two reads: no sentence says whether it goes.
        (void)R::status();
        hand_sends(0x66, 8, false);
        pause(2u * bit);
        (void)R::read_word();
        say("an error that rose behind the last read of STATR ",
            (R::status() & Flag::fe) != 0u ? "outlives" : "goes with", " the next read of DATAR");
        R::clear_by_read();
        Sender::give_back();
        close();

        // The transmitter, at a rate a slow core can follow.
        ok = open_quiet({.bit = watched});
        const bool rests = R::tx_empty() && R::tx_complete();
        (void)put(0x0F, frame_limit);
        const bool moved = wait([] { return R::tx_empty(); }, watched) && !R::tx_complete();
        R::write_data(0x33);
        const bool waits = !R::tx_empty() && !R::tx_complete();
        const bool a = get(frame_limit) == clean_got(0x0F);
        const bool goes = wait([] { return R::tx_empty(); }, 2u * watched) && !R::tx_complete();
        const bool b = get(frame_limit) == clean_got(0x33);
        const bool over = sent_all() && R::tx_empty();
        verdict("TXE falls while a character waits, TC until the last is out", ok && rests && moved && waits && a && goes && b && over);
        R::clear_flags(Flag::tc);
        const bool cleared = !R::tx_complete() && R::tx_empty();
        (void)put(0x55, frame_limit);
        verdict("TC goes by a written 0 and comes back with the next character",
                cleared && get(frame_limit) == clean_got(0x55) && sent_all());
        // The driver's own order: the character, then TC written 0 behind it.
        (void)R::read_word();
        R::write_data(0x5C);
        R::clear_flags(Flag::tc);
        const bool low = !R::tx_complete();
        verdict("TC written 0 behind a character stays down until that character is out",
                low && get(frame_limit) == clean_got(0x5C) && sent_all());
        close();

        // A TC that rose after the last read of STATR, and then a write of DATAR:
        // the manual does not say whether it goes (18.10.1). Told, not judged.
        ok = open({.bit = watched});
        R::clear_flags(Flag::tc);
        R::write_data(0x55);
        const bool down = !R::tx_complete();     // the read, before that character is out
        pause(24u * watched);                    // the enable's idle frame, the character, and three bits
        R::write_data(0x55);
        if (const bool still = R::tx_complete(); ok && down) {
            say("a TC that rose behind the last read of STATR ", still ? "outlives" : "goes with", " a write of DATAR");
        }
        pause(12u * watched);                    // TC may have told the frame before: the time says that this one is out
        close();
    }

    // =============================================================================
    // g - silence
    // =============================================================================

    static void silence() {
        // From RXNE, at the stop bit's end, to IDLE: a whole idle frame, ten bits
        // here (18.2). RXNE and IDLE each fall within the samples of a bit, half a
        // bit either way of its end; so nine to eleven.
        constexpr uint32_t bit = watched;
        bool ok = open_quiet({.bit = bit});
        const bool before = !R::flag(Flag::idle);
        (void)put(0x55, frame_limit);
        Instant in{}, idle{};
        const bool seen = rise(Flag::rxne, in, frame_limit) && rise(Flag::idle, idle, frame_limit);
        verdict("a character, then the idle line", ok && before && seen);
        if (seen) {
            timed("IDLE after one idle frame", lapse(in, idle), 9u * bit, 11u * bit);
        }
        R::clear_by_read();
        const bool cleared = !R::flag(Flag::idle);
        pause(40u * bit);
        verdict("cleared, it does not come twice for one silence", cleared && !R::flag(Flag::idle));
        const bool again = cross(0x0A) == clean_got(0x0A);
        verdict("another character, another idle line", again && wait([] { return R::flag(Flag::idle); }, frame_limit));
        // That idle line was read and stands: the read of the next character's DATAR
        // clears it, as a DMA channel's would, and perhaps forgets that character's.
        const bool alone = cross(0x31) == clean_got(0x31);
        pause(20u * bit);
        say("a character alone behind an idle line that was read, taken with one read of DATAR: ",
            R::flag(Flag::idle) ? "an idle line of its own" : "no idle line of its own", alone ? "" : ", and not whole");
        close();
        // Eight characters one behind another: no silence inside.
        ok = open_quiet({.bit = stepped});
        uint32_t flags = 0;
        bool tight = true;
        (void)put(byte(0), frame_limit);
        for (uint32_t i = 1; i <= 8u; ++i) {
            if (i < 8u) {
                (void)put(byte(i), frame_limit);
                tight = tight && !R::flag(Flag::tc);
            }
            (void)wait([] { return R::rx_ready(); }, frame_limit);
            flags |= i < 8u ? R::status() : 0u;
            (void)R::read_word();
        }
        if (tight) {
            verdict("no idle line inside a burst", ok && (flags & Flag::idle) == 0u);
        } else {
            say("this core does not feed the wire: no burst to judge");
        }
        verdict("one at its end", wait([] { return R::flag(Flag::idle); }, frame_limit));
        close();
    }

    // =============================================================================
    // h - mute mode
    // =============================================================================

    static void mute() {
        bool ok = open_quiet({.bit = stepped}, [] { return R::mute_mode({.wake = Wake::idle_line}); });
        // A data byte must have come first (18.10.4, RWU's first note), and the
        // request comes with a frame on its way: an idle line would end it.
        ok = cross(0x81) == clean_got(0x81) && ok;
        pause(20u * stepped);
        R::clear_by_read();                  // that silence's IDLE
        const auto under_a_frame = [] {
            (void)put(0x00, frame_limit);
            return wait([] { return !Rx::read(); }, frame_limit);
        };
        ok = under_a_frame() && ok;
        const bool asked = R::mute() && R::muted();
        (void)sent_all();
        verdict("asleep under a frame, which is not told", ok && asked && !R::flag(Flag::rxne));
        const bool woke = wait([] { return !R::muted(); }, 40u * stepped + us(20));
        verdict("an idle frame ends it", woke);
        verdict("the next character is received", cross(0x42) == clean_got(0x42));
        // A character that waits bars RWU under the address mark alone (18.10.4,
        // RWU's second note).
        (void)put(0x43, frame_limit);
        const bool waits = wait([] { return R::rx_ready(); }, frame_limit);
        ok = under_a_frame() && waits;
        const bool over_one = R::mute() && R::muted();
        (void)sent_all();
        const bool alone = !R::flag(Flag::ore) && R::read_word() == 0x43u;
        verdict("asleep over a character that waits, which is kept", ok && over_one && alone && !R::rx_ready());
        close();

        struct Marked {
            Format format;
            uint16_t mark;               ///< the word's top data bit
            const char* name;
        };
        for (const Marked& m : {Marked{{}, 0x80, "8 bits"}, Marked{{.bits = Bits::nine}, 0x100, "9 bits"}}) {
            ok = open_quiet({.format = m.format, .bit = stepped},
                            [] { return R::mute_mode({.wake = Wake::address_mark, .address = 0x05}); });
            const auto heard = [&m](uint32_t v) {
                (void)put(static_cast<uint16_t>(v), frame_limit);
                (void)sent_all();
                return R::rx_ready() && R::read_word() == received(v, m.format);
            };
            const uint32_t mine = m.mark | 0x05u, other = m.mark | 0x06u;
            const bool open_ear = heard(0x11);
            const bool deaf = R::mute() && !heard(0x05) && !heard(other) && R::muted();
            const bool called = heard(mine) && !R::muted() && heard(0x22);
            verdict(m.name, ": asleep it hears its own address alone, and what follows", ok && open_ear && deaf && called);
            const bool slept = !heard(other) && R::muted() && !heard(0x33);
            say(m.name, ": awake, the address of another ", slept ? "puts it to sleep" : "leaves it awake");
            R::unmute();
            (void)put(0x44, frame_limit);
            (void)sent_all();
            const bool refused = R::rx_ready() && !R::mute() && !R::muted();
            verdict(m.name, ": not put to sleep over a character that waits",
                    refused && R::read_word() == received(0x44, m.format) && R::mute());
            R::unmute();
            verdict(m.name, ": and awake by the program's word", heard(0x37));
            close();
        }
    }

    // =============================================================================
    // i - LIN
    // =============================================================================

    static void lin() {
        constexpr uint32_t bit = watched;
        for (const bool long_break : {false, true}) {
            bool ok = open_quiet({.bit = bit}, [=] { return R::lin({.break_11bit = long_break}); });
            R::send_break();
            const bool broke = wait([] { return R::flag(Flag::lbd); }, frame_limit);
            const Got g = get(frame_limit);
            verdict(long_break ? "eleven bits asked for: " : "ten bits asked for: ", "a LIN break is told, and FE beside it",
                    ok && broke && R::flag(Flag::lbd) && g == Got{0, Flag::fe, true});
            R::clear_flags(Flag::lbd);
            verdict("its flag goes by a written 0", !R::flag(Flag::lbd));
            behind_a_break(bit);
            // 0x00 is a start bit and eight zeros: nine, one short of the detector's.
            verdict("the characters after the break are whole, and are none",
                    cross(0x55) == clean_got(0x55) && cross(0x00) == clean_got(0x00) && !R::flag(Flag::lbd));
            close();
            // Lows of every length about the two, by hand (18.10.5, LBDL).
            constexpr uint32_t slow = by_the_hand;
            ok = open_quiet({.bit = slow}, [=] { return R::lin({.break_11bit = long_break}); });
            hand_takes_over();
            uint32_t told = 0;
            for (uint32_t zeros = 9; zeros <= 12u; ++zeros) {
                Tools::template by_hand<Sender>(1, zeros + 1u, slow, [=](uint32_t) { return 1u << zeros; });
                pause(3u * slow);
                told |= (R::flag(Flag::lbd) ? 1u : 0u) << zeros;
                R::clear_by_read();
                R::clear_flags(Flag::lbd);
            }
            verdict(long_break ? "of 9 to 12 zeros, a break from 11 on" : "of 9 to 12 zeros, a break from 10 on",
                    ok && told == (long_break ? 0x1800u : 0x1C00u));
            if (told != (long_break ? 0x1800u : 0x1C00u)) {
                say("told of, one bit a length: ", hex(told));
            }
            Sender::give_back();
            close();
        }
        // The break's own length, on the wire: ten bits or eleven by the word
        // (18.2), and in LIN mode thirteen, which is measured (CH32V203C8T6,
        // CH32V006K8U6) and in no sentence.
        struct Length {
            const char* name;
            bool speaks_lin;
            Format format;
            uint32_t bits;
        };
        for (const Length& l : {Length{"a LIN break lasts 13 bits", true, {}, 13}, Length{"a break without it 10", false, {}, 10},
                                Length{"and 11 with a word of nine", false, {.bits = Bits::nine}, 11}}) {
            const bool ok = open_quiet({.format = l.format, .bit = bit}, [&l] { return !l.speaks_lin || R::lin({}); });
            Instant down{}, up{};
            const bool seen = brings([] { R::send_break(); }, [] { return !Rx::read(); }, down, frame_limit) &&
                              rise([] { return Rx::read(); }, up, frame_limit);
            verdict("the break is seen on the wire", ok && seen);
            if (seen) {
                timed(l.name, lapse(down, up), l.bits * bit - grain, l.bits * bit + grain);
            }
            pause(4u * bit);                 // its stop bit
            verdict(l.speaks_lin ? "LBD with it" : "no LBD without LIN", R::flag(Flag::lbd) == l.speaks_lin);
            behind_a_break(bit);
            close();
        }
    }

    // =============================================================================
    // j - RTS and CTS
    // =============================================================================

    static void flow_control() {
        if constexpr (!R::has.flow_control) {
            Desk::bench.skip("the instance has no RTS and no CTS");
        } else if constexpr (!Desk::flow_joined) {
            Desk::bench.skip("no wire from RTS to CTS");
        } else {
            using Cts = typename C::template Pad<Tools::column.cts>;
            using Rts = typename C::template Pad<Tools::column.rts>;
            // Its own RTS on its own CTS: its transmitter waits while its receiver
            // is full (18.10.6).
            const bool ok = open({.bit = stepped}, [] {
                C::template cts_pad<Tools::column.cts>();
                C::template rts_pad<Tools::column.rts>();
                return R::flow_control(true, true);
            });
            quiet(stepped);
            const bool ready = !Rts::read();
            R::clear_flags(Flag::cts);
            const bool still = !R::flag(Flag::cts);
            (void)put(0x31, frame_limit);
            (void)sent_all();
            const bool full = Rts::read() && R::flag(Flag::cts);
            verdict("RTS is low while there is room and high when there is none, and CTS tells its move", ok && ready && still && full);
            (void)put(0x33, frame_limit);
            pause(30u * stepped);
            const bool held = !R::flag(Flag::ore) && !R::tx_empty() && !R::tx_complete();
            const bool read = get(us(5)) == clean_got(0x31);
            const bool freed = get(frame_limit) == clean_got(0x33);
            verdict("a character waits for it, and goes when the receiver is read", held && read && freed);
            R::clear_flags(Flag::cts);
            verdict("CTS's flag goes by a written 0", !R::flag(Flag::cts) && sent_all());
            Rts::release();
            Cts::release();
            close();
        }
    }

    // =============================================================================
    // k - the synchronous master
    // =============================================================================

    static void synchronous() {
        if constexpr (!R::has.synchronous) {
            Desk::bench.skip("the instance has no synchronous mode");
        } else if constexpr (!Desk::clock_pad) {
            Desk::bench.skip("no CK pad to read");
        } else {
            using Ck = typename C::template Pad<Tools::column.ck>;
            constexpr uint32_t bit = watched;
            bool set_puts_out = true;
            for (uint8_t shape = 0; shape < 4u; ++shape) {
                uint32_t pulses[2]{};
                bool right = true, whole = true;
                for (const bool last : {false, true}) {
                    const WchUsartV1SyncConfig c{.clock_idle_high = (shape & 1u) != 0u, .capture_second_edge = (shape & 2u) != 0u,
                                                 .last_bit_clock = last};
                    right = open_quiet({.bit = bit}, [&c] {
                        Desk::hand_clock_over();
                        return R::synchronous(c);
                    }) && right;
                    right = Ck::read() == c.clock_idle_high && right;
                    // The word read by hand on its clock: the data at each capture
                    // edge, the first of a pulse or the second (18.10.5, CPHA).
                    (void)put(0xA6, frame_limit);
                    uint32_t edges = 0, read = 0, captured = 0;
                    bool level = c.clock_idle_high;
                    (void)wait([&] {
                        const bool now = Ck::read();
                        if (now != level) {
                            level = now;
                            if ((edges & 1u) == (c.capture_second_edge ? 1u : 0u)) {
                                read |= (Rx::read() ? 1u : 0u) << captured;
                                ++captured;
                            }
                            ++edges;
                        }
                        return R::flag(Flag::tc);
                    }, 14u * bit);
                    pulses[last ? 1 : 0] = edges / 2u;
                    const uint32_t mask = (1u << captured) - 1u;
                    right = Ck::read() == c.clock_idle_high && edges == 2u * captured && (read & mask) == (0xA6u & mask) && right;
                    if (captured == 8u) {
                        whole = get(frame_limit).word == 0xA6u;
                    }
                    if (!right || !whole) {
                        say(edges, " edges, ", hex(read), " read of 0xA6");
                    }
                    Ck::release();
                    close();
                }
                // Which setting of LBCL puts the last pulse out the manuals say both
                // ways (18.10.5, and CH32V003RM 12.10.5): printed.
                const uint32_t less = pulses[0] < pulses[1] ? pulses[0] : pulses[1];
                const uint32_t more = pulses[0] < pulses[1] ? pulses[1] : pulses[0];
                verdict("one setting gives a pulse for each bit but the last, one for the last too",
                        (shape & 1u) != 0u ? ((shape & 2u) != 0u ? ", CPOL 1, CPHA 1" : ", CPOL 1, CPHA 0")
                                           : ((shape & 2u) != 0u ? ", CPOL 0, CPHA 1" : ", CPOL 0, CPHA 0"),
                        right && whole && less == 7u && more == 8u);
                set_puts_out = pulses[1] > pulses[0];
            }
            say("the last bit's pulse comes out with LBCL ", set_puts_out ? "set" : "clear");
            // What it receives while it sends is the level of its RX pad, here the
            // loop's, and nothing by itself.
            const bool ok = open_quiet({.bit = bit}, [set_puts_out] { return R::synchronous({.last_bit_clock = set_puts_out}); });
            const bool one = cross(0x3C).word == 0x3Cu, two = cross(0xC9).word == 0xC9u;
            verdict("a word comes in for each that goes out", ok && one && two);
            pause(30u * bit);
            verdict("and none comes by itself", !R::rx_ready());
            close();
        }
    }

    // =============================================================================
    // l - IrDA
    // =============================================================================

    static void infrared() {
        // The encoder rests low and pulses high, the decoder rests high and takes
        // low pulses (18.7), and this block inverts neither line: so each is judged
        // by itself, the receiver off while the encoder is.
        constexpr uint32_t bit = watched;
        constexpr uint32_t frame = 10u * bit;
        for (const bool low : {false, true}) {
            // A pulse is 3/16 of a bit, or three PSC periods in low power: 768 and
            // 720 cycles.
            const WchUsartV1IrdaConfig c{.low_power = low, .prescaler = low ? static_cast<uint8_t>(240u / bus) : uint8_t{1}};
            const uint32_t pulse = low ? 720u : 3u * bit / 16u;
            const bool ok = open_quiet({.bit = bit, .listens = false}, [&c] { return R::irda(c); });
            verdict(low ? "low power: " : "", "the encoder rests low", ok && !Rx::read());
            Instant up{}, down{};
            const bool seen = put(0xFF, frame_limit) && rise([] { return Rx::read(); }, up, bit) &&
                              rise([] { return !Rx::read(); }, down, bit);
            if (seen) {
                timed(low ? "a pulse of three PSC periods" : "a pulse of 3/16 of a bit", lapse(up, down), pulse - grain, pulse + grain);
            } else {
                say("the pulse came before this core's first look");
            }
            (void)sent_all();
            // Each zero is a pulse in the middle of its bit, from the start bit's: the
            // character read off the wire.
            uint32_t right = 0;
            for (const uint8_t v : {uint8_t{0x00}, uint8_t{0xA6}, uint8_t{0x31}}) {
                (void)put(v, frame_limit);
                uint32_t zeros = 0, count = 0, first = 0;
                bool level = false;
                (void)wait([&] {
                    const bool now = Rx::read();
                    if (now && !level) {
                        const uint32_t at = Desk::cycles();
                        first = count == 0u ? at : first;
                        zeros |= 1u << ((at - first + bit / 2u) / bit);
                        ++count;
                    }
                    level = now;
                    return R::tx_complete();
                }, 2u * frame);
                right += zeros == ((static_cast<uint32_t>(static_cast<uint8_t>(~v)) << 1) | 1u);
            }
            verdict("a zero is a pulse and a one is none", right == 3u);
            close();
        }

        // The decoder: a low pulse for the start bit and one for each zero, of 3/16
        // of the hand's long bit.
        constexpr uint32_t slow = by_the_hand;
        for (const bool low : {false, true}) {
            const bool ok = open({.bit = slow}, [low] {
                return R::irda({.low_power = low, .prescaler = low ? static_cast<uint8_t>(240u / bus) : uint8_t{1}});
            });
            hand_takes_over();
            quiet(slow);
            uint32_t right = 0;
            for (const uint8_t v : {uint8_t{0x00}, uint8_t{0xFF}, uint8_t{0xA6}, uint8_t{0x31}}) {
                const uint32_t t0 = Desk::cycles();
                for (uint32_t i = 0; i < 10u; ++i) {
                    if (((framed(v) >> i) & 1u) == 0u) {
                        Sender::clear();
                        until(t0, i * slow + 3u * slow / 16u);
                        Sender::set();
                    }
                    until(t0, (i + 1u) * slow);
                }
                const Got g = get(2u * slow);
                right += g == clean_got(v);
                if (!(g == clean_got(v))) {
                    say("pulses of ", hex(v), ", got ", hex(g.word), " flags ", hex(g.flags));
                }
                pause(2u * slow);
            }
            verdict(low ? "low power: " : "", "low pulses are characters to the decoder", ok && right == 4u);
            Sender::give_back();
            close();
        }
    }

    // =============================================================================
    // m - a smartcard
    // =============================================================================

    /// The reader's one wire is the TX pad, and the hand on the RX pad, which lets
    /// the pull-up work and pulls low, is the card.
    static void smartcard() {
        if constexpr (!R::has.smartcard) {
            Desk::bench.skip("the instance has no smartcard mode");
        } else {
            constexpr uint32_t bit = watched;
            constexpr uint8_t guard = 16;
            constexpr uint8_t slow_clock = 31;   // the card's, which nobody reads here
            const auto reader = [](uint32_t a_bit, const WchUsartV1SmartcardConfig& c) {
                return open_quiet({.format = even_parity, .bit = a_bit, .one_wire = true}, [&c] { return R::smartcard(c); });
            };
            for (const uint8_t gt : {uint8_t{0}, guard}) {
                const bool ok = reader(bit, {.guard_time = gt, .clock_prescaler = slow_clock});
                (void)R::status();           // for the clear of TC with the write
                Instant start{}, done{};
                const bool seen = brings([] { R::write_data(0x3B); }, [] { return !Rx::read(); }, start, frame_limit) &&
                                  rise(Flag::tc, done, 2u * frame_limit);
                verdict("a character out", ok && seen);
                if (seen) {
                    // The start bit, nine of the word, one and a half of stop, then
                    // the guard time counted by the baud clock (18.10.7, GT): one of
                    // its ticks either way. A part that sends a broken stop bit as a
                    // whole one ends half a bit later, at the limit's last tick: a
                    // quarter of a bit more.
                    constexpr uint32_t halves = 2u * (1u + 9u) + 3u;
                    timed(gt == 0u ? "TC at the end of the stop bits" : "TC sixteen bits of guard time later", lapse(start, done),
                          (halves / 2u + gt - (gt == 0u ? 0u : 1u)) * bit, (halves / 2u + 1u + gt + (gt == 0u ? 0u : 1u)) * bit + bit / 4u);
                }
                const Got echo = get(watched);
                say("its own character ", echo.came ? "is heard" : "is not heard", ", flags ", hex(echo.flags));
                const uint32_t w = received(0xA6, even_parity);
                (void)R::status();
                verdict("on the wire with its parity", off_the_wire(11, bit, [] { R::write_data(0xA6); }) == framed(w, 9));
                close();
            }
            if constexpr (!Desk::open_drain) {
                say("a NACK is not judged: this part's TX pad is no open drain, and a card would pull against it");
            } else {
                card_answers(reader);
            }
            if constexpr (Desk::clock_pad) {
                card_clock(reader);
            }
        }
    }
    template <typename Reader>
    static void card_answers(Reader reader) {
        constexpr uint32_t bit = by_the_hand;
        // A card that refuses the character: it pulls the wire low for one bit, half
        // a bit after the parity, and the sender has FE (18.6).
        for (const bool refused : {false, true}) {
            const bool ok = reader(bit, {.clock_prescaler = 31});
            (void)R::status();
            Instant start{};
            bool seen = brings([] { R::write_data(0x3B); }, [] { return !Rx::read(); }, start, frame_limit);
            if (refused) {
                until(start.after, 21u * bit / 2u);
                FarEnd::clear();
                until(start.after, 23u * bit / 2u);
                FarEnd::set();
            }
            seen = seen && wait([] { return R::tx_complete(); }, 20u * bit);
            pause(2u * bit);
            verdict(refused ? "a card's NACK is FE at the sender" : "no NACK and no FE",
                    ok && seen && R::flag(Flag::fe) == refused);
            R::clear_by_read();
            close();
        }
        // The other way: the card's character made by hand, with a parity good and
        // wrong, and the reader's own NACK on the wire.
        struct Answer {
            bool nack, good;
            const char* name;
        };
        for (const Answer& a : {Answer{true, true, "a character in, its parity good"},
                                Answer{true, false, "its parity wrong, with NACK"}, Answer{false, false, "its parity wrong, without"}}) {
            const bool ok = reader(bit, {.nack = a.nack, .clock_prescaler = 31});
            const uint32_t w = checked(0xC5, a.good);
            Tools::template by_hand<FarEnd>(1, 10, bit, [w](uint32_t) { return w << 1; });
            // By now the hand is off the wire: a low after the pull's time is the
            // reader's.
            pause(us(3));
            Instant down{}, up{};
            const bool pulled = rise([] { return !Rx::read(); }, down, 2u * bit) && rise([] { return Rx::read(); }, up, 2u * bit);
            Got g = get(2u * bit);
            if (a.nack && !a.good) {
                g.flags &= ~Flag::fe;    // whether it samples its own NACK, no sentence says
            }
            verdict(a.name, ok && g == Got{static_cast<uint16_t>(w), a.good ? 0u : Flag::pe, true} && pulled == (a.nack && !a.good));
            if (pulled) {
                // Its end is the pull-up's, 55 kOhm at most against some 100 pF:
                // under 6 us to the port's threshold.
                timed("the reader's NACK lasts a bit", lapse(down, up), bit - grain, bit + grain + us(6));
            }
            close();
        }
    }
    /// The card's clock on CK, the bus clock over twice the prescaler (18.10.7):
    /// `edges` of its half periods counted, by a core none of whose looks was
    /// further from the one before than half of one.
    template <typename Reader>
    static void card_clock(Reader reader) {
        using Ck = typename C::template Pad<Tools::column.ck>;
        for (const uint8_t prescaler : {uint8_t{31}, uint8_t{12}}) {
            const bool ok = reader(watched, WchUsartV1SmartcardConfig{.clock_prescaler = prescaler});
            Desk::hand_clock_over();
            const uint32_t half = prescaler * bus;
            constexpr uint32_t edges = 64;
            uint32_t seen = 0, widest = 0, first = 0, last = 0;
            {
                // 2 x 64 half periods of 31 bus clocks at most: 3968 cycles, or 7936
                // on a bus at half the core's rate.
                static_assert(2u * edges * 31u * bus < masked_limit);
                typename C::Guard guard;
                bool level = Ck::read();
                const uint32_t t0 = Desk::cycles();
                uint32_t before = t0;
                while (before - t0 < 2u * edges * half && seen <= edges) {
                    const bool now = Ck::read();
                    const uint32_t at = Desk::cycles();
                    widest = at - before > widest ? at - before : widest;
                    before = at;
                    if (now != level) {
                        level = now;
                        first = seen == 0u ? at : first;
                        last = at;
                        ++seen;
                    }
                }
            }
            if (widest > half / 2u) {
                say("the card's clock: this core's looks are ", widest, " cycles apart, half a period is ", half);
            } else {
                // An edge is seen at most one look late, at either end.
                Desk::bench.within("cycles in 64 half periods of the card's clock", last - first, edges * half - widest, edges * half + widest);
            }
            verdict("the prescaler was taken", ok && R::prescaler() == prescaler);
            Ck::release();
            close();
        }
    }

    // =============================================================================
    // n - one wire
    // =============================================================================

    static void single_wire() {
        // The wire's other end is the hand on the RX pad, which the mode leaves
        // free (18.5).
        const auto wire = [] { return R::half_duplex(true); };
        bool ok = open_quiet({.bit = watched, .one_wire = true}, wire);
        uint32_t right = 0, itself = 0;
        for (const uint8_t v : {uint8_t{0x0F}, uint8_t{0xA6}, uint8_t{0x31}}) {
            (void)R::status();
            const uint32_t seen = off_the_wire(10, watched, [v] { R::write_data(v); });
            right += seen == framed(v);
            (void)sent_all();
            itself += R::rx_ready() && R::read_word() == v;
            R::clear_by_read();
        }
        verdict("each character out is on the wire", ok && right == 3u);
        say("of its own three characters it hears ", itself);
        // Between frames an open drain lets the wire go: another end's to pull.
        if constexpr (Desk::open_drain) {
            FarEnd::clear();
            settle();
            const bool low = !Tx::read();
            FarEnd::set();
            settle();
            verdict("the wire is let go between two frames", low && Tx::read());
        }
        close();
        // The hand's frames, the TX pad driven by nobody meanwhile: the transmitter
        // off, as each chip was measured to hear one. Letter r has the same with the
        // transmitter on.
        ok = open_quiet({.bit = by_the_hand, .one_wire = true}, wire);
        R::transmitter(false);
        Desk::tx_listens();
        settle();
        R::clear_by_read();
        right = 0;
        for (const uint8_t v : {uint8_t{0x00}, uint8_t{0xFF}, uint8_t{0x5A}}) {
            Tools::template by_hand<FarEnd>(1, 10, by_the_hand, [v](uint32_t) { return framed(v); });
            pause(by_the_hand / 2u);
            const Got g = get(by_the_hand);
            right += g == clean_got(v);
            if (!(g == clean_got(v))) {
                say("sent ", hex(v), ", got ", hex(g.word), " flags ", hex(g.flags));
            }
        }
        verdict("each character of the other end is heard on the TX pad", ok && right == 3u);
        close();
        // Without the mode the transmitter holds its pad high, against a pull.
        ok = open({.bit = stepped});
        Rx::input(Pull::down);
        settle();
        verdict("without the mode the pad is held high", ok && Tx::read());
        close();
    }

    // =============================================================================
    // o - the interrupts
    // =============================================================================

    static inline volatile uint32_t told_status_ = 0;
    static void every_interrupt_off() {
        R::interrupts(Ctlr1::rxneie | Ctlr1::txeie | Ctlr1::tcie | Ctlr1::idleie | Ctlr1::peie, false);
        R::break_interrupt(false);
        R::error_interrupt(false);
        if constexpr (R::has.flow_control) {
            R::cts_interrupt(false);
        }
    }
    /// The vector's line opened with no enable set: what an earlier letter left
    /// pending in the core enters now and is not the block's.
    static void line_open() {
        C::Interrupts::enable(R::irq);
        settle();
    }
    /// `arm` is one enable; no entry until `act` raises its flag, then one.
    template <typename Arm, typename Act>
    static void one_interrupt(const char* name, uint32_t flag, Arm arm, Act act, bool ok = true) {
        body_ = [] {
            told_status_ = R::status();
            every_interrupt_off();
        };
        line_open();
        told_status_ = 0;
        entries_ = 0;
        arm();
        pause(watched / 2u);
        const bool silent = entries_ == 0u;
        act();
        const bool came = wait([] { return entries_ != 0u; }, 2u * frame_limit);
        verdict(name, ok && silent && came && (told_status_ & flag) != 0u);
        if (!(silent && came)) {
            say(silent ? "" : "entered before its flag; ", uint32_t{entries_}, " entries, STATR ", hex(uint32_t{told_status_}));
        }
        C::Interrupts::disable(R::irq);
        every_interrupt_off();
        body_ = nothing;
        (void)sent_all();
        R::clear_by_read();
        R::clear_flags(Flag::lbd | Flag::cts);
    }
    static void interrupts() {
        const auto nothing_to_do = [] {};
        const auto send = [] { (void)put(0x5A, frame_limit); };
        bool ok = open_quiet({.bit = watched});
        one_interrupt("RXNEIE: a character", Flag::rxne, [] { R::rxne_interrupt(true); }, send, ok);
        one_interrupt("IDLEIE: the line idle again", Flag::idle, [] { R::idle_interrupt(true); }, send);
        // TC stands on an idle transmitter: a character takes it away first.
        (void)put(0x77, frame_limit);
        one_interrupt("TCIE: the transmitter done", Flag::tc, [] { R::tc_interrupt(true); }, nothing_to_do);
        (void)put(0x78, frame_limit);
        (void)put(0x79, frame_limit);
        one_interrupt("TXEIE: room for a character", Flag::txe, [] { R::txe_interrupt(true); }, nothing_to_do);
        close();

        ok = open_quiet({.format = even_parity, .bit = by_the_hand});
        hand_takes_over();
        one_interrupt("PEIE: a wrong parity", Flag::pe, [] { R::parity_interrupt(true); }, [] { hand_sends(checked(0x5A, false), 9); }, ok);
        Sender::give_back();
        close();

        ok = open_quiet({.bit = by_the_hand});
        hand_takes_over();
        // EIE speaks for FE, NE and ORE under DMAR alone (18.10.6).
        body_ = every_interrupt_off;
        line_open();
        entries_ = 0;
        R::error_interrupt(true);
        hand_sends(0x3C, 8, false);
        verdict("EIE without DMAR: nothing", ok && entries_ == 0u && R::flag(Flag::fe));
        C::Interrupts::disable(R::irq);
        pause(2u * by_the_hand);
        R::clear_by_read();
        one_interrupt("with it, a frame with no stop bit", Flag::fe, [] {
            R::dma_receive(true);
            R::error_interrupt(true);
        }, [] {
            hand_sends(0x3C, 8, false);
            R::dma_receive(false);           // no engine is there to take it
        });
        // ORE by itself: the character that waited is read, the one lost left no
        // other trace (18.10.1).
        one_interrupt("RXNEIE: an overrun with no character to take", Flag::ore, nothing_to_do, [] {
            Tools::template by_hand<Sender>(2, 10, by_the_hand, [](uint32_t i) { return framed(i); });
            pause(by_the_hand / 2u);
            (void)R::read_word();
            R::rxne_interrupt(true);
        });
        Sender::give_back();
        close();

        ok = open_quiet({.bit = watched}, [] { return R::lin({}); });
        one_interrupt("LBDIE: a break", Flag::lbd, [] { R::break_interrupt(true); }, [] { R::send_break(); }, ok);
        behind_a_break(watched);
        close();
        if constexpr (R::has.flow_control && Desk::flow_joined) {
            using Cts = typename C::template Pad<Tools::column.cts>;
            using Hold = typename C::template Pad<Tools::column.rts>;
            Hold::output(false);
            ok = open_quiet({.bit = watched}, [] {
                C::template cts_pad<Tools::column.cts>();
                return R::flow_control(false, true);
            });
            settle();
            R::clear_flags(Flag::cts);
            one_interrupt("CTSIE: CTS moved", Flag::cts, [] { R::cts_interrupt(true); }, [] { Hold::output(true); }, ok);
            close();
            Cts::release();
            Hold::release();
        }
    }

    // =============================================================================
    // p - a later lot's registers
    // =============================================================================

    static void later_lot() {
        if constexpr (!R::has.lot_registers) {
            Desk::bench.skip("no lot of this part has CTLR4");
        } else {
            using Mark = WchUsartV1MarkSpace;
            using Short = WchUsartV1ShortWord;
            fresh();
            bool ok = R::configure(even_parity, 0x0200) && R::mute_mode({.address = 7});
            const Words before = words();
            const bool there = R::ctlr4_present();
            verdict("the question leaves the block as it was", ok && words() == before && R::ctlr4_known() == there);
            say("this die ", there ? "has" : "has not", " CTLR4");
            ok = R::mark_space(Mark::mark) == there && (!there || R::mark_space() == Mark::mark);
            ok = R::mark_space(Mark::space) == there && (!there || R::mark_space() == Mark::space) && ok;
            ok = R::mark_space_interrupt(true) == there && R::mark_space_interrupt(false) == there && ok;
            ok = R::mark_space(Mark::off) == there && R::mark_space() == Mark::off && ok;
            verdict("a held check bit is taken where it is there, and refused where not", ok && words() == before);
            bool kept = true;
            const bool shorter = R::short_word(Short::seven);
            for (const Short s : {Short::seven, Short::six, Short::five}) {
                kept = kept && R::short_word(s) == shorter && R::short_word() == (shorter ? s : Short::off);
            }
            kept = R::short_word(Short::off) && R::short_word() == Short::off && kept;
            verdict("a short word is kept or refused, and nothing else moves", kept && words() == before);
            say("it ", shorter ? "keeps" : "does not keep", " M_EXT");
            R::enable(true);
            verdict("neither on a port that runs", !R::short_word(Short::seven) && R::short_word() == Short::off);
            R::reset();
            R::bus_clock(false);
            if (there) {
                // The receiver's half, by hand: MS_ERR on a bit that is not at the
                // held level, whatever the character (18.10.1).
                bool all = true;
                for (const Mark m : {Mark::mark, Mark::space}) {
                    const uint32_t held = m == Mark::mark ? 0x100u : 0u;
                    all = open_quiet({.format = even_parity, .bit = by_the_hand}, [m] { return R::mark_space(m); }) && all;
                    hand_takes_over();
                    for (const uint32_t w : {0x01u, 0x101u, 0x03u, 0x103u}) {
                        hand_sends(w, 9, true);
                        const bool wrong = R::mark_space_error();   // the read of STATR that opens its clear
                        const Got g = get(by_the_hand);
                        all = all && g == clean_got(w) && wrong == ((w & 0x100u) != held) && !R::mark_space_error();
                    }
                    Sender::give_back();
                    close();
                }
                verdict("a check bit not at the held level is MS_ERR, beside its character", all);
                // The sender's half the manual leaves in one word, "enable" (18.10.8).
                for (const bool nine : {false, true}) {
                    const Format f = nine ? Format{.bits = Bits::nine} : even_parity;
                    const bool up = open_quiet({.format = f, .bit = watched}, [] { return R::mark_space(Mark::mark); });
                    (void)R::status();
                    const uint32_t seen = off_the_wire(11, watched, [] { R::write_word(0x03); });
                    say(nine ? "nine bits, MARK, the ninth sent 0: " : "eight bits and parity, MARK, the bit due 0: ",
                        !up || (seen | 0x200u) != framed(0x103, 9) ? "no such frame" : (seen & 0x200u) != 0u ? "1 on the wire" : "0 on the wire");
                    close();
                }
            }
            if (shorter) {
                const bool up = open_quiet({.bit = watched}, [] { return R::short_word(Short::six); });
                (void)R::status();
                const uint32_t seen = off_the_wire(8, watched, [] { R::write_data(0x2A); });
                verdict("a word of six bits on the wire", up && seen == framed(0x2A, 6));
                close();
            }
        }
    }

    // =============================================================================
    // The transport
    // =============================================================================

    using Options = WchUsartV1Options<C>;
    static constexpr uint32_t rx_size = 64;
    static constexpr uint32_t tx_size = 32;

    template <Options opts, typename TxE = NoEngine, typename RxE = NoEngine, typename Placement = InFlash>
    using Port = WchUsartV1Uart<C, R, typename C::Platform, rx_size, tx_size, TxE, RxE, Desk::code, opts, Placement>;
    using Plain = Port<Options{}>;
    using Engined = Port<Options{}, typename Desk::TxEngine, typename Desk::RxEngine>;

    /// The vectors bound to port T, and the port opened.
    template <typename T>
    static bool bring_up(uint32_t bit) {
        body_ = [] { edge_ = T::isr() || edge_; };
        dma_body_ = [] { edge_ = T::dma_isr() || edge_; };
        return T::init(Desk::clock, hz / bit);
    }
    /// And its own bring-up's idle frame forgotten.
    template <typename T>
    static bool start(uint32_t bit) {
        const bool ok = bring_up<T>(bit);
        pause(30u * bit);
        forget<T>();
        edge_ = false;
        entries_ = 0;
        dma_entries_ = 0;
        return ok;
    }
    template <typename T>
    static void forget() {
        uint8_t b = 0;
        for (uint32_t i = 0; i < 2u * rx_size && (T::read_byte(b) || T::rx_pending() != 0u); ++i) {
        }
        T::clear_errors();
    }
    template <typename T>
    static bool all_out(uint32_t frames, uint32_t bit) {
        return wait([] { return T::tx_idle(); }, patience(frames, bit));
    }
    template <typename T>
    static void finish() {
        (void)wait([] { return T::tx_idle(); }, us(50'000));
        T::release();
        body_ = nothing;
        dma_body_ = nothing;
    }
    static inline uint32_t elapsed_ = 0;
    template <typename T>
    static bool stream(uint32_t total, uint32_t salt, uint32_t bit, uint8_t mask = 0xFF) {
        Flow f{.total = total, .salt = salt};
        const uint32_t t0 = Desk::cycles();
        const bool came = wait([&] {
            Tools::template feed<T>(f);
            Tools::template drink<T>(f, mask);
            return f.got >= f.total;
        }, patience(total, bit));
        elapsed_ = Desk::cycles() - t0;
        const bool whole = came && f.whole() && Tools::template clean<T>();
        if (!whole) {
            Tools::template explain<T>(f);
        }
        return whole;
    }
    /// Bytes that come while the reader looks only when it is told.
    template <typename T>
    static bool told_stream(uint32_t total, uint32_t salt, uint32_t bit) {
        edge_ = false;
        Flow f{.total = total, .salt = salt};
        (void)wait([&] {
            Tools::template feed<T>(f);
            if (edge_) {
                edge_ = false;
                for (auto run = T::read_span(); !run.empty(); run = T::read_span()) {
                    for (const uint8_t b : run) {
                        Tools::judge(f, b, 0xFF);
                    }
                    (void)T::consume(static_cast<uint32_t>(run.size()));
                }
            }
            return f.got >= f.total;
        }, patience(total, bit));
        const bool whole = f.whole() && Tools::template clean<T>();
        if (!whole) {
            Tools::template explain<T>(f);
        }
        return whole;
    }
    static void report(uint32_t bytes, uint32_t bit) {
        say(bytes, " bytes, the wire full for ", 100u * (bytes * (bit / 16u)) / (elapsed_ / 160u + 1u), " % of the time; entries ",
            uint32_t{entries_}, ", DMA ", uint32_t{dma_entries_});
    }

    static void stream_letter() {
        using A = Plain;
        bool ok = start<A>(streamed);
        verdict("a port brought up", ok);
        verdict("400 bytes round the loop, whole", stream<A>(400, 11, streamed));
        report(400, streamed);
        // One edge for each time bytes come to an empty ring.
        verdict("a reader that looks only when told has every byte", told_stream<A>(150, 77, streamed));
        // Told once until it has emptied the ring.
        (void)all_out<A>(40, streamed);
        edge_ = false;
        (void)A::write_byte(0x71);
        const bool rang = wait([] { return edge_; }, patience(3, streamed));
        edge_ = false;
        (void)A::write_byte(0x72);
        const bool two = wait([] { return A::rx_pending() == 2u; }, patience(3, streamed));
        uint8_t one = 0, other = 0;
        verdict("a byte behind one not yet read is not told", rang && two && !edge_ && A::read_byte(one) &&
                    A::read_byte(other) && one == 0x71u && other == 0x72u);
        verdict("harvest() is the engines' alone", !A::harvest());

        // The transmitter's end: the edge once, and tx_idle() with the last stop bit.
        (void)all_out<A>(40, streamed);
        (void)A::tx_drained();
        const bool still = !A::tx_drained() && A::tx_idle();
        const std::array<uint8_t, 5> five{1, 2, 3, 4, 5};
        const uint32_t queued = A::write_bulk(five);
        const bool busy = !A::tx_idle();
        const bool drained = wait([] { return A::tx_drained(); }, patience(8, streamed));
        const bool idle = all_out<A>(8, streamed);
        // The first byte may leave the ring before the rest is copied, and that is an
        // edge too: taken here with the last one's.
        (void)A::tx_drained();
        verdict("tx_idle() falls with a write and rises again, the transmit edge comes and goes",
                still && queued == 5u && busy && drained && idle && !A::tx_drained());
        pause(streamed);
        const auto run = A::read_span();
        verdict("and the last bytes are there by then", run.size() == 5u && run[0] == 1u && run[4] == 5u && A::rx_pending() == 5u);
        A::consume(1000);
        verdict("consume() takes no more than there is", A::rx_pending() == 0u && A::read_span().empty());

        // A full transmit ring: what does not fit is refused and what does goes out.
        std::array<uint8_t, 2u * tx_size> much;
        for (uint32_t i = 0; i < much.size(); ++i) {
            much[i] = byte(i);
        }
        const uint32_t room = A::tx_room();
        const uint32_t taken = A::write_bulk(much);
        verdict("an empty ring has its whole capacity to give", room == A::tx_capacity() && room == tx_size - 1u);
        // DATAR takes some while the run is copied: from the ring's capacity up.
        Desk::bench.within("bytes taken of a run twice the ring's", taken, tx_size - 1u, much.size());
        verdict("a run of none takes none", A::write_bulk({}) == 0u);
        uint32_t came = 0, wrong = 0;
        (void)wait([&] {
            uint8_t b = 0;
            if (A::read_byte(b)) {
                wrong += b != byte(came);
                ++came;
            }
            return came == taken;
        }, patience(taken, streamed));
        verdict("and what it took arrived", came == taken && wrong == 0u);
        // When tx_idle() says so the wire has given every character: a run at a time,
        // its last one there a moment later.
        uint32_t right = 0;
        for (uint32_t round = 0; round < 12u; ++round) {
            (void)all_out<A>(3, streamed);
            const std::array<uint8_t, 3> some{byte(round), byte(round + 1u), byte(round + 2u)};
            const uint32_t n = 1u + round % 3u;
            (void)A::write_bulk(std::span{some}.first(n));
            (void)all_out<A>(4, streamed);
            pause(streamed);
            right += A::rx_pending() == n;
            forget<A>();
        }
        Desk::bench.equals("times that tx_idle() told the truth, of 12", right, 12u);
        // A byte in the ring that the handler has not seen yet, TC still standing from
        // the run before.
        C::Interrupts::disable(R::irq);
        const bool stood = A::tx_idle() && R::flag(Flag::tc);
        (void)A::write_byte(0x42);
        verdict("a byte still in the ring is not idle", stood && !A::tx_idle());
        for (uint32_t i = 0; i < tx_size; ++i) {
            (void)A::write_byte(byte(i));
        }
        verdict("a full ring refuses a byte", !A::write_byte(1) && A::write_bulk(five) == 0u && A::tx_room() == 0u);
        C::Interrupts::enable(R::irq);
        finish<A>();
    }

    /// Two ends that make the same mistake understand each other, so what the
    /// options name is read in the registers too.
    template <Options opts>
    static bool in_registers(uint32_t bit) {
        const uint32_t ctlr3 = (opts.half_duplex ? Ctlr3::hdsel : 0u) | (opts.rts ? Ctlr3::rtse : 0u) | (opts.cts ? Ctlr3::ctse : 0u);
        const Words w = words();
        return (w.ctlr1 & (Ctlr1::m | Ctlr1::pce | Ctlr1::ps)) == usart_ctlr1_format(opts.format) &&
               w.ctlr2 == usart_ctlr2_stop(opts.format.stop) && w.ctlr3 == ctlr3 && w.brr == divisor(bit);
    }
    template <Options opts>
    static void shape(const char* name) {
        using A = Port<opts>;
        const bool ok = start<A>(streamed) && in_registers<opts>(streamed);
        verdict("a stream, ", name, ok && stream<A>(80, 3, streamed, static_cast<uint8_t>(uart_data_mask(opts.format))));
        finish<A>();
    }

    static void shapes() {
        shape<Options{.format = {.stop = Stop::two}}>("two stop bits");
        shape<Options{.format = {.parity = Parity::odd, .stop = Stop::two}}>("8 data bits, odd parity and two stop bits");
        shape<Options{.format = {.bits = Bits::seven, .parity = Parity::even}}>("7 data bits and even parity");
        // A seven-bit character's parity bit is no data, one or zero.
        {
            using A = Port<Options{.format = {.bits = Bits::seven, .parity = Parity::even}}>;
            const bool ok = start<A>(streamed);
            uint8_t a = 0, b = 0;
            (void)A::write_byte(0x01);
            (void)A::write_byte(0x03);
            (void)wait([] { return A::rx_pending() == 2u; }, patience(4, streamed));
            verdict("the parity bit is not handed on", ok && A::read_byte(a) && A::read_byte(b) && a == 1u && b == 3u);
            finish<A>();
        }
        one_wire();
        if constexpr (R::has.flow_control && Desk::flow_joined) {
            guarded();
        }
    }
    static void one_wire() {
        constexpr Options shared{.half_duplex = true};
        using W = Port<shared>;
        Rx::input(Pull::up);
        settle();
        bool ok = start<W>(watched) && in_registers<shared>(watched);
        uint32_t right = 0;
        for (const uint8_t v : {uint8_t{0x3C}, uint8_t{0x91}}) {
            right += off_the_wire(10, watched, [v] { (void)W::write_byte(v); }) == framed(v);
            (void)all_out<W>(2, watched);
        }
        verdict("one wire: its characters are on it", ok && right == 2u);
        if constexpr (Desk::open_drain) {
            FarEnd::clear();
            settle();
            const bool low = !Tx::read();
            FarEnd::set();
            settle();
            verdict("and it is let go behind them", low && Tx::read());
        }
        finish<W>();
        Rx::input(Pull::up);
        settle();
        ok = bring_up<W>(by_the_hand);
        Desk::tx_listens();
        pause(30u * by_the_hand);
        forget<W>();
        Tools::template by_hand<FarEnd>(3, 10, by_the_hand, [](uint32_t i) { return framed(byte(i)); });
        pause(by_the_hand);
        right = 0;
        for (uint8_t b = 0; W::read_byte(b);) {
            right += b == byte(right);
        }
        verdict("and it hears the other end's", ok && right == 3u && Tools::template clean<W>());
        finish<W>();
        Rx::release();
    }
    static void guarded() {
        // RTS and CTS through the options, its own RTS on its own CTS: a vector that
        // is late loses nothing.
        constexpr Options both{.rts = true, .cts = true};
        using A = Port<both>;
        using Rts = typename C::template Pad<Tools::column.rts>;
        using Cts = typename C::template Pad<Tools::column.cts>;
        const bool ok = start<A>(streamed) && in_registers<both>(streamed);
        verdict("RTS and CTS on: a stream", ok && stream<A>(120, 9, streamed));
        (void)all_out<A>(40, streamed);
        // A character in DATAR nobody takes: RTS says no, and nothing more goes out.
        C::Interrupts::disable(R::irq);
        R::write_data(0x21);
        pause(12u * streamed);
        R::write_data(0x22);
        pause(20u * streamed);
        const bool stopped = Rts::read() && !R::tx_empty();
        C::Interrupts::enable(R::irq);
        const bool again = wait([] { return A::rx_pending() == 2u && !Rts::read(); }, patience(3, streamed));
        verdict("RTS says no over a character not taken, and yes after", stopped && again && Tools::template clean<A>());
        finish<A>();
        verdict("release() lets go of RTS and CTS", let_go<Rts, Cts>());
        Cts::release();
        Rts::release();
    }

    // =============================================================================
    // s - what is lost is counted
    // =============================================================================

    static void losses() {
        using A = Plain;
        bool ok = start<A>(streamed);
        // Nobody reads: the ring keeps what it can, the rest is counted, and the
        // reader is given nothing from across the hole.
        const uint32_t skips = A::rx_skips();
        const auto skipped = [skips] { return static_cast<uint8_t>(A::rx_skips() - skips); };   // a count modulo 256
        Flow lost{.total = 150, .salt = 60};
        (void)wait([&] {
            Tools::template feed<A>(lost);
            return lost.sent == lost.total && A::tx_idle();
        }, patience(150, streamed));
        (void)wait([] { return A::rx_overruns() >= 150u - (rx_size - 1u); }, patience(4, streamed));
        Desk::bench.equals("bytes a full ring turned away", A::rx_overruns(), 150u - (rx_size - 1u));
        verdict("and no other loss", A::hw_overruns() == 0u && A::frame_errors() == 0u);
        uint8_t b = 0;
        verdict("the reader's next look finds the hole and not what was before it",
                ok && !A::read_byte(b) && skipped() == 1u && A::rx_pending() == 0u);
        A::clear_errors();
        verdict("clear_errors() clears it", A::rx_overruns() == 0u);
        verdict("the stream after it is whole", stream<A>(60, 500, streamed) && skipped() == 1u);
        finish<A>();

        // The vector held off for three of the hand's frames: one waits in DATAR, the
        // others are lost, and the one entry behind them counts it once. The
        // character that comes with ORE is dropped with them.
        ok = start<A>(by_the_hand);
        hand_takes_over();
        const uint32_t before = A::rx_skips();
        C::Interrupts::disable(R::irq);
        Tools::template by_hand<Sender>(3, 10, by_the_hand, [](uint32_t i) { return framed(byte(i)); });
        pause(by_the_hand);
        entries_ = 0;
        C::Interrupts::enable(R::irq);
        (void)wait([] { return A::hw_overruns() != 0u; }, patience(2, by_the_hand));
        pause(4u * by_the_hand);
        Desk::bench.equals("overruns told for a vector three frames late", A::hw_overruns(), 1u);
        Desk::bench.equals("entries it took", uint32_t{entries_}, 1u);
        verdict("the reader is told of the hole", ok && !A::read_byte(b) && static_cast<uint8_t>(A::rx_skips() - before) == 1u);
        hand_sends(0x6E);
        verdict("the character after it is whole", wait([] { return A::rx_pending() == 1u; }, by_the_hand) && A::read_byte(b) && b == 0x6Eu);
        finish<A>();

        bad_frames<Options{}>(true);
        bad_frames<Options{.format = {.parity = Parity::even}}>(false);
    }
    /// Frames with a wrong parity, or with no stop bit, among good ones.
    template <Options opts>
    static void bad_frames(bool framing) {
        using A = Port<opts>;
        bool ok = start<A>(by_the_hand);
        hand_takes_over();
        const auto told = [framing] { return uint32_t{framing ? A::frame_errors() : A::parity_errors()}; };
        const uint32_t skips = A::rx_skips();
        uint32_t bad = 0, right = 0;
        for (uint32_t i = 0; i < 14u; ++i) {
            const bool spoiled = i % 5u == 2u;
            hand_sends(framing ? byte(i) : checked(byte(i), !spoiled), framing ? 8u : 9u, !(framing && spoiled));
            pause(2u * by_the_hand);
            uint8_t b = 0;
            const bool came = A::read_byte(b);
            bad += spoiled ? 1u : 0u;
            right += spoiled ? !came && told() == bad : came && b == byte(i);
        }
        verdict(framing ? "a frame with no stop bit is counted once and dropped, the others delivered"
                        : "a frame with a wrong parity is counted once and dropped, the others delivered",
                ok && right == 14u && told() == bad && static_cast<uint8_t>(A::rx_skips() - skips) == bad &&
                    A::frame_errors() + A::parity_errors() == bad);
        if (right != 14u || told() != bad) {
            say(right, " of 14, told ", told(), " of ", bad);
        }
        // A port brought up again starts from nothing: no count, no edge untold.
        ok = A::write_byte(0x55) && all_out<A>(2, by_the_hand);
        A::release();
        ok = told() != 0u && A::init(Desk::clock, hz / streamed) && ok;
        verdict("brought up again, it has lost nothing and sent nothing", ok && told() == 0u && !A::tx_drained());
        finish<A>();
    }

    // =============================================================================
    // t - the engines
    // =============================================================================

    static void on_engines() {
        if constexpr (!engines) {
            Desk::bench.skip("the desk names no DMA engines");
        } else {
            using A = Engined;
            const bool ok = start<A>(streamed);
            verdict("a stream on two engines", ok && stream<A>(400, 21, streamed));
            report(400, streamed);
            // A stream with no silence in it is told by the ring's half and full marks.
            (void)all_out<A>(40, streamed);
            forget<A>();
            verdict("a reader that looks only when told has every byte", told_stream<A>(3u * rx_size, 78, streamed));
            // Its end: the ring, the engine and the shift register.
            (void)all_out<A>(40, streamed);
            pause(20u * streamed);
            (void)A::tx_drained();
            const std::array<uint8_t, 5> five{9, 8, 7, 6, 5};
            uint8_t b = 0;
            const bool looked = !A::read_byte(b);        // the edge comes to a reader that found nothing
            edge_ = false;
            const bool queued = A::write_bulk(five) == 5u && !A::tx_idle();
            const bool ended = all_out<A>(8, streamed) && A::tx_drained() && !A::tx_drained();
            // A burst's first character is told, and its end: five by then.
            (void)wait([] { return edge_ && A::rx_pending() == 5u; }, patience(4, streamed));
            const auto run = A::read_span();
            verdict("five bytes more: the reader told, tx_idle() after them",
                    looked && queued && ended && edge_ && run.size() == 5u && run[0] == 9u && run[4] == 5u && A::consume(5));
            // Told once until it looks again: what comes meanwhile rings no bell.
            const bool empty = !A::read_byte(b);
            edge_ = false;
            bool twice = A::write_bulk(five) == 5u;
            (void)wait([] { return edge_; }, patience(9, streamed));
            const bool first = edge_;
            (void)all_out<A>(7, streamed);
            pause(20u * streamed);
            edge_ = false;
            twice = A::write_bulk(std::span{five}.first(3)) == 3u && twice;
            (void)all_out<A>(6, streamed);
            pause(20u * streamed);
            verdict("bytes behind bytes not yet read are not told again", empty && twice && first && !edge_ && A::rx_pending() == 8u);
            // A program that would rather ask: once for what waits, and again only
            // after a look that found the ring empty.
            forget<A>();
            (void)A::read_byte(b);
            {
                // The vectors told of nothing yet: 14336 cycles and a few registers.
                static_assert(15u * streamed < masked_limit);
                typename C::Guard guard;
                const bool none = !A::harvest();
                R::write_data(0x47);
                pause(14u * streamed);
                const bool asked = A::harvest(), twice_asked = A::harvest();
                verdict("harvest() says once that bytes wait", none && asked && !twice_asked);
            }
            pause(20u * streamed);
            // Nobody reads for three laps: the ring says so and goes on.
            forget<A>();
            const uint32_t skips = A::rx_skips();
            Flow lost{.total = 3u * rx_size + 10u, .salt = 3};
            (void)wait([&] {
                Tools::template feed<A>(lost);
                return lost.sent == lost.total && A::tx_idle();
            }, patience(lost.total, streamed));
            pause(20u * streamed);
            (void)A::read_byte(b);
            verdict("three laps unread are an overrun, told at the next look", A::rx_overruns() != 0u && A::rx_skips() != skips);
            forget<A>();
            verdict("the stream after it is whole", stream<A>(90, 800, streamed));
            what_it_enters();
            finish<A>();
            others();
        }
    }
    /// What a run costs in entries: one of the DMA's vector for each block, two
    /// where the run crosses the ring's end, which 128 bytes in a ring of 32 do
    /// four times and once more wherever they begin; and one for each half of the
    /// receive ring that they fill, four and one more. Of the port's own vector:
    /// one for the last byte and one for a block that waits for DATAR; and a
    /// burst's first character and its end, twice more at most while the engine
    /// has not yet taken the character that raised it.
    static void what_it_enters() {
        using A = Engined;
        (void)all_out<A>(40, streamed);
        pause(20u * streamed);               // past that burst's idle line
        forget<A>();
        dma_entries_ = 0;
        entries_ = 0;
        Flow runs{.total = 8u * 16u, .salt = 900};
        for (uint32_t i = 0; i < 8u; ++i) {
            std::array<uint8_t, 16> run;
            for (uint8_t& v : run) {
                v = byte(runs.salt + runs.sent++);
            }
            (void)A::write_bulk(run);
            (void)all_out<A>(18, streamed);
            pause(20u * streamed);
            for (uint32_t look = 0; look < 40u; ++look) {
                Tools::template drink<A>(runs);
            }
        }
        const uint32_t channel = dma_entries_, port = entries_;
        Desk::bench.at_most("DMA entries for eight runs of sixteen bytes", channel,
                            8u + runs.total / tx_size + 1u + runs.total / (rx_size / 2u) + 1u);
        Desk::bench.at_most("the port's for the same", port, 8u * (2u + 2u + 2u));
        verdict("and the runs are whole", runs.whole() && Tools::template clean<A>());
    }
    /// One engine at a time, a parity bit, and the hot paths' other place.
    static void others() {
        using TxE = typename Desk::TxEngine;
        using RxE = typename Desk::RxEngine;
        constexpr Options checked_bytes{.format = {.parity = Parity::odd}};
        const auto run = [](const char* name, auto port) {
            using A = decltype(port);
            const bool ok = start<A>(streamed);
            verdict("a stream, ", name, ok && stream<A>(100, 31, streamed, static_cast<uint8_t>(uart_data_mask(A::options.format))));
            finish<A>();
        };
        run("the transmit engine alone, seven bits and a parity",
            Port<Options{.format = {.bits = Bits::seven, .parity = Parity::even}}, TxE>{});
        run("the receive engine alone", Port<Options{}, NoEngine, RxE>{});
        run("both, and a parity bit", Port<checked_bytes, TxE, RxE>{});
        if constexpr (requires { typename Desk::Placement; }) {
            run("both, the hot paths in their other place", Port<Options{}, TxE, RxE, typename Desk::Placement>{});
        }
    }

    // =============================================================================
    // u - bad frames under the receive engine
    // =============================================================================

    static void under_the_engine() {
        if constexpr (!engines) {
            Desk::bench.skip("the desk names no DMA engines");
        } else {
            using A = Engined;
            constexpr uint32_t bit = by_the_hand;
            // The engine takes DATAR whatever the frame's errors: a bad frame is
            // delivered with the others and counted.
            bool ok = start<A>(bit);
            hand_takes_over();
            const uint32_t before = A::rx_skips();
            uint32_t bad = 0, came = 0, wrong = 0;
            uint8_t b = 0;
            for (uint32_t i = 0; i < 16u; ++i) {
                // Threes with an idle line behind each, some with a bad one in the
                // middle and half a silence behind that.
                const bool spoiled = i % 6u == 1u;
                hand_sends(byte(i), 8, !spoiled);
                bad += spoiled ? 1u : 0u;
                pause((i % 3u) * 6u * bit);
                while (A::read_byte(b)) {
                    wrong += b != byte(came++);
                }
            }
            pause(2u * bit);
            while (A::read_byte(b)) {
                wrong += b != byte(came++);
            }
            verdict("a frame with no stop bit is counted, and no character lost",
                    ok && came == 16u && wrong == 0u && A::frame_errors() == bad && A::rx_skips() == before);
            if (came != 16u || A::frame_errors() != bad) {
                say(came, " of 16 came, ", A::frame_errors(), " of ", bad, " told");
            }
            // The first of a burst behind an idle line the vector saw: the status read
            // that told of the idle has armed the clear, and the channel's read may
            // finish it before the vector counts.
            pause(20u * bit);
            A::clear_errors();
            hand_sends(0x5A, 8, false);
            pause(20u * bit);
            say("a bad frame, the first behind an idle line: counted ", A::frame_errors(), " times");
            verdict("and it is in the ring", A::read_byte(b) && b == 0x5Au && !A::read_byte(b));
            // In a row, with no silence between them: the engine's read of a character
            // finishes the clear the status read before it began, so the one behind a
            // counted one may go uncounted. So may the first behind an idle line, and
            // the second where that read leaves IDLE standing for one entry more, as a
            // CH32X035's does. Of six, then, the third and the fifth at least.
            pause(20u * bit);
            A::clear_errors();
            const auto burst = [](uint32_t count, uint32_t spoiled) {
                // Eleven bits each, the line up in the last: a low stop bit is one
                // and no start of the next.
                Tools::template by_hand<Sender>(count, 11, bit, [spoiled](uint32_t i) {
                    return framed(byte(i), 8, ((spoiled >> i) & 1u) == 0u) | 1u << 10;
                });
                pause(20u * bit);
            };
            burst(6, 0b11'1111);
            Desk::bench.within("told of six in a row", A::frame_errors(), 2u, 6u);
            verdict("and the six are in the ring", A::rx_pending() == 6u);
            // With good ones between them each is counted, and not the burst once at
            // its end: the error's own interrupt tells them. On a port just brought up
            // too, before a silence has turned its vector.
            for (const bool first : {false, true}) {
                if (first) {
                    A::release();
                    ok = bring_up<A>(bit) && ok;
                    hand_takes_over();
                }
                A::clear_errors();
                burst(7, 0b001'0010);
                Desk::bench.equals("told of two bad ones among the good of one burst", A::frame_errors(), 2u);
            }
            finish<A>();
            held_off();
            starved();
        }
    }
    /// The channel kept from DATAR over three characters, the vector away too, and
    /// then let go: it takes the first, and the overrun stands with no character
    /// beside it. ORE raises RXNEIE's interrupt by itself (18.10.4), so a vector that
    /// left it standing would be entered for ever. No read of STATR here, before or
    /// under the hold-off: it would open a clear that the channel's read finishes,
    /// ORE with it.
    static void starved() {
        using A = Engined;
        const auto blind = [](uint16_t v) {
            R::write_data(v);
            pause(12u * streamed);
        };
        bool ok = start<A>(streamed);
        pause(20u * streamed);
        A::clear_errors();
        const uint32_t skips = A::rx_skips();
        // Forty-nine bits' time: 50176 cycles, over a tick of 48 MHz, so no guard.
        vectors_off();
        blind(1);                                // taken: it closes the clear a status read had opened
        R::dma_receive(false);
        blind(2);
        blind(3);
        blind(4);
        R::dma_receive(true);
        pause(streamed);
        const bool taken = A::rx_pending() == 2u;
        entries_ = 0;
        vectors_on();
        if (!taken) {
            say("DMAR raised over a waiting character asks for no transfer: nothing to judge");
        } else {
            pause(20u * streamed);
            verdict("an overrun with nothing to take: told once, a gap with it, the channel kept",
                    ok && A::hw_overruns() == 1u && static_cast<uint8_t>(A::rx_skips() - skips) == 1u && A::dma_faults() == 0u);
            say("the port's entries for it: ", entries_);
            uint8_t b = 0;
            ok = A::read_byte(b) && b == 1u && A::read_byte(b) && b == 2u && !A::read_byte(b);
            forget<A>();
            verdict("the two that were taken, and a whole stream after them", ok && stream<A>(40, 61, streamed));
        }
        finish<A>();
    }
    /// The vectors held off for a lap and a half of the ring: its two marks are one
    /// flag each, however often they passed. What is handed out after it may miss
    /// characters, and says so.
    static void held_off() {
        using A = Engined;
        bool ok = start<A>(streamed);
        uint32_t last = A::rx_skips(), next = 0, gaps = 0, untold = 0, beyond = 0;
        constexpr uint32_t held = rx_size + rx_size / 2u;
        uint8_t b = 0;
        const auto look = [&] {
            while (A::read_byte(b)) {            // each character is its own number
                if (b < next) {
                    ++beyond;                    // out of its order, or twice
                    continue;
                }
                if (b != next) {
                    ++gaps;
                    untold += static_cast<uint8_t>(A::rx_skips() - last) == 0u;
                }
                last = A::rx_skips();
                next = b + 1u;
            }
        };
        const auto send = [&](uint32_t from, uint32_t to) {
            for (uint32_t i = from; i < to; ++i) {
                ok = put(static_cast<uint16_t>(i), frame_limit) && ok;
            }
            ok = sent_all() && ok;
        };
        // 96 characters, 983040 cycles: twenty ticks of 48 MHz, so no guard.
        vectors_off();
        send(0, held);                           // the transmitter by hand: its engine has a vector too
        vectors_on();
        pause(20u * streamed);
        look();
        send(held, held + 8u);
        pause(20u * streamed);
        look();
        const bool right = ok && gaps != 0u && untold == 0u && beyond == 0u && next == held + 8u;
        verdict("the vectors held off for a lap and a half: the gap told, nothing twice, the last eight there", right);
        if (!right) {
            say(gaps, " gaps, ", untold, " not told, ", beyond, " out of order, up to ", next, " of ", held + 8u);
        }
        finish<A>();
    }

    // =============================================================================
    // v - a rate changed
    // =============================================================================

    static void rate_changes() {
        using A = Plain;
        constexpr uint32_t slow = hz / (2u * streamed), quick = hz / streamed;
        constexpr uint32_t bus_hz = hz / bus;
        R::bus_clock(true);
        R::reset();
        verdict("set_baud() on a closed port: closed", A::set_baud(hz, quick) == BaudChange::closed &&
                                                           A::set_baud(hz, hz) == BaudChange::closed &&
                                                           A::prepare(hz) == ClockReady::ready);
        A::commit(hz);
        verdict("and the clock's verbs leave it alone", R::brr() == 0u);
        R::bus_clock(false);

        // What the divisor is where the program's clock is `clock`: the bus rate the
        // family's rule gives there.
        const auto divides = [](uint32_t clock, uint32_t baud) {
            return R::brr() == wch_usart_v1_divisor(C::template bus_hz_at<Desk::port>(clock), baud);
        };
        bool ok = start<A>(2u * streamed);
        verdict("the rate in force", A::baud() == slow && A::actual_baud(bus_hz) == bus_hz / wch_usart_v1_divisor(bus_hz, slow) &&
                                         A::can_baud(bus_hz, quick) && !A::can_baud(bus_hz, bus_hz) &&
                                         A::min_hz_for(1000) == 16'000u && divides(hz, slow));
        verdict("an unreachable one is refused, and nothing moves",
                A::set_baud(hz, hz) == BaudChange::unreachable && divides(hz, slow) && A::baud() == slow);
        const std::array<uint8_t, 12> run{1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12};
        (void)A::write_bulk(run);
        verdict("busy while a frame is on its way", A::set_baud(hz, quick) == BaudChange::busy &&
                                                        A::prepare(hz) == ClockReady::busy && divides(hz, slow));
        (void)wait([] { return A::tx_idle() && A::rx_pending() == 12u; }, patience(14, 2u * streamed));
        uint32_t right = 0;
        for (uint8_t b = 0; A::read_byte(b);) {
            right += b == run[right < 11u ? right : 11u];
        }
        verdict("and the frames are whole", right == 12u);
        ok = A::set_baud(hz, quick) == BaudChange::done && ok;
        verdict("done", ok && divides(hz, quick) && A::baud() == quick && R::enabled());
        verdict("a stream at the new rate", stream<A>(60, 70, streamed));
        // The clock's verbs, with the clock where it is: the divisor alone moves.
        (void)all_out<A>(40, streamed);
        verdict("a clock too slow for the rate cannot, one that serves is ready",
                A::prepare(quick * 8u) == ClockReady::cannot && A::prepare(hz / 4u) == ClockReady::ready && A::serves(1u));
        A::commit(quick * 8u);
        const bool kept = divides(hz, quick);
        A::commit(hz / 4u);
        verdict("commit() writes the divisor the new clock asks for, or nothing", kept && divides(hz / 4u, quick) && R::enabled());
        verdict("fail_over() follows where it can", !A::fail_over(quick * 8u) && A::fail_over(hz) && divides(hz, quick));
        finish<A>();
        // A character received and not yet taken from DATAR, the vector held off: BRR
        // is written with the instance running, and the character stays.
        ok = start<A>(by_the_hand);
        hand_takes_over();
        C::Interrupts::disable(R::irq);
        hand_sends(0x6B);
        const bool there_yet = R::rx_ready() && A::rx_pending() == 0u;
        ok = A::set_baud(hz, quick) == BaudChange::done && A::prepare(hz / 4u) == ClockReady::ready && ok;
        A::commit(hz / 4u);
        ok = divides(hz / 4u, quick) && ok;
        C::Interrupts::enable(R::irq);
        uint8_t b = 0;
        const bool came = wait([&b] { return A::read_byte(b); }, patience(2, streamed));
        verdict("a change of rate keeps a character that waits in DATAR", ok && there_yet && came && b == 0x6Bu && Tools::template clean<A>());
        finish<A>();
        if constexpr (engines) {
            rate_on_engines();
        }
        verdict("a rate out of reach is no port, and touches nothing",
                !A::init(Desk::clock, hz) && !A::init(Desk::clock, 0) && !R::bus_clock());
    }
    /// The same under the engines, which stay armed across the change: what was
    /// unread in the ring stays and what comes after is whole.
    static void rate_on_engines() {
        using A = Engined;
        bool ok = start<A>(2u * streamed);
        std::array<uint8_t, 10> run;
        for (uint32_t i = 0; i < run.size(); ++i) {
            run[i] = byte(i);
        }
        ok = A::write_bulk(run) == run.size() && ok;
        ok = wait([] { return A::tx_idle() && A::rx_pending() == 10u; }, patience(12, 2u * streamed)) && ok;
        ok = A::set_baud(hz, hz / streamed) == BaudChange::done && ok;
        verdict("on the engines too", ok && R::brr() == divisor(streamed) && R::enabled());
        uint32_t right = 0;
        for (uint8_t b = 0; A::read_byte(b);) {
            right += b == byte(right);
        }
        verdict("the characters unread in the ring are there still", right == 10u);
        verdict("a stream at the new rate on them", stream<A>(100, 170, streamed));
        finish<A>();
    }

    // =============================================================================
    // w - release()
    // =============================================================================

    /// Whether a pad follows a pull at the wire's other end, which one driven by a
    /// peripheral does not.
    template <typename Pad, typename Other>
    static bool let_go() {
        Pad::input();
        Other::input(Pull::up);
        settle();
        const bool up = Other::read();
        Other::input(Pull::down);
        settle();
        const bool down = !Other::read();
        Other::release();
        return up && down;
    }

    template <typename F>
    static void on_purpose(F f) {
        if constexpr (requires { Desk::against_the_rules(f); }) {
            Desk::against_the_rules(f);
        } else {
            f();
        }
    }

    /// Nothing received left to read, all the room to write, and the asking moves
    /// nothing: a read verb of a closed port tells no gap.
    template <typename A>
    static bool emptied() {
        const uint32_t skips = A::rx_skips();
        uint8_t b = 0;
        return A::rx_pending() == 0u && !A::read_byte(b) && A::tx_room() == A::tx_capacity() && A::rx_skips() == skips;
    }

    static void releases() {
        using A = Plain;
        for (uint32_t round = 0; round < 2u; ++round) {
            const bool ok = start<A>(streamed);
            verdict(round == 0u ? "a port brought up" : "and again after release()", " carries a stream",
                    ok && stream<A>(40, round, streamed));
            (void)A::write_byte(0x99);           // unread across the release
            (void)all_out<A>(10, streamed);
            pause(streamed);
            A::release();
            verdict("release() empties both rings", emptied<A>());
            Rx::input(Pull::down);
            settle();
            const bool down = !Rx::read();
            Rx::input(Pull::up);
            settle();
            verdict("release() lets go of the TX pad", down && Rx::read() && !R::bus_clock());
            Rx::release();
            R::bus_clock(true);
            verdict("and leaves the instance off", !R::enabled());
            R::bus_clock(false);
        }
        // An instance somebody left running, with fields no port writes.
        R::bus_clock(true);
        const bool left = R::configure({}, 0x0200) && R::mute_mode({.wake = Wake::address_mark, .address = 9});
        R::regs().GPR = 0x33;
        R::enable(true);
        const bool over = start<A>(streamed) && R::regs().GPR == 0u && in_registers<Options{}>(streamed) &&
                          (R::regs().CTLR1 & Ctlr1::wake) == 0u;
        verdict("a port over an instance left running starts from its reset", left && over && A::rx_pending() == 0u &&
                                                                                   stream<A>(20, 5, streamed));
        finish<A>();
        if constexpr (engines) {
            under_way();
        }
    }
    /// The engines' port taken away with a block going out and characters coming in,
    /// and brought up over an instance whose DMA requests somebody left raised
    /// behind a closed clock gate. Both leave a request standing, and the stream
    /// after them says whether init() withdrew it.
    static void under_way() {
        using A = Engined;
        bool ok = start<A>(streamed);
        std::array<uint8_t, tx_size - 2u> run;
        for (uint32_t i = 0; i < run.size(); ++i) {
            run[i] = byte(i);
        }
        ok = A::write_bulk(run) == run.size() && ok;
        ok = wait([] { return A::rx_pending() >= 3u; }, patience(6, streamed)) && ok;
        const bool busy = !A::tx_idle();
        on_purpose([] { A::release(); });
        verdict("released under a block and a stream, its engines stopped",
                ok && busy && Desk::RxEngine::idle() && !Desk::TxEngine::busy() && !R::bus_clock());
        verdict("its rings empty, and a read starts no channel over a closed port", emptied<A>() && Desk::RxEngine::idle());
        ok = start<A>(streamed);
        verdict("and the stream of the next bring-up is whole", ok && stream<A>(100, 41, streamed));
        finish<A>();

        for (const bool receive : {false, true}) {
            ok = open_quiet({.bit = streamed});
            if (receive) {
                R::dma_receive(true);
                ok = put(0x7E, frame_limit) && ok;
                (void)sent_all();
            } else {
                R::dma_transmit(true);
            }
            pause(2u * streamed);
            R::enable(false);
            R::bus_clock(false);
            ok = start<A>(streamed) && ok;
            const bool none = A::rx_pending() == 0u;
            verdict(receive ? "over a receive request" : "over a transmit request",
                    " left standing behind a closed gate: a whole stream and nothing before it",
                    ok && none && stream<A>(100, 51, streamed));
            finish<A>();
        }
    }

    // =============================================================================
    // x - a channel that fails
    // =============================================================================

    /// A transfer error stops the channel, and with it a ring nobody else would
    /// start again: the vector counts it, and the consumer's next look binds the
    /// ring once more, empty, the hole told by rx_skips().
    static void failed_engine() {
        if constexpr (!engines || !requires { Desk::rx_fails(); }) {
            Desk::bench.skip("no engine, or no way to make its channel fail");
        } else {
            using A = Port<Options{}, NoEngine, typename Desk::RxEngine>;
            bool ok = start<A>(streamed);
            ok = stream<A>(16, 71, streamed) && ok;
            const uint32_t skips = A::rx_skips();
            edge_ = false;
            Desk::rx_fails();
            ok = A::write_byte(0x5A) && ok;
            // The character's frame, and as long again for the channel's beat.
            (void)wait([] { return A::dma_faults() != 0u; }, 20u * streamed + us(100));
            verdict("the channel stops at the character that fails, and the vector counts it once and calls the consumer",
                    ok && Desk::RxEngine::idle() && A::dma_faults() == 1u && edge_);
            (void)A::harvest();
            const bool told = A::rx_skips() != skips;
            // Whether the beat that failed had read DATAR already is the DMA's affair:
            // the character is gone, or comes now, and nothing else does.
            pause(20u * streamed);
            uint8_t b = 0x5A;
            const bool first = !A::read_byte(b) || b == 0x5Au;
            const bool alone = !A::read_byte(b);
            A::clear_errors();
            verdict("clear_errors() takes the fault too", A::dma_faults() == 0u);
            verdict("the consumer's look starts the ring again: the hole told, the next bytes whole",
                    told && first && alone && stream<A>(32, 72, streamed));
            finish<A>();
        }
    }
};

} // namespace brio
