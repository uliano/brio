/*
 * usart_v2_suite.hpp
 *
 * The test suite of ST's USART, version 2 (brio/st/usart_v2.hpp): one set of
 * letters for every chip that carries the block, and for its model on a PC.
 * It judges the driver against the block's description, the manual's (RM0390
 * chapter 25, RM0383 chapter 19, RM0090 and RM0386 chapter 30, the same text)
 * and the registers' (brio/st/regs/usart_v2.hpp), and it judges nothing else:
 * not the core that runs it, not its compiler, not the family's other
 * drivers.
 *
 * THE LINK is two instances of one chip, crossed: the TX pad of each on the RX
 * pad of the other. On the first of them RTS is joined to CTS, and its CK pad
 * is read back by the program, so it needs no wire. On a board the joints are
 * jumpers; on a PC they are SimPads::join(). Where the block has no second end
 * of its own kind to talk to - an IrDA decoder, a card - the far end's pads
 * and the program's own hand make the signal.
 *
 * THE DESK is the type the suite is a template over, everything that is not
 * the block:
 *
 *     struct Desk {
 *         using Chip = ...;                  // the chip's table of its USARTs (UsartV2Chip)
 *         using Clock = ...;                 // the program's clock, running, and
 *         static constexpr Clock clock{};    // one object of it
 *         static constexpr uint8_t near = 1, far = 2;                  // the instances
 *         static constexpr UsartV2Pins<Chip::PinSel> near_pins{...}, far_pins{...};
 *         static constexpr Chip::PinSel near_cts{...}, near_rts{...};  // joined; or no pad at all
 *         static constexpr Chip::PinSel near_ck{...};                  // unconnected; or no pad
 *         static constexpr Chip::PinSpeed speed = ...;                 // what the wires can carry
 *         using NearTx = ..., NearRx = ..., FarTx = ..., FarRx = ...;  // DMA engines, or Chip::NoEngine
 *         static uint32_t cycles();          // a counter at Clock::hz, 32 bits, that
 *                                            // interrupts masked for long do not stop
 *         static void idle();                // one turn of a wait with no register in it
 *         static void near_rx_fails();       // optional: NearRx's next beat ends in a transfer
 *                                            // error, staged under the running engine with its
 *                                            // interrupt held off meanwhile
 *         static uint32_t near_rx_at();      // optional: the address NearRx's channel was given
 *         static constexpr bool far_tx_loaded = true;   // optional: the far TX pad drives a part
 *                                            // of the board, which a pull-up does not hold high
 *         using Console = ...;               // where print() goes
 *         static inline ... bench;           // a TestBench, or anything with its verdicts' verbs
 *     };
 *     using Suite = brio::UsartV2Suite<Desk>;
 *
 * The program binds Suite::near_isr() and Suite::far_isr() to the two vectors
 * and Suite::dma_isr() to every engine's, calls Suite::letters() once and
 * drives the bench's menu. A mode the near instance has not got, or whose pad
 * the desk does not name, is skipped with its reason.
 *
 * TIME is counted in cycles of the desk's counter, and a bit time is given in
 * them; the two instances may sit on buses slower than that counter, and
 * UsartV2Tools::divisor() turns a bit into each one's own divisor.
 *
 * HOW A VERDICT STAYS INDEPENDENT OF THE CORE. The core is slower than the
 * wire in some images and on some chips, so no letter needs it to be quick:
 *
 *  - frames go one at a time, the next one written when the last has been
 *    read, since the receiver holds one character;
 *  - a TIME is known between two looks at the counter, one before the look
 *    that found the thing down and one after the look that found it up, and
 *    the verdict asks whether the manual's figure lies between them. A core
 *    whose looks are too far apart says so and judges nothing;
 *  - a STREAM through the transport runs at a rate at which a frame is
 *    thousands of cycles, and what is judged is bytes and counts;
 *  - what the core costs is printed and fails nothing.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <algorithm>
#include <array>
#include <bit>
#include <optional>
#include <span>

#include "st/usart_v2.hpp"
#include "util/clock.hpp"
#include "util/dma_owner.hpp"
#include "util/print.hpp"

#include "usart_v2_tools.hpp"

namespace brio {

template <typename Desk>
class UsartV2Suite : UsartV2Tools<Desk> {
    using Tools = UsartV2Tools<Desk>;
    using typename Tools::Flow;
    using typename Tools::Got;
    using typename Tools::Instant;
    using typename Tools::Lapse;
    using Tools::brings;
    using Tools::byte;
    using Tools::errors;
    using Tools::hz;
    using Tools::lapse;
    using Tools::patience;
    using Tools::pause;
    using Tools::rise;
    using Tools::say;
    using Tools::settle;
    using Tools::timed;
    using Tools::until;
    using Tools::us;
    using Tools::wait;
    using Tools::word;

    using C = typename Desk::Chip;
    using Regs = UsartV2Regs;
    using Cr1 = Regs::Cr1;
    using Cr2 = Regs::Cr2;
    using Cr3 = Regs::Cr3;
    using Bits = UsartV2Bits;
    using Format = UsartV2Format;
    using Flag = UsartV2Flag;
    /// The two ends' resources.
    using N = UsartV2<C, Desk::near>;
    using F = UsartV2<C, Desk::far>;

    using NearTxPad = typename C::template Pad<Desk::near_pins.tx>;
    using NearRxPad = typename C::template Pad<Desk::near_pins.rx>;
    using FarTxPad = typename C::template Pad<Desk::far_pins.tx>;
    using FarRxPad = typename C::template Pad<Desk::far_pins.rx>;

    static constexpr bool engines = Desk::NearTx::present;
    static_assert(engines == Desk::NearRx::present && engines == Desk::FarTx::present &&
                      engines == Desk::FarRx::present,
                  "the desk names all four DMA engines or none");
    static constexpr bool flow_pads = N::has.flow_control && Desk::near_cts.valid() && Desk::near_rts.valid();
    static constexpr bool clock_pad = Desk::near_ck.valid();
    static constexpr bool far_tx_loaded = requires { requires Desk::far_tx_loaded; };
    static constexpr const char* load_reason = "the far TX pad drives a part of this board, and a pull-up does not hold it high";

    /// A bit time for frames read one by one, one for a stream through a
    /// transport, and one for what is watched on a pad: in cycles.
    static constexpr uint32_t stepped = 512;
    static constexpr uint32_t streamed = 1024;
    static constexpr uint32_t watched = 4096;
    static constexpr uint32_t frame_limit = 40u * watched + us(200);
    static constexpr uint32_t near_bus = Tools::template bus_cycles<N>();
    static constexpr uint32_t far_bus = Tools::template bus_cycles<F>();

public:
    UsartV2Suite() = delete;

    static void letters() {
        auto& b = Desk::bench;
        b.letter('a', "the registers after a reset, and what each verb writes", registers);
        b.letter('b', "what is refused: a mode beside another, a value the block has not", refusals);
        b.letter('c', "the divisor, with sixteen samples and with eight, timed", rates);
        b.letter('d', "frames: every length, parity and stop, both ways", formats);
        b.letter('e', "the receiver's errors, each beside its character, and a break", receive_errors);
        b.letter('f', "one register each way: overrun, TXE and TC, and what clears them", one_register);
        b.letter('g', "silence: the idle line", silence);
        b.letter('h', "mute mode, out by an idle line and by an address", mute);
        b.letter('i', "LIN: the break and its detector", lin);
        b.letter('j', "RTS and CTS", flow_control);
        b.letter('k', "the synchronous master, its clock read on the pad", synchronous);
        b.letter('l', "IrDA: the encoder's pulses and the decoder", infrared);
        b.letter('m', "a smartcard: guard time, a NACK each way, its clock", smartcard);
        b.letter('n', "one wire: an instance that hears itself", single_wire);
        b.letter('o', "the interrupts, each by its own flag", interrupts);
        b.letter('p', "the transport: a stream both ways", stream_both_ways);
        b.letter('q', "the transport in its other shapes", shapes);
        b.letter('r', "the transport's losses: a consumer that stops, a late vector, bad frames", losses);
        b.letter('s', "the transport on the DMA engines", on_engines);
        b.letter('t', "a rate changed under the transport", rate_changes);
        b.letter('u', "release(): what it leaves behind", releases);
        b.letter('v', "a receive engine stopped by a transfer error", failed_engine);
    }

    // ---- what the vectors run ------------------------------------------------------

    static void near_isr() {
        near_entries_ = near_entries_ + 1u;
        near_body_();
    }
    static void far_isr() {
        far_entries_ = far_entries_ + 1u;
        far_body_();
    }
    static void dma_isr() {
        dma_entries_ = dma_entries_ + 1u;
        dma_body_();
    }

private:
    static void nothing() {}
    static inline void (*volatile near_body_)() = nothing;
    static inline void (*volatile far_body_)() = nothing;
    static inline void (*volatile dma_body_)() = nothing;
    static inline volatile uint32_t near_entries_ = 0;
    static inline volatile uint32_t far_entries_ = 0;
    static inline volatile uint32_t dma_entries_ = 0;
    static inline volatile bool near_edge_ = false;
    static inline volatile bool far_edge_ = false;

    static void verdict(const char* name, bool ok) { Desk::bench.verdict(name, ok); }
    static void verdict(const char* name, const char* more, bool ok) { Desk::bench.verdict(name, more, ok); }
    static bool nothing_more() { return true; }

    /// Both ends open on one line, each forgetting what the other's bring-up did
    /// to the wire.
    static bool open_both(const UsartV2Line& line) { return open_both(line, nothing_more, nothing_more); }
    template <typename Near, typename Far>
    static bool open_both(const UsartV2Line& line, Near near_more, Far far_more) {
        const bool a = Tools::template open<N, Desk::near_pins>(line, near_more);
        const bool b = Tools::template open<F, Desk::far_pins>(line, far_more);
        Tools::template quiet<N>(line.bit);
        Tools::template quiet<F>(line.bit);
        return a && b;
    }
    static void close_both() {
        Tools::template close<N, Desk::near_pins>();
        Tools::template close<F, Desk::far_pins>();
    }
    /// A word from one end to the other, with the flags it came with.
    template <typename From, typename To>
    static Got cross(uint16_t v, uint32_t limit = frame_limit) {
        return Tools::template put<From>(v, limit) ? Tools::template get<To>(limit) : Got{};
    }
    /// Every character of R's out, and told by the receiver at the other end.
    /// The two are not one instant - each end counts the bit on its own clock,
    /// and the manual says of RXNE and of TC only that they come with the end
    /// of the frame - so a look at the receiver waits a while after TC:
    /// `streamed` cycles, a bit or more at the letters' rates and a quarter of
    /// one at `watched`.
    template <typename R>
    static bool sent_all(uint32_t limit = 12u * frame_limit) {
        const bool sent = wait([] { return R::flag(Flag::tc); }, limit);
        pause(streamed);
        return sent;
    }

    // =============================================================================
    // a - the registers
    // =============================================================================

    /// The registers a driver configures, as they stand.
    struct Words {
        uint32_t cr1, cr2, cr3, brr, gtpr;
        bool operator==(const Words&) const = default;
    };
    static Words words() {
        auto& r = N::regs();
        const uint32_t cr1 = r.CR1, cr2 = r.CR2, cr3 = r.CR3, brr = r.BRR, gtpr = r.GTPR;
        return {cr1, cr2, cr3, brr, gtpr};
    }
    static void wrote(const char* what, const Words& expected) {
        const Words w = words();
        verdict(what, w == expected);
        if (!(w == expected)) {
            say("CR1 ", hex(w.cr1), " CR2 ", hex(w.cr2), " CR3 ", hex(w.cr3), " BRR ", hex(w.brr), " GTPR ", hex(w.gtpr));
        }
    }
    static void fresh() {
        N::bus_clock(true);
        N::reset();
    }

    static void registers() {
        fresh();
        constexpr Words reset{Cr1::reg.reset, Cr2::reg.reset, Cr3::reg.reset, Regs::Brr::reg.reset, Regs::Gtpr::reg.reset};
        wrote("after a reset pulse every control register holds its reset value", reset);
        // CTS may have been told of its pad's level.
        verdict("and the status says an empty transmitter and an empty receiver",
                (N::status() & ~Flag::cts) == Regs::Sr::reg.reset && N::tx_empty() && N::tx_complete() && !N::rx_ready());

        bool ok = N::configure({.bits = Bits::eight, .parity = UartParity::odd, .stop = UartStop::two}, 0x1234);
        Words w = reset;
        w.cr1 = Cr1::m | Cr1::pce | Cr1::ps;
        w.cr2 = Cr2::stop.of(2);
        w.brr = 0x1234;
        wrote("configure(): 8 bits, odd parity, 2 stop bits", w);
        ok = N::configure({.bits = Bits::seven, .parity = UartParity::even}, 0xFEDC) && ok;
        w.cr1 = Cr1::pce;
        w.cr2 = 0;
        w.brr = 0xFEDC;
        wrote("configure(): 7 bits, even parity, 1 stop bit, nothing left of the frame before", w);
        ok = N::configure({.bits = Bits::nine}, 0x0100) && ok;
        w.cr1 = Cr1::m;
        w.brr = 0x0100;
        wrote("configure(): 9 bits", w);

        ok = N::mute_mode({.wake = MuteWake::address_mark, .address = 0x0A}) && N::set_brr(0x0205) && N::brr() == 0x0205u && ok;
        N::transmitter(true);
        N::receiver(true);
        w.cr1 |= Cr1::wake | Cr1::te | Cr1::re;
        w.cr2 = Cr2::add.of(0x0A);
        w.brr = 0x0205;
        wrote("mute mode with its address, the divisor alone, TE and RE", w);
        ok = N::mute() && N::muted() && ok;
        w.cr1 |= Cr1::rwu;
        wrote("the receiver asleep", w);
        N::unmute();
        ok = !N::muted() && N::mute_mode({.address = 0x05}) && ok;
        N::transmitter(false);
        N::receiver(false);
        w.cr1 = Cr1::m;
        w.cr2 = Cr2::add.of(0x05);
        wrote("and awake, a second address over the first, TE and RE down", w);

        if constexpr (N::has.over8) {
            ok = N::oversampling8(true) && N::oversampling8() && ok;
            w.cr1 |= Cr1::over8;
            wrote("eight samples a bit", w);
            ok = N::oversampling8(false) && !N::oversampling8() && ok;
            w.cr1 = Cr1::m;
        }
        if constexpr (N::has.one_bit) {
            N::one_bit_sampling(true);
            w.cr3 |= Cr3::onebit;
            wrote("one sample a bit", w);
            N::one_bit_sampling(false);
            w.cr3 = 0;
        }
        if constexpr (N::has.flow_control) {
            ok = N::flow_control(true, false) && N::rts_enabled() && !N::cts_enabled() && ok;
            ok = N::flow_control(false, true) && !N::rts_enabled() && N::cts_enabled() && ok;
            ok = N::flow_control(true, true) && ok;
            w.cr3 = Cr3::rtse | Cr3::ctse;
            wrote("RTS and CTS", w);
            ok = N::flow_control(false, false) && ok;
            w.cr3 = 0;
        }
        wrote("each taken back leaves the others", w);

        fresh();
        ok = N::configure({}, 0x0100) && N::mute_mode({.address = 0x03}) && ok;
        w = reset;
        w.brr = 0x0100;
        ok = N::lin({.break_11bit = true, .break_interrupt = true}) && N::lin_enabled() && ok;
        w.cr2 = Cr2::add.of(3) | Cr2::linen | Cr2::lbdl | Cr2::lbdie;
        wrote("LIN", w);
        ok = N::lin({}) && ok;
        w.cr2 = Cr2::add.of(3) | Cr2::linen;
        wrote("LIN again, its two choices the other way", w);
        N::lin_off();
        w.cr2 = Cr2::add.of(3);
        verdict("and off", !N::lin_enabled() && N::regs().CR2 == w.cr2);
        if constexpr (N::has.synchronous) {
            ok = N::synchronous({.clock_idle_high = true, .capture_second_edge = true, .last_bit_clock = true}) &&
                 N::synchronous_enabled() && ok;
            w.cr2 |= Cr2::clken | Cr2::cpol | Cr2::cpha | Cr2::lbcl;
            wrote("the synchronous master", w);
            ok = N::synchronous({}) && ok;
            w.cr2 = Cr2::add.of(3) | Cr2::clken;
            wrote("again, its three choices the other way", w);
            ok = N::synchronous({.clock_idle_high = true, .capture_second_edge = true, .last_bit_clock = true}) &&
                 N::synchronous_off() && !N::synchronous_enabled() && ok;
            w.cr2 = Cr2::add.of(3);
            wrote("the clock off, nothing left of it", w);
        }
        ok = N::irda({.low_power = true, .prescaler = 0x9C}) && N::irda_enabled() && ok;
        w.cr3 = Cr3::iren | Cr3::irlp;
        w.gtpr = 0x9C;
        wrote("IrDA in low power", w);
        ok = N::irda({}) && ok;
        w.cr3 = Cr3::iren;
        w.gtpr = 1;
        wrote("and in its normal mode", w);
        N::irda_off();
        ok = !N::irda_enabled() && N::half_duplex(true) && N::half_duplex() && ok;
        w.cr3 = Cr3::hdsel;
        wrote("the single wire", w);
        ok = N::half_duplex(false) && !N::half_duplex() && ok;
        w.cr3 = 0;
        if constexpr (N::has.smartcard) {
            ok = N::smartcard({.nack = true, .guard_time = 0x21, .clock_prescaler = 19}) && N::smartcard_enabled() && ok;
            w.cr2 |= Cr2::stop.of(3) | Cr2::clken;
            w.cr3 = Cr3::scen | Cr3::nack;
            w.gtpr = Regs::Gtpr::gt.of(0x21) | 19u;
            wrote("the smartcard", w);
            ok = N::smartcard({.nack = false, .guard_time = 0x12, .clock_prescaler = 6}) && ok;
            w.cr3 = Cr3::scen;
            w.gtpr = Regs::Gtpr::gt.of(0x12) | 6u;
            wrote("again, nothing left of the first", w);
            N::smartcard_off();
            w.cr3 = 0;
            wrote("off, its stop bits and its clock kept", w);
            verdict("and it reads back", !N::smartcard_enabled());
        }
        if constexpr (N::has.half_stops) {
            ok = N::stop_bits(UartStop::half) && Cr2::stop.in(N::regs().CR2) == 1u && N::stop_bits(UartStop::one_and_half) &&
                 Cr2::stop.in(N::regs().CR2) == 3u && ok;
        }
        ok = N::stop_bits(UartStop::two) && Cr2::stop.in(N::regs().CR2) == 2u && N::stop_bits(UartStop::one) &&
             Cr2::stop.in(N::regs().CR2) == 0u && ok;

        fresh();
        N::interrupts(Cr1::idleie | Cr1::rxneie | Cr1::peie, true);
        w = reset;
        w.cr1 = Cr1::idleie | Cr1::rxneie | Cr1::peie;
        wrote("interrupt enables, more than one at once", w);
        N::interrupts(Cr1::rxneie, false);
        w.cr1 = Cr1::idleie | Cr1::peie;
        wrote("and one of them back", w);
        N::interrupts(Cr1::idleie | Cr1::peie, false);
        struct One {
            void (*set)(bool);
            uint32_t cr1, cr2, cr3;
        };
        constexpr One ones[] = {
            {N::rxne_interrupt, Cr1::rxneie, 0, 0}, {[](bool on) { N::txe_interrupt(on); }, Cr1::txeie, 0, 0},
            {N::tc_interrupt, Cr1::tcie, 0, 0},     {N::idle_interrupt, Cr1::idleie, 0, 0},
            {N::parity_interrupt, Cr1::peie, 0, 0}, {N::break_interrupt, 0, Cr2::lbdie, 0},
            {N::error_interrupt, 0, 0, Cr3::eie},   {N::dma_transmit, 0, 0, Cr3::dmat},
            {N::dma_receive, 0, 0, Cr3::dmar},
        };
        uint32_t right = 0;
        for (const One& one : ones) {
            one.set(true);
            Words x = reset;
            x.cr1 = one.cr1;
            x.cr2 = one.cr2;
            x.cr3 = one.cr3;
            right += words() == x;
            one.set(false);
            right += words() == reset;
        }
        if constexpr (N::has.flow_control) {
            N::cts_interrupt(true);
            right += N::regs().CR3 == Cr3::ctsie;
            N::cts_interrupt(false);
            right += N::regs().CR3 == 0u;
        } else {
            right += 2u;
        }
        N::txe_interrupt(true);
        right += N::txe_interrupt();
        N::txe_interrupt(false);
        right += !N::txe_interrupt();
        Desk::bench.equals("each enable and each DMA request, alone, on and off", right, 22u);
        verdict("no verb refused", ok);
        N::reset();
        N::bus_clock(false);
        verdict("the clock gate reads back", !N::bus_clock());
    }

    // =============================================================================
    // b - the refusals
    // =============================================================================

    static void refusals() {
        fresh();
        // The modes the manual keeps apart (25.4.8 to 25.4.12).
        bool kept = true;
        const auto apart = [&](const char* what, auto first, auto then) {
            N::reset();
            bool ok = N::configure({}, 0x0200) && first();
            const Words before = words();
            ok = ok && !then() && words() == before;
            kept = kept && ok;
            if (!ok) {
                say("not kept apart, or written: ", what);
            }
        };
        const auto lin = [] { return N::lin({}); };
        const auto wire = [] { return N::half_duplex(true); };
        const auto irda = [] { return N::irda({}); };
        const auto two_stops = [] { return N::stop_bits(UartStop::two); };
        apart("LIN on 9 bits", [] { return N::configure({.bits = Bits::nine}, 512); }, lin);
        apart("LIN on 2 stops", two_stops, lin);
        apart("LIN, one wire", wire, lin);
        apart("LIN, IrDA", irda, lin);
        apart("one wire, LIN", lin, wire);
        apart("one wire, IrDA", irda, wire);
        apart("IrDA, LIN", lin, irda);
        apart("IrDA, one wire", wire, irda);
        apart("IrDA on 2 stops", two_stops, irda);
        apart("2 stops, LIN", lin, two_stops);
        apart("2 stops, IrDA", irda, two_stops);
        apart("a frame of 2 stops, LIN", lin, [] { return N::configure({.stop = UartStop::two}, 512); });
        apart("a frame of 2 stops, IrDA", irda, [] { return N::configure({.stop = UartStop::two}, 512); });
        if constexpr (N::has.over8) {
            const auto eighths = [] { return N::oversampling8(true); };
            apart("LIN, eight samples", eighths, lin);
            apart("IrDA, eight samples", eighths, irda);
            apart("eight samples, LIN", lin, eighths);
            apart("eight samples, IrDA", irda, eighths);
            apart("a divisor with bit 3 under eight samples", eighths, [] { return N::set_brr(0x0208); });
            apart("the same in a frame", eighths, [] { return N::configure({}, 0x0208); });
            apart("eight samples with UE set", [] { N::enable(true); return true; }, eighths);
            apart("sixteen with UE set", [] { const bool ok = N::oversampling8(true); N::enable(true); return ok; },
                  [] { return N::oversampling8(false); });
            verdict("the divisor's bit 3 is any bit with sixteen samples", N::oversampling8() && [] {
                N::enable(false);
                return N::oversampling8(false) && N::set_brr(0x0208);
            }());
        }
        if constexpr (N::has.synchronous) {
            const auto clock = [] { return N::synchronous({}); };
            apart("LIN, the clock", clock, lin);
            apart("one wire, the clock", clock, wire);
            apart("IrDA, the clock", clock, irda);
            apart("the clock, LIN", lin, clock);
            apart("the clock, one wire", wire, clock);
            apart("the clock, IrDA", irda, clock);
            apart("the clock with TE set", [] { N::transmitter(true); return true; }, clock);
            apart("the clock with RE set", [] { N::receiver(true); return true; }, clock);
            apart("the clock taken away with TE set", [] { const bool ok = N::synchronous({}); N::transmitter(true); return ok; },
                  [] { return N::synchronous_off(); });
            apart("the clock taken away with RE set", [] { const bool ok = N::synchronous({}); N::receiver(true); return ok; },
                  [] { return N::synchronous_off(); });
        }
        if constexpr (N::has.smartcard) {
            const auto card = [] { return N::smartcard({}); };
            // With its stop bits and its clock taken away, only SCEN is left to say no.
            const auto bare = [] { return N::smartcard({}) && N::stop_bits(UartStop::one) && [] { N::regs().CR2 = 0; return true; }(); };
            apart("LIN, a smartcard", bare, lin);
            apart("one wire, a smartcard", bare, wire);
            apart("IrDA, a smartcard", bare, irda);
            apart("the clock, a smartcard", bare, [] { if constexpr (N::has.synchronous) { return N::synchronous({}); } else { return false; } });
            apart("a smartcard, LIN", lin, card);
            apart("a smartcard, one wire", wire, card);
            apart("a smartcard, IrDA", irda, card);
            if constexpr (N::has.over8) {
                apart("a smartcard, eight samples", [] { return N::oversampling8(true); }, card);
                apart("eight samples, a smartcard", card, [] { return N::oversampling8(true); });
            }
            apart("a smartcard's clock with no prescaler", nothing_more, [] { return N::smartcard({.clock_prescaler = 0}); });
            apart("or one past five bits", nothing_more, [] { return N::smartcard({.clock_prescaler = 32}); });
        }
        verdict("a mode beside one the manual keeps from it is refused in either order, and writes nothing", kept);

        kept = true;
        apart("7 bits without parity", nothing_more, [] { return N::configure({.bits = Bits::seven}, 512); });
        apart("9 bits with parity", nothing_more, [] { return N::configure({.bits = Bits::nine, .parity = UartParity::even}, 512); });
        apart("a USARTDIV below 1", nothing_more, [] { return N::set_brr(15) || N::configure({}, 15); });
        apart("an address past four bits", nothing_more, [] { return N::mute_mode({.address = 16}); });
        apart("IrDA with a prescaler of 0", nothing_more,
              [] { return N::irda({.prescaler = 0}) || N::irda({.low_power = true, .prescaler = 0}); });
        apart("IrDA's normal mode with one past 1", nothing_more, [] { return N::irda({.prescaler = 2}); });
        if constexpr (!N::has.half_stops) {
            apart("a half stop bit it has not", nothing_more,
                  [] { return N::stop_bits(UartStop::half) || N::configure({.stop = UartStop::one_and_half}, 512); });
        }
        verdict("a value the block does not have is refused, and writes nothing", kept);
        N::reset();
        N::bus_clock(false);

        // The arithmetic, on the manual's own examples (25.4.4) and at its edges.
        verdict("9600 baud from 8 MHz is 0x341 with sixteen samples and 0x681 with eight",
                usart_brr(8'000'000, 9600) == 0x341u && usart_v2_brr_over8(8'000'000, 9600) == 0x681u);
        verdict("921600 from 90 MHz is 6.125 and 12.25",
                usart_brr(90'000'000, 921'600) == 0x62u && usart_v2_brr_over8(90'000'000, 921'600) == 0xC2u);
        verdict("USARTDIV runs from 1 to 4095 and its fraction, and no further",
                usart_brr(16'000'000, 1'000'000) == 0x10u && !usart_brr(15'000'000, 1'000'000) &&
                    usart_brr(65'535'000, 1000) == 0xFFFFu && !usart_brr(65'536'000, 1000) &&
                    usart_v2_brr_over8(8'000'000, 1'000'000) == 0x10u && !usart_v2_brr_over8(7'000'000, 1'000'000) &&
                    usart_v2_brr_over8(32'767'000, 1000) == 0xFFF7u && !usart_v2_brr_over8(32'768'000, 1000) &&
                    !usart_brr(0, 9600) && !usart_brr(8'000'000, 0) && !usart_v2_brr_over8(0, 9600) &&
                    !usart_v2_brr_over8(8'000'000, 0));
        verdict("and what a divisor gives reads back",
                usart_actual_baud(90'000'000, 0x62) == 918'367u && usart_v2_actual_baud_over8(90'000'000, 0xC2) == 918'367u &&
                    usart_actual_baud(48'000'000, 0) == 0u && usart_v2_actual_baud_over8(48'000'000, 0) == 0u &&
                    usart_min_hz(9600) == 153'600u && usart_min_hz_over8(9600) == 76'800u);
    }

    // =============================================================================
    // c - the baud generator, timed
    // =============================================================================

    /// Eight frames end to end, from the start of the second to the end of the
    /// ninth: from TXE's rise, when a frame leaves DR for the shift register,
    /// to TC. The core feeds one character a frame, and a time in which it did
    /// not is no measure of the divisor: a character written less than a
    /// frame after the last look before its predecessor's start was in time.
    static bool eight_frames(const Format& f, uint16_t brr, bool over8, uint32_t frame, Lapse& t) {
        bool ok = Tools::template open<N, Desk::near_pins>({.format = f, .over8 = over8}, [brr] { return N::set_brr(brr); });
        pause(3u * frame);                   // the idle frame of the bring-up
        Instant second{}, end{};
        uint32_t from = Desk::cycles();
        for (uint32_t i = 0; i < 9u; ++i) {
            Instant at{from, Desk::cycles()};
            const bool seen = rise([] { return N::flag(Flag::txe); }, at, 3u * frame + us(50));
            if (i == 2u) {
                second = at;
                ok = ok && seen;
            }
            const uint32_t before = Desk::cycles();
            N::write_data(static_cast<uint8_t>(i * 37u));
            ok = ok && (i < 2u || Desk::cycles() - (seen ? at.before : from) < frame);
            from = before;
        }
        ok = rise([] { return N::flag(Flag::tc); }, end, 12u * frame + us(50)) && ok;
        Tools::template close<N, Desk::near_pins>();
        t = lapse(second, end);
        return ok;
    }

    static void rates() {
        struct Rate {
            const char* name;
            uint16_t brr;
            bool over8;
            uint32_t ticks;        ///< a bit, in periods of the bus clock
            uint32_t bits = 10;
            Format format{};
        };
        constexpr Rate table[] = {
            {"USARTDIV 1, the smallest", 0x0010, false, 16},
            {"USARTDIV 13", 0x00D0, false, 208},
            {"USARTDIV 52.0625", 0x0341, false, 833},
            {"USARTDIV 576.0625", 0x2401, false, 9217},
            {"eight samples, USARTDIV 1", 0x0010, true, 8},
            {"eight samples, USARTDIV 104.125", 0x0681, true, 833},
            {"eight samples, USARTDIV 256.875", 0x1007, true, 2055},
            {"two stop bits", 0x0341, false, 833, 11, {.stop = UartStop::two}},
            {"a word of nine", 0x0341, false, 833, 11, {.bits = Bits::nine}},
            {"eight bits, parity and two stop bits", 0x0341, false, 833, 12,
             {.parity = UartParity::even, .stop = UartStop::two}},
        };
        uint32_t judged = 0;
        for (const Rate& r : table) {
            if (r.over8 && !N::has.over8) {
                continue;
            }
            const uint32_t frame = r.bits * r.ticks * near_bus;
            Lapse t;
            if (!eight_frames(r.format, r.brr, r.over8, frame, t)) {
                say(r.name, ": this core does not feed the wire");
                continue;
            }
            timed(r.name, t, 8u * frame - Tools::template grain<N>(), 8u * frame + Tools::template grain<N>());
            ++judged;
        }
        // Those of 833 and of 9217 periods a bit: frames of more than 8000 cycles.
        Desk::bench.at_least("rates slow enough for this core", judged, 5u);
        fresh();
        (void)N::set_brr(0x0341);
        const bool sixteen = N::actual_baud(8'000'000) == 8'000'000u / 833u;
        bool eighths = true;
        if constexpr (N::has.over8) {
            eighths = N::oversampling8(true) && N::set_brr(0x0681) && N::actual_baud(8'000'000) == 8'000'000u / 833u;
        }
        verdict("the rate the register gives, as it is laid out", sixteen && eighths);
        N::reset();
        N::bus_clock(false);
    }

    // =============================================================================
    // d - the frames
    // =============================================================================

    /// The word on the wire, the parity bit included.
    static constexpr uint32_t word_bits(const Format& f) { return (usart_cr1_format(f) & Cr1::m) != 0u ? 9u : 8u; }
    /// What DR shows for a word written: the parity in the top bit (25.6.2).
    static constexpr uint16_t received(uint16_t v, const Format& f) {
        const uint32_t bits = word_bits(f);
        if (f.parity == UartParity::none) {
            return static_cast<uint16_t>(v & ((1u << bits) - 1u));
        }
        const uint32_t data = v & ((1u << (bits - 1u)) - 1u);
        const bool odd = (std::popcount(data) & 1) != 0;
        return static_cast<uint16_t>(data | (odd != (f.parity == UartParity::odd) ? 1u << (bits - 1u) : 0u));
    }
    /// Twelve words from one end to the other, one at a time. The first two are
    /// all zeros and all ones.
    static uint16_t sample(uint32_t i) {
        return i == 0u ? uint16_t{0} : i == 1u ? uint16_t{0x1FF} : static_cast<uint16_t>(word(i) & 0x1FFu);
    }
    template <typename From, typename To>
    static uint32_t crossed(const Format& f) {
        uint32_t right = 0;
        for (uint32_t i = 0; i < 12u; ++i) {
            const uint16_t v = sample(i);
            const Got g = cross<From, To>(v);
            if (g == Got{received(v, f), 0u, true}) {
                ++right;
            } else {
                say("sent ", hex(v), ", got ", hex(g.word), " flags ", hex(g.flags), g.came ? "" : ", nothing came");
            }
        }
        return right;
    }

    static void formats() {
        for (const Bits bits : {Bits::eight, Bits::nine, Bits::seven}) {
            for (const UartParity parity : {UartParity::none, UartParity::even, UartParity::odd}) {
                for (const UartStop stop : {UartStop::one, UartStop::two}) {
                    const Format f{bits, parity, stop};
                    if (!N::accepts(f) || !F::accepts(f)) {
                        continue;
                    }
                    const bool ok = open_both({.format = f, .bit = stepped});
                    const uint32_t there = crossed<N, F>(f);
                    const uint32_t back = crossed<F, N>(f);
                    const bool whole = ok && there == 12u && back == 12u;
                    verdict(whole ? "frames whole both ways" : "frames NOT whole", whole);
                    say(static_cast<uint32_t>(bits), " bits, parity ", static_cast<uint32_t>(parity), ", stop code ",
                        static_cast<uint32_t>(stop));
                    close_both();
                }
            }
        }
        // Both directions at once.
        bool ok = open_both({.bit = stepped});
        uint32_t right = 0;
        for (uint32_t i = 0; i < 8u; ++i) {
            (void)Tools::template put<N>(byte(i), frame_limit);
            (void)Tools::template put<F>(byte(100u + i), frame_limit);
            right += Tools::template get<F>(frame_limit) == Got{byte(i), 0u, true};
            right += Tools::template get<N>(frame_limit) == Got{byte(100u + i), 0u, true};
        }
        verdict("eight frames each way, two on the wires at once", ok && right == 16u);
        close_both();

        if constexpr (N::has.over8 && F::has.over8 && N::has.one_bit) {
            ok = open_both({.bit = stepped, .over8 = true}, [] { N::one_bit_sampling(true); return true; }, nothing_more);
            verdict("eight samples a bit, one end with one of them alone", ok && crossed<N, F>({}) == 12u && crossed<F, N>({}) == 12u);
            close_both();
            ok = Tools::template open<N, Desk::near_pins>({.bit = stepped}, [] { N::one_bit_sampling(true); return true; });
            ok = Tools::template open<F, Desk::far_pins>({.bit = stepped, .over8 = true}) && ok;
            Tools::template quiet<N>(stepped);
            Tools::template quiet<F>(stepped);
            verdict("sixteen at one end and eight at the other are one rate",
                    ok && crossed<N, F>({}) == 12u && crossed<F, N>({}) == 12u);
            close_both();
        }
    }

    // =============================================================================
    // e - the receiver's errors
    // =============================================================================

    /// The far end sends nine bits without parity, whose last one is, for a near
    /// end of eight, the stop bit, and for one of eight and a parity, the parity.
    static constexpr Format nine_bits{.bits = Bits::nine};
    static constexpr Format even_parity{.parity = UartParity::even};
    static uint16_t with_parity(uint8_t v, bool good) {
        return static_cast<uint16_t>(v | (((std::popcount(v) & 1) != 0) == good ? 0x100u : 0u));
    }
    static uint16_t with_stop(uint8_t v, bool good) { return static_cast<uint16_t>(v | (good ? 0x100u : 0u)); }

    template <typename More>
    static bool open_unlike(const Format& near, uint32_t bit, More more) {
        bool ok = Tools::template open<N, Desk::near_pins>({.format = near, .bit = bit}, more);
        ok = Tools::template open<F, Desk::far_pins>({.format = nine_bits, .bit = bit}) && ok;
        Tools::template quiet<N>(bit);
        Tools::template quiet<F>(bit);
        return ok;
    }

    static void receive_errors() {
        constexpr uint8_t bad = 0b0011'0100;   // which of eight frames are spoiled
        for (const bool framing : {false, true}) {
            const bool ok = open_unlike(framing ? Format{} : even_parity, stepped, nothing_more);
            uint32_t right = 0;
            for (uint32_t i = 0; i < 8u; ++i) {
                const bool good = ((bad >> i) & 1u) == 0u;
                const uint16_t sent = framing ? with_stop(byte(i), good) : with_parity(byte(i), good);
                const Got g = cross<F, N>(sent);
                right += g == Got{framing ? uint16_t{byte(i)} : sent, good ? 0u : framing ? Flag::fe : Flag::pe, true};
                right += (N::status() & (errors | Flag::rxne)) == 0u;
            }
            verdict(framing ? "a stop bit at zero is FE" : "a wrong parity is PE",
                    ", beside its character, and gone with the read of SR and of DR", ok && right == 16u);
            close_both();
        }

        const bool ok = open_both({.bit = stepped});
        F::send_break();
        // No sentence says SBK reads back at the first look: a bit's time.
        const bool standing = wait([] { return F::break_pending(); }, stepped);
        const Got g = Tools::template get<N>(frame_limit);
        verdict("a break is a character of zeros with FE", ok && standing && g == Got{0, Flag::fe, true});
        verdict("the block takes the request back when it is over", wait([] { return !F::break_pending(); }, 8u * stepped + us(20)));
        verdict("and the frame after it is whole", cross<F, N>(0x69) == Got{0x69, 0u, true});
        // Asked for with a character on its way and one behind it, the break goes
        // after the first (25.4.2).
        (void)Tools::template put<F>(0x11, frame_limit);
        (void)Tools::template put<F>(0x22, frame_limit);
        F::send_break();
        Got came[3];
        for (Got& c : came) {
            c = Tools::template get<N>(frame_limit);
        }
        verdict("a break asked for under a character comes after it and before the next",
                came[0] == Got{0x11, 0u, true} && came[1] == Got{0, Flag::fe, true} && came[2] == Got{0x22, 0u, true});
        close_both();
    }

    // =============================================================================
    // f - one register each way
    // =============================================================================

    static void one_register() {
        const auto two_more = [](uint32_t salt) {
            for (uint32_t i = 0; i < 3u; ++i) {
                (void)Tools::template put<F>(byte(salt + i), frame_limit);
            }
            (void)sent_all<F>();
        };
        bool ok = open_both({.bit = stepped});
        two_more(0);
        // DR read with no read of SR before it: ORE is not cleared by that
        // (25.6.1), and the character is the one that was there first.
        const uint16_t first = N::read_word();
        const uint32_t left = N::status() & (Flag::rxne | errors);
        verdict("three characters and nobody reads: the first is kept, ORE told", ok && first == byte(0) && left == Flag::ore);
        N::clear_by_read();
        verdict("ORE stands until SR is read and then DR", (N::status() & (Flag::rxne | errors)) == 0u);
        verdict("the next one is whole", cross<F, N>(0x3C) == Got{0x3C, 0u, true});
        two_more(10);
        const uint32_t both = N::status() & (Flag::rxne | errors);
        const uint16_t kept = N::read_word();
        verdict("read in their order, both go at once",
                both == (Flag::rxne | Flag::ore) && kept == byte(10) && (N::status() & (Flag::rxne | errors)) == 0u);
        // RXNE by a written 0, which reads no character.
        (void)Tools::template put<F>(0x5A, frame_limit);
        (void)sent_all<F>();
        const bool there = N::rx_ready();
        N::clear_flags(Flag::rxne);
        const bool dropped = there && !N::rx_ready();
        verdict("RXNE written 0 makes room for the next character", dropped && cross<F, N>(0xA7) == Got{0xA7, 0u, true});
        close_both();

        // The transmitter, at a rate a slow core can follow.
        ok = open_both({.bit = watched});
        const bool rests = N::tx_empty() && N::tx_complete();
        (void)Tools::template put<N>(0x0F, frame_limit);
        const bool moved = wait([] { return N::tx_empty(); }, watched) && !N::tx_complete();
        N::write_data(0x33);
        const bool waits = !N::tx_empty() && !N::tx_complete();
        const bool a = Tools::template get<F>(frame_limit) == Got{0x0F, 0u, true};
        const bool goes = wait([] { return N::tx_empty(); }, 2u * watched) && !N::tx_complete();
        const bool b = Tools::template get<F>(frame_limit) == Got{0x33, 0u, true};
        const bool over = sent_all<N>() && N::tx_empty();
        verdict("TXE falls while a character waits, TC until the last is out", ok && rests && moved && waits && a && goes && b && over);
        N::clear_flags(Flag::tc);
        const bool cleared = !N::tx_complete() && N::tx_empty();
        (void)Tools::template put<N>(0x55, frame_limit);
        verdict("TC goes by a written 0 and comes back with the next character",
                cleared && Tools::template get<F>(frame_limit) == Got{0x55, 0u, true} && sent_all<N>());
        close_both();

        // A TC that rose after the last read of SR, and then a write of DR: the
        // manual does not say whether it goes (25.6.1). Told, not judged.
        ok = Tools::template open<N, Desk::near_pins>({.bit = watched});
        N::clear_flags(Flag::tc);
        N::write_data(0x55);
        const bool down = !N::tx_complete();     // the read, before that character is out
        pause(24u * watched);                    // the enable's idle frame, the character, and three bits
        N::write_data(0x55);
        if (const bool stands = N::tx_complete(); ok && down) {
            say("a TC that rose behind the last read of SR ", stands ? "outlives" : "goes with", " a write of DR");
        }
        pause(12u * watched);                    // TC may have told the frame before: the time says that this one is out
        Tools::template close<N, Desk::near_pins>();
    }

    // =============================================================================
    // g - silence
    // =============================================================================

    static void silence() {
        // From RXNE, at the stop bit's end, to IDLE: a whole frame of ones
        // (25.4.2, "an entire frame of ones followed by the start bit of the next
        // frame"), ten bits here. RXNE and IDLE each fall within the samples of a
        // bit, half a bit either way of its end; so nine to eleven.
        constexpr uint32_t bit = watched;
        for (const bool eighths : {false, true}) {
            if (eighths && !(N::has.over8 && F::has.over8)) {
                continue;
            }
            const bool ok = open_both({.bit = bit, .over8 = eighths});
            const bool before = !N::flag(Flag::idle);
            (void)Tools::template put<F>(0x55, frame_limit);
            Instant in{}, idle{};
            const bool seen = Tools::template rise<N>(Flag::rxne, in, frame_limit) && Tools::template rise<N>(Flag::idle, idle, frame_limit);
            verdict(eighths ? "eight samples: " : "", "a character, then the idle line", ok && before && seen);
            if (seen) {
                timed("IDLE after one idle frame", lapse(in, idle), 9u * bit, 11u * bit);
            }
            N::clear_by_read();
            const bool cleared = !N::flag(Flag::idle);
            pause(40u * bit);
            verdict("cleared, it does not come twice for one silence", cleared && !N::flag(Flag::idle));
            const bool again = cross<F, N>(0x0A) == Got{0x0A, 0u, true};
            verdict("another character, another idle line", again && wait([] { return N::flag(Flag::idle); }, frame_limit));
            close_both();
        }
        // Eight characters one behind another: no silence inside.
        const bool ok = open_both({.bit = stepped});
        uint32_t seen = 0;
        bool tight = true;
        (void)Tools::template put<F>(byte(0), frame_limit);
        for (uint32_t i = 1; i <= 8u; ++i) {
            if (i < 8u) {
                (void)Tools::template put<F>(byte(i), frame_limit);
                tight = tight && !F::flag(Flag::tc);
            }
            (void)wait([] { return N::rx_ready(); }, frame_limit);
            seen |= i < 8u ? N::status() : 0u;
            (void)N::read_word();
        }
        if (tight) {
            verdict("no idle line inside a burst", ok && (seen & Flag::idle) == 0u);
        } else {
            say("this core does not feed the wire: no burst to judge");
        }
        verdict("one at its end", wait([] { return N::flag(Flag::idle); }, frame_limit));
        close_both();
    }

    // =============================================================================
    // h - mute mode
    // =============================================================================

    static void mute() {
        bool ok = open_both({.bit = stepped}, [] { return N::mute_mode({.wake = MuteWake::idle_line}); }, nothing_more);
        // "The USART must first receive a data byte" (25.6.4, RWU's first note), and
        // the request comes with a frame on its way: an idle line would end it.
        ok = cross<F, N>(0x81) == Got{0x81, 0u, true} && ok;
        pause(20u * stepped);
        N::clear_by_read();                  // that silence's IDLE
        (void)Tools::template put<F>(0x00, frame_limit);
        ok = wait([] { return !NearRxPad::read(); }, frame_limit) && ok;
        const bool asked = N::mute() && N::muted();
        (void)sent_all<F>();
        verdict("asleep under a frame, which is not told", ok && asked && !N::flag(Flag::rxne));
        const bool woke = wait([] { return !N::muted(); }, 40u * stepped + us(20));
        verdict("an idle frame ends it, and IDLE stays down", woke && !N::flag(Flag::idle));
        verdict("the next character is received", cross<F, N>(0x42) == Got{0x42, 0u, true});
        // A character that waits bars RWU under the address mark alone (25.6.4,
        // RWU's second note).
        (void)Tools::template put<F>(0x43, frame_limit);
        const bool waits = wait([] { return N::rx_ready(); }, frame_limit);
        (void)Tools::template put<F>(0x00, frame_limit);
        ok = wait([] { return !NearRxPad::read(); }, frame_limit) && waits;
        const bool over_one = N::mute() && N::muted();
        (void)sent_all<F>();
        const bool alone = !N::flag(Flag::ore) && N::read_word() == 0x43u;
        verdict("asleep over a character that waits, which is kept", ok && over_one && alone && !N::rx_ready());
        close_both();

        struct Marked {
            Format format;
            uint16_t mark;               ///< the word's top data bit
            const char* name;
        };
        for (const Marked& m : {Marked{{}, 0x80, "8 bits"}, Marked{{.bits = Bits::nine}, 0x100, "9 bits"},
                                Marked{{.parity = UartParity::even}, 0x80, "8 bits and a parity"}}) {
            ok = open_both({.format = m.format, .bit = stepped}, [] {
                return N::mute_mode({.wake = MuteWake::address_mark, .address = 0x05});
            }, nothing_more);
            const auto heard = [&m](uint16_t v) {
                (void)Tools::template put<F>(v, frame_limit);
                (void)sent_all<F>();
                return N::rx_ready() && N::read_word() == received(v, m.format);
            };
            const uint16_t mine = static_cast<uint16_t>(m.mark | 0x05u), other = static_cast<uint16_t>(m.mark | 0x06u);
            const bool open_ear = heard(0x11);
            const bool deaf = N::mute() && !heard(0x05) && !heard(other) && N::muted();
            const bool called = heard(mine) && !N::muted() && heard(0x22);
            const bool dismissed = !heard(other) && N::muted() && !heard(0x33);
            verdict(m.name, ": heard when called, deaf when another is", ok && open_ear && deaf && called && dismissed);
            verdict(m.name, ": the address has four bits", heard(static_cast<uint16_t>(mine | 0x40u)));
            (void)Tools::template put<F>(0x44, frame_limit);
            (void)sent_all<F>();
            const bool refused = N::rx_ready() && !N::mute() && !N::muted();
            verdict("not put to sleep over a character that waits", refused && N::read_word() == received(0x44, m.format) && N::mute());
            N::unmute();
            verdict("and awake by the program's word", heard(0x37));
            close_both();
        }
    }

    // =============================================================================
    // i - LIN
    // =============================================================================

    static void lin() {
        constexpr uint32_t bit = watched;
        constexpr Format ten{}, eleven{.bits = Bits::nine};
        for (const bool long_break : {false, true}) {
            const auto near = [long_break] { return N::lin({.break_11bit = long_break}); };
            // Thirteen zeros from an end that speaks LIN (25.4.8).
            bool ok = open_both({.bit = bit}, near, [] { return F::lin({}); });
            F::send_break();
            const bool broke = wait([] { return N::flag(Flag::lbd); }, frame_limit);
            const Got g = Tools::template get<N>(frame_limit);
            verdict(long_break ? "eleven bits asked for: " : "ten bits asked for: ", "a LIN break is told, and FE beside it",
                    ok && broke && N::flag(Flag::lbd) && g == Got{0, Flag::fe, true});
            N::clear_flags(Flag::lbd);
            verdict("its flag goes by a written 0", !N::flag(Flag::lbd));
            // 0x00 is a start bit and eight zeros: nine, one short of the detector's.
            verdict("the characters after the break are whole, and are none",
                    cross<F, N>(0x55) == Got{0x55, 0u, true} && cross<F, N>(0x00) == Got{0x00, 0u, true} && !N::flag(Flag::lbd));
            close_both();
            // Ten zeros and eleven: the breaks of an end that does not, with a word
            // of 8 bits and of 9 (25.4.2).
            for (const Format& f : {ten, eleven}) {
                ok = Tools::template open<N, Desk::near_pins>({.bit = bit}, near);
                ok = Tools::template open<F, Desk::far_pins>({.format = f, .bit = bit}) && ok;
                Tools::template quiet<N>(bit);
                Tools::template quiet<F>(bit);
                F::send_break();
                (void)wait([] { return N::flag(Flag::rxne); }, frame_limit);
                pause(6u * bit);
                const bool told = N::flag(Flag::lbd);
                const bool expected = !long_break || f.bits == Bits::nine;
                verdict(f.bits == Bits::nine ? "eleven zeros are a break" : "ten zeros are one", expected ? ": yes" : ": no",
                        ok && told == expected);
                close_both();
            }
        }
        // The break's own length, on the wire.
        struct Length {
            const char* name;
            bool speaks_lin;
            Format format;
            uint32_t bits;
        };
        for (const Length& l : {Length{"a LIN break lasts 13 bits", true, {}, 13}, Length{"a break without it 10", false, ten, 10},
                                Length{"and 11 with a word of nine", false, eleven, 11}}) {
            const bool ok = open_both({.format = l.format, .bit = bit}, nothing_more, [&l] { return !l.speaks_lin || F::lin({}); });
            Instant down{}, up{};
            const bool seen = brings([] { F::send_break(); }, [] { return !FarTxPad::read(); }, down, frame_limit) &&
                              rise([] { return FarTxPad::read(); }, up, frame_limit);
            verdict("the break is seen on the pad", ok && seen);
            if (seen) {
                timed(l.name, lapse(down, up), l.bits * bit - Tools::template grain<F>(), l.bits * bit + Tools::template grain<F>());
            }
            pause(4u * bit);                 // its stop bit
            if (l.bits == 11u) {
                say("LBD with LINEN clear, after eleven zeros: ", N::flag(Flag::lbd) ? "set" : "clear");
            }
            close_both();
        }
    }

    // =============================================================================
    // j - flow control
    // =============================================================================

    static void flow_control() {
        if constexpr (!N::has.flow_control) {
            Desk::bench.skip("the near instance has no RTS and no CTS");
        } else if constexpr (!flow_pads) {
            Desk::bench.skip("no pads for RTS and CTS");
        } else {
            using Cts = typename C::template Pad<Desk::near_cts>;
            using Rts = typename C::template Pad<Desk::near_rts>;
            // Its own RTS on its own CTS: its transmitter waits while its receiver
            // is full. RTS goes to its pad once the receiver runs (ES0298 2.13.9).
            const bool ok = open_both({.bit = stepped}, [] { return N::flow_control(true, true); }, nothing_more);
            Cts::function(Desk::near_cts.function, {.pull = C::PinPull::up});
            Rts::function(Desk::near_rts.function);
            settle();
            const bool ready = !Rts::read();
            const bool goes = cross<N, F>(0x31) == Got{0x31, 0u, true};
            N::clear_flags(Flag::cts);
            const bool still = !N::flag(Flag::cts);
            (void)Tools::template put<F>(0x32, frame_limit);
            (void)sent_all<F>();
            const bool full = Rts::read() && N::flag(Flag::cts);
            verdict("RTS is low while there is room and high when there is none, and CTS tells its move", ok && ready && goes && still && full);
            // "the transmitter does not check the nCTS input state to send a break"
            // (25.4.14).
            N::send_break();
            verdict("a break goes out all the same", Tools::template get<F>(frame_limit) == Got{0, Flag::fe, true});
            pause(4u * stepped);
            (void)Tools::template put<N>(0x33, frame_limit);
            pause(30u * stepped);
            const bool held = !F::rx_ready() && !N::tx_empty() && !N::tx_complete();
            const bool read = Tools::template get<N>(us(5)) == Got{0x32, 0u, true};
            const bool freed = Tools::template get<F>(frame_limit) == Got{0x33, 0u, true};
            verdict("a character waits for it, and goes when the receiver is read", held && read && freed);
            // The pads before UE goes, RTS first: with the receiver off it would say "ready".
            (void)sent_all<N>();
            Rts::release();
            Cts::release();
            close_both();
        }
    }

    // =============================================================================
    // k - the synchronous master
    // =============================================================================

    static void synchronous() {
        if constexpr (!N::has.synchronous) {
            Desk::bench.skip("the near instance has no synchronous mode");
        } else if constexpr (!clock_pad) {
            Desk::bench.skip("no CK pad to read");
        } else {
            using Ck = typename C::template Pad<Desk::near_ck>;
            constexpr uint32_t bit = watched;
            const auto open = [](const UsartV2SyncConfig& c) {
                const bool ok = Tools::template open<N, Desk::near_pins>({.bit = bit}, [&c] { return N::synchronous(c); });
                Ck::function(Desk::near_ck.function, {.speed = Desk::speed});
                return ok;
            };
            for (uint8_t shape = 0; shape < 8u; ++shape) {
                const UsartV2SyncConfig c{.clock_idle_high = (shape & 1u) != 0u, .capture_second_edge = (shape & 2u) != 0u,
                                          .last_bit_clock = (shape & 4u) != 0u};
                bool ok = open(c);
                ok = Tools::template open<F, Desk::far_pins>({.bit = bit}) && ok;
                Tools::template quiet<F>(bit);
                Tools::template quiet<N>(bit);
                const bool rests = Ck::read() == c.clock_idle_high;
                // The word read by hand on its clock: the data at each capture edge,
                // the first or the second of a pulse.
                ok = Tools::template put<N>(0xA6, frame_limit) && ok;
                uint32_t edges = 0, read = 0, captured = 0;
                bool level = c.clock_idle_high;
                (void)wait([&] {
                    const bool now = Ck::read();
                    if (now != level) {
                        level = now;
                        if ((edges & 1u) == (c.capture_second_edge ? 1u : 0u)) {
                            read |= (NearTxPad::read() ? 1u : 0u) << captured;
                            ++captured;
                        }
                        ++edges;
                    }
                    return N::flag(Flag::tc);
                }, 14u * bit);
                const uint32_t pulses = c.last_bit_clock ? 8u : 7u;
                const uint32_t mask = (1u << pulses) - 1u;
                const bool there = Tools::template get<F>(frame_limit) == Got{0xA6, 0u, true};
                const bool right = rests && Ck::read() == c.clock_idle_high && edges == 2u * pulses && captured == pulses &&
                                   (read & mask) == (0xA6u & mask);
                verdict(c.last_bit_clock ? "eight pulses" : "seven pulses",
                        c.clock_idle_high ? (c.capture_second_edge ? ", CPOL 1, CPHA 1" : ", CPOL 1, CPHA 0")
                                          : (c.capture_second_edge ? ", CPOL 0, CPHA 1" : ", CPOL 0, CPHA 0"),
                        ok && right && there);
                if (!right) {
                    say(edges, " edges, ", hex(read), " read of 0xA6");
                }
                Ck::release();
                close_both();
            }
            // What it receives while it sends is the level of its RX pad, held here
            // by the far end's TX pad as a plain output.
            FarTxPad::output(true);
            bool ok = open({.last_bit_clock = true});
            Tools::template quiet<N>(bit);
            ok = Tools::template put<N>(0x00, frame_limit) && ok;
            const Got ones = Tools::template get<N>(frame_limit);
            (void)sent_all<N>();
            FarTxPad::clear();
            ok = Tools::template put<N>(0xFF, frame_limit) && sent_all<N>() && ok;
            const Got zeros = Tools::template get<N>(frame_limit);
            verdict("a word comes in for each that goes out, with no start bit",
                    ok && ones.word == 0xFFu && zeros.word == 0u && ones.came && zeros.came);
            pause(30u * bit);
            verdict("and none comes by itself", !N::rx_ready());
            Ck::release();
            Tools::template close<N, Desk::near_pins>();
            FarTxPad::release();
        }
    }

    // =============================================================================
    // l - IrDA
    // =============================================================================

    /// A character for the near end's decoder, a low pulse for the start bit and
    /// one for each zero (25.4.12). Each pulse is the start bit of a 0xFF from
    /// the far end, a plain UART whose frame is far shorter than a bit of the
    /// near one's: its width is a divisor's and not the core's.
    static void pulses(uint8_t v, uint32_t bit) {
        const uint32_t t0 = Desk::cycles();
        for (uint32_t i = 0; i < 10u; ++i) {
            if (i == 0u || (i <= 8u && ((v >> (i - 1u)) & 1u) == 0u)) {
                (void)Tools::template put<F>(0xFF, bit);
            }
            until(t0, (i + 1u) * bit);
        }
    }

    static void infrared() {
        // The encoder rests low and pulses high, the decoder rests high and takes
        // low pulses, and this block inverts neither line: so each is judged by
        // itself, and no wire joins the two.
        constexpr uint32_t bit = watched;
        constexpr uint32_t frame = 10u * bit;
        for (const bool low : {false, true}) {
            // A pulse is 3/16 of a bit, or three PSC periods in low power: 768 and
            // 720 cycles.
            const UsartV2IrdaConfig c{.low_power = low, .prescaler = low ? static_cast<uint8_t>(240u / near_bus) : uint8_t{1}};
            const uint32_t pulse = low ? 720u : 3u * bit / 16u;
            bool ok = Tools::template open<N, Desk::near_pins>({.bit = bit}, [&c] { return N::irda(c); });
            Tools::template quiet<N>(bit);
            verdict(low ? "low power: " : "", "the encoder rests low", ok && !NearTxPad::read());
            Instant up{}, down{};
            const bool seen = Tools::template put<N>(0xFF, frame_limit) &&
                              rise([] { return NearTxPad::read(); }, up, bit) && rise([] { return !NearTxPad::read(); }, down, bit);
            if (seen) {
                timed(low ? "a pulse of three PSC periods" : "a pulse of 3/16 of a bit", lapse(up, down),
                      pulse - Tools::template grain<N>(), pulse + Tools::template grain<N>());
            } else {
                say("the pulse came before this core's first look");
            }
            (void)sent_all<N>();
            // Each zero is a pulse in the middle of its bit, from the start bit's:
            // the character read off the pad.
            uint32_t right = 0;
            for (const uint8_t v : {uint8_t{0x00}, uint8_t{0xA6}, uint8_t{0x31}}) {
                (void)Tools::template put<N>(v, frame_limit);
                uint32_t zeros = 0, count = 0, first = 0;
                bool level = false;
                (void)wait([&] {
                    const bool now = NearTxPad::read();
                    if (now && !level) {
                        const uint32_t at = Desk::cycles();
                        first = count == 0u ? at : first;
                        zeros |= 1u << ((at - first + bit / 2u) / bit);
                        ++count;
                    }
                    level = now;
                    return N::tx_complete();
                }, 2u * frame);
                right += zeros == ((static_cast<uint32_t>(static_cast<uint8_t>(~v)) << 1) | 1u);
            }
            verdict("a zero is a pulse and a one is none", right == 3u);
            Tools::template close<N, Desk::near_pins>();
        }

        // The decoder. Its glitch filter takes a pulse longer than two PSC periods
        // and drops one shorter than one; the far end's pulse is `lasting`.
        constexpr uint32_t lasting = 160;
        const auto hears = [](uint32_t period) {
            bool ok = Tools::template open<N, Desk::near_pins>({.bit = bit}, [period] {
                return N::irda({.low_power = true, .prescaler = static_cast<uint8_t>(period / near_bus)});
            });
            ok = Tools::template open<F, Desk::far_pins>({.bit = lasting}) && ok;
            F::receiver(false);              // on the encoder's low rest it would hear breaks
            Tools::template quiet<N>(bit);
            return ok;
        };
        const auto none_left = [] {
            Tools::template close<N, Desk::near_pins>();
            F::clear_by_read();
            Tools::template close<F, Desk::far_pins>();
        };
        bool ok = hears(64);
        uint32_t right = 0;
        for (const uint8_t v : {uint8_t{0x00}, uint8_t{0xFF}, uint8_t{0xA6}, uint8_t{0x31}}) {
            pulses(v, bit);
            right += Tools::template get<N>(frame) == Got{v, 0u, true};
            pause(2u * bit);
        }
        verdict("pulses of two and a half PSC periods are characters", ok && right == 4u);
        none_left();
        ok = hears(240);
        pulses(0x00, bit);
        pause(12u * bit);
        verdict("pulses of two thirds of one are not heard", ok && !N::rx_ready());
        none_left();
        // The normal mode, whose prescaler is 1.
        ok = Tools::template open<N, Desk::near_pins>({.bit = bit}, [] { return N::irda({}); });
        ok = Tools::template open<F, Desk::far_pins>({.bit = lasting}) && ok;
        F::receiver(false);
        Tools::template quiet<N>(bit);
        pulses(0x5C, bit);
        verdict("the normal mode's decoder", ok && Tools::template get<N>(frame) == Got{0x5C, 0u, true});
        none_left();
    }

    // =============================================================================
    // m - a smartcard
    // =============================================================================

    /// The reader's one wire is the near TX pad, whose other end is the far RX
    /// pad: a plain receiver listens to it there, and the program's own hand on
    /// that pad, an open drain, is the card.
    static void smartcard() {
        if constexpr (!N::has.smartcard) {
            Desk::bench.skip("the near instance has no smartcard mode");
        } else {
            constexpr uint32_t bit = watched;
            constexpr UsartV2Line reader{.format = even_parity, .bit = bit, .one_pad = true};
            const auto open = [reader](const UsartV2SmartcardConfig& c) {
                const bool ok = Tools::template open<N, Desk::near_pins>(reader, [&c] { return N::smartcard(c); });
                settle();
                Tools::template quiet<N>(bit);
                return ok;
            };
            constexpr uint8_t guard = 16;
            constexpr uint8_t slow_clock = 31;   // the card's, which nobody reads here
            for (const uint8_t gt : {uint8_t{0}, guard}) {
                bool ok = open({.guard_time = gt, .clock_prescaler = slow_clock});
                ok = Tools::template open<F, Desk::far_pins>({.format = even_parity, .bit = bit}) && ok;
                Tools::template quiet<F>(bit);
                (void)N::status();           // for the clear of TC with the write
                Instant start{}, done{};
                const bool seen = brings([] { N::write_data(0x3B); }, [] { return !NearTxPad::read(); }, start, frame_limit) &&
                                  Tools::template rise<N>(Flag::tc, done, 2u * frame_limit);
                const Got echo = Tools::template get<N>(frame_limit), card = Tools::template get<F>(frame_limit);
                const Got sent{received(0x3B, even_parity), 0u, true};
                verdict("a character out, at the other end with its parity, and its echo at this one", ok && seen && echo == sent && card == sent);
                if (seen) {
                    // The start bit, nine of the word, one and a half of stop, then
                    // the guard time counted by the baud clock: one of its ticks
                    // either way.
                    constexpr uint32_t halves = 2u * (1u + 9u) + 3u;
                    timed(gt == 0u ? "TC at the end of the stop bits" : "TC sixteen bits of guard time later", lapse(start, done),
                          (halves / 2u + gt - (gt == 0u ? 0u : 1u)) * bit, (halves / 2u + 1u + gt + (gt == 0u ? 0u : 1u)) * bit);
                }
                close_both();
            }

            // A card that refuses the character: it pulls the wire low for one bit,
            // half a bit after the parity (figure 294), and the sender has FE.
            for (const bool refused : {false, true}) {
                FarRxPad::output(true, {.pull = C::PinPull::up, .open_drain = true});
                const bool ok = open({.clock_prescaler = slow_clock});
                (void)N::status();
                Instant start{};
                bool seen = brings([] { N::write_data(0x3B); }, [] { return !NearTxPad::read(); }, start, frame_limit);
                if (refused) {
                    until(start.after, 21u * bit / 2u);
                    FarRxPad::clear();
                    until(start.after, 23u * bit / 2u);
                    FarRxPad::set();
                }
                seen = seen && wait([] { return N::tx_complete(); }, frame_limit);
                pause(2u * bit);
                const uint32_t s = N::status() & (Flag::fe | Flag::rxne);
                verdict(refused ? "a card's NACK is FE at the sender" : "no NACK and no FE",
                        ok && seen && s == (refused ? Flag::fe | Flag::rxne : uint32_t{Flag::rxne}));
                N::clear_by_read();
                Tools::template close<N, Desk::near_pins>();
            }

            // The other way: the card's character made by hand, with a parity good
            // and wrong, and the reader's own NACK on the wire.
            struct Answer {
                bool nack, good;
                UartStop stop;
                const char* name;
            };
            for (const Answer& a : {Answer{true, true, UartStop::one_and_half, "a character in, its parity good"},
                                    Answer{true, false, UartStop::one_and_half, "its parity wrong, with NACK"},
                                    Answer{false, false, UartStop::one_and_half, "its parity wrong, without"},
                                    Answer{true, true, UartStop::half, "a half stop bit, its parity good"}}) {
                if (a.stop == UartStop::half && !N::has.half_stops) {
                    continue;
                }
                FarRxPad::output(true, {.pull = C::PinPull::up, .open_drain = true});
                const bool ok = open({.nack = a.nack, .clock_prescaler = slow_clock}) && [&a] {
                    N::enable(false);
                    const bool set = N::stop_bits(a.stop);
                    N::enable(true);
                    Tools::template quiet<N>(bit);
                    return set;
                }();
                const uint16_t w = with_parity(0xC5, a.good);
                Tools::template by_hand<FarRxPad>(static_cast<uint32_t>(w) << 1, 10, bit);
                FarRxPad::set();
                // By now its hand is off the wire: a low after the pull's time is
                // the reader's.
                pause(us(3));
                Instant down{}, up{};
                const bool pulled = rise([] { return !NearTxPad::read(); }, down, 2u * bit) && rise([] { return NearTxPad::read(); }, up, 2u * bit);
                Got g = Tools::template get<N>(frame_limit);
                if (a.nack && !a.good) {
                    g.flags &= ~Flag::fe;    // whether it samples its own NACK, no sentence says
                }
                verdict(a.name, ok && g == Got{w, a.good ? 0u : Flag::pe, true} && pulled == (a.nack && !a.good));
                if (pulled) {
                    // Its end is the pull-ups', two of 55 kOhm at most against some
                    // 100 pF: under 3 us to the port's threshold.
                    timed("the reader's NACK lasts a bit", lapse(down, up), bit - Tools::template grain<N>(),
                          bit + Tools::template grain<N>() + us(3));
                }
                Tools::template close<N, Desk::near_pins>();
            }
            FarRxPad::release();
            if constexpr (clock_pad) {
                card_clock(open);
            }
        }
    }
    /// The card's clock on CK, the bus clock over twice the prescaler (25.6.7):
    /// `edges` of its half periods counted, by a core none of whose looks was
    /// further from the one before than half of one.
    template <typename Open>
    static void card_clock(Open open) {
        using Ck = typename C::template Pad<Desk::near_ck>;
        for (const uint8_t prescaler : {uint8_t{31}, uint8_t{12}}) {
            const bool ok = open(UsartV2SmartcardConfig{.clock_prescaler = prescaler});
            Ck::function(Desk::near_ck.function, {.speed = Desk::speed});
            const uint32_t half = prescaler * near_bus;
            constexpr uint32_t edges = 64;
            uint32_t seen = 0, widest = 0, first = 0, last = 0;
            {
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
            verdict("the prescaler was taken", ok && N::regs().GTPR == prescaler);
            Ck::release();
            Tools::template close<N, Desk::near_pins>();
        }
    }

    // =============================================================================
    // n - one wire
    // =============================================================================

    static void single_wire() {
        const auto wire = [] { return N::half_duplex(true); };
        // The far receiver listens to the same wire; its transmitter's pad holds
        // the near RX pad low, which on one wire is nobody's.
        FarTxPad::output(false);
        bool ok = Tools::template open<N, Desk::near_pins>({.bit = stepped, .one_pad = true}, wire);
        FarRxPad::function(Desk::far_pins.rx.function, {.pull = C::PinPull::up});
        F::bus_clock(true);
        F::reset();
        ok = F::configure({}, Tools::template divisor<F>(stepped)) && ok;
        F::receiver(true);
        F::enable(true);
        settle();
        Tools::template quiet<N>(stepped);
        Tools::template quiet<F>(stepped);
        uint32_t heard = 0, itself = 0;
        for (uint32_t i = 0; i < 12u; ++i) {
            const uint16_t v = byte(i);
            (void)Tools::template put<N>(v, frame_limit);
            itself += Tools::template get<N>(frame_limit) == Got{v, 0u, true};
            heard += Tools::template get<F>(frame_limit) == Got{v, 0u, true};
        }
        verdict("each character out is heard by its own receiver", ok && itself == 12u);
        verdict("and by another on the wire", heard == 12u);
        // Between frames the pad is let go (25.4.10): another end's to pull.
        (void)sent_all<N>();
        F::enable(false);
        FarRxPad::output(false, {.open_drain = true});
        settle();
        const bool low = !NearTxPad::read();
        FarRxPad::set();
        settle();
        verdict("the wire is let go between two frames", low && NearTxPad::read());
        FarRxPad::release();
        F::reset();
        F::bus_clock(false);
        Tools::template close<N, Desk::near_pins>();
        // Without the mode the transmitter holds its pad high, against a pull.
        ok = Tools::template open<N, Desk::near_pins>({.bit = stepped});
        FarRxPad::input(C::PinPull::down);
        settle();
        verdict("and held without the mode", ok && NearTxPad::read());
        Tools::template close<N, Desk::near_pins>();
        FarRxPad::release();
        FarTxPad::release();
    }

    // =============================================================================
    // o - the interrupts
    // =============================================================================

    static inline volatile uint32_t told_status_ = 0;
    static void every_interrupt_off() {
        N::interrupts(Cr1::rxneie | Cr1::txeie | Cr1::tcie | Cr1::idleie | Cr1::peie, false);
        N::break_interrupt(false);
        N::error_interrupt(false);
        if constexpr (N::has.flow_control) {
            N::cts_interrupt(false);
        }
    }
    /// The near vector's line opened with no enable set: what an earlier letter
    /// left pending in the core enters now and is not the block's.
    static void line_open() {
        C::Interrupts::enable(N::irq);
        settle();
    }
    /// `arm` is one enable; no entry until `act` raises its flag, then one.
    template <typename Arm, typename Act>
    static void one_interrupt(const char* name, uint32_t flag, Arm arm, Act act, bool ok = true) {
        near_body_ = [] {
            told_status_ = N::status();
            every_interrupt_off();
        };
        line_open();
        told_status_ = 0;
        near_entries_ = 0;
        arm();
        pause(watched / 2u);
        const bool silent = near_entries_ == 0u;
        act();
        const bool came = wait([] { return near_entries_ != 0u; }, 2u * frame_limit);
        verdict(name, ok && silent && came && (told_status_ & flag) != 0u);
        if (!(silent && came)) {
            say(silent ? "" : "entered before its flag; ", uint32_t{near_entries_}, " entries, SR ", hex(uint32_t{told_status_}));
        }
        C::Interrupts::disable(N::irq);
        every_interrupt_off();
        near_body_ = nothing;
        (void)sent_all<F>();
        N::clear_by_read();
        N::clear_flags(Flag::lbd | Flag::cts);
    }
    static void interrupts() {
        constexpr uint32_t bit = watched;
        const auto from_far = [](uint16_t v) { (void)Tools::template put<F>(v, frame_limit); };
        const auto nothing_to_do = [] {};
        bool ok = open_unlike(even_parity, bit, nothing_more);
        one_interrupt("RXNEIE: a character", Flag::rxne, [] { N::rxne_interrupt(true); }, [&] { from_far(with_parity(0x5A, true)); }, ok);
        one_interrupt("PEIE: a wrong parity", Flag::pe, [] { N::parity_interrupt(true); }, [&] { from_far(with_parity(0x5A, false)); });
        one_interrupt("IDLEIE: the line idle again", Flag::idle, [] { N::idle_interrupt(true); }, [&] { from_far(with_parity(0x5B, true)); });
        // TC stands on an idle transmitter: a character takes it away first.
        (void)Tools::template put<N>(0x77, frame_limit);
        one_interrupt("TCIE: the transmitter done", Flag::tc, [] { N::tc_interrupt(true); }, nothing_to_do);
        (void)Tools::template put<N>(0x78, frame_limit);
        (void)Tools::template put<N>(0x79, frame_limit);
        one_interrupt("TXEIE: room for a character", Flag::txe, [] { N::txe_interrupt(true); }, nothing_to_do);
        close_both();
        // EIE speaks for FE, NF and ORE under DMAR alone (25.6.6).
        ok = open_unlike({}, bit, nothing_more);
        near_body_ = every_interrupt_off;
        line_open();
        near_entries_ = 0;
        N::error_interrupt(true);
        from_far(with_stop(0x3C, false));
        (void)sent_all<F>();
        verdict("EIE without DMAR: nothing", near_entries_ == 0u && N::flag(Flag::fe));
        C::Interrupts::disable(N::irq);
        N::clear_by_read();
        one_interrupt("with it, a frame with no stop bit", Flag::fe, [] {
            N::dma_receive(true);
            N::error_interrupt(true);
        }, [&] {
            from_far(with_stop(0x3C, false));
            (void)sent_all<F>();
            N::dma_receive(false);           // no engine is there to take it
        }, ok);
        close_both();
        ok = open_both({.bit = bit}, [] { return N::lin({}); }, [] { return F::lin({}); });
        one_interrupt("LBDIE: a break", Flag::lbd, [] { N::break_interrupt(true); }, [] { F::send_break(); }, ok);
        pause(4u * bit);
        close_both();
        if constexpr (flow_pads) {
            using Cts = typename C::template Pad<Desk::near_cts>;
            using Hold = typename C::template Pad<Desk::near_rts>;
            Hold::output(false);
            ok = open_both({.bit = bit}, [] { return N::flow_control(false, true); }, nothing_more);
            Cts::function(Desk::near_cts.function, {.pull = C::PinPull::up});
            settle();
            N::clear_flags(Flag::cts);
            one_interrupt("CTSIE: CTS moved", Flag::cts, [] { N::cts_interrupt(true); }, [] { Hold::output(true); }, ok);
            close_both();
            Cts::release();
            Hold::release();
        }
    }

    // =============================================================================
    // The transport
    // =============================================================================

    using Options = typename C::Options;
    static constexpr uint32_t rx_size = 64;
    static constexpr uint32_t tx_size = 32;

    template <Options opts, auto pins = Desk::near_pins>
    using NearUart = UsartV2Uart<N, pins, rx_size, tx_size, typename C::NoEngine, typename C::NoEngine, opts>;
    template <Options opts, auto pins = Desk::far_pins>
    using FarUart = UsartV2Uart<F, pins, rx_size, tx_size, typename C::NoEngine, typename C::NoEngine, opts>;

    template <typename A, typename B>
    static bool start(uint32_t bit, const Format& f = {}) {
        near_body_ = [] { near_edge_ = A::isr() || near_edge_; };
        far_body_ = [] { far_edge_ = B::isr() || far_edge_; };
        dma_body_ = [] {
            if constexpr (A::has_tx_engine || A::has_rx_engine) {
                near_edge_ = A::dma_isr() || near_edge_;
            }
            if constexpr (B::has_tx_engine || B::has_rx_engine) {
                far_edge_ = B::dma_isr() || far_edge_;
            }
        };
        const bool ok = A::init(Desk::clock, hz / bit, f) && B::init(Desk::clock, hz / bit, f);
        pause(30u * bit);
        forget<A>();
        forget<B>();
        near_edge_ = false;
        far_edge_ = false;
        near_entries_ = 0;
        far_entries_ = 0;
        dma_entries_ = 0;
        return ok;
    }
    /// What the other end's bring-up put on the wire is not the stream's.
    template <typename T>
    static void forget() {
        uint8_t b = 0;
        for (uint32_t i = 0; i < 2u * rx_size && (T::read_byte(b) || T::rx_pending() != 0u); ++i) {
        }
        T::clear_errors();
    }
    template <typename A, typename B>
    static void finish() {
        (void)wait([] { return A::tx_idle() && B::tx_idle(); }, us(20'000));
        A::release();
        B::release();
        near_body_ = nothing;
        far_body_ = nothing;
        dma_body_ = nothing;
    }
    /// Two streams at once until both are whole or time is up.
    template <typename A, typename B>
    static bool stream(Flow& there, Flow& back, uint32_t bit, uint8_t mask = 0xFF) {
        const auto whole = [&] { return there.got >= there.total && back.got >= back.total; };
        const uint32_t t0 = Desk::cycles();
        const bool came = wait([&] {
            Tools::template feed<A>(there);
            Tools::template feed<B>(back);
            Tools::template drink<B>(there, mask);
            Tools::template drink<A>(back, mask);
            return whole();
        }, patience(there.total > back.total ? there.total : back.total, bit));
        elapsed_ = Desk::cycles() - t0;
        return came && there.whole() && back.whole() && Tools::template clean<A>() && Tools::template clean<B>();
    }
    static inline uint32_t elapsed_ = 0;

    static void report(const Flow& there, const Flow& back, uint32_t bit) {
        const uint32_t most = there.total > back.total ? there.total : back.total;
        say(there.total, " and ", back.total, " bytes, the wire full for ", 1000u * (most * 10u * (bit / 16u)) / (elapsed_ / 16u + 1u) / 10u,
            " % of the time; entries ", uint32_t{near_entries_}, " and ", uint32_t{far_entries_}, ", DMA ", uint32_t{dma_entries_});
    }
    template <typename A, typename B>
    static void explain(const Flow& there, const Flow& back) {
        say("there ", there.sent, "/", there.got, " wrong ", there.wrong, ", back ", back.sent, "/", back.got, " wrong ", back.wrong);
        Tools::template tell<A>("near");
        Tools::template tell<B>("far");
    }

    static void stream_both_ways() {
        using A = NearUart<Options{}>;
        using B = FarUart<Options{}>;
        // Nobody at the far end, and the wire left low: the pull-up of the port's
        // own RX pad makes it a line at rest.
        if constexpr (far_tx_loaded) {
            say("the line at rest is not judged: ", load_reason);
        } else {
            FarTxPad::input(C::PinPull::down);
            settle();
            FarTxPad::release();
            near_body_ = [] { (void)A::isr(); };
            const bool alone = A::init(Desk::clock, hz / streamed);
            settle();
            const bool rests = NearRxPad::read();
            pause(30u * streamed);
            verdict("a receiver with no wire rests high and hears nothing", alone && rests && A::rx_pending() == 0u);
            A::release();
            near_body_ = nothing;
        }
        bool ok = start<A, B>(streamed);
        verdict("two ports brought up", ok);
        Flow there{.total = 400, .salt = 11}, back{.total = 300, .salt = 5000};
        const bool whole = stream<A, B>(there, back, streamed);
        verdict("400 bytes one way and 300 the other, whole", whole);
        if (!whole) {
            explain<A, B>(there, back);
        }
        report(there, back, streamed);

        // What the consumer is told: one edge for each time bytes come to an empty
        // ring, so a reader that looks only then has them all.
        near_edge_ = false;
        far_edge_ = false;
        Flow told{.total = 150, .salt = 77};
        (void)wait([&] {
            Tools::template feed<A>(told);
            if (far_edge_) {
                far_edge_ = false;
                for (auto run = B::read_span(); !run.empty(); run = B::read_span()) {
                    for (const uint8_t b : run) {
                        Tools::judge(told, b, 0xFF);
                    }
                    (void)B::consume(static_cast<uint32_t>(run.size()));
                }
            }
            return told.got >= told.total;
        }, patience(150, streamed));
        verdict("a reader that looks only when told has every byte", told.whole() && Tools::template clean<B>());
        // Told once until it has emptied the ring: what comes behind a byte not
        // yet read rings no bell.
        (void)wait([] { return A::tx_idle(); }, patience(40, streamed));
        far_edge_ = false;
        (void)A::write_byte(0x71);
        const bool rang = wait([] { return far_edge_; }, patience(3, streamed));
        far_edge_ = false;
        (void)A::write_byte(0x72);
        const bool two = wait([] { return B::rx_pending() == 2u; }, patience(3, streamed));
        uint8_t one = 0, other = 0;
        verdict("a byte behind one not yet read is not told", rang && two && !far_edge_ && B::read_byte(one) &&
                    B::read_byte(other) && one == 0x71u && other == 0x72u);

        // The transmitter's end: the edge once, and tx_idle() with the last stop bit.
        (void)wait([] { return A::tx_idle(); }, patience(40, streamed));
        (void)A::tx_drained();
        const bool still = !A::tx_drained() && A::tx_idle();
        const std::array<uint8_t, 5> five{1, 2, 3, 4, 5};
        const uint32_t queued = A::write_bulk(five);
        const bool busy = !A::tx_idle();
        const bool drained = wait([] { return A::tx_drained(); }, patience(8, streamed));
        const bool idle = wait([] { return A::tx_idle(); }, patience(8, streamed));
        // The first byte may leave the ring before the rest is copied, and that
        // is an edge too: taken here with the last one's.
        (void)A::tx_drained();
        verdict("tx_idle() falls with a write and rises again, the transmit edge comes and goes",
                still && queued == 5u && busy && drained && idle && !A::tx_drained());
        (void)wait([] { return B::rx_pending() >= 5u; }, patience(8, streamed));
        std::array<uint8_t, 8> got{};
        verdict("and the last bytes came",
                B::read_bulk(got) == 5u && got[0] == 1u && got[4] == 5u && B::rx_pending() == 0u);

        // A full transmit ring: what does not fit is refused and what does goes out.
        std::array<uint8_t, 2u * tx_size> much;
        for (uint32_t i = 0; i < much.size(); ++i) {
            much[i] = byte(i);
        }
        const uint32_t room = A::tx_room();
        const uint32_t taken = A::write_bulk(much);
        verdict("an empty ring has its whole capacity to give", room == A::tx_capacity() && room == tx_size - 1u);
        // DR takes some while the run is copied: from the ring's capacity up.
        Desk::bench.within("bytes taken of a run twice the ring's", taken, tx_size - 1u, much.size());
        verdict("a run of none takes none", A::write_bulk({}) == 0u);
        uint32_t came = 0, wrong = 0;
        (void)wait([&] {
            uint8_t b = 0;
            if (B::read_byte(b)) {
                wrong += b != byte(came);
                ++came;
            }
            return came == taken;
        }, patience(taken, streamed));
        verdict("and what it took arrived", came == taken && wrong == 0u);
        finish<A, B>();

        // tx_idle() against a receiver read by hand: when it says so, the last
        // character is there.
        ok = A::init(Desk::clock, hz / streamed);
        near_body_ = [] { (void)A::isr(); };
        ok = Tools::template open<F, Desk::far_pins>({.bit = streamed}) && ok;
        Tools::template quiet<F>(streamed);
        uint32_t right = 0;
        for (uint32_t round = 0; round < 8u; ++round) {
            const std::array<uint8_t, 3> run{byte(round), byte(round + 1u), byte(round + 2u)};
            (void)A::write_bulk(run);
            uint32_t came_now = 0;
            (void)wait([&] {                 // the receiver holds one: each taken as it comes
                if (F::rx_ready()) {
                    right += F::read_word() == run[came_now < 2u ? came_now : 2u];
                    ++came_now;
                }
                return A::tx_idle();
            }, patience(4, streamed));
            pause(streamed / 4u);            // the receiver tells it a little after TC (sent_all())
            right += came_now == 2u ? F::rx_ready() && F::read_word() == run[2] : came_now == 3u;
        }
        verdict("when tx_idle() says so, the wire has given every character", ok && right >= 24u);
        // A byte in the ring that the handler has not seen yet, TC still standing
        // from the run before.
        C::Interrupts::disable(N::irq);
        const bool stood = A::tx_idle() && N::flag(Flag::tc);
        (void)A::write_byte(0x42);
        verdict("a byte still in the ring is not idle", stood && !A::tx_idle());
        C::Interrupts::enable(N::irq);
        (void)wait([] { return A::tx_idle(); }, patience(3, streamed));
        A::release();
        Tools::template close<F, Desk::far_pins>();
        near_body_ = nothing;
    }

    /// Two ends that make the same mistake understand each other, so what the
    /// options name is read in the near end's registers too.
    template <Options opts>
    static bool in_registers(uint32_t bit, const Format& f) {
        const uint32_t cr3 = (opts.one_bit ? Cr3::onebit : 0u) | (opts.half_duplex ? Cr3::hdsel : 0u) |
                             (opts.rts ? Cr3::rtse : 0u) | (opts.cts ? Cr3::ctse : 0u);
        const Words w = words();
        return (w.cr1 & (Cr1::over8 | Cr1::m | Cr1::pce | Cr1::ps)) == ((opts.over8 ? Cr1::over8 : 0u) | usart_cr1_format(f)) &&
               w.cr2 == usart_cr2_stop(f.stop) && w.cr3 == cr3 && w.brr == Tools::template divisor<N>(bit, opts.over8);
    }

    template <Options opts>
    static void shape(const char* name, uint32_t bit, const Format& f = {}) {
        using A = NearUart<opts>;
        using B = FarUart<opts>;
        const bool ok = start<A, B>(bit, f) && in_registers<opts>(bit, f);
        Flow there{.total = 80, .salt = 3}, back{.total = 60, .salt = 900};
        const bool whole = stream<A, B>(there, back, bit, usart_v2_data_mask(f));
        verdict("a stream both ways, ", name, ok && whole);
        if (!whole) {
            explain<A, B>(there, back);
        }
        finish<A, B>();
    }

    static void shapes() {
        if constexpr (N::has.over8 && F::has.over8) {
            shape<Options{.over8 = true}>("eight samples a bit", streamed);
        }
        if constexpr (N::has.one_bit && F::has.one_bit) {
            shape<Options{.one_bit = true}>("one sample a bit", streamed);
        }
        shape<Options{}>("two stop bits", streamed, {.stop = UartStop::two});
        shape<Options{.parity = true}>("8 data bits and odd parity", streamed, {.parity = UartParity::odd, .stop = UartStop::two});
        shape<Options{.parity = true}>("7 data bits and even parity", streamed, {.bits = Bits::seven, .parity = UartParity::even});
        shape<Options{.parity = true}>("the option and a format without it", streamed);
        using A = NearUart<Options{}>;
        verdict("a parity format without the option is no port, nor nine data bits, nor seven without parity",
                !A::init(Desk::clock, hz / streamed, {.parity = UartParity::even}) &&
                    !A::init(Desk::clock, hz / streamed, {.bits = Bits::nine}) &&
                    !A::init(Desk::clock, hz / streamed, {.bits = Bits::seven}) && !N::bus_clock());
        one_wire();
        if constexpr (flow_pads) {
            shape_flow();
        }
    }
    /// The single wire: the near end hears itself, and the far end's receiver
    /// is on the wire too. The internal pull-up raises an open drain in some
    /// microseconds, so the push-pull form is the one run at this rate.
    static void one_wire() {
        using W = NearUart<Options{.half_duplex = true, .single_wire_push_pull = true}>;
        using B = FarUart<Options{}>;
        const bool ok = start<W, B>(2u * streamed) && in_registers<Options{.half_duplex = true}>(2u * streamed, {});
        Flow out{.total = 80, .salt = 1}, echo{.total = 80, .salt = 1};
        (void)wait([&] {
            Tools::template feed<W>(out);
            Tools::template drink<B>(out);
            Tools::template drink<W>(echo);
            return out.got >= 80u && echo.got >= 80u;
        }, patience(80, 2u * streamed));
        verdict("one wire: the far end hears it, and it hears itself", ok && out.whole() && echo.got == 80u && echo.wrong == 0u);
        finish<W, B>();
    }
    static void shape_flow() {
        // RTS and CTS through the options, its own RTS on its own CTS: a consumer
        // that is late loses nothing at this end.
        constexpr Options guarded{.rts = true, .cts = true, .rts_pin = Desk::near_rts, .cts_pin = Desk::near_cts};
        using A = NearUart<guarded>;
        using B = FarUart<Options{}>;
        using Rts = typename C::template Pad<Desk::near_rts>;
        const bool ok = start<A, B>(streamed) && in_registers<guarded>(streamed, {});
        Flow there{.total = 120, .salt = 9}, back{.total = 120, .salt = 44};
        verdict("RTS and CTS on: a stream both ways", ok && stream<A, B>(there, back, streamed));
        // The vector held off with a character in DR: RTS says no, and nothing
        // goes out until the character is taken.
        (void)wait([] { return A::tx_idle() && B::tx_idle(); }, patience(40, streamed));
        C::Interrupts::disable(N::irq);
        (void)B::write_byte(0x21);
        (void)wait([] { return B::tx_idle(); }, patience(3, streamed));
        pause(streamed);
        const bool stopped = Rts::read();
        C::Interrupts::enable(N::irq);
        const bool again = wait([] { return A::rx_pending() == 1u && !Rts::read(); }, patience(2, streamed));
        verdict("RTS says no over a character not taken, and yes after", stopped && again);
        finish<A, B>();
        // Both pads are given back: each follows a pull.
        using Cts = typename C::template Pad<Desk::near_cts>;
        verdict("release() lets go of RTS and CTS", let_go<Rts, Cts>());
        Cts::release();
    }

    // =============================================================================
    // r - what is lost is counted
    // =============================================================================

    static void losses() {
        using A = NearUart<Options{}>;
        using B = FarUart<Options{}>;
        bool ok = start<A, B>(streamed);
        // Nobody reads: the ring keeps what it can, the rest is counted, and the
        // reader is given nothing from across the hole.
        const uint32_t skips = A::rx_skips();
        const auto skipped = [skips] { return static_cast<uint8_t>(A::rx_skips() - skips); };   // a count modulo 256
        Flow lost{.total = 150, .salt = 60};
        (void)wait([&] {
            Tools::template feed<B>(lost);
            return lost.sent == lost.total && B::tx_idle();
        }, patience(150, streamed));
        (void)wait([] { return A::rx_overruns() >= 150u - (rx_size - 1u); }, patience(4, streamed));
        Desk::bench.equals("bytes a full ring turned away", A::rx_overruns(), 150u - (rx_size - 1u));
        verdict("and no other loss", A::hw_overruns() == 0u && A::frame_errors() == 0u);
        uint8_t b = 0;
        verdict("the reader's next look finds the hole and not what was before it",
                ok && !A::read_byte(b) && skipped() == 1u && A::rx_pending() == 0u);
        A::clear_errors();
        Flow there{.total = 60, .salt = 500}, back{.total = 60, .salt = 600};
        verdict("the stream after it is whole", stream<A, B>(there, back, streamed) && skipped() == 1u);

        // The vector held off for three frames: one waits in DR, one overrun, and
        // the reader told of the hole behind it.
        C::Interrupts::disable(N::irq);
        for (uint32_t i = 0; i < 3u; ++i) {
            (void)B::write_byte(byte(i));
        }
        (void)wait([] { return B::tx_idle(); }, patience(5, streamed));
        pause(streamed);                     // the third told too (sent_all())
        near_entries_ = 0;
        C::Interrupts::enable(N::irq);
        (void)wait([] { return A::hw_overruns() != 0u; }, patience(2, streamed));
        pause(20u * streamed);
        Desk::bench.equals("overruns told for a vector three frames late", A::hw_overruns(), 1u);
        Desk::bench.equals("characters that had waited", static_cast<uint32_t>(A::rx_pending()), 1u);
        Desk::bench.equals("entries it took", uint32_t{near_entries_}, 1u);
        verdict("the reader skips past it", !A::read_byte(b) && skipped() == 2u);
        A::clear_errors();
        there = {.total = 50, .salt = 1500};
        back = {.total = 50, .salt = 1600};
        verdict("and the stream after it is whole", stream<A, B>(there, back, streamed));
        finish<A, B>();

        bad_frames(false);
        bad_frames(true);
    }

    /// Frames with a wrong parity and with no stop bit among good ones, from the
    /// far end by hand.
    static void bad_frames(bool framing) {
        using A = NearUart<Options{.parity = true}>;
        near_body_ = [] { (void)A::isr(); };
        bool ok = A::init(Desk::clock, hz / streamed, framing ? Format{} : even_parity);
        ok = Tools::template open<F, Desk::far_pins>({.format = nine_bits, .bit = streamed}) && ok;
        Tools::template quiet<F>(streamed);
        forget<A>();
        const auto told = [framing] { return uint32_t{framing ? A::frame_errors() : A::parity_errors()}; };
        const uint32_t skips = A::rx_skips();
        uint32_t bad = 0, right = 0;
        for (uint32_t i = 0; i < 14u; ++i) {
            const bool spoiled = i % 5u == 2u;
            (void)Tools::template put<F>(framing ? with_stop(byte(i), !spoiled) : with_parity(byte(i), !spoiled), frame_limit);
            uint8_t b = 0;
            bool came = false;
            (void)wait([&] {
                came = A::read_byte(b);
                return came || told() == bad + 1u;
            }, patience(3, streamed));
            bad += spoiled ? 1u : 0u;
            right += spoiled ? !came && !A::read_byte(b) : came && b == byte(i);
        }
        verdict(framing ? "a frame with no stop bit is counted once and dropped, the others delivered"
                        : "a frame with a wrong parity is counted once and dropped, the others delivered",
                ok && right == 14u && told() == bad && static_cast<uint8_t>(A::rx_skips() - skips) == bad &&
                    A::frame_errors() + A::parity_errors() == bad);
        if (right != 14u || told() != bad) {
            say(right, " of 14, told ", told(), " of ", bad);
        }
        // A port brought up again starts from nothing: no count, no edge untold.
        ok = A::write_byte(0x55) && wait([] { return A::tx_idle(); }, patience(2, streamed));
        A::release();
        ok = told() != 0u && A::init(Desk::clock, hz / streamed) && ok;
        verdict("brought up again, it has lost nothing and sent nothing", ok && told() == 0u && !A::tx_drained());
        A::release();
        Tools::template close<F, Desk::far_pins>();
        near_body_ = nothing;
    }

    // =============================================================================
    // s - the engines
    // =============================================================================

    static void on_engines() {
        if constexpr (!engines) {
            Desk::bench.skip("the desk names no DMA engines");
        } else {
            using A = UsartV2Uart<N, Desk::near_pins, rx_size, tx_size, typename Desk::NearTx, typename Desk::NearRx>;
            using B = UsartV2Uart<F, Desk::far_pins, rx_size, tx_size, typename Desk::FarTx, typename Desk::FarRx>;
            bool ok = start<A, B>(streamed);
            Flow there{.total = 400, .salt = 21}, back{.total = 300, .salt = 6000};
            bool whole = stream<A, B>(there, back, streamed);
            verdict("a stream both ways on four engines", ok && whole);
            if (!whole) {
                explain<A, B>(there, back);
            }
            report(there, back, streamed);
            // A stream with no silence in it is told by the ring's half and full
            // marks: a reader that looks only then has every byte, twice the ring's
            // length and more.
            (void)wait([] { return A::tx_idle(); }, patience(40, streamed));
            for (uint8_t v = 0; B::read_byte(v);) {
            }
            far_edge_ = false;
            Flow told{.total = 3u * rx_size, .salt = 78};
            (void)wait([&] {
                Tools::template feed<A>(told);
                if (far_edge_) {
                    far_edge_ = false;
                    for (auto run = B::read_span(); !run.empty(); run = B::read_span()) {
                        for (const uint8_t v : run) {
                            Tools::judge(told, v, 0xFF);
                        }
                        (void)B::consume(static_cast<uint32_t>(run.size()));
                    }
                }
                return told.got >= told.total;
            }, patience(told.total, streamed));
            verdict("a reader that looks only when told has every byte", told.whole() && Tools::template clean<B>());
            // Its end: the ring, the engine and the shift register.
            (void)wait([] { return A::tx_idle(); }, patience(40, streamed));
            (void)A::tx_drained();
            const std::array<uint8_t, 5> five{9, 8, 7, 6, 5};
            uint8_t b = 0;
            const bool looked = !B::read_byte(b);        // the edge comes to a reader that found nothing
            far_edge_ = false;
            const bool queued = A::write_bulk(five) == 5u && !A::tx_idle();
            const bool ended = wait([] { return A::tx_idle(); }, patience(8, streamed)) && A::tx_drained() && !A::tx_drained();
            // A burst's first character is told, and its end: five by then.
            (void)wait([] { return far_edge_ && B::rx_pending() == 5u; }, patience(4, streamed));
            std::array<uint8_t, 8> got{};
            verdict("five bytes more: the reader told, tx_idle() after them",
                    looked && queued && ended && far_edge_ && B::read_bulk(got) == 5u && got[0] == 9u && got[4] == 5u);
            // Told once until it looks again: what comes meanwhile rings no bell.
            const bool empty = !B::read_byte(b);
            far_edge_ = false;
            bool twice = A::write_bulk(five) == 5u;
            (void)wait([] { return far_edge_; }, patience(9, streamed));
            const bool first = far_edge_;
            (void)wait([] { return A::tx_idle(); }, patience(7, streamed));
            pause(20u * streamed);
            far_edge_ = false;
            twice = A::write_bulk(std::span{five}.first(3)) == 3u && twice;
            (void)wait([] { return A::tx_idle(); }, patience(6, streamed));
            pause(20u * streamed);
            verdict("bytes behind bytes not yet read are not told again",
                    empty && twice && first && !far_edge_ && B::read_bulk(got) == 8u && got[5] == 9u);
            // Nobody reads for three laps: the ring says so and goes on.
            const uint32_t skips = B::rx_skips();
            Flow lost{.total = 3u * rx_size + 10u, .salt = 3};
            (void)wait([&] {
                Tools::template feed<A>(lost);
                return lost.sent == lost.total && A::tx_idle();
            }, patience(lost.total, streamed));
            pause(20u * streamed);
            (void)B::read_byte(b);
            verdict("three laps unread are an overrun, told at the next look", B::rx_overruns() != 0u && B::rx_skips() != skips);
            while (B::rx_pending() != 0u && B::read_byte(b)) {
            }
            B::clear_errors();
            there = {.total = 90, .salt = 800};
            back = {.total = 90, .salt = 801};
            verdict("the stream after it is whole", stream<A, B>(there, back, streamed));
            // What a run costs in entries: one for each block, two where the run
            // crosses the ring's end, which 128 bytes in a ring of 32 do four
            // times and once more wherever they begin; and one for each half of
            // the far end's receive ring that they fill, four and one more.
            (void)wait([] { return A::tx_idle() && B::tx_idle(); }, patience(40, streamed));
            pause(20u * streamed);           // past that burst's idle line
            dma_entries_ = 0;
            far_entries_ = 0;
            Flow runs{.total = 8u * 16u, .salt = 900};
            for (uint32_t i = 0; i < 8u; ++i) {
                std::array<uint8_t, 16> run;
                for (uint8_t& v : run) {
                    v = byte(runs.salt + runs.sent++);
                }
                (void)A::write_bulk(run);
                (void)wait([] { return A::tx_idle(); }, patience(18, streamed));
                pause(20u * streamed);
                for (uint32_t look = 0; look < 40u; ++look) {
                    Tools::template drink<B>(runs);
                }
            }
            const uint32_t entries = dma_entries_;
            Desk::bench.at_most("DMA entries for eight runs of sixteen bytes", entries,
                                8u + runs.total / tx_size + 1u + runs.total / (rx_size / 2u) + 1u);
            // A burst enters the receiving end's own vector at its first character
            // and at its end, and up to twice more while the engine has not yet
            // taken the character that raised it.
            Desk::bench.at_most("the far vector's for eight bursts", uint32_t{far_entries_}, 8u * (2u + 2u));
            verdict("and the runs are whole", runs.whole());
            finish<A, B>();

            // A bad frame under the receive engine, which takes DR whatever the
            // frame's errors: delivered with the others and counted.
            near_body_ = [] { near_edge_ = A::isr() || near_edge_; };
            dma_body_ = [] { near_edge_ = A::dma_isr() || near_edge_; };
            ok = A::init(Desk::clock, hz / streamed);
            ok = Tools::template open<F, Desk::far_pins>({.format = nine_bits, .bit = streamed}) && ok;
            Tools::template quiet<F>(streamed);
            pause(20u * streamed);
            forget<A>();
            const uint32_t before = A::rx_skips();
            uint32_t bad = 0, came = 0, wrong = 0;
            for (uint32_t i = 0; i < 24u; ++i) {
                const bool spoiled = i % 7u == 3u;
                (void)Tools::template put<F>(with_stop(byte(i), !spoiled), frame_limit);
                (void)sent_all<F>();
                bad += spoiled ? 1u : 0u;
                (void)wait([&] { return A::rx_pending() != 0u && A::frame_errors() == bad; }, patience(3, streamed));
                while (A::read_byte(b)) {
                    ++came;
                    wrong += b != byte(i);
                }
            }
            verdict("a frame with no stop bit under the receive engine is counted, and no character lost",
                    ok && came == 24u && wrong == 0u && A::frame_errors() == bad && A::rx_skips() == before);
            if (came != 24u || A::frame_errors() != bad) {
                say(came, " of 24 came, ", A::frame_errors(), " of ", bad, " told");
            }
            // In a row, with no silence between them: the engine's read of a
            // character finishes the clear the status read before it began, so of
            // three the one behind a counted one may go uncounted.
            pause(20u * streamed);
            A::clear_errors();
            for (uint32_t i = 0; i < 3u; ++i) {
                ok = Tools::template put<F>(with_stop(byte(i), false), frame_limit) && ok;
            }
            ok = sent_all<F>() && ok;
            pause(20u * streamed);
            Desk::bench.within("told of three in a row", A::frame_errors(), 2u, 3u);
            verdict("and the three are in the ring", ok && A::rx_pending() == 3u);
            // With good ones between them each is counted, and not the burst once
            // at its end: the error's own interrupt tells them. A port just brought
            // up too, the burst upon it before a silence has turned its vector.
            for (const bool first : {false, true}) {
                if (first) {
                    A::release();
                    ok = A::init(Desk::clock, hz / streamed) && ok;
                }
                A::clear_errors();
                for (uint32_t i = 0; i < 7u; ++i) {
                    ok = Tools::template put<F>(with_stop(byte(i), i != 1u && i != 4u), frame_limit) && ok;
                }
                ok = sent_all<F>() && ok;
                pause(20u * streamed);
                Desk::bench.equals("told of two bad ones among the good of one burst", A::frame_errors(), 2u);
            }
            // Every vector held off for a lap and a half of the ring: its two marks
            // are one flag each, however often they passed. What is handed out
            // after it may miss characters, and says so.
            A::release();
            ok = A::init(Desk::clock, hz / streamed);
            pause(20u * streamed);
            forget<A>();
            uint32_t last = A::rx_skips(), next = 0, gaps = 0, untold = 0, beyond = 0;
            constexpr uint32_t held = rx_size + rx_size / 2u;
            const auto look = [&] {
                while (A::read_byte(b)) {            // each character is its own number
                    if (b < next) {
                        ++beyond;                // out of its order, or twice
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
            {
                typename C::Guard guard;
                for (uint32_t i = 0; i < held; ++i) {
                    ok = Tools::template put<F>(with_stop(static_cast<uint8_t>(i), true), frame_limit) && ok;
                }
                ok = sent_all<F>() && ok;
            }
            pause(20u * streamed);
            look();
            for (uint32_t i = held; i < held + 8u; ++i) {
                ok = Tools::template put<F>(with_stop(static_cast<uint8_t>(i), true), frame_limit) && ok;
            }
            ok = sent_all<F>() && ok;
            pause(20u * streamed);
            look();
            verdict("the vectors held off for a lap and a half: the gap told, nothing twice, the last eight there",
                    ok && gaps != 0u && untold == 0u && beyond == 0u && next == held + 8u);
            if (gaps == 0u || untold != 0u || beyond != 0u || next != held + 8u) {
                say(gaps, " gaps, ", untold, " not told, ", beyond, " out of order, up to ", next, " of ", held + 8u);
            }
            // The parity bit would come into the ring as data, or be lost.
            verdict("a frame with parity is no port of the receive engine's",
                    !A::init(Desk::clock, hz / streamed, even_parity) &&
                        !A::init(Desk::clock, hz / streamed, {.bits = Bits::seven, .parity = UartParity::even}));
            A::release();
            Tools::template close<F, Desk::far_pins>();
            near_body_ = nothing;
            dma_body_ = nothing;
            transmit_engine_and_parity();
        }
    }
    /// The transmitter makes the parity bit, so a port with a transmit engine
    /// alone runs such a format.
    static void transmit_engine_and_parity() {
        constexpr Options checked{.parity = true};
        using A = UsartV2Uart<N, Desk::near_pins, rx_size, tx_size, typename Desk::NearTx, typename C::NoEngine, checked>;
        using B = FarUart<checked>;
        const bool ok = start<A, B>(streamed, even_parity);
        Flow there{.total = 100, .salt = 31}, back{.total = 100, .salt = 32};
        const bool whole = stream<A, B>(there, back, streamed);
        verdict("a transmit engine alone, and a parity", ok && whole);
        if (!whole) {
            explain<A, B>(there, back);
        }
        finish<A, B>();
    }

    // =============================================================================
    // t - a rate changed
    // =============================================================================

    static void rate_changes() {
        using A = NearUart<Options{}>;
        using B = FarUart<Options{}>;
        constexpr uint32_t slow = hz / (2u * streamed), quick = hz / streamed;
        N::bus_clock(true);
        N::reset();
        verdict("set_baud() on a closed port: closed", A::set_baud(hz, quick) == BaudChange::closed &&
                                                           A::set_baud(hz, hz) == BaudChange::closed &&
                                                           A::prepare(hz) == ClockReady::ready);
        A::commit(hz);
        verdict("and the clock's verbs leave it alone", N::brr() == 0u);
        N::bus_clock(false);

        // What the divisor is where the program's clock is `clock`: the bus rate
        // the family's rule gives there.
        const auto divides = [](uint32_t clock, uint32_t baud) {
            return N::brr() == *usart_brr(C::template bus_hz_at<Desk::near>(clock), baud);
        };
        constexpr uint32_t bus = hz / near_bus;
        bool ok = start<A, B>(2u * streamed);
        verdict("the rate in force", A::actual_baud(bus) == bus / *usart_brr(bus, slow) && A::can_baud(bus, quick) &&
                                         !A::can_baud(bus, bus) && A::min_hz_for(1000) == 16'000u && divides(hz, slow));
        verdict("an unreachable one is refused, and nothing moves",
                A::set_baud(hz, hz) == BaudChange::unreachable && divides(hz, slow));
        const std::array<uint8_t, 12> run{1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12};
        (void)A::write_bulk(run);
        verdict("busy while a frame is on its way", A::set_baud(hz, quick) == BaudChange::busy &&
                                                        A::prepare(hz) == ClockReady::busy && divides(hz, slow));
        (void)wait([] { return A::tx_idle() && B::rx_pending() == 12u; }, patience(14, 2u * streamed));
        std::array<uint8_t, 12> got{};
        verdict("and the frames are whole", B::read_bulk(got) == 12u && got == run);
        ok = A::set_baud(hz, quick) == BaudChange::done && B::set_baud(hz, quick) == BaudChange::done && ok;
        verdict("done, at both ends", ok && divides(hz, quick) && N::enabled());
        pause(30u * streamed);
        forget<A>();
        forget<B>();
        Flow there{.total = 60, .salt = 70}, back{.total = 60, .salt = 71};
        verdict("a stream at the new rate", stream<A, B>(there, back, streamed));
        // The clock's verbs, with the clock where it is: the divisor alone moves.
        (void)wait([] { return A::tx_idle() && B::tx_idle(); }, patience(40, streamed));
        verdict("a clock too slow for the rate cannot, one that serves is ready",
                A::prepare(quick * 8u) == ClockReady::cannot && A::prepare(hz / 4u) == ClockReady::ready && A::serves(1u));
        A::commit(quick * 8u);
        const bool kept = divides(hz, quick);
        A::commit(hz / 4u);
        verdict("commit() writes the divisor the new clock asks for, or nothing", kept && divides(hz / 4u, quick) && N::enabled());
        verdict("fail_over() follows where it can", !A::fail_over(quick * 8u) && A::fail_over(hz) && divides(hz, quick));
        // A character received and not yet taken from DR, the vector held off: BRR
        // is written with the instance running, and the character stays.
        for (const bool by_the_clock : {false, true}) {
            pause(20u * streamed);
            forget<A>();
            C::Interrupts::disable(N::irq);
            (void)B::write_byte(0x6B);
            (void)wait([] { return B::tx_idle(); }, patience(3, streamed));
            pause(streamed);
            const bool there_yet = N::rx_ready() && A::rx_pending() == 0u;
            if (by_the_clock) {
                const bool ready = A::prepare(hz / 4u) == ClockReady::ready;
                A::commit(hz / 4u);
                ok = ready && divides(hz / 4u, quick);
                A::commit(hz);
            } else {
                ok = A::set_baud(hz, slow) == BaudChange::done && divides(hz, slow) && A::set_baud(hz, quick) == BaudChange::done;
            }
            C::Interrupts::enable(N::irq);
            uint8_t b = 0;
            const bool came = wait([&b] { return A::read_byte(b); }, patience(2, streamed));
            verdict(by_the_clock ? "a clock's change" : "a change of rate", " keeps a character that waits in DR",
                    ok && there_yet && came && b == 0x6Bu && Tools::template clean<A>());
        }
        forget<A>();
        finish<A, B>();
        if constexpr (engines) {
            rate_on_engines();
        }
        verdict("a rate out of reach is no port, and touches nothing",
                !A::init(Desk::clock, hz) && !A::init(Desk::clock, 0) && !N::bus_clock());
    }

    /// The same under the engines, which stay armed across the change: with
    /// characters unread in both rings, what was there stays and what comes after
    /// is whole.
    static void rate_on_engines() {
        using A = UsartV2Uart<N, Desk::near_pins, rx_size, tx_size, typename Desk::NearTx, typename Desk::NearRx>;
        using B = UsartV2Uart<F, Desk::far_pins, rx_size, tx_size, typename Desk::FarTx, typename Desk::FarRx>;
        bool ok = start<A, B>(2u * streamed);
        std::array<uint8_t, 10> run;
        for (uint32_t i = 0; i < run.size(); ++i) {
            run[i] = byte(i);
        }
        ok = A::write_bulk(run) == run.size() && B::write_bulk(run) == run.size() && ok;
        ok = wait([] { return A::tx_idle() && B::tx_idle() && A::rx_pending() == 10u && B::rx_pending() == 10u; },
                  patience(12, 2u * streamed)) && ok;
        ok = A::set_baud(hz, hz / streamed) == BaudChange::done && B::set_baud(hz, hz / streamed) == BaudChange::done && ok;
        verdict("on the engines too, done at both ends",
                ok && N::brr() == Tools::template divisor<N>(streamed) && N::enabled());
        pause(30u * streamed);
        std::array<uint8_t, 10> near{}, far{};
        verdict("the characters unread in the rings are there still",
                A::read_bulk(near) == 10u && B::read_bulk(far) == 10u && near == run && far == run);
        forget<A>();
        forget<B>();
        Flow there{.total = 100, .salt = 170}, back{.total = 100, .salt = 171};
        const bool whole = stream<A, B>(there, back, streamed);
        verdict("a stream at the new rate on them", whole);
        if (!whole) {
            explain<A, B>(there, back);
        }
        finish<A, B>();
    }

    // =============================================================================
    // u - release()
    // =============================================================================

    /// Whether a pad follows a pull, which one driven by a peripheral does not.
    template <typename Pad, typename Other>
    static bool let_go() {
        Other::input(C::PinPull::up);
        settle();
        const bool up = Other::read();
        Other::input(C::PinPull::down);
        settle();
        const bool down = !Other::read();
        Other::release();
        return up && down;
    }

    static void releases() {
        using A = NearUart<Options{}>;
        using B = FarUart<Options{}>;
        for (uint32_t round = 0; round < 2u; ++round) {
            const bool ok = start<A, B>(streamed);
            Flow there{.total = 40, .salt = round}, back{.total = 40, .salt = 10u + round};
            const bool whole = stream<A, B>(there, back, streamed);
            verdict(round == 0u ? "a port brought up" : "and again after release()", " carries a stream", ok && whole);
            (void)wait([] { return A::tx_idle() && B::tx_idle(); }, patience(10, streamed));
            (void)B::write_byte(0x99);
            (void)wait([] { return B::tx_idle(); }, patience(4, streamed));
            finish<A, B>();
            verdict("release() empties both rings", A::rx_pending() == 0u && A::tx_room() == A::tx_capacity());
        }
        verdict("lets go of the near TX pad and the far RX pad", let_go<NearTxPad, FarRxPad>() && let_go<FarRxPad, NearTxPad>());
        if constexpr (far_tx_loaded) {
            say("the far TX pad and the near RX pad are not judged: ", load_reason);
        } else {
            verdict("and of the far TX pad and the near RX pad", let_go<NearRxPad, FarTxPad>() && let_go<FarTxPad, NearRxPad>());
        }
        N::bus_clock(true);
        verdict("and leaves the instance off", !N::enabled());
        // An instance somebody left running, with fields no port writes.
        const bool left = N::configure({}, 0x0200) && N::mute_mode({.wake = MuteWake::address_mark, .address = 9});
        N::regs().GTPR = 0x33;
        N::enable(true);
        const bool over = start<A, B>(streamed) && N::regs().GTPR == 0u && in_registers<Options{}>(streamed, {}) &&
                          (N::regs().CR1 & Cr1::wake) == 0u;
        Flow there{.total = 20, .salt = 5}, back{.total = 20, .salt = 6};
        verdict("a port over an instance left running starts from its reset", left && over && stream<A, B>(there, back, streamed));
        finish<A, B>();
        N::reset();
        N::bus_clock(false);
        if constexpr (engines) {
            using D = UsartV2Uart<N, Desk::near_pins, rx_size, tx_size, typename Desk::NearTx, typename Desk::NearRx>;
            for (uint32_t round = 0; round < 2u; ++round) {
                near_body_ = [] { (void)D::isr(); };
                dma_body_ = [] { (void)D::dma_isr(); };
                bool ok = D::init(Desk::clock, hz / streamed);
                ok = Tools::template open<F, Desk::far_pins>({.bit = streamed}) && ok;
                Tools::template quiet<F>(streamed);
                forget<D>();
                (void)D::write_byte(0x5E);
                const bool out = Tools::template get<F>(frame_limit) == Got{0x5E, 0u, true};
                const bool in = Tools::template put<F>(0x6D, frame_limit) &&
                                wait([] { return D::rx_pending() == 1u; }, patience(3, streamed));
                (void)wait([] { return D::tx_idle(); }, patience(3, streamed));
                D::release();
                verdict("on the engines too", round == 0u ? "" : ", twice", ok && out && in);
                verdict("its engines stopped", Desk::NearRx::idle() && !Desk::NearTx::busy());
                Tools::template close<F, Desk::far_pins>();
                near_body_ = nothing;
                dma_body_ = nothing;
            }
            releases_under_way();
        }
    }
    /// The engines' port taken away with a block going out and characters coming
    /// in, and brought up over an instance whose DMA requests somebody left
    /// raised behind a closed clock gate. Both leave a request standing where the
    /// controller keeps one, and the stream after them says whether init()
    /// withdrew it.
    static void releases_under_way() {
        using A = UsartV2Uart<N, Desk::near_pins, rx_size, tx_size, typename Desk::NearTx, typename Desk::NearRx>;
        using B = UsartV2Uart<F, Desk::far_pins, rx_size, tx_size, typename Desk::FarTx, typename Desk::FarRx>;
        bool ok = start<A, B>(streamed);
        std::array<uint8_t, tx_size - 2u> run;
        for (uint32_t i = 0; i < run.size(); ++i) {
            run[i] = byte(i);
        }
        ok = A::write_bulk(run) == run.size() && B::write_bulk(run) == run.size() && ok;
        ok = wait([] { return A::rx_pending() >= 3u; }, patience(6, streamed)) && ok;
        const bool under_way = !A::tx_idle() && !B::tx_idle();
        A::release();
        verdict("released under a block and a stream: its engines stopped, its rings empty",
                ok && under_way && Desk::NearRx::idle() && !Desk::NearTx::busy() && A::rx_pending() == 0u &&
                    A::tx_room() == A::tx_capacity());
        (void)wait([] { return B::tx_idle(); }, patience(tx_size, streamed));
        B::release();
        ok = start<A, B>(streamed);
        Flow there{.total = 100, .salt = 41}, back{.total = 100, .salt = 42};
        bool whole = stream<A, B>(there, back, streamed);
        verdict("and the stream of the next bring-up is whole", ok && whole);
        if (!whole) {
            explain<A, B>(there, back);
        }
        finish<A, B>();

        N::bus_clock(true);
        ok = N::configure({}, 0x0200);
        N::transmitter(true);
        N::dma_transmit(true);
        N::dma_receive(true);
        N::enable(true);
        pause(2u * 0x0200u);
        N::bus_clock(false);
        ok = start<A, B>(streamed) && ok;
        there = {.total = 100, .salt = 51};
        back = {.total = 100, .salt = 52};
        whole = stream<A, B>(there, back, streamed);
        verdict("a bring-up over a transmit request left standing behind a closed gate", ": a whole stream", ok && whole);
        if (!whole) {
            explain<A, B>(there, back);
        }
        finish<A, B>();
    }

    static uint32_t near_rx_at() {
        if constexpr (requires { Desk::near_rx_at(); }) {
            return Desk::near_rx_at();
        } else {
            return 0;
        }
    }
    /// A transfer error stops the channel, and with it a ring nobody else would
    /// start again: the vector counts it, and the consumer's next look binds the
    /// ring once more, empty, the hole told by rx_skips().
    static void failed_engine() {
        if constexpr (!engines || !requires { Desk::near_rx_fails(); }) {
            Desk::bench.skip("no engine, or no way to make its channel fail");
        } else {
            using A = UsartV2Uart<N, Desk::near_pins, rx_size, tx_size, typename Desk::NearTx, typename Desk::NearRx>;
            using B = UsartV2Uart<F, Desk::far_pins, rx_size, tx_size, typename Desk::FarTx, typename Desk::FarRx>;
            bool ok = start<A, B>(streamed);
            Flow before{.total = 16, .salt = 71}, none{.total = 0};
            ok = stream<A, B>(none, before, streamed) && ok;
            const uint32_t skips = A::rx_skips();
            near_edge_ = false;
            const uint32_t at = near_rx_at();
            Desk::near_rx_fails();
            ok = B::write_byte(0x5A) && ok;
            // The character's frame, and as long again for the channel's beat.
            (void)wait([] { return A::dma_faults() != 0u; }, 20u * streamed + us(100));
            const bool stopped = Desk::NearRx::idle();
            const bool counted = A::dma_faults() == 1u;
            verdict("the channel stops at the character that fails, and the vector counts it once and calls the consumer",
                    ok && stopped && counted && near_edge_);
            (void)A::harvest();
            const bool told = A::rx_skips() != skips;
            // Whether the beat that failed had read DR already is the DMA's
            // affair: the character is gone, or comes now, and nothing else does.
            pause(20u * streamed);
            uint8_t b = 0x5A;
            const bool first = !A::read_byte(b) || b == 0x5Au;
            const bool alone = !A::read_byte(b);
            A::clear_errors();
            Flow after{.total = 32, .salt = 72};
            none = {.total = 0};
            const bool whole = stream<A, B>(none, after, streamed);
            verdict("the consumer's look starts the ring again, where it was: the hole told, the next bytes whole",
                    told && first && alone && whole && near_rx_at() == at);
            if (!whole) {
                explain<A, B>(none, after);
            }
            finish<A, B>();
        }
    }
};

} // namespace brio
