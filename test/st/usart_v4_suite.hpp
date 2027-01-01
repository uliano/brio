/*
 * usart_v4_suite.hpp
 *
 * The test suite of ST's USART, version 4 (brio/st/usart_v4.hpp): one set of
 * letters for every chip that carries the block, and for its model on a PC.
 * It judges the driver against the block's description, the manual's (RM0444
 * chapter 33, RM0440 chapter 40, RM0481 chapter 56, the same text) and the
 * registers' (brio/st/regs/usart_v4.hpp), and it judges nothing else: not
 * the core that runs it, not its compiler, not the family's other drivers.
 * The low-power UART beside the block has a suite of its own
 * (test/st/lpuart_v4_suite.hpp).
 *
 * THE LINK is two instances of one chip, both of the full class, crossed: the
 * TX pad of each on the RX pad of the other. On the first of them RTS is
 * joined to CTS, and its CK pad is read back by the program, so it needs no
 * wire. On a board the joints are jumpers; on a PC they are SimPads::join().
 *
 * THE DESK is the type the suite is a template over, everything that is not
 * the block:
 *
 *     struct Desk {
 *         using Chip = ...;                  // the chip's table of its USARTs (UsartV4Chip)
 *         using Clock = ...;                 // the program's clock, running, and
 *         static constexpr Clock clock{};    // one object of it
 *         static constexpr uint8_t near = 1, far = 4;                  // the instances
 *         static constexpr UsartV4Pins<Chip::PinSel> near_pins{...}, far_pins{...};
 *         static constexpr Chip::PinSel near_cts{...}, near_rts{...};  // joined; or no pad at all
 *         static constexpr Chip::PinSel near_ck{...};                  // unconnected; or no pad
 *         static constexpr Chip::PinSpeed speed = ...;                 // what the wires can carry
 *         static constexpr Chip::KernelClock awake = ...;              // one that a Stop leaves
 *                                            // running, and that runs
 *         using NearTx = ..., NearRx = ..., FarTx = ..., FarRx = ...;  // DMA engines, or Chip::NoEngine
 *         static uint32_t cycles();          // a counter at Clock::hz, 32 bits, that
 *                                            // interrupts masked for long do not stop
 *         static void idle();                // one turn of a wait with no register in it
 *         using Console = ...;               // where print() goes
 *         static inline ... bench;           // a TestBench, or anything with its verdicts' verbs
 *     };
 *     using Suite = brio::UsartV4Suite<Desk>;
 *
 * The bus clock of both instances runs at Clock::hz, so a bit time is a
 * number of the desk's own cycles. The program binds Suite::near_isr() and
 * Suite::far_isr() to the two vectors and Suite::dma_isr() to every
 * channel's, calls Suite::letters() once and drives the bench's menu.
 *
 * HOW A VERDICT STAYS INDEPENDENT OF THE CORE. The core is slower than the
 * wire in some images and on some chips, so no letter needs it to be quick:
 *
 *  - frames go one at a time, or as many as the FIFO holds, the next one
 *    written when the last has been read;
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

#include "st/usart_v4.hpp"
#include "util/clock.hpp"
#include "util/dma_owner.hpp"
#include "util/print.hpp"

#include "usart_v4_tools.hpp"

namespace brio {

template <typename Desk>
class UsartV4Suite : UsartV4Tools<Desk> {
    using Tools = UsartV4Tools<Desk>;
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
    using Tools::us;
    using Tools::wait;
    using Tools::word;

    using C = typename Desk::Chip;
    using Regs = UsartV4Regs;
    using Cr1 = Regs::Cr1;
    using Cr2 = Regs::Cr2;
    using Cr3 = Regs::Cr3;
    /// The two ends' resources.
    using N = UsartV4<C, Desk::near>;
    using F = UsartV4<C, Desk::far>;
    static_assert(N::is_full && F::is_full, "the two ends are instances of the full class");

    using NearTxPad = typename C::template Pad<Desk::near_pins.tx>;
    using NearRxPad = typename C::template Pad<Desk::near_pins.rx>;
    using FarTxPad = typename C::template Pad<Desk::far_pins.tx>;
    using FarRxPad = typename C::template Pad<Desk::far_pins.rx>;

    static constexpr bool engines = Desk::NearTx::present;
    static_assert(engines == Desk::NearRx::present && engines == Desk::FarTx::present &&
                      engines == Desk::FarRx::present,
                  "the desk names all four DMA engines or none");
    static constexpr bool flow_pads = Desk::near_cts.valid() && Desk::near_rts.valid();
    static constexpr bool clock_pad = Desk::near_ck.valid();

    /// A bit time for frames read one by one, one for a stream through a
    /// transport, and one for what is watched on a pad: in cycles.
    static constexpr uint32_t stepped = 512;
    static constexpr uint32_t streamed = 1024;
    static constexpr uint32_t watched = 4096;
    static constexpr uint32_t frame_limit = 40u * watched + us(200);

public:
    UsartV4Suite() = delete;

    static void letters() {
        auto& b = Desk::bench;
        b.letter('a', "the registers after a reset, and what each verb writes", registers);
        b.letter('b', "what is refused while UE stands, and beside another mode", refusals);
        b.letter('c', "the divisor: both oversamplings and the prescaler, timed", rates);
        b.letter('d', "frames: every length, parity and stop, both ways", formats);
        b.letter('e', "the line: bit order, inversions, the pads swapped", line_shapes);
        b.letter('f', "the receiver's errors, each beside its character", receive_errors);
        b.letter('g', "the FIFOs: depth, thresholds, overrun and its disable", fifos);
        b.letter('h', "silence: the idle line, the receiver time-out, a character match", silence);
        b.letter('i', "mute mode, out by an idle line and by an address", mute);
        b.letter('j', "auto-baud, its four patterns", auto_baud);
        b.letter('k', "LIN: the break and its detector", lin);
        b.letter('l', "RTS and CTS, the driver enable", flow_control);
        b.letter('m', "the synchronous master, its clock read on the pad", synchronous);
        b.letter('n', "IrDA, both ways and in low power", infrared);
        b.letter('o', "a smartcard: guard time, a NACK, its retries", smartcard);
        b.letter('p', "the transport: a stream both ways", stream_both_ways);
        b.letter('q', "the transport in its other shapes", shapes);
        b.letter('r', "the transport's losses: a consumer that stops, a late vector, bad frames", losses);
        b.letter('s', "the transport on the DMA engines", on_engines);
        b.letter('t', "a rate changed under the transport", rate_changes);
        b.letter('u', "release(): what it leaves behind", releases);
        b.letter('v', "the wake-up flag, source by source", wake_flag);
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

    /// Both ends open on one line, each forgetting what the other's bring-up did
    /// to the wire.
    static bool open_both(const UsartV4Line& line) {
        return open_both(line, [] { return true; }, [] { return true; });
    }
    template <typename Near, typename Far>
    static bool open_both(const UsartV4Line& line, Near near_more, Far far_more) {
        const bool a = Tools::template open<N, Desk::near_pins>(line, near_more);
        const bool b = Tools::template open<F, Desk::far_pins>(line, far_more);
        const uint32_t bit = line.brr * usart_prescaler_divisor(line.prescaler);
        Tools::template quiet<N>(bit);
        Tools::template quiet<F>(bit);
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
    /// The two are not one instant: RXNE was measured from 2/64 of a bit
    /// before TC to 5/64 after it (docs/st/usart_v4.md, "The receiver's
    /// deferred report"), so a look at the receiver waits for more than that
    /// after TC. `streamed` cycles are a bit or more at the letters' rates and
    /// a quarter of one at `watched`, the slowest that asks: 16/64.
    template <typename R>
    static bool sent_all(uint32_t limit = 12u * frame_limit) {
        const bool sent = wait([] { return R::flag(UsartFlag::tc); }, limit);
        pause(streamed);
        return sent;
    }

    // =============================================================================
    // a - the registers
    // =============================================================================

    /// The registers a driver configures, as they stand.
    struct Words {
        uint32_t cr1, cr2, cr3, brr, gtpr, rtor, presc;
        bool operator==(const Words&) const = default;
    };
    static Words words() {
        auto& r = N::regs();
        const uint32_t cr1 = r.CR1, cr2 = r.CR2, cr3 = r.CR3, brr = r.BRR, gtpr = r.GTPR, rtor = r.RTOR, presc = r.PRESC;
        return {cr1, cr2, cr3, brr, gtpr, rtor, presc};
    }
    static bool wrote(const char* what, const Words& expected) {
        const Words w = words();
        verdict(what, w == expected);
        if (!(w == expected)) {
            say("CR1 ", hex(w.cr1), " CR2 ", hex(w.cr2), " CR3 ", hex(w.cr3), " BRR ", hex(w.brr), " GTPR ", hex(w.gtpr),
                " RTOR ", hex(w.rtor), " PRESC ", hex(w.presc));
        }
        return w == expected;
    }
    static void fresh() {
        N::bus_clock(true);
        N::reset();
    }

    /// The wake from Stop is a feature of the instance: the verb refuses, and
    /// writes nothing, where the chip's table gives it no wake line.
    static constexpr bool wakes = N::exti_line != 0xFFu;
    static bool wake(UsartWakeSource s) { return N::wake_from_stop(s) == wakes; }

    static void registers() {
        fresh();
        constexpr Words reset{Cr1::reg.reset, Cr2::reg.reset, Cr3::reg.reset, Regs::Brr::reg.reset,
                              Regs::Gtpr::reg.reset, Regs::Rtor::reg.reset, Regs::Presc::reg.reset};
        wrote("after a reset pulse every control register holds its reset value", reset);
        verdict("and the status says an empty transmitter and an empty receiver",
                (N::status() & (Regs::Isr::reg.reset | UsartFlag::rxne | UsartFlag::busy | errors)) == Regs::Isr::reg.reset);

        constexpr uint32_t both_ends = Cr1::te | Cr1::re;
        bool ok = N::configure({.bits = UartBits::nine, .parity = UartParity::odd, .stop_bits = 2}, 0x1234);
        Words w = reset;
        w.cr1 = both_ends | Cr1::m0 | Cr1::pce | Cr1::ps;
        w.cr2 = Cr2::stop.of(2);
        w.brr = 0x1234;
        wrote("configure(): 9 bits, odd parity, 2 stop bits", w);
        ok = N::one_bit_sampling(true) && N::prescaler(UsartPrescaler::div16) && N::msb_first(true) && ok;
        ok = N::configure({.bits = UartBits::seven, .parity = UartParity::even}, 0xFEDC) && ok;
        w.cr1 = both_ends | Cr1::m1 | Cr1::pce;
        w.cr2 = 0;
        w.brr = 0xFEDC;
        wrote("configure(): 7 bits, even parity, 1 stop bit, nothing left of the frame before", w);
        ok = N::configure({}, 0x0100) && ok;
        w.cr1 = both_ends;
        w.brr = 0x0100;

        ok = N::oversampling(true) && N::fifo(true) && N::character_match(0x5A) &&
             N::mute_mode({.wake = MuteWake::address_mark, .address_7bit = true, .address = 0xA5}) &&
             N::driver_enable({.assertion = 17, .deassertion = 9, .active_low = true}) && ok;
        w.cr1 |= Cr1::over8 | Cr1::fifoen | Cr1::mme | Cr1::wake | Cr1::deat.of(17) | Cr1::dedt.of(9);
        w.cr2 = Cr2::add.of(0xA5) | Cr2::addm7;
        w.cr3 = Cr3::dem | Cr3::dep;
        wrote("OVER8, the FIFO, mute mode and its address, the driver enable and its times", w);
        verdict("and they read back", N::oversampling() && N::fifo() && !N::swap() && !N::half_duplex());

        ok = N::swap(true) && N::invert(true, false, true) && N::msb_first(true) && N::receiver_timeout_enable(true) &&
             N::receiver_timeout(0xABCDE) && N::block_length(0x42) && N::auto_baud(AutoBaudMode::frame_7f) && ok;
        w.cr2 |= Cr2::swap | Cr2::txinv | Cr2::datainv | Cr2::msbfirst | Cr2::rtoen | Cr2::abren | Cr2::abrmod.of(2);
        w.rtor = 0xABCDEu | Regs::Rtor::blen.of(0x42);
        wrote("the pads swapped, the inversions, the bit order, the time-out, the block length, auto-baud", w);
        verdict("the time-out reads back", N::receiver_timeout() == 0xABCDEu);

        ok = N::one_bit_sampling(true) && N::overrun_disable(true) && N::flow_control(true, true) &&
             N::fifo_thresholds(UartFifoThreshold::three_quarters, UartFifoThreshold::quarter) &&
             N::prescaler(UsartPrescaler::div12) && N::guard_time(0x77) &&
             wake(UsartWakeSource::receive_ready) && ok;
        w.cr1 |= wakes ? Cr1::uesm : 0u;
        w.cr3 |= Cr3::onebit | Cr3::ovrdis | Cr3::rtse | Cr3::ctse | Cr3::rxftcfg.of(3) | Cr3::txftcfg.of(1) |
                 (wakes ? Cr3::wufie | Cr3::wus.of(3) : 0u);
        w.presc = 6;
        w.gtpr = Regs::Gtpr::gt.of(0x77);
        wrote("one sample a bit, no overrun, RTS and CTS, the thresholds, the prescaler, the guard time, the wake", w);

        // A second value over the first: no bit of the first may stay, so every
        // field takes a code that lacks a bit its first one had.
        ok = N::fifo_thresholds(UartFifoThreshold::seven_eighths, UartFifoThreshold::half) &&
             wake(UsartWakeSource::start_bit) && N::auto_baud(AutoBaudMode::falling_edges) &&
             N::block_length(0x21) && N::receiver_timeout(0x12345) && N::guard_time(0x18) &&
             N::prescaler(UsartPrescaler::div6) &&
             N::driver_enable({.assertion = 4, .deassertion = 6, .active_low = false}) &&
             N::invert(false, true, false) && N::character_match(0x3C) && ok;
        w.cr1 = (w.cr1 & ~(Cr1::deat | Cr1::dedt)) | Cr1::deat.of(4) | Cr1::dedt.of(6);
        w.cr2 = (w.cr2 & ~(Cr2::abrmod | Cr2::txinv | Cr2::datainv | Cr2::add)) | Cr2::abrmod.of(1) | Cr2::rxinv |
                Cr2::add.of(0x3C);
        w.cr3 = (w.cr3 & ~(Cr3::rxftcfg | Cr3::txftcfg | Cr3::wus | Cr3::dep)) | Cr3::rxftcfg.of(4) | Cr3::txftcfg.of(2) |
                (wakes ? Cr3::wus.of(2) : 0u);
        w.presc = 3;
        w.gtpr = Regs::Gtpr::gt.of(0x18);
        w.rtor = 0x12345u | Regs::Rtor::blen.of(0x21);
        wrote("a second value over each leaves nothing of the first", w);

        ok = N::oversampling(false) && N::fifo(false) && N::mute_mode_off() && N::driver_enable_off() && N::swap(false) &&
             N::invert(false, false, false) && N::msb_first(false) && N::receiver_timeout_enable(false) &&
             N::auto_baud_off() && N::one_bit_sampling(false) && N::overrun_disable(false) &&
             N::flow_control(false, false) && wake(UsartWakeSource::none) &&
             N::prescaler(UsartPrescaler::div1) && ok;
        w.cr1 &= ~(Cr1::over8 | Cr1::fifoen | Cr1::mme | Cr1::uesm);
        w.cr2 = Cr2::add.of(0x3C) | Cr2::addm7;
        w.cr3 = Cr3::rxftcfg.of(4) | Cr3::txftcfg.of(2);
        w.presc = 0;
        wrote("each taken back leaves the others", w);

        fresh();
        ok = N::configure({}, 0x0100) && N::lin({.break_11bit = true, .break_interrupt = true}) && ok;
        w = reset;
        w.cr1 = both_ends;
        w.brr = 0x0100;
        w.cr2 = Cr2::linen | Cr2::lbdl | Cr2::lbdie;
        wrote("LIN", w);
        ok = N::lin_off() &&
             N::synchronous({.clock_idle_high = true, .sample_second_edge = true, .last_bit_clock = true}) && ok;
        w.cr2 = Cr2::lbdl | Cr2::clken | Cr2::cpol | Cr2::cpha | Cr2::lbcl;
        wrote("the synchronous master", w);
        ok = N::synchronous_off() && N::guard_time(0x33) && N::irda({.low_power = true, .prescaler = 0x9C}) && ok;
        w.cr2 &= ~Cr2::clken;
        w.cr3 = Cr3::iren | Cr3::irlp;
        w.gtpr = Regs::Gtpr::gt.of(0x33) | 0x9Cu;
        wrote("IrDA", w);
        ok = N::irda_off() && N::half_duplex(true) && ok;
        w.cr3 = Cr3::hdsel;
        wrote("the single wire", w);
        ok = N::half_duplex(false) &&
             N::smartcard({.nack = true, .retries = 5, .guard_time = 0x21, .clock_prescaler = 19, .clock_output = true,
                           .block_length = 0x10}) && ok;
        w.cr2 |= Cr2::stop.of(3) | Cr2::clken;
        w.cr3 = Cr3::scen | Cr3::nack | Cr3::scarcnt.of(5);
        w.gtpr = Regs::Gtpr::gt.of(0x21) | 19u;
        w.rtor = Regs::Rtor::blen.of(0x10);
        wrote("the smartcard", w);
        ok = N::smartcard({.nack = false, .retries = 2, .guard_time = 0x12, .clock_prescaler = 6,
                           .receive_half_stop = true, .block_length = 0x08}) && ok;
        w.cr2 = (w.cr2 & ~(Cr2::stop | Cr2::clken)) | Cr2::stop.of(1);
        w.cr3 = Cr3::scen | Cr3::scarcnt.of(2);
        w.gtpr = Regs::Gtpr::gt.of(0x12) | 6u;
        w.rtor = Regs::Rtor::blen.of(0x08);
        wrote("another over it", w);
        ok = N::smartcard_off() && N::stop_bits(UartStop::one_and_half) && N::stop_bits(UartStop::two) && ok;
        w.cr2 = (w.cr2 & ~(Cr2::stop | Cr2::clken)) | Cr2::stop.of(2);
        w.cr3 = 0;
        w.gtpr = 0;
        wrote("and out of it", w);

        N::interrupts(UsartInterrupt::idle | UsartInterrupt::character_match, true);
        N::rxne_interrupt(true);
        N::txe_interrupt(true);
        N::error_interrupt(true);
        N::cts_interrupt(true);
        N::rx_threshold_interrupt(true);
        N::tx_threshold_interrupt(true);
        N::dma_transmit(true);
        N::dma_receive(true);
        w.cr1 |= Cr1::idleie | Cr1::cmie | Cr1::rxneie | Cr1::txeie;
        w.cr3 = Cr3::eie | Cr3::ctsie | Cr3::rxftie | Cr3::txftie | Cr3::dmat | Cr3::dmar;
        wrote("the interrupt enables and the two DMA requests", w);
        N::interrupts(UsartInterrupt::idle, false);
        N::rxne_interrupt(false);
        N::rx_watch_interrupts(false);
        N::tx_threshold_interrupt(false);
        N::dma_transmit(false);
        N::cts_interrupt(false);
        w.cr1 &= ~(Cr1::idleie | Cr1::rxneie);
        w.cr3 = Cr3::dmar;
        wrote("and each taken back", w);
        verdict("the transmitter's enable reads back", N::txe_interrupt());
        N::txe_interrupt(false);
        verdict("both ways", !N::txe_interrupt());
        N::rx_request_restart();
        verdict("a request restarted stands again", (N::regs().CR3 & Cr3::dmar) != 0u);
        N::rx_watch_interrupts(true);
        verdict("the receive engine's watch is the errors and the threshold",
                N::regs().CR3 == (Cr3::dmar | Cr3::eie | Cr3::rxftie));
        verdict("no verb refused", ok);
        N::reset();
        wrote("a reset pulse takes all of it back", reset);
        N::bus_clock(false);
    }

    // =============================================================================
    // b - the refusals
    // =============================================================================

    static void refusals() {
        // While UE stands: every field 33.8 calls "can only be written when the
        // USART is disabled".
        fresh();
        (void)N::configure({}, 0x0200);
        N::enable(true);
        const Words before = words();
        const bool taken = N::configure({.stop_bits = 2}, 0x0300) || N::stop_bits(UartStop::two) || N::oversampling(true) ||
                           N::fifo(true) || N::fifo_thresholds(UartFifoThreshold::half, UartFifoThreshold::half) ||
                           N::mute_mode({}) || N::mute_mode_off() || N::character_match('x') || N::driver_enable({}) ||
                           N::driver_enable_off() || N::swap(true) || N::invert(true, true, true) || N::msb_first(true) ||
                           N::lin({}) || N::lin_off() || N::synchronous({}) || N::synchronous_off() ||
                           N::receiver_timeout_enable(true) || N::auto_baud(AutoBaudMode::start_bit) ||
                           N::auto_baud_off() || N::half_duplex(true) || N::one_bit_sampling(true) ||
                           N::overrun_disable(true) || N::flow_control(true, true) || N::smartcard({}) ||
                           N::smartcard_off() || N::irda({}) || N::irda_off() ||
                           N::wake_from_stop(UsartWakeSource::start_bit) || N::prescaler(UsartPrescaler::div2) ||
                           N::guard_time(1);
        verdict("with UE set every verb of a locked field refuses", !taken);
        wrote("and none of them writes", before);
        verdict("the time-out's length and the block's are free (33.8.7)",
                N::receiver_timeout(77) && N::block_length(3) && N::regs().RTOR == (77u | Regs::Rtor::blen.of(3)));
        N::enable(false);

        // The modes the manual keeps apart (33.5.13 to 33.5.18, 33.8.1).
        const auto over = [](auto setup) {
            N::reset();
            (void)N::configure({}, 0x0200);
            return setup();
        };
        bool kept = true;
        const auto apart = [&](const char* what, bool ok) {
            kept = kept && ok;
            if (!ok) {
                say("not kept apart: ", what);
            }
        };
        const LinConfig a_lin{};
        const SyncConfig a_sync{};
        const IrdaConfig an_irda{};
        const SmartcardConfig a_card{};
        apart("LIN on 9 bits", over([&] { return N::configure({.bits = UartBits::nine}, 512) && !N::lin(a_lin); }));
        apart("LIN on 7 bits", over([&] { return N::configure({.bits = UartBits::seven}, 512) && !N::lin(a_lin); }));
        apart("LIN on 2 stops", over([&] { return N::configure({.stop_bits = 2}, 512) && !N::lin(a_lin); }));
        apart("LIN, OVER8", over([&] { return N::oversampling(true) && !N::lin(a_lin); }));
        apart("LIN, the FIFO", over([&] { return N::fifo(true) && !N::lin(a_lin); }));
        apart("LIN, the clock", over([&] { return N::synchronous(a_sync) && !N::lin(a_lin); }));
        apart("LIN, the single wire", over([&] { return N::half_duplex(true) && !N::lin(a_lin); }));
        apart("LIN, IrDA", over([&] { return N::irda(an_irda) && !N::lin(a_lin); }));
        apart("LIN, a smartcard", over([&] { return N::smartcard(a_card) && N::stop_bits(UartStop::one) && !N::lin(a_lin); }));
        apart("the FIFO, LIN", over([&] { return N::lin(a_lin) && !N::fifo(true); }));
        apart("the clock, LIN", over([&] { return N::lin(a_lin) && !N::synchronous(a_sync); }));
        apart("the single wire, LIN", over([&] { return N::lin(a_lin) && !N::half_duplex(true); }));
        apart("IrDA, LIN", over([&] { return N::lin(a_lin) && !N::irda(an_irda); }));
        apart("a smartcard, LIN", over([&] { return N::lin(a_lin) && !N::smartcard(a_card); }));
        apart("the FIFO, IrDA", over([&] { return N::irda(an_irda) && !N::fifo(true); }));
        apart("the clock, IrDA", over([&] { return N::irda(an_irda) && !N::synchronous(a_sync); }));
        apart("the single wire, IrDA", over([&] { return N::irda(an_irda) && !N::half_duplex(true); }));
        apart("a smartcard, IrDA", over([&] { return N::irda(an_irda) && !N::smartcard(a_card); }));
        apart("IrDA, the FIFO", over([&] { return N::fifo(true) && !N::irda(an_irda); }));
        apart("IrDA on 2 stops", over([&] { return N::stop_bits(UartStop::two) && !N::irda(an_irda); }));
        apart("IrDA, the clock", over([&] { return N::synchronous(a_sync) && !N::irda(an_irda); }));
        apart("IrDA, the single wire", over([&] { return N::half_duplex(true) && !N::irda(an_irda); }));
        apart("IrDA, a smartcard", over([&] { return N::smartcard(a_card) && N::stop_bits(UartStop::one) && !N::irda(an_irda); }));
        apart("the clock, the single wire", over([&] { return N::half_duplex(true) && !N::synchronous(a_sync); }));
        apart("the clock, a smartcard", over([&] { return N::smartcard(a_card) && !N::synchronous(a_sync); }));
        apart("the single wire, the clock", over([&] { return N::synchronous(a_sync) && !N::half_duplex(true); }));
        apart("the single wire, a smartcard", over([&] { return N::smartcard(a_card) && !N::half_duplex(true); }));
        apart("a smartcard, the single wire", over([&] { return N::half_duplex(true) && !N::smartcard(a_card); }));
        verdict("a mode beside one the manual keeps from it is refused, in either order", kept);

        // A value the block does not have.
        verdict("no such value: a stop length, a threshold, a prescaler",
                over([] {
                    return !N::configure({.stop_bits = 3}, 512) && !N::configure({.stop_bits = 0}, 512) &&
                           !N::fifo_thresholds(static_cast<UartFifoThreshold>(6), UartFifoThreshold::half) &&
                           !N::fifo_thresholds(UartFifoThreshold::half, static_cast<UartFifoThreshold>(7)) &&
                           !N::prescaler(static_cast<UsartPrescaler>(12));
                }));
        verdict("a time-out past 24 bits, a driver time past 31",
                !N::receiver_timeout(0x0100'0000u) && N::receiver_timeout(0x00FF'FFFFu) &&
                    !N::driver_enable({.assertion = 32}) && !N::driver_enable({.deassertion = 32}));
        verdict("IrDA with no prescaler, a smartcard's eighth try, its clock without a prescaler or past 31",
                !N::irda({.prescaler = 0}) && !N::smartcard({.retries = 8}) && !N::smartcard({.clock_output = true}) &&
                    !N::smartcard({.clock_prescaler = 32}));
        verdict("auto-baud with BRR empty, or no pattern named",
                N::configure({}, 0) && !N::auto_baud(AutoBaudMode::start_bit) && N::configure({}, 512) &&
                    !N::auto_baud(AutoBaudMode::off));
        N::reset();
        N::bus_clock(false);

        // The arithmetic, on the manual's own examples (33.5.7) and at its edges.
        verdict("9600 baud from 8 MHz is 0x341, and 0x681 under OVER8",
                usart_brr(8'000'000, 9600) == 0x341u && usart_brr_over8(8'000'000, 9600) == 0x681u + 0u);
        verdict("921600 from 48 MHz is 0x34, and 0x64 under OVER8",
                usart_brr(48'000'000, 921'600) == 0x34u && usart_brr_over8(48'000'000, 921'600) == 0x64u);
        // 2 x 16 MHz / 460800 is 69.44 and / 465116 is 68.80: the nearest whole
        // number of the two is 69, which OVER8 does not hold (BRR[3] is clear).
        verdict("under OVER8 the divisor is the nearest even one, above and below an odd",
                usart_brr_over8(16'000'000, 460'800) == 0x43u && usart_brr_over8(16'000'000, 465'116) == 0x42u);
        verdict("USARTDIV runs from 16 to 65535 and no further",
                usart_brr(16'000'000, 1'000'000) == 16u && !usart_brr(15'000'000, 1'000'000) &&
                    usart_brr(65'535'000, 1000) == 65'535u && !usart_brr(65'536'000, 1000) &&
                    usart_brr_over8(8'000'000, 1'000'000) == 16u && !usart_brr_over8(7'000'000, 1'000'000) &&
                    !usart_brr_over8(33'000'000, 1000) && !usart_brr(0, 9600) && !usart_brr(8'000'000, 0) &&
                    !usart_brr_over8(0, 9600) && !usart_brr_over8(8'000'000, 0));
        verdict("and what a divisor gives reads back",
                usart_actual_baud(48'000'000, 0x34) == 923'076u && usart_actual_baud_over8(48'000'000, 0x64) == 923'076u &&
                    usart_actual_baud(48'000'000, 0) == 0u && usart_actual_baud_over8(48'000'000, 0) == 0u &&
                    usart_min_hz(9600) == 153'600u && usart_min_hz_over8(9600) == 76'800u &&
                    usart_kernel_hz(48'000'000, UsartPrescaler::div256) == 187'500u);
    }

    // =============================================================================
    // c - the baud generator, timed
    // =============================================================================

    /// Eight frames, from the start of the second to the end of the ninth: from
    /// TXFNF's rise, when a frame leaves the full FIFO, to TC.
    static bool eight_frames(const UsartV4Line& line, uint32_t bit, Lapse& t, typename C::KernelClock from = C::KernelClock::pclk) {
        const bool ok = Tools::template open<N, Desk::near_pins>(line, [from] { return N::kernel_clock(from) && N::kernel_clock() == from; });
        (void)wait([] { return N::flag(UsartFlag::teack); }, 100u * bit);
        // A core slower than the wire never fills the FIFO: the count ends it.
        for (uint32_t i = 0; i < 64u && N::flag(UsartFlag::txfnf); ++i) {
            N::write_data(static_cast<uint8_t>(i * 37u));
        }
        Instant second, end;
        const bool seen = ok && rise([] { return N::flag(UsartFlag::txfnf); }, second, 24u * bit + us(50)) &&
                          rise([] { return N::flag(UsartFlag::tc); }, end, 100u * bit + us(50));
        (void)sent_all<N>(400u * bit + us(50));
        Tools::template close<N, Desk::near_pins>();
        if (seen) {
            t = lapse(second, end);
        }
        return seen;
    }

    static void rates() {
        struct Rate {
            const char* name;
            uint32_t brr;
            bool over8;
            UsartPrescaler prescaler;
            uint32_t half_bits;   ///< two bit times in cycles, a whole number under OVER8 too
        };
        constexpr Rate table[] = {
            {"USARTDIV 16, the smallest", 16, false, UsartPrescaler::div1, 32},
            {"USARTDIV 208", 208, false, UsartPrescaler::div1, 416},
            {"USARTDIV 833", 833, false, UsartPrescaler::div1, 1666},
            {"USARTDIV 9217", 9217, false, UsartPrescaler::div1, 18434},
            {"OVER8, USARTDIV 16", 16, true, UsartPrescaler::div1, 16},
            {"OVER8, USARTDIV 1666", 0x681, true, UsartPrescaler::div1, 1666},
            {"OVER8, USARTDIV 4110", 0x1007, true, UsartPrescaler::div1, 4110},
            {"the prescaler at 2", 200, false, UsartPrescaler::div2, 800},
            {"the prescaler at 4", 100, false, UsartPrescaler::div4, 800},
            {"the prescaler at 6", 100, false, UsartPrescaler::div6, 1200},
            {"the prescaler at 8", 100, false, UsartPrescaler::div8, 1600},
            {"the prescaler at 10", 100, false, UsartPrescaler::div10, 2000},
            {"the prescaler at 12", 100, false, UsartPrescaler::div12, 2400},
            {"the prescaler at 16", 100, false, UsartPrescaler::div16, 3200},
            {"the prescaler at 32", 50, false, UsartPrescaler::div32, 3200},
            {"the prescaler at 64", 20, false, UsartPrescaler::div64, 2560},
            {"the prescaler at 128", 20, false, UsartPrescaler::div128, 5120},
            {"the prescaler at 256", 20, false, UsartPrescaler::div256, 10240},
        };
        uint32_t judged = 0;
        for (const Rate& r : table) {
            Lapse t;
            const UsartV4Line line{.brr = r.brr, .over8 = r.over8, .prescaler = r.prescaler};
            if (!eight_frames(line, r.half_bits / 2u + 1u, t)) {
                say(r.name, ": this core does not fill the FIFO before the wire empties it");
                continue;
            }
            // Eight frames of ten bits, and the flags within two periods of the
            // prescaled clock of the edges they tell.
            const uint32_t expected = 40u * r.half_bits;
            const uint32_t edge = 2u * usart_prescaler_divisor(r.prescaler) + 4u;
            timed(r.name, t, expected - edge, expected + edge);
            ++judged;
        }
        Desk::bench.at_least("rates slow enough for this core", judged, 6u);

        // Another kernel clock, an oscillator of the chip's own: the 2 % is more
        // than one that ST has trimmed is off at a desk's temperature.
        constexpr uint32_t other = C::template kernel_clock_hz<typename Desk::Clock>(Desk::awake);
        constexpr uint32_t brr = 256;
        constexpr uint32_t expected = static_cast<uint32_t>(uint64_t{80u * brr} * hz / other);
        Lapse t;
        if (eight_frames({.brr = brr}, expected / 80u + 1u, t, Desk::awake)) {
            timed("USARTDIV 256 of the clock that a Stop leaves running", t, expected - expected / 50u, expected + expected / 50u);
        } else {
            say("the other kernel clock: this core does not fill the FIFO in time");
        }
    }

    // =============================================================================
    // d, e - the frames
    // =============================================================================

    static constexpr uint32_t word_bits(const UartFormat& f) { return static_cast<uint32_t>(f.bits); }
    /// What RDR shows for a word written: the parity in the top bit (33.5.12).
    static constexpr uint16_t received(uint16_t v, const UartFormat& f) {
        const uint32_t bits = word_bits(f);
        if (f.parity == UartParity::none) {
            return static_cast<uint16_t>(v & ((1u << bits) - 1u));
        }
        const uint32_t data = v & ((1u << (bits - 1u)) - 1u);
        const bool odd = (std::popcount(data) & 1) != 0;
        return static_cast<uint16_t>(data | (odd != (f.parity == UartParity::odd) ? 1u << (bits - 1u) : 0u));
    }
    /// Twelve words each way, one at a time. The first two are all zeros and all
    /// ones.
    template <typename From, typename To>
    static uint32_t crossed(const UartFormat& f) {
        uint32_t right = 0;
        for (uint32_t i = 0; i < 12u; ++i) {
            const uint16_t v = i == 0u ? 0u : i == 1u ? 0x1FFu : static_cast<uint16_t>(word(i) & 0x1FFu);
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
        for (const UartBits bits : {UartBits::eight, UartBits::nine, UartBits::seven}) {
            for (const UartParity parity : {UartParity::none, UartParity::even, UartParity::odd}) {
                for (const uint8_t stops : {uint8_t{1}, uint8_t{2}}) {
                    const UartFormat f{bits, parity, stops};
                    const bool ok = open_both({.format = f, .brr = stepped, .fifo = stops == 1u});
                    const uint32_t there = crossed<N, F>(f);
                    const uint32_t back = crossed<F, N>(f);
                    verdict(ok && there == 12u && back == 12u ? "frames whole both ways" : "frames NOT whole", ok && there == 12u && back == 12u);
                    if (there != 12u || back != 12u) {
                        say(word_bits(f), " bits, parity ", static_cast<uint32_t>(parity), ", stop ", stops);
                    }
                    close_both();
                }
            }
        }
        // Eight frames one after another out of the FIFO, both ends at once.
        const bool ok = open_both({.brr = stepped});
        for (uint32_t i = 0; i < 8u; ++i) {
            (void)Tools::template put<N>(byte(i), frame_limit);
            (void)Tools::template put<F>(byte(100u + i), frame_limit);
        }
        uint32_t right = 0;
        for (uint32_t i = 0; i < 8u; ++i) {
            right += Tools::template get<F>(frame_limit) == Got{byte(i), 0u, true};
            right += Tools::template get<N>(frame_limit) == Got{byte(100u + i), 0u, true};
        }
        verdict("eight frames each way at once, back to back", ok && right == 16u);
        close_both();

        // OVER8 and one sample a bit, the two other ways to read a bit.
        const bool eighths = open_both({.brr = stepped, .over8 = true}, [] { return N::one_bit_sampling(true); },
                                       [] { return true; });
        verdict("the same under OVER8, one end with one sample a bit",
                eighths && crossed<N, F>({}) == 12u && crossed<F, N>({}) == 12u);
        close_both();
    }

    static constexpr uint16_t reversed(uint16_t v, uint32_t bits) {
        uint32_t r = 0;
        for (uint32_t i = 0; i < bits; ++i) {
            r |= ((v >> i) & 1u) << (bits - 1u - i);
        }
        return static_cast<uint16_t>(r);
    }

    static void line_shapes() {
        const UartFormat plain{};
        bool ok = open_both({.brr = stepped}, [] { return N::msb_first(true); }, [] { return F::msb_first(true); });
        verdict("the most significant bit first at both ends", ok && crossed<N, F>(plain) == 12u && crossed<F, N>(plain) == 12u);
        close_both();
        ok = open_both({.brr = stepped}, [] { return N::msb_first(true); }, [] { return true; });
        verdict("at one end only, the word arrives reversed",
                ok && cross<N, F>(0xB2) == Got{reversed(0xB2, 8), 0u, true} &&
                    cross<F, N>(0x1C) == Got{reversed(0x1C, 8), 0u, true});
        close_both();
        const UartFormat checked{.bits = UartBits::nine, .parity = UartParity::even};
        ok = open_both({.format = checked, .brr = stepped}, [] { return N::msb_first(true) && N::invert(false, false, true); },
                       [] { return F::msb_first(true) && F::invert(false, false, true); });
        verdict("the data inverted and reversed with a parity bit, whole", ok && crossed<N, F>(checked) == 12u && crossed<F, N>(checked) == 12u);
        close_both();
        ok = open_both({.brr = stepped}, [] { return N::invert(false, false, true); }, [] { return true; });
        verdict("the data inverted at one end only, the word arrives complemented",
                ok && cross<N, F>(0xB2) == Got{0x4D, 0u, true} && cross<F, N>(0x1C) == Got{0xE3, 0u, true});
        close_both();
        ok = open_both({.brr = stepped, .invert = true});
        verdict("the line inverted at both ends", ok && crossed<N, F>(plain) == 12u && crossed<F, N>(plain) == 12u);
        verdict("rests low", !NearTxPad::read() && !FarTxPad::read());
        close_both();
        ok = open_both({.brr = stepped, .swap = true});
        verdict("TX and RX exchanged at both ends", ok && crossed<N, F>(plain) == 12u && crossed<F, N>(plain) == 12u);
        close_both();
    }

    // =============================================================================
    // f - the receiver's errors
    // =============================================================================

    /// The far end sends nine bits without parity, whose last one is, for a near
    /// end of eight, the stop bit, and for one of eight and a parity, the parity.
    static constexpr UartFormat nine_bits{.bits = UartBits::nine};
    static constexpr UartFormat even_parity{.bits = UartBits::nine, .parity = UartParity::even};
    static uint16_t with_parity(uint8_t v, bool good) {
        return static_cast<uint16_t>(v | (((std::popcount(v) & 1) != 0) == good ? 0x100u : 0u));
    }
    static uint16_t with_stop(uint8_t v, bool good) { return static_cast<uint16_t>(v | (good ? 0x100u : 0u)); }

    template <auto near_pins = Desk::near_pins, typename More>
    static bool open_unlike(const UartFormat& near, bool fifo, More more) {
        bool ok = Tools::template open<N, near_pins>({.format = near, .brr = stepped, .fifo = fifo}, more);
        ok = Tools::template open<F, Desk::far_pins>({.format = nine_bits, .brr = stepped}) && ok;
        Tools::template quiet<N>(stepped);
        Tools::template quiet<F>(stepped);
        return ok;
    }

    static void receive_errors() {
        const auto none = [] { return true; };
        constexpr uint8_t bad = 0b0011'0100;   // which of eight frames are spoiled
        for (const bool fifo : {true, false}) {
            for (const bool framing : {false, true}) {
                const bool ok = open_unlike(framing ? UartFormat{} : even_parity, fifo, none);
                uint32_t right = 0;
                const auto expected = [&](uint32_t i) {
                    const bool good = ((bad >> i) & 1u) == 0u;
                    const uint16_t sent = framing ? with_stop(byte(i), good) : with_parity(byte(i), good);
                    return Got{framing ? uint16_t{byte(i)} : sent, good ? 0u : framing ? UsartFlag::fe : UsartFlag::pe, true};
                };
                const auto send = [&](uint32_t i) {
                    const bool good = ((bad >> i) & 1u) == 0u;
                    (void)Tools::template put<F>(framing ? with_stop(byte(i), good) : with_parity(byte(i), good), frame_limit);
                };
                for (uint32_t i = 0; i < 8u; ++i) {
                    send(i);
                    if (!fifo) {
                        right += Tools::template get<N>(frame_limit) == expected(i);
                    }
                }
                if (fifo) {                      // all eight waiting, then read
                    (void)sent_all<F>();
                    for (uint32_t i = 0; i < 8u; ++i) {
                        right += Tools::template get<N>(frame_limit) == expected(i);
                    }
                }
                verdict(framing ? "a stop bit at zero is FE" : "a wrong parity is PE",
                        fifo ? ", beside its own character of the eight in the FIFO" : ", beside its character",
                        ok && right == 8u);
                close_both();
            }
        }

        const bool ok = open_both({.brr = stepped});
        F::send_break();
        // No sentence says SBKF stands at the first look after the request, nor
        // RWU and TXFNF after theirs (letters i and g): each has a bit's time.
        const bool standing = wait([] { return F::flag(UsartFlag::sbkf); }, stepped);
        const Got g = Tools::template get<N>(frame_limit);
        verdict("a break is a character of zeros with FE", ok && standing && g == Got{0, UsartFlag::fe, true});
        verdict("SBKF falls when it is over", wait([] { return !F::flag(UsartFlag::sbkf); }, 8u * stepped + us(20)));
        verdict("and the frame after it is whole", cross<F, N>(0x69) == Got{0x69, 0u, true});
        // A break goes before what waits in the FIFO (33.5.5): behind the frame
        // on its way, or ahead of all when none is yet.
        for (const uint8_t v : {uint8_t{0x11}, uint8_t{0x22}, uint8_t{0x33}, uint8_t{0x44}}) {
            F::write_data(v);
        }
        F::send_break();
        uint32_t breaks = 0, at = 0, right = 0;
        for (uint32_t i = 0; i < 5u; ++i) {
            const Got next = Tools::template get<N>(frame_limit);
            if ((next.flags & UsartFlag::fe) != 0u) {
                ++breaks;
                at = i;
            } else {
                right += next.word == 0x11u * (i + 1u - breaks) && next.flags == 0u;
            }
        }
        verdict("a break asked for behind four characters loses none of them", breaks == 1u && right == 4u);
        Desk::bench.at_most("characters that went before it", at, 1u);
        close_both();
    }

    // =============================================================================
    // g - the FIFOs
    // =============================================================================

    static void fifos() {
        constexpr uint8_t places[] = {1, 2, 4, 6, 7, 8};   // CR3's codes in characters (33.8.4)
        // The receiver: RXFT at its threshold and not before, whatever the code.
        uint32_t right = 0;
        for (uint8_t code = 0; code < 6u; ++code) {
            const bool ok = open_both({.brr = stepped}, [code] {
                return N::fifo_thresholds(static_cast<UartFifoThreshold>(code), UartFifoThreshold::none);
            }, [] { return true; });
            uint32_t steps = 0;
            for (uint32_t n = 1; n <= 8u; ++n) {
                (void)Tools::template put<F>(byte(n), frame_limit);
                (void)sent_all<F>();
                steps += N::flag(UsartFlag::rxft) == (n >= places[code]);
            }
            right += ok && steps == 8u;
            if (steps != 8u) {
                say("RXFTCFG ", code, ": ", steps, " of 8 steps");
            }
            close_both();
        }
        verdict("RXFT rises with the character its code names, all six", right == 6u);

        // Its depth: RXFF, then the overrun, which takes the newest.
        for (const bool fifo : {true, false}) {
            const uint32_t depth = fifo ? 9u : 1u;
            const bool ok = open_both({.brr = stepped, .fifo = fifo});
            for (uint32_t n = 0; n < depth; ++n) {
                (void)Tools::template put<F>(byte(n), frame_limit);
            }
            (void)sent_all<F>();
            const uint32_t s = N::status();
            const bool full = (s & UsartFlag::ore) == 0u && (!fifo || (s & UsartFlag::rxff) != 0u);
            for (uint32_t n = 0; n < 3u; ++n) {
                (void)Tools::template put<F>(byte(50u + n), frame_limit);
            }
            (void)sent_all<F>();
            const bool over = N::flag(UsartFlag::ore);
            N::clear_flags(UsartClear::ore);
            const bool cleared = !N::flag(UsartFlag::ore);
            uint32_t kept = 0;
            for (uint32_t n = 0; n < depth; ++n) {
                kept += Tools::template get<N>(us(5)) == Got{byte(n), 0u, true};
            }
            verdict(fifo ? "nine characters wait in the FIFO and RDR, and no tenth"
                         : "one character waits in RDR, and no second",
                    ok && full && over && cleared && kept == depth && !N::flag(UsartFlag::rxne));
            if (kept != depth || !full) {
                say("status ", hex(s), ", kept ", kept);
            }
            verdict("and the next one is whole", cross<F, N>(0x3C) == Got{0x3C, 0u, true});
            close_both();
        }
        {
            const bool ok = open_both({.brr = stepped}, [] { return N::overrun_disable(true); }, [] { return true; });
            for (uint32_t n = 0; n < 4u; ++n) {
                (void)Tools::template put<F>(byte(n), frame_limit);
            }
            (void)sent_all<F>();
            const bool silent = !N::flag(UsartFlag::ore);
            verdict("OVRDIS: no overrun told, and the newest character is the one there",
                    ok && silent && Tools::template get<N>(us(5)) == Got{byte(3), 0u, true} && !N::flag(UsartFlag::rxne));
            close_both();
        }
        {
            const bool ok = open_both({.brr = stepped});
            for (uint32_t n = 0; n < 5u; ++n) {
                (void)Tools::template put<F>(byte(n), frame_limit);
            }
            (void)sent_all<F>();
            N::request(UsartRequest::flush_receive);
            verdict("a flush empties the receiver", ok && !N::flag(UsartFlag::rxne) && cross<F, N>(0x77) == Got{0x77, 0u, true});
            close_both();
        }

        if constexpr (!flow_pads) {
            Desk::bench.skip("the transmit FIFO's depth and thresholds: no CTS pad to hold the transmitter with");
        } else {
            // The transmitter, held by CTS before its first frame.
            using Hold = typename C::template Pad<Desk::near_rts>;
            using Cts = typename C::template Pad<Desk::near_cts>;
            Hold::output(true);
            right = 0;
            uint32_t depth = 0;
            for (uint8_t code = 0; code < 6u; ++code) {
                Cts::function(Desk::near_cts.function);
                const bool ok = open_both({.brr = stepped}, [code] {
                    return N::flow_control(false, true) &&
                           N::fifo_thresholds(UartFifoThreshold::none, static_cast<UartFifoThreshold>(code));
                }, [] { return true; });
                uint32_t steps = N::flag(UsartFlag::txfe) && N::flag(UsartFlag::txft) ? 1u : 0u;
                uint32_t n = 0;
                while (n < 12u && N::flag(UsartFlag::txfnf)) {
                    N::write_data(byte(n));
                    ++n;
                    steps += N::flag(UsartFlag::txft) == (8u - n >= places[code] && n <= 8u) && !N::flag(UsartFlag::txfe);
                }
                depth = n;
                right += ok && steps == 9u && !F::flag(UsartFlag::rxne) && !N::flag(UsartFlag::tc);
                if (steps != 9u) {
                    say("TXFTCFG ", code, ": ", steps, " of 9 steps, ", n, " written");
                }
                if (code == 5u) {
                    Hold::clear();
                    uint32_t whole = 0;
                    for (uint32_t i = 0; i < 8u; ++i) {
                        whole += Tools::template get<F>(frame_limit) == Got{byte(i), 0u, true};
                    }
                    verdict("let go, the eight go out in their order", whole == 8u && sent_all<N>());
                } else {
                    N::request(UsartRequest::flush_transmit);
                    // TXFNF "is kept reset during the flush request until TXFIFO is
                    // empty" (RM0481 56.8.10).
                    right += wait([] { return N::flag(UsartFlag::txfe) && N::flag(UsartFlag::txfnf); }, stepped) ? 0u : 100u;
                }
                close_both();
            }
            verdict("TXFT falls with the character its code names, all six, TXFE with the first", right == 6u);
            Desk::bench.equals("characters the transmit FIFO holds", depth, 8u);
            Hold::release();
            Cts::release();
        }
    }

    // =============================================================================
    // h - silence
    // =============================================================================

    static void silence() {
        // From RXNE, at the stop bit's end to 5/64 of a bit either way (sent_all()),
        // to IDLE: one idle frame from that end as the receiver sees it, so nine
        // and a half to eleven and a half bits; to RTOF: RTO bits and up to two
        // sample times from the same end, so no less than RTO by an eighth of a
        // bit and no more than it by one and a half.
        constexpr uint32_t bit = watched;
        for (const bool eighths : {false, true}) {
            const bool ok = open_both({.brr = bit, .over8 = eighths}, [] {
                return N::receiver_timeout_enable(true) && N::receiver_timeout(22) && N::character_match(0x0A);
            }, [] { return true; });
            // USARTDIV is twice the bit under OVER8, whose nibble is empty here.
            const uint32_t b = eighths ? bit / 2u : bit;
            const bool before = !N::flag(UsartFlag::rtof);
            (void)Tools::template put<F>(0x55, frame_limit);
            Instant in, idle, out;
            const bool seen = Tools::template rise<N>(UsartFlag::rxne, in, frame_limit) && Tools::template rise<N>(UsartFlag::idle, idle, frame_limit) &&
                              Tools::template rise<N>(UsartFlag::rtof, out, 2u * frame_limit);
            verdict("a character, then the idle line, then the time-out", ok && before && seen);
            if (seen) {
                timed("IDLE after one idle frame", lapse(in, idle), 19u * b / 2u, 23u * b / 2u);
                timed("RTOF after the 22 bits it was given", lapse(in, out), 22u * b - b / 8u, 47u * b / 2u);
            }
            const bool matched = N::flag(UsartFlag::cmf);
            N::clear_flags(UsartClear::idle | UsartClear::rtof);
            pause(40u * b);
            verdict("neither comes twice for one silence", !N::flag(UsartFlag::idle) && !N::flag(UsartFlag::rtof));
            (void)N::read_word();
            (void)cross<F, N>(0x0A);
            verdict("the character match rises on its character and on no other", !matched && N::flag(UsartFlag::cmf));
            verdict("another character, another idle line", wait([] { return N::flag(UsartFlag::idle); }, frame_limit));
            close_both();
        }
        // Eight characters and no pause between them: no silence inside.
        const bool ok = open_both({.brr = stepped}, [] {
            return N::receiver_timeout_enable(true) && N::receiver_timeout(2);
        }, [] { return true; });
        for (uint32_t i = 0; i < 8u; ++i) {
            (void)Tools::template put<F>(byte(i), frame_limit);
        }
        const bool tight = F::flag(UsartFlag::txfnf) && !F::flag(UsartFlag::txfe);
        const bool quiet = !N::flag(UsartFlag::idle);
        (void)sent_all<F>();
        if (tight) {
            verdict("no idle line inside a burst", ok && quiet);
        }
        verdict("one at its end", wait([] { return N::flag(UsartFlag::idle) && N::flag(UsartFlag::rtof); }, frame_limit));
        // The block's length: at the count of BLEN + 4 (33.8.9), from where EOBCF
        // set it to nothing.
        N::request(UsartRequest::flush_receive);
        (void)N::block_length(2);
        N::clear_flags(UsartClear::eobf);
        uint32_t at = 0;
        for (uint32_t i = 1; i <= 8u && at == 0u; ++i) {
            (void)cross<F, N>(byte(i));
            at = N::flag(UsartFlag::eobf) ? i : 0u;
        }
        Desk::bench.equals("characters to the end of a block of BLEN 2", at, 6u);
        close_both();
    }

    // =============================================================================
    // i - mute mode
    // =============================================================================

    static void mute() {
        bool ok = open_both({.brr = stepped}, [] { return N::mute_mode({.wake = MuteWake::idle_line}); }, [] { return true; });
        // The line has been idle for longer than a frame: not entered from there
        // (33.5.10). So the request comes with a frame on its way.
        N::request(UsartRequest::mute);
        const bool not_yet = !wait([] { return N::muted(); }, stepped);
        (void)Tools::template put<F>(0x81, frame_limit);
        (void)wait([] { return N::flag(UsartFlag::busy); }, frame_limit);
        N::request(UsartRequest::mute);
        const bool entered = wait([] { return N::muted(); }, stepped);
        (void)sent_all<F>();
        verdict("mute mode is entered under a frame and not from an idle line, and the frame is not told",
                ok && not_yet && entered && !N::flag(UsartFlag::rxne));
        const bool woke = wait([] { return !N::muted(); }, 40u * stepped + us(20));
        verdict("an idle frame ends it, and IDLE stays down", woke && !N::flag(UsartFlag::idle));
        verdict("the next character is received", cross<F, N>(0x42) == Got{0x42, 0u, true});
        close_both();

        struct Address {
            bool seven;
            uint8_t own, near_miss;
            const char* name;
        };
        for (const Address& a : {Address{false, 0x05, 0x86, "an address of 4 bits"},
                                 Address{true, 0x45, 0xD5, "an address of 7 bits"}}) {
            ok = open_both({.brr = stepped}, [&a] {
                return N::mute_mode({.wake = MuteWake::address_mark, .address_7bit = a.seven, .address = a.own});
            }, [] { return true; });
            const auto say_and_look = [](uint8_t v) {
                (void)Tools::template put<F>(v, frame_limit);
                (void)sent_all<F>();
                const bool heard = N::flag(UsartFlag::rxne);
                return heard && N::read_word() == v;
            };
            const bool open_ear = say_and_look(0x11);                             // not mute yet
            N::request(UsartRequest::mute);
            const bool deaf = !say_and_look(0x05) && !say_and_look(a.near_miss) && N::muted();
            const uint8_t mine = static_cast<uint8_t>(0x80u | a.own);
            const bool called = say_and_look(mine) && !N::muted() && say_and_look(0x22);
            const bool dismissed = !say_and_look(a.near_miss) && N::muted() && !say_and_look(0x33);
            verdict(a.name, ": heard when called, deaf when another is", ok && open_ear && deaf && called && dismissed);
            // Four bits do not see the fifth.
            const uint8_t cousin = static_cast<uint8_t>(mine ^ 0x40u);
            verdict(a.name, a.seven ? ": all seven bits count" : ": only four bits count", say_and_look(cousin) != a.seven);
            close_both();
        }
    }

    // =============================================================================
    // j - auto-baud
    // =============================================================================

    static void auto_baud() {
        using Auto = UsartV4AutoBaud<C, Desk::near>;
        struct Pattern {
            AutoBaudMode mode;
            uint8_t first;
            const char* name;
            /// How far the divisor learned may lie from the sender's, in periods
            /// of the sampling clock. An edge falls anywhere in a period, two
            /// edges to a measure, and the shortest measure is one bit: 2. From
            /// a fall to a rise the difference between the pad's two slopes is
            /// in the measure as well (three patterns run from fall to fall, "to
            /// ensure a better accuracy in the case of slow signal slopes",
            /// 33.5.9): 1/64 more, half of the 3.3 % by which a receiver of
            /// eight bits may be off (table 189), 6 periods at 400.
            constexpr uint32_t margin(uint32_t rate) const { return 2u + (mode == AutoBaudMode::start_bit ? rate / 64u : 0u); }
        };
        constexpr Pattern patterns[] = {{AutoBaudMode::start_bit, 0xC3, "the start bit"},
                                        {AutoBaudMode::falling_edges, 0x0D, "from fall to fall"},
                                        {AutoBaudMode::frame_7f, 0x7F, "0x7F"},
                                        {AutoBaudMode::frame_55, 0x55, "0x55"}};
        for (const Pattern& p : patterns) {
            uint32_t right = 0;
            for (const uint32_t rate : {400u, 1000u, 5000u}) {
                bool ok = Tools::template open<F, Desk::far_pins>({.brr = rate});
                ok = Tools::template open<N, Desk::near_pins>({.brr = 0x2000}, [&p] { return Auto::arm(p.mode); }) && ok;
                Tools::template quiet<F>(rate);
                (void)Tools::template put<F>(p.first, frame_limit);
                const Got g = Tools::template get<N>(frame_limit);
                const uint32_t learned = Auto::learned_brr();
                const bool told = Auto::done() && !Auto::failed() && Auto::wait();
                const bool near_enough = learned + p.margin(rate) >= rate && learned <= rate + p.margin(rate);
                const bool heard = g == Got{p.first, 0u, true} && cross<F, N>(0xA6) == Got{0xA6, 0u, true};
                const bool baud = Auto::learned_baud(hz) == hz / learned;
                right += ok && told && near_enough && heard && baud;
                if (!(told && near_enough && heard)) {
                    say("BRR ", rate, " learned as ", learned, ", first ", hex(g.word), " flags ", hex(N::status()));
                }
                // Asked again, it measures again.
                if (rate == 1000u) {
                    (void)sent_all<F>();
                    F::enable(false);
                    F::set_brr(700);
                    F::enable(true);
                    Tools::template quiet<F>(700);
                    N::request(UsartRequest::flush_receive);
                    N::clear_flags(UsartClear::receive_errors);
                    // After the far end's change: its pad may go low while its UE
                    // is down, and that would be the start bit measured.
                    Auto::restart();
                    const bool taken_back = !Auto::done();
                    const bool again = cross<F, N>(p.first) == Got{p.first, 0u, true} && Auto::done();
                    const uint32_t second = Auto::learned_brr();
                    right += taken_back && again && second + p.margin(700) >= 700u && second <= 700u + p.margin(700);
                }
                close_both();
            }
            verdict("three rates learned, and one more on request, from ", p.name, right == 4u);
        }
        const bool ok = Tools::template open<F, Desk::far_pins>({.brr = 1000}) &&
                        Tools::template open<N, Desk::near_pins>({.brr = 0x2000}, [] { return Auto::arm(AutoBaudMode::frame_55); });
        Tools::template quiet<F>(1000);
        (void)Tools::template put<F>(0x00, frame_limit);
        (void)Tools::template put<F>(0x33, frame_limit);
        verdict("a character that is not the pattern is an error and not a rate",
                ok && wait([] { return Auto::failed(); }, frame_limit) && !Auto::wait());
        close_both();
    }

    // =============================================================================
    // k - LIN
    // =============================================================================

    static void lin() {
        const UsartV4Line line{.brr = watched, .fifo = false};
        for (const bool eleven : {false, true}) {
            const auto near = [eleven] { return N::lin({.break_11bit = eleven}); };
            // Thirteen zeros from an end that speaks LIN (33.5.13).
            bool ok = open_both(line, near, [] { return F::lin({}); });
            F::send_break();
            const bool broke = wait([] { return N::flag(UsartFlag::lbdf); }, frame_limit);
            N::clear_flags(UsartClear::lbdf);
            const Got g = Tools::template get<N>(frame_limit);
            verdict(eleven ? "eleven bits asked for: " : "ten bits asked for: ", "a LIN break is told, and FE beside it",
                    ok && broke && !N::flag(UsartFlag::lbdf) && g == Got{0, UsartFlag::fe, true});
            verdict("the character after the break is whole, and is none", cross<F, N>(0x55) == Got{0x55, 0u, true} && !N::flag(UsartFlag::lbdf));
            close_both();
            // Ten zeros and nine: the breaks of an end that does not, with 8 bits
            // and with 7 (33.5.5).
            for (const UartBits bits : {UartBits::eight, UartBits::seven}) {
                ok = Tools::template open<N, Desk::near_pins>(line, near);
                ok = Tools::template open<F, Desk::far_pins>({.format = {.bits = bits}, .brr = watched}) && ok;
                Tools::template quiet<N>(watched);
                Tools::template quiet<F>(watched);
                F::send_break();
                (void)wait([] { return N::flag(UsartFlag::rxne); }, frame_limit);
                pause(6u * watched);
                const bool told = N::flag(UsartFlag::lbdf);
                verdict(bits == UartBits::eight ? "ten zeros are a break" : "nine zeros are one",
                        eleven || bits == UartBits::seven ? ": no" : ": yes",
                        ok && told == (!eleven && bits == UartBits::eight));
                close_both();
            }
        }
        // The break's own length, on the wire.
        const bool ok = open_both(line, [] { return N::lin({}); }, [] { return F::lin({}); });
        Instant down, up;
        const bool seen = brings([] { F::send_break(); }, [] { return !FarTxPad::read(); }, down, frame_limit) &&
                          rise([] { return FarTxPad::read(); }, up, frame_limit);
        verdict("the break is seen on the pad", ok && seen);
        if (seen) {
            timed("a LIN break lasts 13 bits", lapse(down, up), 13u * watched - 8u, 13u * watched + 8u);
        }
        pause(4u * watched);                 // its two stop bits
        close_both();
    }

    // =============================================================================
    // l - flow control and the driver enable
    // =============================================================================

    /// A word under the driver enable: when DE rose and fell, when the start bit
    /// began and when TC rose, all of one loop, so that none hides behind another.
    struct DriverWatch {
        Instant on{}, start{}, complete{}, off{};
    };
    template <typename De>
    static bool watch_driver(DriverWatch& w) {
        bool on = false, start = false, complete = false, off = false;
        const uint32_t t0 = Desk::cycles();
        uint32_t before = t0;
        N::write_data(0x5A);
        while (!complete || !off) {
            const uint32_t look = Desk::cycles();
            const bool de = De::read(), low = !NearTxPad::read(), tc = N::flag(UsartFlag::tc);
            const Instant now{before, Desk::cycles()};
            if (de && !on) {
                on = true;
                w.on = now;
            }
            if (low && !start) {
                start = true;
                w.start = now;
            }
            if (start && tc && !complete) {
                complete = true;
                w.complete = now;
            }
            if (on && !de && !off) {
                off = true;
                w.off = now;
            }
            before = look;
            if (look - t0 > frame_limit) {
                return false;
            }
        }
        return on && start;
    }

    /// A word written during the deassertion time: "transmitted only when the
    /// DEDT and DEAT times have both elapsed" (33.8.1). DE does not fall between
    /// the two and TC does not rise.
    template <typename De>
    static void word_under_deassertion() {
        constexpr uint32_t bit = watched, sample = bit / 16u;
        const bool ok = open_both({.brr = bit}, [] { return N::driver_enable({.assertion = 31, .deassertion = 31}); },
                                  [] { return true; });
        Instant first{}, second{};
        N::write_data(0xFF);         // one low bit, the start
        bool seen = rise([] { return !NearTxPad::read(); }, first, frame_limit);
        (void)wait([&first] { return Desk::cycles() - first.before >= 10u * bit + 8u * sample; }, frame_limit);
        const bool quiet = De::read() && !N::flag(UsartFlag::tc);
        N::write_data(0xFF);
        const bool in_time = Desk::cycles() - first.before < 10u * bit + 31u * sample;
        bool held = true;
        seen = rise([&held] {
            held = De::read() && !N::flag(UsartFlag::tc) && held;
            return !NearTxPad::read();
        }, second, frame_limit) && seen;
        if (in_time) {
            verdict("a word written during DEDT: DE stays up and TC down", ok && seen && quiet && held);
            timed("and it starts when DEDT and DEAT are both over", lapse(first, second), 10u * bit + 62u * sample - sample / 2u,
                  10u * bit + 62u * sample + sample / 2u);
        } else {
            say("this core wrote after DEDT: nothing to judge");
        }
        (void)sent_all<N>();
        close_both();
    }

    static void flow_control() {
        if constexpr (!flow_pads) {
            Desk::bench.skip("no pads for RTS and CTS");
        } else {
            using Cts = typename C::template Pad<Desk::near_cts>;
            using Rts = typename C::template Pad<Desk::near_rts>;
            // Its own RTS on its own CTS: its transmitter waits while its receiver
            // is full.
            Cts::function(Desk::near_cts.function, {.pull = C::PinPull::up});
            Rts::function(Desk::near_rts.function);
            bool ok = open_both({.brr = stepped, .fifo = false}, [] { return N::flow_control(true, true); }, [] { return true; });
            const bool ready = !Rts::read() && N::flag(UsartFlag::cts);
            const bool goes = cross<N, F>(0x31) == Got{0x31, 0u, true};
            N::clear_flags(UsartClear::ctsif);
            (void)Tools::template put<F>(0x32, frame_limit);
            (void)sent_all<F>();
            const bool full = Rts::read() && !N::flag(UsartFlag::cts) && N::flag(UsartFlag::ctsif);
            verdict("RTS is low while there is room and high when there is none, and CTS tells its move", ok && ready && goes && full);
            N::write_data(0x33);
            pause(30u * stepped);
            const bool held = !F::flag(UsartFlag::rxne) && !N::flag(UsartFlag::txe) && !N::flag(UsartFlag::tc);
            const bool read = Tools::template get<N>(us(5)) == Got{0x32, 0u, true};
            const bool freed = Tools::template get<F>(frame_limit) == Got{0x33, 0u, true};
            verdict("the transmitter waits for it, and goes when the receiver is read", held && read && freed);
            close_both();

            // The driver enable, on the RTS pad, watched on the CTS pad beside it.
            Cts::input(C::PinPull::down);
            for (const bool eighths : {false, true}) {
                constexpr uint32_t bit = watched;
                const uint32_t b = eighths ? bit / 2u : bit;
                const uint32_t sample = b / (eighths ? 8u : 16u);
                // The two times count in samples. Half a sample either way, 128
                // cycles, tells a count from its neighbours; both edges leave the
                // chip on pads of one class.
                const auto about = [sample](const char* name, const Lapse& t, uint32_t cycles) {
                    timed(name, t, cycles - sample / 2u, cycles + sample / 2u);
                };
                DriverWatch none{}, both{};
                bool all = true;
                for (const bool with : {false, true}) {
                    ok = open_both({.brr = bit, .over8 = eighths}, [with] {
                        return N::driver_enable({.assertion = static_cast<uint8_t>(with ? 31u : 0u),
                                                 .deassertion = static_cast<uint8_t>(with ? 12u : 0u)});
                    }, [] { return true; });
                    const bool rests = !Cts::read();
                    all = watch_driver<Cts>(with ? both : none) && ok && rests && !Cts::read() && all;
                    close_both();
                }
                verdict(eighths ? "OVER8: " : "", "DE is up from before the start bit to after the stop bit, and down at rest", all);
                about("DE before the start bit, for a DEAT of 31 samples", lapse(both.on, both.start), 31u * sample);
                Desk::bench.verdict("and none of it for 0", lapse(none.on, none.start).least <= sample / 2u);
                about("DE after the start bit's edge, a frame and a DEDT of 12", lapse(both.start, both.off), 10u * b + 12u * sample);
                about("the frame alone for 0", lapse(none.start, none.off), 10u * b);
                // TC waits for DEDT too: the two instants are one.
                about("TC rises as DE falls, a DEDT of 12 after the frame", lapse(both.start, both.complete), 10u * b + 12u * sample);
                about("at the frame's end for 0", lapse(none.start, none.complete), 10u * b);
            }
            word_under_deassertion<Cts>();
            Cts::input(C::PinPull::up);
            ok = open_both({.brr = stepped}, [] { return N::driver_enable({.active_low = true}); }, [] { return true; });
            const bool rests = Cts::read();
            for (uint32_t i = 0; i < 4u; ++i) {
                N::write_data(byte(i));
            }
            const bool on = wait([] { return !Cts::read(); }, frame_limit);
            verdict("active low, the other way round", ok && rests && on && sent_all<N>() &&
                                                           wait([] { return Cts::read(); }, frame_limit));
            close_both();
            Cts::release();
            Rts::release();
        }
    }

    // =============================================================================
    // m - the synchronous master
    // =============================================================================

    static void synchronous() {
        if constexpr (!clock_pad) {
            Desk::bench.skip("no CK pad to read");
        } else {
            using Sync = UsartV4SyncHost<C, Desk::near, Desk::near_pins, Desk::near_ck>;
            using Ck = typename C::template Pad<Desk::near_ck>;
            constexpr uint32_t bit = watched;
            const uint32_t baud = hz / bit;
            for (uint8_t shape = 0; shape < 8u; ++shape) {
                const SyncConfig c{.clock_idle_high = (shape & 1u) != 0u, .sample_second_edge = (shape & 2u) != 0u,
                                   .last_bit_clock = (shape & 4u) != 0u};
                bool ok = Sync::init(Desk::clock, baud, c);
                ok = Tools::template open<F, Desk::far_pins>({.brr = bit}) && ok;
                Tools::template quiet<F>(bit);
                Tools::template quiet<N>(bit);
                const bool rests = Ck::read() == c.clock_idle_high;
                // The word read by hand on its clock: the data at each capture edge,
                // the first or the second of a pulse.
                ok = Sync::send(0xA6) && ok;
                uint32_t edges = 0, read = 0, captured = 0;
                bool level = c.clock_idle_high;
                (void)wait([&] {
                    const bool now = Ck::read();
                    if (now != level) {
                        level = now;
                        if ((edges & 1u) == (c.sample_second_edge ? 1u : 0u)) {
                            read |= (NearTxPad::read() ? 1u : 0u) << captured;
                            ++captured;
                        }
                        ++edges;
                    }
                    return N::flag(UsartFlag::tc);
                }, 14u * bit);
                const uint32_t pulses = c.last_bit_clock ? 8u : 7u;
                const uint32_t mask = (1u << pulses) - 1u;
                const bool there = Tools::template get<F>(frame_limit) == Got{0xA6, 0u, true};
                const bool right = rests && Ck::read() == c.clock_idle_high && edges == 2u * pulses && captured == pulses &&
                                   (read & mask) == (0xA6u & mask);
                verdict(c.last_bit_clock ? "eight pulses" : "seven pulses",
                        c.clock_idle_high ? (c.sample_second_edge ? ", CPOL 1, CPHA 1" : ", CPOL 1, CPHA 0")
                                          : (c.sample_second_edge ? ", CPOL 0, CPHA 1" : ", CPOL 0, CPHA 0"),
                        ok && right && there);
                if (!right) {
                    say(edges, " edges, ", hex(read), " read of 0xA6");
                }
                (void)Sync::drain();
                Sync::release();
                Tools::template close<F, Desk::far_pins>();
            }
            // What it receives while it sends is the level of its RX pad, held here
            // by the far end's TX pad as a plain output.
            FarTxPad::output(true);
            bool ok = Sync::init(Desk::clock, hz / stepped, {.last_bit_clock = true});
            Tools::template quiet<N>(stepped);
            ok = Sync::send(0x00) && ok;
            const Got ones = Tools::template get<N>(frame_limit);
            FarTxPad::clear();
            ok = Sync::send(0xFF) && Sync::drain() && ok;
            const Got zeros = Tools::template get<N>(frame_limit);
            verdict("a word comes in for each that goes out, with no start bit",
                    ok && ones.word == 0xFFu && zeros.word == 0u && ones.came && zeros.came);
            pause(30u * stepped);
            verdict("and none comes by itself", !N::flag(UsartFlag::rxne));
            Sync::release();
            FarTxPad::release();
        }
    }

    // =============================================================================
    // n - IrDA
    // =============================================================================

    static void infrared() {
        // The encoder rests low and pulses high, the decoder rests high and takes
        // low pulses (33.5.18): on a plain wire one of the two is inverted.
        constexpr IrdaInversion through{.tx = true};
        using Near = UsartV4IrdaLink<C, Desk::near, Desk::near_pins>;
        using Far = UsartV4IrdaLink<C, Desk::far, Desk::far_pins>;
        constexpr uint32_t bit = watched;
        for (const bool low : {false, true}) {
            // A pulse of three PSC periods in low power, of 3/16 of a bit without:
            // both above the two periods the decoder asks for.
            const IrdaConfig c{.low_power = low, .prescaler = 200};
            bool ok = Near::init(Desk::clock, hz / bit, c, {}, through) && Far::init(Desk::clock, hz / bit, c, {}, through);
            Tools::template quiet<N>(bit);
            Tools::template quiet<F>(bit);
            uint32_t right = 0;
            for (const uint8_t v : {uint8_t{0x00}, uint8_t{0xFF}, uint8_t{0xA6}, uint8_t{0x31}}) {
                uint32_t flags = 0;
                (void)Near::send(v);
                (void)wait([] { return F::flag(UsartFlag::rxne); }, frame_limit);
                right += Far::receive(flags) == v && flags == 0u && Near::drain();
                (void)Far::send(static_cast<uint8_t>(~v));
                (void)wait([] { return N::flag(UsartFlag::rxne); }, frame_limit);
                right += Near::receive(flags) == static_cast<uint8_t>(~v) && flags == 0u && Far::drain();
            }
            verdict(low ? "low power: " : "", "four characters each way", ok && right == 8u);

            Instant down{}, up{};
            const uint32_t pulse = low ? 600u : 3u * bit / 16u;
            uint32_t flags = 0;
            // One zero, the start bit.
            const bool seen = brings([] { (void)Near::send(0xFF); }, [] { return !NearTxPad::read(); }, down, frame_limit) &&
                              rise([] { return NearTxPad::read(); }, up, frame_limit);
            if (seen) {
                timed(low ? "a pulse of three PSC periods" : "a pulse of 3/16 of a bit", lapse(down, up), pulse - (low ? 200u : 8u),
                      pulse + (low ? 200u : 8u));
            } else {
                say("the pulse is shorter than this core's look");
            }
            (void)Near::drain();
            (void)wait([] { return F::flag(UsartFlag::rxne); }, frame_limit);
            verdict("and it reads as its character", Far::receive(flags) == uint8_t{0xFF} && !Far::receive(flags));
            Near::release();
            Far::release();
        }
        // Shorter than one PSC period, a pulse is a glitch.
        const IrdaConfig sharp{.low_power = true, .prescaler = 16};
        const IrdaConfig blunt{.low_power = true, .prescaler = 100};
        const bool ok = Near::init(Desk::clock, hz / bit, sharp, {}, through) && Far::init(Desk::clock, hz / bit, blunt, {}, through);
        Tools::template quiet<F>(bit);
        (void)Near::send(0x00);
        (void)Near::drain();
        pause(12u * bit);
        verdict("a pulse shorter than a PSC period is not heard", ok && !F::flag(UsartFlag::rxne) && !F::flag(UsartFlag::busy));
        Near::release();
        Far::release();
    }

    // =============================================================================
    // o - a smartcard
    // =============================================================================

    /// The far end as the card: its TX goes to its RX pad (SWAP), which is where
    /// the reader's wire ends.
    static bool open_card(uint32_t bit, UartParity parity) {
        using Wire = FarRxPad;
        F::bus_clock(true);
        F::reset();
        (void)F::kernel_clock(C::KernelClock::pclk);
        const bool ok = F::configure({.bits = UartBits::nine, .parity = parity}, static_cast<uint16_t>(bit)) &&
                        F::smartcard({.nack = true, .retries = 1}) && F::swap(true);
        Wire::function(Desk::far_pins.rx.function, {.pull = C::PinPull::up, .open_drain = true});
        F::enable(true);
        return ok;
    }

    static void smartcard() {
        using Reader = UsartV4Smartcard<C, Desk::near, Desk::near_pins.tx>;
        constexpr uint32_t bit = watched;
        constexpr uint8_t guard = 16;
        bool ok = Reader::init(Desk::clock, hz / bit, {.nack = true, .retries = 2, .guard_time = guard});
        ok = open_card(bit, UartParity::even) && ok;
        Tools::template quiet<N>(bit);
        Tools::template quiet<F>(bit);
        uint32_t flags = 0;
        // Out, and its own echo; TCBGT with the frame, TC after the guard time.
        ok = Reader::send(0x3B) && ok;
        Instant done{}, guarded{};
        const bool seen = Tools::template rise<N>(UsartFlag::tcbgt, done, frame_limit) && Tools::template rise<N>(UsartFlag::tc, guarded, 2u * frame_limit);
        verdict("a character goes out, told before the guard time and after it", ok && seen && Reader::complete_before_guard_time());
        if (seen) {
            timed("the guard time, 16 bits", lapse(done, guarded), (guard - 1u) * bit, (guard + 1u) * bit);
        }
        const auto echo = Reader::receive(flags);
        const Got card = Tools::template get<F>(frame_limit);
        verdict("the card has it, with its parity, and the reader its echo",
                card == Got{received(0x3B, even_parity), 0u, true} && echo == uint8_t{0x3B} && flags == 0u);
        // The other way.
        F::write_data(0xC5);
        (void)wait([] { return N::flag(UsartFlag::rxne); }, frame_limit);
        verdict("the card's answer comes back", Reader::receive(flags) == uint8_t{0xC5} && flags == 0u);
        (void)sent_all<F>();
        Tools::template quiet<F>(bit);

        // A card that finds every parity wrong. It has one retry: it pulls the
        // first one low and takes the second with PE.
        Reader::release();
        F::enable(false);
        ok = Reader::init(Desk::clock, hz / bit, {.nack = true, .retries = 2});
        ok = open_card(bit, UartParity::odd) && ok;
        Tools::template quiet<N>(bit);
        Tools::template quiet<F>(bit);
        ok = Reader::send(0x3B) && ok;
        const bool over = Reader::drain();
        const Got bad = Tools::template get<F>(frame_limit);
        verdict("a character refused goes out again, and the second time is told with PE",
                ok && over && bad.came && (bad.flags & UsartFlag::pe) != 0u && !F::flag(UsartFlag::rxne));
        verdict("the reader ends well", (N::status() & (UsartFlag::fe | UsartFlag::tcbgt)) == UsartFlag::tcbgt);
        // The same with no retry left: the reader gives up with FE.
        Reader::release();
        F::enable(false);
        ok = Reader::init(Desk::clock, hz / bit, {.nack = true, .retries = 0});
        ok = open_card(bit, UartParity::odd) && ok;
        Tools::template quiet<N>(bit);
        Tools::template quiet<F>(bit);
        ok = Reader::send(0x3B) && ok;
        const bool ended = Reader::drain();
        verdict("with no retry it ends in FE", ok && ended && N::flag(UsartFlag::fe) && !Reader::complete_before_guard_time());
        Reader::release();
        F::reset();
        FarRxPad::release();
        F::bus_clock(false);
    }

    // =============================================================================
    // The transport
    // =============================================================================

    using Options = typename C::Options;
    static constexpr uint32_t rx_size = 64;
    static constexpr uint32_t tx_size = 32;

    template <Options opts, auto pins = Desk::near_pins>
    using NearUart = UsartV4Uart<N, pins, rx_size, tx_size, typename C::NoEngine, typename C::NoEngine, opts>;
    template <Options opts, auto pins = Desk::far_pins>
    using FarUart = UsartV4Uart<F, pins, rx_size, tx_size, typename C::NoEngine, typename C::NoEngine, opts>;

    template <typename A, typename B>
    static bool start(uint32_t bit, const UartFormat& f = {}) {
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
        FarTxPad::input(C::PinPull::down);
        settle();
        FarTxPad::release();
        near_body_ = [] { (void)A::isr(); };
        bool ok = A::init(Desk::clock, hz / streamed);
        settle();
        const bool rests = NearRxPad::read();
        pause(30u * streamed);
        verdict("a receiver with no wire rests high and hears nothing", ok && rests && A::rx_pending() == 0u);
        A::release();
        near_body_ = nothing;
        ok = start<A, B>(streamed);
        verdict("both ends in FIFO mode, the receiver paced", ok && A::fifo_mode && A::rx_paced);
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
        verdict("and the last bytes came through the receiver's end of burst",
                B::read_bulk(got) == 5u && got[0] == 1u && got[4] == 5u && B::rx_pending() == 0u);

        // A full transmit ring: what does not fit is refused and what does goes out.
        std::array<uint8_t, 2u * tx_size> much;
        for (uint32_t i = 0; i < much.size(); ++i) {
            much[i] = byte(i);
        }
        const uint32_t room = A::tx_room();
        const uint32_t taken = A::write_bulk(much);
        verdict("an empty ring has its whole capacity to give", room == A::tx_capacity() && room == tx_size - 1u);
        // The FIFO takes some while the run is copied: from the ring's capacity up.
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
        ok = Tools::template open<F, Desk::far_pins>({.brr = streamed}) && ok;
        Tools::template quiet<F>(streamed);
        uint32_t right = 0;
        for (uint32_t round = 0; round < 4u; ++round) {
            const std::array<uint8_t, 7> run{byte(1), byte(2), byte(3), byte(4), byte(5), byte(6), byte(7)};
            (void)A::write_bulk(run);
            (void)wait([] { return A::tx_idle(); }, patience(8, streamed));
            pause(streamed / 4u);            // the receiver tells it a little after TC (sent_all())
            for (uint32_t i = 0; i < run.size(); ++i) {
                right += F::flag(UsartFlag::rxne) && F::read_word() == run[i];
            }
        }
        verdict("when tx_idle() says so, the wire has given every character", ok && right == 28u);
        // A byte in the ring that the handler has not seen yet, TC still standing
        // from the run before.
        C::Interrupts::disable(N::irq());
        const bool stood = A::tx_idle() && N::flag(UsartFlag::tc);
        (void)A::write_byte(0x42);
        verdict("a byte still in the ring is not idle", stood && !A::tx_idle());
        C::Interrupts::enable(N::irq());
        (void)wait([] { return A::tx_idle(); }, patience(3, streamed));
        A::release();
        Tools::template close<F, Desk::far_pins>();
        near_body_ = nothing;
    }

    /// Two ends that make the same mistake understand each other, so what the
    /// options name is read in the near end's registers too.
    template <Options opts>
    static bool in_registers(uint32_t bit) {
        const uint32_t kernel = hz / usart_prescaler_divisor(opts.prescaler);
        const uint32_t cr2 = (opts.swap ? Cr2::swap : 0u) | (opts.invert_tx ? Cr2::txinv : 0u) |
                             (opts.invert_rx ? Cr2::rxinv : 0u) | (opts.invert_data ? Cr2::datainv : 0u) |
                             (opts.msb_first ? Cr2::msbfirst : 0u);
        const uint32_t cr3 = (opts.one_bit ? Cr3::onebit : 0u) | (opts.overrun_disable ? Cr3::ovrdis : 0u);
        const Words w = words();
        return (w.cr1 & Cr1::over8) == (opts.over8 ? Cr1::over8 : 0u) &&
               (w.cr2 & (Cr2::swap | Cr2::txinv | Cr2::rxinv | Cr2::datainv | Cr2::msbfirst)) == cr2 &&
               (w.cr3 & (Cr3::onebit | Cr3::ovrdis)) == cr3 && w.presc == static_cast<uint32_t>(opts.prescaler) &&
               w.brr == (opts.over8 ? usart_brr_over8(kernel, hz / bit) : usart_brr(kernel, hz / bit));
    }

    template <Options opts>
    static void shape(const char* name, uint32_t bit, const UartFormat& f = {}) {
        using A = NearUart<opts>;
        using B = FarUart<opts>;
        const bool ok = start<A, B>(bit, f) && in_registers<opts>(bit);
        Flow there{.total = 80, .salt = 3}, back{.total = 60, .salt = 900};
        const bool whole = stream<A, B>(there, back, bit, uart_data_mask(f));
        verdict("a stream both ways, ", name, ok && whole);
        if (!whole) {
            explain<A, B>(there, back);
        }
        finish<A, B>();
    }

    static void shapes() {
        shape<Options{.fifo = false}>("a character at a time, no FIFO", streamed);
        shape<Options{.rx_threshold = UartFifoThreshold::none, .tx_threshold = UartFifoThreshold::none}>(
            "the FIFO on without thresholds", streamed);
        shape<Options{.rx_threshold = UartFifoThreshold::seven_eighths, .tx_threshold = UartFifoThreshold::quarter,
                      .rx_timeout = 25}>("other thresholds and a longer time-out", streamed);
        shape<Options{.over8 = true}>("OVER8", streamed);
        shape<Options{.prescaler = UsartPrescaler::div4}>("the prescaler at 4", streamed);
        shape<Options{.invert_tx = true, .invert_rx = true}>("the line inverted", streamed);
        shape<Options{.invert_data = true, .msb_first = true}>("the data inverted, the most significant bit first", streamed);
        shape<Options{.swap = true, .one_bit = true}>("the pads swapped, one sample a bit", streamed);
        shape<Options{.rx_threshold = UartFifoThreshold::none, .overrun_disable = true}>("the overrun disabled", 2u * streamed);
        shape<Options{}>("8 data bits and odd parity", streamed, {.bits = UartBits::nine, .parity = UartParity::odd, .stop_bits = 2});
        shape<Options{}>("7 data bits and even parity", streamed, {.bits = UartBits::eight, .parity = UartParity::even});
        shape<Options{.fifo = false}>("6 data bits and odd parity, no FIFO", streamed, {.bits = UartBits::seven, .parity = UartParity::odd});

        // The single wire: the near end's TX pad and the far end's RX pad, its own
        // TX moved there by SWAP. Each hears itself.
        constexpr UsartV4Pins<typename C::PinSel> far_wire{.tx = Desk::far_pins.rx, .rx = {}};
        using A = NearUart<Options{.half_duplex = true}>;
        using B = FarUart<Options{.swap = true, .half_duplex = true}, far_wire>;
        bool ok = start<A, B>(2u * streamed);
        Flow out{.total = 40, .salt = 1}, echo{.total = 40, .salt = 1};
        (void)wait([&] {
            Tools::template feed<A>(out);
            Tools::template drink<B>(out);
            Tools::template drink<A>(echo);
            return out.got >= 40u && echo.got >= 40u;
        }, patience(40, 2u * streamed));
        ok = wait([] { return A::tx_idle(); }, patience(10, 2u * streamed)) && ok;
        Flow answer{.total = 40, .salt = 2000}, own{.total = 40, .salt = 2000};
        (void)wait([&] {
            Tools::template feed<B>(answer);
            Tools::template drink<A>(answer);
            Tools::template drink<B>(own);
            return answer.got >= 40u && own.got >= 40u;
        }, patience(40, 2u * streamed));
        verdict("one wire, each end in turn, and each hears itself",
                ok && out.whole() && answer.whole() && echo.got == 40u && echo.wrong == 0u && own.got == 40u && own.wrong == 0u);
        finish<A, B>();

        if constexpr (flow_pads) {
            shape_flow();
        }
    }
    static void shape_flow() {
        // RTS and CTS through the options: a consumer that never comes loses
        // nothing, the transmitter waits. The far end echoes nothing: what the near
        // end sends stops when its own receiver is full.
        constexpr Options guarded{.fifo = false, .rts = true, .cts = true, .rts_pin = Desk::near_rts, .cts_pin = Desk::near_cts};
        using A = NearUart<guarded>;
        using B = FarUart<Options{}>;
        bool ok = start<A, B>(streamed);
        Flow there{.total = 120, .salt = 9}, back{.total = 120, .salt = 44};
        verdict("RTS and CTS on: a stream both ways", ok && stream<A, B>(there, back, streamed));
        finish<A, B>();

        constexpr Options driven{.driver_enable = true, .de_pin = Desk::near_rts, .de_assertion = 16, .de_deassertion = 16};
        using D = NearUart<driven>;
        using Look = typename C::template Pad<Desk::near_cts>;
        Look::input(C::PinPull::down);
        ok = start<D, B>(streamed);
        const bool rests = !Look::read();
        const std::array<uint8_t, 3> run{0x10, 0x20, 0x30};
        (void)D::write_bulk(run);
        const bool on = wait([] { return Look::read(); }, patience(2, streamed));
        std::array<uint8_t, 3> got{};
        (void)wait([] { return B::rx_pending() == 3u; }, patience(6, streamed));
        const bool off = wait([] { return !Look::read(); }, patience(2, streamed));
        verdict("the driver enable around a run", ok && rests && on && off && B::read_bulk(got) == 3u && got == run);
        finish<D, B>();
        Look::release();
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

        // The vector held off for twelve frames: nine wait, one overrun, one entry
        // that ends it.
        C::Interrupts::disable(N::irq());
        for (uint32_t i = 0; i < 12u; ++i) {
            while (!B::write_byte(byte(i))) {
                Desk::idle();
            }
        }
        (void)wait([] { return B::tx_idle(); }, patience(20, streamed));
        pause(streamed);                     // the twelfth told too (sent_all())
        near_entries_ = 0;
        C::Interrupts::enable(N::irq());
        (void)wait([] { return A::hw_overruns() != 0u; }, patience(2, streamed));
        pause(20u * streamed);
        Desk::bench.equals("overruns told for a vector twelve frames late", A::hw_overruns(), 1u);
        Desk::bench.equals("characters that had waited", static_cast<uint32_t>(A::rx_pending()), 9u);
        // The threshold's entry, and one for the end of the burst.
        Desk::bench.at_most("entries it took", uint32_t{near_entries_}, 2u);
        verdict("the reader skips past them", !A::read_byte(b) && skipped() == 2u);
        A::clear_errors();
        there = {.total = 50, .salt = 1500};
        back = {.total = 50, .salt = 1600};
        verdict("and the stream after it is whole", stream<A, B>(there, back, streamed));
        finish<A, B>();

        bad_frames<Options{}>("in the FIFO", true);
        bad_frames<Options{.fifo = false}>("without it", false);
    }

    /// Frames with a wrong parity and with no stop bit among good ones, from the
    /// far end by hand.
    template <Options opts>
    static void bad_frames(const char* where, bool burst) {
        using A = NearUart<opts>;
        for (const bool framing : {false, true}) {
            near_body_ = [] { (void)A::isr(); };
            bool ok = A::init(Desk::clock, hz / streamed, framing ? UartFormat{} : even_parity);
            ok = Tools::template open<F, Desk::far_pins>({.format = nine_bits, .brr = streamed}) && ok;
            Tools::template quiet<F>(streamed);
            forget<A>();
            const auto told = [framing] { return uint32_t{framing ? A::frame_errors() : A::parity_errors()}; };
            const auto send = [framing](uint8_t v, bool good) {
                (void)Tools::template put<F>(framing ? with_stop(v, good) : with_parity(v, good), frame_limit);
            };
            const uint32_t skips = A::rx_skips();
            uint32_t good = 0, bad = 0, right = 0;
            for (uint32_t i = 0; i < 14u; ++i) {
                const bool spoiled = i % 5u == 2u;
                send(byte(i), !spoiled);
                uint8_t b = 0;
                bool came = false;
                (void)wait([&] {
                    came = A::read_byte(b);
                    return came || told() == bad + 1u;
                }, patience(3, streamed));
                (spoiled ? bad : good) += 1u;
                right += spoiled ? !came && !A::read_byte(b) : came && b == byte(i);
            }
            verdict(framing ? "a frame with no stop bit is counted and dropped, the others delivered, "
                            : "a frame with a wrong parity is counted and dropped, the others delivered, ",
                    where, ok && right == 14u && told() == bad && static_cast<uint8_t>(A::rx_skips() - skips) == bad);
            if (right != 14u || told() != bad) {
                say(right, " of 14, told ", told(), " of ", bad);
            }
            if (burst) {
                // Eight at once behind a late vector: each flag its own character's.
                A::clear_errors();
                C::Interrupts::disable(N::irq());
                for (uint32_t i = 0; i < 8u; ++i) {
                    send(byte(i), i != 1u && i != 3u && i != 4u);
                }
                (void)sent_all<F>();
                C::Interrupts::enable(N::irq());
                (void)wait([] { return A::rx_pending() >= 5u; }, patience(4, streamed));
                verdict("three of eight behind a late vector", ": three counted, five kept", told() == 3u && A::rx_pending() == 5u);
                uint8_t b = 0;
                (void)A::read_byte(b);
            }
            A::release();
            Tools::template close<F, Desk::far_pins>();
            near_body_ = nothing;
        }
    }

    // =============================================================================
    // s - the engines
    // =============================================================================

    static void on_engines() {
        if constexpr (!engines) {
            Desk::bench.skip("the desk names no DMA engines");
        } else {
            using A = UsartV4Uart<N, Desk::near_pins, rx_size, tx_size, typename Desk::NearTx, typename Desk::NearRx>;
            using B = UsartV4Uart<F, Desk::far_pins, rx_size, tx_size, typename Desk::FarTx, typename Desk::FarRx>;
            bool ok = start<A, B>(streamed);
            Flow there{.total = 400, .salt = 21}, back{.total = 300, .salt = 6000};
            bool whole = stream<A, B>(there, back, streamed);
            verdict("a stream both ways on four channels", ok && whole);
            if (!whole) {
                explain<A, B>(there, back);
            }
            report(there, back, streamed);
            // Its end: the ring, the channel and the shift register.
            (void)wait([] { return A::tx_idle(); }, patience(40, streamed));
            (void)A::tx_drained();
            const std::array<uint8_t, 5> five{9, 8, 7, 6, 5};
            uint8_t b = 0;
            const bool looked = !B::read_byte(b);        // the edge comes to a reader that found nothing
            far_edge_ = false;
            const bool queued = A::write_bulk(five) == 5u && !A::tx_idle();
            const bool ended = wait([] { return A::tx_idle(); }, patience(8, streamed)) && A::tx_drained() && !A::tx_drained();
            (void)wait([] { return far_edge_; }, patience(4, streamed));
            std::array<uint8_t, 8> got{};
            verdict("five bytes more: told at the line's idle, tx_idle() after them",
                    looked && queued && ended && far_edge_ && B::read_bulk(got) == 5u && got[0] == 9u && got[4] == 5u);
            // Told once until it looks again: what comes meanwhile rings no bell.
            const bool empty = !B::read_byte(b);
            far_edge_ = false;
            bool twice = A::write_bulk(five) == 5u;
            (void)wait([] { return far_edge_; }, patience(9, streamed));
            const bool first = far_edge_;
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
            pause(2u * streamed);
            dma_entries_ = 0;
            Flow runs{.total = 8u * 16u, .salt = 900};
            for (uint32_t i = 0; i < 8u; ++i) {
                std::array<uint8_t, 16> run;
                for (uint8_t& v : run) {
                    v = byte(runs.salt + runs.sent++);
                }
                (void)A::write_bulk(run);
                (void)wait([] { return A::tx_idle(); }, patience(18, streamed));
                pause(streamed);
                for (uint32_t look = 0; look < 40u; ++look) {
                    Tools::template drink<B>(runs);
                }
            }
            const uint32_t entries = dma_entries_;
            Desk::bench.at_most("DMA entries for eight runs of sixteen bytes", entries,
                                8u + runs.total / tx_size + 1u + runs.total / (rx_size / 2u) + 1u);
            verdict("and the runs are whole", runs.whole());
            finish<A, B>();

            // A bad frame under the receive engine: counted, kept from the ring, the
            // next one delivered (33.8.4, DDRE).
            near_body_ = [] { near_edge_ = A::isr() || near_edge_; };
            dma_body_ = [] { near_edge_ = A::dma_isr() || near_edge_; };
            ok = A::init(Desk::clock, hz / streamed, even_parity);
            ok = Tools::template open<F, Desk::far_pins>({.format = nine_bits, .brr = streamed}) && ok;
            Tools::template quiet<F>(streamed);
            pause(20u * streamed);
            forget<A>();
            const uint32_t before = A::rx_skips();
            uint32_t bad = 0, came = 0, wrong = 0, sent = 0;
            for (uint32_t i = 0; i < 24u; ++i) {
                const bool spoiled = i % 7u == 3u;
                (void)Tools::template put<F>(with_parity(byte(i), !spoiled), frame_limit);
                (void)sent_all<F>();
                bad += spoiled;
                sent += !spoiled;
                (void)wait([&] { return spoiled ? A::parity_errors() == bad : A::rx_pending() != 0u; }, patience(3, streamed));
                while (A::read_byte(b)) {
                    ++came;
                    wrong += spoiled || b != byte(i);
                }
            }
            verdict("a wrong parity under the receive engine is counted and kept out, the others delivered",
                    ok && came == sent && wrong == 0u && A::parity_errors() == bad && static_cast<uint8_t>(A::rx_skips() - before) == bad);
            if (came != sent || A::parity_errors() != bad) {
                say(came, " of ", sent, " came, ", A::parity_errors(), " of ", bad, " told");
            }
            // In a row, with no silence between them: each error is an entry of its
            // own, so a parity flag that waited for the idle line would be one of three.
            const auto in_a_row = [&](bool framing) {
                A::release();
                bool sent_ok = A::init(Desk::clock, hz / streamed, framing ? UartFormat{} : even_parity);
                pause(20u * streamed);
                forget<A>();
                for (uint32_t i = 0; i < 3u; ++i) {
                    sent_ok = Tools::template put<F>(framing ? with_stop(byte(i), false) : with_parity(byte(i), false), frame_limit) && sent_ok;
                }
                sent_ok = sent_all<F>() && sent_ok;
                pause(3u * 12u * streamed);
                return sent_ok && (framing ? A::frame_errors() : A::parity_errors()) == 3u && A::rx_pending() == 0u;
            };
            verdict("three wrong parities in a row are three", in_a_row(false));
            verdict("and three frames with no stop bit", in_a_row(true));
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
            // Seven data bits and a parity: RDR would give the channel both.
            verdict("a frame whose parity the channel could not take off is refused",
                    !A::init(Desk::clock, hz / streamed, {.bits = UartBits::eight, .parity = UartParity::even}));
            A::release();
            Tools::template close<F, Desk::far_pins>();
            near_body_ = nothing;
            dma_body_ = nothing;
        }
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
                                                           A::set_baud(Desk::clock, quick) == BaudChange::closed &&
                                                           A::prepare(hz) == ClockReady::ready);
        A::commit(hz / 2u);
        verdict("and the clock's verbs leave it alone", N::regs().BRR == 0u);
        N::bus_clock(false);

        bool ok = start<A, B>(2u * streamed);
        verdict("the rate in force", A::actual_baud(hz) == hz / *usart_brr(hz, slow) && A::can_baud(hz, quick) &&
                                         !A::can_baud(hz, hz) && A::can_baud(Desk::clock, slow) &&
                                         A::actual_baud(Desk::clock) == A::actual_baud(hz) && A::min_hz_for(1000) == 16'000u);
        verdict("an unreachable one is refused, and nothing moves",
                A::set_baud(hz, hz) == BaudChange::unreachable && N::regs().BRR == *usart_brr(hz, slow));
        const std::array<uint8_t, 12> run{1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12};
        (void)A::write_bulk(run);
        verdict("busy while a frame is on its way", A::set_baud(hz, quick) == BaudChange::busy && A::prepare(hz) == ClockReady::busy &&
                                                        N::regs().BRR == *usart_brr(hz, slow));
        (void)wait([] { return A::tx_idle() && B::rx_pending() == 12u; }, patience(14, 2u * streamed));
        std::array<uint8_t, 12> got{};
        verdict("and the frames are whole", B::read_bulk(got) == 12u && got == run);
        ok = A::set_baud(hz, quick) == BaudChange::done && B::set_baud(Desk::clock, quick) == BaudChange::done && ok;
        verdict("done, at both ends", ok && N::regs().BRR == *usart_brr(hz, quick) && N::enabled());
        pause(30u * streamed);
        forget<A>();
        forget<B>();
        Flow there{.total = 60, .salt = 70}, back{.total = 60, .salt = 71};
        verdict("a stream at the new rate", stream<A, B>(there, back, streamed));
        // The clock's verbs, with the clock where it is: the divisor alone moves.
        (void)wait([] { return A::tx_idle(); }, patience(10, streamed));
        verdict("a clock too slow for the rate cannot, one that serves is ready",
                A::prepare(quick * 8u) == ClockReady::cannot && A::prepare(hz / 2u) == ClockReady::ready && A::serves(1u));
        A::commit(quick * 8u);
        const bool kept = N::regs().BRR == *usart_brr(hz, quick);
        A::commit(hz / 2u);
        verdict("commit() writes the divisor the new clock asks for, or nothing",
                kept && N::regs().BRR == *usart_brr(hz / 2u, quick) && N::enabled());
        verdict("fail_over() follows where it can", !A::fail_over(quick * 8u) && A::fail_over(hz) &&
                                                        N::regs().BRR == *usart_brr(hz, quick));
        // Characters just received: some are in the FIFO until the burst's end is
        // told, and the change waits for them.
        (void)wait([] { return A::tx_idle() && B::tx_idle(); }, patience(10, streamed));
        for (const uint32_t n : {1u, 3u, 5u}) {
            (void)B::write_bulk(std::span{run}.first(n));
            (void)wait([] { return B::tx_idle(); }, patience(n + 2u, streamed));
            pause(streamed);
            // What the ring has not got is still in the receiver, and both verbs say
            // so; a core whose looks are ten bits apart finds it moved by itself.
            const bool in_the_fifo = A::rx_pending() < n;
            const BaudChange first = A::set_baud(hz, slow);
            const bool moved = A::rx_pending() == n;
            BaudChange then = first;
            const bool done = wait([&] {
                then = then == BaudChange::busy ? A::set_baud(hz, slow) : then;
                return then == BaudChange::done;
            }, patience(3, streamed));
            std::array<uint8_t, 8> kept{};
            const bool all = A::read_bulk(kept) == n && std::equal(run.begin(), run.begin() + n, kept.begin());
            verdict("a change asked for right behind characters received loses none of them",
                    n == 1u ? ", of one" : n == 3u ? ", of three" : ", of five",
                    done && all && (!in_the_fifo || moved || first == BaudChange::busy));
            (void)A::set_baud(hz, quick);
            pause(30u * streamed);
            forget<A>();
            forget<B>();
        }
        (void)B::write_bulk(std::span{run}.first(3));
        (void)wait([] { return B::tx_idle(); }, patience(5, streamed));
        pause(streamed);
        const bool waiting = A::rx_pending() < 3u;
        const ClockReady answer = A::prepare(hz / 2u);
        const bool by_itself = A::rx_pending() == 3u;
        verdict("and a clock's change waits for them too",
                (!waiting || by_itself || answer == ClockReady::busy) &&
                    wait([] { return A::prepare(hz / 2u) == ClockReady::ready; }, patience(3, streamed)) &&
                    A::rx_pending() == 3u);
        forget<A>();
        finish<A, B>();
        if constexpr (engines) {
            rate_on_engines();
        }
        verdict("a rate out of reach is no port", !A::init(Desk::clock, hz) && !A::init(Desk::clock, 0));
    }

    /// The same under the engines, whose receive channel stays armed across the
    /// change ("The DMA requests are also reset when UE = 0 so the DMA channel
    /// must be disabled before resetting the UE bit", 33.8.1): with characters
    /// unread in both rings, what was there stays and what comes after is whole.
    static void rate_on_engines() {
        using A = UsartV4Uart<N, Desk::near_pins, rx_size, tx_size, typename Desk::NearTx, typename Desk::NearRx>;
        using B = UsartV4Uart<F, Desk::far_pins, rx_size, tx_size, typename Desk::FarTx, typename Desk::FarRx>;
        bool ok = start<A, B>(2u * streamed);
        std::array<uint8_t, 10> run;
        for (uint32_t i = 0; i < run.size(); ++i) {
            run[i] = byte(i);
        }
        ok = A::write_bulk(run) == run.size() && B::write_bulk(run) == run.size() && ok;
        ok = wait([] { return A::tx_idle() && B::tx_idle() && A::rx_pending() == 10u && B::rx_pending() == 10u; },
                  patience(12, 2u * streamed)) && ok;
        ok = A::set_baud(hz, hz / streamed) == BaudChange::done && B::set_baud(Desk::clock, hz / streamed) == BaudChange::done && ok;
        verdict("on the engines too, done at both ends", ok && N::regs().BRR == *usart_brr(hz, hz / streamed) && N::enabled());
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
        verdict("lets go of every pad", let_go<NearTxPad, FarRxPad>() && let_go<NearRxPad, FarTxPad>() &&
                                              let_go<FarTxPad, NearRxPad>() && let_go<FarRxPad, NearTxPad>());
        N::bus_clock(true);
        verdict("and leaves the instance off", !N::enabled());
        // An instance somebody left running, with fields no port writes.
        const bool left = N::configure({}, 0x0200) && N::guard_time(0x33) && N::block_length(0x55);
        N::enable(true);
        const bool over = start<A, B>(streamed) && N::regs().GTPR == 0u && (N::regs().RTOR & Regs::Rtor::blen) == 0u;
        Flow there{.total = 20, .salt = 5}, back{.total = 20, .salt = 6};
        verdict("a port over an instance left running starts from its reset", left && over && stream<A, B>(there, back, streamed));
        finish<A, B>();
        N::reset();
        N::bus_clock(false);
        if constexpr (engines) {
            using D = UsartV4Uart<N, Desk::near_pins, rx_size, tx_size, typename Desk::NearTx, typename Desk::NearRx>;
            for (uint32_t round = 0; round < 2u; ++round) {
                near_body_ = [] { (void)D::isr(); };
                dma_body_ = [] { (void)D::dma_isr(); };
                bool ok = D::init(Desk::clock, hz / streamed);
                ok = Tools::template open<F, Desk::far_pins>({.brr = streamed}) && ok;
                Tools::template quiet<F>(streamed);
                forget<D>();
                (void)D::write_byte(0x5E);
                const bool out = Tools::template get<F>(frame_limit) == Got{0x5E, 0u, true};
                const bool in = Tools::template put<F>(0x6D, frame_limit) &&
                                wait([] { return D::rx_pending() == 1u; }, patience(3, streamed));
                (void)wait([] { return D::tx_idle(); }, patience(3, streamed));
                D::release();
                verdict("on the engines too", round == 0u ? "" : ", twice", ok && out && in);
                verdict("its channels stopped", Desk::NearRx::idle() && !Desk::NearTx::busy());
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
        using A = UsartV4Uart<N, Desk::near_pins, rx_size, tx_size, typename Desk::NearTx, typename Desk::NearRx>;
        using B = UsartV4Uart<F, Desk::far_pins, rx_size, tx_size, typename Desk::FarTx, typename Desk::FarRx>;
        bool ok = start<A, B>(streamed);
        std::array<uint8_t, tx_size - 2u> run;
        for (uint32_t i = 0; i < run.size(); ++i) {
            run[i] = byte(i);
        }
        ok = A::write_bulk(run) == run.size() && B::write_bulk(run) == run.size() && ok;
        ok = wait([] { return A::rx_pending() >= 3u; }, patience(6, streamed)) && ok;
        const bool under_way = !A::tx_idle() && !B::tx_idle();
        A::release();
        verdict("released under a block and a stream: its channels stopped, its rings empty",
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

    // =============================================================================
    // v - the wake-up flag
    // =============================================================================

    /// WUF rises whether the chip sleeps or not (33.5.21), so its three sources
    /// are judged with the core awake. The end of a Stop is the family's.
    static void wake_flag() {
        if constexpr (N::exti_line == 0xFFu) {
            Desk::bench.skip("the near instance does not wake the chip");
        } else {
            struct Source {
                UsartWakeSource source;
                const char* name;
            };
            for (const Source& s : {Source{UsartWakeSource::start_bit, "a start bit"},
                                    Source{UsartWakeSource::receive_ready, "a character received"},
                                    Source{UsartWakeSource::address_match, "its address"}}) {
                const bool by_address = s.source == UsartWakeSource::address_match;
                const bool ok = open_both({.brr = watched, .fifo = false}, [&s, by_address] {
                    return N::wake_from_stop(s.source) &&
                           (!by_address || N::mute_mode({.wake = MuteWake::address_mark, .address = 0x03}));
                }, [] { return true; });
                N::clear_flags(UsartClear::wuf);
                bool other = true;
                if (by_address) {
                    (void)Tools::template put<F>(0x84, frame_limit);
                    (void)sent_all<F>();
                    other = !N::flag(UsartFlag::wuf);
                }
                (void)Tools::template put<F>(by_address ? 0x83 : 0x7E, frame_limit);
                Instant at{};
                const bool rose = Tools::template rise<N>(UsartFlag::wuf, at, frame_limit);
                // The start bit is told before the character is in.
                const bool early = !N::flag(UsartFlag::rxne);
                (void)sent_all<F>();
                N::clear_flags(UsartClear::wuf);
                verdict("WUF rises on ", s.name, ok && other && rose && !N::flag(UsartFlag::wuf) &&
                                                     (s.source != UsartWakeSource::start_bit || early));
                close_both();
            }
            using W = NearUart<Options{.kernel_clock = Desk::awake, .wake_from_stop = UsartWakeSource::start_bit}>;
            near_body_ = [] { (void)W::isr(); };
            bool ok = W::init(Desk::clock, hz / streamed);
            ok = Tools::template open<F, Desk::far_pins>({.brr = streamed}) && ok;
            Tools::template quiet<F>(streamed);
            forget<W>();
            const bool line = C::wake_line(N::exti_line);
            const uint32_t from = W::wakes();
            (void)Tools::template put<F>(0x18, frame_limit);
            uint8_t b = 0;
            const bool came = wait([&b] { return W::read_byte(b); }, patience(3, streamed));
            verdict("the transport arms its wake line and counts the wake", ok && line && came && b == 0x18u && static_cast<uint8_t>(W::wakes() - from) == 1u);
            W::release();
            verdict("and release() takes the line back", !C::wake_line(N::exti_line));
            Tools::template close<F, Desk::far_pins>();
            near_body_ = nothing;
        }
    }
};

} // namespace brio
