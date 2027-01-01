/*
 * dma_v2_suite.hpp
 *
 * The test suite of ST's DMA controller, version 2 (brio/st/dma_v2.hpp): one
 * set of letters for every chip that carries the block, and for its model on
 * a PC. It judges the driver against the block's description, the manual's
 * (RM0090 chapter 10, whose section and table numbers are used here) and the
 * registers' (brio/st/regs/dma_v2.hpp), and nothing else: not the core, not
 * its compiler, not which peripheral sits on which request, which is the
 * chip's table.
 *
 * NO WIRE. Most letters move memory to memory. The ones that need a
 * peripheral's requests take them from the desk's PORT, a transmitter whose
 * frames come back on its own receiver inside the chip: a USART in
 * single-wire mode on a pad that reaches nothing.
 *
 * THE DESK is the type the suite is a template over:
 *
 *     struct Desk {
 *         using Chip = ...;                  // the chip's table of the block (DmaV2Chip)
 *         using Clock = ...;                 // the program's clock, running, and
 *         static constexpr Clock clock{};    // one object of it
 *         static volatile void* reserved();  // an address no DMA access reaches, on a word
 *         template <typename F>              // optional, for a block that lists the
 *         static void against_the_rules(F);  // rules broken: call it, and list none
 *         struct Port {                      // the requester, one byte a frame of ten bits
 *             static constexpr DmaV2Cell tx_cell, rx_cell;  // where its two requests sit
 *             static constexpr uint32_t shortest_bit;       // in cycles
 *             static bool open(uint32_t bit_cycles);        // both ways on, no request asked
 *             static void close();
 *             static volatile void* tx(), rx();             // the data registers
 *             static void ask_tx(bool), ask_rx(bool);       // let the flags ask the DMA
 *             static bool sent();                           // the transmitter at rest
 *             static bool overrun();                        // a frame was lost
 *             static void drain();                          // throw away what stands, flags too
 *         };
 *         static uint32_t cycles();          // a counter at the clock's rate, 32 bits, that
 *                                            // interrupts masked for long do not stop
 *         static void idle();                // one turn of a wait with no register in it
 *         static void clear_pending(Chip::Irq);
 *         using Console = ...;               // where print() goes
 *         static inline ... bench;           // a TestBench, or anything with its verdicts' verbs
 *     };
 *     using Suite = brio::DmaV2Suite<Desk>;
 *
 * The program binds Suite::isr() to every vector a stream reports on, calls
 * Suite::letters() once and drives the bench's menu.
 *
 * HOW A VERDICT STAYS INDEPENDENT OF THE CORE. What is judged is what was
 * moved, how much, in which order between streams, and which flags stand:
 * none of it asks the core to be quick. Where a handler or a reader has to
 * keep up with the Port, tempo() measures what a look at the block costs this
 * core and sets the Port's rate from it.
 *
 * TWO THINGS NO LETTER DOES. None reads SxCR in the cycles after it set EN,
 * which on some parts wedges the stream (brio/st/dma_v2.hpp, "four facts"):
 * between a start and the first verb that loads SxCR of a stream still
 * running there is a microsecond at least (rest() is two of them), or a half
 * mark that comes later than that. A stream whose flag says that it has
 * stopped is read at once.
 * And none judges the FIFO error flag of a stream a peripheral paces: its
 * request stands before the stream is enabled, and whether the FIFO's first
 * item counts as an underrun then, the manual does not say (10.3.18).
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <span>
#include <utility>

#include "st/dma_v2.hpp"
#include "util/dma_owner.hpp"
#include "util/print.hpp"
#include "util/ring.hpp"

#include "suite_tools.hpp"

namespace brio {

/// Where a request reaches a stream (10.3.3).
struct DmaV2Cell {
    uint8_t controller, stream, channel;
};

/// The tag the suite owns a stream by (util/dma_owner.hpp).
template <uint8_t n, uint8_t s>
struct DmaV2ByHand {};

template <typename Desk>
class DmaV2Suite : SuiteTools<Desk> {
    using Tools = SuiteTools<Desk>;
    using Tools::pause;
    using Tools::say;
    using Tools::us;

    using C = typename Desk::Chip;
    using Port = typename Desk::Port;
    using Regs = DmaV2Regs;
    using Cr = Regs::Cr;
    using Fcr = Regs::Fcr;
    using Priority = typename C::DmaPriority;
    using Config = DmaV2Config<Priority>;
    using Transfer = DmaV2Transfer<Priority>;

    template <uint8_t n>
    static constexpr bool copies_memory() {
        if constexpr (C::template dma_present<n>()) {
            return C::template dma_memory_to_memory<n>();
        } else {
            return false;
        }
    }
    /// The controller whose streams the letters copy memory with, and three of
    /// them that the Port leaves alone.
    static constexpr uint8_t copier = copies_memory<2>() ? 2 : 1;
    static_assert(copies_memory<copier>());
    static constexpr DmaV2Cell txc = Port::tx_cell;
    static constexpr DmaV2Cell rxc = Port::rx_cell;
    static_assert(txc.controller != rxc.controller || txc.stream != rxc.stream);
    static constexpr bool port_takes(uint8_t s) {
        return (txc.controller == copier && txc.stream == s) || (rxc.controller == copier && rxc.stream == s);
    }
    static constexpr uint8_t spare(uint8_t nth) {
        uint8_t s = 0;
        while (port_takes(s) || nth-- != 0u) {
            ++s;
        }
        return s;
    }
    static constexpr uint8_t copy_stream = [] {
        uint8_t s = Regs::stream_count - 1u;
        while (port_takes(s)) {
            --s;
        }
        return s;
    }();

    // What the suite programs by hand it claims; the copy engine claims its
    // stream itself.
    template <uint8_t n, uint8_t s>
    static constexpr bool by_hand = dma_claim<DmaSlotId<n, s>, DmaV2ByHand<n, s>>;
    static_assert(by_hand<txc.controller, txc.stream> && by_hand<rxc.controller, rxc.stream> && by_hand<copier, spare(0)> &&
                  by_hand<copier, spare(1)>);

    using Tx = DmaV2TxEngine<C, txc.controller, txc.stream, txc.channel, uint32_t>;
    using Rx = DmaV2RxEngine<C, rxc.controller, rxc.stream, rxc.channel, uint32_t>;
    using RingRx = DmaV2RxEngine<C, rxc.controller, rxc.stream, rxc.channel, uint8_t>;
    using Copy = DmaV2CopyEngine<C, copier, copy_stream>;
    using One = DmaV2Stream<C, copier, spare(0)>;
    using Two = DmaV2Stream<C, copier, spare(1)>;
    using CopySt = DmaV2Stream<C, copier, copy_stream>;
    using TxSt = DmaV2Stream<C, txc.controller, txc.stream>;
    using RxSt = DmaV2Stream<C, rxc.controller, rxc.stream>;

    static constexpr uint32_t moved_whole = DmaFlag::half | DmaFlag::complete;

public:
    DmaV2Suite() = delete;

    static void letters() {
        auto& b = Desk::bench;
        b.letter('a', "the registers of every stream against their description", registers);
        b.letter('b', "a stream's verbs: what each writes, and what is refused", verbs);
        b.letter('c', "every stream of every controller: its own flags, its own line", every_stream);
        b.letter('d', "the FIFO's thresholds against the bursts, table 49 cell by cell", bursts);
        b.letter('e', "the widths and the increments, every pair of them", widths);
        b.letter('f', "the copy engine, at every alignment", copy);
        b.letter('g', "the arbiter: the level, then the stream's number", arbiter);
        b.letter('h', "a transfer error: the stream down, and up again", transfer_error);
        b.letter('i', "a block stopped at many moments, and picked up again", stopped);
        b.letter('j', "the transmit and the receive engine, a run at a time", one_shot);
        b.letter('k', "the FIFO between a requester and memory", fifo);
        b.letter('l', "a circular block", circular);
        b.letter('m', "the receive engine's ring, lap after lap", ring);
        b.letter('n', "two memories in turn", double_buffer);
        b.letter('o', "a block given up at many moments", abandon);
        b.letter('p', "a requester that stops asking in the middle of a block", released);
        b.letter('q', "flags nobody armed, and the peripheral as flow controller", flags);
    }

    /// Every vector of the DMA streams.
    static void isr() {
        if (vector_ != nullptr) {
            vector_();
        } else {
            strays_ = strays_ + 1u;
        }
    }

private:
    // =============================================================================
    // The instruments
    // =============================================================================

    /// Longer than any block here lasts, on any core: what a wait that fails
    /// costs.
    static constexpr uint32_t patience = us(40'000);

    template <typename Cond>
    static bool wait(Cond cond) {
        const bool came = Tools::wait(cond, patience);
        fence();
        return came;
    }
    /// The controller reads and writes memory behind the compiler's back.
    static void fence() { std::atomic_signal_fence(std::memory_order_seq_cst); }

    template <uint8_t n, typename F>
    static void controller(F& f) {
        if constexpr (C::template dma_present<n>()) {
            f.template operator()<n>();
        }
    }
    /// f<n>() for each controller of the part.
    template <typename F>
    static void controllers(F f) {
        controller<1>(f);
        controller<2>(f);
    }
    /// f<s>() for each stream.
    template <typename F>
    static void streams(F f) {
        [&]<uint8_t... s>(std::integer_sequence<uint8_t, s...>) {
            (f.template operator()<s>(), ...);
        }(std::make_integer_sequence<uint8_t, Regs::stream_count>{});
    }
    static const char* digit(uint8_t n) { return n == 1u ? "1" : "2"; }

    /// Every controller clocked and as a reset leaves it, every line off, the
    /// engines holding nothing, the requester closed.
    static void quiet() {
        Port::close();
        controllers([]<uint8_t n> {
            DmaV2<C, n>::init();
            streams([]<uint8_t s> {
                C::Interrupts::disable(DmaV2<C, n>::irq(s));
                Desk::clear_pending(DmaV2<C, n>::irq(s));
            });
        });
        Tx::stop();
        Rx::stop();
        RingRx::stop();
        Copy::arm();
        vector_ = nullptr;
        strays_ = 0;
        flags_ = 0;
        entries_ = 0;
        moved_ = 0;
        filled_ = false;
        fill();
    }

    // ---- the memory -----------------------------------------------------------------

    static constexpr size_t room = 1024;
    alignas(16) static inline std::array<uint8_t, room> from_{};
    alignas(16) static inline std::array<uint8_t, room> to_{};

    static constexpr uint8_t byte(size_t i) { return static_cast<uint8_t>(Tools::word(static_cast<uint32_t>(i))); }
    static constexpr uint8_t untouched(size_t i) { return static_cast<uint8_t>(~byte(i)); }
    /// The source's bytes, and the target's all different from what a block
    /// puts there.
    static void fill() {
        for (size_t i = 0; i < room; ++i) {
            from_[i] = byte(i);
            to_[i] = untouched(i);
        }
        fence();
    }
    /// The target holds the source's first `bytes` from `at` on, and nothing
    /// else of it moved.
    static bool copied(size_t at, size_t bytes) { return holds(at, bytes, room); }
    /// The same, asking nothing of what lies between `at + bytes` and `next`.
    static bool holds(size_t at, size_t bytes, size_t next) {
        fence();
        for (size_t i = 0; i < room; ++i) {
            const bool in = i >= at && i < at + bytes;
            if (!in && next != room && i >= at + bytes && i < next) {
                continue;
            }
            const uint8_t due = in ? byte(i - at) : untouched(i);
            if (to_[i] != due) {
                say("byte ", i, " of the target: ", hex(to_[i]), " for ", hex(due));
                return false;
            }
        }
        return true;
    }
    template <typename T>
    static T* at(std::array<uint8_t, room>& where, size_t byte = 0) {
        return reinterpret_cast<T*>(where.data() + byte);
    }
    static volatile void* reserved() { return Desk::reserved(); }

    /// One block of memory to memory, `count` items of one width.
    static Transfer block(uint16_t count, size_t to = 0, DmaWidth w = DmaWidth::word) {
        return {.peripheral = from_.data(),
                .memory = to_.data() + to,
                .count = count,
                .config = {.direction = DmaDirection::memory_to_memory,
                           .peripheral_increment = true,
                           .peripheral_width = w,
                           .memory_width = w,
                           .use_fifo = true,
                           .fifo_threshold = DmaFifoThreshold::full}};
    }
    /// A block no request reaches: channel 0, whose peripherals are asleep.
    static Transfer unasked(uint16_t count) {
        Transfer t = block(count, 0, DmaWidth::byte);
        t.config.direction = DmaDirection::peripheral_to_memory;
        return t;
    }

    // ---- the interrupts ---------------------------------------------------------------

    static inline void (*volatile vector_)() = nullptr;
    static inline volatile uint32_t strays_ = 0;    ///< entries with nothing of ours pending
    static inline volatile uint32_t flags_ = 0;     ///< what the bodies reported
    static inline volatile uint32_t entries_ = 0;
    static inline volatile uint32_t moved_ = 0;     ///< what complete() reported, summed
    static inline volatile bool filled_ = false;    ///< the receive engine's run is over
    static inline volatile bool low_at_end_ = true; ///< EN read 0 at every end a handler saw

    static void note(uint32_t f) {
        if (f == 0u) {
            strays_ = strays_ + 1u;
            return;
        }
        entries_ = entries_ + 1u;
        flags_ = flags_ | f;
    }
    template <typename St>
    static void on_stream() {
        note(St::isr());
    }
    /// The two engines of a transport.
    static void on_transport() {
        const uint8_t t = Tx::service();
        const uint8_t r = Rx::service();
        note(static_cast<uint32_t>(t) | r);
        if ((t & Tx::flag_error) != 0u) {
            (void)Tx::abandon();
        } else if ((t & Tx::flag_complete) != 0u) {
            low_at_end_ = low_at_end_ && !TxSt::enabled();
            moved_ = moved_ + Tx::complete();
        }
        if ((r & Rx::flag_error) != 0u) {
            (void)Rx::abandon();
        } else if ((r & Rx::flag_complete) != 0u) {
            low_at_end_ = low_at_end_ && !RxSt::enabled();
            filled_ = true;
        }
    }

    /// Writes the manual forbids and says what becomes of: a desk whose block
    /// lists the rules broken takes these for meant.
    template <typename F>
    static void against_the_rules(F f) {
        if constexpr (requires { Desk::against_the_rules(f); }) {
            Desk::against_the_rules(f);
        } else {
            f();
        }
    }

    // ---- time --------------------------------------------------------------------------

    /// What one look at a stream costs this core, in cycles, rounded up.
    static uint32_t turn() {
        constexpr uint32_t looks = 64;
        const uint32_t t0 = Desk::cycles();
        for (uint32_t i = 0; i < looks; ++i) {
            (void)One::flags();
        }
        return (Desk::cycles() - t0 + looks - 1u) / looks;
    }
    /// The bit of a Port a handler and a reader keep up with: a frame, ten of
    /// them, is forty looks - an entry, a dozen accesses and the code around
    /// them, twice.
    static uint32_t tempo() { return std::max(Port::shortest_bit, 4u * turn()); }
    static uint32_t frame(uint32_t bit) { return 10u * bit; }
    /// The last frame's way through the stream, and an enable's into SxCR.
    static void rest() { pause(us(2)); }

    /// The Port emptied. Its receive request is down meanwhile: a data
    /// register read by the core under a standing request can leave the
    /// stream a beat nobody asked for (docs/stm32f4/dma.md).
    static void drained() {
        Port::ask_rx(false);
        Port::drain();
        Port::ask_rx(true);
    }
    /// The Port open, the engines of a transport bound to it, both its
    /// requests asked: what is started from here on runs.
    static bool link(uint32_t bit) {
        const bool open = Port::open(bit);
        Port::drain();
        filled_ = false;
        vector_ = &on_transport;
        Rx::arm(Port::rx());
        Tx::arm(Port::tx());
        Port::ask_rx(true);
        Port::ask_tx(true);
        return open;
    }
    /// `bytes` of the source from `at` on sent, and every frame through.
    static bool send(size_t at, uint16_t bytes) {
        bool ok = Tx::start(std::span<const uint8_t>(from_.data() + at, bytes));
        ok &= wait([] { return !Tx::busy() && Port::sent(); });
        rest();
        return ok;
    }

    // =============================================================================
    // a, b: the registers and the verbs
    // =============================================================================

    struct Six {
        uint32_t cr = 0, ndtr = 0, par = 0, m0ar = 0, m1ar = 0;
        uint32_t fcr = 0x21;
        bool operator==(const Six&) const = default;
    };
    template <typename St>
    static Six read() {
        auto& r = St::regs();
        return {r.CR, r.NDTR, r.PAR, r.M0AR, r.M1AR, r.FCR};
    }
    static constexpr uint32_t fifo_empty = Fcr::fs.of(4);

    /// Two words of each register that differ in every bit a stream at rest
    /// takes, EN low, no reserved code; the other one in the next stream.
    /// PBURST is non-zero in the word that has DMDIS set alone: "in direct
    /// mode, these bits are forced to 0x0 by hardware" (10.5.5), and the
    /// manual does not add, as it does for MBURST, that EN has to be set.
    static constexpr Six pattern(uint8_t s, bool other) {
        const uint32_t flip = other ? 0xFFFF'FFFFu : 0u;
        const bool first = (s % 2u != 0u) != other;
        const uint32_t cr = first ? Cr::chsel.of(5) | Cr::mburst.of(1) | Cr::pburst.of(3) | Cr::ct | Cr::pl.of(1) | Cr::pincos |
                                        Cr::msize.of(2) | Cr::psize.of(1) | Cr::minc | Cr::circ | Cr::dir.of(1) | Cr::tcie | Cr::teie
                                  : Cr::chsel.of(2) | Cr::mburst.of(2) | Cr::dbm | Cr::pl.of(2) | Cr::msize.of(1) | Cr::psize.of(2) |
                                        Cr::pinc | Cr::dir.of(2) | Cr::pfctrl | Cr::htie | Cr::dmeie;
        const uint32_t fcr = first ? Fcr::feie | Fcr::dmdis | Fcr::fth.of(2) : Fcr::fth.of(1);
        return {cr, (Tools::word(s) ^ flip) & 0xFFFFu, Tools::word(16u + s) ^ flip, Tools::word(32u + s) ^ flip,
                Tools::word(48u + s) ^ flip, fcr | fifo_empty};
    }

    static void registers() {
        controllers([]<uint8_t n> {
            using D = DmaV2<C, n>;
            D::bus_clock(false);
            const bool closed = !D::bus_clock();
            quiet();
            Desk::bench.verdict("the clock gate closes and opens, controller ", digit(n), closed && D::bus_clock());

            D::reset();
            const auto fresh = [] {
                bool all = D::low_flags() == 0u && D::high_flags() == 0u;
                streams([&]<uint8_t s> { all &= read<DmaV2Stream<C, n, s>>() == Six{}; });
                return all;
            };
            Desk::bench.verdict("zero after the reset, and SxFCR 0x21, controller ", digit(n), fresh());

            for (const bool other : {false, true}) {
                streams([&]<uint8_t s> {
                    const Six v = pattern(s, other);
                    auto& r = DmaV2Stream<C, n, s>::regs();
                    r.FCR = v.fcr;   // before SxCR: direct mode, the reset state, holds PBURST at 0
                    r.CR = v.cr;
                    r.NDTR = v.ndtr;
                    r.PAR = v.par;
                    r.M0AR = v.m0ar;
                    r.M1AR = v.m1ar;
                });
                bool kept = true;
                streams([&]<uint8_t s> { kept &= read<DmaV2Stream<C, n, s>>() == pattern(s, other); });
                Desk::bench.verdict(other ? "and its complement, controller " : "each stream keeps its own six words, controller ",
                                    digit(n), kept);
            }
            D::reset();
            Desk::bench.verdict("reset() brings every one back, controller ", digit(n), fresh());

            // The stream enabled with no request, so that nothing moves: what
            // "can be written only if EN is 0" (10.5.5 to 10.5.7, 10.5.10).
            bool still = true;
            streams([&]<uint8_t s> {
                using St = DmaV2Stream<C, n, s>;
                still &= St::load(unasked(8));
                rest();
                const Six before = read<St>();
                constexpr uint32_t held = Cr::chsel | Cr::mburst | Cr::pburst | Cr::pl | Cr::pincos | Cr::msize.of(1) |
                                          Cr::psize.of(1) | Cr::minc | Cr::pinc | Cr::dir.of(1);
                against_the_rules([&] {
                    auto& r = St::regs();
                    r.CR = before.cr ^ held;
                    r.NDTR = 0x5A5;
                    r.PAR = before.par ^ 0x40u;
                    r.FCR = before.fcr ^ (Fcr::dmdis | Fcr::fth);
                });
                still &= (before.cr & Cr::en) != 0u && read<St>() == before;
                St::stop();
            });
            Desk::bench.verdict("EN set holds the count, SxPAR and the two configurations, controller ", digit(n), still);
        });
        quiet();
    }

    /// `c` refused by configure(), and nothing of the stream written.
    static bool refused(const Config& c) {
        const Six before = read<One>();
        return !One::configure(c) && read<One>() == before;
    }
    static bool refused(const Transfer& t) {
        const Six before = read<One>();
        return !One::prepare(t) && !One::load(t) && read<One>() == before;
    }

    static void verbs() {
        auto& b = Desk::bench;
        quiet();
        One::arm(DmaFlag::complete | DmaFlag::transfer_error | DmaFlag::fifo_error, true);
        bool ok = One::configure({.channel = 5,
                                  .direction = DmaDirection::memory_to_peripheral,
                                  .circular = true,
                                  .peripheral_increment = true,
                                  .memory_increment = false,
                                  .peripheral_width = DmaWidth::half,
                                  .memory_width = DmaWidth::word,
                                  .peripheral_burst = DmaBurst::incr8,
                                  .memory_burst = DmaBurst::incr4,
                                  .priority = C::dma_level_waits,
                                  .use_fifo = true,
                                  .fifo_threshold = DmaFifoThreshold::full});
        b.equals("configure() writes the fields and keeps the interrupts armed: SxCR", One::control(),
                 Cr::chsel.of(5) | Cr::dir.of(1) | Cr::circ | Cr::pinc | Cr::psize.of(1) | Cr::msize.of(2) | Cr::mburst.of(1) |
                     Cr::pburst.of(2) | Cr::pl.of(2) | Cr::tcie | Cr::teie);
        b.equals("SxFCR", One::fifo_control(), Fcr::feie | Fcr::dmdis | Fcr::fth.of(3) | fifo_empty);
        b.verdict("and they read back",
                  ok && One::channel() == 5u && One::circular() && One::priority() == C::dma_level_waits && !One::double_buffer() &&
                      !One::flow_controlled() && !One::direct_mode() && One::direction() == DmaDirection::memory_to_peripheral &&
                      One::fifo_status() == DmaFifoStatus::empty);
        ok = One::configure({.channel = 2,
                             .double_buffer = true,
                             .current_target_is_m1 = true,
                             .peripheral_increment_fixed4 = true,
                             .use_fifo = true,
                             .fifo_threshold = DmaFifoThreshold::quarter});
        b.equals("the other fields: SxCR", One::control(),
                 Cr::chsel.of(2) | Cr::dbm | Cr::ct | Cr::pincos | Cr::minc | Cr::tcie | Cr::teie);
        b.verdict("read back", ok && One::channel() == 2u && One::double_buffer() && One::current_target_is_m1() &&
                                   One::direction() == DmaDirection::peripheral_to_memory && !One::circular() &&
                                   One::fifo_control() == (Fcr::feie | Fcr::dmdis | fifo_empty));
        ok = One::configure({.peripheral_flow_control = true});
        b.verdict("the flow controller, in direct mode",
                  ok && One::flow_controlled() && One::direct_mode() && One::control() == (Cr::pfctrl | Cr::minc | Cr::tcie | Cr::teie) &&
                      One::fifo_control() == (Fcr::feie | fifo_empty));

        ok = One::armed() == (DmaFlag::complete | DmaFlag::transfer_error | DmaFlag::fifo_error);
        One::arm(DmaFlag::all, false);
        const auto enables = [] {
            return (One::control() & (Cr::tcie | Cr::htie | Cr::teie | Cr::dmeie)) | (One::fifo_control() & Fcr::feie);
        };
        for (const auto& [flag, bit] : {std::pair{DmaFlag::complete, uint32_t{Cr::tcie}},
                                        std::pair{DmaFlag::half, uint32_t{Cr::htie}},
                                        std::pair{DmaFlag::transfer_error, uint32_t{Cr::teie}},
                                        std::pair{DmaFlag::direct_mode_error, uint32_t{Cr::dmeie}},
                                        std::pair{DmaFlag::fifo_error, uint32_t{Fcr::feie}}}) {
            One::arm(flag, true);
            ok &= One::armed() == flag && enables() == bit;
            One::arm(flag, false);
            ok &= One::armed() == 0u && enables() == 0u;
        }
        b.verdict("arm() takes each of the five events alone, on and off", ok);

        refusals();
        running();
        quiet();
    }

    static void refusals() {
        auto& b = Desk::bench;
        const Config copy = block(8).config;
        const auto with = [](Config c, auto change) {
            change(c);
            return c;
        };
        b.verdict("refused: a ninth channel", refused(Config{.channel = 8}));
        b.verdict("refused: memory to memory circular, with two memories, in direct mode, under a flow controller (10.3.6)",
                  refused(with(copy, [](Config& c) { c.circular = true; })) &&
                      refused(with(copy, [](Config& c) { c.double_buffer = true; })) &&
                      refused(with(copy, [](Config& c) { c.use_fifo = false; })) &&
                      refused(with(copy, [](Config& c) { c.peripheral_flow_control = true; })));
        b.verdict("refused: the peripheral's flow control in a circular mode (10.3.15)",
                  refused(Config{.circular = true, .peripheral_flow_control = true}) &&
                      refused(Config{.double_buffer = true, .peripheral_flow_control = true}));
        b.verdict("refused: two widths or a burst in direct mode (10.3.12)",
                  refused(Config{.peripheral_width = DmaWidth::half}) && refused(Config{.memory_width = DmaWidth::word}) &&
                      refused(Config{.peripheral_burst = DmaBurst::incr4}) && refused(Config{.memory_burst = DmaBurst::incr4}));
        b.verdict("refused: PINCOS in direct mode or beside a peripheral burst, where the enable clears it (10.5.5)",
                  refused(Config{.peripheral_increment = true, .peripheral_increment_fixed4 = true}) &&
                      refused(Config{.peripheral_increment = true,
                                     .peripheral_increment_fixed4 = true,
                                     .peripheral_burst = DmaBurst::incr4,
                                     .use_fifo = true}));
        controllers([]<uint8_t n> {
            if constexpr (!copies_memory<n>()) {
                using St = DmaV2Stream<C, n, 0>;
                const Six before = read<St>();
                Desk::bench.verdict("refused: memory to memory on controller ", digit(n),
                                    !St::load(block(8)) && !St::configure(block(8).config) && read<St>() == before);
            }
        });

        const auto but = [](Transfer t, auto change) {
            change(t);
            return t;
        };
        const Transfer words = block(8);
        b.verdict("refused: no item, no address",
                  refused(block(0)) && refused(but(words, [](Transfer& t) { t.peripheral = nullptr; })) &&
                      refused(but(words, [](Transfer& t) { t.memory = nullptr; })));
        b.verdict("refused: an address not on its width, either port (10.3.6)",
                  refused(but(words, [](Transfer& t) { t.peripheral = from_.data() + 2; })) &&
                      refused(but(words, [](Transfer& t) { t.memory = to_.data() + 1; })) &&
                      refused(but(block(8, 0, DmaWidth::half), [](Transfer& t) { t.memory = to_.data() + 1; })));
        // Table 48, and the note of 10.3.8 with its own example.
        const auto counted = [&](uint16_t count, DmaWidth p, DmaWidth m) {
            Transfer t = block(count, 0, p);
            t.config.memory_width = m;
            return t;
        };
        b.verdict("refused: a count that leaves the last memory access short (table 48)",
                  refused(counted(3, DmaWidth::byte, DmaWidth::half)) && refused(counted(6, DmaWidth::byte, DmaWidth::word)) &&
                      refused(counted(5, DmaWidth::half, DmaWidth::word)));
        const auto lap = [&](uint16_t count, DmaBurst peripheral) {
            Transfer t = counted(count, DmaWidth::half, DmaWidth::byte);
            t.config.direction = DmaDirection::peripheral_to_memory;
            t.config.circular = true;
            t.config.memory_burst = DmaBurst::incr8;
            t.config.peripheral_burst = peripheral;
            return t;
        };
        // The peripheral's side of 10.3.8 is a multiple of the burst's beats
        // times the width in bytes: 8 for INCR4 of half-words, 16 for INCR8.
        b.verdict("refused: a circular count that breaks either port's rule (10.3.8)",
                  refused(lap(6, DmaBurst::single)) && refused(lap(12, DmaBurst::incr4)) && refused(lap(8, DmaBurst::incr8)));
        // Two memories in turn are circular whatever CIRC says (10.5.5).
        Transfer turns = lap(6, DmaBurst::single);
        turns.config.circular = false;
        turns.config.double_buffer = true;
        turns.memory1 = to_.data() + 32;
        b.verdict("the same with two memories", refused(turns));
        Transfer two = unasked(8);
        two.config.double_buffer = true;
        Transfer odd = two;
        odd.config.peripheral_width = odd.config.memory_width = DmaWidth::half;
        odd.memory1 = to_.data() + 65;
        b.verdict("refused: two memories and one address, or one out of step", refused(two) && refused(odd));

        // Single accesses are no burst: any count goes round.
        Transfer seven = unasked(7);
        seven.config.circular = true;
        seven.config.peripheral_width = seven.config.memory_width = DmaWidth::half;
        odd.memory1 = to_.data() + 66;
        two.memory1 = to_.data() + 65;
        b.verdict("and their neighbours are taken",
                  One::prepare(counted(4, DmaWidth::byte, DmaWidth::half)) && One::prepare(counted(8, DmaWidth::byte, DmaWidth::word)) &&
                      One::prepare(counted(3, DmaWidth::word, DmaWidth::byte)) && One::prepare(lap(8, DmaBurst::incr4)) &&
                      One::prepare(lap(16, DmaBurst::incr8)) && One::prepare(seven) && One::prepare(two) && One::prepare(odd) &&
                      One::configure({.channel = 7}));
    }

    static void running() {
        auto& b = Desk::bench;
        quiet();
        bool ok = One::load(unasked(8));
        rest();
        b.verdict("a stream with a block and no request is enabled and moves nothing",
                  ok && One::enabled() && One::count() == 8u && One::flags() == 0u);
        Six before = read<One>();
        ok = !One::configure({}) && !One::set_count(3) && !One::set_peripheral(to_.data()) && !One::set_memory(from_.data()) &&
             !One::set_memory1(from_.data()) && !One::set_idle_buffer(from_.data());
        b.verdict("what a running stream must not be given is refused", ok && read<One>() == before);
        const DmaProgress p = One::progress(8);
        b.verdict("progress() of a block not begun", p.remaining == 8u && p.done == 0u);
        ok = One::prepare(unasked(5));
        before = read<One>();
        b.verdict("prepare() stops it first, and writes the new block", ok && !One::enabled() && before.ndtr == 5u && One::flags() == 0u);
        ok = One::load(unasked(8));
        rest();
        ok &= One::enabled();
        One::stop();
        b.verdict("stop() lowers EN and the flags", ok && !One::enabled() && One::flags() == 0u && One::armed() == 0u);

        // A block that no request reaches does not end: what its handler would
        // hear of is the stop.
        vector_ = &on_stream<One>;
        C::Interrupts::enable(One::irq());
        ok = One::prepare(unasked(8));
        One::arm(DmaFlag::complete | DmaFlag::transfer_error, true);
        ok &= One::trigger();
        rest();
        ok &= One::load(unasked(5));
        rest();
        ok &= entries_ == 0u && strays_ == 0u && One::enabled() && One::armed() == (DmaFlag::complete | DmaFlag::transfer_error);
        One::stop();
        C::Interrupts::disable(One::irq());
        b.verdict("load() over a block with its end armed: no end is reported, and the enables stand", ok);

        // All three write registers, so all open the controller's clock gate.
        using D = DmaV2<C, copier>;
        D::bus_clock(false);
        ok = One::configure({.channel = 3}) && D::bus_clock() && One::channel() == 3u;
        D::bus_clock(false);
        ok &= One::prepare(unasked(6)) && D::bus_clock() && One::count() == 6u;
        D::bus_clock(false);
        One::arm(DmaFlag::half, true);
        ok &= D::bus_clock() && One::armed() == DmaFlag::half;
        One::arm(DmaFlag::half, false);
        b.verdict("configure(), prepare() and arm() open the clock gate", ok);

        // A stream at rest takes them one by one, and prepare() all together.
        ok = One::set_count(0x1234) && One::set_peripheral(from_.data() + 4) && One::set_memory(to_.data() + 8) &&
             One::set_memory1(to_.data() + 12);
        const Six set = read<One>();
        b.verdict("the four setters write their own register",
                  ok && set.ndtr == 0x1234u && set.par == C::dma_address(from_.data() + 4) &&
                      set.m0ar == C::dma_address(to_.data() + 8) && set.m1ar == C::dma_address(to_.data() + 12));
        Transfer t = unasked(5);
        t.config.double_buffer = true;
        t.memory1 = to_.data() + 32;
        ok = One::prepare(t);
        const Six all = read<One>();
        b.verdict("prepare() writes the block and leaves the stream down",
                  ok && !One::enabled() && all.ndtr == 5u && all.par == C::dma_address(from_.data()) &&
                      all.m0ar == C::dma_address(to_.data()) && all.m1ar == C::dma_address(to_.data() + 32));

        ok = One::prepare(block(8));
        One::arm(DmaFlag::all & ~DmaFlag::half, true);
        ok &= One::trigger() && wait([] { return One::flag(DmaFlag::complete); });
        b.verdict("trigger() starts it, all of it lands, EN falls and the half mark stands",
                  ok && copied(0, 32) && !One::enabled() && One::flags() == moved_whole && One::count() == 0u);
        const DmaProgress over = One::progress(8);
        b.verdict("progress() of a block over", over.remaining == 0u && over.done == 8u);
        ok = One::armed() == (DmaFlag::all & ~DmaFlag::half);
        One::stop();
        b.verdict("stop() after it takes the flags and the five enables down",
                  ok && One::flags() == 0u && One::armed() == 0u && !One::flag(DmaFlag::all));

        // Block after block, the flags of the last one standing at each start.
        ok = true;
        for (uint8_t i = 0; i < 4u; ++i) {
            fill();
            ok &= One::load(block(8, 16u * i)) && wait([] { return One::flag(DmaFlag::complete); }) && copied(16u * i, 32) &&
                  One::flags() == moved_whole;
        }
        b.verdict("load() after load(), four blocks", ok);
        ok = One::abort() && !One::enabled();
        DmaV2<C, copier>::reset();
        b.verdict("abort() of a stream at rest answers at once", ok && One::control() == 0u);
    }

    // =============================================================================
    // c, d, e: every stream, every burst, every width
    // =============================================================================

    /// A burst its threshold cannot feed, which configure() refuses: the
    /// enable raises FEIF and the stream disables itself, with no request
    /// (10.3.12).
    template <typename St>
    static bool mismatched(Transfer t, DmaBurst burst, uint32_t armed = 0) {
        const bool ready = St::prepare(t);
        St::arm(armed, true);
        auto& r = St::regs();
        r.CR = r.CR | Cr::mburst.of(static_cast<uint32_t>(burst));
        (void)St::enable();
        return ready;
    }

    static void every_stream() {
        // 10.5.1: where each stream's five flags sit.
        static constexpr std::array<uint8_t, 4> place{0, 6, 16, 22};
        controllers([]<uint8_t n> {
            using D = DmaV2<C, n>;
            const auto alone = [](uint8_t s, uint32_t f) {
                const uint32_t word = f << place[s % 4u];
                return D::low_flags() == (s < 4u ? word : 0u) && D::high_flags() == (s < 4u ? 0u : word) && D::stream_flags(s) == f;
            };
            // What stands beside the FIFO error of a stream the block took
            // down itself, the manual does not say (10.3.14 tells of a stop
            // by software): printed, and no verdict's.
            uint32_t beside = 0;
            bool raised = true;
            bool cleared = true;
            bool line = true;
            Transfer t = unasked(8);
            t.config.fifo_threshold = DmaFifoThreshold::quarter;
            streams([&]<uint8_t s> {
                using St = DmaV2Stream<C, n, s>;
                quiet();
                bool ok = mismatched<St>(t, DmaBurst::incr8) && wait([] { return St::flag(DmaFlag::fifo_error); });
                rest();
                const uint32_t stand = St::flags();
                beside |= stand & ~DmaFlag::fifo_error;
                ok &= (stand & DmaFlag::fifo_error) != 0u && alone(s, stand) && !St::enabled();
                if (!ok) {
                    Tools::say("stream ", s, ": LISR ", hex(D::low_flags()), ", HISR ", hex(D::high_flags()));
                }
                raised &= ok;
                St::clear(DmaFlag::all & ~DmaFlag::fifo_error);
                ok = alone(s, DmaFlag::fifo_error);
                D::clear(s, DmaFlag::fifo_error);
                cleared &= ok && alone(s, 0);

                vector_ = &on_stream<St>;
                C::Interrupts::enable(St::irq());
                ok = mismatched<St>(t, DmaBurst::incr8, DmaFlag::fifo_error) && wait([] { return entries_ != 0u; });
                rest();
                line &= ok && flags_ == DmaFlag::fifo_error && entries_ == 1u && strays_ == 0u &&
                        alone(s, St::flags() & ~DmaFlag::fifo_error);
            });
            Desk::bench.verdict("a FIFO error at the enable: its flag at each stream's own place, EN down, controller ", digit(n),
                                raised);
            Desk::bench.verdict("clear() takes the flags it is given, controller ", digit(n), cleared);
            Desk::bench.verdict("and each stream's line is the table's, entered once, controller ", digit(n), line);
            Tools::say("flags beside that error: ", hex(beside));

            // The eight streams' flags together: each reads its own, and a
            // clear takes one stream's, the ones it is given.
            quiet();
            bool ok = true;
            streams([&]<uint8_t s> { ok &= mismatched<DmaV2Stream<C, n, s>>(t, DmaBurst::incr8); });
            rest();
            const auto reads = [](uint32_t down) {
                bool own = true;
                streams([&]<uint8_t s> {
                    const uint32_t f = s == down ? 0u : DmaFlag::fifo_error;
                    const uint32_t stand = DmaV2Stream<C, n, s>::flags();
                    own &= (stand & DmaFlag::fifo_error) == f && D::stream_flags(s) == stand;
                });
                return own;
            };
            ok &= reads(8);
            D::clear(5, DmaFlag::all & ~DmaFlag::fifo_error);
            ok &= reads(8);
            D::clear(5, DmaFlag::fifo_error);
            Desk::bench.verdict("eight streams' flags side by side, one stream's cleared, controller ", digit(n), ok && reads(5));

            if constexpr (copies_memory<n>()) {
                bool landed = true;
                bool own = true;
                streams([&]<uint8_t s> {
                    using St = DmaV2Stream<C, n, s>;
                    quiet();
                    vector_ = &on_stream<St>;
                    C::Interrupts::enable(St::irq());
                    bool ok = St::prepare(block(8, 4));
                    St::arm(DmaFlag::complete, true);
                    ok &= St::trigger() && wait([] { return entries_ != 0u; });
                    landed &= ok && copied(4, 32) && St::count() == 0u && !St::enabled();
                    // The end went with the handler; the half mark, which
                    // nobody armed, stands.
                    ok = flags_ == DmaFlag::complete && entries_ == 1u && strays_ == 0u && alone(s, DmaFlag::half);
                    if (!ok) {
                        Tools::say("stream ", s, ": ", hex(St::flags()), " standing, ", hex(static_cast<uint32_t>(flags_)), " reported");
                    }
                    own &= ok;
                });
                Desk::bench.verdict("each stream moves its eight words and no more, controller ", digit(n), landed);
                Desk::bench.verdict("and reports its own end, controller ", digit(n), own);
            }
        });
        quiet();
    }

    static constexpr DmaBurst burst_of(uint8_t code) { return static_cast<DmaBurst>(code); }
    static constexpr DmaWidth width_of(uint8_t code) { return static_cast<DmaWidth>(code); }
    static constexpr DmaFifoThreshold threshold_of(uint8_t code) { return static_cast<DmaFifoThreshold>(code); }

    static void bursts() {
        auto& b = Desk::bench;
        // Table 49, a row a threshold and a bit a burst: 1 INCR4, 2 INCR8, 4 INCR16.
        static constexpr uint8_t fed[3][4]{{1, 1 | 2, 1, 1 | 2 | 4}, {0, 1, 0, 1 | 2}, {0, 0, 0, 1}};
        bool taken = true;
        bool whole = true;
        bool down = true;
        uint32_t beside = 0;   // as in letter c: printed, not judged
        for (uint8_t cell = 0; cell < 48u; ++cell) {
            const uint8_t w = cell / 16u;
            const uint8_t level = cell / 4u % 4u;
            const uint8_t burst = cell % 4u;
            const bool legal = burst == 0u || ((fed[w][level] >> (burst - 1u)) & 1u) != 0u;
            quiet();
            Transfer t = block(static_cast<uint16_t>(64u >> w), 16, width_of(w));
            t.config.fifo_threshold = threshold_of(level);
            Transfer asked = t;
            asked.config.memory_burst = burst_of(burst);
            const bool accepted = One::prepare(asked);
            bool ok = accepted == legal;
            taken &= ok;
            if (legal) {
                ok = accepted && One::trigger() && wait([] { return One::flag(DmaFlag::complete); }) && copied(16, 64) &&
                     One::flags() == moved_whole;
                whole &= ok;
            } else {
                ok = mismatched<One>(t, burst_of(burst)) && wait([] { return One::flag(DmaFlag::fifo_error); });
                rest();
                ok &= !One::enabled();
                beside |= One::flags() & ~DmaFlag::fifo_error;
                down &= ok;
            }
            if (!ok) {
                say(1u << w, " bytes, threshold ", level, ", burst ", dma_burst_beats(burst_of(burst)), ": ", hex(One::flags()));
            }
        }
        b.verdict("the driver takes the table's cells and refuses the others", taken);
        b.verdict("every cell of the table moves its block, with no FIFO error", whole);
        b.verdict("the block itself refuses the others: FEIF, and EN down", down);
        say("flags beside that error: ", hex(beside));

        // The note under the table: a peripheral burst fits in the FIFO, and
        // one that fills it does not go with three quarters.
        taken = whole = true;
        for (uint8_t cell = 0; cell < 48u; ++cell) {
            const uint8_t w = cell / 16u;
            const uint8_t level = cell / 4u % 4u;
            const uint8_t burst = cell % 4u;
            const uint32_t bytes = uint32_t{dma_burst_beats(burst_of(burst))} << w;
            const bool legal = burst == 0u || bytes < 16u || (bytes == 16u && level != 2u);
            quiet();
            Transfer t = block(static_cast<uint16_t>(64u >> w), 16, width_of(w));
            t.config.fifo_threshold = threshold_of(level);
            t.config.peripheral_burst = burst_of(burst);
            const bool accepted = One::prepare(t);
            taken &= accepted == legal;
            if (legal) {
                const bool ok = accepted && One::trigger() && wait([] { return One::flag(DmaFlag::complete); }) && copied(16, 64);
                if (!ok) {
                    say(1u << w, " bytes, threshold ", level, ", peripheral burst ", dma_burst_beats(burst_of(burst)), ": wrong");
                }
                whole &= ok;
            }
        }
        b.verdict("the peripheral port's bursts: those that fit are taken, the others refused", taken);
        b.verdict("and each moves its block", whole);
        quiet();
    }

    /// 10.3.10: the FIFO packs, the lowest address in the lowest byte; the
    /// count is in items of the peripheral port. 10.3.7: each address moves
    /// by its own width, or by four, or not at all.
    static void widths() {
        constexpr size_t bytes = 32;
        constexpr const char* source[]{"moving by its width", "moving by four (PINCOS)", "one cell"};
        for (uint8_t way = 0; way < 3u; ++way) {
            bool right = true;
            for (uint8_t pair = 0; pair < 18u; ++pair) {
                const uint8_t p = pair / 6u;
                const uint8_t m = pair / 2u % 3u;
                const bool fixed = pair % 2u != 0u;
                const size_t pw = size_t{1} << p;
                const size_t mw = size_t{1} << m;
                quiet();
                Transfer t = block(static_cast<uint16_t>(bytes / pw), 16, width_of(p));
                t.config.memory_width = width_of(m);
                t.config.peripheral_increment = way != 2u;
                t.config.peripheral_increment_fixed4 = way == 1u;
                t.config.memory_increment = !fixed;
                bool ok = One::load(t) && wait([] { return One::flag(DmaFlag::complete); });
                const size_t step = way == 0u ? pw : way == 1u ? 4u : 0u;
                const auto sent = [&](size_t i) { return byte(i / pw * step + i % pw); };
                for (size_t i = 0; i < 96u; ++i) {
                    const bool in = i >= 16u && i < 16u + (fixed ? mw : bytes);
                    ok &= to_[i] == (in ? sent(i - 16u + (fixed ? bytes - mw : 0u)) : untouched(i));
                }
                if (!ok) {
                    say(pw, " bytes to ", mw, fixed ? ", one cell" : "", ": wrong");
                }
                right &= ok;
            }
            Desk::bench.verdict("nine pairs of widths, the target moving and not, the source ", source[way], right);
        }
        quiet();
    }

    // =============================================================================
    // f: the copy engine
    // =============================================================================

    /// 10.3.11, 10.3.12: sixteen bytes a burst at a port whose address is on
    /// sixteen, single beats at one that is not or does not move.
    template <typename T>
    static uint32_t copy_word(size_t to, size_t from, bool filling, uint8_t level) {
        constexpr uint32_t w = sizeof(T) / 2u;
        constexpr uint32_t burst = 3u - w;
        return Cr::dir.of(2) | Cr::minc | Cr::pl.of(level) | Cr::psize.of(w) | Cr::msize.of(w) | (filling ? 0u : uint32_t{Cr::pinc}) |
               (!filling && from % 16u == 0u ? Cr::pburst.of(burst) : 0u) | (to % 16u == 0u ? Cr::mburst.of(burst) : 0u);
    }
    template <typename T>
    static void copies(const char* what) {
        constexpr uint32_t items = 40u / sizeof(T);
        bool whole = true;
        bool word = true;
        bool filled = true;
        for (size_t place = 0; place < 256u; place += sizeof(T)) {
            const size_t to = 16u + place / 16u;
            const size_t from = place % 16u;
            if (to % sizeof(T) != 0u) {
                continue;
            }
            fill();
            bool ok = Copy::copy(at<T>(to_, to), static_cast<const T*>(at<T>(from_, from)), items) && wait([] { return !Copy::busy(); });
            for (size_t i = 0; i < 96u; ++i) {
                ok &= to_[i] == (i >= to && i < to + 40u ? byte(from + i - to) : untouched(i));
            }
            whole &= ok;
            word &= CopySt::control() == copy_word<T>(to, from, false, 1);
            fill();
            ok = Copy::fill(at<T>(to_, to), static_cast<const T*>(at<T>(from_, from)), items) && wait([] { return !Copy::busy(); });
            for (size_t i = 0; i < 96u; ++i) {
                ok &= to_[i] == (i >= to && i < to + 40u ? byte(from + (i - to) % sizeof(T)) : untouched(i));
            }
            filled &= ok && CopySt::control() == copy_word<T>(to, from, true, 1);
        }
        Desk::bench.verdict("copy() at every pair of alignments, ", what, whole);
        Desk::bench.verdict("bursts at a port on sixteen bytes, singles elsewhere, ", what, word);
        Desk::bench.verdict("fill() at the same, ", what, filled);
    }

    static void copy() {
        auto& b = Desk::bench;
        quiet();
        Copy::arm(static_cast<Priority>(1));
        b.equals("bound: the FIFO at its full threshold, SxFCR", CopySt::fifo_control(), Fcr::dmdis | Fcr::fth.of(3) | fifo_empty);
        copies<uint8_t>("bytes");
        copies<uint16_t>("half-words");
        copies<uint32_t>("words");

        quiet();
        uint32_t* const dst = at<uint32_t>(to_);
        const uint32_t* const src = at<uint32_t>(from_);
        b.verdict("refused: no item, more than 65535, no address, an address out of step",
                  !Copy::copy(dst, src, 0) && !Copy::copy(dst, src, 65'536) && !Copy::copy(static_cast<uint32_t*>(nullptr), src, 4) &&
                      !Copy::copy(dst, static_cast<const uint32_t*>(nullptr), 4) && !Copy::copy(at<uint32_t>(to_, 2), src, 4) &&
                      !Copy::copy(dst, static_cast<const uint32_t*>(at<uint32_t>(from_, 2)), 4) && !Copy::busy() && !Copy::abandon() &&
                      copied(0, 0));

        uint32_t faults = Copy::faults();
        bool ok = Copy::copy(dst, src, 256) && Copy::busy() && !Copy::copy(dst, src, 4) && wait([] { return !Copy::busy(); });
        b.verdict("one block at a time, and the level by default the lowest",
                  ok && copied(0, room) && Copy::faults() == faults && !Copy::abandon() && (CopySt::control() & Cr::pl) == 0u);

        // Stopped in mid-block, and not at once after the enable, for a stop
        // loads SxCR first. 256 words from one cell are 1024 bytes at 1.22
        // cycles a byte and 116 more (docs/stm32f4/dma.md), about 1360
        // cycles: 7.5 us at 180 MHz, 13.6 us at 100 MHz. rest() is 2 us of
        // them, and what is left is five microseconds or more.
        ok = Copy::fill(dst, src, 256);
        rest();
        ok &= Copy::abandon() && !Copy::busy() && !CopySt::enabled() && CopySt::flags() == 0u &&
             Copy::faults() == faults + 1u && !Copy::abandon() && CopySt::control() == (Cr::dir.of(2) | Cr::minc);
        fill();
        ok &= Copy::copy(dst, src, 16) && wait([] { return !Copy::busy(); }) && copied(0, 64) && Copy::faults() == faults + 1u;
        b.verdict("abandon() in mid-block counts a fault and frees the engine, and the next copy runs", ok);

        faults = Copy::faults();
        ok = Copy::copy(dst, src, 16) && wait([] { return CopySt::flag(DmaFlag::complete); }) && !Copy::abandon() &&
             Copy::faults() == faults && !Copy::busy();
        b.verdict("abandon() of a block that has ended is refused, and counts nothing", ok);

        faults = Copy::faults();
        ok = Copy::fill(dst, src, 256);
        rest();             // the same arithmetic
        ok &= Copy::busy();
        Copy::arm();
        ok &= !Copy::busy() && !CopySt::enabled() && Copy::faults() == faults && Copy::copy(dst, src, 16) &&
              wait([] { return !Copy::busy(); });
        b.verdict("arm() over a running block drops it uncounted", ok && strays_ == 0u);
        quiet();
    }

    // =============================================================================
    // g: the arbiter
    // =============================================================================

    static void arbiter() {
        auto& b = Desk::bench;
        // 10.3.4: the higher level first and, between equals, the lower
        // stream; so of two equal blocks that both always ask, the one the
        // rule favours ends while the other still has items to move. Cell to
        // cell, so a long block needs no memory, and the favoured one started
        // last, so that no head start is what wins.
        constexpr uint16_t items = 8192;
        const auto cells = [](uint8_t level) {
            Transfer t = block(items);
            t.config.peripheral_increment = false;
            t.config.memory_increment = false;
            t.config.priority = static_cast<Priority>(level);
            return t;
        };
        bool level_wins = true;
        bool number_wins = true;
        bool both = true;
        for (uint8_t pair = 0; pair < 16u; ++pair) {
            const uint8_t one = pair / 4u;
            const uint8_t two = pair % 4u;
            quiet();
            Transfer other = cells(two);
            other.memory = to_.data() + 32;
            bool ok = One::prepare(cells(one)) && Two::prepare(other);
            uint16_t left = 0;
            if (one >= two) {
                ok &= Two::trigger() && One::trigger() && wait([] { return One::flag(DmaFlag::complete); });
                left = Two::count();
            } else {
                ok &= One::trigger() && Two::trigger() && wait([] { return Two::flag(DmaFlag::complete); });
                left = One::count();
            }
            const bool first = ok && left != 0u;
            if (!first) {
                say("levels ", one, " and ", two, ": the favoured one did not end first");
            }
            (one == two ? number_wins : level_wins) &= first;
            both &= wait([] { return One::flag(DmaFlag::complete) && Two::flag(DmaFlag::complete); });
        }
        b.verdict("of two blocks the one of the higher level ends first, whichever its stream", level_wins);
        b.verdict("between equals the lower stream's", number_wins);
        b.verdict("and the other ends after it", both);

        // A copy at the lowest level takes nothing from a transport above it.
        quiet();
        bool ok = link(Port::shortest_bit) && One::load([&] {
            Transfer t = cells(0);
            t.count = 0xFFFF;
            return t;
        }());
        std::fill(to_.begin(), to_.end(), uint8_t{0});
        ok &= Rx::start(std::span<uint8_t>(to_.data() + 64, 32)) && Tx::start(std::span<const uint8_t>(from_.data(), 32));
        ok &= wait([] { return static_cast<bool>(filled_); }) && !Port::overrun();
        b.verdict("a transport beside a copy loses nothing", ok && std::equal(from_.begin(), from_.begin() + 32, to_.begin() + 64));
        quiet();
    }

    // =============================================================================
    // h: the transfer error
    // =============================================================================

    static void transfer_error() {
        auto& b = Desk::bench;
        for (const bool reading : {true, false}) {
            quiet();
            Transfer t = block(8);
            (reading ? t.peripheral : t.memory) = reserved();
            bool ok = One::load(t) && wait([] { return One::flag(DmaFlag::transfer_error); });
            rest();
            b.verdict(reading ? "a read of an address nobody answers at" : "a write to one", ": TEIF, no end, and EN cleared by the block",
                      ok && !One::flag(DmaFlag::complete) && !One::enabled());
            ok = One::load(block(8)) && wait([] { return One::flag(DmaFlag::complete); }) && copied(0, 32) &&
                 One::flags() == moved_whole;
            b.verdict("load() over the standing error starts the block it was given", ok);
        }

        quiet();
        uint32_t faults = Copy::faults();
        const uint32_t* const nowhere = static_cast<const uint32_t*>(const_cast<const void*>(static_cast<volatile const void*>(reserved())));
        bool ok = Copy::copy(at<uint32_t>(to_), nowhere, 8) && wait([] { return !Copy::busy(); }) && Copy::faults() == faults + 1u &&
                  !Copy::abandon() && Copy::faults() == faults + 1u;
        fill();
        ok &= Copy::copy(at<uint32_t>(to_), static_cast<const uint32_t*>(at<uint32_t>(from_)), 8) && wait([] { return !Copy::busy(); }) &&
              copied(0, 32) && Copy::faults() == faults + 1u;
        b.verdict("the copy engine: one fault, and the next copy whole", ok);

        quiet();
        ok = link(tempo());
        faults = Tx::faults();
        ok &= Tx::start(std::span<const uint8_t>(reinterpret_cast<const uint8_t*>(nowhere), 8));
        ok &= wait([] { return !Tx::busy(); }) && Tx::faults() == faults + 1u && moved_ == 0u && Tx::in_flight() == 0u &&
              (flags_ & moved_whole) == 0u;
        const bool bound = TxSt::control() == tx_word;   // abandon() wrote the binding back
        ok &= Rx::start(std::span<uint8_t>(to_.data(), 8)) && Tx::start(std::span<const uint8_t>(from_.data(), 8)) &&
              wait([] { return static_cast<bool>(filled_); }) && copied(0, 8);
        b.verdict("the transmit engine: the same", ok && bound);

        ok = wait([] { return !Tx::busy() && Port::sent(); });
        faults = Rx::faults();
        filled_ = false;
        ok &= Rx::start(std::span<uint8_t>(reinterpret_cast<uint8_t*>(const_cast<uint32_t*>(nowhere)), 8)) &&
              Tx::start(std::span<const uint8_t>(from_.data(), 1)) && wait([&] { return Rx::faults() != faults; }) && Rx::idle() &&
              Rx::faults() == faults + 1u && Rx::capacity() == 0u && !filled_;
        rest();
        drained();
        fill();
        ok &= Rx::start(std::span<uint8_t>(to_.data(), 8)) && Tx::start(std::span<const uint8_t>(from_.data(), 8)) &&
              wait([] { return static_cast<bool>(filled_); }) && copied(0, 8);
        b.verdict("the receive engine: the same", ok);
        Tx::clear_faults();
        Rx::clear_faults();
        b.verdict("clear_faults()", Tx::faults() == 0u && Rx::faults() == 0u);
        quiet();
    }

    // =============================================================================
    // i: a block stopped
    // =============================================================================

    static void stopped() {
        auto& b = Desk::bench;
        // 10.3.14: a stream stopped in mid-block ends the access it is at,
        // writes what its FIFO holds, raises TCIF, and SxNDTR says what is
        // left; 10.3.12: a last memory access may carry fewer good bytes than
        // its width. Then the rest, from where it stopped.
        constexpr uint32_t moments = 24;
        for (const DmaWidth memory : {DmaWidth::byte, DmaWidth::word}) {
            const size_t wide = dma_width_bytes(memory);
            uint32_t middle = 0;
            bool down = true;
            bool ended = true;
            bool exact = true;
            bool whole = true;
            for (uint32_t m = 0; m < moments; ++m) {
                quiet();
                Transfer t = block(room, 0, DmaWidth::byte);
                t.config.memory_width = memory;
                down &= One::load(t);
                pause(us(1) + m * (room / 8u));   // never at once after the enable
                down &= One::abort() && !One::enabled();
                const uint16_t left = One::count();
                const size_t done = room - left;
                const bool in = left != 0u && done != 0u;
                middle += in ? 1u : 0u;
                ended &= One::flag(DmaFlag::complete) && !One::flag(DmaFlag::errors);
                rest();
                exact &= One::count() == left && holds(0, done, std::min(room, (done + wide - 1u) / wide * wide));
                if (left == 0u) {
                    continue;
                }
                // The memory's address goes on by whole accesses, so the rest
                // is taken from the last one that was whole.
                const size_t from = done / wide * wide;
                t.peripheral = from_.data() + from;
                t.memory = to_.data() + from;
                t.count = static_cast<uint16_t>(room - from);
                whole &= One::load(t) && wait([] { return One::flag(DmaFlag::complete); }) && copied(0, room);
            }
            b.verdict("bytes into ", wide == 1u ? "bytes, stopped at many moments: EN reads 0" : "words, stopped: EN reads 0", down);
            b.verdict("a stop raises the completion flag, as an end does", ended);
            b.at_least("moments that fell in mid-block", middle, 1u);
            b.verdict("what SxNDTR says was moved is in memory, and nothing after it", exact);
            b.verdict("and the rest completes the block", whole);
        }

        // Towards a peripheral, what was loaded ahead is not sent, and is not
        // counted.
        quiet();
        bool ok = link(tempo());
        Tx::stop();
        constexpr uint16_t run = 40;
        ok &= Rx::start(std::span<uint8_t>(to_.data(), run));
        Transfer t{.peripheral = Port::tx(),
                   .memory = from_.data(),
                   .count = run,
                   .config = {.channel = txc.channel, .direction = DmaDirection::memory_to_peripheral}};
        ok &= TxSt::load(t) && wait([] { return TxSt::count() <= run - 10u; }) && TxSt::abort();
        const uint16_t left = TxSt::count();
        ok &= left != 0u && left <= run - 10u && wait([] { return Port::sent(); });
        rest();
        ok &= Rx::take() == run - left && copied(0, run - left);
        b.verdict("a transmission stopped: what was sent is what SxNDTR says", ok);
        t.memory = from_.data() + (run - left);
        t.count = left;
        ok = TxSt::load(t) && wait([] { return static_cast<bool>(filled_); }) && copied(0, run);
        b.verdict("and picked up again, no byte twice and none lost", ok);
        TxSt::stop();
        quiet();
    }

    // =============================================================================
    // j: the two engines of a transport
    // =============================================================================

    static constexpr uint32_t tx_word = Cr::chsel.of(txc.channel) | Cr::dir.of(1) | Cr::pl.of(2) | Cr::tcie | Cr::teie;
    static constexpr uint32_t rx_word = Cr::chsel.of(rxc.channel) | Cr::pl.of(3) | Cr::tcie | Cr::teie;
    static constexpr uint32_t beats(uint32_t w) { return Cr::psize.of(w) | Cr::msize.of(w); }

    /// A run of `items` of T through the Port and back, compared: a frame is
    /// the element's lower byte, and what comes back is it with zeros above.
    template <typename T>
    static bool there_and_back(uint16_t items) {
        fill();
        filled_ = false;
        moved_ = 0;
        const uint16_t last = static_cast<uint16_t>(items * sizeof(T));
        bool ok = Rx::start(std::span<T>(at<T>(to_, 8), items)) &&
                  Tx::start(std::span<const T>(static_cast<const T*>(at<T>(from_)), items));
        ok &= Rx::capacity() == items;
        ok &= wait([] { return filled_ && !Tx::busy(); }) && moved_ == items;
        constexpr uint32_t w = sizeof(T) / 2u;
        ok &= TxSt::control() == (tx_word | beats(w) | Cr::minc) && RxSt::control() == (rx_word | beats(w) | Cr::minc);
        for (size_t i = 0; i < room; ++i) {
            const bool in = i >= 8u && i < 8u + last;
            const uint8_t due = !in ? untouched(i) : (i - 8u) % sizeof(T) == 0u ? byte(i - 8u) : uint8_t{0};
            if (to_[i] != due) {
                say("beats of ", sizeof(T), ", byte ", i, ": ", hex(to_[i]), " for ", hex(due));
                return false;
            }
        }
        return ok && !Port::overrun();
    }
    /// One cell sent `items` times, and as many frames into one cell.
    template <typename T>
    static bool cells(uint16_t items) {
        fill();
        filled_ = false;
        bool ok = wait([] { return !Tx::busy(); }) && Rx::start_discard(at<T>(to_, 4), items) &&
                  Tx::start_fixed(static_cast<const T*>(at<T>(from_, 4)), items) && wait([] { return filled_ && !Tx::busy(); });
        constexpr uint32_t w = sizeof(T) / 2u;
        ok &= TxSt::control() == (tx_word | beats(w)) && RxSt::control() == (rx_word | beats(w));
        for (size_t i = 0; i < 32u; ++i) {
            ok &= to_[i] == (i == 4u ? byte(4) : i > 4u && i < 4u + sizeof(T) ? uint8_t{0} : untouched(i));
        }
        return ok;
    }

    /// Two half-words stored into a block before its start and two others once it has
    /// ended, with inline code alone in between, which a compiler looks
    /// through: nothing here tells it that somebody read the first ones, for
    /// that is the start's to do. True when they are what landed.
    [[gnu::noinline]] static bool stored_then_started() {
        filled_ = false;
        bool ok = Rx::start(std::span<uint8_t>(to_.data(), 2));
        static uint16_t run[2];
        run[0] = 0x5A;
        run[1] = 0xC3;
        ok &= Tx::start(std::span<const uint16_t>(run, 2));
        for (uint32_t turns = patience; (!filled_ || Tx::busy()) && turns != 0u; --turns) {
            Desk::idle();
        }
        run[0] = 0;
        run[1] = 0;
        std::atomic_signal_fence(std::memory_order_seq_cst);
        return ok && to_[0] == 0x5Au && to_[1] == 0xC3u;
    }

    static void one_shot() {
        auto& b = Desk::bench;
        quiet();
        low_at_end_ = true;
        bool ok = link(Port::shortest_bit);
        b.verdict("bound: the channel, the level and the interrupts, no increment and no width yet",
                  ok && TxSt::control() == tx_word && RxSt::control() == rx_word && TxSt::fifo_control() == fifo_empty &&
                      RxSt::fifo_control() == fifo_empty && !Tx::busy() && Rx::idle());

        // The transmitter's request has stood since link(): enabling the
        // stream is what serves it.
        pause(frame(Port::shortest_bit));
        b.verdict("a request that stood before the stream is served: 24 bytes", there_and_back<uint8_t>(24));
        b.verdict("half-word beats", there_and_back<uint16_t>(12));
        b.verdict("word beats", there_and_back<uint32_t>(6));
        b.verdict("one item", there_and_back<uint8_t>(1));
        b.verdict("start_fixed() and start_discard(): one cell each way, the three beats",
                  cells<uint8_t>(8) && cells<uint16_t>(3) && cells<uint32_t>(3));
        b.verdict("EN reads 0 in the handler of an end", low_at_end_);
        b.verdict("what the program stored before a start is what goes out, whatever it stores there after the end",
                  stored_then_started());

        claims();
        counting();
        quiet();
    }

    static void claims() {
        auto& b = Desk::bench;
        const std::span<const uint8_t> run(from_.data(), 8);
        uint8_t* const odd = to_.data() + 1;
        b.verdict("refused: an empty run, one past the counter, no address, one out of step",
                  !Tx::start(run.first(0)) && !Tx::start(std::span<const uint8_t>(from_.data(), 65'536)) &&
                      !Tx::start_fixed(static_cast<const uint8_t*>(nullptr), 4) &&
                      !Tx::start(std::span<const uint16_t>(reinterpret_cast<const uint16_t*>(odd), 4)) &&
                      !Tx::start(std::span<const uint32_t>(reinterpret_cast<const uint32_t*>(odd + 1), 4)) && !Tx::busy() &&
                      !Rx::start(std::span<uint8_t>(to_.data(), 0)) && !Rx::start(std::span<uint8_t>(to_.data(), 65'536)) &&
                      !Rx::start(std::span<uint16_t>(reinterpret_cast<uint16_t*>(odd), 4)));

        Port::ask_tx(false);
        bool ok = Tx::claim() && Tx::busy() && !Tx::claim() && !Tx::start(run) && Tx::in_flight() == 0u;
        ok &= !Tx::start_claimed(run.first(0)) && !Tx::busy();
        b.verdict("claim() takes the engine once, and a start refused gives it back", ok);

        ok = Tx::claim() && Tx::start_claimed(run) && Tx::in_flight() == 8u;
        rest();
        const DmaProgress p = Tx::progress();
        ok &= p.remaining == 8u && p.done == 0u && !Tx::start(run);
        moved_ = 0;
        Port::ask_tx(true);
        ok &= wait([] { return !Tx::busy(); }) && moved_ == 8u && Tx::in_flight() == 0u && Tx::complete() == 0u;
        b.verdict("start_claimed() runs a claimed block, one end alone", ok);

        Tx::mark_busy();
        moved_ = 0;
        ok = Tx::busy() && Tx::start_claimed(run) && wait([] { return !Tx::busy(); }) && moved_ == 8u;
        b.verdict("mark_busy() and start_claimed(): the same", ok);

        // The completion proved by another: no interrupt of the transmitter's
        // end, and then none of it at all.
        (void)wait([] { return Port::sent(); });
        rest();
        drained();
        Tx::arm(Port::tx(), C::dma_level_waits, C::dma_irq_error);
        ok = quietly(run);
        b.verdict("armed for errors alone, its end is its owner's to tell", ok && (TxSt::control() & (Cr::tcie | Cr::teie)) == Cr::teie);
        if constexpr (requires { C::DmaIrq::none; }) {
            Tx::arm(Port::tx(), C::dma_level_waits, C::DmaIrq::none);
            ok = quietly(run) && (TxSt::control() & (Cr::tcie | Cr::teie)) == 0u;
            const uint32_t entries = entries_;
            ok &= Tx::start(std::span<const uint8_t>(static_cast<const uint8_t*>(const_cast<const void*>(reserved())), 8)) &&
                  wait([] { return TxSt::flag(DmaFlag::transfer_error); }) && Tx::busy() && Tx::abandon() && entries_ == entries;
            b.verdict("armed for nothing, neither its end nor its error interrupts", ok);
        }
        Tx::arm(Port::tx());

        // stop() in mid-block, and the binding stands.
        const uint32_t faults = Tx::faults();
        ok = Tx::start(run);
        rest();
        Tx::stop();
        ok &= !Tx::busy() && !TxSt::enabled() && Tx::faults() == faults && Tx::complete() == 0u && !Tx::abandon();
        ok &= Tx::claim() && Tx::in_flight() == 0u && !Tx::start_claimed(run.first(0));   // none of its length left
        ok &= wait([] { return Port::sent(); });
        rest();
        drained();
        filled_ = false;
        ok &= Rx::start(std::span<uint8_t>(to_.data(), 8)) && Tx::start(run) && wait([] { return static_cast<bool>(filled_); });
        ok &= std::equal(run.begin(), run.end(), to_.begin());
        b.verdict("stop() forgets a block and counts nothing; the next needs no arm()", ok && wait([] { return !Tx::busy(); }));
    }
    /// A block whose end only its owner tells.
    static bool quietly(std::span<const uint8_t> run) {
        fill();
        filled_ = false;
        moved_ = 0;
        const uint32_t entries = entries_;
        bool ok = Rx::start(std::span<uint8_t>(to_.data(), run.size())) && Tx::start(run) && wait([] { return static_cast<bool>(filled_); });
        ok &= moved_ == 0u && entries_ == entries + 1u && Tx::busy() && Tx::complete() == run.size() && !Tx::busy();
        return ok && copied(0, run.size());
    }

    static void counting() {
        auto& b = Desk::bench;
        quiet();
        bool ok = link(tempo());
        ok &= Rx::take() == 0u && !Rx::full();
        ok &= Rx::start(std::span<uint8_t>(to_.data(), 12)) && Tx::start(std::span<const uint8_t>(from_.data(), 5));
        // Five frames of twelve: take() tells of each once, in what pieces it
        // likes, and the run stays open.
        uint16_t sum = 0;
        ok &= wait([&] {
            sum = static_cast<uint16_t>(sum + Rx::take());
            return sum >= 5u;
        });
        ok &= sum == 5u && Rx::taken() == 5u && Rx::take() == 0u && !Rx::full() && !filled_ && !Rx::idle() && Rx::remaining() == 7u;
        ok &= wait([] { return !Tx::busy(); }) && Tx::start(std::span<const uint8_t>(from_.data() + 5, 7));
        ok &= wait([&] {
            sum = static_cast<uint16_t>(sum + Rx::take());
            return Rx::full();
        });
        ok &= sum == 12u && Rx::take() == 0u && copied(0, 12) && wait([] { return static_cast<bool>(filled_); });
        b.verdict("take() tells of each element once, and full() of the last", ok);

        ok = Rx::start(std::span<uint8_t>(to_.data(), 12)) && !Rx::full() && Rx::taken() == 0u;
        rest();
        ok &= !Rx::start(std::span<uint8_t>(to_.data() + 64, 4)) && Rx::capacity() == 12u;
        Rx::stop();
        ok &= Rx::idle() && Rx::capacity() == 0u && Rx::take() == 0u;
        const uint32_t faults = Rx::faults();
        ok &= Rx::start(std::span<uint8_t>(to_.data(), 12));
        rest();
        ok &= Rx::abandon() && Rx::idle() && Rx::capacity() == 0u && Rx::faults() == faults + 1u && RxSt::control() == rx_word;
        b.verdict("a run holds the stream; stop() and abandon() close it, the second counted", ok);
    }

    // =============================================================================
    // k: the FIFO, seen from a requester
    // =============================================================================

    static Transfer receive(uint16_t count, DmaWidth memory) {
        return {.peripheral = Port::rx(),
                .memory = to_.data(),
                .count = count,
                .config = {.channel = rxc.channel,
                           .memory_width = memory,
                           .priority = C::dma_level_loses,
                           .use_fifo = true,
                           .fifo_threshold = DmaFifoThreshold::full}};
    }

    static void fifo() {
        auto& b = Desk::bench;
        quiet();
        bool ok = link(tempo());
        Rx::stop();
        C::Interrupts::disable(RxSt::irq());
        // 10.5.10, FS: a FIFO filling byte by byte, nothing written to memory
        // until its threshold, all of it then.
        struct Step {
            uint8_t bytes;
            DmaFifoStatus status;
        };
        static constexpr Step steps[]{{3, DmaFifoStatus::below_quarter},          {1, DmaFifoStatus::quarter_to_half},
                                      {3, DmaFifoStatus::quarter_to_half},        {1, DmaFifoStatus::half_to_three_quarters},
                                      {4, DmaFifoStatus::three_quarters_to_full}, {3, DmaFifoStatus::three_quarters_to_full}};
        ok &= RxSt::load(receive(32, DmaWidth::byte));
        uint8_t sent = 0;
        bool held = true;
        for (const Step& s : steps) {
            ok &= send(sent, s.bytes);
            sent = static_cast<uint8_t>(sent + s.bytes);
            held &= RxSt::fifo_status() == s.status && RxSt::count() == 32u - sent && copied(0, 0);
        }
        b.verdict("fifteen bytes stay in the FIFO, its level and SxNDTR telling of them", ok && held);
        ok = send(sent, 1);
        b.verdict("the sixteenth sends them all to memory",
                  ok && copied(0, 16) && RxSt::fifo_status() == DmaFifoStatus::empty && !RxSt::flag(DmaFlag::complete));
        ok = send(16, 5) && copied(0, 16) && RxSt::abort();
        b.verdict("a stop writes the five that came after, and raises the completion flag",
                  ok && copied(0, 21) && RxSt::count() == 11u && RxSt::flag(DmaFlag::complete));
        RxSt::stop();

        // Bytes from the register packed into words, and words unpacked into
        // the register, the lowest byte first (10.3.10).
        fill();
        ok = RxSt::load(receive(20, DmaWidth::word));
        Tx::stop();
        Transfer t{.peripheral = Port::tx(),
                   .memory = from_.data(),
                   .count = 20,
                   .config = {.channel = txc.channel,
                              .direction = DmaDirection::memory_to_peripheral,
                              .memory_width = DmaWidth::word,
                              .use_fifo = true}};
        C::Interrupts::disable(TxSt::irq());
        ok &= TxSt::load(t) && wait([] { return RxSt::flag(DmaFlag::complete); });
        b.verdict("words unpacked into bytes, sent, and packed again", ok && copied(0, 20) && !Port::overrun());
        TxSt::stop();
        RxSt::stop();
        quiet();
    }

    // =============================================================================
    // l: a circular block
    // =============================================================================

    static void on_laps() {
        const uint32_t t = TxSt::isr();
        const uint32_t r = Rx::service();
        note(t | r);
        if ((t & DmaFlag::complete) != 0u) {
            laps_ = laps_ + 1u;
        }
        if ((t & DmaFlag::half) != 0u) {
            halves_ = halves_ + 1u;
        }
    }
    static inline volatile uint32_t laps_ = 0;
    static inline volatile uint32_t halves_ = 0;

    static void circular() {
        auto& b = Desk::bench;
        quiet();
        bool ok = link(tempo());
        Tx::stop();
        Port::ask_tx(false);
        vector_ = &on_laps;
        laps_ = 0;
        halves_ = 0;
        constexpr uint16_t length = 16;
        ok &= Rx::start(std::span<uint8_t>(to_)) && TxSt::prepare({.peripheral = Port::tx(),
                                                                   .memory = from_.data(),
                                                                   .count = length,
                                                                   .config = {.channel = txc.channel,
                                                                              .direction = DmaDirection::memory_to_peripheral,
                                                                              .circular = true}});
        TxSt::arm(DmaFlag::complete | DmaFlag::half, true);
        C::Interrupts::enable(TxSt::irq());
        ok &= TxSt::trigger();
        Port::ask_tx(true);
        ok &= wait([] { return laps_ >= 5u; });
        b.verdict("five laps with nothing started again, and the stream still up", ok && TxSt::enabled() && !TxSt::flag(DmaFlag::transfer_error));
        Port::ask_tx(false);
        ok = wait([] { return Port::sent(); });
        rest();
        const uint32_t sent = laps_ * length + (length - TxSt::count());
        const uint16_t came = Rx::take();
        ok &= came == sent;
        for (size_t i = 0; i < came; ++i) {
            ok &= to_[i] == byte(i % length);
        }
        b.verdict("the table over and over, with no gap, the count reloaded at each lap", ok && !Port::overrun());
        const uint32_t in_lap = length - TxSt::count();
        b.verdict("one half mark a lap", halves_ == laps_ + (in_lap >= length / 2u ? 1u : 0u));
        TxSt::stop();
        b.verdict("stop()", !TxSt::enabled() && TxSt::flags() == 0u);
        quiet();
    }

    // =============================================================================
    // m: the ring
    // =============================================================================

    static constexpr uint32_t ring_size = 16;
    static inline uint8_t ring_[ring_size]{};
    using View = HardwareRing<ring_, RingRx>;

    static void on_ring() {
        const uint8_t t = Tx::service();
        const uint8_t r = RingRx::service_ring();
        note(static_cast<uint32_t>(t) | r);
        if ((t & Tx::flag_complete) != 0u) {
            moved_ = moved_ + Tx::complete();
        }
        if ((r & RingRx::flag_error) != 0u) {
            (void)RingRx::abandon();
        } else if ((r & RingRx::flag_complete) != 0u) {
            filled_ = true;
        }
    }
    static bool ring_open() {
        quiet();
        bool ok = Port::open(tempo());
        Port::drain();
        vector_ = &on_ring;
        Tx::arm(Port::tx());
        ok &= RingRx::arm(Port::rx(), std::span<uint8_t>(ring_)) && RingRx::laps() == 0u;
        View::clear();
        View::clear_overruns();
        Port::ask_rx(true);
        Port::ask_tx(true);
        return ok;
    }

    static void ring() {
        auto& b = Desk::bench;
        quiet();
        bool ok = !RingRx::arm(Port::rx(), std::span<uint8_t>()) && !RingRx::arm(Port::rx(), std::span<uint8_t>(to_.data(), 65'536)) &&
                  !Rx::arm(Port::rx(), std::span<uint16_t>(reinterpret_cast<uint16_t*>(to_.data() + 1), 8)) && RxSt::control() == 0u;
        b.verdict("refused: an empty ring, one past the counter, one out of step", ok);
        ok = ring_open();
        rest();
        b.equals("the ring's word: circular, both marks armed", RxSt::control(), Cr::en | rx_word | Cr::htie | Cr::circ | Cr::minc);

        // Five laps and five elements, read as they come.
        constexpr uint16_t whole = 5u * ring_size + 5u;
        ok &= Tx::start(std::span<const uint8_t>(from_.data(), whole));
        uint32_t taken = 0;
        bool same = true;
        ok &= wait([&] {
            if (const auto e = View::pop()) {
                same &= *e == byte(taken);
                ++taken;
            }
            return taken == whole;
        });
        rest();
        b.verdict("five laps and five elements, in order", ok && same && View::empty() && !Port::overrun());
        b.verdict("five laps counted by their marks, none missed",
                  RingRx::laps() == 5u && RingRx::remaining() == ring_size - 5u && View::overruns() == 0u && !RingRx::idle());

        // The reader away for more than a lap: one overrun, and what comes
        // after is read right.
        ok = send(0, 20) && View::count() == 0u && View::overruns() == 1u;
        ok &= send(100, 3);
        for (size_t i = 0; i < 3u; ++i) {
            const auto e = View::pop();
            ok &= e.has_value() && *e == byte(100u + i);
        }
        b.verdict("a reader a lap behind is told once, and reads on from there", ok && View::overruns() == 1u);

        // The handler away for a lap and a quarter: both marks found at one
        // entry count one more than they prove (util/ring.hpp).
        ok = ring_open();
        C::Interrupts::disable(RxSt::irq());
        C::Interrupts::disable(TxSt::irq());   // one body serves the two
        ok &= Tx::start(std::span<const uint8_t>(from_.data(), 20)) && wait([] { return TxSt::flag(DmaFlag::complete); }) &&
              wait([] { return Port::sent(); });
        rest();
        ok &= RingRx::laps() == 0u;
        C::Interrupts::enable(TxSt::irq());
        C::Interrupts::enable(RxSt::irq());
        ok &= wait([] { return RingRx::laps() != 0u && !Tx::busy(); });
        b.verdict("both marks at one entry count two laps", ok && RingRx::laps() == 2u);

        ok = ring_open() && send(0, 12) && RingRx::laps() == 0u && send(12, 8) && RingRx::laps() == 1u;
        b.verdict("the half mark alone counts none, the full one alone one", ok);
        ok = RingRx::arm(Port::rx(), std::span<uint8_t>(ring_)) && RingRx::laps() == 0u && RingRx::remaining() == ring_size;
        View::clear();
        ok &= send(60, 3) && ring_[0] == byte(60) && ring_[2] == byte(62) && View::count() == 3u;
        b.verdict("arm() again starts from element 0", ok);

        // A run on the binding a ring left, and no lap of it.
        const uint32_t faults = RingRx::faults();
        ok = RingRx::abandon() && RingRx::idle() && RingRx::faults() == faults + 1u && RingRx::laps() == 0u;
        filled_ = false;
        ok &= RingRx::start(std::span<uint8_t>(to_.data(), 8)) && send(40, 8) && filled_ && RingRx::idle() && RingRx::take() == 8u;
        ok &= std::equal(from_.begin() + 40, from_.begin() + 48, to_.begin());
        b.verdict("abandon() counts a fault, and a run may follow on the binding", ok);

        // The two wider rings, by the width the stream is given.
        Rx::arm(Port::rx());
        ok = Rx::arm(Port::rx(), std::span<uint16_t>(at<uint16_t>(to_), 8), C::dma_level_waits);
        rest();
        ok &= RxSt::control() == (Cr::en | (rx_word & ~uint32_t{Cr::pl}) | Cr::pl.of(2) | Cr::htie | Cr::circ | Cr::minc | beats(1));
        ok &= Rx::arm(Port::rx(), std::span<uint32_t>(at<uint32_t>(to_), 8));
        rest();
        ok &= RxSt::control() == (Cr::en | rx_word | Cr::htie | Cr::circ | Cr::minc | beats(2)) && Rx::remaining() == 8u;
        Rx::stop();
        b.verdict("rings of the wider beats, and the level a program names", ok && Rx::idle());
        quiet();
    }

    // =============================================================================
    // n: the double buffer
    // =============================================================================

    static void on_swap() {
        const uint8_t t = Tx::service();
        const uint32_t r = RxSt::isr();
        note(t | r);
        if ((t & Tx::flag_complete) != 0u) {
            moved_ = moved_ + Tx::complete();
        }
        if ((r & DmaFlag::complete) != 0u) {
            target_[swaps_ % target_.size()] = RxSt::current_target_is_m1();
            swaps_ = swaps_ + 1u;
        }
    }
    static inline volatile uint32_t swaps_ = 0;
    static inline std::array<volatile bool, 8> target_{};

    static void double_buffer() {
        auto& b = Desk::bench;
        constexpr uint16_t length = 8;
        for (const bool second_first : {false, true}) {
            quiet();
            bool ok = link(tempo());
            Rx::stop();
            vector_ = &on_swap;
            swaps_ = 0;
            Transfer t{.peripheral = Port::rx(),
                       .memory = to_.data(),
                       .memory1 = to_.data() + 64,
                       .count = length,
                       .config = {.channel = rxc.channel, .double_buffer = true, .current_target_is_m1 = second_first}};
            ok &= RxSt::prepare(t);
            RxSt::arm(DmaFlag::complete | DmaFlag::transfer_error, true);
            C::Interrupts::enable(RxSt::irq());
            ok &= RxSt::trigger();
            rest();
            ok &= RxSt::circular() && RxSt::current_target_is_m1() == second_first && !RxSt::set_memory(to_.data());
            ok &= send(0, 3u * length);
            ok &= swaps_ == 3u && target_[0] != second_first && target_[1] == second_first && target_[2] != second_first;
            // The third block went over the first one, in the same memory.
            const size_t first = second_first ? 64u : 0u;
            const size_t other = 64u - first;
            for (size_t i = 0; i < 128u; ++i) {
                const bool in_first = i >= first && i < first + length;
                const bool in_other = i >= other && i < other + length;
                ok &= to_[i] == (in_first ? byte(2u * length + i - first) : in_other ? byte(length + i - other) : untouched(i));
            }
            b.verdict("three blocks, one memory then the other, CT turning at each end, from ", second_first ? "the second" : "the first",
                      ok);

            // The next block goes to the other memory; the one the stream is
            // not using moves, and is used one block later.
            ok = RxSt::set_idle_buffer(to_.data() + 256) && send(3u * length, 2u * length) && swaps_ == 5u;
            for (size_t i = 0; i < length; ++i) {
                ok &= to_[other + i] == byte(3u * length + i) && to_[256u + i] == byte(4u * length + i) &&
                      to_[first + i] == byte(2u * length + i);
            }
            b.verdict("the idle memory replaced under the running stream", ok && !RxSt::flag(DmaFlag::transfer_error) && RxSt::enabled());

            // 10.3.9: the address in use written is an error, and stops it.
            const bool on_second = RxSt::current_target_is_m1();
            against_the_rules([&] {
                (on_second ? RxSt::regs().M1AR : RxSt::regs().M0AR) = C::dma_address(to_.data() + 128);
            });
            ok = wait([] { return (flags_ & DmaFlag::transfer_error) != 0u; });
            rest();
            b.verdict("the memory in use replaced: TEIF, and the stream down", ok && !RxSt::enabled());
            RxSt::stop();
        }
        quiet();
    }

    // =============================================================================
    // o, p, q: a block's end, and who else is there
    // =============================================================================

    static void abandon() {
        auto& b = Desk::bench;
        quiet();
        const uint32_t bit = tempo();
        bool ok = link(bit);
        constexpr uint16_t bytes = 4;
        constexpr uint32_t moments = 64;
        const std::span<const uint8_t> run(from_.data(), bytes);
        // From two microseconds after the start, abandon() loading SxCR, to
        // well past the last byte: a block of four is over after three frames,
        // the last byte waiting in the register, and a frame is forty looks at
        // the block (tempo()), so that the first moments are inside it.
        const uint32_t step = (bytes + 1u) * frame(bit) / moments;
        uint32_t given_up = 0;
        uint32_t ended = 0;
        bool exact = true;
        bool still = true;
        const uint32_t faults = Tx::faults();
        for (uint32_t m = 0; m < moments; ++m) {
            fill();
            moved_ = 0;
            ok &= Rx::start(std::span<uint8_t>(to_.data(), room));
            const uint32_t entries = entries_;
            ok &= Tx::start(run);
            rest();
            pause(m * step);
            const bool taken = Tx::abandon();
            // One end, and one alone: the program's or the handler's.
            ok &= !Tx::busy() && Tx::complete() == 0u && !TxSt::enabled();
            ok &= taken ? moved_ == 0u : moved_ == bytes && entries_ == entries + 1u;
            ++(taken ? given_up : ended);
            // What had moved is on the wire, and comes back: the run's first
            // bytes, all of them if it ended. The transmitter still asks, and
            // gets nothing more.
            ok &= wait([] { return Port::sent(); });
            rest();
            const uint16_t came = Rx::take();
            exact &= (taken ? came <= bytes : came == bytes) && copied(0, came);
            pause(2u * frame(bit));
            still &= Rx::take() == 0u && Port::sent() && copied(0, came);
            Rx::stop();
        }
        b.verdict("exactly one of complete() and abandon() ends each block", ok);
        b.verdict("every one given up is a fault counted", Tx::faults() - faults == given_up);
        b.verdict("both ends were met", given_up != 0u && ended != 0u);
        b.verdict("what was sent is the run's beginning, and the whole of one that ended", exact);
        b.verdict("and nothing moves after the end", still);
        say(given_up, " given up, ", ended, " complete");

        fill();
        filled_ = false;
        ok = Rx::start(std::span<uint8_t>(to_.data(), 16)) && Tx::start(std::span<const uint8_t>(from_.data(), 16)) &&
             wait([] { return static_cast<bool>(filled_); }) && copied(0, 16);
        b.verdict("and the next block is whole", ok);
        quiet();
    }

    static void released() {
        auto& b = Desk::bench;
        quiet();
        const uint32_t bit = tempo();
        bool ok = link(bit) && Rx::start(std::span<uint8_t>(to_.data(), 32)) && Tx::start(std::span<const uint8_t>(from_.data(), 32)) &&
                  wait([] { return Tx::progress().done >= 8u; });
        Port::ask_tx(false);
        ok &= wait([] { return Port::sent(); });
        rest();
        const uint16_t left = TxSt::count();
        pause(4u * frame(bit));
        b.verdict("the stream waits where it was, enabled",
                  ok && left != 0u && TxSt::count() == left && TxSt::enabled() && Tx::busy() && !filled_);
        Port::ask_tx(true);
        b.verdict("and goes on from there when asked again",
                  wait([] { return static_cast<bool>(filled_); }) && copied(0, 32) && moved_ == 32u);
        quiet();
    }

    static void flags() {
        auto& b = Desk::bench;
        quiet();
        // The half mark is raised whether or not it is armed, and a body that
        // swallowed it would take it from who polls for it.
        bool ok = One::prepare(block(8));
        One::arm(DmaFlag::complete, true);
        ok &= One::trigger() && wait([] { return One::flag(DmaFlag::complete); });
        ok &= One::isr() == DmaFlag::complete && One::flags() == DmaFlag::half && One::isr() == 0u;
        One::clear(DmaFlag::half);
        b.verdict("isr() reports and clears what is armed, and leaves the half mark", ok && One::flags() == 0u);

        // isr() loads SxCR while the block still runs, so the half mark comes
        // well after the enable: 512 words of single accesses take 2499 cycles
        // (docs/stm32f4/dma.md), so 128 of them 620 - 3.4 us at 180 MHz, 6.2
        // us at 100 MHz.
        quiet();
        vector_ = &on_stream<One>;
        ok = One::prepare(block(256));
        One::arm(DmaFlag::half, true);
        C::Interrupts::enable(One::irq());
        ok &= One::trigger() && wait([] { return One::flag(DmaFlag::complete) && entries_ != 0u; });
        b.verdict("the half mark armed alone interrupts alone", ok && flags_ == DmaFlag::half && entries_ == 1u);

        quiet();
        ok = One::load(block(8)) && Two::load(block(8, 64)) &&
             wait([] { return One::flag(DmaFlag::complete) && Two::flag(DmaFlag::complete); });
        One::clear(DmaFlag::all);
        b.verdict("clear() takes a stream's own flags alone", ok && One::flags() == 0u && Two::flags() == moved_whole);

        // 10.3.15: whatever count was written, the hardware puts 0xFFFF there.
        quiet();
        Transfer t = unasked(0);
        t.config.peripheral_flow_control = true;
        ok = One::load(t);
        rest();
        const DmaProgress p = One::progress(dma_flow_control_count);
        b.verdict("the peripheral as flow controller: SxNDTR reads 0xFFFF, nothing done",
                  ok && One::enabled() && One::count() == 0xFFFFu && p.done == 0u && p.remaining == 0xFFFFu);
        One::stop();
        b.verdict("and it stops", !One::enabled() && One::flags() == 0u);
        quiet();
    }
};

} // namespace brio
