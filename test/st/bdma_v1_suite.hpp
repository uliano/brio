/*
 * bdma_v1_suite.hpp
 *
 * The test suite of ST's basic DMA controller, version 1
 * (brio/st/bdma_v1.hpp): one set of letters for every chip that carries the
 * block, and for its model on a PC. It judges the driver against the block's
 * description, the manual's (RM0444 chapter 10; RM0440 chapter 12, the same
 * text) and the registers' (brio/st/regs/bdma_v1.hpp), and nothing else: not
 * the core, not its compiler, not how a request reaches a channel, which is
 * the chip's (the multiplexer has a suite of its own,
 * test/st/dmamux_v1_suite.hpp).
 *
 * NO WIRE. Most letters move memory to memory. The ones that need a
 * peripheral's requests take them from the desk's PORT, a transmitter whose
 * frames come back on its own receiver inside the chip: a USART in
 * single-wire mode on a pad that reaches nothing.
 *
 * THE DESK is the type the suite is a template over:
 *
 *     struct Desk {
 *         using Chip = ...;                  // the chip's table of the block (BdmaV1Chip)
 *         using Clock = ...;                 // the program's clock, running, and
 *         static constexpr Clock clock{};    // one object of it
 *         static volatile void* reserved();  // an address the map gives to nobody
 *         template <typename F>              // optional, for a block that lists the
 *         static void against_the_rules(F);  // rules broken: call it, and list none
 *         struct Port {                      // the requester, one byte a frame of ten bits
 *             static constexpr uint32_t shortest_bit;       // in cycles
 *             static uint32_t nearest(uint32_t bit_cycles); // optional: the shortest bit it can
 *                                            // keep that is no shorter than this one
 *             static constexpr uint8_t register_bytes;      // how wide the data registers are:
 *                                            // what a wider read finds above is nobody's promise
 *             static bool open(uint32_t bit_cycles);        // both ways on, no request asked
 *             static void close();
 *             static volatile void* tx(), rx();             // the data registers
 *             static uint8_t tx_request(), rx_request();    // as the chip's route takes them
 *             static constexpr uint8_t tx_channel, rx_channel;   // optional: the channels of the
 *                                            // first controller, among 2 and 3, that its requests
 *                                            // are wired to, on a chip with no multiplexer
 *             static void ask_tx(bool), ask_rx(bool);       // let the flags ask the DMA
 *             static bool sent();                           // the transmitter at rest
 *             static bool overrun();                        // a frame was lost
 *             static void drain();                          // throw away what stands, flags too
 *         };
 *         static uint32_t cycles();          // a counter at the clock's rate, 32 bits, that
 *                                            // interrupts masked for long do not stop
 *         static void idle();                // one turn of a wait with no register in it
 *         static void clear_pending(Chip::Irq);
 *         template <uint8_t n, uint8_t ch>   // on a chip that has to know which channels run:
 *         static bool told();                // what the driver last told its table
 *         static const uint8_t* across();    // on a chip whose address counters wrap: a page's
 *                                            // end with 64 readable bytes on either side
 *         using Console = ...;               // where print() goes
 *         static inline ... bench;           // a TestBench, or anything with its verdicts' verbs
 *     };
 *     using Suite = brio::BdmaV1Suite<Desk>;
 *
 * The program binds Suite::isr() to every vector a channel reports on, calls
 * Suite::letters() once and drives the bench's menu.
 *
 * HOW A VERDICT STAYS INDEPENDENT OF THE CORE. What is judged is what was
 * moved, how much, in which order between channels, and which flags stand:
 * none of it asks the core to be quick. Where a handler or a reader has to
 * keep up with the Port, tempo() measures what a look at the block costs this
 * core and sets the Port's rate from it. The arbiter is judged on counts, over
 * an interval many times as long as a reading of them.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <bit>
#include <span>
#include <utility>

#include "st/bdma_v1.hpp"
#include "util/dma_owner.hpp"
#include "util/print.hpp"
#include "util/ring.hpp"

#include "suite_tools.hpp"

namespace brio {

template <typename Desk>
class BdmaV1Suite : protected SuiteTools<Desk> {
protected:
    using Tools = SuiteTools<Desk>;
    using Tools::pause;
    using Tools::say;
    using Tools::us;

    using C = typename Desk::Chip;
    using Port = typename Desk::Port;
    using Regs = BdmaV1Regs;
    using Ccr = Regs::Ccr;
    using Priority = typename C::DmaPriority;
    using Config = BdmaV1Config<Priority>;
    using Transfer = BdmaV1Transfer<Priority>;

    // The channels, all of the first controller: the smallest part has five.
    // What the suite programs by hand it claims by a tag of its own; the last
    // channel is the copy engine's, which claims it itself.
    static constexpr uint8_t tx_channel = [] {
        if constexpr (requires { Port::tx_channel; }) {
            return Port::tx_channel;
        } else {
            return uint8_t{2};
        }
    }();
    static constexpr uint8_t rx_channel = 5u - tx_channel;
    static constexpr uint8_t copy_channel = C::template dma_channels<1>();
    static_assert(copy_channel > 4u);
    static_assert(tx_channel == 2u || tx_channel == 3u, "the requester's channels are 2 and 3, either way round");
    struct TxTag {};
    struct RxTag {};
    static_assert(dma_claim<DmaSlotId<1, tx_channel>, TxTag> && dma_claim<DmaSlotId<1, rx_channel>, RxTag>);

    using Tx = BdmaV1TxEngine<C, 1, tx_channel, uint32_t>;
    using Rx = BdmaV1RxEngine<C, 1, rx_channel, uint32_t>;
    using RingRx = BdmaV1RxEngine<C, 1, rx_channel, uint8_t>;
    using Loop = BdmaV1LoopEngine<C, 1, tx_channel, uint8_t>;
    using Pong = BdmaV1PingPongEngine<C, 1, rx_channel, uint8_t>;
    using Copy = BdmaV1CopyEngine<C, 1, copy_channel>;
    template <uint8_t ch>
    using Channel = BdmaV1Channel<C, 1, ch>;
    using One = Channel<1>;
    using TxCh = Channel<tx_channel>;
    using RxCh = Channel<rx_channel>;

    static constexpr bool two_controllers = C::template dma_channels<2>() != 0u;

public:
    BdmaV1Suite() = delete;

    static void letters() {
        auto& b = Desk::bench;
        b.letter('a', "the registers of every channel against their description", registers);
        b.letter('b', "a channel's verbs: what each writes, and what is refused", verbs);
        b.letter('c', "every channel of every controller moves a block, and raises its own flags and line", every_channel);
        b.letter('d', "the widths and the increments, every pair of them, from either side", widths);
        b.letter('e', "the copy engine", copy);
        b.letter('f', "the arbiter: four levels, then the channel's number", arbiter);
        b.letter('g', "a transfer error: the channel down, held down, and up again", transfer_error);
        b.letter('h', "the transmit and the receive engine, a run at a time", one_shot);
        b.letter('i', "the receive engine's ring, lap after lap", ring);
        b.letter('j', "one table played for ever", loop);
        b.letter('k', "two buffers in turn, and both held", ping_pong);
        b.letter('l', "a block given up at many moments", abandon);
        b.letter('m', "a requester that stops asking in the middle of a block", released);
        b.letter('n', "flags nobody armed, and two channels on one vector", vectors);
        b.letter('o', "two controllers at once", controllers_together);
        if constexpr (C::dma_tells_running) {
            b.letter('p', "the table told of every channel that runs", told_of);
        }
        if constexpr (C::template dma_page_bytes<1>() != 0u) {
            b.letter('q', "a block across the end of a page", across_a_page);
        }
    }

    /// Every vector of the DMA channels.
    static void isr() {
        if (vector_ != nullptr) {
            vector_();
        } else {
            strays_ = strays_ + 1u;
        }
    }

protected:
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
    /// The controller writes memory behind the compiler's back.
    static void fence() { std::atomic_signal_fence(std::memory_order_seq_cst); }

    template <uint8_t n, typename F>
    static void controller(F& f) {
        if constexpr (C::template dma_channels<n>() != 0u) {
            f.template operator()<n>();
        }
    }
    /// f<n>() for each controller of the part.
    template <typename F>
    static void controllers(F f) {
        controller<1>(f);
        controller<2>(f);
    }
    /// f<ch>() for each channel of controller n.
    template <uint8_t n, typename F>
    static void channels(F f) {
        [&]<uint8_t... i>(std::integer_sequence<uint8_t, i...>) {
            (f.template operator()<static_cast<uint8_t>(i + 1u)>(), ...);
        }(std::make_integer_sequence<uint8_t, C::template dma_channels<n>()>{});
    }

    /// Every controller clocked and as a reset leaves it, every channel with
    /// no request, every line off, the requester closed.
    static void quiet() {
        Port::close();
        controllers([]<uint8_t n> {
            BdmaV1<C, n>::bus_clock(true);
            BdmaV1<C, n>::reset();
            channels<n>([]<uint8_t ch> {
                C::Interrupts::disable(BdmaV1<C, n>::irq(ch));
                C::template dma_route<n, ch>(dma_request_none);
                Desk::clear_pending(BdmaV1<C, n>::irq(ch));
            });
        });
        vector_ = nullptr;
        strays_ = 0;
        flags_ = 0;
        entries_ = 0;
        moved_ = 0;
        fill();
    }

    // ---- the memory -----------------------------------------------------------------

    static constexpr size_t room = 256;
    alignas(4) static inline std::array<uint8_t, room> from_{};
    alignas(4) static inline std::array<uint8_t, room> to_{};

    static constexpr uint8_t byte(size_t i) { return static_cast<uint8_t>(Tools::word(static_cast<uint32_t>(i))); }
    /// The source's bytes all different from the next, and the target's from
    /// what a transfer puts there.
    static void fill() {
        for (size_t i = 0; i < room; ++i) {
            from_[i] = byte(i);
            to_[i] = untouched(i);
        }
        fence();
    }
    static constexpr uint8_t untouched(size_t i) { return static_cast<uint8_t>(~byte(i)); }
    /// The target holds the source's first `bytes` from `at` on, and nothing
    /// else of it moved.
    static bool copied(size_t at, size_t bytes) {
        fence();
        for (size_t i = 0; i < room; ++i) {
            const uint8_t due = i >= at && i < at + bytes ? byte(i - at) : untouched(i);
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

    /// One block of memory to memory, words, `count` of them.
    static Transfer words(uint16_t count, size_t to = 0) {
        return {.peripheral = from_.data(),
                .memory = to_.data() + to,
                .count = count,
                .config = {.memory_to_memory = true,
                           .peripheral_increment = true,
                           .memory_increment = true,
                           .peripheral_width = DmaWidth::word,
                           .memory_width = DmaWidth::word}};
    }

    /// EN after an engine has taken its block's end: it stands, unless the chip
    /// has to know which channels run (BdmaV1Book).
    static constexpr uint32_t ended_en = C::dma_tells_running ? 0u : Ccr::en;

    /// The word a start has written, read before the handler can take the
    /// block's end: where EN is lowered there, the fields go with it or stay,
    /// and no manual says which. 0 for a start refused.
    template <typename Ch, typename F>
    static uint32_t word_of(F start) {
        typename C::Guard guard;
        return start() ? Ch::control() : 0u;
    }

    // ---- the interrupts ---------------------------------------------------------------

    static inline void (*volatile vector_)() = nullptr;
    static inline volatile uint32_t strays_ = 0;    ///< entries with nothing of ours pending
    static inline volatile uint32_t flags_ = 0;     ///< what the bodies reported
    static inline volatile uint32_t entries_ = 0;
    static inline volatile uint32_t moved_ = 0;     ///< what complete() reported, summed

    static void note(uint32_t f) {
        if (f == 0u) {
            strays_ = strays_ + 1u;
            return;
        }
        entries_ = entries_ + 1u;
        flags_ = flags_ | f;
    }
    template <uint8_t n, uint8_t ch>
    static void on_channel() {
        note(BdmaV1Channel<C, n, ch>::isr());
    }
    static void on_copy() {
        const uint8_t f = Copy::service();
        note(f);
        if ((f & Copy::flag_error) != 0u) {
            (void)Copy::abandon();
        } else if ((f & Copy::flag_complete) != 0u) {
            moved_ = moved_ + Copy::complete();
        }
    }
    /// The two engines of a transport, in one handler: on some chips one
    /// vector serves both.
    static void on_transport() {
        const uint8_t t = Tx::service();
        const uint8_t r = Rx::service();
        note(static_cast<uint32_t>(t) | r);
        if ((t & Tx::flag_error) != 0u) {
            (void)Tx::abandon();
        } else if ((t & Tx::flag_complete) != 0u) {
            moved_ = moved_ + Tx::complete();
        }
        if ((r & Rx::flag_error) != 0u) {
            (void)Rx::abandon();
        } else if ((r & Rx::flag_complete) != 0u) {
            filled_ = true;
        }
    }
    static std::span<const uint8_t> next() { return {from_.data(), 4}; }
    /// The end of a block sent starts the next, and so does the end of a copy
    /// on an engine it finds free.
    static void on_next() {
        const uint8_t t = Tx::service();
        const uint8_t c = Copy::service();
        note(static_cast<uint32_t>(t) | c);
        if (((t & Tx::flag_complete) != 0u && Tx::complete() != 0u) ||
            ((c & Copy::flag_complete) != 0u && Copy::complete() != 0u)) {
            (void)Tx::start(next());
        }
    }
    static inline volatile bool filled_ = false;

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

    /// What one look at a channel costs this core, in cycles, rounded up.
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
    static uint32_t tempo() {
        const uint32_t bit = std::max(Port::shortest_bit, 4u * turn());
        if constexpr (requires { Port::nearest(bit); }) {
            return Port::nearest(bit);
        } else {
            return bit;
        }
    }
    static uint32_t frame(uint32_t bit) { return 10u * bit; }

    /**
     * An instant put from before the end of a block to after it, in steps of a
     * few cycles of the core. pause() alone would not do: it ends at a turn
     * of a loop that reads the desk's counter, a hundred instructions and more
     * on a small core, so its instants would be few and the same. What is left
     * after the coarse pause is counted in turns of a loop that does nothing.
     *
     *     const Sweep s = sweep(start, end);       // measured by the caller
     *     for (uint32_t i = 0; i < s.steps; ++i) { start(); reach(s, i); ... }
     */
    struct Sweep {
        uint32_t coarse = 0;   ///< cycles of pause() before the count, 0 for none
        uint32_t steps = 0;
    };
    static void spin(uint32_t turns) {
        for (uint32_t i = 0; i < turns; ++i) {
            Desk::idle();
            asm volatile("nop");
        }
    }
    static void reach(const Sweep& s, uint32_t i) {
        if (s.coarse != 0u) {
            pause(s.coarse);
        }
        spin(i);
    }
    /// `start`: the cycles of the call that starts the block. `end`: from the
    /// same instant to a wait's answer that the handler has taken its end.
    static Sweep sweep(uint32_t start, uint32_t end) {
        uint32_t t0 = Desk::cycles();
        pause(1);
        const uint32_t turn = Desk::cycles() - t0;
        constexpr uint32_t spun = 1024;
        t0 = Desk::cycles();
        spin(spun);
        const uint32_t step = std::max<uint32_t>((Desk::cycles() - t0) / spun, 1u);
        // The first instant must come before the end. It is late by the start
        // and by the turn that ends the pause, start + turn; the end came
        // before `end` by what the handler took and the turn of the wait that
        // saw it. A handler here asks two engines for their flags, ends a
        // block and may start another, each of the four no dearer than a
        // start. So 5 starts and 2 turns, and a start for the spread of the
        // measure.
        const uint32_t early = 6u * start + 2u * turn;
        // The last must come after it: `early` again, in whole steps, and 64
        // more, for the instants after the end are looked at too.
        return {.coarse = end > early ? end - early : 0u, .steps = early / step + 64u};
    }

    /// The Port open, the engines of a transport bound to it, both its
    /// requests asked: what is started from here on runs.
    static bool link(uint32_t bit) {
        const bool open = Port::open(bit);
        Port::drain();
        filled_ = false;
        vector_ = &on_transport;
        Rx::arm(Port::rx(), Port::rx_request());
        Tx::arm(Port::tx(), Port::tx_request());
        Port::ask_rx(true);
        Port::ask_tx(true);
        return open;
    }

    // =============================================================================
    // a, b: the registers and the verbs
    // =============================================================================

    static void registers() {
        controllers([]<uint8_t n> {
            using D = BdmaV1<C, n>;
            D::bus_clock(false);
            const bool closed = !D::bus_clock();
            quiet();
            Desk::bench.verdict("the clock gate closes and opens, controller ", digit(n), closed && D::bus_clock());

            bool zero = D::flags() == 0u;
            channels<n>([&]<uint8_t ch> { zero &= read<n, ch>() == Four{}; });
            Desk::bench.verdict("every register reads zero after the reset, controller ", digit(n), zero);

            // Two patterns, the second the first's complement where the
            // register takes one, and a different number in every channel.
            for (const bool other : {false, true}) {
                channels<n>([&]<uint8_t ch> {
                    const Four v = pattern(ch, other);
                    auto& r = BdmaV1Channel<C, n, ch>::regs();
                    r.CCR = v.ccr;
                    r.CNDTR = v.cndtr;
                    r.CPAR = v.cpar;
                    r.CMAR = v.cmar;
                });
                bool kept = true;
                channels<n>([&]<uint8_t ch> { kept &= read<n, ch>() == pattern(ch, other); });
                Desk::bench.verdict(other ? "and its complement, controller " : "each channel keeps its own four words, controller ",
                                    digit(n), kept);
            }
            D::reset();
            zero = D::flags() == 0u;
            channels<n>([&]<uint8_t ch> { zero &= read<n, ch>() == Four{}; });
            Desk::bench.verdict("reset() brings every one back, controller ", digit(n), zero);

            // The channel enabled with no request, so that nothing moves: what
            // the chip's manual holds under EN (BdmaV1Book), written.
            bool still = true;
            channels<n>([&]<uint8_t ch> {
                const Four before = waits_for_a_request<n, ch>();
                against_the_rules([&] {
                    auto& r = BdmaV1Channel<C, n, ch>::regs();
                    r.CCR = before.ccr ^ C::dma_held_fields;
                    r.CNDTR = 0x5A5;
                    if constexpr (C::dma_holds_addresses) {
                        r.CPAR = before.cpar ^ 0xFCu;
                        r.CMAR = before.cmar ^ 0xFCu;
                    }
                });
                still &= (before.ccr & Ccr::en) != 0u && read<n, ch>() == before;
                BdmaV1Channel<C, n, ch>::stop();
            });
            Desk::bench.verdict("EN set holds the count and the fields the manual names, controller ", digit(n), still);
        });
        if constexpr ((C::dma_held_fields & unsaid) != unsaid) {
            // The rest of CCR, of which this chip's manual does not say what
            // becomes: told, and nothing judged. MEM2MEM, if it lands, starts
            // the block, from memory of the suite's to memory of the suite's.
            say("with EN set PSIZE ", lands(Ccr::psize.of(3)), ", MSIZE ", lands(Ccr::msize.of(3)), ", PL ", lands(Ccr::pl.of(3)),
                ", MEM2MEM ", lands(Ccr::mem2mem));
        }
        quiet();
    }
    static constexpr uint32_t unsaid = Ccr::psize | Ccr::msize | Ccr::pl | Ccr::mem2mem;
    static const char* lands(uint32_t bits) {
        const uint32_t before = waits_for_a_request<1, 1>().ccr;
        against_the_rules([&] { One::regs().CCR = before ^ bits; });
        const uint32_t after = One::control();
        One::stop();
        return after == before ? "stays" : after == (before ^ bits) ? "changes" : "changes in part";
    }
    struct Four {
        uint32_t ccr = 0;
        uint32_t cndtr = 0;
        uint32_t cpar = 0;
        uint32_t cmar = 0;
        bool operator==(const Four&) const = default;
    };
    template <uint8_t n, uint8_t ch>
    static Four read() {
        auto& r = BdmaV1Channel<C, n, ch>::regs();
        return {r.CCR, r.CNDTR, r.CPAR, r.CMAR};
    }
    /// Eight words to move and no request that asks for them: the four
    /// registers as they stand, EN with them.
    template <uint8_t n, uint8_t ch>
    static Four waits_for_a_request() {
        Transfer t = words(8);
        t.config.memory_to_memory = false;
        (void)BdmaV1Channel<C, n, ch>::load(t);
        return read<n, ch>();
    }
    /// EN low, no reserved width, CIRC and MEM2MEM never together (10.6.3).
    static constexpr Four pattern(uint8_t ch, bool other) {
        const uint32_t flip = other ? 0xFFFF'FFFFu : 0u;
        const bool first = (ch % 2u != 0u) != other;
        const uint32_t ccr = first ? Ccr::tcie | Ccr::teie | Ccr::circ | Ccr::minc | Ccr::psize.of(1) | Ccr::msize.of(2) | Ccr::pl.of(1)
                                   : Ccr::htie | Ccr::dir | Ccr::mem2mem | Ccr::pinc | Ccr::psize.of(2) | Ccr::msize.of(1) | Ccr::pl.of(2);
        return {ccr, (Tools::word(ch) ^ flip) & 0xFFFFu, Tools::word(16u + ch) ^ flip, Tools::word(32u + ch) ^ flip};
    }
    static const char* digit(uint8_t n) { return n == 1u ? "1" : "2"; }

    /// Two half-words stored into a block before its start and two others once it has
    /// ended, with inline code alone in between, which a compiler looks
    /// through: nothing here tells it that somebody read the first ones, for
    /// that is the start's to do. True when they are what landed.
    [[gnu::noinline]] static bool stored_then_started() {
        static uint16_t run[2];
        run[0] = 0x5A69;
        run[1] = 0xC33C;
        One::restart(Ccr::mem2mem | Ccr::pinc | Ccr::minc | Ccr::psize.of(1) | Ccr::msize.of(1), run, to_.data(), 2);
        for (uint32_t turns = patience; (One::flags_in(One::flags_word()) & DmaFlag::complete) == 0u && turns != 0u; --turns) {
            Desk::idle();
        }
        run[0] = 0;
        run[1] = 0;
        std::atomic_signal_fence(std::memory_order_seq_cst);
        return *at<uint16_t>(to_) == 0x5A69u && *at<uint16_t>(to_, 2) == 0xC33Cu;
    }

    static void verbs() {
        auto& b = Desk::bench;
        quiet();

        const Config c{.direction = DmaDirection::memory_to_peripheral,
                       .circular = true,
                       .peripheral_increment = true,
                       .memory_increment = false,
                       .peripheral_width = DmaWidth::half,
                       .memory_width = DmaWidth::word,
                       .priority = C::dma_level_waits};
        One::arm(DmaFlag::complete | DmaFlag::error, true);
        const bool written = One::configure(c);
        b.equals("configure() writes the fields and keeps the interrupts armed: CCR", One::control(),
                 Ccr::dir | Ccr::circ | Ccr::pinc | Ccr::psize.of(1) | Ccr::msize.of(2) | Ccr::pl.of(2) | Ccr::tcie | Ccr::teie);
        b.verdict("and the two modes read back", written && One::circular() && !One::memory_to_memory());

        bool each = One::armed() == (DmaFlag::complete | DmaFlag::error);
        One::arm(DmaFlag::all, false);
        for (const auto& [flag, bit] : {std::pair{DmaFlag::complete, uint32_t{Ccr::tcie}},
                                        std::pair{DmaFlag::half, uint32_t{Ccr::htie}},
                                        std::pair{DmaFlag::error, uint32_t{Ccr::teie}}}) {
            One::arm(flag, true);
            each &= One::armed() == flag && (One::control() & (Ccr::tcie | Ccr::htie | Ccr::teie)) == bit;
            One::arm(flag, false);
            each &= One::armed() == 0u;
        }
        b.verdict("arm() takes each event alone, on and off", each);

        const uint32_t before = One::control();
        b.verdict("CIRC with MEM2MEM is refused, and nothing written",
                  !One::configure({.circular = true, .memory_to_memory = true}) && One::control() == before);

        // A block that no request reaches runs and moves nothing.
        Transfer t = words(8);
        t.config.memory_to_memory = false;
        const bool up = One::load(t);
        b.verdict("a channel with a block and no request is enabled and moves nothing",
                  up && One::enabled() && One::count() == 8u && One::flags() == 0u);
        b.verdict("configure() and set_count() are refused while it runs",
                  !One::configure({}) && !One::set_count(3) && One::count() == 8u);
        const DmaProgress p = One::progress(8);
        b.verdict("progress() of a block not begun", p.remaining == 8u && p.done == 0u);
        One::stop();
        b.verdict("stop() lowers EN and the enables", !One::enabled() && One::armed() == 0u);

        Transfer none = words(0);
        Transfer nowhere = words(8);
        nowhere.memory = nullptr;
        Transfer from_nowhere = words(8);
        from_nowhere.peripheral = nullptr;
        Transfer both = words(8);
        both.config.circular = true;
        b.verdict("prepare() refuses no item, no address, and the two modes together",
                  !One::prepare(none) && !One::prepare(nowhere) && !One::prepare(from_nowhere) && !One::prepare(both) &&
                      !One::load(none) && !One::enabled());
        t = words(8);
        const bool prepared = One::prepare(t);
        const bool down = !One::enabled() && One::count() == 8u && One::memory_to_memory();
        const uint32_t cpar = One::regs().CPAR;
        const uint32_t cmar = One::regs().CMAR;
        b.verdict("prepare() writes the block and leaves the channel down", prepared && down);
        b.verdict("CPAR and CMAR hold the two ends",
                  cpar == C::dma_address(from_.data()) && cmar == C::dma_address(to_.data()));
        b.verdict("enable() starts it, and all of it lands",
                  One::enable(true) && wait([] { return One::flag(DmaFlag::complete); }) && copied(0, 32));
        const DmaProgress over = One::progress(8);
        b.verdict("progress() of a block over", over.remaining == 0u && over.done == 8u);

        b.verdict("what the program stored before a start is what moves, whatever it stores there after the end",
                  stored_then_started());

        // The line is shut, so the flags wait for stop().
        quiet();
        bool stopped = One::prepare(words(8));
        One::arm(DmaFlag::all, true);
        stopped &= One::enable(true) && wait([] { return One::flag(DmaFlag::complete); }) && One::armed() == DmaFlag::all;
        One::stop();
        b.verdict("and stop() after it: EN, the enables and the flags down",
                  stopped && !One::enabled() && One::armed() == 0u && One::flags() == 0u);
        quiet();
    }

    // =============================================================================
    // c, d: every channel, every width
    // =============================================================================

    static void every_channel() {
        controllers([]<uint8_t n> {
            bool landed = true;
            bool own_flags = true;
            bool own_line = true;
            channels<n>([&]<uint8_t ch> {
                using Ch = BdmaV1Channel<C, n, ch>;
                quiet();
                vector_ = &on_channel<n, ch>;
                C::Interrupts::enable(Ch::irq());
                const bool ready = Ch::prepare(words(8, 4));
                Ch::arm(DmaFlag::complete, true);
                const bool done = ready && Ch::enable(true) && wait([] { return entries_ != 0u; });
                const bool ok = done && copied(4, 32) && Ch::count() == 0u;
                // The complete flag went with the handler; the half flag, which
                // nobody armed, stands, and the global one with it (10.6.1).
                const uint32_t standing = Ch::flags_word();
                const bool flags = flags_ == DmaFlag::complete && entries_ == 1u && std::popcount(standing) == 2 &&
                                   Ch::flags() == (DmaFlag::half | DmaFlag::global);
                if (!ok || !flags || strays_ != 0u) {
                    say("channel ", ch, ": ISR ", hex(standing), ", reported ", hex(static_cast<uint32_t>(flags_)));
                }
                landed &= ok;
                own_flags &= flags;
                own_line &= done && strays_ == 0u && Ch::enabled();
            });
            Desk::bench.verdict("each channel moves its eight words and no more, controller ", digit(n), landed);
            Desk::bench.verdict("its flags stand at its own four bits, controller ", digit(n), own_flags);
            Desk::bench.verdict("and its line is the table's, entered once, controller ", digit(n), own_line);
        });
        quiet();
    }

    /// Table 51: an item is read at the source's width and written at the
    /// target's, widened with zeros or cut to its lower bytes; each address
    /// moves by its own width.
    static void widths() {
        constexpr uint16_t items = 8;
        for (const DmaDirection direction : {DmaDirection::peripheral_to_memory, DmaDirection::memory_to_peripheral}) {
            const bool forth = direction == DmaDirection::peripheral_to_memory;
            for (const bool fixed_source : {false, true}) {
                bool right = true;
                for (uint8_t pair = 0; pair < 18u; ++pair) {
                    const DmaWidth source = static_cast<DmaWidth>(pair / 6u);
                    const DmaWidth target = static_cast<DmaWidth>(pair / 2u % 3u);
                    const bool fixed_target = pair % 2u != 0u;
                    quiet();
                    Transfer t{.peripheral = from_.data(), .memory = to_.data() + 8, .count = items,
                               .config = {.direction = direction, .memory_to_memory = true}};
                    if (!forth) {
                        std::swap(t.peripheral, t.memory);
                    }
                    t.config.peripheral_width = forth ? source : target;
                    t.config.memory_width = forth ? target : source;
                    t.config.peripheral_increment = !(forth ? fixed_source : fixed_target);
                    t.config.memory_increment = !(forth ? fixed_target : fixed_source);
                    const bool done = One::load(t) && wait([] { return One::flag(DmaFlag::complete); });
                    const uint8_t sw = dma_width_bytes(source);
                    const uint8_t dw = dma_width_bytes(target);
                    std::array<uint8_t, 48> due{};
                    for (size_t i = 0; i < due.size(); ++i) {
                        due[i] = untouched(i);
                    }
                    for (uint16_t i = 0; i < items; ++i) {
                        for (uint8_t k = 0; k < dw; ++k) {
                            due[8u + (fixed_target ? 0u : i * dw) + k] =
                                k < sw ? byte((fixed_source ? 0u : i * sw) + k) : uint8_t{0};
                        }
                    }
                    const bool same = std::equal(due.begin(), due.end(), to_.begin());
                    if (!done || !same) {
                        say(sw, " bytes to ", dw, fixed_target ? ", one cell" : "", ": wrong");
                    }
                    right &= done && same;
                }
                Desk::bench.verdict(forth ? "CPAR the source: nine pairs of widths, the target moving and not, the source "
                                          : "CMAR the source: nine pairs of widths, the target moving and not, the source ",
                                    fixed_source ? "one cell" : "moving", right);
            }
        }
        quiet();
    }

    // =============================================================================
    // e: the copy engine
    // =============================================================================

    template <typename T>
    static bool copies(const char* what) {
        quiet();
        vector_ = &on_copy;
        Copy::arm();
        const uint32_t items = 32u / sizeof(T);
        const bool started = Copy::copy(at<T>(to_, 8), static_cast<const T*>(at<T>(from_)), items);
        const bool one = wait([] { return !Copy::busy(); }) && moved_ == items && copied(8, 32);
        const bool filled = Copy::fill(at<T>(to_, 8), static_cast<const T*>(at<T>(from_, 4)), items) &&
                            wait([] { return !Copy::busy(); });
        bool cells = true;
        for (size_t i = 0; i < 48u; ++i) {
            cells &= to_[i] == (i >= 8u && i < 40u ? byte(4u + i % sizeof(T)) : untouched(i));
        }
        const bool ok = started && one && filled && cells && entries_ == 2u && moved_ == 2u * items;
        if (!ok) {
            say(what, ": moved ", static_cast<uint32_t>(moved_), " in ", static_cast<uint32_t>(entries_), " blocks");
        }
        return ok;
    }

    static void copy() {
        auto& b = Desk::bench;
        b.verdict("copy() and fill(), bytes", copies<uint8_t>("bytes"));
        b.verdict("copy() and fill(), half-words", copies<uint16_t>("half-words"));
        b.verdict("copy() and fill(), words", copies<uint32_t>("words"));

        using LastCh = Channel<copy_channel>;
        const uint32_t word = word_of<LastCh>([] { return Copy::fill(at<uint32_t>(to_), at<uint32_t>(from_), 8); });
        b.equals("the word of a fill: the level of a copy, its end and its error armed: CCR", word,
                 Ccr::en | Ccr::tcie | Ccr::teie | Ccr::mem2mem | Ccr::minc | Ccr::psize.of(2) | Ccr::msize.of(2));
        quiet();
        Copy::arm();
        uint32_t* const dst = at<uint32_t>(to_);
        const uint32_t* const src = at<uint32_t>(from_);
        b.verdict("refused: no item, more than 65535, no address, an address out of step",
                  !Copy::copy(dst, src, 0) && !Copy::copy(dst, src, 65'536) &&
                      !Copy::copy(static_cast<uint32_t*>(nullptr), src, 4) &&
                      !Copy::copy(dst, static_cast<const uint32_t*>(nullptr), 4) &&
                      !Copy::copy(at<uint32_t>(to_, 2), src, 4) &&
                      !Copy::copy(dst, static_cast<const uint32_t*>(at<uint32_t>(from_, 2)), 4) && !Copy::busy() &&
                      Copy::complete() == 0u && !Copy::abandon());

        // Nobody answers the interrupt: the end is asked for.
        Copy::arm(C::dma_level_copy, C::dma_irq_error);
        const bool started = Copy::copy(dst, src, 16);
        const bool refused = !Copy::copy(dst, src, 16);
        const bool polled = wait([] { return Copy::poll(); });
        b.verdict("armed for errors alone, poll() tells of the end and no interrupt comes",
                  started && refused && polled && copied(0, 64) && strays_ == 0u && !LastCh::flag(DmaFlag::complete));

        // A long one, cut: what has moved stays, and the engine is free.
        quiet();
        vector_ = &on_copy;
        Copy::arm();
        const uint32_t faults = Copy::faults();
        bool cut = Copy::fill(dst, src, 64);
        Copy::stop();
        cut &= !Copy::busy() && !LastCh::enabled() && Copy::faults() == faults;
        cut &= Copy::copy(dst, src, 16) && wait([] { return !Copy::busy(); }) && moved_ >= 16u;
        b.verdict("stop() in mid-copy frees the engine, and the next copy runs", cut);
        quiet();
    }

    // =============================================================================
    // f: the arbiter
    // =============================================================================

    struct Counts {
        std::array<uint32_t, 3> of{};
    };
    static Counts counts() { return {{Channel<1>::count(), Channel<2>::count(), Channel<3>::count()}}; }
    template <uint8_t ch>
    static bool endless(uint8_t level) {
        // Cell to cell, so that a block as long as the counter needs no memory.
        return Channel<ch>::load({.peripheral = from_.data() + 4u * ch,
                                  .memory = to_.data() + 4u * ch,
                                  .count = 0xFFFF,
                                  .config = {.memory_to_memory = true,
                                             .memory_increment = false,
                                             .peripheral_width = DmaWidth::word,
                                             .memory_width = DmaWidth::word,
                                             .priority = static_cast<Priority>(level)}});
    }

    /// Three endless copies of these levels for a while: what each moved.
    static bool contend(const std::array<uint8_t, 3>& l, std::array<uint32_t, 3>& moved) {
        quiet();
        uint32_t t0 = Desk::cycles();
        (void)counts();
        const uint32_t reading = Desk::cycles() - t0 + 1u;
        const uint32_t while_ = std::max(us(50), 64u * reading);
        const bool up = endless<1>(l[0]) && endless<2>(l[1]) && endless<3>(l[2]);
        moved = moved_in(while_);
        return up;
    }
    static std::array<uint32_t, 3> moved_in(uint32_t cycles) {
        const Counts first = counts();
        pause(cycles);
        const Counts then = counts();
        std::array<uint32_t, 3> moved{};
        for (size_t i = 0; i < 3u; ++i) {
            moved[i] = first.of[i] - then.of[i];
        }
        return moved;
    }

    static constexpr std::array<std::array<uint8_t, 3>, 9> levels{{{0, 0, 0}, {0, 0, 1}, {0, 1, 0}, {1, 2, 3},
                                                                   {3, 2, 1}, {2, 3, 2}, {2, 2, 3}, {0, 3, 3},
                                                                   {3, 0, 1}}};

    static void arbiter() {
        if constexpr (C::dma_copies_give_way) {
            copies_in_turn();
        } else {
            copies_in_order();
        }
        quiet();
    }

    /// What an outranked channel may move between two readings of its count,
    /// on a chip where a copy gives way to nobody: an item for each access of
    /// the core to the controller meanwhile, for such an access lets one
    /// through (docs/ch32x035/dma.md, "The arbiter is strict": four to eight
    /// items in 512 under a core that polls INTFR). counts() reads the three in
    /// a row, so between a channel's reading in one and its reading in the next
    /// there are the two others' and its own: 3.
    static constexpr uint32_t slips = 3;

    /// Where a copy gives way to nobody: the first in the order moves alone
    /// until it is over, and what is below it waits, a transport too.
    static void copies_in_order() {
        auto& b = Desk::bench;
        bool alone = true;
        bool next = true;
        for (const auto& l : levels) {
            std::array<uint32_t, 3> moved{};
            const bool up = contend(l, moved);
            uint8_t first = 0;
            for (uint8_t i = 1; i < 3u; ++i) {
                if (l[i] > l[first]) {
                    first = i;
                }
            }
            const uint8_t one = first == 0u ? 1u : 0u;
            const uint8_t other = first == 2u ? 1u : 2u;
            const uint8_t second = l[other] > l[one] ? other : one;
            const uint8_t third = second == one ? other : one;
            alone &= up && moved[first] > 64u && moved[second] <= slips && moved[third] <= slips;
            [&]<uint8_t... i>(std::integer_sequence<uint8_t, i...>) {
                ((i == first ? Channel<i + 1u>::stop() : void()), ...);
            }(std::make_integer_sequence<uint8_t, 3>{});
            const std::array<uint32_t, 3> after = moved_in(us(50));
            next &= after[first] == 0u && after[second] > 64u && after[third] <= slips;
            if (!alone || !next) {
                say("levels ", l[0], " ", l[1], " ", l[2], ": moved ", moved[0], " ", moved[1], " ", moved[2], ", then ",
                    after[0], " ", after[1], " ", after[2]);
            }
        }
        b.verdict("of three copies the first in level, then in number, moves alone", alone);
        b.verdict("and the second in the order when it stops, not the third", next);

        quiet();
        const bool open = link(Port::shortest_bit);
        bool ok = open && endless<1>(0) && endless<4>(1);
        ok &= Rx::start(std::span<uint8_t>(to_.data() + 32, 32)) && Tx::start(std::span<const uint8_t>(from_.data(), 32));
        ok &= wait([] { return static_cast<bool>(filled_); }) && !Port::overrun();
        ok &= std::equal(from_.begin(), from_.begin() + 32, to_.begin() + 32) && Channel<4>::count() != 0u;
        b.verdict("a transport above two copies loses nothing", ok);

        Channel<4>::stop();
        One::stop();
        ok = wait([] { return Port::sent() && !Tx::busy(); });
        Tx::arm(Port::tx(), Port::tx_request(), C::dma_level_copy);
        Rx::arm(Port::rx(), Port::rx_request(), C::dma_level_copy);
        filled_ = false;
        ok &= endless<1>(3);
        ok &= Rx::start(std::span<uint8_t>(to_.data() + 32, 8)) && Tx::start(std::span<const uint8_t>(from_.data() + 32, 8));
        pause(4u * frame(Port::shortest_bit));
        // Two accesses since the channel could ask: the store that set its EN,
        // and this reading.
        const bool starved = TxCh::count() + 2u >= 8u && One::count() != 0u;
        One::stop();
        ok &= wait([] { return static_cast<bool>(filled_); });
        b.verdict("below one copy it waits for all of it", starved);
        b.verdict("and moves when it stops", ok && std::equal(from_.begin() + 32, from_.begin() + 40, to_.begin() + 32));
    }

    static void copies_in_turn() {
        auto& b = Desk::bench;
        // 10.4.4: the highest level first, the lower channel between equals,
        // asked again after every single transfer; a memory-to-memory channel
        // that was served gives way to the next. So of three that always ask,
        // the first two in the order take turns and the third waits.
        bool waits = true;
        bool turns = true;
        for (const auto& l : levels) {
            std::array<uint32_t, 3> moved{};
            const bool up = contend(l, moved);
            channels<1>([]<uint8_t ch> { Channel<ch>::stop(); });
            uint8_t third = 0;
            for (uint8_t i = 1; i < 3u; ++i) {
                if (l[i] <= l[third]) {
                    third = i;
                }
            }
            const uint32_t x = moved[third == 0u ? 1u : 0u];
            const uint32_t y = moved[third == 2u ? 1u : 2u];
            // Each count is read at an instant of its own, late by at most a
            // reading, one 64th of the interval; the counts of two that take
            // turns differ by what was moved in that time, at either end.
            const bool even = x > 64u && (x > y ? x - y : y - x) <= x / 32u + 2u;
            if (!up || !even || moved[third] != 0u) {
                say("levels ", l[0], " ", l[1], " ", l[2], ": moved ", moved[0], " ", moved[1], " ", moved[2]);
            }
            waits &= up && moved[third] == 0u;
            turns &= up && even;
        }
        b.verdict("of three copies the last in level, then in number, waits", waits);
        b.verdict("and the first two take turns", turns);

        // One copy above it starves no peripheral: it gives way after each
        // transfer. Two copies serve each other.
        quiet();
        const bool open = link(Port::shortest_bit);
        Tx::arm(Port::tx(), Port::tx_request(), C::dma_level_copy);
        Rx::arm(Port::rx(), Port::rx_request(), C::dma_level_copy);
        bool ok = open && endless<1>(3);
        ok &= Rx::start(std::span<uint8_t>(to_.data() + 32, 32)) && Tx::start(std::span<const uint8_t>(from_.data(), 32));
        ok &= wait([] { return static_cast<bool>(filled_); }) && !Port::overrun();
        ok &= std::equal(from_.begin(), from_.begin() + 32, to_.begin() + 32) && One::count() != 0u;
        b.verdict("a transport below one copy loses nothing", ok);

        One::stop();
        (void)wait([] { return Port::sent(); });
        filled_ = false;
        ok = endless<1>(3) && Channel<4>::load({.peripheral = from_.data(), .memory = to_.data(), .count = 0xFFFF,
                                                .config = {.memory_to_memory = true, .memory_increment = false,
                                                           .priority = static_cast<Priority>(3)}});
        ok &= Rx::start(std::span<uint8_t>(to_.data() + 32, 8)) && Tx::start(std::span<const uint8_t>(from_.data() + 32, 8));
        pause(4u * frame(Port::shortest_bit));
        const bool starved = TxCh::count() == 8u && One::count() != 0u && Channel<4>::count() != 0u;
        One::stop();
        ok &= wait([] { return static_cast<bool>(filled_); });
        Channel<4>::stop();
        b.verdict("below two it waits for them", starved);
        b.verdict("and moves when one stops", ok && std::equal(from_.begin() + 32, from_.begin() + 40, to_.begin() + 32));
    }

    // =============================================================================
    // g: the transfer error
    // =============================================================================

    static void transfer_error() {
        auto& b = Desk::bench;
        for (const bool reading : {true, false}) {
            quiet();
            Transfer t = words(8);
            (reading ? t.peripheral : t.memory) = const_cast<void*>(static_cast<const volatile void*>(Desk::reserved()));
            const bool started = One::prepare(t);
            (void)One::enable(true);   // the error may come before EN is read back
            const bool came = wait([] { return One::flag(DmaFlag::error); });
            b.verdict(reading ? "a read of a reserved address" : "a write to a reserved address",
                      ": TEIF, GIF with it, and EN cleared by the block",
                      started && came && One::flags() == (DmaFlag::error | DmaFlag::global) && !One::enabled());

            One::set_peripheral(from_.data());
            One::set_memory(to_.data());
            (void)One::set_count(8);
            bool held = true;
            if constexpr (C::dma_error_holds) {
                held = !One::enable(true) && !One::enabled();
            }
            One::clear(DmaFlag::error);
            const bool cleared = One::flags() == 0u;
            const bool again = One::enable(true) && wait([] { return One::flag(DmaFlag::complete); }) && copied(0, 32);
            b.verdict(C::dma_error_holds ? "EN stays down while TEIF stands, and the block runs once it is cleared"
                                         : "the flag cleared, the block runs",
                      held && cleared && again);
        }

        // prepare(), and an engine's start, clear a standing error themselves.
        quiet();
        Transfer bad = words(8);
        bad.peripheral = const_cast<void*>(static_cast<const volatile void*>(Desk::reserved()));
        (void)One::load(bad);
        bool ok = wait([] { return One::flag(DmaFlag::error); });
        ok &= One::load(words(8)) && wait([] { return One::flag(DmaFlag::complete); }) && copied(0, 32);
        b.verdict("load() over a standing error starts the block it was given", ok);
        for (const bool both_ends : {false, true}) {
            quiet();
            (void)One::load(bad);
            ok = wait([] { return One::flag(DmaFlag::error); });
            fill();
            One::set_peripheral(from_.data());
            const uint32_t word = One::control() & ~Ccr::en;
            if (both_ends) {
                One::restart(word, from_.data(), to_.data(), 8);
            } else {
                One::restart(word, to_.data(), 8);
            }
            ok &= wait([] { return One::flag(DmaFlag::complete); }) && copied(0, 32);
            b.verdict(both_ends ? "and restart(), both ends its own" : "and restart(), the memory side its own", ok);
        }

        const volatile void* const nowhere = Desk::reserved();
        quiet();
        vector_ = &on_copy;
        Copy::arm();
        uint32_t faults = Copy::faults();
        ok = Copy::copy(at<uint32_t>(to_), static_cast<const uint32_t*>(const_cast<const void*>(nowhere)), 8);
        ok &= wait([] { return !Copy::busy(); }) && flags_ == DmaFlag::error && moved_ == 0u && Copy::faults() == faults + 1u;
        ok &= Copy::copy(at<uint32_t>(to_), static_cast<const uint32_t*>(at<uint32_t>(from_)), 8) &&
              wait([] { return !Copy::busy(); }) && copied(0, 32) && Copy::faults() == faults + 1u;
        b.verdict("the copy engine: the error reported alone, the fault counted, the next copy whole", ok);
        Copy::clear_faults();
        b.verdict("clear_faults()", Copy::faults() == 0u);

        quiet();
        ok = link(tempo());
        faults = Tx::faults();
        ok &= Tx::start(std::span<const uint8_t>(static_cast<const uint8_t*>(const_cast<const void*>(nowhere)), 8));
        ok &= wait([] { return !Tx::busy(); }) && Tx::faults() == faults + 1u && moved_ == 0u && Tx::in_flight() == 0u;
        ok &= Rx::start(std::span<uint8_t>(to_.data(), 8)) && Tx::start(std::span<const uint8_t>(from_.data(), 8)) &&
              wait([] { return static_cast<bool>(filled_); }) && copied(0, 8);
        b.verdict("the transmit engine: the same", ok);

        // The receive engine from a register that is not there, asked once by a
        // frame that comes back.
        (void)wait([] { return Port::sent(); });
        faults = Rx::faults();
        Rx::arm(const_cast<volatile void*>(nowhere), Port::rx_request());
        ok = Rx::idle() && Rx::start(std::span<uint8_t>(to_.data(), 8)) &&
             Tx::start(std::span<const uint8_t>(from_.data(), 1)) &&
             wait([&] { return Rx::faults() != faults; }) && Rx::idle() && Rx::faults() == faults + 1u;
        b.verdict("the receive engine: idle() tells of it", ok);
        ok = wait([] { return Port::sent() && !Tx::busy(); });
        Rx::stop();
        Port::drain();

        vector_ = &on_loop;
        faults = Loop::faults();
        Loop::arm(Port::tx(), Port::tx_request());
        ok &= Loop::start(static_cast<const volatile uint8_t*>(nowhere), 8) &&
             wait([&] { return Loop::faults() != faults; }) && !Loop::running() && Loop::laps() == 0u &&
             Loop::complete() == 0u;
        b.verdict("the player: no longer running, and no lap counted", ok);
        Loop::stop();

        // The error's interrupt not taken yet: running() asks the channel.
        C::Interrupts::disable(TxCh::irq());
        ok = Loop::start(static_cast<const volatile uint8_t*>(nowhere), 8) &&
             wait([] { return TxCh::flag(DmaFlag::error); }) && !Loop::running();
        b.verdict("and it says so before its handler has run", ok);
        Loop::stop();
        Desk::clear_pending(TxCh::irq());
        C::template dma_route<1, tx_channel>(dma_request_none);

        vector_ = &on_pong;
        faults = Pong::faults();
        Tx::arm(Port::tx(), Port::tx_request());
        Pong::arm(const_cast<volatile void*>(nowhere), Port::rx_request());
        ok = Pong::start(to_.data(), to_.data() + 32, 8) && Tx::start(std::span<const uint8_t>(from_.data(), 1)) &&
             wait([&] { return Pong::faults() != faults; }) &&
             !Pong::running() && Pong::ready() == nullptr && Pong::laps() == 0u;
        b.verdict("the two buffers: neither handed over", ok);
        Pong::stop();
        quiet();
    }

    // =============================================================================
    // h: the two engines of a transport
    // =============================================================================

    /// A run of `items` of T through the Port and back, compared: a frame is
    /// the element's lower byte, and what comes back is it with zeros above,
    /// as far as the Port's register goes. Of a beat wider than the register
    /// the bytes above it are told and not judged.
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
        if constexpr (sizeof(T) > Port::register_bytes) {
            say("a beat of ", sizeof(T), " from a register of ", static_cast<uint32_t>(Port::register_bytes), " bytes: ",
                hex(static_cast<uint32_t>(*at<T>(to_, 8))));
        }
        for (size_t i = 0; i < room; ++i) {
            const bool in = i >= 8u && i < 8u + last;
            if (in && (i - 8u) % sizeof(T) >= Port::register_bytes) {
                continue;
            }
            const uint8_t due = !in ? untouched(i) : (i - 8u) % sizeof(T) == 0u ? byte(i - 8u) : uint8_t{0};
            if (to_[i] != due) {
                say("beats of ", sizeof(T), ", byte ", i, ": ", hex(to_[i]), " for ", hex(due));
                return false;
            }
        }
        return ok && !Port::overrun();
    }

    /// Two beats of T from one cell and into one, the width's code in each
    /// channel's word and no increment.
    template <typename T>
    static bool cells(uint32_t code) {
        const uint32_t rx = word_of<RxCh>([] { return Rx::start_discard(at<T>(to_, 4), 2); });
        const uint32_t tx = word_of<TxCh>([] { return Tx::start_fixed(static_cast<const T*>(at<T>(from_, 4)), 2); });
        return (rx & (Ccr::en | Ccr::msize | Ccr::minc)) == (Ccr::en | Ccr::msize.of(code)) &&
               (tx & (Ccr::en | Ccr::psize | Ccr::minc)) == (Ccr::en | Ccr::psize.of(code)) &&
               wait([] { return filled_ && !Tx::busy(); });
    }

    static void one_shot() {
        auto& b = Desk::bench;
        quiet();
        bool ok = link(Port::shortest_bit);
        b.verdict("bound: the transmitter waits, the receiver loses, no increment and no width yet",
                  ok && TxCh::control() == 0u && RxCh::control() == 0u && !Tx::busy() && Rx::idle());

        // The transmitter's request has stood since link(): enabling the
        // channel is what serves it (10.4.3).
        pause(frame(Port::shortest_bit));
        b.verdict("a request that stood before the channel is served: 24 bytes",
                  there_and_back<uint8_t>(24) && TxCh::enabled() == (ended_en != 0u));
        filled_ = false;
        const uint32_t rx = word_of<RxCh>([] { return Rx::start(std::span<uint8_t>(to_.data(), 8)); });
        const uint32_t tx = word_of<TxCh>([] { return Tx::start(std::span<const uint8_t>(from_.data(), 8)); });
        ok = wait([] { return filled_ && !Tx::busy(); });
        b.equals("the transmit channel's word", tx, Ccr::en | Ccr::tcie | Ccr::teie | Ccr::dir | Ccr::minc | Ccr::pl.of(2));
        b.equals("the receive channel's", rx, Ccr::en | Ccr::tcie | Ccr::teie | Ccr::minc | Ccr::pl.of(3));
        b.verdict("half-word beats", there_and_back<uint16_t>(12));
        b.verdict("word beats", there_and_back<uint32_t>(6));

        // One cell sent, one cell received into.
        fill();
        filled_ = false;
        ok &= Rx::start(std::span<uint8_t>(to_.data(), 8)) && Tx::start_fixed(from_.data() + 5, 8) &&
             wait([] { return static_cast<bool>(filled_); });
        for (size_t i = 0; i < 16u; ++i) {
            ok &= to_[i] == (i < 8u ? byte(5) : untouched(i));
        }
        b.verdict("start_fixed(): one cell, eight times", ok);
        fill();
        filled_ = false;
        ok = wait([] { return !Tx::busy(); }) && Rx::start_discard(to_.data() + 3, 8) &&
             Tx::start(std::span<const uint8_t>(from_.data(), 8)) && wait([] { return static_cast<bool>(filled_); });
        for (size_t i = 0; i < 16u; ++i) {
            ok &= to_[i] == (i == 3u ? byte(7) : untouched(i));
        }
        b.verdict("start_discard(): one cell, the last frame in it", ok);
        // The two wider cells, by the width the channel is given.
        ok = wait([] { return !Tx::busy(); });
        filled_ = false;
        ok &= cells<uint32_t>(2);
        filled_ = false;
        ok &= cells<uint16_t>(1);
        b.verdict("and with the wider beats", ok);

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
                      !Tx::start(std::span<const uint32_t>(reinterpret_cast<const uint32_t*>(odd + 1), 4)) &&
                      !Tx::busy() && !Rx::start(std::span<uint8_t>(to_.data(), 0)) &&
                      !Rx::start(std::span<uint16_t>(reinterpret_cast<uint16_t*>(odd), 4)) &&
                      !Rx::start(std::span<uint8_t>(to_.data(), 65'536)));

        Port::ask_tx(false);
        bool ok = Tx::claim() && Tx::busy() && !Tx::claim() && !Tx::start(run) && Tx::in_flight() == 0u;
        Tx::unclaim();
        ok &= !Tx::busy();
        b.verdict("claim() takes the engine once, unclaim() gives it back", ok);

        ok = Tx::claim() && !Tx::launch(run.first(0)) && Tx::busy() && Tx::launch(run) && Tx::in_flight() == 8u;
        const DmaProgress p = Tx::progress();
        ok &= p.remaining == 8u && p.done == 0u && !Tx::start(run);
        moved_ = 0;
        Port::ask_tx(true);
        ok &= wait([] { return !Tx::busy(); }) && moved_ == 8u && Tx::in_flight() == 0u;
        b.verdict("launch() runs a claimed block; a run refused leaves the claim", ok);

        Tx::mark_busy();
        moved_ = 0;
        ok = Tx::busy() && Tx::launch(run) && wait([] { return !Tx::busy(); }) && moved_ == 8u && Tx::complete() == 0u;
        b.verdict("mark_busy() and launch(): the same, and one end alone", ok);

        // The completion proved by another: no interrupt of the transmitter's.
        (void)wait([] { return Port::sent(); });
        Port::drain();
        Tx::arm(Port::tx(), Port::tx_request(), C::dma_level_waits, C::dma_irq_error);
        filled_ = false;
        moved_ = 0;
        const uint32_t entries = entries_;
        ok = Rx::start(std::span<uint8_t>(to_.data(), 8)) && Tx::start(run) && wait([] { return static_cast<bool>(filled_); });
        ok &= moved_ == 0u && entries_ == entries + 1u && Tx::busy() && Tx::complete() == 8u && !Tx::busy() &&
              (TxCh::control() & Ccr::tcie) == 0u;
        b.verdict("armed for errors alone, its end is its owner's to tell", ok);

        // stop() in mid-block, and the binding stands.
        const uint32_t faults = Tx::faults();
        ok = Tx::start(run);
        Tx::stop();
        ok &= !Tx::busy() && !TxCh::enabled() && Tx::faults() == faults && Tx::complete() == 0u && !Tx::abandon();
        ok &= wait([] { return Port::sent(); });
        Port::drain();
        filled_ = false;
        ok &= Rx::start(std::span<uint8_t>(to_.data(), 8)) && Tx::start(run) && wait([] { return static_cast<bool>(filled_); });
        ok &= std::equal(run.begin(), run.end(), to_.begin());
        b.verdict("stop() forgets a block and counts nothing; the next needs no arm()", ok);
        (void)Tx::complete();
    }

    static void counting() {
        auto& b = Desk::bench;
        (void)wait([] { return Port::sent(); });
        Port::drain();
        quiet();
        bool ok = link(tempo());
        fill();
        ok &= Rx::take() == 0u && !Rx::full();
        ok &= Rx::start(std::span<uint8_t>(to_.data(), 12)) && Tx::start(std::span<const uint8_t>(from_.data(), 5));
        // Five frames of twelve: take() tells of each once, in what pieces it
        // likes, and the run stays open.
        uint16_t sum = 0;
        ok &= wait([&] {
            sum = static_cast<uint16_t>(sum + Rx::take());
            return sum >= 5u;
        });
        ok &= sum == 5u && Rx::taken() == 5u && Rx::take() == 0u && !Rx::full() && !filled_ && !Rx::idle();
        ok &= wait([] { return !Tx::busy(); }) && Tx::start(std::span<const uint8_t>(from_.data() + 5, 7));
        ok &= wait([&] {
            sum = static_cast<uint16_t>(sum + Rx::take());
            return Rx::full();
        });
        ok &= sum == 12u && Rx::take() == 0u && copied(0, 12);
        b.verdict("take() tells of each element once, and full() of the last", ok);

        ok = Rx::start(std::span<uint8_t>(to_.data(), 12)) && !Rx::full() && Rx::taken() == 0u;
        Rx::stop();
        ok &= Rx::idle() && Rx::capacity() == 0u && Rx::take() == 0u;
        const uint32_t faults = Rx::faults();
        ok &= Rx::start(std::span<uint8_t>(to_.data(), 12)) && Rx::abandon() && Rx::idle() && Rx::faults() == faults + 1u;
        b.verdict("stop() and abandon() close a run, the second counted", ok);
    }

    // =============================================================================
    // i: the ring
    // =============================================================================

    static constexpr uint32_t ring_size = 16;
    static inline uint8_t ring_[ring_size]{};
    using View = HardwareRing<ring_, RingRx>;

    static void on_ring() {
        const uint8_t t = Tx::service();
        const uint8_t r = RingRx::service();
        note(static_cast<uint32_t>(t) | r);
        if ((t & Tx::flag_complete) != 0u) {
            moved_ = moved_ + Tx::complete();
        }
        if ((r & RingRx::flag_error) != 0u) {
            (void)RingRx::abandon();
        } else if (r != 0u && by_marks_) {
            RingRx::count_marks(r);
        } else if ((r & RingRx::flag_complete) != 0u) {
            lap_ = RingRx::complete();
        }
    }
    static inline volatile bool by_marks_ = true;
    static inline volatile uint16_t lap_ = 0;

    /// `bytes` of the source from `at` on sent, and the frames in the ring.
    static bool send(size_t at, uint16_t bytes) {
        bool ok = Tx::start(std::span<const uint8_t>(from_.data() + at, bytes));
        ok &= wait([] { return !Tx::busy() && Port::sent(); });
        pause(us(2));   // the last frame's way through the channel
        return ok;
    }
    static bool ring_open(bool by_marks) {
        quiet();
        by_marks_ = by_marks;
        bool ok = Port::open(tempo());
        Port::drain();
        vector_ = &on_ring;
        ok &= !RingRx::start() || ring_bound_;   // a binding with no ring has none to start
        RingRx::arm(Port::rx(), Port::rx_request(), ring_);
        ring_bound_ = true;
        Tx::arm(Port::tx(), Port::tx_request());
        ok &= RingRx::idle() && RingRx::start() && !RingRx::idle();
        View::clear();
        View::clear_overruns();
        Port::ask_rx(true);
        Port::ask_tx(true);
        return ok;
    }
    static inline bool ring_bound_ = false;

    static void ring() {
        auto& b = Desk::bench;
        bool ok = ring_open(true);
        b.equals("the ring's word: circular, both marks armed", RxCh::control(),
                 Ccr::en | Ccr::tcie | Ccr::htie | Ccr::teie | Ccr::circ | Ccr::minc | Ccr::pl.of(3));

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
        pause(us(2));
        b.verdict("five laps and five elements, in order", ok && same && View::empty() && !Port::overrun());
        b.verdict("five laps counted by their marks, none missed",
                  RingRx::laps() == 5u && RingRx::remaining() == ring_size - 5u && View::overruns() == 0u);

        // The reader away for more than a lap: one overrun, and what comes
        // after is read right.
        ok = send(0, 20) && View::count() == 0u && View::overruns() == 1u;
        ok &= send(100, 3);
        for (size_t i = 0; i < 3u; ++i) {
            const auto e = View::pop();
            ok &= e.has_value() && *e == byte(100u + i);
        }
        b.verdict("a reader a lap behind is told once, and reads on from there", ok && View::overruns() == 1u);

        // The handler away for a lap and a half: both marks found at one entry
        // count one more than they prove (util/ring.hpp).
        ok = ring_open(true);
        C::Interrupts::disable(RxCh::irq());
        C::Interrupts::disable(TxCh::irq());
        ok &= Tx::start(std::span<const uint8_t>(from_.data(), 20)) && wait([] { return TxCh::flag(DmaFlag::complete); }) &&
              wait([] { return Port::sent(); });
        pause(us(2));
        ok &= RingRx::laps() == 0u;
        C::Interrupts::enable(TxCh::irq());
        C::Interrupts::enable(RxCh::irq());
        ok &= wait([] { return RingRx::laps() != 0u && !Tx::busy(); });
        b.equals("both marks at one entry", RingRx::laps(), 2u);

        ok &= ring_open(false);
        ok &= send(0, 2u * ring_size) && RingRx::laps() == 2u && lap_ == ring_size;
        b.verdict("complete() counts a lap and tells its length", ok);

        // A run on the ring's binding, and the ring again from its beginning.
        std::fill(std::begin(ring_), std::end(ring_), uint8_t{0});
        flags_ = 0;
        by_marks_ = true;
        ok = RingRx::start(std::span<uint8_t>(to_.data(), 8)) && !RingRx::full() && send(40, 8);
        ok &= std::equal(from_.begin() + 40, from_.begin() + 48, to_.begin()) && (flags_ & DmaFlag::half) == 0u &&
              RingRx::take() == 8u && RingRx::full();
        ok &= RingRx::start() && RingRx::laps() == 0u;
        View::clear();
        ok &= send(60, 3) && ring_[0] == byte(60) && ring_[2] == byte(62) && View::count() == 3u;
        b.verdict("a run replaces the ring, and start() brings it back from element 0", ok);

        // 10.4.5: the requests stopped first, then the channel.
        Port::ask_rx(false);
        RingRx::stop();
        ok = RingRx::idle() && RingRx::start() && RingRx::remaining() == ring_size && !RingRx::idle();
        const uint32_t faults = RingRx::faults();
        ok &= RingRx::abandon() && RingRx::idle() && RingRx::faults() == faults + 1u;
        b.verdict("stop() and abandon() leave the binding", ok);
        RingRx::arm(Port::rx(), Port::rx_request());
        quiet();
    }

    // =============================================================================
    // j: the player
    // =============================================================================

    static void on_loop() {
        const uint8_t t = Loop::service();
        const uint8_t r = Rx::service();
        note(static_cast<uint32_t>(t) | r);
        if ((t & Loop::flag_error) != 0u) {
            Loop::fail();
        } else if ((t & Loop::flag_complete) != 0u) {
            lap_ = Loop::complete();
        }
        if ((r & Rx::flag_complete) != 0u) {
            filled_ = true;
        }
    }

    /// What the receiver has and what the player says it moved agree, once
    /// the requests are off and the wire is at rest.
    static bool agree(uint16_t length, uint32_t laps_before, uint16_t received) {
        const uint32_t sent = (Loop::laps() - laps_before) * length + Loop::progress().done;
        if (sent != received) {
            say("the player says ", sent, ", the receiver ", received);
        }
        return sent == received;
    }

    static void loop() {
        auto& b = Desk::bench;
        quiet();
        const uint32_t bit = tempo();
        bool ok = Port::open(bit);
        Port::drain();
        vector_ = &on_loop;
        Rx::arm(Port::rx(), Port::rx_request());
        Loop::arm(Port::tx(), Port::tx_request());
        Port::ask_rx(true);
        ok &= !Loop::start(nullptr, 8) && !Loop::start(from_.data(), 0) && !Loop::running();
        b.verdict("refused: no table, no element", ok);

        constexpr uint16_t length = 8;
        ok = Rx::start(std::span<uint8_t>(to_)) && Loop::start(from_.data(), length) && Loop::running() &&
             Loop::length() == length;
        b.equals("the player's word: circular", TxCh::control(),
                 Ccr::en | Ccr::tcie | Ccr::teie | Ccr::dir | Ccr::circ | Ccr::minc | Ccr::pl.of(2));
        Port::ask_tx(true);
        uint16_t got = 0;
        ok &= wait([&] {
            got = static_cast<uint16_t>(got + Rx::take());
            return got >= 6u * length + 3u;
        });
        Port::ask_tx(false);
        ok &= wait([] { return Port::sent(); });
        pause(us(2));
        got = static_cast<uint16_t>(got + Rx::take());
        for (size_t i = 0; i < got; ++i) {
            ok &= to_[i] == byte(i % length);
        }
        b.verdict("the table over and over, with no gap", ok && !Port::overrun() && lap_ == length);
        b.verdict("its laps and its place in the last agree with what came", agree(length, 0, got));
        const uint32_t so_far = Loop::laps();
        b.verdict("a start refused leaves the stream and its account alone",
                  !Loop::start(from_.data(), 0) && Loop::running() && Loop::length() == length && Loop::laps() == so_far);

        // A stream given up starts again at the table's first element.
        const uint32_t laps = Loop::laps();
        const uint32_t faults = Loop::faults();
        ok = Loop::abandon() && Loop::faults() == faults + 1u && Loop::running();
        ok &= Rx::start(std::span<uint8_t>(to_));
        Port::ask_tx(true);
        got = 0;
        ok &= wait([&] {
            got = static_cast<uint16_t>(got + Rx::take());
            return got >= 2u * length;
        });
        Port::ask_tx(false);
        ok &= wait([] { return Port::sent(); });
        pause(us(2));
        got = static_cast<uint16_t>(got + Rx::take());
        for (size_t i = 0; i < got; ++i) {
            ok &= to_[i] == byte(i % length);
        }
        b.verdict("abandon() counts a fault and starts again in phase", ok && agree(length, laps, got));

        Loop::stop();
        ok = !Loop::running() && !TxCh::enabled() && Loop::complete() == 0u;
        // A table of one element: every beat is a lap. The first two beats come
        // together, the transmitter's two registers being empty, and one flag
        // may tell of both.
        ok &= Rx::start(std::span<uint8_t>(to_)) && Loop::start(from_.data() + 9, 1) && Loop::laps() == 0u;
        Port::ask_tx(true);
        got = 0;
        ok &= wait([&] {
            got = static_cast<uint16_t>(got + Rx::take());
            return got >= 6u;
        });
        Port::ask_tx(false);
        ok &= wait([] { return Port::sent(); });
        pause(us(2));
        got = static_cast<uint16_t>(got + Rx::take());
        ok &= to_[0] == byte(9) && to_[5] == byte(9);
        b.verdict("a table of one element: a lap a beat", ok && (Loop::laps() == got || Loop::laps() + 1u == got));
        Loop::stop();
        quiet();
    }

    // =============================================================================
    // k: the two buffers
    // =============================================================================

    static void on_pong() {
        const uint8_t t = Tx::service();
        const uint8_t r = Pong::service();
        note(static_cast<uint32_t>(t) | r);
        if ((t & Tx::flag_complete) != 0u) {
            moved_ = moved_ + Tx::complete();
        }
        if ((r & Pong::flag_error) != 0u) {
            Pong::fail();
        } else if ((r & Pong::flag_complete) != 0u) {
            lap_ = Pong::complete();
        }
    }
    static bool holds(const volatile uint8_t* buffer, size_t at, uint16_t length) {
        fence();
        for (uint16_t i = 0; i < length; ++i) {
            if (buffer[i] != byte(at + i)) {
                say("element ", i, ": ", hex(static_cast<uint8_t>(buffer[i])), " for ", hex(byte(at + i)));
                return false;
            }
        }
        return true;
    }

    static void ping_pong() {
        auto& b = Desk::bench;
        constexpr uint16_t length = 8;
        uint8_t* const one = to_.data() + 8;
        uint8_t* const two = to_.data() + 32;
        quiet();
        bool ok = Port::open(tempo());
        Port::drain();
        vector_ = &on_pong;
        Tx::arm(Port::tx(), Port::tx_request());
        Pong::arm(Port::rx(), Port::rx_request());
        b.verdict("refused: one buffer twice, none, no element",
                  ok && !Pong::start(one, one, length) && !Pong::start(nullptr, two, length) &&
                      !Pong::start(one, nullptr, length) && !Pong::start(one, two, 0) && !Pong::running() && !Pong::release());

        ok = Pong::start(one, two, length) && Pong::running() && Pong::ready() == nullptr && Pong::ready_length() == 0u &&
             Pong::length() == length;
        b.equals("the word: not circular", RxCh::control(), Ccr::en | Ccr::tcie | Ccr::teie | Ccr::minc | Ccr::pl.of(3));
        Port::ask_rx(true);
        Port::ask_tx(true);
        ok &= Tx::start(std::span<const uint8_t>(from_.data(), 5u * length));
        for (uint32_t lap = 0; lap < 5u; ++lap) {
            ok &= wait([] { return Pong::ready() != nullptr; });
            ok &= Pong::ready() == (lap % 2u == 0u ? one : two) && Pong::ready_length() == length &&
                  holds(Pong::ready(), lap * length, length) && Pong::release();
        }
        ok &= Pong::laps() == 5u && Pong::overruns() == 0u && Pong::pending() == 0u && lap_ == length && !Port::overrun();
        for (size_t i = 0; i < 48u; ++i) {
            const bool inside = (i >= 8u && i < 16u) || (i >= 32u && i < 40u);
            ok &= inside || to_[i] == untouched(i);
        }
        b.verdict("five blocks, one buffer then the other, whole and in order", ok);

        // Both held: the engine stops rather than write into one.
        ok = send(64, 2u * length);
        ok &= Pong::stalled() && !Pong::running() && Pong::overruns() == 1u && Pong::pending() == 2u && Pong::laps() == 7u;
        const uint32_t faults = Pong::faults();
        ok &= !Pong::abandon() && Pong::faults() == faults;
        ok &= send(100, 1) && holds(two, 64, length) && holds(one, 64u + length, length);
        b.verdict("both held: one overrun, the engine still, the blocks as they were", ok);
        ok = Pong::ready() == two && Pong::release() && !Pong::stalled() && Pong::running() && Pong::pending() == 1u &&
             Pong::ready() == one;
        ok &= send(101, length - 1u) && Pong::pending() == 2u && Pong::release() && Pong::ready() == two &&
              holds(two, 100, length);
        b.verdict("release() starts it again, with the element that waited first", ok && !Port::overrun());

        // Given up in mid-block: nothing handed over, the same buffer again.
        ok = Pong::release() && Pong::pending() == 0u && Pong::running() && send(120, 3);
        const DmaProgress p = Pong::progress();
        ok &= p.done == 3u && p.remaining == length - 3u;
        ok &= Pong::abandon() && Pong::faults() == faults + 1u && Pong::ready() == nullptr;
        ok &= send(140, length) && Pong::ready() == one && holds(one, 140, length);
        b.verdict("abandon() throws a torn block away and fills its buffer afresh", ok);
        Pong::stop();
        b.verdict("stop()", !Pong::running() && !Pong::stalled() && Pong::pending() == 0u && Pong::ready() == nullptr &&
                                !RxCh::enabled() && Pong::complete() == 0u && !Pong::abandon());
        quiet();
    }

    // =============================================================================
    // l, m, n, o: a block's end, and who else is there
    // =============================================================================

    static void abandon() {
        auto& b = Desk::bench;
        quiet();
        const uint32_t bit = tempo();
        bool ok = link(bit);
        constexpr uint16_t bytes = 4;
        constexpr uint32_t moments = 64;
        const std::span<const uint8_t> run(from_.data(), bytes);
        // From before the first byte to well past the last: a block of four is
        // over after three frames, the last byte waiting in the register.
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
            pause(m * step);
            const bool taken = Tx::abandon();
            // One end, and one alone: the program's or the handler's.
            ok &= !Tx::busy() && Tx::complete() == 0u && TxCh::enabled() == (!taken && ended_en != 0u);
            ok &= taken ? moved_ == 0u : moved_ == bytes && entries_ == entries + 1u;
            ++(taken ? given_up : ended);
            // What had moved is on the wire, and comes back: the run's first
            // bytes, all of them if it ended. The transmitter still asks, and
            // gets nothing more.
            ok &= wait([] { return Port::sent(); });
            pause(us(2));   // the last frame's way through the channel
            const uint16_t came = Rx::take();
            exact &= (taken ? came <= bytes : came == bytes) && copied(0, came);
            pause(2u * frame(bit));
            still &= Rx::take() == 0u && Port::sent() && copied(0, came);
            Rx::stop();
        }
        Port::drain();
        b.verdict("exactly one of complete() and abandon() ends each block", ok);
        b.verdict("every one given up is a fault counted", Tx::faults() - faults == given_up);
        b.verdict("both ends were met", given_up != 0u && ended != 0u);
        b.verdict("what was sent is the run's beginning, and the whole of one that ended", exact);
        b.verdict("and nothing moves after the end", still);
        say(given_up, " given up, ", ended, " complete");

        filled_ = false;
        ok = Rx::start(std::span<uint8_t>(to_.data(), 16)) && Tx::start(std::span<const uint8_t>(from_.data(), 16)) &&
             wait([] { return static_cast<bool>(filled_); }) && copied(0, 16);
        b.verdict("and the next block is whole", ok);

        // stop() against a handler that starts the next block at the end of
        // the last, and against another context that starts one on an engine
        // it finds free. stop() is put from before the end to after it
        // (Sweep): a block started inside stop() would be left running on an
        // engine that says it is free.
        Port::ask_rx(false);
        Rx::stop();
        vector_ = &on_next;
        Copy::arm();
        // Every start on a wire at rest, so that its block ends when the
        // measured one did.
        const auto measured = [](auto start) {
            (void)wait([] { return Port::sent(); });
            const uint32_t before = entries_;
            const uint32_t t0 = Desk::cycles();
            start();
            const uint32_t started = Desk::cycles() - t0;
            (void)wait([&] { return entries_ != before; });
            const uint32_t taken = Desk::cycles() - t0;
            Tx::stop();
            return sweep(started, taken);
        };
        bool both = true;
        const auto put_down = [&both](const Sweep& s, auto start) {
            uint32_t earlier = 0;
            bool down = true;
            for (uint32_t i = 0; i < s.steps; ++i) {
                (void)wait([] { return Port::sent(); });
                const uint32_t before = entries_;
                start();
                reach(s, i);
                earlier += entries_ == before ? 1u : 0u;
                Tx::stop();
                {
                    // Free and down, or a block started since, which is whole.
                    typename C::Guard guard;
                    down &= Tx::busy() == TxCh::enabled();
                }
                (void)wait([] { return !Copy::busy(); });
                Tx::stop();
            }
            // The first of them before the end, the last after it (sweep()).
            say("stop() ", earlier, " times before the end, ", s.steps - earlier, " after");
            both &= earlier != 0u && earlier != s.steps;
            return down;
        };
        const auto sends = [] { (void)Tx::start(next()); };
        const auto copies = [] {
            // Long enough to outlast the return from the call that starts it.
            (void)Copy::copy(at<uint32_t>(to_), static_cast<const uint32_t*>(at<uint32_t>(from_)), room / 4u);
        };
        b.verdict("stop() puts down a stream its own handler feeds", put_down(measured(sends), sends));
        b.verdict("and lets nobody start a block inside it", put_down(measured(copies), copies));
        b.verdict("each time from before the end of the block to after it", both);
        Copy::stop();
        quiet();
    }

    static void released() {
        auto& b = Desk::bench;
        quiet();
        const uint32_t bit = tempo();
        bool ok = link(bit) && Rx::start(std::span<uint8_t>(to_.data(), 32)) &&
                  Tx::start(std::span<const uint8_t>(from_.data(), 32)) && wait([] { return Tx::progress().done >= 8u; });
        Port::ask_tx(false);
        ok &= wait([] { return Port::sent(); });
        const uint16_t left = TxCh::count();
        pause(4u * frame(bit));
        b.verdict("the channel waits where it was, enabled",
                  ok && left != 0u && TxCh::count() == left && TxCh::enabled() && Tx::busy() && !filled_);
        Port::ask_tx(true);
        b.verdict("and goes on from there when asked again",
                  wait([] { return static_cast<bool>(filled_); }) && copied(0, 32) && moved_ == 32u);
        quiet();
    }

    static void both_channels() {
        const uint32_t two = Channel<2>::isr();
        const uint32_t three = Channel<3>::isr();
        note(two | three);
        seen_two_ = seen_two_ | two;
        seen_three_ = seen_three_ | three;
    }
    static inline volatile uint32_t seen_two_ = 0;
    static inline volatile uint32_t seen_three_ = 0;

    static void vectors() {
        auto& b = Desk::bench;
        quiet();
        // The half mark is raised whether or not it is armed (10.6.1), and a
        // body that swallowed it would take it from who polls for it.
        bool ok = One::prepare(words(8));
        One::arm(DmaFlag::complete, true);
        ok &= One::enable(true) && wait([] { return One::flag(DmaFlag::complete); });
        ok &= One::isr() == DmaFlag::complete && One::flags() == (DmaFlag::half | DmaFlag::global) && One::isr() == 0u;
        One::clear(DmaFlag::half);
        b.verdict("isr() reports and clears what is armed, and leaves the half mark", ok && One::flags() == 0u);

        quiet();
        vector_ = &on_channel<1, 1>;
        ok = One::prepare(words(8));
        One::arm(DmaFlag::half, true);
        C::Interrupts::enable(One::irq());
        ok &= One::enable(true) && wait([] { return One::flag(DmaFlag::complete) && entries_ != 0u; });
        b.verdict("the half mark armed alone interrupts alone", ok && flags_ == DmaFlag::half && entries_ == 1u);

        // Two channels end; each body answers for its own.
        quiet();
        seen_two_ = 0;
        seen_three_ = 0;
        ok = Channel<2>::prepare(words(8)) && Channel<3>::prepare(words(8, 64));
        Channel<2>::arm(DmaFlag::complete, true);
        Channel<3>::arm(DmaFlag::all, true);
        ok &= Channel<2>::enable(true) && Channel<3>::enable(true) &&
              wait([] { return Channel<2>::flag(DmaFlag::complete) && Channel<3>::flag(DmaFlag::complete); });
        Channel<2>::clear(DmaFlag::all);
        ok &= Channel<2>::flags() == 0u && Channel<3>::flags() == (DmaFlag::complete | DmaFlag::half | DmaFlag::global);
        b.verdict("clear() takes a channel's own flags alone", ok);
        ok = Channel<2>::load(words(8)) && wait([] { return Channel<2>::flag(DmaFlag::complete); });
        Channel<2>::arm(DmaFlag::complete, true);
        vector_ = &both_channels;
        C::Interrupts::enable(Channel<2>::irq());
        C::Interrupts::enable(Channel<3>::irq());
        ok &= wait([] { return seen_two_ != 0u && seen_three_ != 0u; });
        b.verdict("a handler that asks both bodies serves both",
                  ok && seen_two_ == DmaFlag::complete && seen_three_ == (DmaFlag::complete | DmaFlag::half));
        if (Channel<2>::irq() == Channel<3>::irq()) {
            b.verdict("one entry for the two, on the vector they share", entries_ == 1u && strays_ == 0u);
        } else {
            // The second vector may have been pending before the first entry
            // served its channel: it then finds nothing.
            b.verdict("no more than an entry each, on two vectors", entries_ + strays_ <= 2u);
        }
        quiet();
    }

    static void controllers_together() {
        if constexpr (two_controllers) {
            auto& b = Desk::bench;
            using Other = BdmaV1Channel<C, 2, 1>;
            using OtherD = BdmaV1<C, 2>;
            quiet();
            bool ok = One::prepare(words(16)) && Other::prepare(words(16, 128)) && One::enable(true) && Other::enable(true);
            ok &= wait([] { return One::flag(DmaFlag::complete) && Other::flag(DmaFlag::complete); });
            fence();
            for (size_t i = 0; i < room; ++i) {
                const bool first = i < 64u;
                const bool second = i >= 128u && i < 192u;
                ok &= to_[i] == (first || second ? byte(i % 128u) : untouched(i));
            }
            b.verdict("both move their block", ok);
            One::clear(DmaFlag::all);
            b.verdict("and each keeps its own flags",
                      BdmaV1<C, 1>::flags() == 0u &&
                          OtherD::flags() == (DmaFlag::complete | DmaFlag::half | DmaFlag::global));
            BdmaV1<C, 1>::bus_clock(false);
            ok = !BdmaV1<C, 1>::bus_clock() && OtherD::bus_clock() && Other::load(words(4, 200)) &&
                 wait([] { return Other::flag(DmaFlag::complete); }) && to_[200] == byte(0);
            BdmaV1<C, 1>::bus_clock(true);
            b.verdict("one runs with the other's gate closed", ok);
            quiet();
        } else {
            Desk::bench.skip("this part has one controller");
        }
    }

    // =============================================================================
    // p, q: what some chips add
    // =============================================================================

    /// What the driver told the chip's table, against the channels.
    template <uint8_t ch>
    static bool told() {
        return Desk::template told<1, ch>();
    }

    static void told_of() {
        if constexpr (C::dma_tells_running) {
            auto& b = Desk::bench;
            quiet();
            controllers([]<uint8_t n> {
                bool ok = true;
                channels<n>([&]<uint8_t ch> {
                    using Ch = BdmaV1Channel<C, n, ch>;
                    Transfer t = words(8);
                    t.config.memory_to_memory = false;
                    ok &= !Desk::template told<n, ch>() && Ch::prepare(t) && !Desk::template told<n, ch>();
                    ok &= Ch::enable(true) && Desk::template told<n, ch>();
                    ok &= Ch::enable(false) && !Desk::template told<n, ch>();
                    ok &= Ch::load(t) && Desk::template told<n, ch>();
                    Ch::stop();
                    ok &= !Desk::template told<n, ch>();
                    ok &= Ch::load(t) && Ch::prepare(t) && !Desk::template told<n, ch>();
                });
                Desk::bench.verdict("each channel by hand, up and down, controller ", digit(n), ok);
            });

            quiet();
            vector_ = &on_copy;
            Copy::arm();
            bool ok = !told<copy_channel>() && Copy::copy(at<uint32_t>(to_), static_cast<const uint32_t*>(at<uint32_t>(from_)), 8);
            ok &= wait([] { return !Copy::busy(); }) && !told<copy_channel>() && !Channel<copy_channel>::enabled();
            ok &= Copy::copy(at<uint32_t>(to_), static_cast<const uint32_t*>(const_cast<const void*>(Desk::reserved())), 8);
            ok &= wait([] { return !Copy::busy(); }) && !told<copy_channel>();
            Copy::arm(C::dma_level_copy, C::dma_irq_error);
            ok &= Copy::copy(at<uint32_t>(to_), static_cast<const uint32_t*>(at<uint32_t>(from_)), 8) &&
                  wait([] { return Copy::poll(); }) && !told<copy_channel>() && !Channel<copy_channel>::enabled();
            b.verdict("a copy: down when its end, its error or poll() is over", ok);

            quiet();
            ok = link(tempo());
            Port::ask_tx(false);
            ok &= !told<tx_channel>() && !told<rx_channel>() && Rx::start(std::span<uint8_t>(to_.data(), 8)) &&
                  Tx::start(std::span<const uint8_t>(from_.data(), 8)) && told<tx_channel>() && told<rx_channel>();
            Port::ask_tx(true);
            ok &= wait([] { return filled_ && !Tx::busy(); }) && !told<tx_channel>() && !TxCh::enabled();
            Rx::stop();
            ok &= !told<rx_channel>();
            Port::ask_tx(false);
            ok &= Tx::start(std::span<const uint8_t>(from_.data(), 8)) && told<tx_channel>() && Tx::abandon() &&
                  !told<tx_channel>();
            ok &= Rx::start(std::span<uint8_t>(to_.data(), 8)) && told<rx_channel>() && Rx::abandon() && !told<rx_channel>();
            b.verdict("a transport: the end of a run sent, abandon() and stop()", ok);

            vector_ = &on_loop;
            Loop::arm(Port::tx(), Port::tx_request());
            uint32_t faults = Loop::faults();
            ok = !told<tx_channel>() && Loop::start(from_.data(), 8) && told<tx_channel>();
            Loop::stop();
            ok &= !told<tx_channel>() && Loop::start(static_cast<const volatile uint8_t*>(Desk::reserved()), 8);
            Port::ask_tx(true);
            ok &= wait([&] { return Loop::faults() != faults; }) && !told<tx_channel>();
            Loop::stop();
            b.verdict("the player: stop(), and an error", ok);

            vector_ = &on_pong;
            Port::close();
            ok = Port::open(tempo());
            Port::drain();
            Tx::arm(Port::tx(), Port::tx_request());
            Pong::arm(Port::rx(), Port::rx_request());
            ok &= Pong::start(to_.data(), to_.data() + 32, 4) && told<rx_channel>();
            Port::ask_rx(true);
            Port::ask_tx(true);
            ok &= Tx::start(std::span<const uint8_t>(from_.data(), 8)) && wait([] { return Pong::stalled(); }) &&
                  !told<rx_channel>() && !RxCh::enabled();
            ok &= Pong::release() && told<rx_channel>();
            Pong::stop();
            ok &= !told<rx_channel>();
            faults = Pong::faults();
            Pong::arm(const_cast<volatile void*>(Desk::reserved()), Port::rx_request());
            ok &= Pong::start(to_.data(), to_.data() + 32, 4) && Tx::start(std::span<const uint8_t>(from_.data(), 1)) &&
                  wait([&] { return Pong::faults() != faults; }) && !told<rx_channel>();
            Pong::stop();
            b.verdict("the two buffers: both held, stop(), and an error", ok);
        }
        quiet();
    }

    static void across_a_page() {
        if constexpr (C::template dma_page_bytes<1>() != 0u) {
            auto& b = Desk::bench;
            constexpr uint32_t page = C::template dma_page_bytes<1>();
            const uint8_t* const edge = Desk::across();
            uint8_t* const at_edge = const_cast<uint8_t*>(edge);   // for what is refused before anything is written
            quiet();
            b.equals("the desk's address is a page's end", C::dma_address(edge) % page, 0u);

            // Eight words from `from`, as the core reads them.
            const auto moves = [](auto channel, const uint8_t* from, bool fixed) {
                using Ch = decltype(channel);
                fill();
                Transfer t = words(8);
                t.peripheral = const_cast<uint8_t*>(from);
                t.config.peripheral_increment = !fixed;
                bool ok = Ch::Of::load(t) && wait([] { return Ch::Of::flag(DmaFlag::complete); });
                fence();
                for (size_t i = 0; i < 32u; ++i) {
                    ok &= to_[i] == from[fixed ? i % 4u : i];
                }
                return ok;
            };
            Transfer t = words(8);
            t.peripheral = at_edge - 16;
            bool ok = !One::prepare(t) && !One::load(t) && !One::enabled();
            t.peripheral = at_edge - 28;
            ok &= !One::prepare(t);
            t = words(8);
            t.memory = at_edge - 28;
            ok &= !One::prepare(t) && !One::enabled();
            b.verdict("prepare() refuses a block that crosses it, by either end", ok);
            // Eight items, a byte wide at one end and a word at the other:
            // each end reaches as far as its own width takes it.
            const auto unequal = [at_edge](uint32_t before, DmaWidth source, DmaWidth target, bool target_there) {
                Transfer u = words(8);
                (target_there ? u.memory : u.peripheral) = at_edge - before;
                u.config.peripheral_width = source;
                u.config.memory_width = target;
                return One::prepare(u);
            };
            ok = unequal(8, DmaWidth::byte, DmaWidth::word, false) && !unequal(8, DmaWidth::word, DmaWidth::byte, false) &&
                 unequal(8, DmaWidth::word, DmaWidth::byte, true) && !unequal(8, DmaWidth::byte, DmaWidth::word, true);
            b.verdict("each end by its own width", ok);
            b.verdict("one that ends there moves", moves(Of1<1>{}, edge - 32, false));
            b.verdict("and one that begins there", moves(Of1<1>{}, edge, false));
            b.verdict("and one cell before it, read eight times", moves(Of1<1>{}, edge - 4, true));

            quiet();
            vector_ = &on_copy;
            Copy::arm();
            uint32_t* const dst = at<uint32_t>(to_);
            const uint32_t* const crossing = reinterpret_cast<const uint32_t*>(edge - 28);
            ok = !Copy::copy(dst, crossing, 8) && !Copy::busy() &&
                 !Copy::copy(const_cast<uint32_t*>(crossing), static_cast<const uint32_t*>(at<uint32_t>(from_)), 8) &&
                 !Copy::fill(const_cast<uint32_t*>(crossing), static_cast<const uint32_t*>(at<uint32_t>(from_)), 8) && !Copy::busy();
            fill();
            ok &= Copy::fill(dst, reinterpret_cast<const uint32_t*>(edge - 4), 8) &&
                  wait([] { return !Copy::busy(); }) && to_[0] == edge[-4] && to_[31] == edge[-1];
            Copy::stop();
            b.verdict("the copy engine refuses it, source or target, and fills from a cell before it", ok);

            ok = link(tempo());
            Port::ask_tx(false);
            Port::ask_rx(false);
            const std::span<const uint8_t> run(edge - 7, 8);
            ok &= !Tx::start(run) && !Tx::busy() && Tx::claim() && !Tx::launch(run) &&
                  Tx::launch(std::span<const uint8_t>(edge - 8, 8));
            Tx::stop();
            ok &= !Rx::start(std::span<uint8_t>(at_edge - 7, 8)) && Rx::idle();
            RingRx::arm(Port::rx(), Port::rx_request(), *reinterpret_cast<uint8_t(*)[ring_size]>(at_edge - ring_size + 1));
            ok &= !RingRx::start() && RingRx::idle();
            RingRx::arm(Port::rx(), Port::rx_request(), ring_);
            Rx::arm(Port::rx(), Port::rx_request());
            b.verdict("the engines of a transport refuse a run or a ring that crosses it", ok);

            Loop::arm(Port::tx(), Port::tx_request());
            ok = !Loop::start(edge - 7, 8) && !Loop::running() && Loop::start(edge - 8, 8);
            Loop::stop();
            Pong::arm(Port::rx(), Port::rx_request());
            ok &= !Pong::start(at_edge - 7, to_.data(), 8) && !Pong::start(to_.data(), at_edge - 7, 8) && !Pong::running();
            Pong::stop();
            b.verdict("and so do the player and the two buffers", ok);

            if constexpr (two_controllers && C::template dma_page_bytes<2>() == 0u) {
                BdmaV1<C, 2>::bus_clock(true);
                b.verdict("the second controller, which has no such page, moves it whole", moves(Of2<1>{}, edge - 16, false));
            }
        }
        quiet();
    }
    template <uint8_t ch>
    struct Of1 {
        using Of = BdmaV1Channel<C, 1, ch>;
    };
    template <uint8_t ch>
    struct Of2 {
        using Of = BdmaV1Channel<C, 2, ch>;
    };
};

} // namespace brio
