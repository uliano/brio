/*
 * bxcan_suite.hpp
 *
 * The test suite of ST's bxCAN (brio/st/bxcan.hpp): one set of letters for
 * every chip that carries the block, and for its model on a PC. It judges
 * the driver against the block's description, the manual's (RM0090 chapter
 * 32, the same text as RM0390's 30) and the registers'
 * (brio/st/regs/bxcan.hpp), and it judges nothing else: not the core that
 * runs it, not its compiler, not the family's other drivers. So a chip runs
 * it once for the version, and a second chip with the same block needs it
 * only to prove its table.
 *
 * NO WIRE is needed for most of it. In loop-back a node hears its own frames
 * inside the chip, but leaving initialization mode still takes eleven
 * recessive bits on the receive pad, and the pad's own pull-up gives them.
 * The same pull is the bus of the error machine: up, a line on which nothing
 * answers; down, one stuck dominant. Nothing may be connected to the receive
 * pads the desk names, but for the jumpers of the next paragraph.
 *
 * TWO NODES need two instances on one wire. The four pads of a pair joined
 * by jumpers are a bus with no transceiver: the transmit pads open drain, a
 * pull-up on the wire, and dominant wins. A desk that has the pads names
 * them; the letters look for the jumpers first and are skipped without them.
 *
 * THE DESK is the type the suite is a template over, everything that is not
 * the block:
 *
 *     struct Desk {
 *         using Chip = ...;                  // the chip's table of the block (BxcanChip)
 *         using Clock = ...;                 // the program's clock, running, and
 *         static constexpr Clock clock{};    // one object of it
 *         static constexpr uint32_t can_hz;  // the rate of the block's bus clock
 *         static constexpr Chip::PinSel rx{...};         // instance 1's receive pad
 *         static constexpr Chip::PinSel tx{...};         // its transmit pad, an invalid one for none
 *         static constexpr Chip::PinSel second_rx{...};  // instance 2's, where the chip has one
 *         static constexpr Chip::PinSel second_tx{...};
 *         static constexpr uint32_t bus_hz;  // the rate of the letters of two nodes, 0 without them
 *         static constexpr Chip::PinPull pull_up, pull_down;
 *         static uint32_t cycles();          // a counter at Clock::hz, 32 bits
 *         static void idle();                // one turn of a wait with no register in it
 *         static void clear_pending(Chip::Irq);
 *         using Console = ...;               // where print() goes
 *         static inline TestBench<...> bench;
 *     };
 *
 * The program binds Suite::on_tx(), on_rx(fifo) and on_sce() to instance 1's
 * four vectors, calls Suite::letters() once and drives the bench's menu.
 *
 * HOW A VERDICT STAYS INDEPENDENT OF THE CORE. No letter needs the core to
 * be quick: at most three frames wait anywhere until they are read. An
 * instant read with the core's counter is a pair, the last look that did not
 * see it and the first that did, and a verdict on a time asks whether its
 * bounds meet the two pairs; a slow core makes the pairs wide and never the
 * answer wrong. A frame's length is counted between two requests' ends, so
 * neither the request nor the bus's idle time is in it, and is held against
 * the number of bits the standard's stuffing rule gives (length_of()). What
 * the manual says nothing about is printed and fails nothing.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <array>
#include <initializer_list>
#include <optional>

#include "st/bxcan.hpp"
#include "util/print.hpp"
#include "util/register.hpp"

#include "suite_tools.hpp"

namespace brio {

template <typename Desk>
class BxcanSuite : SuiteTools<Desk> {
    using Tools = SuiteTools<Desk>;
    using Tools::pause;
    using Tools::say;
    using Tools::settle;
    using Tools::wait;
    using Tools::word;

    using C = typename Desk::Chip;
    using R = BxcanRegs;
    using Can = Bxcan<C, 1>;

    static constexpr bool has_tx = Desk::tx.valid();
    static constexpr bool has_second = C::template present<2>();

    // ---- the timings, off the desk's clock ------------------------------------

    static constexpr CanTiming timing_at(uint32_t hz) {
        for (const uint16_t sample : {875, 800, 750}) {
            const CanTiming t = can_timing_for(Desk::can_hz, hz, sample);
            if (can_timing_valid(t)) {
                return t;
            }
        }
        return {};
    }
    static constexpr CanTiming fast = timing_at(1'000'000);
    static constexpr CanTiming slow = timing_at(125'000);
    static_assert(can_timing_valid(fast) && can_timing_valid(slow), "the clock gives 1 Mbit/s and 125 kbit/s");

    static constexpr uint32_t clocks_per_bit(const CanTiming& t) {
        return static_cast<uint32_t>(t.brp) * can_timing_quanta(t);
    }
    /// `n` bit times in cycles of the desk's counter.
    static constexpr uint32_t bits(uint32_t n, const CanTiming& t = fast) {
        return static_cast<uint32_t>(static_cast<uint64_t>(n) * clocks_per_bit(t) * Desk::Clock::hz / Desk::can_hz);
    }
    /// Longer than any frame and what separates it from the next: 128 bits
    /// with an extended identifier and eight bytes, a stuff bit for every
    /// four of the 118 before the delimiter at the most, three between.
    static constexpr uint32_t frame_time = 170;

public:
    BxcanSuite() = delete;

    static void letters() {
        auto& b = Desk::bench;
        b.letter('a', "the registers of every instance", registers);
        b.letter('b', "the driver's verbs: what each writes, and what it refuses", verbs);
        b.letter('c', "the modes: initialization, normal, sleep, the master reset", modes);
        b.letter('d', "the bit timing: the search, and the length of a bit", timing);
        b.letter('e', "frames: every length, both identifiers, the mailboxes' words", frames);
        b.letter('f', "how long a frame is, bit by bit", lengths);
        b.letter('g', "the filters: four shapes, the match index, priority, the window", filters);
        b.letter('h', "the transmit mailboxes: two orders, abort", transmit);
        b.letter('i', "the receive FIFOs: full, overrun, both policies", fifos);
        b.letter('j', "the four vectors", interrupts);
        b.letter('k', "silent mode, and the transmit pad", silent);
        b.letter('l', "errors on a line that answers nothing, and the ways back", errors);
        if constexpr (C::time_triggered_works) {
            b.letter('m', "the time stamps", stamps);
        }
        if constexpr (has_second) {
            b.letter('n', "the second instance and the banks the two share", second);
            if constexpr (Desk::bus_hz != 0u) {
                b.letter('o', "two nodes: frames both ways, and arbitration", two_nodes);
                b.letter('p', "a node alone, and a node that only listens", listeners);
            }
        }
    }

    // ---- the vectors of instance 1 ---------------------------------------------

    static void on_tx() {
        const auto e = Can::tx_isr();
        for (const CanTxResult& r : e.mailbox) {
            completed_ = completed_ + (r.completed ? 1u : 0u);
            sent_ = sent_ + (r.ok ? 1u : 0u);
        }
        enter(tx_line, Can::tx_irq());
    }
    static void on_rx(uint8_t fifo) {
        const auto e = Can::rx_isr(fifo);
        full_ = full_ + (e.full ? 1u : 0u);
        overrun_ = overrun_ + (e.overrun ? 1u : 0u);
        if (drain_) {
            for (uint8_t i = 0; i < e.pending; ++i) {
                const auto f = Can::receive(fifo);
                if (f && f->id == expected_) {
                    expected_ = expected_ + 1u;
                }
            }
        }
        enter(static_cast<uint8_t>(rx_line + fifo), Can::rx_irq(fifo));
    }
    static void on_sce() {
        const auto e = Can::sce_isr();
        status_ = status_ | (e.error ? 1u : 0u) | (e.wakeup ? 2u : 0u) | (e.sleep_ack ? 4u : 0u) |
                  (e.warning ? 8u : 0u) | (e.passive ? 16u : 0u) | (e.bus_off ? 32u : 0u) |
                  (e.last_error == CanError::bit_dominant ? 64u : 0u) |
                  // A state named a whole error, eight, before its limit.
                  (!e.bus_off && ((e.warning && e.tec < 88u) || (e.passive && e.tec < 120u)) ? 128u : 0u);
        counted_ = e.tec;
        received_ = e.rec;
        enter(sce_line, Can::sce_irq());
    }

private:
    static constexpr uint8_t tx_line = 0;
    static constexpr uint8_t rx_line = 1;
    static constexpr uint8_t sce_line = 3;
    static inline volatile uint32_t entries_[4] = {};
    static inline volatile uint32_t completed_ = 0;
    static inline volatile uint32_t sent_ = 0;
    static inline volatile uint32_t full_ = 0;
    static inline volatile uint32_t overrun_ = 0;
    static inline volatile uint32_t expected_ = 0;   ///< the identifier the next frame drained has
    static inline volatile bool drain_ = false;
    static inline volatile uint32_t status_ = 0;
    static inline volatile uint8_t counted_ = 0;    ///< TEC as on_sce() last had it
    static inline volatile uint8_t received_ = 0;   ///< and REC

    /// A line whose cause its body does not clear would never let the letter
    /// go on: it is closed after more entries than any verdict asks for.
    static void enter(uint8_t line, typename C::Irq irq) {
        entries_[line] = entries_[line] + 1u;
        if (entries_[line] > 100u) {
            C::Interrupts::disable(irq);
        }
    }

    // =============================================================================
    // The tools
    // =============================================================================

    static constexpr std::array<typename C::Irq, 4> lines() {
        return {Can::tx_irq(), Can::rx_irq(0), Can::rx_irq(1), Can::sce_irq()};
    }
    static void open_lines() {
        for (const auto line : lines()) {
            Desk::clear_pending(line);
            C::Interrupts::enable(line);
        }
    }
    static void close_lines() {
        for (const auto line : lines()) {
            C::Interrupts::disable(line);
        }
    }
    static void forget() {
        for (uint8_t i = 0; i < 4u; ++i) {
            entries_[i] = 0;
        }
        completed_ = 0;
        sent_ = 0;
        full_ = 0;
        overrun_ = 0;
        expected_ = 0;
        status_ = 0;
        counted_ = 0;
        received_ = 0;
        drain_ = false;
    }
    static uint32_t entries() { return entries_[0] + entries_[1] + entries_[2] + entries_[3]; }

    /// Nothing of the last letter left: lines closed, every instance reset,
    /// pads free.
    static void quiet() {
        close_lines();
        C::template Pad<Desk::rx>::release();
        if constexpr (has_tx) {
            C::template Pad<Desk::tx>::release();
        }
        Can::clock(true);
        Can::reset_block();
        if constexpr (has_second) {
            using Other = Bxcan<C, 2>;
            C::template Pad<Desk::second_rx>::release();
            if constexpr (Desk::second_tx.valid()) {
                C::template Pad<Desk::second_tx>::release();
            }
            Other::clock(true);
            Other::reset_block();
            Other::clock(false);
        }
        forget();
    }
    template <typename Node>
    static bool window(const CanFilter& f) {
        return Node::filter_init(true) && Node::filter(f) && Node::filter_init(false);
    }
    /// Instance 1 reset, configured and still in initialization mode, every
    /// frame admitted to FIFO 0, its receive pad held recessive.
    static bool prepare(const CanOptions& o = {}, const CanTiming& t = fast, bool loopback = true, bool silent = true) {
        quiet();
        Can::template claim_rx_pad<Desk::rx>(Desk::pull_up);
        settle();
        // The reset came with nobody holding the receive line, and the block
        // it leaves asleep takes what it sees there for a start of frame.
        Can::clear_wakeup_flag();
        return Can::init_mode(true) && Can::options(o) && Can::timing(t, loopback, silent) &&
               window<Can>(can_filter_accept_all(0));
    }
    static bool up(const CanOptions& o = {}, const CanTiming& t = fast, bool loopback = true, bool silent = true) {
        // start() gives up after a count of its own reads, which a quick core
        // spends before eleven of the longest bits have gone; the mode comes
        // all the same.
        const bool ok = prepare(o, t, loopback, silent) &&
                        (Can::start() || wait([] { return Can::in_normal(); }, bits(20, t)));
        if (!ok) {
            Desk::bench.verdict("the block comes up", false);
        }
        return ok;
    }

    /// A data frame whose every byte is told from its neighbours.
    static CanFrame make(uint32_t id, uint8_t length, uint32_t salt = 0, bool extended = false) {
        CanFrame f{};
        f.id = id;
        f.extended = extended;
        f.length = length;
        for (uint8_t i = 0; i < length; ++i) {
            f.data[i] = static_cast<uint8_t>(word(salt * 8u + i) >> 8);
        }
        return f;
    }
    static CanFrame ask(uint32_t id, uint8_t length, bool extended = false) {
        CanFrame f{};
        f.id = id;
        f.extended = extended;
        f.length = length;
        f.remote = true;
        return f;
    }
    /// What went out is what came in, the receiver's own fields apart.
    static bool same(const CanFrame& sent, const CanFrame& got) {
        bool ok = got.id == sent.id && got.extended == sent.extended && got.remote == sent.remote &&
                  got.length == sent.length;
        for (uint8_t i = 0; i < (sent.remote ? 0u : sent.length); ++i) {
            ok = ok && got.data[i] == sent.data[i];
        }
        return ok;
    }
    /// Two bit times. What the block changes on one occasion - a request's
    /// end, a FIFO's count, a flag, a counter - it need not change in one
    /// clock, and the manual gives no order: a letter that has seen one of
    /// them lets this pass before it reads another. The next frame is three
    /// bits away at the least.
    static void beat(const CanTiming& t = fast) { pause(bits(2, t)); }
    template <typename Node = Can>
    static bool ended(uint8_t mb, uint32_t limit = 2u * frame_time, const CanTiming& t = fast) {
        const bool came = wait([mb] { return Node::result(mb).completed; }, bits(limit, t));
        beat(t);
        return came;
    }
    /// Send one frame and see it through.
    template <typename Node = Can>
    static bool send(const CanFrame& f, const CanTiming& t = fast) {
        const auto mb = Node::transmit(f);
        const bool ok = mb && ended<Node>(*mb, 2u * frame_time, t) && Node::result(*mb).ok;
        return ok && Node::clear_result(*mb);
    }
    /// Send one frame to itself, and take it out again.
    static bool loop(const CanFrame& f, const CanTiming& t = fast) {
        if (!send(f, t) || Can::pending(0) != 1u) {
            return false;
        }
        const auto got = Can::receive(0);
        return got && same(f, *got) && Can::pending(0) == 0u;
    }

    // ---- instants ---------------------------------------------------------------

    /// When something happened, on the desk's counter: after `before`, not
    /// after `seen`.
    struct Edge {
        bool came = false;
        uint32_t before = 0;
        uint32_t seen = 0;
    };
    /// Something this program does.
    template <typename Act>
    static Edge act(Act what) {
        Edge e{};
        e.before = Desk::cycles();
        e.came = what();
        e.seen = Desk::cycles();
        return e;
    }
    /// Something it waits for, `cycles` at the most. What stood already at
    /// the first look has no instant.
    template <typename Cond>
    static Edge edge(Cond cond, uint32_t cycles) {
        Edge e{};
        const uint32_t from = Desk::cycles();
        bool looked = false;
        for (;;) {
            const uint32_t look = Desk::cycles();
            if (cond()) {
                e.seen = Desk::cycles();
                e.came = looked;
                return e;
            }
            looked = true;
            e.before = look;
            if (look - from > cycles) {
                return e;
            }
            Desk::idle();
        }
    }
    /// Whether `b` came between `least` and `most` bit times after `a`, as far
    /// as the two pairs can tell.
    static bool apart(const Edge& a, const Edge& b, uint32_t least, uint32_t most, const CanTiming& t = fast) {
        const uint32_t lo = b.before - a.seen;
        const uint32_t hi = b.seen - a.before;
        const bool ok = a.came && b.came && (lo > 0x7FFF'FFFFuL || lo <= bits(most, t)) && hi >= bits(least, t);
        if (!ok || least != most) {
            say("between ", lo > 0x7FFF'FFFFuL ? 0u : lo / bits(1, t), " and ", hi / bits(1, t) + 1u,
                " bit times, asked ", least, " to ", most, a.came && b.came ? "" : ", and one of the two did not come");
        }
        return ok;
    }

    // ---- the length of a frame on the wire ----------------------------------------

    /// ISO 11898-1's arithmetic: the bits from the start of frame to the end
    /// of the end of frame. Up to the end of the checksum five equal bits are
    /// followed by a sixth of the other kind.
    static uint32_t length_of(const CanFrame& f) {
        struct Counter {
            uint32_t n = 0;
            uint32_t sum = 0;
            uint8_t run = 0;
            bool last = true;
            void put(uint32_t value, uint8_t width, bool summed = true) {
                for (uint8_t i = width; i > 0u; --i) {
                    const bool bit = ((value >> (i - 1u)) & 1u) != 0u;
                    stuff();
                    ++n;
                    run = bit == last ? static_cast<uint8_t>(run + 1u) : uint8_t{1};
                    last = bit;
                    if (summed) {
                        const bool top = ((sum >> 14) & 1u) != static_cast<uint32_t>(bit);
                        sum = ((sum << 1) & 0x7FFFu) ^ (top ? 0x4599u : 0u);
                    }
                }
            }
            void stuff() {
                if (run == 5u) {
                    ++n;
                    last = !last;
                    run = 1;
                }
            }
        };
        Counter c{};
        c.put(0, 1);
        if (f.extended) {
            c.put(f.id >> 18, 11);
            c.put(3, 2);                       // SRR and IDE
            c.put(f.id & 0x3FFFFu, 18);
            c.put(f.remote ? 1u : 0u, 1);
        } else {
            c.put(f.id, 11);
            c.put(f.remote ? 1u : 0u, 1);
            c.put(0, 1);                       // IDE
        }
        c.put(0, f.extended ? 2 : 1);          // the reserved bits
        c.put(f.length, 4);
        for (uint8_t i = 0; i < (f.remote ? 0u : f.length); ++i) {
            c.put(f.data[i], 8);
        }
        const uint32_t sum = c.sum;
        c.put(sum, 15, false);
        c.stuff();
        return c.n + 1u + 1u + 1u + 7u;        // two delimiters, the acknowledge, the end of frame
    }
    /// The time from one request's end to the next one's, the two sent one
    /// after the other: the second frame's length and the three bits between
    /// them. The block runs in request order.
    static bool follows(const CanFrame& first, const CanFrame& then, const CanTiming& t) {
        const auto a = Can::transmit(first);
        const auto b = Can::transmit(then);
        if (!a || !b) {
            return false;
        }
        const Edge one = edge([a] { return Can::result(*a).completed; }, bits(2u * frame_time, t));
        const Edge two = edge([b] { return Can::result(*b).completed; }, bits(2u * frame_time, t));
        beat(t);
        const uint32_t due = length_of(then) + 3u;
        const bool ok = apart(one, two, due, due, t) && Can::result(*a).ok && Can::result(*b).ok;
        (void)Can::clear_result(*a);
        (void)Can::clear_result(*b);
        const auto x = Can::receive(0);
        const auto y = Can::receive(0);
        return ok && x && y && same(first, *x) && same(then, *y);
    }

    // =============================================================================
    // a - the registers
    // =============================================================================

    /// What a reset leaves undefined (32.9.3, 32.9.4): the mailboxes, but for
    /// TXRQ, and the banks' values.
    static constexpr bool undefined(const Register& r) {
        return (r.offset >= R::Tir::reg.offset && r.offset < R::Fmr::reg.offset) || r.offset >= R::Fr1::reg.offset;
    }
    template <uint8_t n>
    static void registers_of(const char* name) {
        using Node = Bxcan<C, n>;
        auto& bench = Desk::bench;
        constexpr bool owner = Node::filter_master == n;
        Node::clock(true);
        Node::template claim_rx_pad<(n == 1u ? Desk::rx : Desk::second_rx)>(Desk::pull_up);
        settle();
        Node::reset_block();
        auto* const base = reinterpret_cast<typename C::Word*>(&Node::regs());
        bool resets = true;
        for (const Register& r : R::registers) {
            if (undefined(r) || (r.offset >= R::Fmr::reg.offset && !owner)) {
                continue;
            }
            for (uint8_t copy = 0; copy < r.repeat.count; ++copy) {
                uint32_t v = base[(r.offset + copy * r.repeat.stride) / 4u];
                // The block is asleep and its receive line wakes with it: an edge the
                // reset itself makes there is the pad's word and not the register's.
                if (r.offset == R::Msr::reg.offset && (v & R::Msr::wkui) != 0u) {
                    say("the reset leaves WKUI set");
                    v &= ~R::Msr::wkui.mask;
                }
                if (v != r.reset) {
                    say(r.name, " after the reset ", hex(v), " for ", hex(r.reset));
                    resets = false;
                }
            }
        }
        for (uint8_t mb = 0; mb < R::mailboxes; ++mb) {
            resets = resets && (Node::regs().tx[mb].TIR & R::Tir::txrq) == 0u;
        }
        bench.verdict(name, ": every register reads its reset value after the RCC's reset", resets);

        const auto holds = [](typename C::Word& w, uint32_t mask, uint32_t rest = 0) {
            bool ok = true;
            const uint32_t patterns[] = {mask, 0, 0x5555'5555u & mask, 0xAAAA'AAAAu & mask};
            for (const uint32_t v : patterns) {
                w = v | rest;
                const uint32_t back = w;
                ok = ok && (back & mask) == v;
            }
            return ok;
        };
        bool ok = Node::init_mode(true);
        ok = holds(Node::regs().BTR, R::Btr::reg.bits(Access::rw)) && ok;
        // Every enable, with none of the flags they go with standing.
        ok = holds(Node::regs().IER, R::Ier::reg.bits(Access::rw)) && ok;
        const uint32_t options = R::Mcr::reg.bits(Access::rw) & ~(R::Mcr::inrq | R::Mcr::sleep) &
                                 ~(C::time_triggered_works ? 0u : R::Mcr::ttcm);
        ok = holds(Node::regs().MCR, options, R::Mcr::inrq) && ok;
        bench.verdict(name, ": in initialization mode MCR, IER and BTR hold a one and a zero in every bit", ok);
        ok = true;
        for (uint8_t mb = 0; mb < R::mailboxes; ++mb) {
            auto& box = Node::regs().tx[mb];
            ok = holds(box.TIR, R::Tir::reg.bits(Access::rw)) && holds(box.TDTR, R::Tdtr::dlc | R::Tdtr::tgt) &&
                 holds(box.TDLR, ~0u) && holds(box.TDHR, ~0u) && ok;
        }
        bench.verdict(name, ": so do the three empty mailboxes", ok);
        if constexpr (owner && Node::filter_banks != 0u) {
            constexpr uint32_t banks = (1uL << Node::filter_banks) - 1u;
            auto& f = Node::filter_regs();
            ok = Node::filter_init(true);
            ok = holds(f.FM1R, banks) && holds(f.FS1R, banks) && holds(f.FFA1R, banks) && holds(f.FA1R, banks) && ok;
            for (uint8_t b = 0; b < Node::filter_banks; ++b) {
                ok = holds(f.bank[b].FR1, ~0u) && holds(f.bank[b].FR2, ~0u) && ok;
            }
            bench.verdict(name, ": and with FINIT set the filters' registers, every bank", ok);
        }
        Node::reset_block();
    }
    static void registers() {
        quiet();
        registers_of<1>("CAN1");
        if constexpr (has_second) {
            registers_of<2>("CAN2");
        }
        quiet();
    }

    // =============================================================================
    // b - the verbs
    // =============================================================================

    static bool same_options(const CanOptions& a, const CanOptions& b) {
        return a.time_triggered == b.time_triggered && a.auto_bus_off == b.auto_bus_off &&
               a.auto_wakeup == b.auto_wakeup && a.no_retransmit == b.no_retransmit &&
               a.fifo_locked == b.fifo_locked && a.tx_fifo_priority == b.tx_fifo_priority &&
               a.debug_freeze == b.debug_freeze;
    }
    static bool same_timing(const CanTiming& a, const CanTiming& b) {
        return a.brp == b.brp && a.ts1 == b.ts1 && a.ts2 == b.ts2 && a.sjw == b.sjw;
    }
    static bool same_filter(const std::optional<CanFilter>& got, const CanFilter& f) {
        return got && got->bank == f.bank && got->scale == f.scale && got->mode == f.mode && got->fifo == f.fifo &&
               got->r1 == f.r1 && got->r2 == f.r2 && got->active == f.active;
    }
    static void verbs() {
        auto& bench = Desk::bench;
        quiet();
        // A recessive line, or a block asleep given AWUM may wake.
        Can::template claim_rx_pad<Desk::rx>(Desk::pull_up);
        settle();
        using M = R::Mcr;
        Can::clock(false);
        bool ok = !Can::clock() && !Can::filter_clock();
        Can::filter_clock(true);
        ok = ok && Can::clock();
        Can::filter_clock(false);
        ok = ok && !Can::clock();
        Can::clock(true);
        bench.verdict("the clock gate opens and shuts, and is the filters' gate too", ok && Can::filter_clock());

        ok = Can::options({.auto_wakeup = true}) &&
             (Can::regs().MCR & (R::Mcr::sleep | R::Mcr::awum)) == (R::Mcr::sleep | R::Mcr::awum);
        bench.verdict("options given to a block asleep leave it asleep", ok);
        ok = Can::init_mode(true);
        struct Option {
            CanOptions o;
            uint32_t bit;
        };
        static constexpr Option each[] = {{{.debug_freeze = false}, 0},
                                          {{.auto_bus_off = true, .debug_freeze = false}, M::abom},
                                          {{.auto_wakeup = true, .debug_freeze = false}, M::awum},
                                          {{.no_retransmit = true, .debug_freeze = false}, M::nart},
                                          {{.fifo_locked = true, .debug_freeze = false}, M::rflm},
                                          {{.tx_fifo_priority = true, .debug_freeze = false}, M::txfp},
                                          {{}, M::dbf}};
        for (const Option& e : each) {
            ok = Can::options(e.o) && Can::regs().MCR == (M::inrq | e.bit) && same_options(Can::options(), e.o) && ok;
        }
        bench.verdict("each option writes its own bit of MCR and reads back, and the mode asked for stays", ok);
        const CanOptions triggered{.time_triggered = true};
        ok = Can::options({.auto_bus_off = true});
        const bool took = Can::options(triggered);
        bench.verdict("the time-triggered mode is taken where it works, and refused whole where it does not",
                      ok && took == Can::time_triggered_supported() && Can::options().time_triggered == took &&
                          Can::options().auto_bus_off != took);
        ok = Can::options({});

        ok = Can::timing(fast, true, false) && Can::loopback() && !Can::silent() && same_timing(Can::timing(), fast) && ok;
        ok = Can::timing(slow, false, true) && !Can::loopback() && Can::silent() && same_timing(Can::timing(), slow) && ok;
        constexpr CanTiming widest{1024, 16, 8, 4};
        constexpr CanTiming uneven{0x155, 6, 3, 2};
        ok = Can::timing(widest) && Can::regs().BTR == 0x037F'03FFu && same_timing(Can::timing(), widest) && ok;
        ok = Can::timing(uneven) && Can::regs().BTR == 0x0125'0154u && same_timing(Can::timing(), uneven) && ok;
        bench.verdict("BTR holds each field one less than what it counts, and the two test modes", ok);
        ok = !Can::timing({}) && !Can::timing({1025, 16, 8, 4}) && !Can::timing({1, 17, 2, 2}) &&
             !Can::timing({1, 2, 9, 2}) && !Can::timing({1, 16, 8, 5}) && !Can::timing({1, 16, 1, 2}) &&
             same_timing(Can::timing(), uneven);
        bench.verdict("a timing that does not fit is refused and nothing written", ok);

        static constexpr CanInterrupt every[] = {
            CanInterrupt::tx_mailbox_empty, CanInterrupt::fifo0_pending, CanInterrupt::fifo0_full,
            CanInterrupt::fifo0_overrun,    CanInterrupt::fifo1_pending, CanInterrupt::fifo1_full,
            CanInterrupt::fifo1_overrun,    CanInterrupt::error_warning, CanInterrupt::error_passive,
            CanInterrupt::bus_off,          CanInterrupt::last_error_code, CanInterrupt::error,
            CanInterrupt::wakeup,           CanInterrupt::sleep_ack};
        ok = true;
        uint32_t all = 0;
        for (const CanInterrupt i : every) {
            ok = ok && !Can::interrupt(i);
            Can::interrupt(i, true);
            all |= static_cast<uint32_t>(i);
            ok = ok && Can::interrupt(i) && Can::regs().IER == all;
        }
        ok = ok && all == R::Ier::reg.bits(Access::rw);
        Can::interrupt(CanInterrupt::error, false);
        ok = ok && !Can::interrupt(CanInterrupt::error) &&
             Can::regs().IER == (all & ~static_cast<uint32_t>(CanInterrupt::error));
        Can::interrupts_off();
        bench.verdict("each interrupt's enable goes on and off by itself, and all of them at once",
                      ok && Can::regs().IER == 0u);

        // The filters' window.
        ok = Can::filter_initializing() && Can::filter_init(false) && !Can::filter_initializing() &&
             Can::filter_init(true) && Can::filter_initializing();
        const uint8_t last = static_cast<uint8_t>(Can::bank_limit() - 1u);
        ok = ok && Can::first_bank() == 0u && Can::bank_ok(0) && Can::bank_ok(last) && !Can::bank_ok(Can::bank_limit());
        const CanFilter a{0, CanFilterScale::single32, CanFilterMode::mask, 1, 0x1234'5678u, 0x9ABC'DEF0u, true};
        const CanFilter b{last, CanFilterScale::dual16, CanFilterMode::list, 0, 0x0F0F'1111u, 0x3333'7777u, false};
        ok = ok && Can::filter(a) && Can::filter(b) && same_filter(Can::filter(uint8_t{0}), a) &&
             same_filter(Can::filter(last), b) && Can::filter_active(0) && !Can::filter_active(last);
        bench.verdict("a bank reads back the scale, the mode, the FIFO, the values and whether it is in use", ok);
        CanFilter wrong = a;
        wrong.fifo = 2;
        ok = !Can::filter(wrong);
        wrong = a;
        wrong.bank = Can::bank_limit();
        ok = ok && !Can::filter(wrong) && !Can::filter(Can::bank_limit()) && !Can::filter_active(Can::bank_limit(), true) &&
             !Can::filter_active(Can::bank_limit()) && same_filter(Can::filter(uint8_t{0}), a) &&
             same_filter(Can::filter(last), b);
        bench.verdict("a FIFO or a bank that is not the instance's is refused", ok);
        ok = Can::filter_active(last, true) && Can::filter_active(last) && Can::filter_active(0) &&
             Can::filter_active(0, false) && !Can::filter_active(0) && Can::filter_active(last) && Can::filters_off() &&
             !Can::filter_active(last) && Can::regs().FA1R == 0u;
        bench.verdict("a bank goes in and out of use by itself, and all of them at once", ok);

        CanFilter off = a;
        off.active = false;
        ok = Can::filter(a) && Can::filter(off) && same_filter(Can::filter(uint8_t{0}), off);
        bench.verdict("a bank in use written as one out of use is one", ok);

        // Outside the window: the shape stays shut, the two values open.
        ok = Can::filter(a) && Can::filter_init(false);
        CanFilter other = a;
        other.scale = CanFilterScale::dual16;
        ok = ok && !Can::filter(other);
        other = a;
        other.mode = CanFilterMode::list;
        ok = ok && !Can::filter(other);
        other = a;
        other.fifo = 0;
        ok = ok && !Can::filter(other) && same_filter(Can::filter(uint8_t{0}), a);
        bench.verdict("with FINIT clear another shape for a bank is refused and the bank stays as it was", ok);
        other = a;
        other.r1 = 0x0123'4567u;
        other.r2 = 0x89AB'CDEFu;
        ok = Can::filter(other) && same_filter(Can::filter(uint8_t{0}), other);
        other.active = false;
        ok = ok && Can::filter(other) && same_filter(Can::filter(uint8_t{0}), other) && !Can::filter_initializing();
        bench.verdict("and new values for the same shape are taken", ok);

        // A frame no mailbox can hold, and mailboxes and FIFOs that are not there.
        ok = Can::timing(fast, true, true) && window<Can>(can_filter_accept_all(0));
        CanFrame bad = make(0x800, 1);
        ok = ok && !Can::transmit(bad);
        bad = make(0x2000'0000u, 1, 0, true);
        ok = ok && !Can::transmit(bad);
        bad = make(1, 8);
        bad.length = 9;
        ok = ok && !Can::transmit(bad) && Can::free_mailboxes() == 3u;
        bench.verdict("a frame with too wide an identifier or a ninth byte is refused", ok);
        ok = !Can::mailbox_empty(3) && !Can::lowest_priority(3) && !Can::abort(3) && !Can::clear_result(3) &&
             !Can::result(3).completed && !Can::peek(2) && !Can::receive(2) && !Can::release(2) &&
             Can::rx_isr(2).pending == 0u;
        bench.verdict("a mailbox or a FIFO that is not there is refused", ok);
        ok = !Can::peek(0) && !Can::receive(1) && Can::release(0) && Can::release(1) && Can::pending(0) == 0u &&
             Can::pending(1) == 0u;
        bench.verdict("an empty FIFO gives no frame, and releasing it does nothing", ok);

        Can::interrupt(CanInterrupt::error, true);
        Can::release_instance();
        ok = !Can::clock();
        Can::clock(true);
        bench.verdict("release_instance() leaves it asleep, its interrupts off and its clock shut",
                      ok && wait([] { return Can::in_sleep(); }, bits(10)) && Can::regs().IER == 0u);
        quiet();
    }

    // =============================================================================
    // c - the modes
    // =============================================================================

    static void modes() {
        auto& bench = Desk::bench;
        quiet();
        Can::template claim_rx_pad<Desk::rx>(Desk::pull_up);
        settle();
        bool ok = Can::in_sleep() && !Can::in_init() && !Can::in_normal();
        ok = Can::init_mode(true) && Can::in_init() && !Can::in_sleep() && !Can::in_normal() && ok;
        bench.verdict("the block sleeps after a reset, and initialization mode ends that", ok);
        bench.verdict("the receive line reads recessive", Can::rx_level());
        ok = Can::timing(slow, true, true);
        Edge left = act([] {
            Can::regs().MCR = Can::regs().MCR & ~R::Mcr::inrq;
            return true;
        });
        Edge normal = edge([] { return Can::in_normal(); }, bits(100, slow));
        // Eleven recessive bits are eleven samples: ten bits from the first to
        // the last. The request may just have missed one, and the answer has
        // a bit to appear.
        ok = apart(left, normal, 10, 13, slow) && ok;
        bench.verdict("normal mode comes with eleven recessive bits", ok && Can::last_sample());
        bench.verdict("a timing asked for in normal mode is refused",
                      !Can::timing(fast) && same_timing(Can::timing(), slow) && Can::loopback() && Can::silent());

        // The pad held dominant: the way out of initialization is shut, in
        // loop-back as on a bus (measured: the manual has it disregarded).
        for (const bool looped : {true, false}) {
            ok = Can::init_mode(true) && Can::timing(fast, looped, true);
            Can::template claim_rx_pad<Desk::rx>(Desk::pull_down);
            settle();
            ok = ok && !Can::rx_level() && !Can::start() && Can::in_init();
            Can::template claim_rx_pad<Desk::rx>(Desk::pull_up);
            ok = ok && wait([] { return Can::in_normal(); }, bits(100) + Tools::us(20));
            bench.verdict("start() says that a dominant line lets nobody in, and the node goes in when it is free",
                          looped ? ", in loop-back" : ", silent on a bus", ok);
        }

        // A mode asked for during a frame waits for the frame's end.
        ok = up({}, slow);
        auto mb = Can::transmit(make(0x155, 8));
        ok = ok && mb && wait([] { return Can::transmitting(); }, bits(100, slow)) && !Can::receiving();
        ok = ok && Can::init_mode(true) && !Can::transmitting() && Can::result(*mb).ok && Can::pending(0) == 1u;
        bench.verdict("initialization mode asked for during a frame comes after the frame", ok);
        ok = Can::start();
        mb = Can::transmit(make(0x156, 8));
        ok = ok && mb && wait([] { return Can::transmitting(); }, bits(100, slow)) && Can::sleep(true) &&
             Can::in_sleep() && Can::result(*mb).ok && Can::pending(0) == 2u;
        bench.verdict("so does sleep mode", ok);
        left = act([] {
            Can::regs().MCR = Can::regs().MCR & ~R::Mcr::sleep;
            return true;
        });
        normal = edge([] { return Can::in_normal(); }, bits(100, slow));
        ok = apart(left, normal, 10, 13, slow) && ok;
        bench.verdict("leaving sleep takes eleven recessive bits too", ok);
        ok = Can::sleep(true) && Can::sleep(false) && Can::in_normal() && loop_after_two(slow);
        bench.verdict("sleep(false) waits for them, and frames go again", ok);
        ok = Can::sleep(true) && Can::init_mode(true) && Can::in_init() && !Can::in_sleep() && Can::start();
        bench.verdict("initialization mode is entered from sleep in one step", ok);

        constexpr CanOptions kept{.no_retransmit = true, .fifo_locked = true, .tx_fifo_priority = true};
        ok = up(kept) && same_options(Can::options(), kept) && Can::init_mode(true) && same_options(Can::options(), kept) &&
             Can::start() && Can::sleep(true) && same_options(Can::options(), kept) && Can::sleep(false);
        bench.verdict("no change of mode touches the options", ok && same_options(Can::options(), kept));

        // A dominant edge on the pad while the block sleeps.
        ok = up() && Can::sleep(true);
        Can::clear_wakeup_flag();
        ok = ok && !Can::wakeup_flag();
        Can::template claim_rx_pad<Desk::rx>(Desk::pull_down);
        settle();
        ok = ok && Can::wakeup_flag() && Can::in_sleep();
        Can::template claim_rx_pad<Desk::rx>(Desk::pull_up);
        settle();
        pause(bits(30));
        ok = ok && Can::in_sleep();
        Can::clear_wakeup_flag();
        bench.verdict("a dominant edge raises the wake-up flag, and without auto_wakeup the block sleeps on",
                      ok && !Can::wakeup_flag());
        ok = up({.auto_wakeup = true}) && Can::sleep(true);
        Can::clear_wakeup_flag();
        Can::template claim_rx_pad<Desk::rx>(Desk::pull_down);
        settle();
        ok = ok && Can::wakeup_flag();
        Can::template claim_rx_pad<Desk::rx>(Desk::pull_up);
        ok = ok && wait([] { return Can::in_normal(); }, bits(100) + Tools::us(20));
        bench.verdict("with it the block wakes by itself", ok && loop(make(0x77, 3)));

        // The block's own reset.
        ok = up({.auto_bus_off = true, .no_retransmit = true, .debug_freeze = false}) && send(make(0x11, 1));
        mb = Can::transmit(make(0x12, 1));
        ok = ok && mb && ended(*mb) && Can::pending(0) == 2u;
        Can::master_reset();
        ok = ok && wait([] { return Can::in_sleep(); }, bits(10)) && !Can::in_init() && same_options(Can::options(), {});
        bench.verdict("a master reset takes the options back and leaves the block asleep", ok);
        // What it did to the rest is read from a block whose clock runs.
        ok = Can::init_mode(true) && Can::pending(0) == 0u;
        bench.verdict("and empties the FIFOs", ok);
        bench.verdict("the mailbox that had completed still says so, until it is cleared",
                      Can::result(*mb).completed && Can::result(*mb).ok && Can::clear_result(*mb) &&
                          !Can::result(*mb).completed && !Can::result(*mb).ok);
        quiet();
    }
    /// loop(), with the two frames this letter left in the FIFO taken first.
    static bool loop_after_two(const CanTiming& t) {
        const auto a = Can::receive(0);
        const auto b = Can::receive(0);
        return a && b && a->id == 0x155u && b->id == 0x156u && loop(make(0x157, 8), t);
    }

    // =============================================================================
    // d - the bit timing
    // =============================================================================

    static void timing() {
        auto& bench = Desk::bench;
        static constexpr uint32_t rates[] = {3'000'000, 1'500'000, 1'000'000, 500'000, 250'000, 125'000, 50'000, 10'000};
        bool ok = true;
        for (const uint32_t hz : rates) {
            const CanTiming t = timing_at(hz);
            if (!can_timing_valid(t)) {
                say(hz, " bit/s: no exact timing from ", Desk::can_hz, " Hz");
                continue;
            }
            const bool one = can_bitrate_of(Desk::can_hz, t) == hz && up({.tx_fifo_priority = true}, t) &&
                             same_timing(Can::timing(), t) && follows(make(0x123, 1), make(0x123, 8, 1), t);
            say(hz, " bit/s: BRP ", t.brp, " TS1 ", t.ts1, " TS2 ", t.ts2, ", sample point ", can_sample_point_of(t),
                " per mille", one ? "" : ": WRONG");
            ok = ok && one;
        }
        bench.verdict("at every rate the search finds, a frame takes its own number of bits", ok);
        // The counts at their ends: the widest prescaler, segments of one.
        static constexpr CanTiming shapes[] = {{1024, 16, 8, 4}, {40, 1, 1, 1}, {8, 16, 1, 1}, {8, 1, 8, 4}, {513, 2, 3, 1}};
        ok = true;
        for (const CanTiming& t : shapes) {
            const bool one = up({.tx_fifo_priority = true}, t) && follows(make(0x2A, 0), make(0x2B, 1), t);
            if (!one) {
                say("BRP ", t.brp, " TS1 ", t.ts1, " TS2 ", t.ts2, ": WRONG");
            }
            ok = ok && one;
        }
        bench.verdict("a bit lasts BRP times 1 + TS1 + TS2 clocks, at the ends of each count", ok);
        quiet();
    }

    // =============================================================================
    // e - frames
    // =============================================================================

    static void frames() {
        auto& bench = Desk::bench;
        bool ok = up();
        for (uint8_t length = 0; length <= 8u; ++length) {
            ok = loop(make(0x100u + length, length, length)) && loop(make(0x100'0000u + length, length, length + 9u, true)) &&
                 loop(ask(0x200u + length, length)) && loop(ask(0x200'0000u + length, length, true)) && ok;
        }
        bench.verdict("frames of every length come back whole, standard and extended, with data and remote", ok);
        ok = loop(make(0, 1)) && loop(make(0x7FF, 1)) && loop(make(0, 1, 0, true)) && loop(make(0x1FFF'FFFF, 1, 0, true));
        for (uint8_t bit = 0; bit < 29u; ++bit) {
            ok = (bit >= 11u || loop(make(1uL << bit, 1, bit))) && loop(make(1uL << bit, 1, bit, true)) && ok;
        }
        bench.verdict("every bit of both identifiers", ok);
        ok = true;
        for (const uint8_t fill : {0x00, 0xFF, 0x55, 0xAA, 0x0F, 0x80, 0x01}) {
            CanFrame f = make(0x0F0, 8);
            for (uint8_t& b : f.data) {
                b = fill;
            }
            ok = loop(f) && ok;
        }
        bench.verdict("data that stuff the most and the least", ok);

        // The words themselves, or a mistake made twice would hide. A request
        // in silent mode is never sent, and its mailbox can be read.
        ok = up({}, fast, false, true);
        CanFrame f = make(0x123, 7);
        for (uint8_t i = 0; i < 8u; ++i) {
            f.data[i] = static_cast<uint8_t>(0x10u + i);
        }
        const auto a = Can::transmit(f);
        f.extended = f.remote = true;
        f.id = 0x0ABC'DEF1;
        f.length = 2;
        const auto b = Can::transmit(f);
        ok = ok && a && b && *a != *b;
        if (ok) {
            const auto& x = Can::regs().tx[*a];
            const auto& y = Can::regs().tx[*b];
            const uint32_t words[] = {x.TIR, x.TDTR & 0xFFFFu, x.TDLR, x.TDHR, y.TIR, y.TDTR & 0xFFFFu};
            static constexpr uint32_t due[] = {0x123uL << 21 | 1u, 7, 0x1312'1110, 0x1716'1514,
                                               0x0ABC'DEF1uL << 3 | 4u | 2u | 1u, 2};
            for (uint8_t i = 0; i < 6u; ++i) {
                ok = ok && words[i] == due[i];
            }
        }
        bench.verdict("a transmit mailbox holds the identifier, the flags, the length and the bytes where the manual "
                      "has them",
                      ok);
        ok = up() && send(make(0x0ABC'DEF1, 0, 0, true)) && Can::regs().rx[0].RIR == (0x0ABC'DEF1uL << 3 | 4u) &&
             Can::release(0) && send(ask(0x123, 5)) && Can::regs().rx[0].RIR == (0x123uL << 21 | 2u) &&
             (Can::regs().rx[0].RDTR & 0xFFFFu) == 5u;
        bench.verdict("and a receive mailbox", ok);
        ok = Can::release(0) && loop(make(0x55, 2));
        ok = ok && Can::last_error() == CanError::none && Can::error_counters().transmit == 0u &&
             Can::error_counters().receive == 0u && Can::error_state() == CanErrorState::active;
        bench.verdict("no error was counted", ok);
        quiet();
    }

    // =============================================================================
    // f - the length of a frame
    // =============================================================================

    static void lengths() {
        auto& bench = Desk::bench;
        bool ok = up({.tx_fifo_priority = true}, slow);
        uint32_t shortest = ~0u;
        uint32_t longest = 0;
        const auto one = [&](const CanFrame& f) {
            const uint32_t n = length_of(f);
            shortest = n < shortest ? n : shortest;
            longest = n > longest ? n : longest;
            ok = follows(make(0x7FF, 1), f, slow) && ok;
        };
        for (uint8_t length = 0; length <= 8u; ++length) {
            one(make(0x100u + length, length, length));
            one(make(0x1555'5000u + length, length, length + 20u, true));
        }
        CanFrame zeros{};
        zeros.length = 8;
        one(zeros);
        zeros.extended = true;
        one(zeros);
        one(ask(0x2AA, 8));
        one(ask(0x1234'5678, 3, true));
        bench.verdict("each frame has the bits the standard gives it, stuffing and all", ok);
        say("from ", shortest, " to ", longest, " bits");
        quiet();
    }

    // =============================================================================
    // g - the filters
    // =============================================================================

    /// Which FIFO a frame went to, and with which index.
    struct Match {
        bool stored = false;
        uint8_t fifo = 0;
        uint8_t index = 0;
        bool operator==(const Match&) const = default;
    };
    static constexpr Match nowhere{};
    static Match offer(const CanFrame& f) {
        if (!send(f)) {
            say("a frame was not sent");
            return {true, 0xFF, 0xFF};
        }
        for (uint8_t fifo = 0; fifo < R::fifos; ++fifo) {
            if (const auto got = Can::receive(fifo)) {
                return {true, fifo, got->filter_index};
            }
        }
        return {};
    }
    static Match offer(uint32_t id, bool extended = false, bool remote = false) {
        return offer(remote ? ask(id, 1, extended) : make(id, 1, 0, extended));
    }
    template <size_t n>
    static bool shape(const CanFilter (&banks)[n]) {
        bool ok = Can::filter_init(true) && Can::filters_off();
        for (const CanFilter& f : banks) {
            ok = Can::filter(f) && ok;
        }
        return Can::filter_init(false) && ok;
    }
    static void filters() {
        auto& bench = Desk::bench;
        using S = CanFilterScale;
        using M = CanFilterMode;
        const auto id32 = [](uint32_t id, bool ext = false, bool rtr = false) { return can_filter32(id, ext, rtr); };
        const auto id16 = [](uint32_t id, bool ext = false, bool rtr = false) { return can_filter16(id, ext, rtr); };
        bool ok = up() && shape({{0, S::single32, M::mask, 0, id32(0x240), id32(0x7F0) | can_filter32_flags_mask(true, true), true}});
        ok = ok && offer(0x24A) == Match{true, 0, 0} && offer(0x250) == nowhere && offer(0x24A, false, true) == nowhere &&
             offer(0x240uL << 18, true) == nowhere;
        bench.verdict("a 32-bit mask admits what agrees where the mask says, the two flags included", ok);
        ok = shape({{0, S::single32, M::mask, 0, id32(0x1234'5678, true), id32(0x1FFF'FFF0, false) | 0xFFFF'FF80u, true}});
        ok = ok && offer(0x1234'5678, true) == Match{true, 0, 0} && offer(0x1234'567F, true) == Match{true, 0, 0} &&
             offer(0x1234'5688, true) == nowhere && offer(0x1234'5678, true, true) == Match{true, 0, 0};
        bench.verdict("and of an extended identifier every bit, down to the lowest asked for", ok);
        ok = shape({{0, S::single32, M::list, 0, id32(0x111), id32(0x0222'2222, true, true), true}});
        ok = ok && offer(0x111) == Match{true, 0, 0} && offer(0x0222'2222, true, true) == Match{true, 0, 1} &&
             offer(0x0222'2222, true) == nowhere && offer(0x111, false, true) == nowhere && offer(0x112) == nowhere;
        bench.verdict("a 32-bit list admits its two and nothing else", ok);
        ok = shape({{0, S::dual16, M::mask, 0, can_filter16_pair(id16(0x500), id16(0x7F0) | 0x18u),
                     can_filter16_pair(id16(0x600uL << 18 | 5uL << 15, true), 0xFFFF), true}});
        ok = ok && offer(0x50A) == Match{true, 0, 0} && offer(0x510) == nowhere && offer(0x50A, false, true) == nowhere &&
             offer(0x600uL << 18 | 5uL << 15 | 0x7FFF, true) == Match{true, 0, 1} &&
             offer(0x600uL << 18 | 4uL << 15, true) == nowhere && offer(0x600) == nowhere;
        bench.verdict("two 16-bit masks each admit their own, and see an extended identifier's upper fourteen bits", ok);
        ok = shape({{0, S::dual16, M::list, 0, can_filter16_pair(id16(0x401), id16(0x402)),
                     can_filter16_pair(id16(0x403, false, true), id16(0x404)), true}});
        ok = ok && offer(0x401) == Match{true, 0, 0} && offer(0x402) == Match{true, 0, 1} &&
             offer(0x403, false, true) == Match{true, 0, 2} && offer(0x404) == Match{true, 0, 3} &&
             offer(0x403) == nowhere && offer(0x405) == nowhere;
        bench.verdict("a 16-bit list admits its four", ok);
        ok = shape({can_filter_accept_all(0, 1)}) && offer(0x7FF) == Match{true, 1, 0} &&
             offer(0x1FFF'FFFF, true, true) == Match{true, 1, 0};
        bench.verdict("the bank that admits everything does, and sends it to the FIFO it was given", ok);
        numbering();

        // The same identifier in four banks, the least of the four first.
        const uint32_t x = id32(0x155);
        const uint32_t h = can_filter16_pair(id16(0x155), id16(0x155));
        const uint32_t m = can_filter16_pair(id16(0x155), 0xFFFF);
        ok = shape({{0, S::dual16, M::mask, 0, m, m, true},
                    {1, S::dual16, M::list, 0, h, h, true},
                    {2, S::single32, M::mask, 0, x, ~1u, true},
                    {3, S::single32, M::mask, 0, x, ~1u, true},
                    {4, S::single32, M::list, 0, x, x, true},
                    {5, S::single32, M::list, 0, x, x, true}});
        // Numbers: 0 and 1, 2 to 5, 6, 7, 8 and 9, 10 and 11.
        static constexpr uint8_t due[] = {8, 10, 6, 7, 2, 0};
        static constexpr uint8_t then_off[] = {4, 5, 2, 3, 1, 0};
        for (uint8_t i = 0; i < 6u; ++i) {
            ok = offer(0x155) == Match{true, 0, due[i]} && Can::filter_active(then_off[i], false) && ok;
        }
        bench.verdict("of several that match, 32 bits before 16, a list before a mask, the lower number first", ok);
        bench.verdict("with no bank in use every frame is dropped", offer(0x155) == nowhere);

        // The window stops reception; new values for a bank need none.
        ok = shape({{0, S::single32, M::list, 0, id32(0x10), id32(0x11), true}, {1, S::single32, M::list, 0, id32(0x20), id32(0x21), true}});
        ok = ok && Can::filter_init(true) && offer(0x20) == nowhere && Can::filter_init(false) &&
             offer(0x20) == Match{true, 0, 2};
        bench.verdict("while the window is open nothing is received", ok);
        ok = Can::filter({0, S::single32, M::list, 0, id32(0x12), id32(0x13), true}) && !Can::filter_initializing() &&
             offer(0x13) == Match{true, 0, 1} && offer(0x10) == nowhere && offer(0x21) == Match{true, 0, 3};
        bench.verdict("a bank given new identifiers outside it admits them, and the other bank its own", ok);
        quiet();
    }
    /// Figure 343, bank by bank: the numbers count every bank of the FIFO,
    /// the inactive ones too.
    static void numbering() {
        using S = CanFilterScale;
        using M = CanFilterMode;
        static constexpr CanFilter figure[] = {
            {0, S::single32, M::list, 0, 0, 0, true},  {1, S::single32, M::mask, 0, 0, 0, true},
            {2, S::dual16, M::mask, 1, 0, 0, true},    {3, S::dual16, M::list, 0, 0, 0, true},
            {4, S::single32, M::list, 1, 0, 0, true},  {5, S::single32, M::list, 0, 0, 0, false},
            {6, S::dual16, M::mask, 0, 0, 0, true},    {7, S::dual16, M::mask, 1, 0, 0, false},
            {8, S::dual16, M::mask, 1, 0, 0, true},    {9, S::single32, M::list, 0, 0, 0, true},
            {10, S::dual16, M::list, 1, 0, 0, false},  {11, S::single32, M::list, 1, 0, 0, true},
            {12, S::single32, M::mask, 1, 0, 0, true}, {13, S::single32, M::mask, 0, 0, 0, true}};
        /// The first number the figure gives each bank.
        static constexpr uint8_t first[] = {0, 2, 0, 3, 2, 7, 9, 4, 6, 11, 8, 12, 14, 13};
        bool ok = Can::filter_init(true) && Can::filters_off();
        const auto name = [](uint8_t bank, uint8_t i) { return 0x100u + bank * 4u + i; };
        for (CanFilter f : figure) {
            std::array<uint32_t, 4> id{};
            for (uint8_t i = 0; i < 4u; ++i) {
                id[i] = name(f.bank, i);
            }
            const auto half = [&](uint8_t i) { return can_filter16(id[i], false, false); };
            if (f.scale == S::single32) {
                f.r1 = can_filter32(id[0], false, false);
                f.r2 = f.mode == M::list ? can_filter32(id[1], false, false) : ~1u;
            } else if (f.mode == M::list) {
                f.r1 = can_filter16_pair(half(0), half(1));
                f.r2 = can_filter16_pair(half(2), half(3));
            } else {
                f.r1 = can_filter16_pair(half(0), 0xFFFF);
                f.r2 = can_filter16_pair(half(1), 0xFFFF);
            }
            ok = Can::filter(f) && ok;
        }
        ok = Can::filter_init(false) && ok;
        for (const CanFilter& f : figure) {
            const uint8_t held = static_cast<uint8_t>((f.scale == S::single32 ? 1u : 2u) * (f.mode == M::list ? 2u : 1u));
            for (uint8_t i = 0; i < held; ++i) {
                const Match due = f.active ? Match{true, f.fifo, static_cast<uint8_t>(first[f.bank] + i)} : nowhere;
                const Match got = offer(name(f.bank, i));
                if (got != due) {
                    say("bank ", f.bank, " filter ", i, ": ", got.stored ? "stored in FIFO " : "dropped, FIFO ", got.fifo,
                        " index ", got.index, ", due FIFO ", due.fifo, " index ", due.index);
                    ok = false;
                }
            }
        }
        Desk::bench.verdict("the match index numbers the filters of each FIFO, those of inactive banks too", ok);
    }

    // =============================================================================
    // h - the transmit mailboxes
    // =============================================================================

    /// Three frames asked for in initialization mode, where none starts, then
    /// started: the order they come back in, and the mailboxes they were in.
    struct Three {
        bool ok = false;
        std::array<uint8_t, 3> box{};
        std::array<CanFrame, 3> got{};
    };
    static Three three(const CanFrame (&f)[3], bool by_request) {
        Three t{};
        t.ok = prepare({.tx_fifo_priority = by_request});
        for (uint8_t i = 0; i < 3u; ++i) {
            const auto mb = Can::transmit(f[i]);
            t.ok = t.ok && mb;
            t.box[i] = mb ? *mb : uint8_t{0};
        }
        t.ok = t.ok && Can::free_mailboxes() == 0u && !Can::transmit(f[0]) && Can::start() &&
               wait([] { return Can::free_mailboxes() == 3u; }, bits(3u * frame_time));
        beat();
        t.ok = t.ok && Can::pending(0) == 3u;
        for (CanFrame& g : t.got) {
            const auto got = Can::receive(0);
            t.ok = t.ok && got;
            g = got ? *got : CanFrame{};
        }
        return t;
    }
    static void transmit() {
        auto& bench = Desk::bench;
        // Silent, so that nothing leaves: what TSR says of what waits.
        bool ok = up({}, fast, false, true) && Can::free_mailboxes() == 3u;
        const auto a = Can::transmit(make(0x300, 1));
        ok = ok && a && Can::free_mailboxes() == 2u && !Can::mailbox_empty(*a) && !Can::lowest_priority(*a) &&
             Can::mailbox_empty(Can::next_mailbox());
        const auto b = Can::transmit(make(0x100, 1));
        ok = ok && b && Can::lowest_priority(*a) && !Can::lowest_priority(*b) && Can::free_mailboxes() == 1u &&
             Can::mailbox_empty(Can::next_mailbox());
        const auto c = Can::transmit(make(0x200, 1));
        ok = ok && c && *a != *b && *b != *c && *a != *c && Can::free_mailboxes() == 0u && Can::lowest_priority(*a) &&
             !Can::lowest_priority(*b) && !Can::lowest_priority(*c) && Can::next_mailbox() == *a &&
             !Can::mailbox_empty(3) && !Can::transmit(make(1, 1));
        bench.verdict("three requests fill the mailboxes, and the block names the one that goes last", ok);
        ok = ok && Can::abort(*a) && wait([&] { return Can::mailbox_empty(*a); }, bits(2)) && Can::lowest_priority(*c) &&
             Can::next_mailbox() == *a;
        CanTxResult r = Can::result(*a);
        ok = ok && r.completed && !r.ok && !Can::result(*b).completed && !Can::result(*c).completed;
        bench.verdict("an abort empties the mailbox at once, completed and not sent, and no other", ok);
        ok = Can::clear_result(*a) && !Can::result(*a).completed && Can::abort(*a);
        pause(bits(10));
        ok = ok && !Can::result(*a).completed && Can::mailbox_empty(*a);
        bench.verdict("an abort of an empty mailbox has no effect", ok);
        ok = up({.tx_fifo_priority = true}, fast, false, true);
        const auto d = Can::transmit(make(0x100, 1));
        const auto e = Can::transmit(make(0x200, 1));
        const auto f = Can::transmit(make(0x050, 1));
        ok = ok && d && e && f && Can::lowest_priority(*f) && !Can::lowest_priority(*d) && !Can::lowest_priority(*e) &&
             Can::next_mailbox() == *f;
        bench.verdict("in request order the last to go is the last asked for", ok);

        Three t = three({make(0x300, 1), make(0x100, 1), make(0x200, 1)}, false);
        bench.verdict("three waiting go by identifier, the lowest first",
                      t.ok && t.got[0].id == 0x100u && t.got[1].id == 0x200u && t.got[2].id == 0x300u);
        t = three({make(0x155uL << 18, 1, 0, true), ask(0x155, 1), make(0x155, 1)}, false);
        bench.verdict("as the wire would arbitrate them: data, remote, extended",
                      t.ok && !t.got[0].extended && !t.got[0].remote && !t.got[1].extended && t.got[1].remote &&
                          t.got[2].extended);
        t = three({make(0x42, 1, 1), make(0x42, 1, 2), make(0x42, 1, 3)}, false);
        ok = t.ok;
        for (uint8_t i = 0; i < 3u; ++i) {
            uint8_t before = 0;   // how many mailboxes have a lower number than frame i's
            for (const uint8_t other : t.box) {
                before = static_cast<uint8_t>(before + (other < t.box[i] ? 1u : 0u));
            }
            ok = ok && t.got[before].data[0] == make(0x42, 1, i + 1u).data[0];
        }
        bench.verdict("equal identifiers by the number of the mailbox", ok);
        t = three({make(0x300, 1), make(0x100, 1), make(0x200, 1)}, true);
        bench.verdict("with the order of the requests asked for, in that order",
                      t.ok && t.got[0].id == 0x300u && t.got[1].id == 0x100u && t.got[2].id == 0x200u);

        // Aborts while a frame is on the wire.
        ok = up({}, slow);
        const auto on = Can::transmit(make(0x10, 8));
        ok = ok && on && wait([] { return Can::transmitting(); }, bits(100, slow));
        const auto behind = Can::transmit(make(0x11, 8));
        ok = ok && behind && Can::abort(*behind) && wait([&] { return Can::mailbox_empty(*behind); }, bits(2, slow)) &&
             !Can::mailbox_empty(*on);
        ok = ok && Can::abort(*on) && !Can::mailbox_empty(*on);
        bench.verdict("an abort of a waiting mailbox does not touch the one on the wire", ok);
        ok = ended(*on, frame_time, slow) && Can::result(*on).ok && Can::mailbox_empty(*on) &&
             !Can::result(*behind).ok && Can::pending(0) == 1u;
        bench.verdict("and one of that is answered when its frame has ended, and was sent", ok);
        ok = Can::clear_result(*on) && !Can::result(*on).completed && !Can::result(*on).ok && Can::result(*behind).completed;
        bench.verdict("a result is cleared by itself, whole", ok);
        ok = Can::transmit(make(0x12, 1)).has_value() && wait([] { return Can::free_mailboxes() == 3u; }, bits(frame_time, slow));
        beat(slow);
        bench.verdict("a mailbox emptied can be used again", ok && Can::pending(0) == 2u);
        quiet();
    }

    // =============================================================================
    // i - the receive FIFOs
    // =============================================================================

    static bool fill(uint8_t from, uint8_t n) {
        bool ok = true;
        for (uint8_t i = 0; i < n; ++i) {
            ok = send(make(from + i, 2, from + i)) && ok;
        }
        return ok;
    }
    static void fifos() {
        auto& bench = Desk::bench;
        for (uint8_t fifo = 0; fifo < R::fifos; ++fifo) {
            const char* const where = fifo == 0u ? " (FIFO 0)" : " (FIFO 1)";
            const uint8_t idle = static_cast<uint8_t>(1u - fifo);
            bool ok = up() && window<Can>(can_filter_accept_all(0, fifo));
            for (uint8_t i = 1; i <= 3u; ++i) {
                ok = ok && !Can::full(fifo) && fill(i, 1) && Can::pending(fifo) == i;
            }
            ok = ok && Can::full(fifo) && !Can::overrun(fifo) && Can::pending(idle) == 0u && !Can::full(idle);
            bench.verdict("the count follows the frames, and the third raises the full flag", where, ok);
            auto got = Can::peek(fifo);
            ok = got && same(make(1, 2, 1), *got) && Can::pending(fifo) == 3u;
            got = Can::peek(fifo);
            bench.verdict("a look takes nothing", where, ok && got && got->id == 1u);
            ok = fill(4, 1) && Can::pending(fifo) == 3u && Can::overrun(fifo) && !Can::overrun(idle);
            Can::clear_overrun(fifo);
            ok = ok && !Can::overrun(fifo) && Can::full(fifo);
            bench.verdict("a fourth raises the overrun flag, which is cleared by itself", where, ok);
            ok = true;
            for (const uint8_t id : {1, 2, 4}) {
                got = Can::receive(fifo);
                ok = ok && got && same(make(id, 2, id), *got);
            }
            ok = ok && Can::pending(fifo) == 0u && !Can::receive(fifo);
            bench.verdict("unlocked, the fourth took the third's place", where, ok);
            Can::clear_full(fifo);
            ok = !Can::full(fifo) && fill(9, 1) && Can::pending(fifo) == 1u && Can::release(fifo) &&
                 Can::pending(fifo) == 0u;
            bench.verdict("the full flag is cleared, and the FIFO goes on", where, ok);

            ok = up({.fifo_locked = true}) && window<Can>(can_filter_accept_all(0, fifo)) && fill(1, 4) &&
                 Can::overrun(fifo) && Can::pending(fifo) == 3u;
            Can::clear_full(fifo);
            ok = ok && Can::overrun(fifo);   // each flag by itself
            for (uint8_t id = 1; id <= 3u; ++id) {
                got = Can::receive(fifo);
                ok = ok && got && same(make(id, 2, id), *got);
            }
            bench.verdict("locked, the fourth is dropped and the three oldest stay", where, ok);
        }
        quiet();
    }

    // =============================================================================
    // j - the vectors
    // =============================================================================

    /// Instance 1 up with one enable set and its lines open.
    static bool armed(std::initializer_list<CanInterrupt> which, const CanOptions& o = {}, bool loopback = true) {
        const bool ok = up(o, fast, loopback, loopback);
        for (const CanInterrupt i : which) {
            Can::interrupt(i, true);
        }
        open_lines();
        settle();
        return ok && entries() == 0u;
    }
    static bool only(uint8_t line, uint32_t times) { return entries_[line] == times && entries() == times; }

    static void interrupts() {
        auto& bench = Desk::bench;
        using I = CanInterrupt;
        bool ok = armed({I::tx_mailbox_empty});
        for (uint8_t i = 1; i <= 3u; ++i) {
            const auto mb = Can::transmit(make(i, 1));
            ok = ok && mb && wait([i] { return entries_[tx_line] >= i; }, bits(2u * frame_time));
            settle();
            ok = ok && only(tx_line, i) && completed_ == i && sent_ == i && !Can::result(*mb).completed;
        }
        bench.verdict("each frame sent enters the transmit vector once, and its body clears the request", ok);
        ok = armed({I::tx_mailbox_empty}, {}, false) && Can::timing(fast) == false;
        const auto dropped = Can::transmit(make(1, 1));
        ok = ok && dropped;
        // On a line that answers nothing the frame is never sent: only its
        // abort ends it.
        pause(bits(60));
        ok = ok && entries() == 0u && Can::abort(*dropped) && wait([] { return entries_[tx_line] != 0u; }, bits(100));
        settle();
        bench.verdict("so does an abort, completed and not sent", ok && only(tx_line, 1) && completed_ == 1u && sent_ == 0u);

        for (uint8_t fifo = 0; fifo < R::fifos; ++fifo) {
            const char* const where = fifo == 0u ? " (FIFO 0)" : " (FIFO 1)";
            const uint8_t line = static_cast<uint8_t>(rx_line + fifo);
            const auto route = [fifo] { return window<Can>(can_filter_accept_all(0, fifo)); };
            ok = armed({fifo == 0u ? I::fifo0_pending : I::fifo1_pending}) && route();
            drain_ = true;
            expected_ = 0x30;
            for (uint8_t i = 1; i <= 5u; ++i) {
                ok = ok && Can::transmit(make(0x2Fu + i, 8, i)).has_value() &&
                     wait([line, i] { return entries_[line] >= i; }, bits(2u * frame_time));
                settle();
                ok = ok && only(line, i) && expected_ == 0x30u + i;
            }
            bench.verdict("five frames are five entries of the receive vector, each read by its body", where, ok);
            ok = armed({fifo == 0u ? I::fifo0_full : I::fifo1_full}) && route() && fill(1, 2);
            settle();
            ok = ok && entries() == 0u && fill(3, 1);
            settle();
            ok = ok && only(line, 1) && full_ == 1u && overrun_ == 0u && !Can::full(fifo) && Can::pending(fifo) == 3u;
            bench.verdict("the third frame enters it when that is asked for, and the body clears the flag and takes no frame", where, ok);
            ok = armed({fifo == 0u ? I::fifo0_overrun : I::fifo1_overrun}) && route() && fill(1, 3);
            settle();
            ok = ok && entries() == 0u && fill(4, 1);
            settle();
            ok = ok && only(line, 1) && overrun_ == 1u && !Can::overrun(fifo) && Can::pending(fifo) == 3u;
            bench.verdict("and the overrun", where, ok);
        }

        // The status vector: the errors on a line that answers nothing.
        struct Step {
            I enable;
            uint32_t seen;   // what on_sce() must have noted
            const char* name;
        };
        static constexpr Step steps[] = {{I::error_warning, 1u | 8u, "the warning limit"},
                                         {I::error_passive, 1u | 16u, "the passive limit"},
                                         {I::bus_off, 1u | 32u, "bus-off"},
                                         {I::last_error_code, 1u | 64u, "an error's code"}};
        for (const Step& s : steps) {
            ok = armed({s.enable, I::error}, {}, false) && Can::transmit(make(1, 1)).has_value() &&
                 wait([] { return Can::bus_off(); }, bits(1000));
            settle();
            say(s.name, ": ", static_cast<uint32_t>(entries_[sce_line]), " entries, TEC ", static_cast<uint32_t>(counted_),
                " at the last");
            // A node that only sends has its errors in TEC, 96 of them at the least when
            // the first of these limits is met.
            ok = ok && ((s.seen & (8u | 16u)) == 0u || counted_ >= 96u) && received_ == 0u &&
                 (status_ & 128u) == 0u;
            ok = ok && entries_[sce_line] != 0u && entries() == entries_[sce_line] && (status_ & s.seen) == s.seen &&
                 !Can::error_flag();
            bench.verdict(s.name, " enters the status vector", ok);
        }
        ok = armed({I::bus_off}, {}, false) && Can::transmit(make(1, 1)).has_value() &&
             wait([] { return Can::error_flag(); }, bits(1000));
        settle();
        ok = ok && entries() == 0u && Can::bus_off();
        Can::clear_error_flag();
        bench.verdict("without the error interrupt the flag stands alone, and is cleared", ok && !Can::error_flag());
        ok = armed({I::error}, {}, false) && Can::transmit(make(1, 1)).has_value() &&
             wait([] { return Can::bus_off(); }, bits(1000));
        settle();
        bench.verdict("and with it alone no error raises the flag", ok && entries() == 0u && !Can::error_flag());

        ok = armed({I::sleep_ack}) && Can::sleep(true) && wait([] { return entries_[sce_line] != 0u; }, bits(10));
        settle();
        ok = ok && only(sce_line, 1) && status_ == 4u && !Can::sleep_ack_flag();
        bench.verdict("sleep entered enters it", ok);
        forget();
        Can::interrupts_off();
        Can::clear_wakeup_flag();
        Can::interrupt(I::wakeup, true);
        Can::template claim_rx_pad<Desk::rx>(Desk::pull_down);
        ok = wait([] { return entries_[sce_line] != 0u; }, Tools::us(20));
        settle();
        ok = ok && only(sce_line, 1) && status_ == 2u && !Can::wakeup_flag();
        bench.verdict("so does the edge that would wake the block", ok);
        close_lines();
        Can::template claim_rx_pad<Desk::rx>(Desk::pull_up);
        ok = up();
        Can::interrupt(I::sleep_ack, true);
        ok = ok && Can::sleep(true) && wait([] { return Can::sleep_ack_flag(); }, bits(10));
        Can::clear_sleep_ack_flag();
        bench.verdict("the sleep flag is cleared by its verb", ok && !Can::sleep_ack_flag() && Can::in_sleep());
        quiet();
    }

    // =============================================================================
    // k - silent mode, and the transmit pad
    // =============================================================================

    /// Send a frame and watch the transmit pad for a dominant level.
    static bool pad_moves(bool& arrived) {
        bool low = false;
        const auto mb = Can::transmit(make(0, 8));
        arrived = mb && wait(
                            [&] {
                                low = low || !C::template Pad<Desk::tx>::read();
                                return Can::result(*mb).completed;
                            },
                            bits(2u * frame_time, slow));
        beat(slow);
        arrived = arrived && Can::result(*mb).ok && Can::receive(0).has_value();
        return low;
    }
    static void silent() {
        auto& bench = Desk::bench;
        bool ok = up({}, fast, false, true);
        const auto mb = Can::transmit(make(0x123, 1));
        pause(bits(1000));
        ok = ok && mb && !Can::mailbox_empty(*mb) && !Can::result(*mb).completed && !Can::transmitting() &&
             Can::error_counters().transmit == 0u && Can::last_error() == CanError::none;
        bench.verdict("in silent mode a request waits: nothing is sent and nothing counted", ok);
        // The same request, once the mode is another.
        ok = Can::init_mode(true) && Can::timing(fast, true, true) && Can::start() && ended(*mb) && Can::result(*mb).ok &&
             Can::pending(0) == 1u;
        bench.verdict("the request outlives initialization mode and is sent in the next", ok);
        if constexpr (has_tx) {
            constexpr BxcanPins<typename C::PinSel> pins{Desk::rx, Desk::tx};
            bool arrived = false;
            ok = prepare({}, slow, true, false);
            Can::template claim_rx_pad<Desk::rx>(Desk::pull_down);
            settle();
            ok = ok && !Can::rx_level();
            Can::template claim_pads<pins>(Desk::pull_up);
            settle();
            bench.verdict("the two pads claimed together, the receive line has the pull asked for",
                          ok && Can::rx_level());
            ok = Can::start();
            bool low = pad_moves(arrived);
            bench.verdict("in loop-back the frame is on the transmit pad and comes back inside", ok && low && arrived);
            ok = up({}, slow, true, true);
            Can::template claim_pads<pins>(Desk::pull_up);
            settle();
            low = pad_moves(arrived);
            bench.verdict("with silent mode added it comes back and the pad stays recessive", ok && !low && arrived);
        } else {
            bench.skip("this desk names no transmit pad");
        }
        quiet();
    }

    // =============================================================================
    // l - errors
    // =============================================================================

    static void errors() {
        auto& bench = Desk::bench;
        bool ok = up({}, fast, false, false) && Can::error_state() == CanErrorState::active;
        std::optional<uint8_t> mb;
        const Edge asked = act([&] {
            mb = Can::transmit(make(1, 2));
            return mb.has_value();
        });
        Edge off = edge([] { return Can::bus_off(); }, bits(2000));
        // The start of frame is read back recessive, and so is every bit of
        // the error flag that follows: eight on the counter each, sixteen in a
        // row and one more before the flags turn recessive. Then one a try, a
        // try being the start of frame, the flag of six, the delimiter of
        // eight, three between frames and eight held back by a passive node:
        // 26 bits, fifteen times. 17 + 15 * 26 = 407 bits, and at most two
        // more a try and three before the first.
        ok = apart(asked, off, 407, 440) && ok;
        bench.verdict("dominant bits read back recessive take the node off the bus", ok);
        beat();
        ok = Can::bus_off() && Can::error_passive() && Can::error_warning() &&
             Can::error_state() == CanErrorState::bus_off && Can::last_error() == CanError::bit_dominant;
        say("TEC reads ", static_cast<uint32_t>(Can::tec()), ", REC ", static_cast<uint32_t>(Can::rec()));
        bench.verdict("the three states stand, and the error is named", ok);
        ok = mb && !Can::mailbox_empty(*mb) && Can::abort(*mb) && wait([&] { return Can::mailbox_empty(*mb); }, bits(100)) &&
             !Can::result(*mb).ok;
        bench.verdict("the request waited, and is aborted", ok);
        pause(bits(3000));
        bench.verdict("without auto_bus_off the node stays off", Can::bus_off());
        Edge back = act([] { return Can::request_bus_off_recovery(); });
        Edge on = edge([] { return !Can::bus_off(); }, bits(3000));
        // The sequence under way may be one the line had begun, so ten bits
        // fewer at the least, or be begun again.
        ok = apart(back, on, 1397, 1420);
        beat();
        bench.verdict("asked, it is back 128 times 11 recessive bits later", ok);
        const CanErrorCounters after = Can::error_counters();
        ok = after.transmit == 0u && after.receive == 0u && Can::tec() == 0u && Can::rec() == 0u &&
             !Can::error_warning() && !Can::error_passive() && Can::error_state() == CanErrorState::active;
        bench.verdict("with its counters at zero", ok);

        ok = up({.auto_bus_off = true}, fast, false, false);
        mb = Can::transmit(make(1, 2));
        off = edge([] { return Can::bus_off(); }, bits(2000));
        ok = ok && mb && Can::abort(*mb);
        on = edge([] { return !Can::bus_off(); }, bits(3000));
        ok = apart(off, on, 1397, 1420) && ok;
        bench.verdict("with auto_bus_off it comes back by itself, as many bits later", ok && Can::in_normal());

        // One attempt and no more.
        ok = up({.no_retransmit = true}, fast, false, false);
        mb = Can::transmit(make(1, 2));
        ok = ok && mb && ended(*mb, 100);
        CanTxResult r = Can::result(*mb);
        pause(bits(200));
        ok = ok && r.completed && !r.ok && r.error && !r.arbitration_lost && Can::mailbox_empty(*mb) && !Can::bus_off();
        bench.verdict("with no_retransmit a frame that failed is over, its error told", ok);
        bench.within("the one attempt cost sixteen errors, or one more", Can::tec(), 128u, 136u);
        const CanErrorCounters both = Can::error_counters();
        ok = both.transmit == Can::tec() && both.receive == Can::rec() && Can::error_state() == CanErrorState::passive &&
             Can::error_warning() && Can::error_passive();
        bench.verdict("which made it passive, and not more", ok);
        Can::mark_error();
        bench.verdict("the error's code takes the software's mark, and nothing else moves",
                      Can::last_error() == CanError::no_change && Can::tec() == both.transmit);
        ok = Can::init_mode(true) && Can::timing(fast, true, true) && Can::start() && send(make(3, 1));
        bench.verdict("and a frame sent without error clears it", ok && Can::last_error() == CanError::none);
        bench.equals("and takes one from the counter", Can::tec(), both.transmit - 1u);
        quiet();
    }

    // =============================================================================
    // m - the time stamps
    // =============================================================================

    static void stamps() {
        auto& bench = Desk::bench;
        if constexpr (C::time_triggered_works) {
            bool ok = up({.time_triggered = true, .tx_fifo_priority = true});
            const CanFrame first = make(0x101, 3);
            ok = ok && Can::transmit(first).has_value() && Can::transmit(make(0x102, 8)).has_value() &&
                 wait([] { return Can::pending(0) == 2u; }, bits(3u * frame_time));
            const auto a = Can::receive(0);
            const auto b = Can::receive(0);
            ok = ok && a && b;
            // The counter advances once a bit and is taken in the start of frame.
            bench.equals("two frames in a row are stamped one frame and three bits apart",
                         ok ? static_cast<uint16_t>(b->timestamp - a->timestamp) : 0u, length_of(first) + 3u);
            quiet();
        }
    }

    // =============================================================================
    // n - the second instance
    // =============================================================================

    static void second() {
        auto& bench = Desk::bench;
        if constexpr (has_second) {
            using Other = Bxcan<C, 2>;
            quiet();
            Other::clock(true);
            bench.verdict("the first instance holds the banks of both",
                          Other::filter_master == 1u && Can::filter_master == 1u && Other::filter_banks == Can::filter_banks);
            constexpr uint8_t split = 14;   // the reset value of 32.9.4
            const uint8_t banks = Can::filter_banks;
            bool ok = Can::start_bank() == split && Other::start_bank() == split && Can::first_bank() == 0u &&
                      Can::bank_limit() == split && Other::first_bank() == split && Other::bank_limit() == banks;
            ok = ok && Can::bank_ok(split - 1u) && !Can::bank_ok(split) && !Other::bank_ok(split - 1u) &&
                 Other::bank_ok(split) && Other::bank_ok(banks - 1u) && !Other::bank_ok(banks);
            bench.verdict("split at bank 14 after a reset", ok);
            ok = Can::filter_init(false) && !Can::start_bank(20) && !Other::start_bank(20) && Can::start_bank() == split;
            bench.verdict("the split is refused while the filters are in use", ok);
            ok = Other::filter_init(true) && Can::filter_initializing() && !Can::start_bank(banks + 1u) &&
                 Can::start_bank(20) && Can::start_bank() == 20u && Can::filter_initializing() && Can::bank_limit() == 20u &&
                 Other::first_bank() == 20u && Other::start_bank(banks) && Can::bank_limit() == banks &&
                 !Other::bank_ok(banks - 1u) && Can::start_bank(split);
            bench.verdict("and moved in their window, by either", ok);
            ok = !Can::filter(can_filter_accept_all(split)) && !Other::filter(can_filter_accept_all(split - 1u));
            bench.verdict("neither may write a bank of the other's", ok);

            // The second alone, through a bank of the first, which sleeps and
            // gives its clock and no more; then both at once.
            Can::template claim_rx_pad<Desk::rx>(Desk::pull_up);
            Other::template claim_rx_pad<Desk::second_rx>(Desk::pull_up);
            settle();
            ok = Can::filter({3, CanFilterScale::single32, CanFilterMode::mask, 0, 0, 0, true}) &&
                 Other::filter(can_filter_accept_all(split, 1)) && Can::filter_init(false);
            ok = ok && Other::init_mode(true) && Other::timing(fast, true, true) && Other::start();
            const CanFrame alone = make(0x2C2, 3, 3);
            ok = ok && Can::in_sleep() && send<Other>(alone) && Other::pending(1) == 1u && Other::pending(0) == 0u;
            const auto heard = Other::receive(1);
            ok = ok && heard && same(alone, *heard) && heard->filter_index == 0u && Can::in_sleep();
            bench.verdict("the second works while the first sleeps", ok);
            ok = ok && Can::init_mode(true) && Can::timing(fast, true, true) && Can::start();
            const CanFrame mine = make(0x101, 8, 1);
            const CanFrame its = make(0x202, 8, 2);
            ok = ok && send<Can>(mine) && send<Other>(its) && Can::pending(0) == 1u && Can::pending(1) == 0u &&
                 Other::pending(1) == 1u && Other::pending(0) == 0u;
            const auto a = Can::receive(0);
            const auto b = Other::receive(1);
            ok = ok && a && b && same(mine, *a) && same(its, *b);
            bench.verdict("two instances in loop-back hear each itself, through a bank each", ok);
            bench.verdict("each numbers its own filters from zero",
                          ok && b->filter_index == 0u && a->filter_index == first_of(3));
            ok = Can::filters_off() && Other::filter_active(split) && !Can::filter_active(3) &&
                 Can::filter_active(3, true) && Other::filters_off() && Can::filter_active(3) &&
                 !Other::filter_active(split);
            bench.verdict("filters_off() is one instance's own", ok);
            Other::reset_block();
            bench.verdict("the second's reset leaves the banks alone", Can::filter_active(3));
            Can::reset_block();
            bench.verdict("the first's takes them back", !Can::filter_active(3) && Can::filter_initializing());
            Other::release_instance();
            quiet();
        }
    }
    /// The number the first filter of a bank of instance 1's FIFO 0 has, by
    /// the shapes the banks below it hold now.
    static uint8_t first_of(uint8_t bank) {
        uint8_t n = 0;
        for (uint8_t b = 0; b < bank; ++b) {
            const auto f = Can::filter(b);
            if (f && f->fifo == 0u) {
                n = static_cast<uint8_t>(n + (f->scale == CanFilterScale::single32 ? 1u : 2u) *
                                                 (f->mode == CanFilterMode::list ? 2u : 1u));
            }
        }
        return n;
    }

    // =============================================================================
    // o, p - two nodes
    // =============================================================================

    /// The bus of a pair, spelled once so that a desk without one
    /// instantiates none of it.
    template <uint8_t second_n>
    struct Bus {
        using Left = Can;
        using Right = Bxcan<C, second_n>;
        static constexpr CanTiming rate = timing_at(Desk::bus_hz);
        static_assert(can_timing_valid(rate));

        static void join() {
            using LeftTx = typename C::template Pad<Desk::tx>;
            using RightTx = typename C::template Pad<Desk::second_tx>;
            Left::template claim_rx_pad<Desk::rx>(Desk::pull_up);
            Right::template claim_rx_pad<Desk::second_rx>(Desk::pull_up);
            LeftTx::function(Desk::tx.function, {.pull = Desk::pull_up, .open_drain = true});
            RightTx::function(Desk::second_tx.function, {.pull = Desk::pull_up, .open_drain = true});
            settle();
        }
        static bool up(const CanOptions& a = {}, const CanOptions& b = {}, bool right_silent = false) {
            quiet();
            Right::clock(true);
            join();
            const uint8_t split = Right::first_bank();
            const bool ok = Left::init_mode(true) && Left::options(a) && Left::timing(rate) &&
                            window<Left>(can_filter_accept_all(0)) && Right::init_mode(true) && Right::options(b) &&
                            Right::timing(rate, false, right_silent) && window<Right>(can_filter_accept_all(split)) &&
                            Left::start() && Right::start();
            time(20);
            return ok;
        }
        static void time(uint32_t n) { pause(bits(n, rate)); }
        /// Whether what the first node sends, looped back inside, reaches the
        /// second one's pad: the jumpers. The pad itself is read: the second node
        /// sleeps, and the manual does not say that MSR.RX follows the pin then.
        static bool joined() {
            quiet();
            Right::clock(true);
            join();
            bool heard = false;
            const bool ok = Left::init_mode(true) && Left::timing(rate, true, false) && Left::start();
            const auto mb = Left::transmit(make(0, 8));
            (void)wait(
                [&] {
                    heard = heard || !C::template Pad<Desk::second_rx>::read();
                    return !mb || Left::result(*mb).completed;
                },
                bits(2u * frame_time, rate));
            return ok && heard;
        }
        /// One frame from A to B: sent, acknowledged, received whole, and not
        /// heard by its sender.
        template <typename A, typename B>
        static bool carry(const CanFrame& f) {
            if (!send<A>(f, rate)) {
                return false;
            }
            const auto got = B::receive(0);
            return got && same(f, *got) && A::pending(0) == 0u && B::pending(0) == 0u;
        }
        template <typename A>
        static bool untouched() {
            const CanErrorCounters e = A::error_counters();
            return e.transmit == 0u && e.receive == 0u && A::last_error() == CanError::none;
        }
        /// The left node's long frame on the wire, past its identifier, where
        /// another could still join: time for both to ask for what comes after.
        static CanFrame blocker() { return make(0x7FF, 8); }
        static bool occupy() {
            const bool on = Left::transmit(blocker()).has_value() &&
                            wait([] { return Left::transmitting(); }, bits(100, rate));
            time(20);
            return on;
        }
        static bool drained() {
            const bool ok = wait([] { return Left::free_mailboxes() == 3u && Right::free_mailboxes() == 3u; },
                                 bits(6u * frame_time, rate));
            time(2);
            return ok;
        }
        /// Both ask while a long frame is on the wire, so both start with the
        /// same bit. The right node hears the long frame and, of the two that
        /// follow, the left's; each hears the other's alone, and which went
        /// first is the order in which the two were done.
        static bool contend(const CanFrame& winner, const CanFrame& loser, bool left_wins) {
            bool ok = up() && occupy();
            const auto l = Left::transmit(left_wins ? winner : loser);
            const auto r = Right::transmit(left_wins ? loser : winner);
            ok = ok && l && r && Left::transmitting();
            // Received by the one that lost while its own still waits.
            ok = ok && wait([&] { return left_wins ? Left::result(*l).completed : Right::result(*r).completed; },
                            bits(4u * frame_time, rate));
            ok = ok && !(left_wins ? Right::result(*r).completed : Left::result(*l).completed);
            ok = drained() && ok && Left::result(*l).ok && Right::result(*r).ok;
            const auto long_one = Right::receive(0);
            const auto from_left = Right::receive(0);
            const auto from_right = Left::receive(0);
            return ok && long_one && from_left && from_right && same(blocker(), *long_one) &&
                   same(left_wins ? winner : loser, *from_left) && same(left_wins ? loser : winner, *from_right) &&
                   untouched<Left>() && untouched<Right>();
        }
    };

    static void two_nodes() {
        auto& bench = Desk::bench;
        if constexpr (has_second && Desk::bus_hz != 0u) {
            using B = Bus<2>;
            using Left = typename B::Left;
            using Right = typename B::Right;
            if (!B::joined()) {
                bench.skip("the four pads are not joined");
                quiet();
                return;
            }
            bool ok = B::up();
            for (uint8_t length = 0; length <= 8u; ++length) {
                ok = B::template carry<Left, Right>(make(0x100u + length, length, length)) && ok;
                ok = B::template carry<Right, Left>(make(0x1200'0000u + length, length, length, true)) && ok;
            }
            ok = B::template carry<Left, Right>(ask(0x3A5, 6)) && B::template carry<Right, Left>(ask(0x5A3, 0)) && ok;
            bench.verdict("frames both ways, acknowledged, and the sender does not hear itself", ok);
            bench.verdict("and neither node counted an error",
                          B::template untouched<Left>() && B::template untouched<Right>());
            const auto mb = Left::transmit(make(0x1F, 8));
            ok = mb && wait([] { return Right::receiving(); }, bits(100, B::rate)) && !Right::transmitting() &&
                 Left::transmitting() && !Left::receiving() && ended<Left>(*mb, 2u * frame_time, B::rate) &&
                 Right::release(0);
            B::time(20);
            bench.verdict("each says which of the two it is doing", ok && !Right::receiving() && !Left::transmitting());

            ok = B::contend(make(0x122, 4, 1), make(0x123, 4, 2), true) &&
                 B::contend(make(0x122, 4, 3), make(0x123, 4, 4), false);
            bench.verdict("two that start together: the lower identifier first, the other right after, and no error", ok);
            ok = B::contend(make(0x155, 4, 5), make(0x155uL << 18, 4, 6, true), true) &&
                 B::contend(make(0x0AAA'AAA8, 4, 7, true), make(0x0AAA'AAA9, 4, 8, true), false) &&
                 B::contend(make(0x210, 0), ask(0x210, 0), true);
            bench.verdict("standard before extended with the same upper bits, data before remote, to the last bit", ok);

            ok = B::up({}, {.no_retransmit = true}) && B::occupy();
            const auto l = Left::transmit(make(1, 1));
            const auto r = Right::transmit(make(2, 1));
            ok = ok && l && r && Left::transmitting();
            ok = B::drained() && ok;
            const CanTxResult lost = Right::result(*r);
            ok = ok && Left::result(*l).ok && lost.completed && !lost.ok && lost.arbitration_lost && !lost.error;
            B::time(200);
            bench.verdict("with no_retransmit the loser is over, its arbitration lost",
                          ok && Left::pending(0) == 0u && Right::pending(0) == 2u);
            quiet();
        }
    }

    static void listeners() {
        auto& bench = Desk::bench;
        if constexpr (has_second && Desk::bus_hz != 0u) {
            using B = Bus<2>;
            using Left = typename B::Left;
            using Right = typename B::Right;
            if (!B::joined()) {
                bench.skip("the four pads are not joined");
                quiet();
                return;
            }
            // Nobody to acknowledge: the transmitter goes passive and stays there.
            bool ok = B::up() && Right::init_mode(true);
            const CanFrame f = make(0x31, 8);
            auto mb = Left::transmit(f);
            ok = ok && mb;
            B::time(6000);
            ok = ok && Left::last_error() == CanError::acknowledge && Left::error_state() == CanErrorState::passive &&
                 !Left::mailbox_empty(*mb);
            bench.verdict("a node alone repeats its frame, error passive, and is never off the bus", ok);
            bench.equals("its counter stops where it turned passive", Left::tec(), 128u);
            ok = Right::start() && ended<Left>(*mb, 20u * frame_time, B::rate);
            const auto got = Right::receive(0);
            ok = ok && Left::result(*mb).ok && got && same(f, *got);
            bench.verdict("with another on the bus the same frame arrives", ok);
            bench.equals("a frame delivered takes one from the counter", Left::tec(), 127u);
            bench.verdict("which ends the passive state", Left::error_state() == CanErrorState::warning);

            // A silent node takes the frame it does not acknowledge only when
            // another does, and there is none.
            ok = B::up({.no_retransmit = true}, {}, true);
            mb = Left::transmit(make(0x32, 4));
            ok = ok && mb && ended<Left>(*mb, 2u * frame_time, B::rate);
            const CanTxResult r = Left::result(*mb);
            B::time(100);
            bench.verdict("a node that only listens acknowledges nothing",
                          ok && r.completed && !r.ok && r.error && Left::last_error() == CanError::acknowledge &&
                              Right::pending(0) == 0u);
            quiet();
        }
    }
};

} // namespace brio
