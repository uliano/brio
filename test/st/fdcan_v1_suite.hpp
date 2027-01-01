/*
 * fdcan_v1_suite.hpp
 *
 * The test suite of ST's FDCAN, version 1 (brio/st/fdcan_v1.hpp): one set of
 * letters for every chip that carries the block, and for its model on a PC.
 * It judges the driver against the block's description, the manual's
 * (RM0440 chapter 44, the same text as RM0444's 36 and RM0481's 60) and the
 * registers' (brio/st/regs/fdcan_v1.hpp), and it judges nothing else: not
 * the core that runs it, not its compiler, not the family's other drivers.
 * So a chip runs it once for the version, and a second chip with the same
 * block needs it only to prove its table.
 *
 * NO WIRE is needed for most of it. In internal loop-back a node hears its
 * own frames inside the chip, whole and checked, with neither pad claimed.
 * The error machine needs a bus that answers nothing, and the receive pad's
 * own pull is one: up, the line is recessive for ever; down, it is stuck
 * dominant. Nothing may be connected to the two pads the desk names.
 *
 * TWO NODES need two instances on one wire. The four pads joined by jumpers
 * are a bus with no transceiver: the transmit pads open drain, a pull-up on
 * the wire, and dominant wins. A desk that has it names the two instances;
 * without it those letters are not there.
 *
 * THE DESK is the type the suite is a template over, everything that is not
 * the block:
 *
 *     struct Desk {
 *         using Chip = ...;                  // the chip's table of the block (FdcanV1Chip)
 *         using Clock = ...;                 // the program's clock, running, and
 *         static constexpr Clock clock{};    // one object of it
 *         static constexpr uint8_t node = 1;                     // the instance under test
 *         static constexpr Chip::PinSel rx{...}, tx{...};        // its pads, with nothing on them
 *         static constexpr Chip::FdcanClock kernel = ...;        // a kernel clock that runs,
 *         static constexpr uint32_t kernel_hz = ...;             // and its rate
 *         static constexpr uint8_t left = 0, right = 0;          // two instances on one wire, or 0
 *         static constexpr Chip::PinSel left_rx{...}, left_tx{...}, right_rx{...}, right_tx{...};
 *         static constexpr uint32_t bus_hz = 125'000;            // what that wire can carry
 *         static constexpr auto pull_up = ..., pull_down = ...;  // the family's words
 *         static uint32_t cycles();          // a counter at Clock::hz, 32 bits, that
 *                                            // interrupts masked for long do not stop
 *         static void idle();                // one turn of a wait with no register in it
 *         using Console = ...;               // where print() goes
 *         static inline ... bench;           // a TestBench, or anything with its verdicts' verbs
 *     };
 *     using Suite = brio::FdcanV1Suite<Desk>;
 *
 * The program binds Suite::isr(0) and Suite::isr(1) to the vectors of the
 * instance's two lines, calls Suite::letters() once and drives the bench's
 * menu.
 *
 * HOW A VERDICT STAYS INDEPENDENT OF THE CORE. No letter needs the core to
 * be quick: at most three frames are requested together and three elements
 * wait in a FIFO until they are read. Lengths are judged by the block's own
 * timestamps, exactly, against the number of bits the frame has on the wire,
 * computed here from the standard's stuffing rule (length_of()). A time read
 * with the core's counter is a pair, the last look that did not see the
 * event and the first that did, and the verdict asks whether the bounds
 * meet that pair; a slow core makes the pair wide and never the answer
 * wrong. What the core costs is printed and fails nothing.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <array>
#include <optional>

#include "st/fdcan_v1.hpp"
#include "util/print.hpp"
#include "util/register.hpp"

#include "suite_tools.hpp"

namespace brio {

template <typename Desk>
class FdcanV1Suite : SuiteTools<Desk> {
    using Tools = SuiteTools<Desk>;
    using Tools::say;
    using Tools::settle;
    using Tools::wait;
    using Tools::word;

    using C = typename Desk::Chip;
    using Regs = FdcanV1Regs;
    using Ram = FdcanV1Ram;
    using Cccr = Regs::Cccr;
    using Can = FdcanV1<C, Desk::node>;
    using First = FdcanV1<C, 1>;
    using RxPad = FdcanV1Pad<C, Desk::rx>;
    using TxPad = FdcanV1Pad<C, Desk::tx>;

    static constexpr bool pair = Desk::left != 0u && Desk::right != 0u;
    /// Another instance of the chip, 0 where there is none.
    static constexpr uint8_t other = Desk::node != 1u ? 1u : C::template present<2>() ? 2u : 0u;

    // ---- the timings, off the desk's kernel clock ---------------------------

    static constexpr FdcanBitTiming nominal_at(uint32_t hz) {
        for (const uint16_t sample : {875, 800, 750}) {
            if (const auto t = fdcan_bit_timing_for(Desk::kernel_hz, hz, sample)) {
                return *t;
            }
        }
        return {};
    }
    static constexpr std::optional<FdcanBitTiming> data_at(uint32_t hz) {
        for (const uint16_t sample : {875, 800, 750}) {
            if (const auto t = fdcan_data_timing_for(Desk::kernel_hz, hz, sample)) {
                return t;
            }
        }
        return std::nullopt;
    }
    /// The fastest data rate the block is specified for that the kernel
    /// clock divides to.
    static constexpr FdcanBitTiming fastest_data() {
        for (const uint32_t hz : {8'000'000, 5'000'000, 4'000'000, 2'000'000}) {
            if (const auto t = data_at(hz)) {
                return *t;
            }
        }
        return {};
    }
    static constexpr FdcanBitTiming nominal = nominal_at(1'000'000);
    static constexpr FdcanBitTiming slow = nominal_at(62'500);
    static constexpr FdcanBitTiming data = fastest_data();
    static_assert(fdcan_nominal_timing_valid(nominal) && fdcan_nominal_timing_valid(slow) &&
                      fdcan_data_timing_valid(data),
                  "the kernel clock gives 1 Mbit/s, 62.5 kbit/s and a data rate of 2 Mbit/s or more");

    /// Kernel clocks in cycles of the desk's counter.
    static constexpr uint32_t cycles_of(uint64_t kernel_clocks) {
        return static_cast<uint32_t>(kernel_clocks * Desk::Clock::hz / Desk::kernel_hz);
    }
    static constexpr uint32_t bits(uint32_t n, const FdcanBitTiming& t = nominal) {
        return cycles_of(static_cast<uint64_t>(n) * t.clocks_per_bit());
    }
    /// Longer than any frame: 64 bytes at the nominal rate, stuffed.
    static constexpr uint32_t frame_time = 900;

public:
    FdcanV1Suite() = delete;

    static void letters() {
        auto& b = Desk::bench;
        b.letter('a', "the registers and the message RAM of every instance", registers);
        b.letter('b', "the driver's verbs: what each writes, and what is refused on the bus", verbs);
        b.letter('c', "INIT and CCE: the handshake, and what setting CCE resets", states);
        b.letter('d', "the bit timing: the search, and the rate in kernel clocks", timing);
        b.letter('e', "classic frames: every length, both identifiers, the elements' words", classic);
        b.letter('f', "CAN FD frames: every length, the switch of the rate, ESI, the delay", fd_frames);
        b.letter('g', "how long a frame is, bit by bit", lengths);
        b.letter('h', "the filters", filters);
        b.letter('i', "the receive FIFOs: full, lost, overwritten, read out of turn", fifos);
        b.letter('j', "the transmit buffers: FIFO, queue, cancellation, the event FIFO", transmit);
        b.letter('k', "the timestamp and the timeout counters", counters);
        b.letter('l', "the interrupts: two lines, seven groups", interrupts);
        b.letter('m', "errors on a line that answers nothing", errors);
        b.letter('n', "the test register, the pads, and the modes that send nothing", modes);
        b.letter('o', "power-down", power_down);
        b.letter('p', "what the instances share", shared);
        if constexpr (pair) {
            b.letter('q', "two nodes: frames both ways, and arbitration", two_nodes);
            b.letter('r', "two nodes that disagree, and a node alone", disagreement);
        }
    }

    /// The body of the instance's line 0 or 1.
    static void isr(uint8_t line) {
        const uint32_t served = Can::isr(line);
        taken_[line] = taken_[line] | served;
        entries_[line] = entries_[line] + 1u;
    }

private:
    static inline volatile uint32_t taken_[2] = {};
    static inline volatile uint32_t entries_[2] = {};

    // =============================================================================
    // The tools
    // =============================================================================

    /// Nothing of the last letter left: lines masked, block reset, pads free.
    static void quiet() {
        C::Interrupts::disable(Can::irq0());
        C::Interrupts::disable(Can::irq1());
        Can::bus_clock(true);
        Can::reset();
        RxPad::release();
        TxPad::release();
        forget();
    }
    /// What the interrupt bodies have noted, empty.
    static void forget() {
        for (uint8_t line = 0; line < 2u; ++line) {
            taken_[line] = 0;
            entries_[line] = 0;
        }
    }

    static constexpr FdcanConfig base() {
        FdcanConfig c{};
        c.nominal = nominal;
        c.data = data;
        c.mode = FdcanMode::internal_loop_back;
        return c;
    }
    static constexpr FdcanConfig base_fd() {
        FdcanConfig c = base();
        c.fd = FdcanFd::on_with_bit_rate_switch;
        return c;
    }
    /// The block reset and configured, still in INIT.
    static bool prepare(const FdcanConfig& c) {
        Can::bus_clock(true);
        Can::reset();
        return Can::kernel_clock(Desk::kernel) && Can::enter(c);
    }
    static bool up(const FdcanConfig& c) {
        const bool ok = prepare(c) && Can::start();
        if (!ok) {
            Desk::bench.verdict("the block comes up", false);
        }
        return ok;
    }

    /// A data frame whose every byte is told from its neighbours.
    static FdcanFrame make(uint32_t id, uint8_t length, uint32_t salt = 0, bool extended = false) {
        FdcanFrame f{};
        f.id = id;
        f.extended = extended;
        f.length = length;
        f.marker = static_cast<uint8_t>(0xA5u ^ (id + salt));
        for (uint8_t i = 0; i < length; ++i) {
            f.data[i] = static_cast<uint8_t>(word(salt * 64u + i) >> 8);
        }
        return f;
    }
    static FdcanFrame make_fd(uint32_t id, uint8_t length, bool brs, uint32_t salt = 0, bool extended = false) {
        FdcanFrame f = make(id, length, salt, extended);
        f.fd = true;
        f.bit_rate_switch = brs;
        return f;
    }
    /// What went out is what came in, the receiver's own fields apart.
    static bool same(const FdcanFrame& sent, const FdcanFrame& got) {
        bool ok = got.id == sent.id && got.extended == sent.extended && got.remote == sent.remote &&
                  got.fd == sent.fd && got.bit_rate_switch == sent.bit_rate_switch &&
                  got.length == sent.length;
        for (uint8_t i = 0; i < got.length; ++i) {
            ok = ok && got.data[i] == (sent.remote ? 0u : sent.data[i]);
        }
        return ok;
    }
    /// One bit time. What the block changes on one occasion - a flag, a FIFO's
    /// level, an element in the message RAM, a counter - it need not change
    /// in one clock, and the manual gives no order: a letter that has seen
    /// one of them lets this pass before it reads another. The next frame is
    /// three bits away at the least.
    static void beat() { (void)wait([] { return false; }, bits(1)); }
    static bool done(uint8_t mask, uint32_t frames = 1) {
        const bool sent = wait([mask] { return (Can::tx_occurred() & mask) == mask; }, bits(frames * frame_time));
        beat();
        return sent;
    }
    /// Send one frame and see it through.
    static bool send(const FdcanFrame& f) {
        const auto b = Can::tx_put(f);
        return b && done(static_cast<uint8_t>(1u << *b));
    }
    /// Send one frame, and take it and its event out again.
    static bool loop(const FdcanFrame& f, FdcanFrame& got, FdcanTxEvent& event) {
        return send(f) && Can::rx_read(0, got) && Can::event_read(event);
    }
    static bool loop(const FdcanFrame& f) {
        FdcanFrame got{};
        FdcanTxEvent event{};
        return loop(f, got, event) && same(f, got);
    }

    /// When something happened, in cycles after an act of this program: not
    /// before `least`, not after `most`.
    struct Span {
        bool came = false;
        uint32_t least = 0;
        uint32_t most = 0;
    };
    /// Wait for `cond`. The act that starts the time was done between the
    /// counter's `from` and `to`.
    template <typename Cond>
    static Span watch(Cond cond, uint32_t from, uint32_t to, uint32_t limit) {
        Span s{};
        for (;;) {
            const uint32_t look = Desk::cycles();
            if (cond()) {
                s.came = true;
                s.most = Desk::cycles() - from;
                return s;
            }
            s.least = look - to > 0x7FFF'FFFFUL ? 0u : look - to;
            if (look - from > limit) {
                return s;
            }
            Desk::idle();
        }
    }
    static void timed(const char* name, const Span& s, uint32_t least_bits, uint32_t most_bits,
                      const FdcanBitTiming& t = nominal) {
        const bool ok = s.came && s.least <= bits(most_bits, t) && s.most >= bits(least_bits, t);
        Desk::bench.verdict(name, ok);
        say("between ", s.least / bits(1, t), " and ", s.most / bits(1, t) + 1u, " bit times, asked ", least_bits,
            " to ", most_bits);
    }

    // ---- the length of a frame on the wire ----------------------------------

    /// Bits at the nominal rate and at the data rate, from the start of
    /// frame to the end of the end of frame.
    struct Length {
        uint32_t slow = 0;
        uint32_t fast = 0;
    };
    /// ISO 11898-1's arithmetic. Up to the end of the data, and in a classic
    /// frame of the checksum too, five equal bits are followed by a sixth of
    /// the other kind. An FD checksum has its stuff bits at fixed places
    /// instead, one before every four bits of it and of the stuff count.
    static Length length_of(const FdcanFrame& f) {
        struct Counter {
            Length n{};
            uint32_t sum = 0;       // the classic checksum
            uint8_t run = 0;
            bool last = true;
            bool fast = false;
            void count() { ++(fast ? n.fast : n.slow); }
            void put(bool bit, bool summed = true) {
                if (run == 5u) {
                    count();
                    last = !last;
                    run = 1;
                }
                count();
                run = bit == last ? static_cast<uint8_t>(run + 1u) : uint8_t{1};
                last = bit;
                if (summed) {
                    const bool top = ((sum >> 14) & 1u) != bit;
                    sum = ((sum << 1) & 0x7FFFu) ^ (top ? 0x4599u : 0u);
                }
            }
            void put(uint32_t value, uint8_t width, bool summed) {
                for (uint8_t i = width; i > 0u; --i) {
                    put(((value >> (i - 1u)) & 1u) != 0u, summed);
                }
            }
        };
        Counter c{};
        c.put(false);
        if (f.extended) {
            c.put(f.id >> 18, 11, true);
            c.put(3u, 2, true);                     // SRR and IDE
            c.put(f.id & 0x3FFFFu, 18, true);
            c.put(f.remote);
        } else {
            c.put(f.id, 11, true);
            c.put(f.remote);
            c.put(false);                           // IDE
        }
        c.put(f.fd);
        if (f.fd) {
            c.put(false);                           // res
            c.put(f.bit_rate_switch);
            c.fast = f.bit_rate_switch;
            c.put(f.error_state_indicator);
        } else if (f.extended) {
            c.put(false);                           // r0
        }
        c.put(fdcan_length_to_dlc(f.length), 4, true);
        for (uint8_t i = 0; i < (f.remote ? 0u : f.length); ++i) {
            c.put(f.data[i], 8, true);
        }
        if (f.fd) {
            const uint32_t field = 4u + (f.length > 16u ? 21u : 17u);
            for (uint32_t i = 0; i < field + (field + 3u) / 4u; ++i) {
                c.count();
            }
        } else {
            const uint32_t sum = c.sum;
            c.put(sum, 15, false);
            if (c.run == 5u) {
                c.count();
            }
        }
        c.count();            // the CRC delimiter
        c.fast = false;
        c.n.slow += 1u + 1u + 7u;   // acknowledge, its delimiter, the end of frame
        return c.n;
    }

    // =============================================================================
    // a - the registers, the message RAM
    // =============================================================================

    template <uint8_t n>
    static void registers_of() {
        using F = FdcanV1<C, n>;
        static constexpr std::array<const char*, 3> name{"FDCAN1", "FDCAN2", "FDCAN3"};
        auto& bench = Desk::bench;
        F::reset();
        auto* const block = reinterpret_cast<typename C::Word*>(&F::regs());
        bool resets = true;
        for (const Register& r : Regs::registers) {
            if ((r.offset == Regs::Ckdiv::reg.offset && n != 1u) || r.offset == Regs::Test::reg.offset) {
                continue;   // the divider is the first's alone; TEST shows the receive pin
            }
            const uint32_t v = block[r.offset / 4u];
            if (v != r.reset) {
                say(r.name, " after reset ", hex(v), " for ", hex(r.reset));
                resets = false;
            }
        }
        bench.verdict(name[n - 1u], ": every register reads its reset value after the RCC's reset", resets);

        bool holds = F::init_mode(true) && F::configuration(true);
        for (const Register& r : Regs::registers) {
            const uint32_t writable = r.bits(Access::rw);
            // CCCR and TEST have their own letters; the acknowledge registers
            // name elements, and there is none.
            if (writable == 0u || r.offset == Cccr::reg.offset || r.offset == Regs::Test::reg.offset ||
                r.offset == Regs::Rxf0a::reg.offset || r.offset == Regs::Rxf1a::reg.offset ||
                r.offset == Regs::Txefa::reg.offset || (r.offset == Regs::Ckdiv::reg.offset && n != 1u)) {
                continue;
            }
            // Every writable bit up, then every one down; a list of filters is
            // no longer than its maximum.
            const uint32_t ones = r.offset == Regs::Rxgfc::reg.offset
                                      ? (writable & ~(Regs::Rxgfc::lss | Regs::Rxgfc::lse)) |
                                            Regs::Rxgfc::lss.of(Ram::standard_filters) |
                                            Regs::Rxgfc::lse.of(Ram::extended_filters)
                                      : writable;
            block[r.offset / 4u] = ones;
            const uint32_t read_up = block[r.offset / 4u] & writable;
            block[r.offset / 4u] = 0;
            const uint32_t read_down = block[r.offset / 4u] & writable;
            block[r.offset / 4u] = r.reset & writable;
            if (read_up != ones || read_down != 0u) {
                say(r.name, " wrote ", hex(ones), " read ", hex(read_up), ", wrote 0 read ", hex(read_down));
                holds = false;
            }
        }
        F::reset();
        bench.verdict(name[n - 1u], ": with INIT and CCE set every writable bit holds a one and a zero", holds);
    }
    template <uint8_t n>
    static void each_instance() {
        if constexpr (C::template present<n>()) {
            registers_of<n>();
        }
        if constexpr (n < 3u) {
            each_instance<static_cast<uint8_t>(n + 1u)>();
        }
    }
    static void registers() {
        auto& bench = Desk::bench;
        quiet();
        each_instance<1>();
        bench.equals("the byte order the core reads", Can::endianness(), 0x87654321u);
        say("core release ", hex(Can::core_release()));

        // The message RAM: every word its own, and cleared alone.
        for (uint16_t i = 0; i < Can::ram_words; ++i) {
            (void)Can::set_ram_word(i, word(i));
        }
        if constexpr (other != 0u) {
            for (uint16_t i = 0; i < Can::ram_words; ++i) {
                (void)FdcanV1<C, other>::set_ram_word(i, ~word(i));
            }
        }
        bool kept = !Can::set_ram_word(Can::ram_words, 0) && Can::ram_word(Can::ram_words) == 0u;
        for (uint16_t i = 0; i < Can::ram_words; ++i) {
            kept = kept && Can::ram_word(i) == word(i);
        }
        bench.verdict("the 212 words of the message RAM keep 212 different values, and there is no 213th", kept);
        Can::clear_ram();
        bool zero = true;
        for (uint16_t i = 0; i < Can::ram_words; ++i) {
            zero = zero && Can::ram_word(i) == 0u;
        }
        if constexpr (other != 0u) {
            for (uint16_t i = 0; i < Can::ram_words; ++i) {
                zero = zero && FdcanV1<C, other>::ram_word(i) == ~word(i);
            }
        }
        bench.verdict("clear_ram() clears them all, and no other instance's", zero);
        quiet();
    }

    // =============================================================================
    // b - the verbs
    // =============================================================================

    struct Row {
        const char* name;
        bool (*verb)();
        uint16_t offset;
        uint32_t expected;
    };
    static void verbs() {
        auto& bench = Desk::bench;
        quiet();
        static constexpr FdcanBitTiming odd{.brp = 5, .tseg1 = 9, .tseg2 = 6, .sjw = 3};

        // The value each verb puts in its register, in the manual's own
        // digits, over the reset value; CCCR has INIT and CCE set, 0x3.
        static constexpr uint16_t cccr = Cccr::reg.offset;
        static constexpr uint16_t rxgfc = Regs::Rxgfc::reg.offset;
        static constexpr Row rows[] = {
            {"restricted", [] { return Can::restricted(true); }, cccr, 0x0007},
            {"bus_monitor", [] { return Can::bus_monitor(true); }, cccr, 0x0023},
            {"auto_retransmit(false)", [] { return Can::auto_retransmit(false); }, cccr, 0x0043},
            {"test_mode", [] { return Can::test_mode(true); }, cccr, 0x0083},
            {"fd_mode(on)", [] { return Can::fd_mode(FdcanFd::on); }, cccr, 0x0103},
            {"fd_mode(bit rate switch)", [] { return Can::fd_mode(FdcanFd::on_with_bit_rate_switch); }, cccr, 0x0303},
            {"protocol_exception_disable", [] { return Can::protocol_exception_disable(true); }, cccr, 0x1003},
            {"edge_filtering", [] { return Can::edge_filtering(true); }, cccr, 0x2003},
            {"transmit_pause", [] { return Can::transmit_pause(true); }, cccr, 0x4003},
            {"non_iso", [] { return Can::non_iso(true); }, cccr, 0x8003},
            {"nominal_timing", [] { return Can::nominal_timing(odd); }, Regs::Nbtp::reg.offset, 0x0605'0906},
            {"data_timing", [] { return Can::data_timing(odd); }, Regs::Dbtp::reg.offset, 0x0005'0963},
            {"data_timing(compensated)", [] { return Can::data_timing(odd, true); }, Regs::Dbtp::reg.offset,
             0x0085'0963},
            {"delay_compensation_offsets", [] { return Can::delay_compensation_offsets(0x55, 0x2A); },
             Regs::Tdcr::reg.offset, 0x552A},
            {"ram_watchdog", [] { return Can::ram_watchdog(0xA5); }, Regs::Rwd::reg.offset, 0x00A5},
            {"filter_lists", [] { return Can::filter_lists(21, 5); }, rxgfc, 0x0515'0000},
            {"filter_lists(most)", [] { return Can::filter_lists(28, 8); }, rxgfc, 0x081C'0000},
            {"non_matching(1, reject)",
             [] { return Can::non_matching(FdcanNonMatching::fifo1, FdcanNonMatching::reject); }, rxgfc, 0x0018},
            {"non_matching(reject, 1)",
             [] { return Can::non_matching(FdcanNonMatching::reject, FdcanNonMatching::fifo1); }, rxgfc, 0x0024},
            {"reject_remote(standard)", [] { return Can::reject_remote(true, false); }, rxgfc, 0x0002},
            {"reject_remote(extended)", [] { return Can::reject_remote(false, true); }, rxgfc, 0x0001},
            {"fifo_overwrite(0)", [] { return Can::fifo_overwrite(true, false); }, rxgfc, 0x0200},
            {"fifo_overwrite(1)", [] { return Can::fifo_overwrite(false, true); }, rxgfc, 0x0100},
            {"extended_mask", [] { return Can::extended_mask(0x0AAA'5555); }, Regs::Xidam::reg.offset, 0x0AAA'5555},
            {"tx_queue_mode", [] { return Can::tx_queue_mode(true); }, Regs::Txbc::reg.offset, 0x0100'0000},
            {"timestamp(internal, 16)", [] { return Can::timestamp(FdcanTimestamp::internal, 16); },
             Regs::Tscc::reg.offset, 0x000F'0001},
            {"timestamp(external)", [] { return Can::timestamp(FdcanTimestamp::external_tim3); },
             Regs::Tscc::reg.offset, 0x0002},
            {"timeout(FIFO 1)", [] { return Can::timeout(FdcanTimeoutMode::rx_fifo1, 0x1234, true); },
             Regs::Tocc::reg.offset, 0x1234'0007},
            {"timeout(events, off)", [] { return Can::timeout(FdcanTimeoutMode::tx_event_fifo, 0x8001, false); },
             Regs::Tocc::reg.offset, 0x8001'0002},
        };
        /// The ones the block takes at any time.
        static constexpr Row open[] = {
            {"interrupts", [] { return Can::interrupts(0x00A5'5AA5, true); }, Regs::Ie::reg.offset, 0x00A5'5AA5},
            {"interrupt_line", [] { return Can::interrupt_line(0x55, 1); }, Regs::Ils::reg.offset, 0x55},
            {"interrupt_lines(1)", [] { Can::interrupt_lines(false, true); return true; }, Regs::Ile::reg.offset, 2},
            {"interrupt_lines(0)", [] { Can::interrupt_lines(true, false); return true; }, Regs::Ile::reg.offset, 1},
            {"tx_buffer_interrupts", [] { return Can::tx_buffer_interrupts(5); }, Regs::Txbtie::reg.offset, 5},
            {"tx_cancel_interrupts", [] { return Can::tx_cancel_interrupts(6); }, Regs::Txbcie::reg.offset, 6},
        };
        auto* const block = reinterpret_cast<typename C::Word*>(&Can::regs());
        const auto configurable = [] {
            Can::reset();
            return Can::kernel_clock(Desk::kernel) && Can::init_mode(true) && Can::configuration(true);
        };
        const auto wrote = [&](const Row& r) {
            const bool took = r.verb();
            // RWD shows a live counter beside its field.
            const uint32_t v = block[r.offset / 4u] & (r.offset == Regs::Rwd::reg.offset ? Regs::Rwd::wdc.mask : ~0u);
            if (!took || v != r.expected) {
                say(r.name, " answered ", took, ", its register ", hex(v), " for ", hex(r.expected));
                return false;
            }
            return true;
        };
        bool all = true;
        for (const Row& r : rows) {
            all = configurable() && all;
            all = wrote(r) && all;
        }
        for (const Row& r : open) {
            all = configurable() && all;
            all = wrote(r) && all;
        }
        bench.verdict("with INIT and CCE set each verb writes the bits the manual gives it, and no other", all);

        // The way back, each from its own bit set beside another.
        all = configurable() && Can::fd_mode(FdcanFd::on_with_bit_rate_switch) && Can::bus_monitor(true) &&
              Can::auto_retransmit(false) && Can::non_iso(true) && Can::transmit_pause(true) &&
              Can::edge_filtering(true) && Can::protocol_exception_disable(true);
        all = all && Can::regs().CCCR == 0xF363u && Can::bus_monitor() && !Can::auto_retransmit() && Can::non_iso() &&
              Can::transmit_pause() && Can::edge_filtering() && Can::protocol_exception_disable() &&
              Can::fd_mode() == FdcanFd::on_with_bit_rate_switch;
        all = all && Can::non_iso(false) && Can::regs().CCCR == 0x7363u && Can::bus_monitor(false) &&
              Can::regs().CCCR == 0x7343u && Can::auto_retransmit(true) && Can::regs().CCCR == 0x7303u &&
              Can::fd_mode(FdcanFd::on) && Can::fd_mode() == FdcanFd::on && Can::regs().CCCR == 0x7103u &&
              Can::fd_mode(FdcanFd::off) && Can::transmit_pause(false) && Can::regs().CCCR == 0x3003u &&
              Can::edge_filtering(false) && Can::protocol_exception_disable(false) && Can::regs().CCCR == 0x3u;
        all = all && Can::filter_lists(28, 8) && Can::fifo_overwrite(true, true) && Can::reject_remote(true, true) &&
              Can::non_matching(FdcanNonMatching::reject, FdcanNonMatching::reject) &&
              Can::global_filter_config() == 0x081C'032Bu && Can::fifo_overwrite(uint8_t{0}) &&
              Can::fifo_overwrite(uint8_t{1}) && Can::fifo_overwrite(false, true) &&
              !Can::fifo_overwrite(uint8_t{0}) && Can::fifo_overwrite(uint8_t{1}) && Can::reject_remote(false, false) &&
              Can::non_matching(FdcanNonMatching::fifo0, FdcanNonMatching::fifo0) &&
              Can::global_filter_config() == 0x081C'0100u && Can::standard_filter_list() == 28u &&
              Can::extended_filter_list() == 8u && Can::filter_lists(3, 2) &&
              Can::global_filter_config() == 0x0203'0100u && Can::tx_queue_mode(true) && Can::tx_queue_mode() &&
              Can::tx_queue_mode(false) && !Can::tx_queue_mode();
        all = all && Can::interrupts(FdcanFlag::all, true) && Can::interrupts(FdcanFlag::bus_off, false) &&
              Can::interrupts() == (FdcanFlag::all & ~FdcanFlag::bus_off) &&
              Can::interrupts(FdcanFlag::bus_off, true) && Can::interrupts() == FdcanFlag::all &&
              Can::interrupt_line(FdcanGroup::all, 1) && Can::interrupt_line(FdcanGroup::misc, 0) &&
              Can::interrupt_line() == (FdcanGroup::all & ~FdcanGroup::misc);
        Can::interrupt_lines(true, true);
        all = all && Can::interrupt_line_enabled(0) && Can::interrupt_line_enabled(1);
        Can::interrupt_lines(false, true);
        all = all && !Can::interrupt_line_enabled(0) && Can::interrupt_line_enabled(1);
        bench.verdict("each verb takes its own field down and leaves the others", all);

        // Every getter that decodes a register gives what its verb was given.
        all = configurable() && Can::nominal_timing(odd) && Can::data_timing(odd, true) && Can::ram_watchdog(0x5A) &&
              Can::extended_mask(0x1555'AAAA) && Can::timestamp(FdcanTimestamp::internal, 11) &&
              Can::timeout(FdcanTimeoutMode::rx_fifo0, 0xBEEF, true) && Can::tx_buffer_interrupts(3) &&
              Can::tx_cancel_interrupts(4);
        const FdcanBitTiming n = Can::nominal_timing();
        const FdcanBitTiming d = Can::data_timing();
        all = all && n.brp == odd.brp && n.tseg1 == odd.tseg1 && n.tseg2 == odd.tseg2 && n.sjw == odd.sjw &&
              d.brp == odd.brp && d.tseg1 == odd.tseg1 && d.tseg2 == odd.tseg2 && d.sjw == odd.sjw &&
              Can::delay_compensation() && Can::ram_watchdog() == 0x5Au && Can::extended_mask() == 0x1555'AAAAu &&
              Can::timestamp() == FdcanTimestamp::internal && Can::timestamp_prescaler() == 11u &&
              Can::timeout_enabled() && Can::timeout_mode() == FdcanTimeoutMode::rx_fifo0 &&
              Can::timeout_period() == 0xBEEFu && Can::tx_buffer_interrupts() == 3u && Can::tx_cancel_interrupts() == 4u;
        bench.verdict("what a verb was given is what its getter answers", all);

        // An argument the field has no room for writes nothing.
        all = configurable() && !Can::filter_lists(29, 0) && !Can::filter_lists(0, 9) &&
              !Can::extended_mask(0x2000'0000) && !Can::timestamp(FdcanTimestamp::internal, 0) &&
              !Can::timestamp(FdcanTimestamp::internal, 17) && !Can::delay_compensation_offsets(128, 0) &&
              !Can::delay_compensation_offsets(0, 128) && !Can::nominal_timing({.brp = 512, .tseg1 = 9, .tseg2 = 4}) &&
              !Can::nominal_timing({.brp = 0, .tseg1 = 9, .tseg2 = 4, .sjw = 5}) &&
              !Can::data_timing({.brp = 32, .tseg1 = 9, .tseg2 = 4}) && !Can::interrupts(1u << 24, true) &&
              !Can::interrupt_line(0x80, 1) && !Can::interrupt_line(1, 2) && !Can::tx_buffer_interrupts(8) &&
              !Can::tx_cancel_interrupts(8) && !Can::standard_filter(28, {}) && !Can::extended_filter(8, {}) &&
              !Can::standard_filter(0, {.id1 = 0x800}) && !Can::extended_filter(0, {.id2 = 0x2000'0000}) &&
              !Can::tx_put_buffer(3, make(1, 1)) && !Can::tx_put_buffer(0, make(1, 9)) &&
              !Can::tx_put_buffer(0, make(1, 12)) &&
              !Can::tx_put_buffer(0, make_fd(1, 13, false)) && !Can::rx_acknowledge(0, 3) && !Can::rx_acknowledge(2, 0);
        for (const Register& r : Regs::registers) {
            const uint32_t writable = r.bits(Access::rw);
            if (r.offset != cccr && r.offset != Regs::Test::reg.offset &&
                !(r.offset == Regs::Ckdiv::reg.offset && Desk::node != 1u)) {
                all = all && (block[r.offset / 4u] & writable) == (r.reset & writable);
            }
        }
        bench.verdict("an argument past its field is refused and nothing is written", all);

        // On the bus nothing of the configuration moves.
        bool refused = up(base());
        const uint32_t running = Can::regs().CCCR;
        for (const Row& r : rows) {
            const uint32_t before = block[r.offset / 4u];
            if (r.verb() || block[r.offset / 4u] != before) {
                say(r.name, " taken on the bus");
                refused = false;
            }
        }
        refused = refused && !Can::configurable() && !Can::configuration(true) && Can::regs().CCCR == running;
        bench.verdict("with INIT clear every one of them is refused, CCE too, and nothing is written", refused);

        // And with INIT set alone it is CCE that is missing.
        refused = Can::stop() && !Can::configurable();
        for (const Row& r : rows) {
            refused = refused && !r.verb();
        }
        bench.verdict("with CCE clear they are refused as well", refused);

        // enter() is all of them: a configuration with every field away from its default.
        FdcanConfig c = base_fd();
        c.nominal = odd;
        c.data = {.brp = 1, .tseg1 = 7, .tseg2 = 4, .sjw = 2};
        c.transmitter_delay_compensation = true;
        c.tdc_offset = 0x21;
        c.tdc_filter = 0x43;
        c.non_iso = c.disable_auto_retransmit = c.protocol_exception_disable = c.edge_filtering = c.transmit_pause =
            true;
        c.tx_queue = c.rx_fifo0_overwrite = true;
        c.non_matching_standard = FdcanNonMatching::fifo1;
        c.non_matching_extended = FdcanNonMatching::reject;
        c.reject_remote_extended = true;
        c.standard_filters = 9;
        c.extended_filters = 3;
        c.extended_mask = 0x0F0F'0F0F;
        c.timestamp = FdcanTimestamp::internal;
        c.timestamp_prescaler = 4;
        c.timeout_mode = FdcanTimeoutMode::tx_event_fifo;
        c.timeout_enable = true;
        c.timeout_period = 0x4321;
        c.ram_watchdog = 0x77;
        for (uint16_t i = 0; i < Can::ram_words; ++i) {
            (void)Can::set_ram_word(i, ~0u);
        }
        auto& r = Can::regs();
        all = prepare(c) && r.CCCR == 0xF3E3u && r.NBTP == 0x0605'0906u && r.DBTP == 0x0081'0742u &&
              r.TDCR == 0x2143u && (r.TEST & Regs::Test::lbck) != 0u && r.RXGFC == 0x0309'0219u &&
              r.XIDAM == 0x0F0F'0F0Fu && r.TXBC == 0x0100'0000u && r.TSCC == 0x0003'0001u && r.TOCC == 0x4321'0003u &&
              Can::ram_watchdog() == 0x77u;
        for (uint16_t i = 0; i < Can::ram_words; ++i) {
            all = all && Can::ram_word(i) == 0u;
        }
        c = base();
        c.mode = FdcanMode::restricted;
        all = all && Can::enter(c) && r.CCCR == 0x7u && !Can::loop_back() && r.RXGFC == 0u && r.TXBC == 0u;
        c.mode = FdcanMode::bus_monitor;
        all = all && Can::enter(c) && r.CCCR == 0x23u;
        c.mode = FdcanMode::external_loop_back;
        all = all && Can::enter(c) && r.CCCR == 0x83u && Can::loop_back();
        c.mode = FdcanMode::normal;
        all = all && Can::enter(c) && r.CCCR == 0x3u && !Can::loop_back();
        bench.verdict("enter() writes every field of its configuration, clears the message RAM, and undoes the last one",
                      all);

        c = base();
        Can::bus_clock(false);
        all = Can::enter(c) && Can::bus_clock() && Can::start() && send(make(1, 1)) && Can::flags() != 0u &&
              Can::enter(c) && Can::flags() == 0u;
        bench.verdict("enter() opens the clock gate, and clears the flags of the session before", all);

        // A configuration that breaks a rule stops before the first write.
        FdcanConfig bad[] = {base(), base(), base_fd(), base(), base(), base(), base(), base()};
        bad[0].restricted = true;
        bad[1].nominal.sjw = static_cast<uint8_t>(bad[1].nominal.tseg2 + 1u);
        bad[2].data = {.brp = 31, .tseg1 = 31, .tseg2 = 15};
        bad[2].nominal = {.brp = 0, .tseg1 = 5, .tseg2 = 0};
        bad[3].standard_filters = 29;
        bad[4].extended_filters = 9;
        bad[5].extended_mask = 0x2000'0000;
        bad[6].timestamp_prescaler = 17;
        bad[7].tdc_offset = 128;
        Can::reset();
        refused = true;
        for (const FdcanConfig& b : bad) {
            refused = refused && !Can::enter(b) && r.CCCR == 1u;
        }
        bench.verdict("enter() refuses a configuration that breaks a rule, and leaves the block as it was", refused);
        quiet();
    }

    // =============================================================================
    // c - INIT and CCE
    // =============================================================================

    static void states() {
        auto& bench = Desk::bench;
        quiet();
        Can::reset();
        bool ok = Can::kernel_clock(Desk::kernel) && Can::in_init() && !Can::configuration();
        ok = ok && Can::init_mode(false) && !Can::in_init() && !Can::configuration(true) && !Can::configuration();
        bench.verdict("after a reset INIT stands; with INIT clear CCE is refused", ok);
        ok = Can::init_mode(true) && Can::in_init() && !Can::configurable() && Can::configuration(true) &&
             Can::configurable() && Can::configuration(false) && !Can::configuration() && Can::in_init();
        bench.verdict("with INIT set CCE goes up and down", ok);
        ok = Can::configuration(true) && Can::init_mode(false) && !Can::configuration() && Can::init_mode(true) &&
             !Can::configuration();
        bench.verdict("clearing INIT clears CCE, and setting it again does not bring CCE back", ok);

        // The registers CCE resets, each filled first: two frames in FIFO 0,
        // one in FIFO 1 through a priority filter, three transmissions and
        // three events, a cancellation.
        FdcanConfig c = base();
        c.standard_filters = 1;
        c.timeout_period = 0x1234;
        ok = prepare(c) &&
             Can::standard_filter(0, {.type = FdcanFilterType::dual, .action = FdcanFilterAction::priority_fifo1,
                                      .id1 = 0x55, .id2 = 0x55}) &&
             Can::start() && send(make(1, 1)) && send(make(2, 1)) && send(make(0x55, 1)) && Can::tx_cancel(1);
        beat();
        auto& r = Can::regs();
        const uint32_t filled[] = {r.HPMS, r.RXF0S, r.RXF1S, r.TXBTO, r.TXBCF, r.TXEFS};
        for (const uint32_t v : filled) {
            ok = ok && v != 0u;
        }
        // One more, pending for ever: the block is stopped with it.
        ok = ok && Can::tx_put(make(3, 8)).has_value() && Can::stop() && r.TXBRP != 0u;
        bench.verdict("frames, events, a request, a cancellation and a priority match stand in their registers", ok);
        ok = Can::configuration(true);
        beat();
        ok = ok && r.HPMS == 0u && r.RXF0S == 0u && r.RXF1S == 0u && r.TXFQS == 3u &&
             r.TXBRP == 0u && r.TXBTO == 0u && r.TXBCF == 0u && r.TXEFS == 0u;
        bench.verdict("setting CCE resets the eight status registers of 44.3.4", ok);
        bench.equals("and presets the timeout counter to its period", Can::timeout_value(), 0x1234u);

        // Requests are taken only with CCE clear.
        ok = !Can::tx_request(1) && !Can::tx_cancel(1) && !Can::tx_put(make(1, 1)) && Can::tx_pending() == 0u &&
             Can::tx_cancelled() == 0u;
        bench.verdict("with CCE set a request and a cancellation are refused", ok);
        ok = Can::start() && !Can::tx_request(8) && !Can::tx_cancel(8) && Can::tx_pending() == 0u && loop(make(9, 3));
        bench.verdict("with it clear a fourth buffer is still refused, and the block goes on", ok);
        quiet();
    }

    // =============================================================================
    // d - the bit timing
    // =============================================================================

    /// The rate of the timestamp counter, which counts bits: `counts` of them
    /// against the desk's counter.
    static void weigh(const char* name, const FdcanBitTiming& t, uint8_t prescaler, uint32_t divider, uint32_t counts) {
        const uint32_t period = cycles_of(static_cast<uint64_t>(t.clocks_per_bit()) * prescaler * divider);
        const uint32_t from_low = Desk::cycles();
        const uint16_t first = Can::timestamp_value();
        const uint32_t from_high = Desk::cycles();
        uint32_t to_low = 0;
        uint32_t to_high = 0;
        uint16_t got = 0;
        const bool ran = wait(
            [&] {
                to_low = Desk::cycles();
                got = static_cast<uint16_t>(Can::timestamp_value() - first);
                to_high = Desk::cycles();
                return got >= counts;
            },
            4u * counts * period);
        // `got` counts are more than got - 1 periods and less than got + 1.
        const bool ok = ran && to_low - from_high < (got + 1u) * period && to_high - from_low > (got - 1u) * period;
        Desk::bench.verdict(name, ok);
        say(got, " counts in ", to_low - from_high, " to ", to_high - from_low, " cycles, one asked every ", period);
    }

    static void timing() {
        auto& bench = Desk::bench;
        quiet();
        bool exact = true;
        uint8_t found = 0;
        for (const uint32_t hz : {62'500, 125'000, 250'000, 500'000, 800'000, 1'000'000}) {
            const auto t = fdcan_bit_timing_for(Desk::kernel_hz, hz, 750);
            if (!t) {
                continue;
            }
            ++found;
            FdcanConfig c = base();
            c.nominal = *t;
            const uint32_t sample = t->sample_point_permille();
            exact = exact && t->clocks_per_bit() * hz == Desk::kernel_hz && sample >= 740u && sample <= 760u &&
                    prepare(c);
            const uint32_t v = Can::regs().NBTP;
            // 44.4.7's own reading: one more than each value programmed.
            const uint32_t quanta = 1u + (((v >> 8) & 0xFFu) + 1u) + ((v & 0x7Fu) + 1u);
            exact = exact && (((v >> 16) & 0x1FFu) + 1u) * quanta * hz == Desk::kernel_hz &&
                    (v >> 25) <= (v & 0x7Fu);
        }
        bench.verdict("every nominal rate found is exact in NBTP, its sample point within 1 % of the one asked",
                      exact && found >= 3u);
        exact = true;
        found = 0;
        for (const uint32_t hz : {1'000'000, 2'000'000, 4'000'000, 5'000'000, 8'000'000}) {
            const auto t = data_at(hz);
            if (!t) {
                continue;
            }
            ++found;
            FdcanConfig c = base_fd();
            c.data = *t;
            exact = exact && prepare(c);
            const uint32_t v = Can::regs().DBTP;
            const uint32_t quanta = 1u + (((v >> 8) & 0x1Fu) + 1u) + (((v >> 4) & 0xFu) + 1u);
            exact = exact && (((v >> 16) & 0x1Fu) + 1u) * quanta * hz == Desk::kernel_hz && (v & 0xFu) <= ((v >> 4) & 0xFu);
        }
        bench.verdict("and so is every data rate in DBTP", exact && found >= 1u);

        FdcanConfig c = base();
        c.timestamp = FdcanTimestamp::internal;
        if (up(c)) {
            weigh("one bit lasts what NBTP says, at 1 Mbit/s", c.nominal, 1, 1, 4000);
        }
        c.nominal = slow;
        if (up(c)) {
            weigh("and at 62.5 kbit/s", c.nominal, 1, 1, 500);
        }
        c.nominal = {.brp = 2, .tseg1 = 6, .tseg2 = 4, .sjw = 0};   // 3 * (1 + 7 + 5) = 39 clocks
        if (up(c)) {
            weigh("and for a timing of 39 kernel clocks, all its fields told apart", c.nominal, 1, 1, 2000);
        }
        quiet();
    }

    // =============================================================================
    // e - classic frames
    // =============================================================================

    static void classic() {
        auto& bench = Desk::bench;
        quiet();
        FdcanConfig c = base();
        c.timestamp = FdcanTimestamp::internal;
        if (!up(c)) {
            return;
        }
        bool ok = true;
        for (uint8_t length = 0; length <= 8u; ++length) {
            ok = loop(make(0x2AAu + length, length, length)) && ok;
            ok = loop(make(0x1555'5555u - length, length, 100u + length, true)) && ok;
        }
        bench.verdict("every length from 0 to 8, both identifiers, byte for byte", ok);
        ok = true;
        for (uint8_t bit = 0; bit < 29u; ++bit) {
            ok = loop(make(1uL << bit, 1, bit, true)) && ok;
            if (bit < 11u) {
                ok = loop(make(1uL << bit, 1, bit)) && ok;
            }
        }
        ok = loop(make(0, 2)) && loop(make(0x7FF, 2)) && loop(make(0, 2, 0, true)) &&
             loop(make(0x1FFF'FFFF, 2, 0, true)) && ok;
        bench.verdict("every bit of both identifiers, alone, none and all", ok);
        FdcanFrame remote = make(0x123, 0);
        remote.remote = true;
        ok = loop(remote);
        remote.id = 0x0123'4567;
        remote.extended = true;
        ok = loop(remote) && ok;
        bench.verdict("a remote frame of each kind, with no data", ok);
        // 44.3.8: the element keeps the DLC of a remote frame, which is the
        // length it asks for, and no data follow it.
        ok = true;
        for (uint8_t length = 0; length <= 8u; ++length) {
            FdcanFrame asks = make(0x321, length, length);
            asks.remote = true;
            ok = loop(asks) && ok;
        }
        bench.verdict("a remote frame tells the length it asks for, and brings no data", ok);

        // The words the block writes, against 44.3.8 and 44.3.10. Under a
        // standard identifier the eighteen low bits of R0 mean nothing, and
        // an STM32H562RG leaves something in them; the event's are the
        // transmit buffer's, which the driver wrote as zero. With ANMF set
        // FIDX means nothing either, and reads 0x3F there.
        const FdcanFrame f = make(0x2C3, 6, 7);
        const uint8_t at = Can::rx_get_index(0);
        const uint8_t event_at = Can::event_get_index();
        ok = send(f);
        const uint16_t element = static_cast<uint16_t>(Can::rx_fifo0_start + at * Can::element_words);
        const uint16_t event = static_cast<uint16_t>(Can::tx_event_start + event_at * Can::event_words);
        const uint32_t r0 = Can::ram_word(element);
        const uint32_t r1 = Can::ram_word(static_cast<uint16_t>(element + 1u));
        const uint32_t e0 = Can::ram_word(event);
        const uint32_t e1 = Can::ram_word(static_cast<uint16_t>(event + 1u));
        const uint32_t d0 = Can::ram_word(static_cast<uint16_t>(element + 2u));
        const uint32_t d1 = Can::ram_word(static_cast<uint16_t>(element + 3u));
        say("R0 ", hex(r0), " R1 ", hex(r1), " E0 ", hex(e0), " E1 ", hex(e1));
        ok = ok && r0 >> 18 == 0x2C3u && r1 >> 31 == 1u && ((r1 >> 16) & 0xFFu) == 0x06u && e0 == 0x2C3u << 18 &&
             e1 >> 16 == ((static_cast<uint32_t>(f.marker) << 8) | 0x46u) && (e1 & 0xFFFFu) == (r1 & 0xFFFFu) &&
             d0 == (f.data[0] | static_cast<uint32_t>(f.data[1]) << 8 | static_cast<uint32_t>(f.data[2]) << 16 |
                    static_cast<uint32_t>(f.data[3]) << 24) &&
             (d1 & 0xFFFFu) == (f.data[4] | static_cast<uint32_t>(f.data[5]) << 8);
        bench.verdict("the element and the event hold the fields where the manual puts them", ok);
        FdcanFrame got{};
        FdcanTxEvent told{};
        ok = Can::rx_available(0) == 1u && Can::events_available() == 1u && Can::rx_read(0, got) &&
             Can::event_read(told) && got.id == f.id && !got.extended && got.non_matching && got.timestamp == (r1 & 0xFFFFu) &&
             told.timestamp == got.timestamp && told.marker == f.marker && told.id == f.id && told.length == 6u &&
             told.event_type == 1u && !told.extended && !told.remote && !told.fd && !told.bit_rate_switch;
        bench.verdict("and the driver reads them so: the marker, one start of frame for both, event type 1", ok);
        ok = Can::rx_available(0) == 0u && Can::events_available() == 0u && !Can::rx_read(0, got) &&
             !Can::event_read(told) && !Can::rx_read(2, got);
        bench.verdict("an empty FIFO is refused", ok);

        FdcanFrame silent = make(0x44, 1);
        silent.store_event = false;
        ok = send(silent) && Can::rx_read(0, got) && Can::events_available() == 0u;
        bench.verdict("a frame that asks for no event leaves none", ok);
        const FdcanErrorCounters e = Can::error_counters();
        const FdcanStatus s = Can::status();
        ok = e.transmit == 0u && e.receive == 0u && e.logging == 0u && s.last_error == FdcanError::none && !s.warning &&
             !s.error_passive && !s.bus_off && !s.received_fd;
        bench.verdict("no error was counted, and the last error says a frame went well", ok);
        bench.verdict("reading it once more says nothing happened since",
                      Can::status().last_error == FdcanError::no_change);
        quiet();
    }

    // =============================================================================
    // f - CAN FD
    // =============================================================================

    static void fd_frames() {
        auto& bench = Desk::bench;
        quiet();
        static constexpr uint8_t coded[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 12, 16, 20, 24, 32, 48, 64};
        if (!up(base_fd())) {
            return;
        }
        bool plain = true;
        bool switched = true;
        for (const uint8_t length : coded) {
            plain = loop(make_fd(0x100u + length, length, false, length)) && plain;
            plain = loop(make_fd(0x0ABC'DE00u + length, length, false, 20u + length, true)) && plain;
            switched = loop(make_fd(0x200u + length, length, true, 40u + length)) && switched;
            switched = loop(make_fd(0x1357'9B00u + length, length, true, 60u + length, true)) && switched;
        }
        bench.verdict("every length of CAN FD to 64 bytes at one rate, both identifiers, byte for byte", plain);
        bench.verdict("and with the rate switched for the data", switched);
        bool ok = loop(make(0x7F0, 8));
        bench.verdict("a classic frame still goes in FD operation", ok);

        // What PSR says of the last frame, once.
        ok = loop(make_fd(0x10, 8, true));
        FdcanStatus s = Can::status();
        ok = ok && s.received_fd && s.received_brs && !s.received_esi && s.data_last_error == FdcanError::none;
        s = Can::status();
        ok = ok && !s.received_fd && !s.received_brs && s.data_last_error == FdcanError::no_change;
        FdcanFrame esi = make_fd(0x11, 8, false);
        esi.error_state_indicator = true;
        FdcanFrame got{};
        FdcanTxEvent told{};
        ok = ok && loop(esi, got, told) && got.error_state_indicator && told.fd && told.length == 8u;
        s = Can::status();
        ok = ok && s.received_fd && !s.received_brs && s.received_esi && s.last_error == FdcanError::none;
        bench.verdict("the status names the last FD frame's flags, and forgets them when read", ok);

        // 44.3.6's table: which bits of an element count.
        FdcanConfig c = base_fd();
        c.fd = FdcanFd::on;
        ok = up(c) && loop(make_fd(0x20, 16, true), got, told) == true && got.fd && !got.bit_rate_switch &&
             got.length == 16u && !told.bit_rate_switch;
        bench.verdict("without BRSE a frame that asks for the switch goes at one rate", ok);
        c.fd = FdcanFd::off;
        ok = up(c) && loop(make_fd(0x21, 8, true), got, told) && !got.fd && !got.bit_rate_switch && got.length == 8u &&
             !told.fd;
        bench.verdict("without FDOE a frame that asks for FD goes as a classic one", ok);
        c = base_fd();
        c.non_iso = true;
        ok = up(c) && loop(make_fd(0x22, 24, true)) && loop(make_fd(0x23, 7, false));
        bench.verdict("the Bosch V1.0 format loops as well", ok);

        // The transmitter's delay, in kernel clocks. The bits sent are judged
        // at the secondary sample point, so it has to lie inside the bit that
        // arrives there, delay to delay plus one bit (44.3.4): half a bit is
        // the manual's own example of an offset. Inside the chip the delay is
        // a few clocks; four is as many as the shortest data bit has.
        const uint8_t offset = static_cast<uint8_t>(data.clocks_per_bit() / 2u);
        c = base_fd();
        c.transmitter_delay_compensation = true;
        c.tdc_offset = offset;
        ok = up(c) && loop(make_fd(0x24, 64, true));
        bench.verdict("a frame with the delay compensated arrives whole", ok);
        const uint8_t position = Can::status().tdcv;
        bench.within("the secondary sample point: the offset and the chip's own delay", position, offset, offset + 4u,
                     "kernel clocks");
        // The filter window is the least the point may be: one bit and one
        // clock, past the offset and the delay, and still inside the bit that
        // arrives, whose end is a whole delay after one bit.
        const uint8_t window = static_cast<uint8_t>(data.clocks_per_bit() + 1u);
        c.tdc_filter = window;
        ok = up(c) && loop(make_fd(0x25, 64, true));
        bench.verdict("and with a filter window", ok);
        bench.within("which the secondary sample point does not come before", Can::status().tdcv, window, window + 4u,
                     "kernel clocks");
        // The manual has INIT clear it (44.3.4). An STM32H562RG clears it after
        // some stops and keeps it after others, so it is printed, not judged:
        // nothing uses it once INIT is set.
        ok = Can::stop();
        const bool cleared = wait([] { return Can::status().tdcv == 0u; }, cycles_of(64));
        say("after INIT the secondary sample point ", cleared ? "is cleared" : "still shows");
        bench.verdict("stopped", ok);
        quiet();
    }

    // =============================================================================
    // g - the length of a frame
    // =============================================================================

    /// Two frames requested together: from one start of frame to the next.
    static uint32_t apart(const FdcanFrame& first, const FdcanFrame& second) {
        const uint8_t a = Can::tx_put_index();
        const uint8_t b = static_cast<uint8_t>((a + 1u) % Can::tx_buffers);
        const uint8_t both = static_cast<uint8_t>((1u << a) | (1u << b));
        FdcanTxEvent one{};
        FdcanTxEvent two{};
        FdcanFrame got{};
        if (!Can::tx_put_buffer(a, first) || !Can::tx_put_buffer(b, second) || !Can::tx_request(both) ||
            !done(both, 2) || !Can::event_read(one) || !Can::event_read(two)) {
            return 0;
        }
        while (Can::rx_read(0, got)) {
        }
        return static_cast<uint16_t>(two.timestamp - one.timestamp);
    }
    static void lengths() {
        auto& bench = Desk::bench;
        quiet();
        FdcanConfig c = base_fd();
        c.timestamp = FdcanTimestamp::internal;
        if (!up(c)) {
            return;
        }
        // Data that needs no stuff bit, some, and the most: words, 0x55, zeros.
        bool ok = true;
        // An FD frame's acknowledge slot may be two bits long (ISO 11898-1),
        // and in loop-back, where nobody's dominant bit ends it, it is.
        constexpr uint32_t long_slot = 1;
        const auto check = [&](FdcanFrame f, uint8_t fill) {
            if (fill != 1u) {
                for (uint8_t i = 0; i < f.length; ++i) {
                    f.data[i] = fill;
                }
            }
            const uint32_t expected = length_of(f).slow + (f.fd ? long_slot : 0u) + 3u;
            const uint32_t measured = apart(f, make(1, 0));
            if (measured != expected) {
                say(f.fd ? "FD " : "classic ", f.extended ? "extended " : "standard ", hex(f.id), ", ", f.length,
                    " bytes: ", measured, " bit times for ", expected);
                ok = false;
            }
        };
        for (const uint8_t fill : {1, 0x55, 0x00, 0xFF}) {
            for (const uint8_t length : {0, 1, 5, 8}) {
                check(make(0x555, length, length), fill);
                check(make(0, length, length), fill);
                check(make(0x1F07'83C1, length, length, true), fill);
            }
        }
        FdcanFrame remote = make(0x0F0, 0);
        remote.remote = true;
        check(remote, 1);
        bench.verdict("a classic frame has the bits the standard gives it, stuffed, and three between frames", ok);
        ok = true;
        for (const uint8_t fill : {1, 0x00}) {
            for (const uint8_t length : {0, 7, 16, 20, 64}) {
                check(make_fd(0x123, length, false, length), fill);
                check(make_fd(0x0F0F'0F0F, length, false, length, true), fill);
            }
        }
        bench.verdict("an FD frame at one rate, its longer checksums and its fixed stuff bits, has one bit more, always", ok);

        c.transmit_pause = true;
        ok = up(c);
        const FdcanFrame f = make(0x321, 4);
        const uint32_t paused = apart(f, f);
        bench.equals("the transmit pause adds two bit times", paused, length_of(f).slow + 3u + 2u, "bit times");

        // With the switch the unit changes inside the frame, so time judges it.
        for (const bool brs : {false, true}) {
            const FdcanFrame big = make_fd(0x2AA, 64, brs, 5);
            const Length n = length_of(big);
            const uint32_t clocks = (n.slow + long_slot) * nominal.clocks_per_bit() + n.fast * data.clocks_per_bit();
            const uint32_t whole = clocks / nominal.clocks_per_bit();
            c = base_fd();
            ok = up(c) && Can::tx_put_buffer(0, big);
            (void)wait([] { return Can::status().activity == FdcanActivity::idle; }, bits(100));
            const uint32_t from = Desk::cycles();
            ok = Can::tx_request(1) && ok;
            const uint32_t to = Desk::cycles();
            const Span s = watch([] { return Can::tx_occurred() != 0u; }, from, to, bits(2u * frame_time));
            // It starts with one of the next bits, two or three at most.
            timed(brs ? "64 bytes with the switch take their nominal and their data bits"
                      : "64 bytes without the switch take the time of their bits",
                  s, ok ? whole - 1u : ~0u >> 12, whole + 4u);
        }
        quiet();
    }

    // =============================================================================
    // h - the filters
    // =============================================================================

    enum class Fate : uint8_t { nowhere, fifo0, fifo1 };
    /// Send a frame and say where it went; the FIFOs are left empty.
    static Fate fate(const FdcanFrame& f, FdcanFrame& got) {
        if (!send(f)) {
            return Fate::nowhere;
        }
        FdcanTxEvent event{};
        (void)Can::event_read(event);
        const bool zero = Can::rx_read(0, got);
        const bool one = !zero && Can::rx_read(1, got);
        return zero ? Fate::fifo0 : one ? Fate::fifo1 : Fate::nowhere;
    }
    struct Case {
        uint32_t id;
        bool extended;
        Fate fate;
        uint8_t filter;   ///< 0xFF for a frame no filter matched
    };
    static bool judge(const Case* cases, size_t count) {
        bool ok = true;
        for (size_t i = 0; i < count; ++i) {
            const Case& c = cases[i];
            FdcanFrame got{};
            const Fate where = fate(make(c.id, 1, c.id, c.extended), got);
            const bool right = where == c.fate && (where == Fate::nowhere || (got.id == c.id && (c.filter == 0xFFu
                                                        ? got.non_matching
                                                        : !got.non_matching && got.filter_index == c.filter)));
            if (!right) {
                say(hex(c.id), " went to ", static_cast<uint8_t>(where), " by ", got.filter_index, ", asked ",
                    static_cast<uint8_t>(c.fate), " by ", c.filter);
                ok = false;
            }
        }
        return ok;
    }
    static void filters() {
        auto& bench = Desk::bench;
        quiet();
        using T = FdcanFilterType;
        using X = FdcanExtFilterType;
        using A = FdcanFilterAction;

        FdcanConfig c = base();
        c.standard_filters = 8;
        c.extended_filters = 8;
        c.non_matching_standard = c.non_matching_extended = FdcanNonMatching::reject;
        bool ok = prepare(c);
        const FdcanStandardFilter list[] = {
            {T::range, A::store_fifo0, 0x100, 0x10F},      {T::dual, A::store_fifo1, 0x200, 0x2FF},
            {T::classic, A::store_fifo0, 0x305, 0x7F7},    {T::range, A::reject, 0x400, 0x403},
            {T::range, A::store_fifo1, 0x400, 0x40F},      {T::range, A::disabled, 0x500, 0x50F},
            {T::disabled, A::store_fifo0, 0x500, 0x50F},   {T::range, A::store_fifo1, 0x500, 0x50F},
        };
        for (uint8_t i = 0; i < 8u; ++i) {
            ok = Can::standard_filter(i, list[i]) && ok;
        }
        const FdcanExtendedFilter wide[] = {
            {X::range, A::store_fifo0, 0x100, 0x10F},      {X::dual, A::store_fifo1, 0x200, 0x2FF},
            {X::classic, A::store_fifo0, 0x305, 0x7F7},    {X::range, A::reject, 0x400, 0x403},
            {X::range, A::store_fifo1, 0x400, 0x40F},      {X::range, A::disabled, 0x500, 0x50F},
            {X::dual, A::store_fifo0, 0x1000'0000, 0x1FFF'FFFF}, {X::range_no_mask, A::store_fifo1, 0x500, 0x50F},
        };
        for (uint8_t i = 0; i < 8u; ++i) {
            ok = Can::extended_filter(i, wide[i]) && ok;
        }
        ok = Can::start() && ok;
        bench.verdict("eight filters of each list are written", ok);
        static constexpr Case standard[] = {
            {0x0FF, false, Fate::nowhere, 0}, {0x100, false, Fate::fifo0, 0},   {0x108, false, Fate::fifo0, 0},
            {0x10F, false, Fate::fifo0, 0},   {0x110, false, Fate::nowhere, 0}, {0x200, false, Fate::fifo1, 1},
            {0x2FF, false, Fate::fifo1, 1},   {0x250, false, Fate::nowhere, 0}, {0x305, false, Fate::fifo0, 2},
            {0x30D, false, Fate::fifo0, 2},   {0x304, false, Fate::nowhere, 0}, {0x705, false, Fate::nowhere, 0},
            {0x400, false, Fate::nowhere, 0}, {0x403, false, Fate::nowhere, 0}, {0x404, false, Fate::fifo1, 4},
            {0x505, false, Fate::fifo1, 7},   {0x7FF, false, Fate::nowhere, 0},
        };
        bench.verdict("standard: range, two identifiers, mask, reject; the first match counts, one switched off does not",
                      judge(standard, sizeof standard / sizeof standard[0]));
        static constexpr Case extended[] = {
            {0x0FF, true, Fate::nowhere, 0}, {0x100, true, Fate::fifo0, 0},   {0x10F, true, Fate::fifo0, 0},
            {0x110, true, Fate::nowhere, 0}, {0x200, true, Fate::fifo1, 1},   {0x2FF, true, Fate::fifo1, 1},
            {0x250, true, Fate::nowhere, 0}, {0x30D, true, Fate::fifo0, 2},   {0x304, true, Fate::nowhere, 0},
            {0x401, true, Fate::nowhere, 0}, {0x40F, true, Fate::fifo1, 4},   {0x505, true, Fate::fifo1, 7},
            {0x1FFF'FFFF, true, Fate::fifo0, 6}, {0x1000'0000, true, Fate::fifo0, 6}, {0x1000'0100, true, Fate::nowhere, 0},
        };
        bench.verdict("extended: the same, over 29 bits", judge(extended, sizeof extended / sizeof extended[0]));

        // An element is plain memory: the next frame meets the new one.
        FdcanFrame got{};
        ok = fate(make(0x456, 1), got) == Fate::nowhere &&
             Can::standard_filter(5, {T::dual, A::store_fifo1, 0x456, 0x456}) &&
             fate(make(0x456, 1), got) == Fate::fifo1 && got.filter_index == 5u &&
             Can::standard_filter(5) == 0x5456'0456u;
        bench.verdict("a filter changed on the bus acts on the next frame", ok);

        // The mask over the extended identifiers, and the range that ignores it.
        c.extended_filters = 2;
        c.extended_mask = 0x0000'FFFF;
        ok = prepare(c) && Can::extended_filter(0, {X::range, A::store_fifo0, 0x10, 0x1F}) &&
             Can::extended_filter(1, {X::range_no_mask, A::store_fifo1, 0x1100'0020, 0x1100'002F}) && Can::start();
        static constexpr Case masked[] = {
            {0x1234'0015, true, Fate::fifo0, 0},   {0x1100'0025, true, Fate::fifo1, 1},
            {0x0000'0025, true, Fate::nowhere, 0}, {0x1100'0020, true, Fate::fifo1, 1},
            {0x1100'0030, true, Fate::nowhere, 0},
        };
        bench.verdict("XIDAM is applied before the list, but for the range that says not", ok && judge(masked, 5));

        // The ends of the lists.
        c = base();
        c.standard_filters = 28;
        c.extended_filters = 8;
        c.non_matching_standard = FdcanNonMatching::fifo1;
        c.non_matching_extended = FdcanNonMatching::fifo1;
        ok = prepare(c) && Can::standard_filter(27, {T::dual, A::store_fifo0, 0x123, 0x123}) &&
             Can::extended_filter(7, {X::dual, A::store_fifo0, 0x123, 0x123}) && Can::start();
        static constexpr Case last[] = {
            {0x123, false, Fate::fifo0, 27}, {0x123, true, Fate::fifo0, 7},
            {0x124, false, Fate::fifo1, 0xFF}, {0x124, true, Fate::fifo1, 0xFF},
        };
        ok = ok && judge(last, 4);
        c.standard_filters = 27;
        c.extended_filters = 7;
        ok = prepare(c) && Can::standard_filter(27, {T::dual, A::store_fifo0, 0x123, 0x123}) &&
             Can::extended_filter(7, {X::dual, A::store_fifo0, 0x123, 0x123}) && Can::start() && ok;
        static constexpr Case past[] = {{0x123, false, Fate::fifo1, 0xFF}, {0x123, true, Fate::fifo1, 0xFF}};
        bench.verdict("the lists are as long as they were told, 28 and 8 at most; the rest goes where it was told",
                      ok && judge(past, 2));

        // Remote frames refused before the list, one kind at a time.
        FdcanFrame remote[2] = {make(0x55, 0), make(0x55, 0, 0, true)};
        remote[0].remote = remote[1].remote = true;
        ok = true;
        for (uint8_t kind = 0; kind < 2u; ++kind) {
            c = base();
            c.reject_remote_standard = kind == 0u;
            c.reject_remote_extended = kind == 1u;
            ok = up(c) && ok;
            ok = fate(remote[kind], got) == Fate::nowhere && fate(remote[1u - kind], got) == Fate::fifo0 && got.remote &&
                 fate(make(0x55, 1, 0, kind == 1u), got) == Fate::fifo0 && ok;
        }
        bench.verdict("remote frames are refused by kind, and data frames with the same identifier are not", ok);

        // Priority: the flag, and what HPMS says.
        c = base();
        c.standard_filters = 3;
        c.extended_filters = 2;
        c.non_matching_standard = FdcanNonMatching::reject;
        ok = prepare(c) && Can::standard_filter(0, {T::dual, A::priority, 0x10, 0x10}) &&
             Can::standard_filter(1, {T::dual, A::priority_fifo0, 0x11, 0x11}) &&
             Can::standard_filter(2, {T::dual, A::store_fifo0, 0x12, 0x12}) &&
             Can::extended_filter(1, {X::dual, A::priority_fifo1, 0x13, 0x13}) && Can::start();
        ok = ok && send(make(0x12, 1)) && (Can::flags() & FdcanFlag::high_priority) == 0u;
        ok = ok && send(make(0x10, 1)) && (Can::flags() & FdcanFlag::high_priority) != 0u && Can::rx_available(0) == 1u;
        FdcanHighPriority h = Can::high_priority();
        ok = ok && !h.extended_list && h.filter_index == 0u && h.storage == FdcanHighPriorityStorage::none;
        ok = ok && send(make(0x11, 1));
        h = Can::high_priority();
        ok = ok && !h.extended_list && h.filter_index == 1u && h.storage == FdcanHighPriorityStorage::fifo0 &&
             h.buffer_index == 1u && Can::rx_peek(0, h.buffer_index, got) && got.id == 0x11u;
        ok = ok && send(make(0x13, 1, 0, true));
        h = Can::high_priority();
        ok = ok && h.extended_list && h.filter_index == 1u && h.storage == FdcanHighPriorityStorage::fifo1 &&
             h.buffer_index == 0u;
        ok = ok && send(make(0x11, 1)) && send(make(0x11, 1)) &&
             Can::high_priority().storage == FdcanHighPriorityStorage::overrun;
        bench.verdict("a priority match raises its flag and says which filter, which FIFO, which element", ok);
        quiet();
    }

    // =============================================================================
    // i - the receive FIFOs
    // =============================================================================

    static bool level(uint8_t fifo, uint8_t fill, uint8_t get, uint8_t put, bool full, bool lost) {
        const bool ok = Can::rx_available(fifo) == fill && Can::rx_get_index(fifo) == get &&
                        Can::rx_put_index(fifo) == put && Can::rx_full(fifo) == full && Can::rx_lost(fifo) == lost;
        if (!ok) {
            say("FIFO ", fifo, " status ", hex(Can::rx_status(fifo)));
        }
        return ok;
    }
    static void fifos() {
        auto& bench = Desk::bench;
        quiet();
        for (uint8_t fifo = 0; fifo < 2u; ++fifo) {
            const uint32_t fresh = fifo == 0u ? FdcanFlag::rx_fifo0_new : FdcanFlag::rx_fifo1_new;
            const uint32_t brimmed = fifo == 0u ? FdcanFlag::rx_fifo0_full : FdcanFlag::rx_fifo1_full;
            const uint32_t missed = fifo == 0u ? FdcanFlag::rx_fifo0_lost : FdcanFlag::rx_fifo1_lost;
            const uint32_t mine = fresh | brimmed | missed;
            FdcanConfig c = base();
            c.non_matching_standard = fifo == 0u ? FdcanNonMatching::fifo0 : FdcanNonMatching::fifo1;
            FdcanFrame got{};
            bool ok = up(c) && level(fifo, 0, 0, 0, false, false);
            ok = ok && send(make(1, 4)) && level(fifo, 1, 0, 1, false, false) && (Can::flags() & FdcanFlag::all & (
                     FdcanFlag::rx_fifo0_new | FdcanFlag::rx_fifo1_new)) == fresh;
            ok = ok && send(make(2, 4)) && level(fifo, 2, 0, 2, false, false) && (Can::flags() & mine) == fresh;
            ok = ok && send(make(3, 4)) && level(fifo, 3, 0, 0, true, false) &&
                 (Can::flags() & mine) == (fresh | brimmed);
            bench.verdict(fifo == 0u ? "FIFO 0" : "FIFO 1", " fills to three and says so", ok);
            ok = send(make(4, 4)) && level(fifo, 3, 0, 0, true, true) && (Can::flags() & mine) == mine;
            Can::clear_flags(missed);
            ok = ok && !Can::rx_lost(fifo) && (Can::flags() & mine) == (fresh | brimmed);
            for (uint32_t id = 1; id <= 3u; ++id) {
                ok = ok && Can::rx_read(fifo, got) && same(make(id, 4), got);
            }
            ok = ok && level(fifo, 0, 0, 0, false, false) && !Can::rx_read(fifo, got);
            bench.verdict(fifo == 0u ? "FIFO 0" : "FIFO 1", " blocks the fourth, which is lost, and keeps the three",
                          ok);

            // Out of turn: look at any, acknowledge the last of a run.
            ok = send(make(5, 4)) && send(make(6, 4)) && send(make(7, 4));
            for (uint8_t i = 3; i > 0u; --i) {
                ok = ok && Can::rx_peek(fifo, static_cast<uint8_t>(i - 1u), got) && got.id == 4u + i;
            }
            ok = ok && !Can::rx_peek(fifo, 3, got) && level(fifo, 3, 0, 0, true, false) &&
                 Can::rx_acknowledge(fifo, 1) && level(fifo, 1, 2, 0, false, false) && Can::rx_read(fifo, got) &&
                 got.id == 7u && level(fifo, 0, 0, 0, false, false);
            bench.verdict(fifo == 0u ? "FIFO 0" : "FIFO 1",
                          " is read in any order, and one acknowledge frees a run", ok);

            c.rx_fifo0_overwrite = fifo == 0u;
            c.rx_fifo1_overwrite = fifo == 1u;
            ok = up(c) && send(make(1, 4)) && send(make(2, 4)) && send(make(3, 4)) && send(make(4, 4)) &&
                 level(fifo, 3, 1, 1, true, false) && (Can::flags() & missed) == 0u;
            ok = ok && Can::rx_read_overwrite(fifo, got) && same(make(3, 4), got) && level(fifo, 1, 0, 1, false, false) &&
                 Can::rx_read_overwrite(fifo, got) && same(make(4, 4), got) && !Can::rx_read_overwrite(fifo, got);
            bench.verdict(fifo == 0u ? "FIFO 0" : "FIFO 1",
                          " overwriting drops the oldest, calls nothing lost, and is read from the next but one", ok);
        }
        quiet();
    }

    // =============================================================================
    // j - the transmit buffers
    // =============================================================================

    /// Three frames in the three buffers, requested at once: the order they left in.
    static uint32_t order(const FdcanFrame& a, const FdcanFrame& b, const FdcanFrame& c) {
        if (!Can::tx_put_buffer(0, a) || !Can::tx_put_buffer(1, b) || !Can::tx_put_buffer(2, c) || !Can::tx_request(7) ||
            !done(7, 3)) {
            return 0;
        }
        uint32_t left = 0;
        FdcanTxEvent e{};
        while (Can::event_read(e)) {
            left = left * 16u + e.marker;
        }
        return left;
    }
    static FdcanFrame marked(uint32_t id, uint8_t marker, bool extended = false) {
        FdcanFrame f = make(id, 2, id, extended);
        f.marker = marker;
        return f;
    }
    static void transmit() {
        auto& bench = Desk::bench;
        quiet();
        FdcanConfig c = base();
        bool ok = up(c);
        ok = ok && Can::tx_free() == 3u && !Can::tx_full() && Can::tx_put_index() == 0u && Can::tx_get_index() == 0u;
        bench.equals("a FIFO sends in the order of its buffers", order(marked(3, 1), marked(2, 2), marked(1, 3)), 0x123u);
        ok = ok && (Can::flags() & FdcanFlag::tx_fifo_empty) != 0u && Can::tx_free() == 3u && Can::tx_put_index() == 0u;

        // Three long frames: the levels while the first is on the wire.
        ok = up(base_fd()) && ok;
        // TXBAR, read straight after each request, says whether one waits for
        // a Tx scan (44.4.29). How long a scan lasts the manual does not say,
        // so it is printed and judged by nothing.
        FdcanFrame big[3] = {make_fd(5, 64, false), make_fd(4, 64, false), make_fd(3, 64, false)};
        uint32_t waiting[3] = {};
        for (uint8_t i = 0; i < 3u; ++i) {
            const auto b = Can::tx_put(big[i]);
            waiting[i] = Can::regs().TXBAR;
            ok = ok && b && *b == i;
        }
        beat();
        ok = ok && Can::tx_full() && Can::tx_free() == 0u && Can::tx_put_index() == 0u && Can::tx_pending() == 7u &&
             !Can::tx_put(big[0]);
        ok = ok && wait([] { return Can::status().activity == FdcanActivity::transmitter; }, bits(100)) && done(1, 2) && Can::tx_get_index() == 1u &&
             Can::tx_free() == 1u && done(7, 3) && Can::tx_pending() == 0u && Can::tx_free() == 3u;
        bench.verdict("a full FIFO refuses a fourth, and counts its free buffers and its turn", ok);
        say("TXBAR straight after each of the three requests: ", waiting[0], ", ", waiting[1], ", ", waiting[2]);

        c.tx_queue = true;
        ok = up(c);
        bench.equals("a queue sends the lowest identifier first", order(marked(3, 1), marked(1, 2), marked(2, 3)), 0x231u);
        bench.equals("between equals the lowest buffer", order(marked(7, 1), marked(6, 2), marked(6, 3)), 0x231u);
        // 0x100 against the upper eleven bits of an extended one.
        bench.equals("and a standard identifier is held against an extended one's upper bits",
                     order(marked(0x101uL << 18, 1, true), marked(0x100, 2), marked(0xFFuL << 18 | 0x3FFFFu, 3, true)),
                     0x321u);
        c = base_fd();
        c.tx_queue = true;
        ok = up(c);
        for (uint8_t i = 0; i < 3u; ++i) {
            ok = ok && !Can::tx_full() && Can::tx_put(big[i]).has_value();
        }
        ok = ok && Can::tx_full() && Can::tx_free() == 0u && Can::tx_get_index() == 0u && !Can::tx_put(big[0]) &&
             done(1, 4) && !Can::tx_full() && done(7, 4) && Can::tx_put(big[1]).has_value() && done(1, 2);
        bench.verdict("a queue is full at three, and its free level and get index read zero", ok);

        // Cancelled before its turn, and cancelled on the wire.
        ok = up(base_fd()) && Can::tx_cancel_interrupts(7);
        ok = ok && Can::tx_put(big[0]).has_value() && Can::tx_put(big[1]).has_value() && Can::tx_cancel(2);
        beat();
        ok = ok && Can::tx_pending() == 1u && Can::tx_cancelled() == 2u && Can::tx_occurred() == 0u &&
             (Can::flags() & FdcanFlag::cancellation_finished) != 0u;
        ok = ok && done(1, 2) && wait([] { return Can::status().activity == FdcanActivity::idle; }, bits(100)) &&
             Can::tx_occurred() == 1u && Can::events_available() == 1u && Can::tx_free() == 3u;
        FdcanTxEvent e{};
        ok = ok && Can::event_read(e) && e.event_type == 1u;
        bench.verdict("a request cancelled before its turn never leaves, and the FIFO goes on", ok);
        Can::clear_flags(FdcanFlag::all);
        const auto b = Can::tx_put(big[0]);
        const uint8_t bit = b ? static_cast<uint8_t>(1u << *b) : uint8_t{0};
        ok = b && wait([] { return Can::status().activity == FdcanActivity::transmitter; }, bits(100)) &&
             Can::tx_cancel(bit);
        beat();
        ok = ok && Can::tx_pending() == bit && (Can::flags() & FdcanFlag::cancellation_finished) == 0u &&
             done(bit) && (Can::tx_cancelled() & bit) != 0u && Can::tx_pending() == 0u && Can::event_read(e) &&
             e.event_type == 2u && (Can::flags() & FdcanFlag::cancellation_finished) != 0u;
        bench.verdict("one cancelled on the wire is finished: sent, cancelled, and event type 2", ok);
        ok = b && Can::tx_put(make(1, 1)).has_value() && done(static_cast<uint8_t>(1u << ((*b + 1u) % 3u)));
        c = base();
        c.disable_auto_retransmit = true;
        ok = ok && up(c) && send(make(1, 1)) && Can::event_read(e) && e.event_type == 2u && Can::tx_cancelled() == 0u;
        bench.verdict("with no retransmission a frame sent is event type 2 and no cancellation", ok);

        // How far apart the frame sent and its event show: a fact, not a verdict.
        if (up(base()) && Can::tx_put(marked(1, 1)).has_value() &&
            wait([] { return Can::tx_occurred() != 0u; }, bits(frame_time))) {
            const uint32_t seen = Desk::cycles();
            const bool counted = wait([] { return Can::events_available() != 0u; }, bits(frame_time));
            const uint32_t later = Desk::cycles() - seen;
            say(counted ? "TXEFS counts the event at most " : "TXEFS counts no event in ", later,
                " core cycles after TXBTO was seen, ", cycles_of(1), " to a kernel clock");
        }

        // The event FIFO: three, and the fourth is lost.
        ok = up(base());
        for (uint8_t i = 1; i <= 4u; ++i) {
            ok = ok && send(marked(i, i));
            ok = ok && Can::events_available() == (i < 3u ? i : 3u) && Can::events_full() == (i >= 3u) &&
                 Can::events_lost() == (i == 4u);
        }
        const uint32_t all_three = FdcanFlag::tx_event_new | FdcanFlag::tx_event_full | FdcanFlag::tx_event_lost;
        ok = ok && (Can::flags() & all_three) == all_three && Can::event_get_index() == 0u && Can::event_put_index() == 0u;
        for (uint8_t i = 1; i <= 3u; ++i) {
            ok = ok && Can::event_read(e) && e.marker == i && Can::event_get_index() == i % 3u;
        }
        ok = ok && !Can::event_read(e);
        bench.verdict("the event FIFO holds three and says the fourth was lost", ok);

        // The two flags that need their buffer's own enable.
        ok = up(base()) && Can::tx_buffer_interrupts(2) && send(make(1, 1)) &&
             (Can::flags() & FdcanFlag::transmission_completed) == 0u && send(make(1, 1)) &&
             (Can::flags() & FdcanFlag::transmission_completed) != 0u;
        bench.verdict("the completion flag comes only from a buffer that TXBTIE names", ok);
        quiet();
    }

    // =============================================================================
    // k - the counters of time
    // =============================================================================

    static void counters() {
        auto& bench = Desk::bench;
        quiet();
        FdcanConfig c = base();
        bool ok = up(c);
        (void)wait([] { return false; }, bits(50));
        bench.equals("with no source the timestamp stays at zero", Can::timestamp_value(), 0u);
        c.timestamp = FdcanTimestamp::internal;
        c.timestamp_prescaler = 16;
        if (up(c)) {
            weigh("the timestamp counts once every sixteen bits", nominal, 16, 1, 250);
        }
        c.timestamp_prescaler = 3;
        if (up(c)) {
            weigh("and once every three", nominal, 3, 1, 1000);
        }
        c.timestamp_prescaler = 1;
        ok = up(c);
        (void)wait([] { return Can::timestamp_value() > 200u; }, bits(1000));
        uint32_t from = Desk::cycles();
        Can::reset_timestamp();
        uint32_t to = Desk::cycles();
        const uint16_t after = Can::timestamp_value();
        const uint32_t read = Desk::cycles();
        bench.at_most("a write clears it", after, (read - from) / bits(1) + 1u, "bit times later");
        Can::clear_flags(FdcanFlag::all);
        Span s = watch([] { return (Can::flags() & FdcanFlag::timestamp_wrap) != 0u; }, from, to, bits(70'000));
        timed("and it says when it wraps, 65536 bits on", s, 65'535, 65'537);

        // The timeout counter, by itself: one period, and the next.
        c.timestamp_prescaler = 2;
        c.timeout_enable = true;
        c.timeout_period = 400;
        const auto expired = [] { return (Can::flags() & FdcanFlag::timeout) != 0u; };
        ok = up(c);
        from = Desk::cycles();
        Can::reset_timeout();
        to = Desk::cycles();
        Can::clear_flags(FdcanFlag::all);
        s = watch(expired, from, to, bits(3000));
        // Counted every second bit, its first count comes with one of the first two.
        timed("the timeout counter runs down in the timestamp's unit", s, 798, 801);
        Can::clear_flags(FdcanFlag::timeout);
        // Whether it starts again the manual says both ways: "immediately
        // restarted at TOP" (44.3.4), and "the timeout counter is stopped"
        // (44.4.11, the counter's own register). So what the chip does is
        // printed, and no verdict stands on it.
        s = watch(expired, from, to, bits(4000));
        if (s.came) {
            say("it starts again by itself: the next expiry between ", s.least / bits(1), " and ", s.most / bits(1) + 1u,
                " bit times from the start");
        } else {
            say("it does not start again by itself: no expiry in ", s.least / bits(1), " bit times");
        }

        // Under a FIFO: held while it is empty, started by its first element.
        static constexpr FdcanTimeoutMode modes[] = {FdcanTimeoutMode::rx_fifo0, FdcanTimeoutMode::rx_fifo1,
                                                     FdcanTimeoutMode::tx_event_fifo};
        ok = true;
        for (const FdcanTimeoutMode mode : modes) {
            c.timeout_mode = mode;
            c.non_matching_standard =
                mode == FdcanTimeoutMode::rx_fifo1 ? FdcanNonMatching::fifo1 : FdcanNonMatching::fifo0;
            ok = up(c) && ok;
            (void)wait([] { return false; }, bits(1000));
            ok = ok && !expired() && Can::timeout_value() == 400u;
            from = Desk::cycles();
            ok = ok && send(make(1, 0)) && !expired();
            ok = ok && wait([] { return Can::timeout_value() < 399u; }, bits(100)) && wait(expired, bits(1200)) &&
                 Desk::cycles() - from >= bits(800);
            FdcanFrame got{};
            FdcanTxEvent e{};
            (void)Can::rx_read(0, got);
            (void)Can::rx_read(1, got);
            (void)Can::event_read(e);
            ok = ok && wait([] { return Can::timeout_value() == 400u; }, bits(100));
        }
        bench.verdict("under each of the three FIFOs it waits for an element, runs out, and is preset when it is taken",
                      ok);
        quiet();
    }

    // =============================================================================
    // l - the interrupts
    // =============================================================================

    static void interrupts() {
        auto& bench = Desk::bench;
        quiet();
        // Fifteen of the flags raised first, none enabled.
        using T = FdcanFilterType;
        using A = FdcanFilterAction;
        constexpr uint32_t raised =
            FdcanFlag::rx_fifo0_new | FdcanFlag::rx_fifo0_full | FdcanFlag::rx_fifo0_lost | FdcanFlag::rx_fifo1_new |
            FdcanFlag::rx_fifo1_full | FdcanFlag::rx_fifo1_lost | FdcanFlag::high_priority |
            FdcanFlag::transmission_completed | FdcanFlag::cancellation_finished | FdcanFlag::tx_fifo_empty |
            FdcanFlag::tx_event_new | FdcanFlag::tx_event_full | FdcanFlag::tx_event_lost | FdcanFlag::timestamp_wrap |
            FdcanFlag::timeout;
        FdcanConfig c = base_fd();
        c.standard_filters = 2;
        c.timestamp = FdcanTimestamp::internal;
        c.timeout_enable = true;
        c.timeout_period = 2000;
        bool ok = prepare(c) && Can::standard_filter(0, {T::dual, A::store_fifo1, 0x11, 0x11}) &&
                  Can::standard_filter(1, {T::dual, A::priority, 0x12, 0x12}) && Can::tx_buffer_interrupts(7) &&
                  Can::tx_cancel_interrupts(7) && Can::start();
        Can::interrupt_lines(true, true);
        C::Interrupts::enable(Can::irq0());
        C::Interrupts::enable(Can::irq1());
        for (uint8_t i = 0; i < 4u; ++i) {
            ok = ok && send(make(0x10, 1)) && send(make(0x11, 1));
        }
        ok = ok && send(make(0x12, 1));
        const uint8_t first = Can::tx_put_index();
        const uint8_t second = static_cast<uint8_t>((first + 1u) % 3u);
        ok = ok && Can::tx_put(make_fd(0x13, 64, false)).has_value() && Can::tx_put(make(0x14, 1)).has_value() &&
             Can::tx_cancel(static_cast<uint8_t>(1u << second)) && done(static_cast<uint8_t>(1u << first), 2);
        ok = ok && wait([] { return (Can::flags() & raised) == raised; }, bits(70'000)) && taken_[0] == 0u &&
             taken_[1] == 0u && entries_[0] == 0u && entries_[1] == 0u;
        if (!ok) {
            say("flags ", hex(Can::flags()), " for ", hex(raised));
        }
        bench.verdict("fifteen flags stand and no line moves while none is enabled", ok);
        Can::stop();   // so that no flag comes back

        // One at a time, each on the line its group is sent to.
        ok = true;
        uint8_t turn = 0;
        for (uint8_t bit = 0; bit < 24u; ++bit) {
            const uint32_t flag = 1uL << bit;
            if ((raised & flag) == 0u) {
                continue;
            }
            const uint8_t line = static_cast<uint8_t>(turn++ & 1u);
            forget();
            // The other groups on the other line: only this one's place counts.
            const uint32_t group = fdcan_group_of(flag);
            bool one = Can::interrupt_line(FdcanGroup::all, static_cast<uint8_t>(1u - line)) &&
                       Can::interrupt_line(group, line) && (Can::flags_on_line(line) & FdcanFlag::all) == fdcan_flags_of(group);
            one = Can::interrupts(flag, true) && one;
            one = wait([line] { return entries_[line] != 0u; }, bits(100)) && one;
            settle();
            one = one && taken_[line] == flag && taken_[1u - line] == 0u && entries_[line] == 1u &&
                  entries_[1u - line] == 0u && (Can::flags() & flag) == 0u;
            one = Can::interrupts(flag, false) && one;
            if (!one) {
                say("flag ", hex(flag), ": line 0 served ", hex(taken_[0]), ", line 1 ", hex(taken_[1]), ", asked line ",
                    line);
                ok = false;
            }
        }
        bench.verdict("each reaches the line its group names, once, and its body clears it alone", ok);
        bench.equals("and none is left", Can::flags() & raised, 0u);

        // ILE holds the line, not the flag.
        Can::clear_flags(FdcanFlag::all);
        ok = up(base()) && Can::interrupts(FdcanFlag::rx_fifo0_new, true) && Can::interrupt_line(FdcanGroup::all, 0);
        forget();
        ok = ok && send(make(1, 1));
        settle();
        ok = ok && taken_[0] == 0u && (Can::flags() & FdcanFlag::rx_fifo0_new) != 0u;
        Can::interrupt_lines(true, false);
        ok = wait([] { return taken_[0] != 0u; }, bits(100)) && ok && taken_[0] == FdcanFlag::rx_fifo0_new;
        bench.verdict("with its line off in ILE a flag stands and waits; the line on, it is served", ok);

        // Two flags, one for each line, and each body takes its own.
        Can::interrupt_lines(false, false);
        ok = Can::interrupt_line(fdcan_group_of(FdcanFlag::tx_event_new), 1) &&
             Can::interrupts(FdcanFlag::rx_fifo0_new | FdcanFlag::tx_event_new, true) && send(make(2, 1));
        const uint32_t both = Can::flags();
        ok = ok && Can::isr1() == FdcanFlag::tx_event_new && Can::isr0() == FdcanFlag::rx_fifo0_new &&
             Can::flags() == (both & ~(FdcanFlag::rx_fifo0_new | FdcanFlag::tx_event_new)) && Can::isr0() == 0u &&
             Can::isr1() == 0u;
        bench.verdict("with a flag standing for each line, each body serves its own and leaves the rest", ok);
        ok = Can::interrupts(FdcanFlag::tx_event_new, false);
        forget();
        Can::interrupt_lines(true, false);
        while (Can::rx_available(0) > 1u) {
            FdcanFrame spare{};
            (void)Can::rx_read(0, spare);
        }

        // A new one while the bus runs.
        FdcanFrame got{};
        (void)Can::rx_read(0, got);
        entries_[0] = 0;
        for (uint8_t i = 0; i < 5u; ++i) {
            ok = ok && send(make(i, 1)) && wait([i] { return entries_[0] == i + 1u; }, bits(100)) && Can::rx_read(0, got) &&
                 got.id == i;
        }
        bench.verdict("five frames are five interrupts", ok);
        quiet();
    }

    // =============================================================================
    // m - errors, on a line that answers nothing
    // =============================================================================

    static FdcanConfig alone() {
        FdcanConfig c = base();
        c.mode = FdcanMode::normal;
        return c;
    }
    static bool idle_bus() {
        return wait([] { return Can::status().activity == FdcanActivity::idle; }, bits(1000));
    }
    static void errors() {
        auto& bench = Desk::bench;
        quiet();
        RxPad::claim_rx(Desk::pull_down);
        settle();
        bool ok = up(alone()) && Can::tx_put(make(1, 2)).has_value();
        (void)wait([] { return false; }, bits(200));
        FdcanErrorCounters e = Can::error_counters();
        ok = ok && Can::status().activity == FdcanActivity::synchronizing && Can::tx_pending() == 1u &&
             e.transmit == 0u && e.receive == 0u && e.logging == 0u;
        bench.verdict("on a line stuck dominant the node never sees the bus idle: the frame waits, nothing is counted",
                      ok);

        RxPad::pull(Desk::pull_up);
        settle();
        ok = up(alone()) && idle_bus();
        bench.verdict("on a recessive line it is on the bus after eleven bits", ok);
        Can::clear_flags(FdcanFlag::all);
        uint32_t from = Desk::cycles();
        ok = Can::tx_put(make(1, 2)).has_value();
        uint32_t to = Desk::cycles();
        Span s = watch([] { return (Can::flags() & FdcanFlag::bus_off) != 0u; }, from, to, bits(2000));
        // Every dominant bit is an error, eight on the counter each: sixteen
        // in a row and one more before the flags turn recessive, and then one
        // a try, a try being the start of frame, the flag of six, the
        // delimiter of eight, three between frames and eight held back: 26
        // bits, fifteen times. 17 + 15 * 26 = 407 bits, and at most two more a
        // try and three before the first.
        timed("dominant bits read back recessive take it off the bus", s, 407, 440);
        beat();
        FdcanStatus now = Can::status();
        const uint32_t steps =
            FdcanFlag::warning | FdcanFlag::error_passive | FdcanFlag::bus_off | FdcanFlag::protocol_error_arbitration;
        ok = now.bus_off && now.warning && now.error_passive && now.last_error == FdcanError::bit_dominant &&
             Can::in_init() && (Can::flags() & steps) == steps && Can::tx_occurred() == 0u;
        bench.verdict("bus off: the three states flagged, INIT set by the block, the error named", ok);

        // The way back: 129 times eleven recessive bits, counted in REC.
        Can::clear_flags(FdcanFlag::all);
        ok = Can::configuration(true);   // the request goes with it
        from = Desk::cycles();
        ok = Can::start() && ok;
        to = Desk::cycles();
        bool counted = false;
        bool named = false;
        s = watch(
            [&] {
                const FdcanStatus st = Can::status();
                named = named || (st.bus_off && st.last_error == FdcanError::bit_dominant);
                const uint8_t rec = Can::error_counters().receive;
                counted = counted || (rec > 20u && rec < 128u);
                return !st.bus_off;
            },
            from, to, bits(4000));
        // The standard's 128 sequences of eleven at least, one more than the
        // manual's 129 at most.
        timed("it comes back after the recovery sequence", s, 1408, 1430);
        beat();
        e = Can::error_counters();
        now = Can::status();
        ok = ok && counted && named && e.transmit == 0u && e.receive == 0u && !now.warning && !now.error_passive &&
             (Can::flags() & FdcanFlag::bus_off) != 0u;
        bench.verdict("the sequences were counted, and both error counters start again at zero", ok);

        // One attempt and no more.
        FdcanConfig c = alone();
        c.disable_auto_retransmit = true;
        ok = up(c) && idle_bus() && Can::tx_cancel_interrupts(7) && Can::tx_put(make(1, 2)).has_value() &&
             wait([] { return Can::tx_cancelled() == 1u; }, bits(200));
        (void)wait([] { return false; }, bits(200));
        ok = ok && Can::tx_pending() == 0u && Can::tx_occurred() == 0u;
        bench.verdict("with no retransmission a frame that failed is cancelled", ok);
        // TCF is for a cancellation the program asked for: this one it learns
        // from TXBCF and from the error.
        const uint32_t told = Can::flags();
        bench.verdict("the protocol error says so, and the cancellation's flag, armed, does not",
                      (told & FdcanFlag::protocol_error_arbitration) != 0u &&
                          (told & FdcanFlag::cancellation_finished) == 0u);
        e = Can::error_counters();
        bench.within("one attempt costs sixteen errors, or one more", e.transmit, 128u, 136u);
        ok = e.logging == e.transmit / 8u && !Can::status().bus_off;
        e = Can::error_counters();
        ok = ok && e.logging == 0u && e.transmit >= 128u;
        bench.verdict("each was logged, and reading the log empties it alone", ok);

        // The log overflows: attempts and recoveries until it says so.
        ok = up(alone()) && idle_bus();
        for (uint8_t round = 0; ok && round < 12u && (Can::flags() & FdcanFlag::error_logging_overflow) == 0u; ++round) {
            ok = Can::tx_put(make(1, 2)).has_value() && wait([] { return Can::in_init(); }, bits(1000)) &&
                 Can::configuration(true) && Can::start() && wait([] { return !Can::status().bus_off; }, bits(4000));
        }
        ok = ok && (Can::flags() & FdcanFlag::error_logging_overflow) != 0u;
        const uint8_t full = Can::error_counters().logging;
        bench.verdict("the error log says when it overflows", ok);
        bench.equals("and stops at its top", full, 255u);
        quiet();
    }

    // =============================================================================
    // n - the test register, the pads, the silent modes
    // =============================================================================

    /// Send a frame and watch the transmit pad for a dominant level.
    static bool pad_moves(bool& arrived) {
        bool low = false;
        const auto b = Can::tx_put(make(0, 8));
        arrived = b && wait(
                           [&] {
                               low = low || !TxPad::pin::read();
                               return Can::tx_occurred() != 0u;
                           },
                           bits(200, slow));
        beat();
        FdcanFrame got{};
        arrived = arrived && Can::rx_read(0, got) && got.length == 8u;
        return low;
    }
    static void modes() {
        auto& bench = Desk::bench;
        quiet();
        RxPad::claim_rx(Desk::pull_up);
        TxPad::claim_tx();
        FdcanConfig c = base();
        c.mode = FdcanMode::normal;
        bool ok = prepare(c) && !Can::tx_pin(FdcanTxPin::dominant) && !Can::loop_back(true) && !Can::loop_back();
        bench.verdict("the test register is closed until CCCR.TEST opens it", ok);
        ok = Can::test_mode(true) && Can::test_mode();
        settle();
        ok = ok && Can::rx_pin() && TxPad::pin::read() && Can::tx_pin() == FdcanTxPin::core;
        RxPad::pull(Desk::pull_down);
        ok = Can::tx_pin(FdcanTxPin::dominant) && ok;
        settle();
        ok = ok && !Can::rx_pin() && !TxPad::pin::read() && Can::tx_pin() == FdcanTxPin::dominant;
        ok = Can::tx_pin(FdcanTxPin::recessive) && ok;
        settle();
        ok = ok && TxPad::pin::read() && Can::tx_pin() == FdcanTxPin::recessive && !Can::loop_back();
        ok = Can::tx_pin(FdcanTxPin::core) && Can::tx_pin() == FdcanTxPin::core && ok;
        bench.verdict("it drives the transmit pad to either level and reads the receive one", ok);
        ok = Can::tx_pin(FdcanTxPin::recessive) && Can::loop_back(true) && Can::loop_back() && Can::loop_back(false) &&
             !Can::loop_back() && Can::tx_pin() == FdcanTxPin::recessive;
        bench.verdict("loop-back goes on and off and leaves the pad's field alone", ok);
        ok = Can::loop_back(true) && !Can::restricted(true) && !Can::restricted() && Can::test_mode(false) && !Can::loop_back() && Can::tx_pin() == FdcanTxPin::core;
        bench.verdict("restricted operation is refused under loop-back; closing the register resets it", ok);
        ok = Can::test_mode(true) && Can::restricted(true) && !Can::loop_back(true) && !Can::loop_back() &&
             Can::restricted(false) && Can::loop_back(true);
        bench.verdict("and loop-back is refused under restricted operation", ok);

        // The receive pin stuck dominant all along: loop-back does not look at it.
        c = base();
        c.nominal = slow;
        c.mode = FdcanMode::external_loop_back;
        bool arrived = false;
        ok = up(c);
        bool low = pad_moves(arrived);
        FdcanErrorCounters e = Can::error_counters();
        bench.verdict("external loop-back: the frame is on the transmit pad and comes back inside",
                      ok && low && arrived && e.transmit == 0u && e.logging == 0u);
        c.mode = FdcanMode::internal_loop_back;
        ok = up(c);
        low = pad_moves(arrived);
        bench.verdict("internal loop-back: it comes back and the pad stays recessive", ok && !low && arrived);

        RxPad::pull(Desk::pull_up);
        settle();
        c = alone();
        c.mode = FdcanMode::restricted;
        ok = up(c) && idle_bus() && Can::tx_put(make(1, 1)).has_value();
        (void)wait([] { return false; }, bits(200));
        e = Can::error_counters();
        ok = ok && Can::tx_pending() == 1u && Can::tx_occurred() == 0u && e.transmit == 0u && e.logging == 0u &&
             TxPad::pin::read();
        bench.verdict("in restricted operation a request waits and nothing is sent", ok);
        // Clearing ASM needs no configuration state, and lets it go.
        ok = Can::restricted(false) && !Can::restricted() &&
             wait([] { return (Can::flags() & FdcanFlag::protocol_error_arbitration) != 0u; }, bits(200));
        bench.verdict("and is sent when the mode is left, on the bus", ok);
        c.mode = FdcanMode::bus_monitor;
        ok = up(c) && idle_bus() && Can::tx_put(make(1, 1)).has_value();
        (void)wait([] { return false; }, bits(200));
        ok = ok && Can::tx_pending() == 0u && Can::tx_occurred() == 0u && Can::error_counters().transmit == 0u;
        bench.verdict("in bus monitoring a request is not even taken", ok);
        quiet();
    }

    // =============================================================================
    // o - power-down
    // =============================================================================

    static void power_down() {
        auto& bench = Desk::bench;
        quiet();
        const auto stopped = [] { return Can::power_down_acked(); };
        bool ok = up(base()) && !Can::power_down() && !Can::power_down_acked();
        Can::power_down(true);
        ok = ok && Can::power_down() && wait(stopped, bits(200)) && Can::in_init();
        bench.verdict("an idle node grants the clock stop and sets INIT", ok);
        Can::regs().CCCR = Can::regs().CCCR & ~Cccr::init;
        settle();
        bench.verdict("a write to INIT has no effect meanwhile", Can::in_init() && Can::power_down_acked());
        Can::power_down(false);
        ok = wait([] { return !Can::power_down_acked(); }, bits(200)) && !Can::power_down() && Can::in_init();
        ok = ok && Can::start() && loop(make(0x77, 8));
        bench.verdict("withdrawn, INIT stays until it is cleared, and frames go again", ok);

        ok = up(base_fd());
        for (uint8_t i = 0; i < 3u; ++i) {
            ok = ok && Can::tx_put(make_fd(i, 64, false, i)).has_value();
        }
        Can::power_down(true);
        ok = ok && !Can::power_down_acked() && wait(stopped, bits(3u * frame_time)) && Can::tx_occurred() == 7u &&
             Can::tx_pending() == 0u && Can::rx_available(0) == 3u;
        bench.verdict("with three frames pending it is granted after the last of them", ok);
        Can::power_down(false);

        // The program's own way to put the block away.
        ok = up(base()) && Can::interrupts(FdcanFlag::all, true) && Can::interrupt_line(FdcanGroup::rx_fifo0, 1);
        Can::interrupt_lines(true, true);
        Can::release();
        ok = ok && Can::bus_clock() && Can::in_init() && Can::interrupts() == 0u && !Can::interrupt_line_enabled(0) &&
             !Can::interrupt_line_enabled(1) && Can::interrupt_line() == 0u && Can::regs().TEST != 0u;
        bench.verdict("release() stops it and masks it, every group back on line 0, its configuration kept", ok);

        // A module put away asleep: no reset between, for the reset is every
        // instance's.
        ok = up(base());
        Can::power_down(true);
        ok = ok && wait(stopped, bits(200));
        Can::release();
        ok = ok && Can::enter(base()) && !Can::power_down() && Can::start() && loop(make(0x78, 8));
        bench.verdict("released with its clock stop granted, it is entered and started again without a reset", ok);
        quiet();
    }

    // =============================================================================
    // p - what the instances share
    // =============================================================================

    static void shared() {
        auto& bench = Desk::bench;
        quiet();
        FdcanConfig c = base();
        c.timestamp = FdcanTimestamp::internal;
        First::reset();
        bool ok = First::kernel_clock(Desk::kernel) && First::init_mode(false) && !Can::clock_divider(FdcanClockDivider::div6) &&
                  Can::clock_divider() == FdcanClockDivider::div1;
        bench.verdict("the divider is refused while the first instance is on the bus", ok);
        ok = First::init_mode(true) && First::configuration(true) && Can::clock_divider(FdcanClockDivider::div30) &&
             First::clock_divider() == FdcanClockDivider::div30 && Can::tq_hz(60'000'000) == 2'000'000u &&
             Can::clock_divider(FdcanClockDivider::div6) && Can::clock_divider() == FdcanClockDivider::div6;
        ok = ok && Can::enter(c) && Can::start();
        bench.verdict("with that instance's INIT and CCE set it is written, and read by every one", ok);
        weigh("one bit lasts six times as long", nominal, 1, 6, 1000);
        bench.verdict("and frames still go", ok && loop(make(0x66, 8)));
        Can::reset();
        bench.verdict("a reset takes the divider back", Can::clock_divider() == FdcanClockDivider::div1);

        if constexpr (other != 0u) {
            using Other = FdcanV1<C, other>;
            ok = prepare(base()) && Other::enter(base()) && Can::start() && Other::start();
            const FdcanFrame mine = make(0x101, 8, 1);
            const FdcanFrame its = make(0x202, 8, 2);
            FdcanFrame got{};
            ok = ok && Can::tx_put(mine).has_value() && Other::tx_put(its).has_value() &&
                 wait([] { return Can::tx_occurred() == 1u && Other::tx_occurred() == 1u; }, bits(frame_time));
            beat();
            ok = ok && Can::rx_available(0) == 1u && Other::rx_available(0) == 1u && Can::rx_read(0, got) && same(mine, got) &&
                 Other::rx_read(0, got) && same(its, got);
            bench.verdict("two instances in loop-back at once hear each itself", ok);
            Other::release();
            ok = Can::bus_clock() && loop(mine);
            bench.verdict("one released, the other goes on", ok);
            ok = Other::enter(base()) && Other::start();
            settle();
            ok = ok && Other::tx_put(its).has_value() && wait([] { return Other::rx_available(0) == 1u; }, bits(frame_time)) &&
                 Other::rx_read(0, got) && same(its, got);
            bench.verdict("and the released one comes back beside it", ok);
            ok = Other::stop() && Other::configuration(true) && Other::nominal_timing(slow);
            Can::reset();
            ok = ok && Other::regs().NBTP == Regs::Nbtp::reg.reset;
            bench.verdict("one reset is every instance's", ok);
        }
        quiet();
    }

    // =============================================================================
    // q, r - two nodes
    // =============================================================================

    /// The bus of two instances, spelled once so that a desk without one
    /// instantiates none of it.
    template <uint8_t l, uint8_t r>
    struct Bus {
        using Left = FdcanV1<C, l>;
        using Right = FdcanV1<C, r>;
        using LeftRx = typename C::template Pad<Desk::left_rx>;
        using LeftTx = typename C::template Pad<Desk::left_tx>;
        using RightRx = typename C::template Pad<Desk::right_rx>;
        using RightTx = typename C::template Pad<Desk::right_tx>;

        static constexpr FdcanBitTiming rate = nominal_at(Desk::bus_hz);
        static constexpr std::optional<FdcanBitTiming> twice = data_at(2u * Desk::bus_hz);
        static constexpr uint32_t frame = 900;

        static void free() {
            LeftRx::release();
            LeftTx::release();
            RightRx::release();
            RightTx::release();
        }
        static void join() {
            LeftRx::function(Desk::left_rx.function, {.pull = Desk::pull_up});
            RightRx::function(Desk::right_rx.function, {.pull = Desk::pull_up});
            LeftTx::function(Desk::left_tx.function, {.pull = Desk::pull_up, .open_drain = true});
            RightTx::function(Desk::right_tx.function, {.pull = Desk::pull_up, .open_drain = true});
            settle();
        }
        static FdcanConfig config() {
            FdcanConfig c{};
            c.nominal = rate;
            // The data phase no faster than twice the wire's rate; where the
            // kernel clock is too fast for that field, at the nominal rate.
            c.data = twice ? *twice : FdcanBitTiming{};
            c.fd = twice ? FdcanFd::on_with_bit_rate_switch : FdcanFd::off;
            c.timestamp = FdcanTimestamp::internal;
            return c;
        }
        static bool up(const FdcanConfig& a, const FdcanConfig& b) {
            Left::bus_clock(true);
            Left::reset();
            return Left::kernel_clock(Desk::kernel) && Left::enter(a) && Right::enter(b) && Left::start() &&
                   Right::start() && rest();
        }
        static bool rest() {
            return wait(
                [] {
                    return Left::status().activity == FdcanActivity::idle &&
                           Right::status().activity == FdcanActivity::idle;
                },
                bits(2000, rate));
        }
        static void time(uint32_t n) {
            (void)wait([] { return false; }, bits(n, rate));
        }
        /// One frame from A to B: sent, acknowledged, received whole, and not
        /// heard by its sender.
        template <typename A, typename B>
        static bool carry(const FdcanFrame& f) {
            FdcanFrame got{};
            FdcanTxEvent e{};
            const auto b = A::tx_put(f);
            const bool sent =
                b && wait([b] { return ((A::tx_occurred() >> *b) & 1u) != 0u; }, bits(frame, rate));
            time(1);   // the wire's beat()
            return sent && A::event_read(e) && B::rx_read(0, got) && same(f, got) && A::rx_available(0) == 0u;
        }
        template <typename A>
        static bool untouched() {
            const FdcanErrorCounters e = A::error_counters();
            return e.transmit == 0u && e.receive == 0u && e.logging == 0u;
        }
        /// The left node's longest frame, on the wire: time for both to ask
        /// for what comes after it.
        static bool occupy(const FdcanFrame& block) {
            const bool on = Left::tx_put(block).has_value() &&
                            wait([] { return Left::status().activity == FdcanActivity::transmitter; }, bits(100, rate));
            time(20);   // past its identifier, where another could still join
            return on;
        }
        static FdcanFrame blocker() {
            return config().fd != FdcanFd::off ? make_fd(0x7FF, 64, false) : make(0x7FF, 8);
        }
        /// Both ask while a long frame is on the wire, so both start with the
        /// same bit. The left node's clock saw all three starts: the winner's
        /// comes where the long frame ends, the loser's where the winner's
        /// ends.
        static bool contend(const FdcanFrame& winner, const FdcanFrame& loser, bool left_wins) {
            FdcanFrame got{};
            FdcanFrame heard{};
            FdcanTxEvent first{};
            FdcanTxEvent mine{};
            FdcanTxEvent its{};
            const FdcanFrame block = blocker();
            bool ok = occupy(block) && Left::tx_put(left_wins ? winner : loser).has_value() &&
                      Right::tx_put(left_wins ? loser : winner).has_value();
            ok = ok && Left::status().activity == FdcanActivity::transmitter;
            ok = ok && wait([] { return Left::tx_pending() == 0u && Right::tx_pending() == 0u; }, bits(3u * frame, rate));
            time(1);
            ok = ok && Right::rx_read(0, got) && same(block, got) && Right::rx_read(0, got) &&
                 same(left_wins ? winner : loser, got) && Left::rx_read(0, heard) &&
                 same(left_wins ? loser : winner, heard) && Left::event_read(first) && Left::event_read(mine) &&
                 Right::event_read(its);
            const uint16_t won = left_wins ? mine.timestamp : heard.timestamp;
            const uint16_t lost = left_wins ? heard.timestamp : mine.timestamp;
            const uint32_t before = static_cast<uint16_t>(won - first.timestamp);
            const uint32_t after = static_cast<uint16_t>(lost - won);
            if (before != length_of(block).slow + 3u || after != length_of(winner).slow + 3u) {
                say("the winner ", before, " bit times after the long frame, the loser ", after, " after it");
                return false;
            }
            return ok;
        }
    };

    static void two_nodes() {
        auto& bench = Desk::bench;
        quiet();
        using B = Bus<Desk::left, Desk::right>;
        using Left = typename B::Left;
        using Right = typename B::Right;
        B::join();
        const FdcanConfig c = B::config();
        bool ok = B::up(c, c);
        bench.verdict("two nodes on one wire come up and find it idle", ok);
        ok = true;
        for (uint8_t length = 0; length <= 8u; ++length) {
            ok = B::template carry<Left, Right>(make(0x100u + length, length, length)) && ok;
            ok = B::template carry<Right, Left>(make(0x1200'0000u + length, length, length, true)) && ok;
        }
        FdcanFrame remote = make(0x3A5, 0);
        remote.remote = true;
        ok = B::template carry<Left, Right>(remote) && ok;
        bench.verdict("classic frames both ways, acknowledged, and the sender does not hear itself", ok);
        if (c.fd != FdcanFd::off) {
            ok = true;
            for (const uint8_t length : {0, 8, 12, 24, 64}) {
                ok = B::template carry<Left, Right>(make_fd(0x200u + length, length, true, length)) && ok;
                ok = B::template carry<Right, Left>(make_fd(0x300u + length, length, false, length)) && ok;
            }
            bench.verdict("FD frames both ways, with the switch and without", ok);
        } else {
            bench.skip("no data timing at the wire's rate from this kernel clock");
        }
        bench.verdict("and neither node counted an error",
                      B::template untouched<Left>() && B::template untouched<Right>());

        ok = B::contend(make(0x122, 4, 1), make(0x123, 4, 2), true) &&
             B::contend(make(0x122, 4, 3), make(0x123, 4, 4), false);
        bench.verdict("two that start together: the lower identifier goes first, the other right after", ok);
        ok = B::contend(make(0x155, 4, 5), make(0x155uL << 18, 4, 6, true), true) &&
             B::contend(make(0x0AAA'AAA8, 4, 7, true), make(0x0AAA'AAA9, 4, 8, true), false);
        remote.id = 0x210;
        ok = B::contend(make(0x210, 0), remote, false) && ok;
        bench.verdict("standard before extended with the same upper bits, data before remote, down to the last bit", ok);
        bench.verdict("losing the arbitration is no error",
                      B::template untouched<Left>() && B::template untouched<Right>());

        FdcanConfig once = c;
        once.disable_auto_retransmit = true;
        ok = B::up(c, once) && B::occupy(B::blocker()) && Left::tx_put(make(1, 1)).has_value() &&
             Right::tx_put(make(2, 1)).has_value() && Left::status().activity == FdcanActivity::transmitter;
        ok = ok && wait([] { return Left::tx_pending() == 0u && Right::tx_pending() == 0u; }, bits(2u * B::frame, B::rate));
        B::time(200);
        ok = ok && Right::tx_cancelled() == 1u && Right::tx_occurred() == 0u && Left::rx_available(0) == 0u &&
             Right::rx_available(0) == 2u;
        bench.verdict("with no retransmission the loser is cancelled", ok);
        B::free();
        quiet();
    }

    static void disagreement() {
        auto& bench = Desk::bench;
        quiet();
        using B = Bus<Desk::left, Desk::right>;
        using Left = typename B::Left;
        using Right = typename B::Right;
        B::join();
        const FdcanConfig c = B::config();
        FdcanFrame got{};

        // Nobody to acknowledge: the transmitter goes passive and stays there.
        bool ok = B::up(c, c) && Right::stop();
        ok = ok && Left::tx_put(c.fd != FdcanFd::off ? make_fd(0x31, 8, false) : make(0x31, 8)).has_value();
        B::time(4000);
        const FdcanErrorCounters e = Left::error_counters();
        const FdcanStatus s = Left::status();
        ok = ok && s.last_error == FdcanError::acknowledge && s.error_passive && !s.bus_off && Left::tx_pending() == 1u;
        bench.verdict("a node alone repeats its frame, error passive, and is never off the bus", ok);
        bench.equals("its counter stops where it turned passive", e.transmit, 128u);
        ok = Right::start() && wait([] { return Left::tx_occurred() == 1u; }, bits(2000, B::rate));
        B::time(1);
        ok = ok && Right::rx_read(0, got) && got.id == 0x31u;
        bench.verdict("with another on the bus the same frame arrives", ok);
        if (c.fd != FdcanFd::off) {
            bench.verdict("and says that its sender is error passive", got.error_state_indicator);
        }
        bench.equals("each frame delivered takes one from the counter", Left::error_counters().transmit, 127u);
        bench.verdict("which ends the passive state", !Left::status().error_passive);

        // One attempt each from here: what the other thinks of it.
        FdcanConfig once = c;
        once.disable_auto_retransmit = true;
        const auto refused = [] {
            const bool dropped = wait([] { return Left::tx_cancelled() == 1u; }, bits(2000, B::rate));
            B::time(1);
            return dropped && Left::tx_occurred() == 0u && Right::rx_available(0) == 0u;
        };
        FdcanConfig other_side = c;
        other_side.mode = FdcanMode::bus_monitor;
        ok = B::up(once, other_side) && Left::tx_put(make(0x32, 4)).has_value() && refused() &&
             Left::status().last_error == FdcanError::acknowledge;
        bench.verdict("a node that monitors the bus acknowledges nothing", ok);
        other_side.mode = FdcanMode::restricted;
        ok = B::up(once, other_side) && Right::tx_put(make(0x01, 4)).has_value() &&
             B::template carry<Left, Right>(make(0x33, 4)) && Right::tx_pending() == 1u;
        bench.verdict("one in restricted operation acknowledges and receives, and sends nothing", ok);
        if (c.fd != FdcanFd::off) {
            other_side = c;
            other_side.fd = FdcanFd::off;
            ok = B::up(once, other_side) && Left::tx_put(make_fd(0x34, 8, false)).has_value() && refused();
            const bool form = Right::status().last_error == FdcanError::form;
            ok = ok && form && Right::error_counters().receive != 0u && B::rest() &&
                 B::template carry<Left, Right>(make(0x35, 8));
            bench.verdict("a node without FD operation destroys an FD frame, and takes a classic one", ok);
            other_side = c;
            other_side.non_iso = true;
            ok = B::up(once, other_side) && Left::tx_put(make_fd(0x36, 8, false)).has_value() && refused() &&
                 Right::error_counters().receive != 0u && B::rest() && B::template carry<Left, Right>(make(0x37, 8));
            bench.verdict("the ISO format and the Bosch one refuse each other's FD frames", ok);
        } else {
            bench.skip("no data timing at the wire's rate from this kernel clock");
        }
        B::free();
        quiet();
    }
};

} // namespace brio
