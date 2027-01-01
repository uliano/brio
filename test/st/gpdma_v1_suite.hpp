/*
 * gpdma_v1_suite.hpp
 *
 * The suite of ST's GPDMA, version 1 (brio/st/gpdma_v1.hpp): what the block
 * does under the driver, judged letter by letter against the manual
 * (RM0481 ch. 16) and the description of its registers
 * (brio/st/regs/gpdma_v1.hpp). The letters are a template over a DESK, so the
 * ones a board runs (stm32h5/src/apps/test_st_gpdma_v1.cpp) are the ones the
 * model runs on a PC (test/test_st_gpdma_v1).
 *
 * WHAT A VERDICT MAY REST ON: bytes in memory, bits of the registers, the
 * order and the number of events, and time counted in the block's own
 * clock, which is the desk's counter. Never on how fast the core is: where
 * the core must look at a moving channel it looks twice, and the verdict is
 * about the interval between the looks. What an operation costs the core and
 * how fast a copy runs are printed and fail nothing.
 *
 * THE DESK, beyond suite_tools.hpp's four:
 *
 *   Chip                 the controllers' table (GpdmaV1Chip)
 *   bench                the verdicts' verbs
 *   pending(line), clear_pending(line)
 *   Loop                 a peripheral that hears itself, one beat of a byte a
 *                        frame: begin(out, in) starts it with the requests of
 *                        its output and of its input on or off, end() puts
 *                        it away; out(), in() its two data registers;
 *                        out_request, in_request their numbers; `frame`, the
 *                        cycles a byte takes; `lead`, the frames at most
 *                        between begin() and the first byte's own; overrun(),
 *                        whether a byte came over one not read. It holds two
 *                        bytes: one waiting in out(), one on its way. It asks
 *                        once for each time out() empties: feed(), a byte
 *                        written by the core where out() is empty, makes it
 *                        ask again. After an overrun it asks for no byte
 *                        received: clear_input() empties in() and takes the
 *                        overrun back.
 *   tx_n, tx_ch, rx_n, rx_ch, play_n, play_ch
 *                        three channels whose vectors the program binds to
 *                        tx_isr(), rx_isr() and play_isr(). For its copies the
 *                        suite uses channels 2 to 7 of controller 1 and 1, 2, 5,
 *                        6 and 7 of controller 2: those are other ones.
 *   far()                far_bytes of memory on another slave of the bus
 *                        matrix than the suite's own buffers, or null
 *   nowhere()            an address no bus master reaches, a multiple of four
 *   samples              how many short blocks letter n looks at in each of its
 *                        eight ways: more where a block costs little to run
 *   access_most          the most cycles one beat takes at one end of a
 *                        channel that has the bus to itself: for the ends of
 *                        waits and the span of a sweep; 8 or less
 *
 * No wire and no pad is the suite's. What it leaves to other suites: the
 * transports over these engines, and how a peripheral raises and drops its
 * request, which is the peripheral's.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <atomic>
#include <span>
#include <utility>

#include "st/gpdma_v1.hpp"
#include "util/dma_owner.hpp"

#include "suite_tools.hpp"

namespace brio {

template <typename Desk>
class GpdmaV1Suite : SuiteTools<Desk> {
    using Tools = SuiteTools<Desk>;
    using Tools::say, Tools::wait, Tools::pause, Tools::word;

    using C = typename Desk::Chip;
    using Regs = GpdmaV1Regs;
    using Ccr = Regs::Ccr;
    using Csr = Regs::Csr;
    using Ctr1 = Regs::Ctr1;
    using Ctr2 = Regs::Ctr2;
    using Cllr = Regs::Cllr;
    using Loop = typename Desk::Loop;
    using Level = typename C::DmaPriority;
    using Irq = typename C::DmaIrq;
    using Block = GpdmaV1Block<Level>;

    template <uint8_t n, uint8_t ch>
    using Channel = GpdmaV1Channel<C, n, ch>;
    /// A copy on a channel with a 32-byte FIFO and on one with 8 bytes.
    using Big = GpdmaV1CopyEngine<C, 1, 4>;
    using Small = GpdmaV1CopyEngine<C, 2, 2>;

    using Tx = GpdmaV1TxEngine<C, Desk::tx_n, Desk::tx_ch>;
    using Rx = GpdmaV1RxEngine<C, Desk::rx_n, Desk::rx_ch>;
    using Play = GpdmaV1LoopEngine<C, Desk::play_n, Desk::play_ch, uint8_t>;
    using TxChannel = Channel<Desk::tx_n, Desk::tx_ch>;
    using RxChannel = Channel<Desk::rx_n, Desk::rx_ch>;
    using PlayChannel = Channel<Desk::play_n, Desk::play_ch>;
    struct Hand {};
    struct HandIn {};
    struct HandPlay {};
    static_assert(dma_claim<DmaSlotId<Desk::tx_n, Desk::tx_ch>, Hand>);
    static_assert(dma_claim<DmaSlotId<Desk::rx_n, Desk::rx_ch>, HandIn>);
    static_assert(dma_claim<DmaSlotId<Desk::play_n, Desk::play_ch>, HandPlay>);

    static auto& bench() { return Desk::bench; }

    // ---- memory -------------------------------------------------------------------

    static constexpr uint32_t room = 4096;
    static constexpr uint8_t blank = 0x5A;
    alignas(1024) static inline uint8_t from_[room + 64];
    alignas(1024) static inline uint8_t to_[room + 64];

    static uint32_t at(const volatile void* p) { return C::address(p); }

    /// The source filled so that every byte tells, the destination blank.
    static void prepare(uint32_t salt) {
        for (uint32_t i = 0; i < sizeof(from_); ++i) {
            from_[i] = static_cast<uint8_t>(word(i + salt * 4099u) >> 8);
        }
        blank_all();
    }
    static void blank_all() {
        for (uint8_t& b : to_) {
            b = blank;
        }
    }
    static bool blank_between(uint32_t first, uint32_t last) {
        for (uint32_t i = first; i < last; ++i) {
            if (to_[i] != blank) {
                return false;
            }
        }
        return true;
    }
    /// Whether `n` bytes went from `s` in the source to `d` in the
    /// destination, and nothing around them was touched.
    static bool copied(uint32_t s, uint32_t d, uint32_t n) {
        for (uint32_t i = 0; i < n; ++i) {
            if (to_[d + i] != from_[s + i]) {
                return false;
            }
        }
        const uint32_t before = d < 64u ? 0u : d - 64u;
        const uint32_t after = d + n + 64u < sizeof(to_) ? d + n + 64u : static_cast<uint32_t>(sizeof(to_));
        return blank_between(before, d) && blank_between(d + n, after);
    }

    // ---- waits ----------------------------------------------------------------------

    /// More than a block of `beats` beats lasts, alone or among sixteen
    /// channels: each beat an access at each end, each access access_most
    /// cycles and taken in turn with the fifteen others'; and as much as a
    /// hundred beats more for the start and the end.
    static constexpr uint32_t long_enough(uint32_t beats) { return (beats + 100u) * 2u * Desk::access_most * 16u; }

    template <typename Ch>
    static bool ended(uint32_t beats) {
        return wait([] { return !Ch::enabled(); }, long_enough(beats));
    }
    template <typename E>
    static bool copy_done(uint32_t beats) {
        if (wait([] { return !E::busy(); }, long_enough(beats))) {
            return true;
        }
        (void)E::abandon();
        return false;
    }

    /// Whether a channel's line is closed at the interrupt controller: a block
    /// whose end raises it leaves it pending, and no handler enters to take the
    /// flag. The channel is left reset, whatever engine it was armed for.
    template <typename Ch>
    static bool line_closed() {
        bool closed = Ch::reset() && Ch::load(Block{.source = at(from_), .destination = at(to_), .bytes = 16});
        Ch::regs().CCR = Ch::control() | Ccr::tcie;
        Ch::enable();
        closed = closed && ended<Ch>(16);
        pause(Tools::us(1));   // a line's way to the interrupt controller
        closed = closed && Desk::pending(Ch::irq()) && (Ch::flags() & DmaFlag::complete) != 0u;
        (void)Ch::reset();
        pause(Tools::us(1));
        Desk::clear_pending(Ch::irq());
        return closed;
    }

    // ---- the three vectors -------------------------------------------------------------

    static inline void (*tx_body_)() = nullptr;
    static inline void (*rx_body_)() = nullptr;
    static inline void (*play_body_)() = nullptr;

    struct Events {
        volatile uint32_t entries;
        volatile uint32_t ends;
        volatile uint32_t halves;
        volatile uint32_t errors;
        volatile uint32_t moved;     ///< what complete() gave back, summed
        void clear() {
            entries = 0;
            ends = 0;
            halves = 0;
            errors = 0;
            moved = 0;
        }
        template <typename E>
        void take(uint8_t f) {
            entries = entries + 1u;
            if ((f & E::flag_error) != 0u) {
                errors = errors + 1u;
                (void)E::abandon();
                return;
            }
            if ((f & E::flag_half) != 0u) {
                halves = halves + 1u;
            }
            if ((f & E::flag_complete) != 0u) {
                ends = ends + 1u;
                moved = moved + E::complete();
            }
        }
    };
    static inline Events out_{};
    static inline Events in_{};
    static inline Events played_{};

    template <typename E, Events& e>
    static void serve() {
        e.template take<E>(E::service());
    }
    static void bind() {
        tx_body_ = &serve<Tx, out_>;
        rx_body_ = &serve<Rx, in_>;
        play_body_ = &serve<Play, played_>;
        out_.clear();
        in_.clear();
        played_.clear();
    }

public:
    static void tx_isr() { tx_body_(); }
    static void rx_isr() { rx_body_(); }
    static void play_isr() { play_body_(); }

private:
    template <uint8_t n, uint8_t ch>
    static void silence_line() {
        C::Interrupts::disable(Channel<n, ch>::irq());
        Desk::clear_pending(Channel<n, ch>::irq());
    }
    /// Both controllers out of a reset, their gates open, their lines off and
    /// nothing pending on them: an engine's arm() enables the one it wants.
    static void fresh() {
        GpdmaV1<C, 1>::init();
        GpdmaV1<C, 2>::init();
        GpdmaV1<C, 1>::reset();
        GpdmaV1<C, 2>::reset();
        each_channel([]<uint8_t n, uint8_t ch>() { silence_line<n, ch>(); });
        bind();
    }

    /// Every channel of a controller, or of both.
    template <uint8_t n, typename F>
    static void each_channel_of(F&& f) {
        [&]<uint8_t... ch>(std::integer_sequence<uint8_t, ch...>) {
            (f.template operator()<n, ch>(), ...);
        }(std::make_integer_sequence<uint8_t, Regs::channels>{});
    }
    template <typename F>
    static void each_channel(F&& f) {
        each_channel_of<1>(f);
        each_channel_of<2>(f);
    }

    // =============================================================================
    // a - the registers
    // =============================================================================

    template <uint8_t n>
    static typename C::Word& register_at(uint32_t offset) {
        return *(reinterpret_cast<typename C::Word*>(&GpdmaV1<C, n>::regs()) + offset / 4u);
    }
    /// How many registers read something else than their reset value.
    template <uint8_t n>
    static uint32_t not_reset() {
        uint32_t wrong = 0;
        for (const Register& r : Regs::registers) {
            for (uint8_t k = 0; k < r.repeat.count; ++k) {
                const uint32_t offset = r.offset + uint32_t{k} * r.repeat.stride;
                const uint32_t seen = register_at<n>(offset);
                if (seen != (r.reset & ~r.bits(Access::w))) {
                    ++wrong;
                    say("GPDMA", n, " ", r.name, " at ", hex(offset), " reads ", hex(seen));
                }
            }
        }
        return wrong;
    }
    /// The bits of a channel's register a program may write and read back at
    /// rest. Left out: SUSP, of which the manual does not say what an idle
    /// channel answers; PFREQ, "not present" on most channels (16.8.11); the
    /// two security bits, which a nonsecure access does not write (16.8.10).
    static constexpr uint32_t writable(const Register& r) {
        uint32_t m = r.bits(Access::rw);
        m &= r.offset == Ccr::reg.offset ? ~Ccr::susp.mask : ~0u;
        m &= r.offset == Ctr2::reg.offset ? ~Ctr2::pfreq.mask : ~0u;
        m &= r.offset == Ctr1::reg.offset ? ~(Ctr1::ssec.mask | Ctr1::dsec.mask) : ~0u;
        return m;
    }
    template <uint8_t n>
    static uint32_t not_kept() {
        uint32_t wrong = 0;
        for (uint8_t pass = 0; pass < 2u; ++pass) {
            for (const bool writing : {true, false}) {
                uint32_t i = 0;
                for (const Register& r : Regs::registers) {
                    if (r.offset < Regs::first_channel || r.bits(Access::rw) == 0u) {
                        continue;
                    }
                    for (uint8_t k = 0; k < r.repeat.count; ++k, ++i) {
                        const uint32_t offset = r.offset + uint32_t{k} * r.repeat.stride;
                        const uint32_t value = (pass == 0u ? word(i) : ~word(i)) & writable(r);
                        if (writing) {
                            register_at<n>(offset) = value;
                        } else if ((register_at<n>(offset) & writable(r)) != value) {
                            ++wrong;
                            say("GPDMA", n, " ", r.name, " at ", hex(offset), " did not keep ", hex(value));
                        }
                    }
                }
            }
        }
        return wrong;
    }
    template <uint8_t n>
    static void controller_registers() {
        using D = GpdmaV1<C, n>;
        D::bus_clock(false);
        const bool closed = !D::bus_clock();
        D::init();
        const bool open = D::bus_clock();
        bench().verdict("init() opens the clock gate", closed && open);
        D::reset();
        bench().equals("after the reset pulse, registers that do not read their reset value", not_reset<n>(), 0u);
        bench().equals("channel registers that lost a bit written to them, each written before any is read back",
                       not_kept<n>(), 0u);
        const uint32_t kept = register_at<n>(Regs::Csar::reg.offset);
        D::init();
        const bool once = register_at<n>(Regs::Csar::reg.offset) == kept;
        D::bus_clock(false);
        D::init();
        bench().verdict("init() resets nothing, on an open gate or on a closed one",
                        kept != 0u && once && register_at<n>(Regs::Csar::reg.offset) == kept);
        D::reset();
        bench().equals("and the reset pulse clears them all", not_reset<n>(), 0u);
    }
    static void ta_registers() {
        controller_registers<1>();
        controller_registers<2>();
    }

    // =============================================================================
    // b - a block on every channel
    // =============================================================================

    static uint32_t lines_pending() {
        uint32_t m = 0;
        each_channel([&m]<uint8_t n, uint8_t ch>() {
            m |= Desk::pending(Channel<n, ch>::irq()) ? 1u << (8u * (n - 1u) + ch) : 0u;
        });
        return m;
    }

    static void tb_channels() {
        fresh();
        uint32_t bytes_wrong = 0;
        uint32_t ends_wrong = 0;
        uint32_t quiet_wrong = 0;
        uint32_t line_wrong = 0;
        uint32_t clear_wrong = 0;
        each_channel([&]<uint8_t n, uint8_t ch>() {
            using Ch = Channel<n, ch>;
            using D = GpdmaV1<C, n>;
            constexpr uint32_t me = 1u << (8u * (n - 1u) + ch);
            constexpr uint32_t bytes = 512;
            prepare(n * 8u + ch);
            const Block b{.source = at(from_),
                          .destination = at(to_ + 64),
                          .bytes = bytes,
                          .source_width = DmaWidth::word,
                          .destination_width = DmaWidth::word,
                          .source_burst = 4,
                          .destination_burst = 4};
            // Twice: with no event enabled, then with the end's.
            bool ok = Ch::load(b);
            Ch::enable();
            ok = ok && ended<Ch>(bytes / 4u);
            const uint32_t sr = Ch::status();
            bytes_wrong += ok && copied(0, 64, bytes) ? 0u : 1u;
            ends_wrong += (sr & (DmaFlag::all | DmaFlag::idle)) == (DmaFlag::complete | DmaFlag::half | DmaFlag::idle) &&
                                  Ch::idle() && Ch::flags() == (DmaFlag::complete | DmaFlag::half) &&
                                  Ch::remaining_bytes() == 0u && Ch::source() == at(from_) + bytes &&
                                  Ch::destination() == at(to_ + 64) + bytes && Ch::fifo_level() == 0u
                              ? 0u
                              : 1u;
            quiet_wrong += D::pending() == 0u && lines_pending() == 0u ? 0u : 1u;
            ok = Ch::load(b);
            quiet_wrong += ok && Ch::flags() == 0u ? 0u : 1u;
            Ch::regs().CCR = Ch::control() | Ccr::tcie;
            Ch::enable();
            (void)ended<Ch>(bytes / 4u);
            pause(Tools::us(1));   // a line's way to the interrupt controller
            line_wrong += D::pending() == 1u << ch && lines_pending() == me ? 0u : 1u;
            Ch::clear(DmaFlag::half);
            clear_wrong += Ch::flags() == DmaFlag::complete && D::pending() == 1u << ch ? 0u : 1u;
            Ch::clear(DmaFlag::all);
            const bool clear = Ch::flags() == 0u && D::pending() == 0u;
            pause(Tools::us(1));   // the line down before its pending bit is cleared
            Desk::clear_pending(Ch::irq());
            clear_wrong += clear && lines_pending() == 0u ? 0u : 1u;
        });
        bench().equals("of sixteen channels, those whose 512 bytes are not in place, or that touched a byte around them",
                       bytes_wrong, 0u);
        bench().equals("those that did not end with the half and the end flagged, idle, BNDT 0, the FIFO empty and "
                       "both addresses past the block",
                       ends_wrong, 0u);
        bench().equals("those that raised a line with no event enabled, or kept a flag through load()", quiet_wrong, 0u);
        bench().equals("those that did not raise their own line and MISR bit alone with the end enabled", line_wrong, 0u);
        bench().equals("those on which CxFCR cleared another flag than the one written, or not all of them",
                       clear_wrong, 0u);
        // Over a channel whose registers hold another transfer's words - a
        // request, a linked list, events, a level - load() leaves its own.
        using Ch = Channel<1, 3>;
        auto& r = Ch::regs();
        uint32_t left_over = 0;
        for (const bool asked : {true, false}) {
            r.CTR2 = Ctr2::swreq | Ctr2::dreq | Ctr2::reqsel.of(0x2Bu);
            r.CLLR = Regs::CllrTwo::ull | Regs::CllrTwo::usa | 0x40u;
            r.CCR = Ccr::tcie | Ccr::htie | Ccr::lap | Ccr::prio.of(3u);
            const bool ok = Ch::load(Block{.source = at(from_),
                                           .destination = at(to_),
                                           .bytes = 16,
                                           .software_request = !asked,
                                           .request = static_cast<uint8_t>(asked ? 0x54u : 0u),
                                           .destination_request = asked});
            const uint32_t tr2 = asked ? Ctr2::dreq | Ctr2::reqsel.of(0x54u) : uint32_t{Ctr2::swreq};
            left_over += ok && r.CTR2 == tr2 && r.CLLR == 0u && r.CBR1 == 16u && r.CCR == 0u ? 0u : 1u;
        }
        bench().equals("blocks loaded over another transfer's words, a request's and a copy's, that kept one of them",
                       left_over, 0u);
        fresh();
    }

    // =============================================================================
    // c - every shape of a block
    // =============================================================================

    template <typename Ch>
    static bool shape(DmaWidth w, uint8_t sb, uint8_t db, uint8_t sp, uint8_t dp, bool si, bool di, uint32_t salt) {
        const uint32_t beat = dma_width_bytes(w);
        // From a place in the first Kbyte to one in the second, both a beat
        // off their round addresses, so that each side crosses a 1-Kbyte
        // boundary at a moment of its own.
        const uint32_t s = 700u + beat;
        const uint32_t d = 900u + beat * 3u;
        const uint32_t beats = 201;
        prepare(salt);
        if (!Ch::load(Block{.source = at(from_ + s),
                            .destination = at(to_ + d),
                            .bytes = beats * beat,
                            .source_width = w,
                            .destination_width = w,
                            .source_increment = si,
                            .destination_increment = di,
                            .source_burst = sb,
                            .destination_burst = db,
                            .source_port = sp,
                            .destination_port = dp})) {
            return false;
        }
        Ch::enable();
        if (!ended<Ch>(beats) || (Ch::flags() & DmaFlag::error) != 0u) {
            return false;
        }
        const uint32_t written = di ? beats * beat : beat;
        for (uint32_t i = 0; i < written; ++i) {
            const uint32_t k = si ? (di ? i : (beats - 1u) * beat + i) : i % beat;
            if (to_[d + i] != from_[s + k]) {
                return false;
            }
        }
        return blank_between(d - 64u, d) && blank_between(d + written, d + written + 64u) &&
               Ch::source() == at(from_ + s) + (si ? beats * beat : 0u) &&
               Ch::destination() == at(to_ + d) + (di ? beats * beat : 0u);
    }
    template <typename Ch>
    static uint32_t shapes() {
        uint32_t wrong = 0;
        uint32_t salt = 0;
        for (const DmaWidth w : {DmaWidth::byte, DmaWidth::half, DmaWidth::word}) {
            for (const uint8_t sb : {uint8_t{1}, uint8_t{3}, uint8_t{4}, uint8_t{16}, uint8_t{64}}) {
                for (const uint8_t db : {uint8_t{1}, uint8_t{4}, uint8_t{5}, uint8_t{64}}) {
                    const uint8_t ports = static_cast<uint8_t>(salt % 4u);
                    ++salt;
                    wrong += shape<Ch>(w, sb, db, ports & 1u, ports >> 1, true, true, salt) ? 0u : 1u;
                }
            }
            wrong += shape<Ch>(w, 4, 4, 0, 1, false, true, salt) ? 0u : 1u;
            wrong += shape<Ch>(w, 4, 4, 0, 1, true, false, salt) ? 0u : 1u;
        }
        return wrong;
    }
    static void tc_shapes() {
        fresh();
        bench().equals("of 66 shapes on a channel with a 32-byte FIFO, wrong", shapes<Channel<1, 5>>(), 0u);
        bench().equals("of 66 on one with 8 bytes, wrong", shapes<Channel<2, 1>>(), 0u);
        // The longest block, between two cells.
        using Ch = Channel<1, 5>;
        static uint32_t cell_in = 0;
        static uint32_t cell_out = 0;
        cell_in = 0xC3A5'5A3Cu;
        cell_out = 0;
        const bool loaded = Ch::load(Block{.source = at(&cell_in),
                                           .destination = at(&cell_out),
                                           .bytes = 65535,
                                           .source_increment = false,
                                           .destination_increment = false,
                                           .source_burst = 16,
                                           .destination_burst = 16});
        Ch::enable();
        const bool all = loaded && ended<Ch>(65535);
        bench().verdict("a block of 65535 bytes runs to its end",
                        all && Ch::flags() == (DmaFlag::complete | DmaFlag::half) &&
                            *reinterpret_cast<volatile uint8_t*>(&cell_out) == *reinterpret_cast<uint8_t*>(&cell_in));
        fresh();
    }

    // =============================================================================
    // d - the copy engine
    // =============================================================================

    template <typename E, typename T>
    static bool copy_case(uint32_t so, uint32_t dof, uint32_t count, bool fill, uint32_t salt) {
        const uint32_t s = so * sizeof(T);
        const uint32_t d = 64u + dof * sizeof(T);
        prepare(salt);
        T* dst = reinterpret_cast<T*>(to_ + d);
        const T* src = reinterpret_cast<const T*>(from_ + s);
        const uint32_t faults = E::faults();
        if (!(fill ? E::fill(dst, src, count) : E::copy(dst, src, count)) || !copy_done<E>(count)) {
            return false;
        }
        if (!fill) {
            return copied(s, d, count * sizeof(T)) && E::faults() == faults;
        }
        for (uint32_t i = 0; i < count; ++i) {
            if (dst[i] != src[0]) {
                return false;
            }
        }
        const uint32_t end = d + count * static_cast<uint32_t>(sizeof(T));
        return blank_between(0, d) && blank_between(end, end + 64u) && E::faults() == faults;
    }
    template <typename E>
    static uint32_t copies() {
        uint32_t wrong = 0;
        uint32_t salt = 0;
        // Past the first 1-Kbyte boundary of both sides, a prime number of
        // beats, at every pair of offsets inside a word and more.
        for (uint32_t so = 0; so < 5u; ++so) {
            for (uint32_t dof = 0; dof < 5u; ++dof) {
                for (const bool fill : {false, true}) {
                    ++salt;
                    wrong += copy_case<E, uint8_t>(so, dof, 1031u, fill, salt) ? 0u : 1u;
                    wrong += copy_case<E, uint16_t>(so, dof, 521u, fill, salt) ? 0u : 1u;
                    wrong += copy_case<E, uint32_t>(so, dof, 263u, fill, salt) ? 0u : 1u;
                }
            }
        }
        for (uint32_t count = 1; count <= 40u; ++count) {   // shorter than a burst, and around it
            wrong += copy_case<E, uint8_t>(count % 7u, count % 5u, count, false, count) ? 0u : 1u;
            wrong += copy_case<E, uint16_t>(count % 7u, count % 5u, count, false, count) ? 0u : 1u;
            wrong += copy_case<E, uint32_t>(count % 7u, count % 5u, count, false, count) ? 0u : 1u;
        }
        return wrong;
    }
    static void td_copies() {
        fresh();
        Big::arm();
        Small::arm(C::DmaPriority::high);
        bench().equals("of 270 copies and fills in bursts of 16 bytes, wrong", copies<Big>(), 0u);
        bench().equals("of 270 in bursts of 4, wrong", copies<Small>(), 0u);
        bench().verdict("arm()'s level stands after them",
                        Ccr::prio.in(Channel<1, 4>::control()) == static_cast<uint32_t>(Level::low_weight_low) &&
                            Ccr::prio.in(Channel<2, 2>::control()) == static_cast<uint32_t>(Level::high));
        uint8_t* const far = Desk::far();
        if (far == nullptr) {
            bench().skip("no memory on another slave of the bus matrix");
        } else {
            bool there = true;
            bool back = true;
            for (uint32_t k = 0; k < 4u; ++k) {
                prepare(100u + k);
                const uint32_t bytes = Desk::far_bytes < room ? Desk::far_bytes : room;
                there = there && Big::copy(reinterpret_cast<uint32_t*>(far), reinterpret_cast<uint32_t*>(from_), bytes / 4u) &&
                        copy_done<Big>(bytes / 4u);
                for (uint32_t i = 0; i < bytes; ++i) {
                    there = there && far[i] == from_[i];
                }
                back = back && Big::copy(reinterpret_cast<uint32_t*>(to_), reinterpret_cast<uint32_t*>(far), bytes / 4u) &&
                       copy_done<Big>(bytes / 4u) && copied(0, 0, bytes);
            }
            bench().verdict("to another slave of the bus matrix and back, byte for byte", there && back);
        }
        fresh();
    }

    // =============================================================================
    // e - what is refused, and that a refusal writes nothing
    // =============================================================================

    struct File {
        uint32_t r[9];
        bool operator==(const File&) const = default;
    };
    template <typename Ch>
    static File file() {
        auto& r = Ch::regs();
        return {{r.CCR, r.CSR, r.CTR1, r.CTR2, r.CBR1, r.CSAR, r.CDAR, r.CLBAR, r.CLLR}};
    }
    /// `refused` answers whether the verb said no: the channel's registers
    /// must read as before it.
    template <typename Ch, typename F>
    static uint32_t untouched(F refused) {
        const File before = file<Ch>();
        const bool no = refused();
        return no && file<Ch>() == before ? 0u : 1u;
    }

    template <typename E, typename T>
    static uint32_t run_refusals() {
        // What no run may be: absent, empty, off its beat, past 65535 bytes.
        T* const good = reinterpret_cast<T*>(to_);
        const size_t too_many = 65536u / sizeof(T);
        uint32_t wrong = 0;
        const auto refuse = [&wrong](std::span<T> run) {
            wrong += untouched<Channel<E::controller, E::channel>>([run] { return !E::start(run); });
        };
        refuse(std::span<T>(static_cast<T*>(nullptr), size_t{4}));
        refuse(std::span<T>(good, size_t{0}));
        refuse(std::span<T>(good, too_many));
        if constexpr (sizeof(T) > 1u) {
            refuse(std::span<T>(reinterpret_cast<T*>(to_ + 1), size_t{4}));
        }
        return wrong;
    }

    static void te_refusals() {
        fresh();
        prepare(3);
        using Ch = Channel<1, 5>;
        const Block good{.source = at(from_), .destination = at(to_), .bytes = 64, .source_width = DmaWidth::word,
                         .destination_width = DmaWidth::word, .source_burst = 2, .destination_burst = 2,
                         .priority = Level::low_weight_mid};
        bool first = Ch::load(good) && !Ch::enabled();
        uint32_t wrong = 0;
        const auto no_load = [&wrong, &good](auto&& change) {
            Block b = good;
            change(b);
            wrong += untouched<Ch>([&b] { return !Ch::load(b); });
        };
        no_load([](Block& b) { b.bytes = 0; });
        no_load([](Block& b) { b.bytes = 65536; });
        no_load([](Block& b) { b.bytes = 62; });
        no_load([](Block& b) { b.source += 2u; });
        no_load([](Block& b) { b.destination += 1u; });
        no_load([](Block& b) { b.destination_width = DmaWidth::half; });
        no_load([](Block& b) { b.source_burst = 0; });
        no_load([](Block& b) { b.source_burst = 65; });
        no_load([](Block& b) { b.destination_burst = 0; });
        no_load([](Block& b) { b.destination_burst = 65; });
        no_load([](Block& b) { b.source_port = 2; });
        no_load([](Block& b) { b.destination_port = 2; });
        bench().equals("of twelve blocks load() must refuse, taken or having touched a register", wrong, 0u);
        Ch::enable();
        first = first && ended<Ch>(16) && copied(0, 0, 64);
        bench().verdict("the block loaded before them runs as it was", first);

        Big::arm();
        auto* const w = reinterpret_cast<uint32_t*>(to_);
        const auto* const r = reinterpret_cast<const uint32_t*>(from_);
        using BigCh = Channel<1, 4>;
        wrong = 0;
        wrong += untouched<BigCh>([&] { return !Big::copy(w, static_cast<const uint32_t*>(nullptr), 4u); });
        wrong += untouched<BigCh>([&] { return !Big::copy(static_cast<uint32_t*>(nullptr), r, 4u); });
        wrong += untouched<BigCh>([&] { return !Big::copy(w, r, 0u); });
        wrong += untouched<BigCh>([&] { return !Big::copy(w, r, 16384u); });
        wrong += untouched<BigCh>([&] { return !Big::copy(to_, from_, 65536u); });
        wrong += untouched<BigCh>([&] { return !Big::copy(w, reinterpret_cast<const uint32_t*>(from_ + 2), 4u); });
        wrong += untouched<BigCh>([&] { return !Big::copy(reinterpret_cast<uint32_t*>(to_ + 1), r, 4u); });
        wrong += untouched<BigCh>([&] { return !Big::fill(reinterpret_cast<uint16_t*>(to_ + 1), reinterpret_cast<const uint16_t*>(from_), 4u); });
        bench().equals("of eight copies and fills to refuse, taken or having touched a register", wrong, 0u);

        // A run in flight: a transmit block whose request never comes stands
        // where it is for as long as it is looked at.
        Tx::arm(Loop::out(), Loop::out_request);
        Rx::arm(Loop::in(), Loop::in_request);
        wrong = run_refusals<Rx, uint8_t>();
        const auto refuse_tx = [&wrong](const uint8_t* p, size_t n) {
            wrong += untouched<TxChannel>([p, n] { return !Tx::start(std::span<const uint8_t>(p, n)); }) + (Tx::busy() ? 1u : 0u);
        };
        refuse_tx(nullptr, 4);
        refuse_tx(from_, 0);
        refuse_tx(from_, 65536);
        bench().equals("of six runs to refuse on the transmit and receive engines, taken, having touched a register or "
                       "left the engine claimed",
                       wrong, 0u);
        // An engine this suite binds no ring to, in any letter.
        using Ringless = GpdmaV1RxEngine<C, 2, 6>;
        Ringless::arm(Loop::in(), Loop::in_request);
        wrong = untouched<Channel<2, 6>>([] { return !Ringless::start(); });
        bench().equals("a ring started where none is bound, or a register touched", wrong, 0u);
        const std::span<const uint8_t> sixteen(from_, 16);
        const bool started = Tx::start(sixteen) && Rx::start(std::span<uint8_t>(to_, 16));
        wrong = untouched<TxChannel>([&] { return !Tx::start(sixteen); }) +
                untouched<TxChannel>([&] { return !Tx::start_fixed(from_, 4); }) +
                untouched<TxChannel>([&] { return !Tx::claim(); }) +
                untouched<RxChannel>([] { return !Rx::start(std::span<uint8_t>(to_ + 64, 16)); }) +
                untouched<RxChannel>([] { return !Rx::start_discard(to_ + 64, 4); }) +
                untouched<TxChannel>([] {
                    return !TxChannel::load(Block{.source = at(from_), .destination = at(to_), .bytes = 4});
                });
        bench().verdict("two blocks in flight whose requests never come", started && Tx::busy() && !Rx::idle());
        bench().equals("of six starts over them, taken or having touched a register", wrong, 0u);
        Tx::stop();
        Rx::stop();

        Play::arm(Loop::out(), Loop::out_request);
        wrong = untouched<PlayChannel>([] { return !Play::start(std::span<const uint8_t>()); }) +
                untouched<PlayChannel>([] { return !Play::start(std::span<const uint8_t>(from_, 65536u)); });
        bench().equals("of two tables to refuse, taken or having touched a register", wrong, 0u);
        bench().verdict("and nothing was played", !Play::running() && Play::length() == 0u);
        Play::stop();
        fresh();
    }

    // =============================================================================
    // f - the errors
    // =============================================================================

    static constexpr uint32_t error_enables = DmaFlag::error;

    /// The registers of channel 5 written by hand and enabled with the three
    /// errors' interrupts on: whether it ended with `flag` alone, disabled and
    /// idle, its line and MISR bit up, and copied after a reset.
    static bool fails_with(uint32_t flag, uint32_t tr1, uint32_t bytes, uint32_t source, uint32_t destination,
                           uint32_t lbar = 0, uint32_t llr = 0) {
        using Ch = Channel<1, 5>;
        (void)Ch::reset();
        silence_line<1, 5>();
        auto& r = Ch::regs();
        r.CTR1 = tr1;
        r.CTR2 = Ctr2::swreq.mask;
        r.CBR1 = bytes;
        r.CSAR = source;
        r.CDAR = destination;
        r.CLBAR = lbar;
        r.CLLR = llr;
        r.CCR = error_enables | Ccr::en;
        const bool stopped = ended<Ch>(64);
        pause(Tools::us(1));
        const uint32_t sr = Ch::status();
        const bool told = GpdmaV1<C, 1>::pending() == 1u << 5 && Desk::pending(Ch::irq());
        const bool reset = Ch::reset();
        const bool cleared = Ch::flags() == 0u;
        Desk::clear_pending(Ch::irq());
        r.CLLR = 0;
        prepare(9);
        const bool good = Ch::load(Block{.source = at(from_), .destination = at(to_), .bytes = 64});
        Ch::enable();
        const bool again = ended<Ch>(64) && copied(0, 0, 64);
        const bool ok = stopped && (sr & DmaFlag::error) == flag && (sr & DmaFlag::idle) != 0u && told && reset &&
                        cleared && good && again;
        if (!ok) {
            say("status ", hex(sr), ", expected error ", hex(flag));
        }
        return ok;
    }

    static void tf_errors() {
        fresh();
        prepare(1);
        constexpr uint32_t words = Ctr1::sdw_log2.of(2) | Ctr1::sinc.mask | Ctr1::ddw_log2.of(2) | Ctr1::dinc.mask | Ctr1::dap.mask;
        const uint32_t s = at(from_);
        const uint32_t d = at(to_);
        const uint32_t bad = at(Desk::nowhere());
        const uint32_t data = DmaFlag::data_error;
        const uint32_t setting = DmaFlag::setting_error;
        bench().verdict("a source no master reaches: a data error", fails_with(data, words, 16, bad, d));
        bench().verdict("a destination no master reaches: a data error", fails_with(data, words, 16, s, bad));
        bench().verdict("a list no master reaches: a link error",
                        fails_with(DmaFlag::link_error, words, 16, s, d, bad & Regs::Clbar::lba.mask,
                                   Cllr::usa.mask | (bad & Cllr::la.mask)));
        // 16.4.17's list, the first dimension's part of it.
        bench().verdict("no bytes and no list that brings some: a setting error", fails_with(setting, words, 0, s, d));
        bench().verdict("6 bytes at word beats: a setting error", fails_with(setting, words, 6, s, d));
        bench().verdict("a source off its beat: a setting error", fails_with(setting, words, 16, s + 2u, d));
        bench().verdict("a destination off its beat: a setting error", fails_with(setting, words, 16, s, d + 2u));
        bench().verdict("a double-word source: a setting error",
                        fails_with(setting, words | Ctr1::sdw_log2.mask, 16, s, d));
        bench().verdict("a double-word destination: a setting error",
                        fails_with(setting, words | Ctr1::ddw_log2.mask, 16, s, d));
        bench().verdict("6 bytes packed into words: a setting error",
                        fails_with(setting, (words & ~Ctr1::sdw_log2.mask) | Ctr1::pam.of(2), 6, s, d));

        // The engines: each counts the block, gives the channel back, and
        // runs the next one.
        auto* const lost = reinterpret_cast<uint8_t*>(Desk::nowhere());
        Big::arm(Level::low_weight_mid);
        const uint32_t level = Channel<1, 4>::control();
        const uint32_t f0 = Big::faults();
        prepare(12);
        bool ok = Big::copy(to_, static_cast<const uint8_t*>(lost), 16u) && copy_done<Big>(16) && Big::faults() == f0 + 1u;
        ok = ok && !Big::busy() && Big::faults() == f0 + 1u;
        ok = ok && Big::copy(to_, from_, 64u) && copy_done<Big>(64) && copied(0, 0, 64);
        bench().verdict("the copy engine: busy() counts it once, and the next copy is exact", ok);
        blank_all();
        ok = Big::copy(lost, from_, 16u) && ended<Channel<1, 4>>(16);
        ok = ok && Big::copy(to_, from_, 64u) && Big::faults() == f0 + 2u && copy_done<Big>(64) && copied(0, 0, 64) &&
             Big::faults() == f0 + 2u;
        bench().verdict("nobody asked: the next copy counts it, and is exact", ok);
        bench().verdict("the level stands through both", Channel<1, 4>::control() == level);

        Loop::begin(true, true);
        Tx::arm(Loop::out(), Loop::out_request);
        Rx::arm(Loop::in(), Loop::in_request);
        const uint32_t t0 = Tx::faults();
        const uint32_t r0 = Rx::faults();
        ok = Tx::start(std::span<const uint8_t>(lost, 4)) &&
             wait([] { return out_.errors != 0u; }, 8u * Loop::frame + long_enough(4));
        bench().verdict("the transmit engine: one interrupt, the error, counted and free",
                        ok && out_.entries == 1u && out_.ends == 0u && Tx::faults() == t0 + 1u && !Tx::busy() &&
                            Tx::complete() == 0u);
        ok = Rx::start(std::span<uint8_t>(lost, 4)) && Tx::start(std::span<const uint8_t>(from_, 1)) &&
             wait([] { return in_.errors != 0u; }, 8u * Loop::frame + long_enough(4));
        bench().verdict("the receive engine: the same", ok && in_.entries == 1u && in_.ends == 0u &&
                                                             Rx::faults() == r0 + 1u && Rx::idle() && Rx::capacity() == 0u);
        bench().verdict("and both carry the next block", carry(32, 21));
        Tx::clear_faults();
        Rx::clear_faults();
        bench().verdict("clear_faults()", Tx::faults() == 0u && Rx::faults() == 0u);
        Tx::stop();
        Rx::stop();

        Loop::begin(true, false);
        Play::arm(Loop::out(), Loop::out_request);
        const uint32_t p0 = Play::faults();
        ok = Play::start(std::span<const uint8_t>(lost, 8)) &&
             wait([] { return played_.errors != 0u; }, 8u * Loop::frame + long_enough(8));
        bench().verdict("the player: stopped, counted", ok && !Play::running() && Play::faults() == p0 + 1u &&
                                                             played_.entries == 1u);
        Play::clear_faults();
        bench().verdict("and its count cleared", Play::faults() == 0u);
        Play::stop();
        Loop::end();
        fresh();
    }

    // =============================================================================
    // g - the transmit engine
    // =============================================================================

    /// `n` bytes out of the transmit engine and back into the receive one,
    /// through the peripheral, which is running with both requests on.
    static bool carry(uint16_t n, uint32_t salt) {
        prepare(salt);
        const uint32_t ends = out_.ends;
        const uint32_t moved = out_.moved;
        if (!Rx::start(std::span<uint8_t>(to_ + 64, n)) || !Tx::start(std::span<const uint8_t>(from_ + salt % 4u, n))) {
            return false;
        }
        const bool came = wait([] { return Rx::idle(); }, (n + 8u) * Loop::frame + long_enough(n)) &&
                          wait([ends] { return out_.ends != ends; }, long_enough(1));
        return came && copied(salt % 4u, 64, n) && out_.ends == ends + 1u && out_.moved == moved + n && !Loop::overrun();
    }

    static void tg_transmit() {
        fresh();
        Loop::begin(true, true);
        Tx::arm(Loop::out(), Loop::out_request);
        Rx::arm(Loop::in(), Loop::in_request);
        uint32_t wrong = 0;
        const uint16_t lengths[]{1, 2, 3, 4, 5, 16, 33, 200};
        for (const uint16_t n : lengths) {
            wrong += carry(n, n) ? 0u : 1u;
        }
        bench().equals("of eight blocks of 1 to 200 bytes, wrong", wrong, 0u);
        bench().equals("interrupts of the transmit channel for them", out_.entries, 8u);
        bench().verdict("no half event is taken and no error", out_.halves == 0u && out_.errors == 0u);

        // The time a block takes is the wire's: byte k goes into the data
        // register as byte k - 1 leaves it, so the last of n goes in n - 2
        // frames after the first left, which the peripheral may hold back
        // `lead` frames; and the channel ends with it.
        constexpr uint16_t n = 100;
        prepare(5);
        (void)Rx::start(std::span<uint8_t>(to_, n));
        const uint32_t before = Desk::cycles();
        const bool ok = Tx::start(std::span<const uint8_t>(from_, n));
        const uint32_t after = Desk::cycles();
        uint32_t running = after;
        uint32_t over = after;
        while (TxChannel::enabled() && over - after < 2u * n * Loop::frame) {
            running = over;
            Desk::idle();
            over = Desk::cycles();
        }
        over = Desk::cycles();
        const uint32_t least = (n - 2u) * Loop::frame;
        const uint32_t most = (n - 1u + Loop::lead) * Loop::frame;
        say("a block of ", n, " bytes ended between ", running - after, " and ", over - before, " cycles from its start; ",
            least, " to ", most, " is the wire's");
        bench().verdict("a block takes the time of its frames, no beat waiting for another",
                        ok && over - before >= least && running - after <= most);
        (void)wait([] { return Rx::idle() && !Tx::busy(); }, 8u * Loop::frame + long_enough(4));

        // One cell, sent again and again.
        prepare(6);
        const bool fixed = Rx::start(std::span<uint8_t>(to_, 40)) && Tx::start_fixed(from_, 40) &&
                           Tx::in_flight() <= 40u && wait([] { return Rx::idle(); }, 60u * Loop::frame + long_enough(40));
        bool same = fixed;
        for (uint32_t i = 0; i < 40u; ++i) {
            same = same && to_[i] == from_[0];
        }
        bench().verdict("start_fixed(): forty times the one cell", same && blank_between(40, 100));
        (void)wait([] { return !Tx::busy(); }, long_enough(4));
        bench().verdict("and an incrementing block after it", carry(20, 7));

        // The two halves of a start, and the count of one end.
        bool halves = Tx::claim() && Tx::busy() && !Tx::claim() && Tx::in_flight() == 0u;
        Tx::unclaim();
        halves = halves && !Tx::busy();
        prepare(8);
        halves = halves && Rx::start(std::span<uint8_t>(to_, 9)) && Tx::claim() &&
                 Tx::launch(std::span<const uint8_t>(from_, 9)) &&
                 wait([] { return Rx::idle() && !Tx::busy(); }, 20u * Loop::frame + long_enough(9)) && copied(0, 0, 9);
        Tx::mark_busy();
        halves = halves && Tx::busy() && !Tx::launch(std::span<const uint8_t>(from_, 0)) && !Tx::busy();
        bench().verdict("claim(), unclaim(), launch() and mark_busy()", halves);
        bench().verdict("complete() with no block in flight gives back nothing", Tx::complete() == 0u);
        Tx::stop();
        Rx::stop();

        // An owner with another proof of the end arms the errors alone, or
        // nothing.
        for (const Irq irq : {Irq::error_only, Irq::none}) {
            Loop::begin(true, true);
            bind();
            Tx::arm(Loop::out(), Loop::out_request, Level::high, irq);
            Rx::arm(Loop::in(), Loop::in_request);
            prepare(irq == Irq::none ? 31u : 30u);
            const bool went = Rx::start(std::span<uint8_t>(to_, 12)) && Tx::start(std::span<const uint8_t>(from_, 12)) &&
                              wait([] { return Rx::idle(); }, 24u * Loop::frame + long_enough(12)) && copied(0, 0, 12);
            const uint32_t enables = irq == Irq::none ? 0u : error_enables;
            bench().verdict(irq == Irq::none ? "armed with none: no interrupt" : "armed with the errors alone: no interrupt",
                            " and the block is the owner's to end",
                            went && out_.entries == 0u && Tx::busy() && Tx::in_flight() == 12u && Tx::complete() == 12u &&
                                !Tx::busy() && (TxChannel::control() & DmaFlag::all) == enables &&
                                Ccr::prio.in(TxChannel::control()) == 3u);
            // Its proof may be the end's flag: the next start takes the last
            // one's down. Twelve bytes last ten frames at least.
            const bool stood = (TxChannel::flags() & DmaFlag::complete) != 0u;
            const bool next = Rx::start(std::span<uint8_t>(to_, 12)) && Tx::start(std::span<const uint8_t>(from_, 12));
            const bool stands = (TxChannel::flags() & DmaFlag::complete) != 0u;
            bench().verdict("the end's flag stands for it, and the next start clears it",
                            stood && next && !stands &&
                                wait([] { return Rx::idle(); }, 24u * Loop::frame + long_enough(12)));
            Tx::stop();
            Rx::stop();
        }
        Loop::end();

        // An engine armed over a channel its last owner left with a list, a
        // level and events of its own, and its line open: the binding is the
        // engine's whole, and armed for no interrupt it closes the line.
        fresh();
        const auto used = [](auto& r) {
            r.CTR2 = Ctr2::dreq | Ctr2::reqsel.of(0x2Bu);
            r.CLLR = Regs::CllrTwo::ull | Regs::CllrTwo::usa | 0x40u;
            r.CCR = Ccr::tcie | Ccr::htie | Ccr::prio.of(1u);
        };
        used(TxChannel::regs());
        C::Interrupts::enable(TxChannel::irq());
        Tx::arm(Loop::out(), Loop::out_request, Level::high, Irq::none);
        bool bound = TxChannel::regs().CLLR == 0u && TxChannel::control() == Ccr::prio.of(3u) &&
                     TxChannel::regs().CTR2 == (Ctr2::dreq | Ctr2::reqsel.of(Loop::out_request));
        const bool transmit = line_closed<TxChannel>();
        C::Interrupts::enable(PlayChannel::irq());
        Play::arm(Loop::out(), Loop::out_request, Level::high, Irq::none);
        const bool play = line_closed<PlayChannel>();
        // The copy engine's channel has a block on its way too, or over.
        bound = bound && Channel<1, 5>::load(Block{.source = at(from_), .destination = at(to_), .bytes = 3072});
        Channel<1, 5>::enable();
        bound = bound && wait([] { return Channel<1, 5>::remaining_bytes() != 3072u; }, long_enough(1));
        GpdmaV1CopyEngine<C, 1, 5>::arm(Level::low_weight_high);
        bound = bound && !Channel<1, 5>::enabled() && Channel<1, 5>::flags() == 0u;
        used(Channel<1, 5>::regs());
        C::Interrupts::enable(Channel<1, 5>::irq());
        GpdmaV1CopyEngine<C, 1, 5>::arm(Level::low_weight_high);
        bound = bound && Channel<1, 5>::regs().CLLR == 0u && Channel<1, 5>::control() == Ccr::prio.of(2u) &&
                Channel<1, 5>::regs().CTR2 == uint32_t{Ctr2::swreq};
        const bool copy = line_closed<Channel<1, 5>>();
        bench().verdict("a transmit and a copy engine armed over another owner's words write their own", bound);
        bench().verdict("a transmit engine, a player armed with none and a copy engine close their channel's line",
                        transmit && play && copy);
        fresh();
    }

    // =============================================================================
    // h - the receive engine: a run
    // =============================================================================

    /// Two bytes stored into a block before its start and two others once it has
    /// ended, with inline code alone in between, which a compiler looks
    /// through: nothing here tells it that somebody read the first ones, for
    /// that is the start's to do. True when they are what landed.
    [[gnu::noinline]] static bool stored_then_started() {
        bool ok = Rx::start(std::span<uint8_t>(to_, 2));
        from_[0] = 0x3C;
        from_[1] = 0xC3;
        ok &= Tx::start(std::span<const uint8_t>(from_, 2));
        for (uint32_t left = 12u * Loop::frame + long_enough(2); (!Rx::idle() || Tx::busy()) && left != 0u; --left) {
        }
        from_[0] = 0;
        from_[1] = 0;
        std::atomic_signal_fence(std::memory_order_seq_cst);
        return ok && to_[0] == 0x3Cu && to_[1] == 0xC3u;
    }

    static void th_receive() {
        fresh();
        Loop::begin(true, true);
        Tx::arm(Loop::out(), Loop::out_request);
        Rx::arm(Loop::in(), Loop::in_request);
        prepare(40);
        constexpr uint16_t n = 60;
        bool ok = Rx::idle() && Rx::start(std::span<uint8_t>(to_ + 64, n)) && !Rx::idle() && Rx::capacity() == n &&
                  Rx::taken() == 0u && Rx::take() == 0u && !Rx::full() && Rx::source_left() == n;
        bench().verdict("a run waits for its first byte", ok);
        ok = Tx::start(std::span<const uint8_t>(from_, n));
        // What take() counts is in memory at that moment, and stays counted.
        uint32_t seen = 0;
        uint32_t early = 0;
        uint32_t turns = 0;
        (void)wait(
            [&] {
                const uint16_t fresh_ones = Rx::take();
                for (uint32_t i = 0; i < fresh_ones; ++i) {
                    early += to_[64u + seen + i] == from_[seen + i] ? 0u : 1u;
                }
                seen += fresh_ones;
                turns += fresh_ones != 0u ? 1u : 0u;
                early += Rx::taken() == seen ? 0u : 1u;
                return Rx::full();
            },
            (n + 8u) * Loop::frame + long_enough(n));
        bench().equals("bytes take() counted before they were in memory, or lost count of", early, 0u);
        bench().verdict("they add up to the run, in more than one look", ok && seen == n && turns > 1u && Rx::take() == 0u);
        (void)wait([] { return Rx::idle() && in_.ends != 0u; }, long_enough(4));
        bench().verdict("one interrupt, at the end; nothing around the run touched",
                        in_.entries == 1u && in_.ends == 1u && in_.halves == 0u && copied(0, 64, n) &&
                            Rx::source_left() == 0u && !Loop::overrun());
        (void)wait([] { return !Tx::busy(); }, long_enough(4));

        prepare(41);
        ok = Rx::start_discard(to_ + 64, 30) && Tx::start(std::span<const uint8_t>(from_, 30)) &&
             wait([] { return Rx::idle() && !Tx::busy(); }, 40u * Loop::frame + long_enough(30));
        bench().verdict("start_discard(): thirty bytes into one cell, none for take()",
                        ok && copied(29, 64, 1) && Rx::capacity() == 0u && Rx::take() == 0u && !Rx::full());
        bench().verdict("what the program stored before a start is what goes out, whatever it stores there after the end",
                        stored_then_started());
        bench().verdict("and two runs after it, each counted from its own first element",
                        carry(25, 42) && Rx::take() == 25u && carry(40, 46) && Rx::take() == 40u && Rx::full());
        Rx::arm(Loop::in(), Loop::in_request);
        bench().verdict("armed again, the run before it is forgotten",
                        Rx::idle() && Rx::capacity() == 0u && Rx::taken() == 0u && Rx::take() == 0u && !Rx::full());

        // Given up in the middle.
        prepare(43);
        const uint32_t f0 = Rx::faults();
        ok = Rx::start(std::span<uint8_t>(to_, 100)) && Tx::start(std::span<const uint8_t>(from_, 10)) &&
             wait([] { return RxChannel::destination() == at(to_ + 10); }, 20u * Loop::frame + long_enough(10));
        const bool gave_up = Rx::abandon();
        bench().verdict("abandon() in the middle: counted, stopped, what had come is in place",
                        ok && gave_up && Rx::faults() == f0 + 1u && Rx::idle() && Rx::capacity() == 0u && copied(0, 0, 10));
        (void)wait([] { return !Tx::busy(); }, long_enough(4));
        bench().verdict("and a run after it", carry(25, 44));
        Tx::stop();
        Rx::stop();
        bench().verdict("stop() counts nothing", Rx::faults() == f0 + 1u);

        bind();
        Rx::arm(Loop::in(), Loop::in_request, Level::low_weight_mid, Irq::error_only);
        Loop::begin(true, true);
        Tx::arm(Loop::out(), Loop::out_request);
        bench().verdict("armed with the errors alone: the run lands and nothing interrupts",
                        carry(10, 45) && in_.entries == 0u && Ccr::prio.in(RxChannel::control()) == 1u);
        ok = (RxChannel::flags() & DmaFlag::complete) != 0u && Rx::start(std::span<uint8_t>(to_, 10));
        bench().verdict("the end's flag stands for the owner, and the next start clears it",
                        ok && (RxChannel::flags() & DmaFlag::complete) == 0u);
        Tx::stop();
        Rx::stop();
        Loop::end();
        fresh();
    }

    // =============================================================================
    // i - the receive engine: a ring
    // =============================================================================

    static constexpr uint16_t ring_length = 64;
    alignas(4) static inline uint8_t ring_[ring_length + 8];
    static inline volatile uint32_t half_at_[32];

    /// The ring's handler: count_marks() in place of complete(), and the
    /// moment of each mark.
    static void ring_isr() {
        const uint8_t f = Rx::service();
        const uint32_t k = in_.halves + in_.ends;
        if (k < 32u) {
            half_at_[k] = Desk::cycles();
        }
        in_.entries = in_.entries + 1u;
        in_.halves = in_.halves + ((f & Rx::flag_half) != 0u ? 1u : 0u);
        in_.ends = in_.ends + ((f & Rx::flag_complete) != 0u ? 1u : 0u);
        in_.errors = in_.errors + ((f & Rx::flag_error) != 0u ? 1u : 0u);
        Rx::count_marks(f);
    }

    /// Whether the ring holds the last ring_length bytes of a stream of
    /// `total` from from_, each in its place, and nothing after it is touched.
    static bool ring_holds(uint32_t total) {
        for (uint32_t i = total < ring_length ? 0u : total - ring_length; i < total; ++i) {
            if (ring_[i % ring_length] != from_[i]) {
                return false;
            }
        }
        for (uint32_t i = ring_length; i < sizeof(ring_); ++i) {
            if (ring_[i] != blank) {
                return false;
            }
        }
        return true;
    }

    static void ti_ring() {
        fresh();
        rx_body_ = &ring_isr;
        Loop::begin(true, true);
        Tx::arm(Loop::out(), Loop::out_request);
        // The first ring_length elements of ring_: the rest is the guard.
        auto& storage = *reinterpret_cast<uint8_t(*)[ring_length]>(ring_);
        for (uint8_t& b : ring_) {
            b = blank;
        }
        Rx::arm(Loop::in(), Loop::in_request, storage);
        prepare(50);
        constexpr uint32_t laps = 7;
        constexpr uint16_t total = laps * ring_length + 20u;
        bool ok = Rx::idle() && Rx::start() && !Rx::idle() && Rx::laps() == 0u && Rx::remaining() == ring_length;
        bench().verdict("the ring runs, at its first element", ok);
        const uint32_t t0 = Desk::cycles();
        ok = Tx::start(std::span<const uint8_t>(from_, total));
        // Looked at while it runs: laps() and remaining() may name a lap the
        // handler has not counted yet, never a place outside the ring.
        uint32_t outside = 0;
        uint32_t back = 0;
        uint32_t before = 0;
        (void)wait(
            [&] {
                const uint32_t lap = Rx::laps();
                const uint32_t left = Rx::remaining();
                outside += left > ring_length ? 1u : 0u;
                back += lap < before ? 1u : 0u;
                before = lap;
                return !Tx::busy();
            },
            (total + 8u) * Loop::frame + long_enough(total));
        (void)wait([] { return Rx::remaining() == ring_length - 20u; }, 4u * Loop::frame + long_enough(4));
        bench().verdict("seven laps and twenty bytes go round with nobody re-arming it",
                        ok && Rx::laps() == laps && Rx::remaining() == ring_length - 20u && !Rx::idle() &&
                            ring_holds(total) && !Loop::overrun());
        bench().equals("times remaining() named a place outside the ring, or laps() went back", outside + back, 0u);
        bench().verdict("two marks a lap, the half and the end, each an interrupt of its own",
                        in_.entries == 2u * laps && in_.halves == laps && in_.ends == laps && in_.errors == 0u);
        // Mark k is raised when byte (k + 1) * 32 has landed. A receiver may
        // take a byte in its frame's last bit, before the frame is over, so
        // that byte needs all the frames before its own at least.
        uint32_t early = 0;
        for (uint32_t k = 0; k < 2u * laps; ++k) {
            early += half_at_[k] - t0 < ((k + 1u) * (ring_length / 2u) - 1u) * Loop::frame ? 1u : 0u;
        }
        bench().equals("marks that came before the bytes they stand for were off the wire", early, 0u);

        // A run on the same binding, and the ring again.
        prepare(51);
        Rx::stop();
        rx_body_ = &serve<Rx, in_>;
        in_.clear();
        (void)wait([] { return !Tx::busy(); }, long_enough(4));
        // The channel is idle before its handler has entered: the entry is
        // waited for, and one too many has the frames that follow to come in.
        ok = carry(16, 52) && wait([] { return in_.entries != 0u; }, long_enough(1));
        pause(2u * Loop::frame);
        bench().verdict("stop(), and a run on the ring's binding: one interrupt", ok && in_.entries == 1u && in_.halves == 0u);
        rx_body_ = &ring_isr;
        in_.clear();
        for (uint8_t& b : ring_) {
            b = blank;
        }
        prepare(53);
        ok = Rx::start() && Rx::laps() == 0u && Rx::remaining() == ring_length && Rx::capacity() == 0u &&
             Tx::start(std::span<const uint8_t>(from_, ring_length + 5u)) &&
             wait([] { return in_.ends == 1u && Rx::laps() == 1u && Rx::remaining() == ring_length - 5u; },
                  (ring_length + 13u) * Loop::frame + long_enough(ring_length));
        bench().verdict("and the ring again, from its first element, the laps from zero",
                        ok && ring_holds(ring_length + 5u) && in_.halves == 1u && in_.ends == 1u);
        // Started again while it runs: from the first element once more.
        (void)wait([] { return !Tx::busy(); }, long_enough(4));
        ok = Rx::start() && Rx::laps() == 0u && Rx::remaining() == ring_length;
        bench().verdict("started over a running one", ok && !Rx::idle());
        const uint16_t lap = Rx::complete();
        bench().verdict("complete() counts a lap and gives its length", lap == ring_length && Rx::laps() == 1u);
        Rx::count_marks(Rx::flag_half);
        const uint32_t after_half = Rx::laps();
        Rx::count_marks(Rx::flag_complete);
        const uint32_t after_end = Rx::laps();
        Rx::count_marks(static_cast<uint8_t>(Rx::flag_half | Rx::flag_complete));
        bench().verdict("count_marks(): none for a half, one for an end, two for both at once",
                        after_half == 1u && after_end == 2u && Rx::laps() == 4u);

        // The handler held past a lap: the ring runs on, one flag stands for
        // every end that came, and both marks found together say so.
        Rx::stop();
        in_.clear();
        prepare(54);
        ok = Rx::start();
        {
            typename C::Guard guard;
            ok = ok && Tx::start(std::span<const uint8_t>(from_, 2u * ring_length));
            const uint32_t h0 = Desk::cycles();
            while (Desk::cycles() - h0 < (2u * ring_length + 4u) * Loop::frame) {
                Desk::idle();
            }
        }
        (void)wait([] { return in_.entries != 0u; }, long_enough(1));
        bench().verdict("held for two laps: they land all the same, one entry finds both marks and counts two",
                        ok && ring_holds(2u * ring_length) && in_.entries == 1u && in_.halves == 1u && in_.ends == 1u &&
                            Rx::laps() == 2u && !Loop::overrun());
        const uint32_t f0 = Rx::faults();
        bench().verdict("abandon() stops the ring and counts it", Rx::abandon() && Rx::idle() && Rx::faults() == f0 + 1u);
        Tx::stop();
        Rx::stop();
        Loop::end();
        fresh();
    }

    // =============================================================================
    // j - the player
    // =============================================================================

    static void tj_player() {
        fresh();
        Loop::begin(true, true);
        Play::arm(Loop::out(), Loop::out_request);
        Rx::arm(Loop::in(), Loop::in_request);
        prepare(60);
        constexpr uint16_t table = 24;
        constexpr uint16_t heard = 7u * table + 5u;
        bool ok = !Play::running() && Play::length() == 0u && Rx::start(std::span<uint8_t>(to_, heard));
        const uint32_t before = Desk::cycles();
        ok = ok && Play::start(std::span<const uint8_t>(from_, table)) && Play::running() && Play::length() == table;
        const uint32_t after = Desk::cycles();
        uint32_t outside = 0;
        uint32_t running = after;
        uint32_t over = after;
        while (!Rx::idle() && over - after < 2u * heard * Loop::frame) {
            running = over;
            outside += Play::remaining() > table ? 1u : 0u;
            over = Desk::cycles();
        }
        over = Desk::cycles();
        const uint32_t laps = Play::laps();
        bool same = Rx::idle();
        for (uint32_t i = 0; i < heard; ++i) {
            same = same && to_[i] == from_[i % table];
        }
        bench().verdict("a table of 24 bytes played seven times and more, each lap joined to the last", ok && same);
        bench().verdict("no frame passes empty between two laps: the wire's own time",
                        over - before >= (heard - 1u) * Loop::frame && running - after <= (heard + 1u + Loop::lead) * Loop::frame);
        // The peripheral holds two bytes ahead of what is heard, and the
        // counting handler may have one lap behind it still to count.
        bench().within("laps counted", laps, 6u, 8u);
        bench().verdict("an interrupt a lap, the end's alone",
                        played_.entries >= laps && played_.halves == 0u && played_.errors == 0u && outside == 0u &&
                            Play::running());
        const uint32_t f0 = Play::faults();
        Play::stop();
        const uint32_t stopped = Play::laps();
        pause(2u * table * Loop::frame);
        bench().verdict("stop(): no more laps, nothing counted as a fault",
                        !Play::running() && Play::laps() == stopped && Play::faults() == f0);

        // Another table, over a running one.
        Loop::begin(true, true);
        ok = Play::start(std::span<const uint8_t>(from_, table)) &&
             wait([] { return Play::laps() == 1u; }, 3u * table * Loop::frame + long_enough(table));
        const uint16_t lap = Play::complete();
        ok = ok && lap == table && Play::laps() >= 2u;
        static uint8_t second[3];
        for (uint32_t i = 0; i < 3u; ++i) {
            second[i] = static_cast<uint8_t>(from_[100u + i] | 1u);
        }
        ok = ok && Play::start(second) && Play::length() == 3u && Play::laps() == 0u;
        // What the peripheral held of the first table goes out before it.
        pause(4u * Loop::frame);
        blank_all();
        // Nobody has read the input all this while: it is overrun, holds a
        // byte of the first table, and asks for none that comes. Cleared
        // right before the run, and cleared again if the run was not there
        // within the two frames a byte then has: what that can cost is the
        // run's first byte, which may be the old one. One run and not two,
        // for between two the input would be overrun again.
        Loop::clear_input();
        ok = ok && Rx::start(std::span<uint8_t>(to_, 30)) &&
             wait(
                 [] {
                     if (Loop::overrun()) {
                         Loop::clear_input();
                     }
                     return Rx::idle();
                 },
                 40u * Loop::frame + long_enough(30));
        uint32_t phase = 3;
        for (uint32_t p = 0; p < 3u; ++p) {
            phase = to_[4] == second[p] && to_[5] == second[(p + 1u) % 3u] ? p : phase;
        }
        for (uint32_t i = 4; i < 30u; ++i) {
            ok = ok && phase < 3u && to_[i] == second[(phase + i - 4u) % 3u];
        }
        bench().verdict("another table started over a running one, its laps from zero", ok);
        ok = !Play::start(std::span<const uint8_t>());
        bench().verdict("an empty table, refused over a running one, leaves it playing",
                        ok && Play::running() && Play::length() == 3u);
        const bool gave_up = Play::abandon();
        bench().verdict("abandon(): stopped and counted", gave_up && !Play::running() && Play::faults() == f0 + 1u);
        Play::arm(Loop::out(), Loop::out_request, Level::high, Irq::none);
        played_.clear();
        ok = Play::start(std::span<const uint8_t>(from_, 4)) && Play::length() == 4u;
        pause(20u * Loop::frame);
        bench().verdict("armed with none: it plays and nothing interrupts",
                        ok && Play::running() && played_.entries == 0u &&
                            (PlayChannel::control() & DmaFlag::all) == 0u && Ccr::prio.in(PlayChannel::control()) == 3u);
        Play::stop();
        Rx::stop();
        Loop::end();
        fresh();
    }

    // =============================================================================
    // k - wider beats, paced by a request whose register they do not touch
    // =============================================================================

    /// Wait for the end of `beats` beats that go past the peripheral's output.
    /// It asks once for each time the output empties, so the core keeps
    /// filling it: a frame a beat, and two bytes ahead at the start.
    template <typename Cond>
    static bool paced(Cond cond, uint32_t beats) {
        return wait(
            [cond] {
                Loop::feed();
                return cond();
            },
            (beats + 2u + Loop::lead) * Loop::frame + long_enough(beats));
    }
    template <typename Ch>
    static bool paced_end(uint32_t beats) {
        return paced([] { return !Ch::enabled(); }, beats);
    }

    template <typename T>
    static bool wide_out() {
        using E = GpdmaV1TxEngine<C, Desk::tx_n, Desk::tx_ch, uint32_t>;
        static volatile uint32_t cell = 0;
        cell = 0x7777'7777u;
        E::arm(&cell, Loop::out_request, Level::high, Irq::none);
        const auto* const run = reinterpret_cast<const T*>(from_);
        if (!E::start(std::span<const T>(run, 13)) || !paced_end<TxChannel>(13) || E::complete() != 13u) {
            return false;
        }
        const uint32_t kept = 0x7777'7777u & ~(sizeof(T) == 4u ? ~0u : (1u << (8u * (sizeof(T) & 3u))) - 1u);
        const bool last = cell == (kept | run[12]) && TxChannel::source() == at(run + 13) &&
                          TxChannel::destination() == at(&cell) && (TxChannel::flags() & DmaFlag::error) == 0u;
        const bool fixed = E::start_fixed(run + 3, 5) && paced_end<TxChannel>(5) && E::complete() == 5u &&
                           cell == (kept | run[3]) && TxChannel::source() == at(run + 3);
        // Off its beat: refused, the engine free.
        const bool refused = sizeof(T) == 1u || (!E::start(std::span<const T>(reinterpret_cast<const T*>(from_ + 1), 4)) && !E::busy());
        E::stop();
        return last && fixed && refused;
    }
    template <typename T>
    static bool wide_in() {
        using E = GpdmaV1RxEngine<C, Desk::rx_n, Desk::rx_ch, uint32_t>;
        static volatile uint32_t cell = 0;
        cell = 0xD4C3'B2A1u;
        const T value = static_cast<T>(cell);
        blank_all();
        E::arm(&cell, Loop::out_request, Level::high, Irq::none);
        C::Interrupts::disable(RxChannel::irq());
        auto* const run = reinterpret_cast<T*>(to_ + 64);
        bool ok = E::start(std::span<T>(run, 11)) && paced_end<RxChannel>(11) && E::take() == 11u && E::full();
        for (uint32_t i = 0; i < 11u; ++i) {
            ok = ok && run[i] == value;
        }
        ok = ok && blank_between(0, 64) && blank_between(64u + 11u * sizeof(T), 200);
        ok = ok && E::start_discard(run + 20, 7) && paced_end<RxChannel>(7) && run[20] == value &&
             blank_between(64u + 21u * sizeof(T), 300) && E::take() == 0u;
        // A run held on its way, or over if the core was slow to hold it:
        // take() counts the elements that landed, whatever their size.
        ok = ok && E::start(std::span<T>(run, 100));
        RxChannel::regs().CCR = (RxChannel::control() & ~Ccr::en.mask) | Ccr::susp;
        ok = ok && wait([] { return (RxChannel::flags() & DmaFlag::suspended) != 0u || !RxChannel::enabled(); },
                        long_enough(16));
        ok = ok && E::take() == (RxChannel::destination() - at(run)) / sizeof(T);
        E::stop();
        // The ring's arithmetic is in elements: five into a ring of eight.
        static T ring[8];
        E::arm(&cell, Loop::out_request, ring);
        C::Interrupts::disable(RxChannel::irq());
        ok = ok && E::start() && paced([] { return (RxChannel::flags() & DmaFlag::complete) != 0u; }, 8);
        const uint32_t left = E::remaining();
        ok = ok && left <= 8u && E::complete() == 8u;
        E::stop();
        for (const T v : ring) {
            ok = ok && v == value;
        }
        return ok;
    }
    template <typename T>
    static bool wide_play() {
        using E = GpdmaV1LoopEngine<C, Desk::play_n, Desk::play_ch, uint32_t>;
        static volatile uint32_t cell = 0;
        cell = 0;
        E::arm(&cell, Loop::out_request, Level::low_weight_high, Irq::none);
        const auto* const table = reinterpret_cast<const T*>(from_);
        bool ok = E::start(std::span<const T>(table, 5)) && E::length() == 5u &&
                  paced([] { return (PlayChannel::flags() & DmaFlag::complete) != 0u; }, 5);
        ok = ok && E::running() && E::remaining() <= 20u / sizeof(uint32_t);
        E::stop();
        bool one_of = false;
        for (uint32_t i = 0; i < 5u; ++i) {
            one_of = one_of || cell == table[i];
        }
        return ok && one_of && !E::running();
    }
    static void tk_widths() {
        fresh();
        prepare(70);
        // The peripheral's output paces beats between memory and a cell.
        Loop::begin(true, false);
        bench().verdict("a transmit engine of words: runs of bytes, of half-words, of words, and one cell of each",
                        wide_out<uint8_t>() && wide_out<uint16_t>() && wide_out<uint32_t>());
        bench().verdict("a receive engine of words: runs, a cell and a ring of each",
                        wide_in<uint8_t>() && wide_in<uint16_t>() && wide_in<uint32_t>());
        prepare(71);
        bench().verdict("a player of words: a table of each", wide_play<uint8_t>() && wide_play<uint16_t>() && wide_play<uint32_t>());
        Loop::end();
        fresh();
    }

    // =============================================================================
    // l - the suspension
    // =============================================================================

    template <typename Ch>
    static void suspended_block() {
        constexpr uint32_t bytes = 3072;
        uint32_t cut = 0;
        uint32_t moved_on = 0;
        uint32_t miscounted = 0;
        uint32_t wrong = 0;
        uint32_t whole = 0;
        const uint32_t span = Desk::access_most * bytes / 4u;
        for (uint32_t k = 0; k < 24u; ++k) {
            prepare(80u + k);
            (void)Ch::reset();
            const bool loaded = Ch::load(Block{.source = at(from_),
                                               .destination = at(to_),
                                               .bytes = bytes,
                                               .source_width = DmaWidth::half,
                                               .destination_width = DmaWidth::half,
                                               .source_burst = 2,
                                               .destination_burst = 2});
            {
                typename C::Guard guard;   // nothing between the start and the stop but the wait
                Ch::enable();
                const uint32_t t0 = Desk::cycles();
                while (Desk::cycles() - t0 < k * span / 24u) {
                    Desk::idle();
                }
                Ch::regs().CCR = Ccr::susp.mask;   // EN written 0, which a running channel ignores (16.8.9)
            }
            const bool answered = loaded && wait([] { return (Ch::flags() & DmaFlag::suspended) != 0u || !Ch::enabled(); },
                                                 long_enough(16));
            if (!answered) {
                ++wrong;
                continue;
            }
            if (!Ch::enabled()) {
                // The end came first: a whole block, and no suspension.
                ++whole;
                wrong += (Ch::flags() & DmaFlag::complete) != 0u && copied(0, 0, bytes) ? 0u : 1u;
                continue;
            }
            ++cut;
            const uint32_t left = Ch::remaining_bytes();
            const uint32_t held = Ch::fifo_level() * 2u;
            const uint32_t landed = Ch::destination() - at(to_);
            pause(64u * Desk::access_most);
            moved_on += Ch::remaining_bytes() == left && Ch::fifo_level() * 2u == held &&
                                Ch::destination() - at(to_) == landed && Ch::enabled() && Ch::idle()
                            ? 0u
                            : 1u;
            // 16.8.8: BNDT and FIFOL together say what has reached the
            // destination, and CxDAR says the same.
            miscounted += landed + held + left == bytes && copied(0, 0, landed) && Ch::source() - at(from_) == bytes - left &&
                                  held <= Ch::fifo_bytes
                              ? 0u
                              : 1u;
            Ch::regs().CCR = 0;   // resumed (16.4.3)
            wrong += ended<Ch>(bytes) && copied(0, 0, bytes) && (Ch::flags() & DmaFlag::complete) != 0u ? 0u : 1u;
        }
        say(cut, " blocks suspended, ", whole, " over before it");
        // No block is faster than a beat a cycle, bytes / 2 of them, while the
        // steps go over access_most * bytes / 4: with access_most 8 at most
        // the first quarter of them, six, falls inside the fastest block.
        bench().at_least("blocks suspended in the middle", cut, 6u);
        bench().equals("suspended channels that went on, or did not read enabled and idle", moved_on, 0u);
        bench().equals("times the bytes left, held and landed did not add up to the block", miscounted, 0u);
        bench().equals("blocks not whole once resumed, or when the end came first", wrong, 0u);
    }
    static void tl_suspend() {
        fresh();
        suspended_block<Channel<1, 5>>();
        suspended_block<Channel<2, 1>>();
        fresh();
    }

    // =============================================================================
    // m - given up at every moment
    // =============================================================================

    template <typename E>
    static void abandoned_copies() {
        using Ch = Channel<E::controller, E::channel>;
        constexpr uint32_t bytes = 512;
        E::arm();
        uint32_t stopped = 0;
        uint32_t over = 0;
        uint32_t miscounted = 0;
        uint32_t left_running = 0;
        uint32_t wrong = 0;
        // From the start to past the end: the block at a beat an access.
        const uint32_t span = Desk::access_most * 2u * bytes / 4u + 200u;
        for (uint32_t k = 0; k < 200u; ++k) {
            prepare(k & 15u);
            const uint32_t f0 = E::faults();
            bool gave_up = false;
            uint32_t landed = 0;
            {
                typename C::Guard guard;
                wrong += E::copy(reinterpret_cast<uint32_t*>(to_), reinterpret_cast<const uint32_t*>(from_), bytes / 4u) ? 0u : 1u;
                const uint32_t t0 = Desk::cycles();
                while (Desk::cycles() - t0 < k * span / 200u) {
                    Desk::idle();
                }
                gave_up = E::abandon();
                landed = Ch::destination() - at(to_);
            }
            (gave_up ? stopped : over) += 1u;
            miscounted += E::faults() - f0 == (gave_up ? 1u : 0u) ? 0u : 1u;
            left_running += Ch::enabled() || E::busy() ? 1u : 0u;
            wrong += landed <= bytes && copied(0, 0, landed) && (gave_up || landed == bytes) ? 0u : 1u;
            if (k % 8u == 0u) {   // the channel as it was left copies a block whole
                prepare(k + 1u);
                wrong += E::copy(to_, from_, 77u) && copy_done<E>(77) && copied(0, 0, 77) ? 0u : 1u;
            }
        }
        say(stopped, " copies stopped, ", over, " found over");
        bench().verdict("copies given up from their start to past their end: some stopped, some over", stopped != 0u && over != 0u);
        bench().equals("counted wrong, or left running", miscounted + left_running, 0u);
        bench().equals("a byte wrong where the copy got to, or in the copy after", wrong, 0u);
    }

    static void tm_abandon() {
        fresh();
        abandoned_copies<Big>();
        abandoned_copies<Small>();

        // A copy that never ends: suspended behind its engine's back.
        Big::arm();
        prepare(90);
        {
            typename C::Guard guard;
            (void)Big::copy(to_, from_, room);
            Channel<1, 4>::regs().CCR = Ccr::susp.mask;
        }
        const bool stuck = wait([] { return (Channel<1, 4>::flags() & DmaFlag::suspended) != 0u; }, long_enough(16));
        pause(Tools::us(20));
        const uint32_t f0 = Big::faults();
        const bool busy = Big::busy() && untouched<Channel<1, 4>>([] { return !Big::copy(to_, from_, 16u); }) == 0u;
        bench().verdict("a copy suspended behind its engine's back stays busy, and refuses another", stuck && busy);
        const bool freed = Big::abandon() && !Big::busy() && Big::faults() == f0 + 1u && !Big::abandon();
        prepare(91);
        bench().verdict("abandon() frees it, once, and the next copy is exact",
                        freed && Big::copy(to_, from_, 200u) && copy_done<Big>(200) && copied(0, 0, 200));
        // A stop that timed out leaves SUSP standing over a block that then
        // ends: the next copy must not inherit it.
        prepare(92);
        Channel<1, 4>::regs().CCR = Channel<1, 4>::control() | Ccr::susp;
        bench().verdict("a suspension left over from a stop does not hold the next copy",
                        Big::copy(to_, from_, 200u) && copy_done<Big>(200) && copied(0, 0, 200));

        // The transmit engine's stop() across its block's end.
        Tx::arm(Loop::out(), Loop::out_request);
        Rx::arm(Loop::in(), Loop::in_request);
        constexpr uint16_t n = 12;
        uint32_t cut = 0;
        uint32_t whole = 0;
        uint32_t bad = 0;
        const uint32_t faults = Tx::faults();
        for (uint32_t k = 0; k < 48u; ++k) {
            Loop::begin(true, true);
            prepare(200u + k);
            bad += Rx::start(std::span<uint8_t>(to_, 2u * n)) ? 0u : 1u;
            {
                typename C::Guard guard;
                bad += Tx::start(std::span<const uint8_t>(from_, n)) ? 0u : 1u;
                const uint32_t t0 = Desk::cycles();
                while (Desk::cycles() - t0 < k * (n + 2u) * Loop::frame / 48u) {
                    Desk::idle();
                }
                if (k % 2u == 0u) {
                    Tx::stop();
                } else {
                    (void)Tx::abandon();
                }
            }
            bad += TxChannel::enabled() || Tx::busy() || Tx::in_flight() != 0u || Tx::complete() != 0u ? 1u : 0u;
            pause(4u * Loop::frame);   // the two bytes the peripheral held, and one more
            const uint32_t came = Rx::take();
            (came == n ? whole : cut) += 1u;
            bad += came <= n && copied(0, 0, came) ? 0u : 1u;
            // Nothing of the block stays behind in the channel for the next.
            const uint32_t next = came + 5u;
            for (uint32_t i = 0; i < 5u; ++i) {
                from_[came + i] = static_cast<uint8_t>(from_[1000u + i]);
            }
            bad += Tx::start(std::span<const uint8_t>(from_ + came, 5)) &&
                           wait([] { return !Tx::busy(); }, 12u * Loop::frame + long_enough(5))
                       ? 0u
                       : 1u;
            pause(4u * Loop::frame);
            bad += Rx::take() == 5u && copied(0, 0, next) ? 0u : 1u;
            Rx::stop();
        }
        say(cut, " transmit blocks cut short, ", whole, " whole");
        bench().verdict("a transmit block stopped from its start to past its end: some cut, some whole", cut != 0u && whole != 0u);
        bench().equals("times what came was not the block's first bytes, or the next block not whole behind them", bad, 0u);
        bench().within("stop() counted nothing, and abandon() the blocks it found: of its 24", Tx::faults() - faults, 1u, 24u);
        bench().verdict("abandon() with no block in flight does nothing", !Tx::abandon());
        Tx::stop();

        // A requester that is not there: the block does not start, not even
        // from memory (16.4.11), and goes as it came.
        Loop::begin(false, true);
        bool ok = Tx::start(std::span<const uint8_t>(from_, n));
        pause(20u * Loop::frame);
        ok = ok && Tx::busy() && Tx::in_flight() == n && Tx::source_left() == n && TxChannel::source() == at(from_) &&
             TxChannel::fifo_level() == 0u && !TxChannel::idle();
        bench().verdict("no request: the block reads nothing", ok);
        Tx::stop();
        Loop::end();
        prepare(95);
        ok = Tx::start(std::span<const uint8_t>(from_, n));
        pause(20u * Loop::frame);
        bench().verdict("nor behind a peripheral put away", ok && Tx::source_left() == n);
        Tx::stop();
        Loop::begin(true, true);
        Rx::arm(Loop::in(), Loop::in_request);
        bench().verdict("and the engine carries a block when it is back", carry(30, 96));
        Tx::stop();
        Rx::stop();
        Loop::end();
        fresh();
    }

    // =============================================================================
    // n - what the end of a block stands on
    // =============================================================================

    struct Ends {
        uint32_t refused = 0;
        uint32_t flag_late = 0;
        uint32_t byte_late = 0;
        uint32_t unseen = 0;
    };
    template <typename E, typename T>
    static void short_blocks(Ends& c, T* to, uint32_t blocks) {
        using Ch = Channel<E::controller, E::channel>;
        auto& r = Ch::regs();
        const auto* const src = reinterpret_cast<const T*>(from_);
        for (uint32_t i = 0; i < blocks; ++i) {
            const uint32_t count = 1u + (word(i) & 63u);
            const uint32_t first = (word(i) >> 8) & 255u;
            const T want = src[first + count - 1u];
            volatile T* const last = to + count - 1u;
            *last = static_cast<T>(~want);
            const uint32_t t0 = Desk::cycles();
            c.refused += E::copy(to, src + first, count) ? 0u : 1u;
            // Enabled from the start on: a channel that reads disabled is over
            // and says so.
            const uint32_t cr = r.CCR;
            c.unseen += (cr & Ccr::en.mask) != 0u || (r.CSR & DmaFlag::complete) != 0u ? 0u : 1u;
            while ((r.CCR & Ccr::en.mask) != 0u && Desk::cycles() - t0 < long_enough(count)) {
            }
            // The very next access after EN read clear: the last element, or
            // the flag, by turns.
            if ((i & 1u) != 0u) {
                c.byte_late += *last == want ? 0u : 1u;
            } else {
                c.flag_late += (r.CSR & DmaFlag::complete) != 0u ? 0u : 1u;
            }
            r.CFCR = DmaFlag::all;
        }
    }
    static void judge_ends(const char* where, const Ends& c) {
        bench().verdict("EN reads set from the start on, and once it reads clear the end is flagged and the last element "
                        "in memory, ",
                        where, c.refused == 0u && c.unseen == 0u && c.flag_late == 0u && c.byte_late == 0u);
    }

    /// Traffic that never ends and costs the core nothing: a channel moving a
    /// cell onto another, its one-word list sending it back to the start. Both
    /// ends on port 0, where the engines reach their peripheral: with room in
    /// its FIFO the channel asks to read, with a word in it to write, so it
    /// always asks.
    struct Endless {
        alignas(4) static inline uint32_t in[16];
        alignas(4) static inline uint32_t out[16];
        alignas(4) static inline uint32_t item[16];
    };
    template <uint8_t n, uint8_t ch>
    static bool endless(Level level) {
        using Ch = Channel<n, ch>;
        constexpr uint32_t k = 8u * (n - 1u) + ch;
        const bool ok = Ch::reset() && Ch::load(Block{.source = at(&Endless::in[k]),
                                                      .destination = at(&Endless::out[k]),
                                                      .bytes = 65532,
                                                      .source_width = DmaWidth::word,
                                                      .destination_width = DmaWidth::word,
                                                      .source_increment = false,
                                                      .destination_increment = false,
                                                      .destination_port = 0,
                                                      .priority = level});
        const uint32_t item = at(&Endless::item[k]);
        const uint32_t next = Cllr::ull.mask | (item & Cllr::la.mask);
        Endless::item[k] = next;
        Endless::in[k] = word(k);
        Endless::out[k] = 0;
        Ch::regs().CLBAR = item & Regs::Clbar::lba;
        Ch::regs().CLLR = next;
        Ch::enable();
        return ok;
    }
    template <uint8_t n, uint8_t ch>
    static bool still_runs() {
        using Ch = Channel<n, ch>;
        constexpr uint32_t k = 8u * (n - 1u) + ch;
        const bool ok = Ch::enabled() && (Ch::flags() & DmaFlag::error) == 0u && Endless::out[k] == Endless::in[k];
        return Ch::reset() && ok;
    }

    static void tn_ends() {
        fresh();
        prepare(100);
        Big::arm(Level::high);
        Small::arm(Level::high);
        Ends alone{};
        short_blocks<Big, uint32_t>(alone, reinterpret_cast<uint32_t*>(to_), Desk::samples);
        short_blocks<Big, uint8_t>(alone, to_, Desk::samples);
        short_blocks<Small, uint16_t>(alone, reinterpret_cast<uint16_t*>(to_), Desk::samples);
        if (Desk::far() != nullptr) {
            short_blocks<Big, uint32_t>(alone, reinterpret_cast<uint32_t*>(Desk::far()), Desk::samples);
            short_blocks<Big, uint8_t>(alone, Desk::far(), Desk::samples);
        }
        judge_ends("alone", alone);
        bool ok = endless<1, 2>(Level::high) && endless<1, 3>(Level::high) && endless<1, 6>(Level::high) &&
                  endless<1, 7>(Level::high) && endless<2, 5>(Level::high) && endless<2, 6>(Level::high) &&
                  endless<2, 7>(Level::high);
        Ends crowded{};
        short_blocks<Big, uint32_t>(crowded, reinterpret_cast<uint32_t*>(to_), Desk::samples);
        short_blocks<Big, uint8_t>(crowded, to_, Desk::samples);
        short_blocks<Small, uint16_t>(crowded, reinterpret_cast<uint16_t*>(to_), Desk::samples);
        ok = still_runs<1, 2>() && still_runs<1, 3>() && still_runs<1, 6>() && still_runs<1, 7>() && still_runs<2, 5>() &&
             still_runs<2, 6>() && still_runs<2, 7>() && ok;
        judge_ends("among seven channels that never stop", crowded);
        bench().verdict("and those seven went round their one-word lists all the while", ok);
        fresh();
    }

    // =============================================================================
    // o - the levels: who gets the bus
    // =============================================================================

    struct Share {
        uint32_t a_least;   ///< the bytes A had read at some moment, between these two
        uint32_t a_most;
        uint32_t b;         ///< and B at that moment
        bool both;          ///< both still running then
    };
    /// Two copies that read over one port and write over the other, a word at
    /// a time, so that the arbiter decides at every beat; looked at when B is
    /// half way.
    static Share share(Level a, Level b) {
        using A = Channel<1, 4>;
        using B = Channel<1, 5>;
        const Block block{.source = at(from_),
                          .destination = at(to_),
                          .bytes = room,
                          .source_width = DmaWidth::word,
                          .destination_width = DmaWidth::word,
                          .source_port = 0,
                          .destination_port = 1};
        Block ba = block;
        ba.priority = a;
        Block bb = block;
        bb.priority = b;
        bool ok = A::load(ba) && B::load(bb);
        {
            typename C::Guard guard;
            B::enable();
            A::enable();
        }
        Share s{};
        ok = ok && wait([] { return B::remaining_bytes() <= room / 2u; }, long_enough(room));
        {
            typename C::Guard guard;
            s.a_least = room - A::remaining_bytes();
            s.b = room - B::remaining_bytes();
            s.a_most = room - A::remaining_bytes();
            s.both = ok && s.b < room && s.a_most < room;
        }
        (void)A::reset();
        (void)B::reset();
        return s;
    }
    /// Whether B moved `times` what A did, within a tenth. A's count at the
    /// moment B was read lies between the two looks at A, two accesses of the
    /// core apart. B ran alone between the two enables, two accesses as well:
    /// what both would have moved in that time, 1 + times of A's shares, and
    /// that is at most twice `times` of them: twice what A moved between the
    /// looks is the room the upper bound gives for it.
    static bool ratio(const Share& s, uint32_t times) {
        return s.both && 10u * s.b >= 9u * times * s.a_least &&
               10u * s.b <= 11u * times * (s.a_most + 2u * (s.a_most - s.a_least));
    }

    static uint32_t ring_errors(Level level, bool crowd_high) {
        // The ring under four channels that never stop on its own controller.
        bind();
        rx_body_ = &ring_isr;
        auto& storage = *reinterpret_cast<uint8_t(*)[ring_length]>(ring_);
        for (uint8_t& b : ring_) {
            b = blank;
        }
        Loop::begin(true, true);
        Tx::arm(Loop::out(), Loop::out_request, Level::high);
        Rx::arm(Loop::in(), Loop::in_request, storage, level);
        const Level crowd = crowd_high ? Level::high : Level::low_weight_low;
        prepare(110);
        bool ok = Rx::start() && endless<Desk::rx_n, 2>(crowd) && endless<Desk::rx_n, 3>(crowd) &&
                  endless<Desk::rx_n, 6>(crowd) && endless<Desk::rx_n, 7>(crowd);
        ok = ok && Tx::start(std::span<const uint8_t>(from_, 3u * ring_length)) &&
             wait([] { return !Tx::busy(); }, (3u * ring_length + 8u) * Loop::frame + long_enough(3u * ring_length));
        pause(4u * Loop::frame);
        const bool arrived = ring_holds(3u * ring_length) && Rx::laps() == 3u && !Loop::overrun();
        ok = still_runs<Desk::rx_n, 2>() && still_runs<Desk::rx_n, 3>() && still_runs<Desk::rx_n, 6>() &&
             still_runs<Desk::rx_n, 7>() && ok;
        Tx::stop();
        Rx::stop();
        const bool overrun = Loop::overrun();
        Loop::end();
        return !ok ? 2u : arrived ? 0u : overrun ? 1u : 3u;
    }

    static void to_levels() {
        fresh();
        prepare(105);
        const Share same = share(Level::low_weight_low, Level::low_weight_low);
        const Share mid = share(Level::low_weight_low, Level::low_weight_mid);
        const Share top = share(Level::low_weight_low, Level::low_weight_high);
        const Share high = share(Level::low_weight_low, Level::high);
        const Share highs = share(Level::high, Level::high);
        const auto show = [](const char* what, const Share& s) {
            say(what, ": A ", s.a_least, " to ", s.a_most, " bytes when B had ", s.b);
        };
        show("equal levels", same);
        show("the middle weight against the low", mid);
        show("the high weight against the low", top);
        show("the high class against the low", high);
        show("two of the high class", highs);
        // 16.4.11's example 1: requests that always stand share as 1 to 1, 1 to
        // 3 and 1 to 5; a request of the high class passes before all.
        bench().verdict("equal levels share the bus evenly, within a tenth", ratio(same, 1));
        bench().verdict("the middle weight takes three times the low one's share, within a tenth", ratio(mid, 3));
        bench().verdict("the high weight five times", ratio(top, 5));
        bench().verdict("under the high class the low one reads at most the FIFO it began with",
                        high.both && high.a_most <= Channel<1, 4>::fifo_bytes);
        bench().verdict("two of the high class share evenly", ratio(highs, 1));

        bench().equals("a ring of the high class under four endless copies of the low one: bytes lost",
                       ring_errors(Level::high, false), 0u);
        bench().equals("the same ring at the low weight under four of the high class: starved into an overrun",
                       ring_errors(Level::low_weight_low, true), 1u);
        bench().equals("and at its own level again, after it", ring_errors(Level::high, false), 0u);
        fresh();
    }

    // =============================================================================
    // p - what a copy costs, and how fast it runs: figures
    // =============================================================================

    struct Rate {
        uint32_t cycles;
        bool ok;
    };
    template <typename Ch>
    static Rate timed(uint32_t s, uint32_t d, uint32_t bytes, DmaWidth w, uint8_t burst, uint8_t dport) {
        const bool loaded = Ch::reset() && Ch::load(Block{.source = s, .destination = d, .bytes = bytes, .source_width = w,
                                                          .destination_width = w, .source_burst = burst,
                                                          .destination_burst = burst, .destination_port = dport});
        const uint32_t t0 = Desk::cycles();
        Ch::enable();
        while (Ch::enabled() && Desk::cycles() - t0 < long_enough(bytes)) {
        }
        const uint32_t t = Desk::cycles() - t0;
        return {t, loaded && Ch::flags() == (DmaFlag::complete | DmaFlag::half)};
    }
    /// Bytes a cycle, in hundredths.
    static uint32_t hundredths(uint32_t bytes, uint32_t cycles) { return cycles == 0u ? 0u : (bytes * 100u + cycles / 2u) / cycles; }

    static void tp_figures() {
        fresh();
        prepare(120);
        using Ch = Channel<1, 5>;
        using Narrow = Channel<2, 1>;
        const uint32_t s = at(from_);
        const uint32_t near = at(to_);
        bool ok = true;
        struct Row {
            const char* name;
            DmaWidth w;
            uint8_t burst;
        };
        constexpr Row rows[]{{"bytes, one by one", DmaWidth::byte, 1},   {"bytes, by sixteen", DmaWidth::byte, 16},
                             {"half-words, one by one", DmaWidth::half, 1}, {"half-words, by eight", DmaWidth::half, 8},
                             {"words, one by one", DmaWidth::word, 1},   {"words, by four", DmaWidth::word, 4},
                             {"words, by sixteen", DmaWidth::word, 16}};
        say("hundredths of a byte a cycle: one slave over one port, over two; to another slave over one, over two");
        for (const Row& row : rows) {
            const Rate a = timed<Ch>(s, near, room, row.w, row.burst, 0);
            const Rate b = timed<Ch>(s, near, room, row.w, row.burst, 1);
            ok = ok && a.ok && b.ok;
            if (Desk::far() == nullptr) {
                say(row.name, ": ", hundredths(room, a.cycles), ", ", hundredths(room, b.cycles));
                continue;
            }
            const uint32_t bytes = Desk::far_bytes < room ? Desk::far_bytes : room;
            const Rate c = timed<Ch>(s, at(Desk::far()), bytes, row.w, row.burst, 0);
            const Rate d = timed<Ch>(s, at(Desk::far()), bytes, row.w, row.burst, 1);
            ok = ok && c.ok && d.ok;
            say(row.name, ": ", hundredths(room, a.cycles), ", ", hundredths(room, b.cycles), "; ",
                hundredths(bytes, c.cycles), ", ", hundredths(bytes, d.cycles));
        }
        const Rate n = timed<Narrow>(s, near, room, DmaWidth::word, 1, 1);
        ok = ok && n.ok;
        say("words on a channel with an 8-byte FIFO, over two ports: ", hundredths(room, n.cycles));
        bench().verdict("every block of the table ran to its end", ok);

        Big::arm();
        auto* const w = reinterpret_cast<uint32_t*>(to_);
        const auto* const r = reinterpret_cast<const uint32_t*>(from_);
        uint32_t start = ~0u;
        uint32_t refusal = ~0u;
        uint32_t last_look = ~0u;
        uint32_t whole = ~0u;
        for (uint32_t i = 0; i < 16u; ++i) {
            uint32_t t[5]{};
            {
                typename C::Guard guard;
                t[0] = Desk::cycles();
                ok = Big::copy(w, r, room / 4u) && ok;
                t[1] = Desk::cycles();
                (void)Big::copy(w, r, room / 4u);
                t[2] = Desk::cycles();
            }
            ok = ended<Channel<1, 4>>(room / 4u) && ok;
            t[3] = Desk::cycles();
            ok = !Big::busy() && ok;
            t[4] = Desk::cycles();
            start = t[1] - t[0] < start ? t[1] - t[0] : start;
            refusal = t[2] - t[1] < refusal ? t[2] - t[1] : refusal;
            last_look = t[4] - t[3] < last_look ? t[4] - t[3] : last_look;
            whole = t[3] - t[0] < whole ? t[3] - t[0] : whole;
        }
        say("the copy engine, in cycles with a look at the counter: a start ", start, ", a start refused ", refusal,
            ", the busy() that answers false ", last_look);
        say("and ", room, " bytes from the call to the end: ", hundredths(room, whole), " hundredths of a byte a cycle");
        bench().verdict("every copy ran", ok);
        fresh();
    }

public:
    /// The suite's letters, given to the desk's bench.
    static void letters() {
        bench().letter('a', "the registers: reset values, bits kept, the gate and the reset", ta_registers);
        bench().letter('b', "a block on every channel: its flags, its line, its bit of MISR", tb_channels);
        bench().letter('c', "every beat, burst, port and increment", tc_shapes);
        bench().letter('d', "the copy engine at every beat, offset and length", td_copies);
        bench().letter('e', "what is refused, and that a refusal writes nothing", te_refusals);
        bench().letter('f', "the errors, and the channel after each", tf_errors);
        bench().letter('g', "the transmit engine: a block, an interrupt, the wire's time", tg_transmit);
        bench().letter('h', "the receive engine: a run", th_receive);
        bench().letter('i', "the receive engine: a ring", ti_ring);
        bench().letter('j', "the player", tj_player);
        bench().letter('k', "beats of two and four bytes", tk_widths);
        bench().letter('l', "suspended and resumed at many moments", tl_suspend);
        bench().letter('m', "given up at many moments, and with no requester", tm_abandon);
        bench().letter('n', "what the end of a block stands on", tn_ends);
        bench().letter('o', "the levels: who gets the bus", to_levels);
        bench().letter('p', "how fast, and what it costs the core (figures)", tp_figures);
    }
};

} // namespace brio
