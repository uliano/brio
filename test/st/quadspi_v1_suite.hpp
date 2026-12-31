/*
 * quadspi_v1_suite.hpp
 *
 * The test suite of ST's Quad-SPI memory interface, version 1
 * (brio/st/quadspi_v1.hpp): one set of letters for every chip that carries the
 * block, and for its model on a PC. It judges the driver against the block's
 * description, the manual's (RM0440 chapter 20 and RM0386 chapter 13, one text;
 * section numbers below are RM0440's) and the registers'
 * (brio/st/regs/quadspi_v1.hpp), and nothing else: not the core that runs it,
 * nor the flash.
 *
 * WHAT IT NEEDS. Six pads of the block's and nothing on them: IO1, the line a
 * command on one line receives on, is held by the pad's own pull, so every
 * byte received is FFh or 00h, and what a letter counts is bytes, flags and
 * cycles. The bits the block sends are read back from the pads by the
 * program itself, at the slowest CLK there is (letters g and h). Where the
 * board carries a serial flash (Desk::has_flash) those letters keep it
 * deselected, NCS held high as a plain output, and letters r to u talk to it.
 *
 * THE DESK is the type the suite is a template over, everything that is not
 * the block:
 *
 *     struct Desk {
 *         using Chip = ...;                  // the chip's table (QuadspiV1Chip)
 *         using Clock = ...;                 // with its hz, HCLK
 *         static constexpr auto clk = ..., ncs = ...;           // the pads, with their function
 *         static constexpr auto io0 = ..., io1 = ..., io2 = ..., io3 = ...;
 *         static constexpr auto pull_up = ..., pull_down = ..., speed = ...;
 *         static constexpr bool has_flash = ...;
 *         static uint8_t load8(const volatile uint8_t* at);     // a load from the window,
 *         static uint16_t load16(const volatile uint8_t* at);   // of each width
 *         static uint32_t load32(const volatile uint8_t* at);
 *         static uint32_t cycles();          // a counter at Clock::hz
 *         static void idle();                // one turn of a wait with no register in it
 *         static bool pending(Irq); static void clear_pending(Irq);
 *         using Console = ...;               // where print() goes
 *         static inline ... bench;           // a TestBench, or anything with its verdicts' verbs
 *         // with a flash, a device of the MT25Q's command set:
 *         static constexpr uint32_t flash_bytes = ...;
 *         static constexpr uint32_t flash_region = ...;         // 4 KB the suite may erase
 *         static constexpr uint32_t flash_hz = ..., flash_read_hz = ...;   // the ceilings, and READ 03h's
 *         static constexpr uint32_t flash_deselect_ns = ...;
 *         static constexpr uint32_t flash_erase_us = ..., flash_page_us = ...;   // the longest
 *         static constexpr bool flash_ddr_known = ...;          // whether the DDR reads are judged
 *     };
 *     using Suite = brio::QuadspiV1Suite<Desk>;
 *
 * The program calls Suite::note_reset() first thing in main(), Suite::letters()
 * once, and binds Suite::isr() to the block's vector.
 *
 * NO VERDICT DEPENDS ON THE CORE. A time is taken between two reads of the
 * desk's counter around each look at the wire or at a flag, so what is
 * judged is an interval the event is certainly in: a slow core makes it
 * wider, never wrong. Letter g, which reads bits from the pads, skips
 * itself on a core that cannot look twice in half a cycle of CLK.
 *
 * WHAT IT COSTS THE FLASH: letter s erases one subsector of 4 KB.
 */

#pragma once

#include <stdint.h>

#include <algorithm>
#include <array>

#include "st/quadspi_v1.hpp"
#include "util/print.hpp"
#include "util/register.hpp"

#include "suite_tools.hpp"

namespace brio {

template <typename Desk>
class QuadspiV1Suite : SuiteTools<Desk> {
    using Tools = SuiteTools<Desk>;
    using Tools::pause;
    using Tools::say;
    using Tools::settle;
    using Tools::us;
    using Tools::wait;
    using Tools::word;

    using C = typename Desk::Chip;
    using Q = QuadspiV1<C>;
    using Regs = typename C::Regs;
    using Cr = typename Regs::Cr;
    using Dcr = typename Regs::Dcr;
    using Sr = typename Regs::Sr;
    using Ccr = typename Regs::Ccr;

    static constexpr uint32_t fifo = Regs::fifo_bytes;
    static auto& bench() { return Desk::bench; }
    static auto& r() { return Q::regs(); }

    template <auto sel>
    using Pad = typename C::template Pad<sel>;
    using Clk = Pad<Desk::clk>;
    using Ncs = Pad<Desk::ncs>;
    using Io0 = Pad<Desk::io0>;
    using Io1 = Pad<Desk::io1>;
    using Io2 = Pad<Desk::io2>;
    using Io3 = Pad<Desk::io3>;

    using L = QspiLines;
    using W = QspiWidth;

public:
    QuadspiV1Suite() = delete;

    static void letters() {
        auto& b = Desk::bench;
        b.letter('a', "the reset state, and the configuration read back", registers);
        b.letter('b', "what the driver refuses, and that a refusal writes nothing", refusals);
        b.letter('c', "what each verb writes: the command word, length, address, alternate bytes", verbs);
        b.letter('d', "an indirect read counted, every length around the FIFO's", counted);
        b.letter('e', "the FIFO in a read: it parks full, the threshold flag, the widths of DR", read_fifo);
        b.letter('f', "the FIFO in a write: it counts, and the threshold flag", write_fifo);
        b.letter('g', "the bits on the wires, read from the pads: one, two, four lines, both edges", wires);
        b.letter('h', "NCS and CLK between commands: the high time, modes 0 and 3", select);
        b.letter('i', "how long each phase lasts, in cycles of CLK", durations);
        b.letter('j', "the abort: a read parked, a read running, a block at rest", aborts);
        b.letter('k', "the transfer error at the flash's size", errors);
        b.letter('l', "status polling: AND, OR, the mask, one to four bytes", polling);
        b.letter('m', "status polling: the interval, and going on without APMS", interval);
        b.letter('n', "the interrupts, one enable at a time", interrupts);
        b.letter('o', "the window: loads of each width, the prefetch, closed again", mapped);
        b.letter('p', "what the verbs cost the core, printed", cost);
        if constexpr (Desk::has_flash) {
            b.letter('r', "the flash: its identity, and the write enable latch", identity);
            b.letter('s', "the flash: a subsector erased, programmed and read back", program);
            b.letter('t', "the flash: every read command gives the same bytes", reads);
            b.letter('u', "the flash through the window", flash_window);
        } else {
            say("no letters r to u: this desk has no serial flash");
        }
    }

    /// Look at the registers before the program has touched the block, for
    /// letter a.
    static void note_reset() {
        found_.gate = Q::clock();
        Q::clock(true);
        found_.registers = {r().CR,  r().DCR, r().SR,    r().DLR,   r().CCR, r().AR,
                            r().ABR, r().PSMKR, r().PSMAR, r().PIR, r().LPTR};
        Q::clock(false);
        noted_ = true;
    }

    static void isr() {
        const QspiEvents e = Q::isr();
        entries_ = entries_ + 1u;
        seen_ = seen_ | (e.timeout ? saw_timeout : 0u) | (e.status_match ? saw_match : 0u) |
                (e.fifo_threshold ? saw_threshold : 0u) | (e.transfer_complete ? saw_complete : 0u) |
                (e.transfer_error ? saw_error : 0u);
        if (e.fifo_threshold && serving_) {
            // The flag stands while the FIFO holds the threshold, whether its
            // enable is on or not: the letter that has it on serves it here.
            for (uint8_t n = Q::fifo_level(); n != 0u; --n) {
                (void)load8(r().DR);
                drained_ = drained_ + 1u;
            }
        }
    }

private:
    // =============================================================================
    // The instruments
    // =============================================================================

    struct Found {
        bool gate = false;
        std::array<uint32_t, 11> registers{};
    };
    static inline Found found_{};
    static inline bool noted_ = false;

    static inline volatile uint32_t entries_ = 0;
    static inline volatile uint32_t drained_ = 0;
    static inline volatile bool serving_ = false;
    /// Every event the handler's body has told since forget().
    static inline volatile uint32_t seen_ = 0;
    static constexpr uint32_t saw_timeout = 1, saw_match = 2, saw_threshold = 4, saw_complete = 8, saw_error = 16;
    static void forget() {
        entries_ = 0;
        drained_ = 0;
        seen_ = 0;
    }

    static constexpr uint32_t status_flags = Sr::tef | Sr::tcf | Sr::smf | Sr::tof;

    /// 64 KB of flash: small, so that the errors of letter k are near.
    static constexpr QspiConfig plain{.prescaler = 3, .fifo_threshold = 4, .address_bits = 16, .cs_high_cycles = 2};
    static constexpr QspiConfig slowest{.prescaler = 255, .fifo_threshold = 1, .address_bits = 16, .cs_high_cycles = 1};
    static constexpr uint32_t slow = 256;      // slowest's CLK in cycles of the core

    /// A read of one line with everything on it: 8 + 16 + 8 = 32 cycles before the data.
    static constexpr QspiCommand probe{.instruction = 0xA5, .address_lines = L::one, .address_width = W::bits16,
                                       .dummy_cycles = 8, .data_lines = L::one};
    static constexpr QspiCommand bare_read{.instruction = 0x5A, .data_lines = L::one};
    static constexpr QspiCommand send{.instruction = 0xC3, .address_lines = L::one, .address_width = W::bits16,
                                      .data_lines = L::one};

    /// The pads handed to the block, IO0 to IO3 under `pull`. With a flash on
    /// them NCS stays a plain output, high, unless `selected`.
    template <typename Pull>
    static void claim(Pull pull, bool selected = false) {
        Clk::function(Desk::clk.function, {.speed = Desk::speed});
        if (Desk::has_flash && !selected) {
            Ncs::output(true);
        } else {
            Ncs::function(Desk::ncs.function, {.speed = Desk::speed});
        }
        Io0::function(Desk::io0.function, {.pull = pull, .speed = Desk::speed});
        Io1::function(Desk::io1.function, {.pull = pull, .speed = Desk::speed});
        Io2::function(Desk::io2.function, {.pull = pull, .speed = Desk::speed});
        Io3::function(Desk::io3.function, {.pull = pull, .speed = Desk::speed});
        settle();
    }
    /// A block just out of reset, configured, IO1 at `high`.
    static bool fresh(const QspiConfig& cfg, bool high = true, bool selected = false) {
        Q::clock(true);
        Q::reset_block();
        const bool up = Q::init(cfg);
        claim(high ? Desk::pull_up : Desk::pull_down, selected);
        return up;
    }
    static void done() {
        Q::release();
        Clk::release();
        Io0::release();
        Io1::release();
        Io2::release();
        Io3::release();
        if constexpr (!Desk::has_flash) {
            Ncs::release();
        }
    }

    /// Everything a wait here waits for is over in a hundredth of a second:
    /// the longest is some 300 cycles of the slowest CLK, 0.5 ms at 170 MHz.
    static constexpr uint32_t long_enough = us(10'000);
    static bool idle_again() {
        return wait([] { return !Q::busy(); }, long_enough);
    }

    /// A command started by hand, for what a verb's own wait would hide.
    static void begin(const QspiCommand& c, uint32_t mode, uint32_t address, uint32_t bytes) {
        Q::clear_flags();
        r().DLR = bytes - 1u;
        r().ABR = c.alternate;
        r().CCR = Q::ccr_word(c, mode);
        if (c.address_lines != L::none) {
            r().AR = address;
        }
    }

    /// The cycles of CLK a command takes, NCS low to the last rising edge:
    /// one before the first edge, then a cycle for each `lines` bits, or for
    /// twice as many on both edges (20.3.3, 20.3.15).
    static constexpr uint32_t phase_cycles(L lines, uint32_t bytes, bool ddr) {
        const uint32_t n = lines == L::four ? 4u : static_cast<uint32_t>(lines);
        return n == 0u ? 0u : bytes * 8u / n / (ddr ? 2u : 1u);
    }
    static constexpr uint32_t width_bytes(W w) { return static_cast<uint32_t>(w) + 1u; }
    static constexpr uint32_t clocks(const QspiCommand& c, uint32_t bytes, bool instruction = true) {
        return (instruction ? phase_cycles(c.instruction_lines, 1, false) : 0u) +
               phase_cycles(c.address_lines, width_bytes(c.address_width), c.ddr) +
               phase_cycles(c.alternate_lines, width_bytes(c.alternate_width), c.ddr) + c.dummy_cycles +
               phase_cycles(c.data_lines, bytes, c.ddr);
    }

    // =============================================================================
    // a - the registers
    // =============================================================================

    static void registers() {
        if (noted_) {
            bench().verdict("the clock gate was closed at reset", !found_.gate);
            bool zero = true;
            for (const uint32_t v : found_.registers) {
                zero = zero && v == 0u;
            }
            bench().verdict("every register read zero at reset", zero);
        } else {
            bench().skip("the reset state: the program did not look before it began");
        }
        Q::clock(true);
        Q::reset_block();
        bench().verdict("a block just reset is disabled", !Q::enabled());

        // Each field at its ends and at a value of its own, read back through
        // the driver and as bits.
        struct Row {
            QspiConfig cfg;
            uint32_t cr, dcr;
        };
        constexpr uint8_t deep = static_cast<uint8_t>(fifo);
        const Row rows[]{
            {{.prescaler = 0, .fifo_threshold = 1, .address_bits = 1, .cs_high_cycles = 1}, 0x0000'0001UL, 0},
            {{.prescaler = 255, .sample_shift = true, .fifo_threshold = deep, .address_bits = 32, .cs_high_cycles = 8,
              .clock_mode3 = true},
             0xFF00'0011UL | ((fifo - 1u) << 8),
             0x001F'0701UL},
            {{.prescaler = 0x5A, .fifo_threshold = 6, .address_bits = 24, .cs_high_cycles = 3}, 0x5A00'0501UL,
             0x0017'0200UL},
        };
        bool written = true, read = true;
        for (const Row& row : rows) {
            written = written && Q::init(row.cfg) && r().CR == row.cr && r().DCR == row.dcr;
            read = read && Q::enabled() && Q::prescaler() == row.cfg.prescaler &&
                   Q::address_bits() == row.cfg.address_bits && Q::cs_high_cycles() == row.cfg.cs_high_cycles &&
                   Q::fifo_threshold() == row.cfg.fifo_threshold;
        }
        bench().verdict("init() writes CR and DCR as the configuration says, at both ends of every field", written);
        bench().verdict("... and the driver reads the same back", read);
        bench().verdict("the block is at rest: BUSY down, the FIFO empty, no flag up",
                        !Q::busy() && Q::fifo_level() == 0u && (r().SR & status_flags) == 0u);
        bench().verdict("a configuration known to the compiler does the same",
                        Q::template init<plain>() && r().CR == 0x0300'0301UL && r().DCR == 0x000F'0100UL);
        Q::release();
        bench().verdict("release() closes the clock gate", !Q::clock());
        Q::clock(true);
        bench().verdict("... on a disabled block", !Q::enabled());
        Q::release();
        Q::release();
        bench().verdict("... and a second release() does nothing", !Q::clock());
        done();
    }

    // =============================================================================
    // b - what is refused
    // =============================================================================

    static void refusals() {
        uint8_t b[8] = {1, 2, 3, 4, 5, 6, 7, 8};
        uint32_t st = 0x1234;
        Q::clock(true);
        Q::reset_block();
        Q::clock(false);
        bench().verdict("before init(), every verb is refused",
                        Q::command(QspiCommand{.instruction = 0x06}) == QspiStatus::refused &&
                            Q::write(send, 0, b, 4) == QspiStatus::refused &&
                            Q::read(probe, 0, b, 4) == QspiStatus::refused &&
                            Q::poll(bare_read, 0, 1, 1, 0, 16, false, st) == QspiStatus::refused && !Q::map(probe));

        (void)fresh(plain);
        bench().verdict("a good command first", Q::read(probe, 0x1234, b, 3) == QspiStatus::ok);
        struct Regs4 {
            uint32_t cr, dcr, ccr, dlr, ar, abr;
            bool operator==(const Regs4&) const = default;
        };
        const auto look = [] { return Regs4{r().CR, r().DCR, r().CCR, r().DLR, r().AR, r().ABR}; };
        const Regs4 before = look();
        const auto bad = [](auto change) {
            QspiConfig c = plain;
            change(c);
            return !Q::init(c);
        };
        bench().verdict("init() refuses a threshold of 0 and one past the FIFO",
                        bad([](QspiConfig& c) { c.fifo_threshold = 0; }) &&
                            bad([](QspiConfig& c) { c.fifo_threshold = static_cast<uint8_t>(fifo + 1u); }));
        bench().verdict("... a size of 0 or 33 address bits, a select time of 0 or 9 cycles",
                        bad([](QspiConfig& c) { c.address_bits = 0; }) && bad([](QspiConfig& c) { c.address_bits = 33; }) &&
                            bad([](QspiConfig& c) { c.cs_high_cycles = 0; }) &&
                            bad([](QspiConfig& c) { c.cs_high_cycles = 9; }));

        constexpr QspiCommand nothing{.instruction_lines = L::none};
        QspiCommand long_dummy = probe;
        long_dummy.dummy_cycles = 32;
        QspiCommand quad = probe;
        quad.data_lines = L::four;
        quad.dummy_cycles = 0;
        QspiCommand dual = quad;
        dual.data_lines = L::two;
        QspiCommand address_only = send;
        address_only.data_lines = L::none;
        QspiCommand late_command = address_only;
        late_command.dummy_cycles = 32;
        QspiCommand late_write = send;
        late_write.dummy_cycles = 1;
        constexpr auto refused = QspiStatus::refused;
        bench().verdict("command() refuses no phase at all, 32 dummy cycles, a data phase",
                        Q::command(nothing) == refused && Q::command(late_command) == refused &&
                            Q::command(bare_read) == refused);
        bench().verdict("write() refuses no data phase, no bytes, no buffer",
                        Q::write(address_only, 0, b, 4) == refused && Q::write(send, 0, b, 0) == refused &&
                            Q::write(send, 0, nullptr, 4) == refused);
        bench().verdict("write() refuses dummy cycles, which lose the first nibble (ES0321 2.4.2)",
                        Q::write(late_write, 0, b, 4) == refused);
        bench().verdict("read() refuses no data phase, no bytes, no buffer, 32 dummy cycles",
                        Q::read(address_only, 0, b, 4) == refused && Q::read(probe, 0, b, 0) == refused &&
                            Q::read(probe, 0, nullptr, 4) == refused && Q::read(long_dummy, 0, b, 4) == refused);
        bench().verdict("read() refuses two or four lines with no dummy cycle (20.3.3)",
                        Q::read(dual, 0, b, 4) == refused && Q::read(quad, 0, b, 4) == refused);
        bench().verdict("poll() refuses no data phase, no bytes, five bytes, 32 dummy cycles",
                        Q::poll(address_only, 0, 1, 1, 0, 16, false, st) == refused &&
                            Q::poll(bare_read, 0, 0, 1, 0, 16, false, st) == refused &&
                            Q::poll(bare_read, 0, 5, 1, 0, 16, false, st) == refused &&
                            Q::poll(long_dummy, 0, 1, 1, 0, 16, false, st) == refused);
        bench().verdict("map() refuses no data phase, 32 dummy cycles, four lines with none",
                        !Q::map(address_only) && !Q::map(long_dummy) && !Q::map(quad) && !Q::mapped());
        bench().verdict("not one of them wrote a register, or a byte of the caller's",
                        look() == before && !Q::busy() && st == 0x1234u && b[3] == 4u && b[7] == 8u);
        // A command standing in the block: a read nobody takes.
        begin(probe, Ccr::indirect_read, 0, 2u * fifo);
        const Regs4 standing = look();
        bench().verdict("a verb whose wait finds another command still there is refused, that command left alone",
                        Q::command(QspiCommand{.instruction = 0x06}, 0, 50) == refused && look() == standing && Q::busy());
        bench().verdict("init() puts an end to it", Q::init(plain) && !Q::busy() && Q::fifo_level() == 0u);
        done();
    }

    // =============================================================================
    // c - what the verbs write
    // =============================================================================

    static bool holds(uint32_t ccr, uint32_t abr) { return r().CCR == ccr && r().ABR == abr; }

    static void verbs() {
        (void)fresh(plain);
        uint8_t b[16] = {};
        uint32_t st = 0;
        // Every field of the word a value of its own; the expected words are
        // written out from 20.5.6, not taken from ccr_word(). Each verb gets
        // alternate bytes of its own: ABR keeps those of the verb before.
        constexpr QspiCommand all{.instruction = 0xB7, .instruction_lines = L::two, .address_lines = L::four,
                                  .address_width = W::bits16, .alternate_lines = L::one, .alternate_width = W::bits24,
                                  .alternate = 0x00C0'FFEEUL, .dummy_cycles = 21, .data_lines = L::two};
        // DMODE 2, DCYC 21, ABSIZE 2, ABMODE 1, ADSIZE 1, ADMODE 3, IMODE 2
        constexpr uint32_t all_word = (2UL << 24) | (21UL << 18) | (2UL << 16) | (1UL << 14) | (1UL << 12) | (3UL << 10) |
                                      (2UL << 8) | 0xB7UL;
        bench().verdict("read(): the command word, FMODE 1; the length less one; the address; the alternate bytes",
                        Q::read(all, 0x4321, b, 13) == QspiStatus::ok && holds(all_word | (1UL << 26), 0x00C0'FFEEUL) &&
                            r().DLR == 12u && r().AR == 0x4321u);
        QspiCommand none = all;
        none.data_lines = L::none;
        none.alternate = 0x003C'A50FUL;
        constexpr uint32_t none_word = all_word & ~(3UL << 24);
        bench().verdict("command(): FMODE 0, no data",
                        Q::command(none, 0x0777) == QspiStatus::ok && holds(none_word, 0x003C'A50FUL) && r().AR == 0x0777u);
        QspiCommand out = all;
        out.dummy_cycles = 0;
        out.alternate = 0x55;
        constexpr uint32_t out_word = all_word & ~(31UL << 18);
        bench().verdict("write(): FMODE 0, and the length less one",
                        Q::write(out, 0x1111, b, 7) == QspiStatus::ok && holds(out_word, 0x55) && r().DLR == 6u &&
                            r().AR == 0x1111u);
        QspiCommand status = all;
        status.address_lines = L::none;
        status.alternate_lines = L::none;
        status.instruction_once = true;
        // Widths of skipped phases are zero.
        constexpr uint32_t status_word = (1UL << 28) | (2UL << 26) | (2UL << 24) | (21UL << 18) | (2UL << 8) | 0xB7UL;
        const bool polled = Q::poll(status, 0, 3, 0x0000'00F0UL, 0x0000'00F0UL, 0x0123, false, st) == QspiStatus::ok;
        bench().verdict("poll(): FMODE 2, SIOO, the length, the mask, the match, the interval, APMS with AND",
                        polled && r().CCR == status_word && r().DLR == 2u && r().PSMKR == 0xF0u && r().PSMAR == 0xF0u &&
                            r().PIR == 0x0123u && (r().CR & Cr::apms) != 0u && (r().CR & Cr::pmm) == 0u);
        bench().verdict("... and PMM for OR, down again for AND",
                        Q::poll(status, 0, 1, 1, 1, 1, true, st) == QspiStatus::ok && (r().CR & Cr::pmm) != 0u &&
                            Q::poll(status, 0, 1, 1, 1, 1, false, st) == QspiStatus::ok && (r().CR & Cr::pmm) == 0u);
        QspiCommand asked = all;
        // Bit 0 of the status is read on IO0, which the alternate bytes leave at
        // their last bit; the pull-up alone would take longer to raise it than the
        // dummy cycles last. Whichever byte goes last, its last bit is a one.
        asked.alternate = 0x0013'3457UL;
        bench().verdict("... with an address and alternate bytes",
                        Q::poll(asked, 0x0246, 1, 1, 1, 1, false, st) == QspiStatus::ok &&
                            holds(all_word | (2UL << 26), 0x0013'3457UL) && r().AR == 0x0246u);
        QspiCommand both = all;
        both.ddr = true;
        both.ddr_hold = true;
        bench().verdict("DDRM and DHHC",
                        Q::read(both, 0, b, 4) == QspiStatus::ok && r().CCR == (all_word | (1UL << 26) | (3UL << 30)));
        r().AR = 3u;   // under a read command this starts one: map() has it to stop first
        QspiCommand window = all;
        window.alternate = 0x0055'AA33UL;
        const bool open = Q::map(window);
        const uint32_t address = r().AR;
        bench().verdict("map(): FMODE 3, the alternate bytes, and an AR of 3 found before it put to 0 (ES0321 2.4.3)",
                        open && Q::mapped() && holds(all_word | (3UL << 26), 0x0055'AA33UL) && address == 0u);
        bench().verdict("unmap(), and the block takes commands again",
                        Q::unmap() && Q::command(none) == QspiStatus::ok && !Q::mapped());
        bench().verdict("no verb leaves a flag up", (r().SR & status_flags) == 0u);
        done();
    }

    // =============================================================================
    // d - an indirect read, counted
    // =============================================================================

    static void counted() {
        static uint8_t got[2u * fifo + 12u];
        bool ok = true, exact = true, clean = true;
        uint32_t first_bad = 0;
        for (const bool high : {true, false}) {
            (void)fresh(plain, high);
            const uint8_t level = high ? 0xFF : 0x00;
            for (uint32_t len = 1; len <= 2u * fifo + 5u; ++len) {
                std::fill(std::begin(got), std::end(got), uint8_t{0x5C});
                ok = ok && Q::read(probe, 0, got, len) == QspiStatus::ok;
                for (uint32_t i = 0; i < sizeof got; ++i) {
                    if (got[i] != (i < len ? level : 0x5C) && exact) {
                        exact = false;
                        first_bad = len;
                    }
                }
                clean = clean && !Q::busy() && Q::fifo_level() == 0u && (r().SR & status_flags) == 0u;
            }
        }
        if (!exact) {
            say("the first wrong length is ", first_bad);
        }
        bench().verdict("every length from one byte to twice the FIFO and five more completes", ok);
        bench().verdict("... gives the level of IO1 in that many bytes and touches no byte after them", exact);
        bench().verdict("... and leaves the block at rest: BUSY down, the FIFO empty, no flag", clean);

        // The same on two and four lines, whose bytes are the pulls'.
        bool lines_ok = true;
        for (const bool high : {true, false}) {
            (void)fresh(slowest, high);   // slow, so that the pulls have moved the lines when the data begins
            for (const L lines : {L::two, L::four}) {
                QspiCommand c = probe;
                c.data_lines = lines;
                c.dummy_cycles = 31;
                std::fill(std::begin(got), std::end(got), uint8_t{0x5C});
                lines_ok = lines_ok && Q::read(c, 0, got, 9) == QspiStatus::ok && got[9] == 0x5C;
                for (uint32_t i = 0; i < 9u; ++i) {
                    lines_ok = lines_ok && got[i] == (high ? 0xFF : 0x00);
                }
            }
        }
        if constexpr (Desk::has_flash) {
            say("two and four lines under the pulls: ", lines_ok ? "read as the pulls say" : "not as the pulls say",
                " (the board may hold IO2 and IO3, so it is not judged)");
        } else {
            bench().verdict("two and four lines are inputs in the data phase of a read: the pulls' levels", lines_ok);
        }
        done();
    }

    // =============================================================================
    // e - the FIFO in a read
    // =============================================================================

    static void read_fifo() {
        QspiConfig cfg = plain;
        cfg.prescaler = 31;   // a byte in 256 cycles of the core
        (void)fresh(cfg);
        begin(probe, Ccr::indirect_read, 0, 2u * fifo);
        bench().verdict("BUSY is up as soon as the command is started", Q::busy());
        const bool filled = wait([] { return Q::fifo_level() >= fifo; }, long_enough);
        pause(32u * 8u * 4u);   // four bytes' time
        const uint32_t sr = r().SR;
        bench().verdict("a read left alone fills the FIFO and parks: FLEVEL at its whole depth, BUSY up, TCF down",
                        filled && Sr::flevel.in(sr) == fifo && (sr & Sr::busy) != 0u && (sr & Sr::tcf) == 0u);
        const uint32_t w = r().DR;
        const uint32_t after_word = Q::fifo_level();
        const uint16_t h = load16(r().DR);
        const uint8_t b = load8(r().DR);
        bench().verdict("a word, a half-word, a byte of DR are what the pads gave",
                        w == 0xFFFF'FFFFUL && h == 0xFFFFu && b == 0xFFu);
        (void)after_word;
        // Four, two and one byte out of the whole; the rest counted by what
        // is left to come out.
        uint32_t out = 7;
        const bool all = wait(
            [&] {
                if (Q::fifo_level() != 0u) {
                    (void)load8(r().DR);
                    ++out;
                }
                return out == 2u * fifo;
            },
            long_enough);
        bench().verdict("they took four, two and one: as many bytes as asked for come out", all && idle_again());
        bench().verdict("... and not one more: the FIFO empty, TCF up", Q::fifo_level() == 0u && Q::transfer_complete());
        Q::clear_flags();
        bench().verdict("CTCF puts TCF down", !Q::transfer_complete());

        // FTF against FLEVEL in one read of SR, all the way up and all the way
        // down, for every threshold.
        bool up_right = true, down_right = true, saw_below = false;
        for (uint32_t threshold = 1; threshold <= fifo; ++threshold) {
            cfg.fifo_threshold = static_cast<uint8_t>(threshold);
            cfg.prescaler = 7;
            (void)Q::init(cfg);
            begin(probe, Ccr::indirect_read, 0, fifo);
            (void)wait(
                [&] {
                    const uint32_t s = r().SR;
                    const uint32_t level = Sr::flevel.in(s);
                    // Everything has arrived once the level is the whole
                    // length; from there FTF needs no threshold.
                    if (level < fifo) {
                        up_right = up_right && ((s & Sr::ftf) != 0u) == (level >= threshold);
                        saw_below = saw_below || (level != 0u && level < threshold);
                    }
                    return level == fifo;
                },
                long_enough);
            (void)wait([] { return Q::transfer_complete(); }, long_enough);
            for (uint32_t left = fifo; left != 0u; --left) {
                down_right = down_right && Q::fifo_threshold_reached() && Q::fifo_level() == left;
                (void)load8(r().DR);
            }
            down_right = down_right && !Q::fifo_threshold_reached() && idle_again();
        }
        bench().verdict("FTF is up when the FIFO holds the threshold or more, for every threshold", up_right);
        if (!saw_below) {
            say("this core never saw a level under the threshold");
        }
        bench().verdict("with everything received FTF stays up to the last byte, whatever the threshold (20.3.5)",
                        down_right);
        done();
    }

    // =============================================================================
    // f - the FIFO in a write
    // =============================================================================

    static void write_fifo() {
        // The first store starts the command and the first byte leaves the
        // FIFO only after the instruction and the address, 24 cycles of the
        // slowest CLK: 6144 of the core's, in which the FIFO is filled.
        bool counts = true, flag = true, waits = true, complete = true, early = false;
        for (const uint32_t threshold : std::array<uint32_t, 4>{1, 4, fifo - 1u, fifo}) {
            QspiConfig cfg = slowest;
            cfg.fifo_threshold = static_cast<uint8_t>(threshold);
            (void)fresh(cfg);
            begin(send, Ccr::indirect_write, 0x0101, fifo + 4u);
            waits = waits && !Q::busy() && Q::fifo_level() == 0u;
            const auto right = [&] {
                const uint32_t s = r().SR;
                const uint32_t free = fifo - Sr::flevel.in(s);
                return ((s & Sr::ftf) != 0u) == (free >= threshold);
            };
            const uint32_t t0 = Desk::cycles();
            for (uint32_t i = 0; i < fifo; ++i) {
                store8(r().DR, static_cast<uint8_t>(i));
                const uint32_t level = Q::fifo_level();
                if (Desk::cycles() - t0 < 20u * slow) {   // no byte is on the wire: 24 cycles, less four of margin
                    // Whether the first waits its turn in the FIFO or outside
                    // it the manual does not say.
                    counts = counts && (level == i + 1u || level == i);
                    early = early || level == i;
                }
                flag = flag && right();
            }
            waits = waits && Q::busy();
            (void)wait([&] { flag = flag && right(); return Q::fifo_level() + 4u <= fifo; }, long_enough);
            r().DR = 0x0403'0201UL;
            (void)wait([&] { flag = flag && right(); return Q::fifo_level() == 0u; }, long_enough);
            complete = complete && idle_again() && Q::transfer_complete();
            Q::clear_flags();
        }
        bench().verdict("a write waits for its first byte: nothing starts on CCR or AR, BUSY comes with DR", waits);
        bench().verdict("FLEVEL counts the bytes stored", counts);
        say("the first byte waits its turn ", early ? "outside the FIFO" : "in the FIFO");
        bench().verdict("FTF is up while the FIFO has room for the threshold or more", flag);
        bench().verdict("the whole length stored, the command ends: BUSY down, TCF up", complete);

        // A write starved: the block waits with BUSY up, and goes on.
        (void)fresh(plain);
        begin(send, Ccr::indirect_write, 0, 3);
        store8(r().DR, 1);
        pause(4u * 200u);   // 24 cycles of command and 8 of data at four cycles each, six times over
        const bool starved = Q::busy() && !Q::transfer_complete() && Q::fifo_level() == 0u;
        store16(r().DR, 0x0302);
        bench().verdict("a write short of bytes waits for them", starved && idle_again() && Q::transfer_complete());

        static uint8_t data[3u * fifo];
        bool ok = true;
        for (const uint32_t len : std::array<uint32_t, 7>{1, 3, 4, fifo - 1u, fifo, fifo + 1u, 3u * fifo}) {
            ok = ok && Q::write(send, 0, data, len) == QspiStatus::ok && !Q::busy() && (r().SR & status_flags) == 0u &&
                 Q::fifo_level() == 0u;
        }
        bench().verdict("write() of one byte to three times the FIFO completes and leaves the block at rest", ok);
        done();
    }

    // =============================================================================
    // g - the bits on the wires
    // =============================================================================

    static constexpr uint32_t most_cycles = 96;
    /// The lines in each half of each cycle: IO0 to IO3 in bits 0 to 3.
    struct Wire {
        uint8_t low[most_cycles];     // as they stood before the rising edge
        uint8_t high[most_cycles];    // ... before the falling one
        uint32_t cycles = 0;
        bool clear = true;            // every half was looked at twice or more
    };
    static inline Wire wire_{};

    static uint8_t lines_now() {
        return static_cast<uint8_t>((Io0::read() ? 1u : 0u) | (Io1::read() ? 2u : 0u) | (Io2::read() ? 4u : 0u) |
                                    (Io3::read() ? 8u : 0u));
    }

    /// Run `start` and read the pads until CLK rests. The lines are read before
    /// CLK, so the look that finds CLK moved may have seen them on the far side
    /// of the edge and is dropped; every one after it, to the next edge, saw
    /// this half cycle, and the last is what the far end samples. Two looks a
    /// half cycle are therefore the least that prove one. Interrupts are held off: 96 cycles of the slowest CLK are 0.15 ms at 170
    /// MHz.
    template <typename Start>
    static void record(Start start) {
        wire_ = {};
        [[maybe_unused]] typename C::Guard held;
        start();
        bool level = false;
        uint8_t before = 0;
        uint32_t looks = 2;   // CLK has been low since before the command
        uint32_t since = Desk::cycles();
        while (Desk::cycles() - since < 6u * slow) {
            const uint8_t now = lines_now();
            const bool high = Clk::read();
            if (high == level) {
                before = now;
                ++looks;
                continue;
            }
            since = Desk::cycles();
            wire_.clear = wire_.clear && looks >= 2u;
            if (high) {
                if (wire_.cycles < most_cycles) {
                    wire_.low[wire_.cycles] = before;
                }
            } else {
                if (wire_.cycles < most_cycles) {
                    wire_.high[wire_.cycles] = before;
                }
                ++wire_.cycles;
            }
            level = high;
            looks = 1;
        }
    }

    /// What the wires must carry, phase after phase, held against wire_.
    struct Reader {
        uint32_t at = 0;
        bool right = true;
        bool pull;

        void half(uint8_t seen, uint8_t want, uint8_t mask) { right = right && (seen & mask) == (want & mask); }

        /// `bits` of `value`, the most significant first, on `n` lines. On one
        /// line IO1 is an input, on one and two IO2 is driven low and IO3 high
        /// (20.3.4).
        void out(uint32_t n, uint32_t value, uint32_t bits, bool ddr) {
            const uint8_t mask = 0x0F;
            uint32_t left = bits;
            const auto next = [&] {
                left -= n;
                const uint32_t v = (value >> left) & ((1u << n) - 1u);
                return static_cast<uint8_t>(n == 4u ? v : v | 8u | (n == 1u && pull ? 2u : 0u));
            };
            while (left != 0u) {
                const uint8_t first = next();
                const uint8_t second = ddr ? next() : first;
                if (at < most_cycles) {
                    half(wire_.low[at], first, mask);
                    half(wire_.high[at], second, mask);
                }
                ++at;
            }
        }
        /// Dummy cycles, and data received, on `n` lines: those are inputs. The
        /// first few cycles are the pulls' to move the wire in.
        void in(uint32_t n, uint32_t cycles) {
            const uint8_t inputs = n == 4u ? 0x0F : n == 2u ? 0x03 : 0x02;
            const uint8_t held = n == 4u ? 0u : 0x0C;
            const uint8_t want = static_cast<uint8_t>((pull ? inputs : 0u) | (held & 8u));
            for (uint32_t i = 0; i < cycles; ++i, ++at) {
                if (at < most_cycles) {
                    // A board with a flash may hold IO2 and IO3 itself.
                    const uint8_t mask = static_cast<uint8_t>(held | (i >= 6u ? inputs & (Desk::has_flash ? 0x03 : 0x0F) : 0));
                    half(wire_.low[at], want, mask);
                    half(wire_.high[at], want, mask);
                }
            }
        }
        bool all() const { return right && at == wire_.cycles; }
    };

    static bool core_can_look() {
        // Two looks in half a cycle, 128 of the core's: an edge just after a
        // look, that look's successor, and one more.
        uint32_t worst = 0;
        {
            [[maybe_unused]] typename C::Guard held;
            for (uint8_t i = 0; i < 16u; ++i) {
                const uint32_t t0 = Desk::cycles();
                (void)lines_now();
                (void)Clk::read();
                worst = std::max(worst, Desk::cycles() - t0);
            }
        }
        say("one look at the wires takes ", worst, " cycles of the core, half a CLK is ", slow / 2u);
        return worst * 4u < slow;
    }

    struct Shape {
        const char* name;
        QspiCommand c;
        uint32_t address;
        bool reads;
    };

    static uint32_t line_count(L lines) { return lines == L::four ? 4u : static_cast<uint32_t>(lines); }

    static bool shape_right(const Shape& s, bool pull, bool instruction = true) {
        Reader rd{.pull = pull};
        if (instruction && s.c.instruction_lines != L::none) {
            rd.out(line_count(s.c.instruction_lines), s.c.instruction, 8, false);
        }
        if (s.c.address_lines != L::none) {
            rd.out(line_count(s.c.address_lines), s.address, 8u * width_bytes(s.c.address_width), s.c.ddr);
        }
        if (s.c.alternate_lines != L::none) {
            rd.out(line_count(s.c.alternate_lines), s.c.alternate, 8u * width_bytes(s.c.alternate_width), s.c.ddr);
        }
        if (s.reads) {
            rd.in(line_count(s.c.data_lines), s.c.dummy_cycles + phase_cycles(s.c.data_lines, 2, s.c.ddr));
        } else if (s.c.data_lines != L::none) {
            rd.out(line_count(s.c.data_lines), 0x96, 8, s.c.ddr);
            rd.out(line_count(s.c.data_lines), 0x3D, 8, s.c.ddr);
        }
        return wire_.clear && rd.all();
    }

    static void record_shape(const Shape& s) {
        record([&] {
            begin(s.c, s.reads ? Ccr::indirect_read : Ccr::indirect_write, s.address, 2);
            if (!s.reads && s.c.data_lines != L::none) {
                store16(r().DR, 0x3D96);   // 96h first: the byte at the bottom of DR
            }
        });
    }

    static void wires() {
        if (!core_can_look()) {
            bench().skip("this core cannot look at the wires often enough");
            return;
        }
        static constexpr Shape shapes[]{
            {"an instruction alone, on one line", {.instruction = 0xA6}, 0, false},
            {"... on two", {.instruction = 0xA6, .instruction_lines = L::two}, 0, false},
            {"... on four", {.instruction = 0xA6, .instruction_lines = L::four}, 0, false},
            {"an address of one byte", {.instruction = 0x9F, .address_lines = L::one, .address_width = W::bits8}, 0x000000C5, false},
            {"... of three, on two lines", {.instruction = 0x9F, .address_lines = L::two}, 0x00001BC5, false},
            {"... of four, on four", {.instruction = 0x9F, .address_lines = L::four, .address_width = W::bits32}, 0x00008BC5, false},
            {"an address with no instruction", {.instruction_lines = L::none, .address_lines = L::one, .address_width = W::bits16}, 0x8BC5, false},
            {"an alternate byte on one line", {.instruction = 0x21, .alternate_lines = L::one, .alternate = 0xD2}, 0, false},
            {"... after an address, on four", {.instruction = 0x21, .address_lines = L::one, .address_width = W::bits8, .alternate_lines = L::four, .alternate = 0xD2}, 0x37, false},
            {"two bytes sent on one line", {.instruction = 0x32, .address_lines = L::one, .address_width = W::bits16, .data_lines = L::one}, 0x1234, false},
            {"... on two", {.instruction = 0x32, .address_lines = L::one, .address_width = W::bits16, .data_lines = L::two}, 0x1234, false},
            {"... on four", {.instruction = 0x32, .address_lines = L::four, .address_width = W::bits16, .data_lines = L::four}, 0x1234, false},
            {"both edges: the address on one line, the instruction on one edge", {.instruction = 0x0D, .address_lines = L::one, .address_width = W::bits16, .ddr = true}, 0x6A35, false},
            {"... address and data on four, the hold bit set", {.instruction = 0xED, .address_lines = L::four, .address_width = W::bits16, .data_lines = L::four, .ddr = true, .ddr_hold = true}, 0x6A35, false},
            {"a read: ten dummy cycles and two bytes on one line", {.instruction = 0x0B, .address_lines = L::one, .address_width = W::bits16, .dummy_cycles = 10, .data_lines = L::one}, 0x7001, true},
            {"... on two", {.instruction = 0xBB, .address_lines = L::two, .address_width = W::bits16, .dummy_cycles = 10, .data_lines = L::two}, 0x7001, true},
            {"... on four", {.instruction = 0xEB, .address_lines = L::four, .address_width = W::bits16, .dummy_cycles = 10, .data_lines = L::four}, 0x7001, true},
            {"... on four, both edges", {.instruction = 0xED, .address_lines = L::four, .address_width = W::bits16, .dummy_cycles = 10, .data_lines = L::four, .ddr = true}, 0x7001, true},
        };
        bool right[std::size(shapes)];
        std::fill(std::begin(right), std::end(right), true);
        for (const bool high : {true, false}) {
            (void)fresh(slowest, high);
            for (size_t i = 0; i < std::size(shapes); ++i) {
                const Shape& s = shapes[i];
                record_shape(s);
                const bool ok = shape_right(s, high);
                if (!ok) {
                    say(wire_.cycles, " cycles seen of ", clocks(s.c, 2), wire_.clear ? "" : ", not looked at often enough");
                }
                right[i] = right[i] && ok;
                Q::clear_flags();
                (void)Q::abort();
                settle();
            }
        }
        for (size_t i = 0; i < std::size(shapes); ++i) {
            bench().verdict(shapes[i].name, right[i]);
        }

        // The order of an alternate field of more than a byte is nowhere in
        // the manual.
        static constexpr Shape wide{"", {.instruction = 0x21, .alternate_lines = L::four, .alternate_width = W::bits24,
                                         .alternate = 0x0012'3456UL}, 0, false};
        (void)fresh(slowest);
        record_shape(wide);
        say("three alternate bytes go out ", shape_right(wide, true) ? "the most significant first" : "in another order",
            " (not judged: the manual does not say)");

        // The instruction once (20.3.12): the second command after one write
        // of CCR has none.
        static constexpr Shape once{"", {.instruction = 0x9C, .address_lines = L::one, .address_width = W::bits16,
                                         .instruction_once = true}, 0x2468, false};
        record_shape(once);
        const bool first = shape_right(once, true);
        record([] { r().AR = 0x2468; });
        const bool second = shape_right(once, true, false);
        record_shape(once);
        const bool again = shape_right(once, true);
        bench().verdict("SIOO: the instruction goes with the first command after CCR is written, and only with it",
                        first && second && again);
        done();
    }

    // =============================================================================
    // h - NCS and CLK
    // =============================================================================

    /// The longest and the shortest a stretch can have been, in cycles: the
    /// event at each end came between two reads of the counter.
    struct Span {
        uint32_t longest = 0;
        uint32_t shortest = 0;
    };
    struct Edge {
        uint32_t before = 0;   // the counter before the last look without it
        uint32_t after = 0;    // ... after the first look with it
        bool came = false;
        uint32_t widest = 0;   // the longest from one look to the end of the next: nothing shorter was surely seen
    };
    template <typename Look>
    static Edge edge(Look look, uint32_t most = long_enough) {
        const uint32_t t0 = Desk::cycles();
        Edge e{.before = t0, .after = t0};
        for (;;) {
            const uint32_t t = Desk::cycles();
            const bool there = look();
            const uint32_t after = Desk::cycles();
            e.widest = std::max(e.widest, after - e.before);
            if (there) {
                return {e.before, after, true, e.widest};
            }
            e.before = t;
            if (after - t0 > most) {
                return {t, after, false, e.widest};
            }
            Desk::idle();
        }
    }
    static Span between(const Edge& from, const Edge& to) {
        const uint32_t least = to.before - from.after;
        return {to.after - from.before, static_cast<int32_t>(least) < 0 ? 0u : least};
    }

    static void select() {
        // With a flash on the wires these commands reach it: 05h, READ STATUS,
        // changes nothing in it.
        static constexpr QspiCommand status{.instruction = 0x05, .data_lines = L::one};
        bool selects = true, high_enough = true, rests = true, starts = true, modes = true;
        for (const bool mode3 : {false, true}) {
            for (const uint8_t cycles : {uint8_t{1}, uint8_t{3}, uint8_t{8}}) {
                QspiConfig cfg = slowest;
                cfg.cs_high_cycles = cycles;
                cfg.clock_mode3 = mode3;
                (void)fresh(cfg, true, true);
                rests = rests && Ncs::read() && Clk::read() == mode3;
                // A poll that never matches, its interval zero: one command
                // after another with nothing between them but CSHT + 1.
                r().PSMKR = 0x01;
                r().PSMAR = 0x02;
                r().PIR = 0;
                begin(Desk::has_flash ? status : probe_never, Ccr::status_polling, 0, 1);
                [[maybe_unused]] typename C::Guard held;
                Edge up = edge([] { return Ncs::read(); });
                for (uint8_t i = 0; i < 2u; ++i) {
                    const Edge down = edge([] { return !Ncs::read(); });
                    const Edge rise = first_rise(mode3);
                    const Span high = between(up, down);
                    selects = selects && up.came && down.came && rise.came;
                    high_enough = high_enough && high.longest >= cycles * slow;
                    // "NCS falls one CLK cycle before an operation first rising
                    // CLK edge", and one more is given for the look at each end
                    const Span lead = between(down, rise);
                    // (on a core that cannot have missed a half cycle of CLK).
                    starts = starts && lead.longest >= slow && (rise.widest >= slow / 2u || lead.shortest <= 2u * slow);
                    up = edge([] { return Ncs::read(); });
                }
                modes = modes && Q::abort();
                pause(2u * slow);
                modes = modes && Ncs::read() && Clk::read() == mode3;
            }
        }
        bench().verdict("at rest NCS is high and CLK at its mode's level: low in mode 0, high in mode 3", rests);
        bench().verdict("NCS falls and rises around every command", selects);
        bench().verdict("... high between two of them for the cycles asked for, 1, 3 and 8", high_enough);
        bench().verdict("NCS falls one cycle before the first rising edge of CLK", starts);
        bench().verdict("an abort raises NCS, and CLK goes back to its mode's level", modes);
        done();
    }
    static constexpr QspiCommand probe_never{.instruction = 0x05, .data_lines = L::one};
    static Edge first_rise(bool mode3) {
        if (mode3) {
            (void)edge([] { return !Clk::read(); });
        }
        return edge([] { return Clk::read(); });
    }

    // =============================================================================
    // i - how long a phase lasts
    // =============================================================================

    /// How long BUSY stood for a command begun by `start`.
    template <typename Start>
    static Span busy_for(Start start) {
        const uint32_t before = Desk::cycles();
        start();
        const Edge from{.before = before, .after = Desk::cycles(), .came = true};
        const Edge to = edge([] { return !Q::busy(); });
        return to.came ? between(from, to) : Span{0, ~0u};
    }

    static void durations() {
        // BUSY goes up at the start and down at the end of the command
        // (20.3.14). For n rising edges that is n cycles at the least, NCS
        // being low one before the first; at the most n + 1 to NCS's rise, the
        // CSHT + 1 the command before may leave to wait, 1 here, and two
        // cycles to and from the bus's clock.
        const auto judge = [](const char* name, const Span& s, uint32_t n, uint32_t period) {
            const bool ok = s.longest >= n * period && s.shortest <= (n + 4u) * period;
            bench().verdict(name, ok);
            if (!ok) {
                say(n, " cycles of ", period, ", and BUSY stood ", s.shortest, " to ", s.longest);
            }
        };
        (void)fresh(slowest);
        struct Row {
            const char* name;
            QspiCommand c;
            uint32_t bytes;
        };
        static constexpr Row rows[]{
            {"an instruction: 8 cycles on one line", {.instruction = 0x11}, 0},
            {"... 2 on four", {.instruction = 0x11, .instruction_lines = L::four}, 0},
            {"32 bits of address more", {.instruction = 0x11, .address_lines = L::one, .address_width = W::bits32}, 0},
            {"... on two lines", {.instruction = 0x11, .address_lines = L::two, .address_width = W::bits32}, 0},
            {"32 alternate bits more", {.instruction = 0x11, .alternate_lines = L::one, .alternate_width = W::bits32}, 0},
            {"31 dummy cycles and a byte", {.instruction = 0x11, .dummy_cycles = 31, .data_lines = L::one}, 1},
            {"the same on both edges: the dummy cycles whole, the byte in half", {.instruction = 0x11, .dummy_cycles = 31, .data_lines = L::one, .ddr = true}, 1},
            {"twelve bytes on one line", {.instruction = 0x11, .dummy_cycles = 1, .data_lines = L::one}, 12},
            {"... on four", {.instruction = 0x11, .dummy_cycles = 1, .data_lines = L::four}, 12},
        };
        for (const Row& row : rows) {
            const Span s = busy_for([&] { begin(row.c, row.bytes != 0u ? Ccr::indirect_read : Ccr::indirect_write, 0,
                                                std::max(row.bytes, uint32_t{1})); drain(row.bytes); });
            judge(row.name, s, clocks(row.c, row.bytes), slow);
        }
        // The divisor: one command of 40 cycles over three of them, one odd.
        for (const uint8_t prescaler : {uint8_t{255}, uint8_t{126}, uint8_t{63}}) {
            QspiConfig cfg = slowest;
            cfg.prescaler = prescaler;
            (void)Q::init(cfg);
            constexpr QspiCommand c{.instruction = 0x11, .address_lines = L::one, .address_width = W::bits32};
            judge(prescaler == 255u   ? "40 cycles at a 256th of the core's clock"
                  : prescaler == 126u ? "... at a 127th"
                                      : "... at a 64th",
                  busy_for([&] { begin(c, Ccr::indirect_write, 0, 1); }), 40, prescaler + 1u);
        }
        // The verbs, which wait to the end: never shorter than their command.
        (void)Q::init(slowest);
        uint8_t b[4] = {};
        constexpr QspiCommand c{.instruction = 0x11, .address_lines = L::one, .address_width = W::bits32};
        uint32_t t0 = Desk::cycles();
        (void)Q::command(c, 0);
        const uint32_t command_time = Desk::cycles() - t0;
        t0 = Desk::cycles();
        (void)Q::write(send, 0, b, 4);
        const uint32_t write_time = Desk::cycles() - t0;
        t0 = Desk::cycles();
        (void)Q::read(probe, 0, b, 4);
        const uint32_t read_time = Desk::cycles() - t0;
        bench().verdict("command(), write() and read() come back when their last bit has gone, no sooner",
                        command_time >= 40u * slow && write_time >= clocks(send, 4) * slow &&
                            read_time >= clocks(probe, 4) * slow);
        done();
    }
    /// The bytes of a read begun by hand taken out as they come, so that BUSY
    /// can fall.
    static void drain(uint32_t bytes) {
        for (; bytes != 0u; --bytes) {
            (void)wait([] { return Q::fifo_level() != 0u; }, long_enough);
            (void)load8(r().DR);
        }
    }

    // =============================================================================
    // j - the abort
    // =============================================================================

    static void aborts() {
        (void)fresh(plain);
        uint8_t b[6] = {};
        const auto next_right = [&] {
            std::fill(std::begin(b), std::end(b), uint8_t{0});
            return Q::read(probe, 0, b, 5) == QspiStatus::ok && b[0] == 0xFF && b[4] == 0xFF && b[5] == 0;
        };
        const auto at_rest = [] { return !Q::busy() && Q::fifo_level() == 0u && (r().CR & Cr::abort) == 0u; };

        begin(probe, Ccr::indirect_read, 0, 3u * fifo);
        const bool parked = wait([] { return Q::fifo_level() == fifo; }, long_enough);
        bench().verdict("a read parked on a full FIFO: abort() empties it, BUSY and ABORT down",
                        parked && Q::busy() && Q::abort() && at_rest());
        bench().verdict("... with no flag left, and the next read right", (r().SR & status_flags) == 0u && next_right());

        (void)Q::init(slowest);
        begin(probe, Ccr::indirect_read, 0, 4);
        pause(5u * slow);   // in the middle of the instruction
        const bool was = Q::busy();
        const uint32_t t0 = Desk::cycles();
        r().CR = r().CR | Cr::abort;
        const bool down = wait([] { return (r().CR & Cr::abort) == 0u && !Q::busy(); }, long_enough);
        const uint32_t took = Desk::cycles() - t0;
        bench().verdict("a command stopped half way, long before its 64 cycles",
                        was && down && took < 40u * slow);
        bench().verdict("the abort of a transfer sets TCF (20.5.3)", Q::transfer_complete());
        (void)Q::init(plain);
        bench().verdict("init() clears it; the next read is right", !Q::transfer_complete() && next_right());

        bench().verdict("abort() of a block at rest answers true and leaves it so",
                        Q::abort() && at_rest() && (r().SR & status_flags) == 0u && next_right());
        begin(send, Ccr::indirect_write, 0, 20);
        store8(r().DR, 1);
        store8(r().DR, 2);
        bench().verdict("a write short of its bytes is aborted too", Q::busy() && Q::abort() && at_rest() && next_right());

        // The verb whose bound is no time at all ends as a time-out, the block
        // at rest behind it.
        (void)Q::init(slowest);
        bench().verdict("a verb whose bound runs out answers timeout, and has stopped its command",
                        Q::command(QspiCommand{.instruction = 1}, 0, 2) == QspiStatus::timeout && at_rest() &&
                            Q::write(send, 0, b, 5, 2) == QspiStatus::timeout && at_rest() &&
                            Q::read(probe, 0, b, 5, 2) == QspiStatus::timeout && at_rest() &&
                            (r().SR & status_flags) == 0u);
        begin(QspiCommand{.instruction = 1}, Ccr::indirect_write, 0, 1);
        const bool ahead = Q::busy();
        bench().verdict("a verb begun with another command still going out waits for it, then sends its own",
                        ahead && Q::command(QspiCommand{.instruction = 2}) == QspiStatus::ok &&
                            (r().CCR & 0xFFu) == 2u && at_rest());
        // Longer than the FIFO, whose filling is a few stores and whose emptying,
        // at this CLK, is 8 cycles of it a byte.
        static uint8_t much[3u * fifo];
        const uint32_t w0 = Desk::cycles();
        const bool given_up = Q::write(send, 0, much, sizeof much, 2) == QspiStatus::timeout && at_rest();
        bench().verdict("... a write past the FIFO too, before a FIFO's worth has gone out",
                        given_up && Desk::cycles() - w0 < clocks(send, fifo) * slow);
        (void)Q::init(plain);
        bench().verdict("... the next one is right", next_right());

        begin(probe, Ccr::indirect_read, 0, 3u * fifo);
        Q::release();
        Q::clock(true);
        bench().verdict("release() under a command stops it first", !Q::busy() && !Q::enabled());
        done();
    }

    // =============================================================================
    // k - the transfer error
    // =============================================================================

    static void errors() {
        (void)fresh(plain);   // 64 KB
        constexpr uint32_t size = 0x1'0000;
        QspiCommand c = probe, w = send, e = send;
        c.address_width = w.address_width = e.address_width = W::bits24;
        e.data_lines = L::none;
        uint8_t b[16] = {};
        const auto rest = [] { return !Q::busy() && (r().SR & status_flags) == 0u && Q::fifo_level() == 0u; };
        bench().verdict("a read of the last 16 bytes is one", Q::read(c, size - 16u, b, 16) == QspiStatus::ok);
        bench().verdict("... one byte further on is a transfer error, and leaves the block at rest",
                        Q::read(c, size - 15u, b, 16) == QspiStatus::error && rest());
        bench().verdict("... and so is a read past the size", Q::read(c, size, b, 1) == QspiStatus::error && rest());
        bench().verdict("a write to the last byte is one; of two bytes there, an error",
                        Q::write(w, size - 1u, b, 1) == QspiStatus::ok &&
                            Q::write(w, size - 1u, b, 2) == QspiStatus::error && rest());
        static uint8_t many[3u * fifo];
        bench().verdict("... and one longer than the FIFO", Q::write(w, size, many, sizeof many) == QspiStatus::error && rest());
        bench().verdict("a command at the last address is one, at the next an error",
                        Q::command(e, size - 1u) == QspiStatus::ok && Q::command(e, size) == QspiStatus::error && rest());
        uint32_t st = 0;
        bench().verdict("a status poll past the size is an error",
                        Q::poll(c, size, 1, 1, 1, 1, false, st) == QspiStatus::error && rest());
        bench().verdict("a longer read takes a larger flash: the same, one address bit more",
                        Q::init(QspiConfig{.prescaler = 3, .fifo_threshold = 4, .address_bits = 17, .cs_high_cycles = 2}) &&
                            Q::read(c, size, b, 1) == QspiStatus::ok);
        // An error nobody has cleared. Where BUSY falls behind an error a verb
        // can find TEF up; where BUSY stays, the verb is refused before it looks.
        (void)Q::init(plain);
        const auto stands = [&] {
            begin(c, Ccr::indirect_read, size, 1);
            const bool up = wait([] { return Q::transfer_error(); }, long_enough);
            pause(4u * 64u);   // longer than the command would be
            return up && !Q::busy();
        };
        if (stands()) {
            const bool command_ok = Q::command(e, 0) == QspiStatus::ok;
            const bool write_ok = stands() && Q::write(w, 0, b, 4) == QspiStatus::ok;
            const bool read_ok = stands() && Q::read(c, 0, b, 4) == QspiStatus::ok;
            const bool poll_ok = stands() && Q::poll(bare_read, 0, 1, 0, 0, 1, false, st) == QspiStatus::ok;
            bench().verdict("a verb begun with TEF still up does not take it for its own error",
                            command_ok && write_ok && read_ok && poll_ok);
        } else {
            say("BUSY stays up after a transfer error: no verb can begin with TEF up");
        }
        // What AR holds from the command before, under one with no address.
        (void)Q::init(plain);
        (void)Q::command(e, size - 1u);
        const QspiStatus after = Q::read(bare_read, 0, b, 4);
        say("a read with no address, AR left at the last byte: ",
            after == QspiStatus::ok ? "it reads" : after == QspiStatus::error ? "a transfer error" : "neither",
            " (not judged: the manual does not say)");
        done();
    }

    // =============================================================================
    // l, m - status polling
    // =============================================================================

    static void polling() {
        struct Row {
            bool high;          // the byte read: FFh or 00h
            uint32_t mask, match;
            bool any, matches;
        };
        static constexpr Row rows[]{
            {true, 0x01, 0x01, false, true},   {true, 0x01, 0x00, false, false},  {false, 0x01, 0x00, false, true},
            {false, 0x01, 0x01, false, false},
            {true, 0x81, 0x81, false, true},   {true, 0x81, 0x01, false, false},   // AND: every bit asked for
            {true, 0x81, 0x01, true, true},    {true, 0x81, 0x00, true, false},    // OR: any one
            {true, 0x01, 0xFE | 0x01, false, true}, {false, 0xF0, 0x0F, false, true},   // a masked bit does not count
            {false, 0xF0, 0xF0, true, false},
        };
        bool truth = true, value = true, rest = true;
        for (const Row& row : rows) {
            (void)fresh(plain, row.high);
            uint32_t st = 0x5555'5555UL;
            // A hundred polls of 24 cycles at a quarter of the core's clock
            // are more than enough for one that matches.
            const QspiStatus s = Q::poll(bare_read, 0, 1, row.mask, row.match, 8, row.any, st, 2'000);
            truth = truth && s == (row.matches ? QspiStatus::ok : QspiStatus::timeout);
            value = value && st == (row.high ? 0xFFu : 0x00u);
            rest = rest && !Q::busy() && (r().SR & status_flags) == 0u;
        }
        bench().verdict("poll() ends on a match as the mask, AND and OR say, and only then", truth);
        bench().verdict("... hands back the status as it was read, the mask not in it", value);
        bench().verdict("... and leaves the block at rest", rest);
        (void)fresh(plain);
        bool wide = true;
        for (uint8_t bytes = 1; bytes <= 4u; ++bytes) {
            uint32_t st = 0;
            const uint32_t want = bytes == 4u ? 0xFFFF'FFFFUL : (1UL << (8u * bytes)) - 1u;
            wide = wide && Q::poll(probe, 0x20, bytes, want, want, 0, false, st) == QspiStatus::ok && st == want;
        }
        bench().verdict("one to four bytes, with an address and dummy cycles", wide);
        // One bit beyond the bytes read can never match a one.
        uint32_t st = 0;
        bench().verdict("two bytes read are not three", Q::poll(probe, 0, 2, 1UL << 16, 1UL << 16, 0, false, st, 2'000) ==
                                                            QspiStatus::timeout);
        // The status changes under the poll: the pull turned round.
        (void)fresh(plain, false);
        r().PSMKR = 0x80;
        r().PSMAR = 0x80;
        r().PIR = 4;
        r().CR = (r().CR & ~Cr::pmm) | Cr::apms;
        begin(bare_read, Ccr::status_polling, 0, 1);
        pause(4u * 24u * 10u);
        const bool standing = Q::busy() && !Q::status_match() && Q::fifo_level() == 0u && !Q::transfer_complete();
        claim(Desk::pull_up);
        const bool came = wait([] { return Q::status_match(); }, long_enough);
        bench().verdict("BUSY stays up from poll to poll, FLEVEL at zero, until the status changes; then SMF and BUSY down",
                        standing && came && idle_again());
        bench().verdict("... FTF says the status is there, until DR is read",
                        Q::fifo_threshold_reached() && (r().DR & 0x80u) != 0u && !Q::fifo_threshold_reached());
        // Taken for its own, the match would be followed by the verb's wait for
        // a BUSY that does not fall, seconds long.
        const bool up = Q::status_match();
        const uint32_t t0 = Desk::cycles();
        const bool ran_out = Q::poll(bare_read, 0, 1, 0x80, 0x00, 4, false, st, 200) == QspiStatus::timeout;
        bench().verdict("a poll begun with SMF still up does not take it for its own match",
                        up && ran_out && Desk::cycles() - t0 < long_enough);
        done();
    }

    static void interval() {
        // From one fall of NCS to the next: a command of 16 cycles and the
        // interval between two reads. The manual does not say from where it is
        // counted, so what is judged is the difference between two intervals.
        // With a flash on the wires the command is READ STATUS.
        static constexpr QspiCommand status{.instruction = 0x05, .data_lines = L::one};
        const auto period = [](uint16_t n) {
            (void)fresh(slowest, true, true);
            r().PSMKR = 0x01;
            r().PSMAR = 0x02;
            r().PIR = n;
            begin(status, Ccr::status_polling, 0, 1);
            (void)edge([] { return !Ncs::read(); });
            (void)edge([] { return Ncs::read(); });
            const Edge from = edge([] { return !Ncs::read(); });
            (void)edge([] { return Ncs::read(); });
            const Edge to = edge([] { return !Ncs::read(); });
            const Span s = from.came && to.came ? between(from, to) : Span{0, ~0u};
            (void)Q::abort();
            return s;
        };
        const Span near = period(20), far = period(100);
        say("from read to read at an interval of 20: ", near.shortest / slow, " to ", near.longest / slow, " cycles; of 100: ",
            far.shortest / slow, " to ", far.longest / slow);
        bench().verdict("an interval of 80 cycles more puts the reads 80 cycles further apart",
                        far.longest - near.shortest >= 80u * slow && far.shortest <= near.longest + 80u * slow);
        bench().verdict("... and one of 100 is no shorter than that", far.longest >= 100u * slow);

        // Without APMS a match is told and the polls go on (20.3.6).
        if constexpr (!Desk::has_flash) {
            (void)fresh(plain);
        } else {
            (void)fresh(plain, true, false);
        }
        r().PSMKR = 0x01;
        r().PSMAR = 0x01;
        r().PIR = 4;
        r().CR = r().CR & ~(Cr::apms | Cr::pmm);
        begin(bare_read, Ccr::status_polling, 0, 1);
        const bool one = wait([] { return Q::status_match(); }, long_enough);
        Q::clear_flags();
        const bool two = wait([] { return Q::status_match(); }, long_enough);
        bench().verdict("without APMS a match raises SMF, and the next read raises it again, BUSY up all along",
                        one && two && Q::busy());
        bench().verdict("... until an abort", Q::abort() && !Q::busy());
        done();
    }

    // =============================================================================
    // n - the interrupts
    // =============================================================================

    static void interrupts() {
        using Nv = typename C::Interrupts;
        uint8_t b[16] = {};
        (void)fresh(plain);
        const auto arm = [](const QspiEvents& e) {
            Q::interrupts({});
            Q::clear_flags();
            settle();
            Desk::clear_pending(Q::irq);
            forget();
            Q::interrupts(e);
        };
        Nv::enable(Q::irq);

        arm({});
        (void)Q::read(probe, 0, b, 16);
        settle();
        bench().verdict("with no enable the vector is never entered", entries_ == 0u);

        arm({.transfer_complete = true});
        const QspiStatus s = Q::read(probe, 0, b, 16);
        settle();
        bench().verdict("TCIE: a read enters the vector once, the body tells the end of the transfer and nothing else",
                        s == QspiStatus::ok && entries_ == 1u && (seen_ & ~saw_threshold) == saw_complete);
        bench().verdict("... and the read's bytes are whole, its flag taken by the handler", b[0] == 0xFF && b[15] == 0xFF);

        arm({.transfer_error = true});
        // By hand: a verb would wait for the flag this handler takes.
        begin(probe, Ccr::indirect_read, 0xFFFF, 2);
        settle();
        bench().verdict("TEIE: an access past the size enters it once and tells the error, and nothing else",
                        entries_ == 1u && (seen_ & ~saw_threshold) == saw_error);
        (void)Q::abort();

        arm({.status_match = true});
        uint32_t st = 0;
        r().PSMKR = 0x01;
        r().PSMAR = 0x01;
        r().PIR = 4;
        r().CR = (r().CR & ~Cr::pmm) | Cr::apms;
        begin(bare_read, Ccr::status_polling, 0, 1);
        const bool over = idle_again();
        settle();
        st = r().DR;
        bench().verdict("SMIE: a match enters it once and tells it", over && entries_ == 1u && (seen_ & saw_match) != 0u &&
                                                                         st == 0xFFu);

        // FTF is no flag to clear: the handler drains the FIFO, which is what
        // puts it down.
        serving_ = true;
        arm({.fifo_threshold = true});
        begin(probe, Ccr::indirect_read, 0, 2u * fifo + 3u);
        const bool drained = wait([] { return drained_ == 2u * fifo + 3u; }, long_enough);
        const bool ended = idle_again();
        Q::interrupts({});
        settle();
        serving_ = false;
        bench().verdict("FTIE: a handler that drains the FIFO takes a whole read, to the last byte under the threshold",
                        drained && ended && drained_ == 2u * fifo + 3u && (seen_ & saw_threshold) != 0u);

        const uint32_t cr = r().CR;
        Q::interrupts({.timeout = true, .status_match = true, .fifo_threshold = true, .transfer_complete = true,
                       .transfer_error = true});
        const uint32_t all = r().CR;
        Q::interrupts({.timeout = true});
        const uint32_t one = r().CR;
        Q::interrupts({});
        bench().verdict("interrupts() writes the five enables and no other bit of CR",
                        (cr & 0x001F'0000UL) == 0u && all == (cr | 0x001F'0000UL) && one == (cr | 0x0010'0000UL) &&
                            r().CR == cr);
        Nv::disable(Q::irq);
        done();
    }

    // =============================================================================
    // o - the window
    // =============================================================================

    static void mapped() {
        if (!C::window_facts.known) {
            (void)fresh(plain);
            bench().verdict("map() refuses where the window's place is not known", !Q::map(probe) && Q::window() == nullptr);
            done();
            return;
        }
        const volatile uint8_t* const w = Q::window();
        bool right = true, stands = true, quiet = true, closed = true;
        for (const bool high : {true, false}) {
            (void)fresh(plain, high);
            const uint32_t want = high ? 0xFFFF'FFFFUL : 0u;
            const bool open = Q::map(probe);
            quiet = quiet && open && !Q::busy();
            right = right && Desk::load32(w + 0x1000) == want && Desk::load32(w + 0x1004) == want &&
                    Desk::load16(w + 0x1008) == (want & 0xFFFFu) && Desk::load8(w + 0x100A) == (want & 0xFFu) &&
                    Desk::load8(w + 0x20) == (want & 0xFFu) && Desk::load32(w + 0xFFFC) == want;
            stands = stands && Q::busy() && Q::fifo_level() == 0u && Q::mapped();
            closed = closed && Q::unmap() && !Q::busy();
            uint8_t b[3] = {0x5C, 0x5C, 0x5C};
            closed = closed && Q::read(probe, 0, b, 2) == QspiStatus::ok && b[0] == (want & 0xFFu) && b[2] == 0x5C;
        }
        bench().verdict("map() starts nothing: BUSY is down until the first load", quiet);
        bench().verdict("words, half-words and bytes loaded in a row, and from another place, are what IO1 says", right);
        bench().verdict("BUSY stands after a load, the block reading ahead, FLEVEL at zero (20.3.7, 20.5.3)", stands);
        bench().verdict("unmap() ends it, and an indirect read is right again", closed);
        // Opened, closed, opened: no indirect command between.
        (void)fresh(plain);
        const bool twice = Q::map(probe) && Desk::load8(w + 3) == 0xFF && Q::unmap() && Q::map(probe) &&
                           Desk::load8(w + 5) == 0xFF && Q::map(probe) && Desk::load8(w + 7) == 0xFF && Q::unmap();
        bench().verdict("the window opened again, and opened over an open one", twice);
        // AR follows the bus while the window is open: behind a load whose address
        // ends in 11b it would let the next window in with both bits set.
        bool cleared = true;
        for (const bool closed_first : {true, false}) {
            cleared = cleared && Q::map(probe) && Desk::load8(w + 7) == 0xFF;
            say("AR behind a load at 7 holds ", r().AR);
            cleared = cleared && (!closed_first || Q::unmap()) && Q::map(probe) && r().AR == 0u &&
                      Desk::load8(w + 9) == 0xFF;
        }
        bench().verdict("... each time with AR at 0 before the first load (ES0321 2.4.3)", cleared && Q::unmap());
        // A bound of no looks at all: the abort is asked for and not waited for.
        uint8_t one = 0;
        const bool indirect = Q::read(probe, 0, &one, 1) == QspiStatus::ok && !Q::mapped();
        bench().verdict("map() whose abort is not seen to end answers false and opens nothing",
                        indirect && !Q::map(probe, 0) && !Q::mapped() && idle_again() && Q::map(probe) && Q::unmap());
        done();
    }

    // =============================================================================
    // p - the cost
    // =============================================================================

    static void cost() {
        static uint8_t many[256];
        QspiConfig cfg = plain;
        const auto time = [](auto work) {
            const uint32_t t0 = Desk::cycles();
            work();
            return Desk::cycles() - t0;
        };
        for (const uint8_t prescaler : {uint8_t{0}, uint8_t{1}, uint8_t{3}}) {
            cfg.prescaler = prescaler;
            (void)fresh(cfg);
            QspiCommand in = probe, out = send;
            for (const L lines : {L::one, L::four}) {
                in.data_lines = out.data_lines = lines;
                const uint32_t read = time([&] { (void)Q::read(in, 0, many, sizeof many); });
                const uint32_t write = time([&] { (void)Q::write(out, 0, many, sizeof many); });
                const uint32_t p = prescaler + 1u;
                say("256 bytes at 1/", p, " of the core's clock on ", line_count(lines), " lines: read ", read,
                    " cycles (the wire ", clocks(in, 256) * p, "), write ", write, " (", clocks(out, 256) * p, ")");
            }
        }
        (void)fresh(plain);
        say("a command of one byte: ", time([] { (void)Q::command(QspiCommand{.instruction = 0x11}); }),
            " cycles (the wire ", 8u * 4u, ")");
        done();
    }

    // =============================================================================
    // r to u - the flash
    // =============================================================================

    static constexpr QspiCommand write_enable{.instruction = 0x06};
    static constexpr QspiCommand write_disable{.instruction = 0x04};
    static constexpr QspiCommand read_status{.instruction = 0x05, .data_lines = L::one};
    static constexpr QspiCommand read_id{.instruction = 0x9E, .data_lines = L::one};
    static constexpr QspiCommand read_table{.instruction = 0x5A, .address_lines = L::one, .dummy_cycles = 8, .data_lines = L::one};
    static constexpr QspiCommand reset_enable{.instruction = 0x66};
    static constexpr QspiCommand reset_memory{.instruction = 0x99};
    static constexpr QspiCommand erase{.instruction = 0x20, .address_lines = L::one};
    static constexpr QspiCommand page_program{.instruction = 0x02, .address_lines = L::one, .data_lines = L::one};
    static constexpr QspiCommand read_slow{.instruction = 0x03, .address_lines = L::one, .data_lines = L::one};
    static constexpr QspiCommand read_fast{.instruction = 0x0B, .address_lines = L::one, .dummy_cycles = 8, .data_lines = L::one};
    static constexpr QspiCommand read_quad{.instruction = 0xEB, .address_lines = L::four, .dummy_cycles = 10, .data_lines = L::four};

    static constexpr uint32_t region_bytes = 4096;
    static uint8_t* buffer() {
        static uint8_t bytes[region_bytes];
        return bytes;
    }
    static uint8_t pattern(uint32_t i) { return static_cast<uint8_t>(word(i / 4u) >> (8u * (i % 4u))); }
    static bool region_right() {
        for (uint32_t i = 0; i < region_bytes; ++i) {
            if (buffer()[i] != pattern(i)) {
                say("byte ", i, " is ", hex(buffer()[i]), ", not ", hex(pattern(i)));
                return false;
            }
        }
        return true;
    }

    /// The flash reset by its own commands, so that no letter depends on the
    /// one before, the block at `hz` or under.
    static bool flash_up(uint32_t hz, bool shift = false) {
        const uint8_t prescaler = qspi_prescaler_for(Desk::Clock::hz, hz);
        const QspiConfig cfg{.prescaler = prescaler,
                             .sample_shift = shift,
                             .fifo_threshold = 4,
                             .address_bits = qspi_address_bits(Desk::flash_bytes),
                             .cs_high_cycles = qspi_cs_high_cycles_for(qspi_clock_hz(Desk::Clock::hz, prescaler),
                                                                       Desk::flash_deselect_ns)};
        const bool up = fresh(cfg, true, true) && Q::command(reset_enable) == QspiStatus::ok &&
                        Q::command(reset_memory) == QspiStatus::ok;
        pause(us(100));
        return up;
    }
    static uint8_t flash_status() {
        uint8_t v = 0xFF;
        (void)Q::read(read_status, 0, &v, 1);
        return v;
    }
    /// Until the flash's write in progress bit is down, by the block's own
    /// polling. A poll of the verb is a read of SR, a cycle or more: the bound
    /// is the longest time in cycles.
    static bool flash_ready(uint32_t longest_us, uint32_t& last) {
        return Q::poll(read_status, 0, 1, 0x01, 0x00, 16, false, last, us(longest_us)) == QspiStatus::ok;
    }

    static void identity() {
        bench().verdict("the flash reset by its two commands", flash_up(Desk::flash_hz));
        uint8_t id[20] = {}, again[20] = {};
        const bool read = Q::read(read_id, 0, id, sizeof id) == QspiStatus::ok &&
                          Q::read(read_id, 0, again, sizeof again) == QspiStatus::ok;
        say("identity ", hex(id[0]), " ", hex(id[1]), " ", hex(id[2]), " ", hex(id[3]));
        bench().verdict("its identity: a maker, a type, and the size as a power of two",
                        read && id[0] != 0x00u && id[0] != 0xFFu && id[2] < 32u &&
                            (uint64_t{1} << (id[2] & 31u)) == Desk::flash_bytes);
        bench().verdict("... the same twenty bytes twice", std::equal(std::begin(id), std::end(id), std::begin(again)));
        uint8_t table[8] = {};
        bench().verdict("the discovery table begins with SFDP: an address and eight dummy cycles",
                        Q::read(read_table, 0, table, 8) == QspiStatus::ok && table[0] == 'S' && table[1] == 'F' &&
                            table[2] == 'D' && table[3] == 'P');
        uint8_t from_two[4] = {};
        bench().verdict("... and from its third byte with DP",
                        Q::read(read_table, 2, from_two, 4) == QspiStatus::ok && from_two[0] == 'D' && from_two[1] == 'P');
        const bool set = Q::command(write_enable) == QspiStatus::ok && (flash_status() & 0x03u) == 0x02u;
        const bool gone = Q::command(write_disable) == QspiStatus::ok && (flash_status() & 0x03u) == 0x00u;
        bench().verdict("a command of one phase does its work: the write enable latch set, and cleared", set && gone);
        done();
    }

    /// The region holding the pattern: letters t and u look first and write
    /// only where it is not there.
    static bool prepare() {
        if (Q::read(read_fast, Desk::flash_region, buffer(), region_bytes) == QspiStatus::ok) {
            bool there = true;
            for (uint32_t i = 0; i < region_bytes; ++i) {
                there = there && buffer()[i] == pattern(i);
            }
            if (there) {
                return true;
            }
        }
        uint32_t last = 0;
        bool ok = Q::command(write_enable) == QspiStatus::ok && Q::command(erase, Desk::flash_region) == QspiStatus::ok &&
                  flash_ready(Desk::flash_erase_us, last);
        for (uint32_t at = 0; ok && at < region_bytes; at += 256u) {
            ok = program_page(at);
        }
        return ok;
    }
    static bool program_page(uint32_t at) {
        uint8_t page[256];
        for (uint32_t i = 0; i < sizeof page; ++i) {
            page[i] = pattern(at + i);
        }
        uint32_t last = 0;
        return Q::command(write_enable) == QspiStatus::ok &&
               Q::write(page_program, Desk::flash_region + at, page, sizeof page) == QspiStatus::ok &&
               flash_ready(Desk::flash_page_us, last);
    }

    static void program() {
        (void)flash_up(Desk::flash_hz);
        uint32_t last = 0xFF;
        const bool enabled = Q::command(write_enable) == QspiStatus::ok;
        const uint32_t t0 = Desk::cycles();
        const bool sent = Q::command(erase, Desk::flash_region) == QspiStatus::ok;
        const bool working = (flash_status() & 0x01u) != 0u;
        const bool erased = flash_ready(Desk::flash_erase_us, last);
        const uint32_t took = Desk::cycles() - t0;
        say("the subsector erased in ", took / us(1), " us");
        bench().verdict("an erase, a command with an address: the flash goes to work", enabled && sent && working);
        bench().verdict("... and poll() sees the end of it, the status read last with it", erased && (last & 0x01u) == 0u);
        bool blank = Q::read(read_fast, Desk::flash_region, buffer(), region_bytes) == QspiStatus::ok;
        for (uint32_t i = 0; i < region_bytes; ++i) {
            blank = blank && buffer()[i] == 0xFFu;
        }
        bench().verdict("every byte of the subsector reads FFh", blank);
        bool written = true;
        for (uint32_t at = 0; at < region_bytes; at += 256u) {
            written = written && program_page(at);
        }
        bench().verdict("sixteen pages of 256 bytes written, each waited for", written);
        std::fill_n(buffer(), region_bytes, uint8_t{0});
        bench().verdict("... and read back, byte for byte",
                        Q::read(read_fast, Desk::flash_region, buffer(), region_bytes) == QspiStatus::ok && region_right());
        bench().verdict("the latch went down with the last write", (flash_status() & 0x03u) == 0u);
        done();
    }

    static void reads() {
        bool ready = flash_up(Desk::flash_hz) && prepare();
        bench().verdict("the subsector holds the pattern", ready);
        struct Row {
            const char* name;
            QspiCommand c;
            uint32_t hz;
            bool shift;
        };
        static constexpr Row rows[]{
            {"READ, one line, no dummy cycle", read_slow, Desk::flash_read_hz, false},
            {"FAST READ, one line", read_fast, Desk::flash_hz, false},
            {"the data on two lines", {.instruction = 0x3B, .address_lines = L::one, .dummy_cycles = 8, .data_lines = L::two}, Desk::flash_hz, false},
            {"the data on four", {.instruction = 0x6B, .address_lines = L::one, .dummy_cycles = 8, .data_lines = L::four}, Desk::flash_hz, false},
            {"address and data on two", {.instruction = 0xBB, .address_lines = L::two, .dummy_cycles = 8, .data_lines = L::two}, Desk::flash_hz, false},
            {"address and data on four", read_quad, Desk::flash_hz, false},
            {"FAST READ sampled half a cycle later, at an eighth of the rate", read_fast, Desk::flash_hz / 8u, true},
        };
        for (const Row& row : rows) {
            ready = flash_up(row.hz, row.shift);
            std::fill_n(buffer(), region_bytes, uint8_t{0});
            const uint32_t t0 = Desk::cycles();
            const QspiStatus s = Q::read(row.c, Desk::flash_region, buffer(), region_bytes);
            const uint32_t took = Desk::cycles() - t0;
            bench().verdict(row.name, ready && s == QspiStatus::ok && region_right());
            say("4 KB in ", took / us(1), " us, the wire ",
                clocks(row.c, region_bytes) * (qspi_prescaler_for(Desk::Clock::hz, row.hz) + 1u) / us(1));
        }
        // From every place in a word, lengths of every remainder.
        (void)flash_up(Desk::flash_hz);
        bool odd = true;
        for (uint32_t at = 1; at < 40u; at += 3u) {
            const uint32_t len = at + 2u;
            std::fill_n(buffer(), 64, uint8_t{0x5C});
            odd = odd && Q::read(read_quad, Desk::flash_region + at, buffer(), len) == QspiStatus::ok && buffer()[len] == 0x5C;
            for (uint32_t i = 0; i < len; ++i) {
                odd = odd && buffer()[i] == pattern(at + i);
            }
        }
        bench().verdict("reads of any length from any address", odd);

        static constexpr Row both[]{
            {"both edges, one line", {.instruction = 0x0D, .address_lines = L::one, .dummy_cycles = 6, .data_lines = L::one, .ddr = true}, Desk::flash_hz / 4u, false},
            {"both edges, four lines", {.instruction = 0xED, .address_lines = L::four, .dummy_cycles = 8, .data_lines = L::four, .ddr = true}, Desk::flash_hz / 4u, false},
        };
        for (const Row& row : both) {
            (void)flash_up(row.hz);
            std::fill_n(buffer(), 64, uint8_t{0});
            bool same = Q::read(row.c, Desk::flash_region, buffer(), 64) == QspiStatus::ok;
            for (uint32_t i = 0; i < 64u; ++i) {
                same = same && buffer()[i] == pattern(i);
            }
            if constexpr (Desk::flash_ddr_known) {
                bench().verdict(row.name, same);
            } else {
                say(row.name, ": ", same ? "the same bytes" : "other bytes", " (not judged: the flash's dummy cycles are assumed)");
            }
        }
        done();
    }

    static void flash_window() {
        bench().verdict("the subsector holds the pattern", flash_up(Desk::flash_hz) && prepare());
        const volatile uint8_t* const at = Q::window() + Desk::flash_region;
        const auto word_at = [](uint32_t i) {
            return static_cast<uint32_t>(pattern(i)) | (static_cast<uint32_t>(pattern(i + 1u)) << 8) |
                   (static_cast<uint32_t>(pattern(i + 2u)) << 16) | (static_cast<uint32_t>(pattern(i + 3u)) << 24);
        };
        bool bytes = Q::map(read_quad), halves = true, words = true, jumps = true;
        for (uint32_t i = 0; i < region_bytes; ++i) {
            bytes = bytes && Desk::load8(at + i) == pattern(i);
        }
        for (uint32_t i = 0; i < region_bytes; i += 2u) {
            halves = halves && Desk::load16(at + i) == (word_at(i) & 0xFFFFu);
        }
        const uint32_t t0 = Desk::cycles();
        for (uint32_t i = 0; i < region_bytes; i += 4u) {
            words = words && Desk::load32(at + i) == word_at(i);
        }
        const uint32_t took = Desk::cycles() - t0;
        for (uint32_t i = 0; i < 256u; ++i) {
            const uint32_t to = (word(i) % (region_bytes / 4u)) * 4u;
            jumps = jumps && Desk::load32(at + to) == word_at(to);
        }
        say("4 KB loaded and compared in words: ", took / us(1), " us");
        bench().verdict("every byte of the subsector through the window", bytes);
        bench().verdict("... by half-words, and by words", halves && words);
        bench().verdict("... and 256 words from anywhere", jumps);
        bench().verdict("the last word of the flash", Desk::load32(at + region_bytes - 4u) == word_at(region_bytes - 4u));
        const bool closed = Q::unmap();
        std::fill_n(buffer(), region_bytes, uint8_t{0});
        bench().verdict("closed, and read again a command at a time",
                        closed && Q::read(read_fast, Desk::flash_region, buffer(), region_bytes) == QspiStatus::ok &&
                            region_right());
        done();
    }
};

} // namespace brio
