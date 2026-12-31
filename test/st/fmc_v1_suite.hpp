/*
 * fmc_v1_suite.hpp
 *
 * The test suite of ST's flexible memory controller, versions 1 and 2
 * (brio/st/fmc_v1.hpp): one set of letters for every chip that carries the
 * block, and for its model on a PC. It judges the driver against the block's
 * description, the manual's (RM0090 chapter 37, whose text is RM0386's
 * chapter 12 for version 2; section numbers below are RM0090's) and the
 * registers' (brio/st/regs/fmc_v1.hpp and fmc_v2.hpp), and nothing else: not the
 * core that runs it, nor how much margin the memory has.
 *
 * WHAT IT NEEDS. An SDRAM on one of the two SDRAM banks, with nothing in it
 * that matters: every letter writes over it. Nothing on the static banks,
 * whose registers are written and read back and whose windows are never touched.
 *
 * THE DESK is the type the suite is a template over, everything that is not
 * the block:
 *
 *     struct Desk {
 *         using Chip = ...;                  // the chip's table (FmcV1Chip)
 *         using Clock = ...;                 // with its hz, HCLK
 *         static constexpr uint8_t bank = ...;                  // the memory's: 1 or 2
 *         static constexpr SdramConfig config{...};             // at HCLK/2, or whatever it runs at
 *         static constexpr SdramTiming timing{...};
 *         static constexpr SdramInit boot{...};                 // with the refresh count
 *         static constexpr uint32_t array_bytes = ...;          // how much of it letter f writes
 *         static constexpr uint32_t hold_ms = ...;              // longer than cells hold alone
 *         static void pads();                                   // handed to the block
 *         static bool clock_level();                            // SDCLK's pad, now
 *         static uint8_t load8(const volatile uint8_t* at);     // an access of each width
 *         static uint16_t load16(const volatile uint16_t* at);
 *         static uint32_t load32(const volatile uint32_t* at);
 *         static void store8(volatile uint8_t* at, uint8_t v);  // ... store16, store32
 *         static bool copy(const volatile uint32_t* from, volatile uint32_t* to, uint32_t words);
 *                                            // by another bus master; false if there is none
 *         static uint32_t cycles();          // a counter at Clock::hz
 *         static void idle();                // one turn of a wait with no register in it
 *         using Console = ...;               // where print() goes
 *         static inline ... bench;           // a TestBench, or anything with its verdicts' verbs
 *     };
 *     using Suite = brio::FmcV1Suite<Desk>;
 *
 * The program calls Suite::note_reset() first thing in main(), Suite::letters()
 * once, and binds Suite::isr() to the block's vector.
 *
 * READS ARE MASKED. On version 1's parts an interrupt taken during a CPU read
 * of the SDRAM may corrupt it (ES0206 2.3.5), so every read that is judged runs
 * under the chip's Guard, a kilobyte at a time.
 *
 * NO VERDICT DEPENDS ON THE CORE. What a timing field does is measured as the
 * difference between two runs of one loop that differ in that field alone:
 * whatever the core adds is in both.
 */

#pragma once

#include <stdint.h>

#include <algorithm>
#include <array>

#include "st/fmc_v1.hpp"
#include "util/print.hpp"
#include "util/register.hpp"

#include "suite_tools.hpp"

namespace brio {

template <typename Desk>
class FmcV1Suite : SuiteTools<Desk> {
    using Tools = SuiteTools<Desk>;
    using Tools::pause;
    using Tools::say;
    using Tools::us;
    using Tools::wait;
    using Tools::word;

    using C = typename Desk::Chip;
    using F = FmcV1<C>;
    using S = FmcV1Sdram<C, Desk::bank>;
    using Regs = typename C::Regs;
    using Word = typename C::Word;
    using Bcr1 = typename Regs::Bcr1;
    using Bcr = typename Regs::Bcr;
    using Btr = typename Regs::Btr;
    using Bwtr = typename Regs::Bwtr;
    using Sdcr = typename Regs::Sdcr;
    using Sdtr = typename Regs::Sdtr;
    using Sdcmr = typename Regs::Sdcmr;
    using Sdrtr = typename Regs::Sdrtr;
    using Sdsr = typename Regs::Sdsr;

    static auto& bench() { return Desk::bench; }
    static auto& r() { return F::regs(); }

    static constexpr uint32_t size = sdram_capacity_bytes(Desk::config);
    static constexpr uint32_t row_bytes = (uint32_t{1} << sdram_column_bits(Desk::config.columns)) *
                                          sdram_width_bytes(Desk::config.width);
    static constexpr uint8_t own = Desk::bank - 1u;

public:
    FmcV1Suite() = delete;

    static void letters() {
        auto& b = Desk::bench;
        b.letter('a', "the reset state, and the block's reset", registers);
        b.letter('b', "what the driver refuses, and that a refusal writes nothing", refusals);
        b.letter('c', "what each member of a configuration writes", fields);
        b.letter('d', "the SDRAM brought up, in one verb and command by command", sequence);
        b.letter('e', "the data lines, the address lines, the byte lanes", lines);
        b.letter('f', "the array in three access widths", array);
        b.letter('g', "the contents held by the refresh", held);
        b.letter('h', "the refresh rate: how much of the bus it takes", refresh_share);
        b.letter('i', "the refresh error: the flag, the interrupt, the clearing", refresh_error);
        b.letter('j', "TRP and TRCD, measured in cycles of the memory clock", row_times);
        b.letter('k', "self-refresh and power-down, and the ways out", low_power);
        b.letter('l', "the memory clock stopped, and the block in reset", clock_off);
        b.letter('m', "a block moved through the window by another master", copied);
        b.letter('n', "the static banks' registers, and the two tasks over them", static_banks);
        b.letter('o', "what the memory costs the core, printed", cost);
    }

    /// Look at the registers before the program has touched the block, for
    /// letter a. The gate is found closed, opened for the look and left as found.
    static void note_reset() {
        gate_at_start_ = F::clock();
        F::clock(true);
        snapshot(at_start_);
        F::clock(gate_at_start_);
    }

    /// The body for the block's vector.
    static void isr() {
        entries_ = entries_ + 1u;
        if (S::refresh_isr()) {
            served_ = served_ + 1u;
        }
    }

private:
    static constexpr uint32_t words_in_block = Regs::block.size / 4u;
    using Snapshot = std::array<uint32_t, words_in_block>;

    static inline bool gate_at_start_ = false;
    static inline Snapshot at_start_{};
    static inline volatile uint32_t entries_ = 0;
    static inline volatile uint32_t served_ = 0;

    // ---- the registers as a whole ----------------------------------------------------

    static Word& at_offset(uint32_t offset) { return *(reinterpret_cast<Word*>(&r()) + offset / 4u); }

    /// Every register the description has, each at its place in the block.
    template <typename Fn>
    static void each_register(Fn fn) {
        for (const Register& reg : Regs::registers) {
            for (uint8_t i = 0; i < reg.repeat.count; ++i) {
                fn(reg, static_cast<uint32_t>(reg.offset + uint32_t{i} * reg.repeat.stride));
            }
        }
    }
    static void snapshot(Snapshot& s) {
        each_register([&](const Register&, uint32_t offset) { s[offset / 4u] = at_offset(offset); });
    }
    /// How many registers of `s` do not hold their reset value.
    static uint32_t moved(const Snapshot& s, bool tell) {
        uint32_t n = 0;
        each_register([&](const Register& reg, uint32_t offset) {
            if (s[offset / 4u] != reg.reset) {
                ++n;
                if (tell) {
                    say(reg.name, " at ", hex(offset), " holds ", hex(s[offset / 4u]), ", not ", hex(reg.reset));
                }
            }
        });
        return n;
    }

    // ---- the memory brought up -------------------------------------------------------

    static constexpr SdramConfig with(SdramClock clock) {
        SdramConfig c = Desk::config;
        c.clock = clock;
        return c;
    }
    static bool bring_up(const SdramConfig& c = Desk::config, const SdramTiming& t = Desk::timing,
                         uint32_t refresh = Desk::boot.refresh_count) {
        Desk::pads();
        F::reset();
        SdramInit init = Desk::boot;
        init.refresh_count = static_cast<uint16_t>(refresh);
        return S::initialize(typename Desk::Clock{}, c, t, init);
    }
    /// Between letters: the memory as a program has it, no interrupt of ours.
    static void done() {
        F::disable_interrupt();
        (void)bring_up();
    }

    static volatile uint32_t* w32(uint32_t byte) { return S::template at<uint32_t>(byte); }
    static volatile uint16_t* w16(uint32_t byte) { return S::template at<uint16_t>(byte); }
    static volatile uint8_t* w8(uint32_t byte) { return S::template at<uint8_t>(byte); }

    /// The pattern's word `i` of a letter's `seed`, and the narrower pieces of it
    /// as the bus lays them out, the low byte first.
    static uint32_t pattern(uint32_t i, uint32_t seed) { return word(i) ^ (seed * 0x0101'0101u); }
    static uint8_t pattern8(uint32_t byte, uint32_t seed) {
        return static_cast<uint8_t>(pattern(byte / 4u, seed) >> (8u * (byte % 4u)));
    }

    static void fill(uint32_t from, uint32_t bytes, uint32_t seed) {
        for (uint32_t i = 0; i < bytes; i += 4u) {
            Desk::store32(w32(from + i), pattern(i / 4u, seed));
        }
    }
    /// How many of so many accesses gave something else, a kilobyte under each Guard.
    template <typename Look>
    static uint32_t count_wrong(uint32_t bytes, uint32_t step, Look right) {
        uint32_t wrong = 0;
        for (uint32_t from = 0; from < bytes; from += 1024u) {
            const uint32_t to = std::min(from + 1024u, bytes);
            [[maybe_unused]] typename C::Guard guard;
            for (uint32_t i = from; i < to; i += step) {
                wrong += right(i) ? 0u : 1u;
            }
        }
        return wrong;
    }
    static uint32_t wrong_words(uint32_t from, uint32_t bytes, uint32_t seed) {
        return count_wrong(bytes, 4, [&](uint32_t i) { return Desk::load32(w32(from + i)) == pattern(i / 4u, seed); });
    }

    /// Where a letter that needs only some of the memory works: 32 rows' worth of
    /// words, spread over both halves of the array.
    static constexpr uint32_t some_bytes = std::min<uint32_t>(16u * 1024u, size / 4u);
    static void fill_some(uint32_t seed) {
        fill(0, some_bytes, seed);
        fill(size - some_bytes, some_bytes, seed + 1u);
    }
    static uint32_t wrong_some(uint32_t seed) {
        return wrong_words(0, some_bytes, seed) + wrong_words(size - some_bytes, some_bytes, seed + 1u);
    }

    // ---- a ------------------------------------------------------------------------------

    static void registers() {
        bench().verdict("the clock gate was closed when the program started", !gate_at_start_);
        bench().equals("registers that did not hold the description's reset value", moved(at_start_, true), 0u);

        // Moved from their reset values, and put back by the block's reset line.
        F::clock(true);
        const bool put = S::configure(Desk::config) && S::timing(Desk::timing);
        using Last = FmcV1NorPsram<C, 4>;
        StaticConfig c{};
        c.memory = StaticMemory::nor;
        const bool stat = Last::configure(c) && Last::timing(StaticTiming{.data_phase = 5}, c) &&
                          Last::write_timing(StaticTiming{.data_phase = 6}, c);
        Snapshot s{};
        snapshot(s);
        bench().verdict("five or more of them moved", put && stat && moved(s, false) >= 5u);
        Desk::pads();
        const auto opens = [](auto verb) {
            F::clock(false);
            return verb() && F::clock();
        };
        bench().verdict("a verb that finds the gate closed opens it",
                        opens([] { return S::configure(Desk::config); }) && opens([] { return S::timing(Desk::timing); }) &&
                            opens([] { return S::refresh_rate(0x1000); }) &&
                            opens([] { return S::command(SdramCommand::clock_enable); }) &&
                            opens([&] { return Last::configure(c); }) &&
                            opens([&] { return Last::timing(StaticTiming{}, c); }) &&
                            opens([&] { return Last::write_timing(StaticTiming{}, c); }));
        F::clock(false);
        bench().verdict("the gate closes", !F::clock());
        F::reset();
        snapshot(s);
        bench().verdict("reset() opens the gate", F::clock());
        bench().equals("... and leaves none away from its reset value", moved(s, true), 0u);
        bench().verdict("the banks the version has", F::static_banks == 4u && F::sdram_banks == 2u &&
                                                         F::nand_banks == Regs::nand_banks &&
                                                         F::has_pc_card == Regs::has_pc_card);
        say("NAND banks ", F::nand_banks, ", a PC Card bank: ", F::has_pc_card ? "yes" : "no");
        done();
    }

    // ---- b ------------------------------------------------------------------------------

    static void refusals() {
        // A last command that is not the sequence's: a refused initialize() that
        // ran part of it would leave another in SDCMR.
        const bool up = bring_up() && S::normal();
        using First = FmcV1NorPsram<C, 1>;
        using Second = FmcV1NorPsram<C, 2>;
        Snapshot before{}, after{};
        snapshot(before);

        const SdramConfig good = Desk::config;
        const auto config = [&](auto change) {
            SdramConfig c = good;
            change(c);
            return S::configure(c) || S::initialize(typename Desk::Clock{}, c, Desk::timing, Desk::boot);
        };
        bench().verdict("reserved codes of the geometry",
                        !config([](SdramConfig& c) { c.rows = static_cast<SdramRows>(3); }) &&
                            !config([](SdramConfig& c) { c.width = static_cast<SdramWidth>(3); }) &&
                            !config([](SdramConfig& c) { c.cas = static_cast<SdramCas>(0); }) &&
                            !config([](SdramConfig& c) { c.cas = static_cast<SdramCas>(4); }));
        bench().verdict("... of the clock and of the read pipe",
                        !config([](SdramConfig& c) { c.clock = static_cast<SdramClock>(1); }) &&
                            !config([](SdramConfig& c) { c.clock = static_cast<SdramClock>(4); }) &&
                            !config([](SdramConfig& c) { c.read_pipe = static_cast<SdramPipe>(3); }));
        bench().verdict("bringing a memory up with its clock off",
                        !S::initialize(typename Desk::Clock{}, with(SdramClock::off), Desk::timing, Desk::boot));

        // 37.7.5: each field is 1 to 16 cycles.
        bool ranges = true;
        for (uint8_t SdramTiming::*const f : timing_fields) {
            for (const uint8_t v : {uint8_t{0}, uint8_t{17}}) {
                // Beside 16 cycles of write recovery neither inequality refuses.
                SdramTiming t = slow_write;
                t.*f = v;
                ranges = ranges && !S::timing(t);
            }
        }
        bench().verdict("a timing of 0 or of 17 cycles, in each of the seven", ranges);
        // TWR >= TRAS - TRCD, TWR >= TRC - TRCD - TRP.
        const SdramTiming short_ras{.self_refresh = 8, .row_cycle = 4, .write_recovery = 2, .row_precharge = 2, .row_to_column = 5};
        const SdramTiming short_rc{.self_refresh = 4, .row_cycle = 10, .write_recovery = 2, .row_precharge = 2, .row_to_column = 5};
        bench().verdict("a write recovery the two inequalities of TWR forbid", !S::timing(short_ras) && !S::timing(short_rc));
        // A good geometry, unlike the one in the registers, ahead of a timing
        // that is refused: nothing of either is to be written.
        SdramConfig unlike = good;
        unlike.read_pipe = good.read_pipe == SdramPipe::none ? SdramPipe::one_hclk : SdramPipe::none;
        bench().verdict("... nor does initialize() take the half of them that is good",
                        !S::initialize(typename Desk::Clock{}, unlike, short_ras, Desk::boot));

        const auto init = [&](auto change) {
            SdramInit i = Desk::boot;
            change(i);
            return S::initialize(typename Desk::Clock{}, good, Desk::timing, i);
        };
        bench().verdict("0 or 16 refreshes at boot, 14 bits of mode register, a refresh count of 40",
                        !init([](SdramInit& i) { i.refresh_cycles = 0; }) && !init([](SdramInit& i) { i.refresh_cycles = 16; }) &&
                            !init([](SdramInit& i) { i.mode_register = 0x2000; }) &&
                            !init([](SdramInit& i) { i.refresh_count = 40; }) &&
                            !init([](SdramInit& i) { i.refresh_count = 0x2000; }));
        bench().verdict("the same in a command, and its reserved code",
                        !S::command(SdramCommand::auto_refresh, 0) && !S::command(SdramCommand::auto_refresh, 16) &&
                            !S::command(SdramCommand::load_mode, 1, 0x2000) && !S::command(static_cast<SdramCommand>(7)));
        bench().verdict("a refresh rate of 0, 40 or 8192",
                        !S::refresh_rate(0) && !S::refresh_rate(40) && !S::refresh_rate(8192));
        // 16 + 8 + 8 + 5 + 4 = 41: the one count these timings forbid.
        const SdramTiming forty_one{.row_cycle = 16, .write_recovery = 5, .row_precharge = 8, .row_to_column = 8};
        SdramInit at_forty_one = Desk::boot;
        at_forty_one.refresh_count = 41;
        bench().verdict("... and the count equal to TWR + TRP + TRC + TRCD + 4, there and at boot",
                        !S::refresh_rate(41, forty_one) &&
                            !S::initialize(typename Desk::Clock{}, good, forty_one, at_forty_one));
        bench().verdict("the memory clock's reserved codes",
                        !S::memory_clock(static_cast<SdramClock>(1)) && !S::memory_clock(static_cast<SdramClock>(4)));

        const auto stat = [](auto change) {
            StaticConfig c{};
            change(c);
            return First::configure(c);
        };
        bench().verdict("a static bank: reserved codes of type, width and page",
                        !stat([](StaticConfig& c) { c.memory = static_cast<StaticMemory>(3); }) &&
                            !stat([](StaticConfig& c) { c.width = static_cast<StaticWidth>(3); }) &&
                            !stat([](StaticConfig& c) {
                                c.memory = StaticMemory::psram;
                                c.page_size = static_cast<CramPageSize>(5);
                            }));
        StaticConfig second{};
        second.burst_read = second.continuous_clock = true;
        bench().verdict("... an SRAM multiplexed or paged, a clock kept running without bursts or from bank 2",
                        !stat([](StaticConfig& c) { c.multiplexed = true; }) &&
                            !stat([](StaticConfig& c) { c.page_size = CramPageSize::bytes128; }) &&
                            !stat([](StaticConfig& c) { c.continuous_clock = true; }) && !Second::configure(second));
        if constexpr (!Regs::has_wrapmod) {
            bench().verdict("... a wrapped burst, which this version has not",
                            !stat([](StaticConfig& c) { c.wrapped_burst = true; }));
        }
        const auto times = [](const StaticTiming& t, const StaticConfig& c = {}) {
            return First::timing(t, c) || First::write_timing(t, c);
        };
        StaticConfig mux{};
        mux.memory = StaticMemory::nor;
        mux.multiplexed = true;
        StaticConfig ext{};
        ext.extended_mode = true;
        bench().verdict("static timings out of their fields",
                        !times({.address_setup = 16}) && !times({.address_hold = 0}) && !times({.address_hold = 16}) &&
                            !times({.data_phase = 0}) && !times({.bus_turnaround = 16}) && !times({.clock_divide = 1}) &&
                            !times({.clock_divide = 17}) && !times({.data_latency = 1}) && !times({.data_latency = 18}));
        bench().verdict("... and no address setup where the bus is shared, or in mode D",
                        !times({.address_setup = 0}, mux) &&
                            !times({.address_setup = 0, .access = StaticAccess::mode_d}, ext));

        snapshot(after);
        bench().verdict("not one register moved in all of this", up && before == after);
        fill_some(3);
        bench().equals("... and the memory works on; words wrong", wrong_some(3), 0u);
        done();
    }

    static constexpr uint8_t SdramTiming::*timing_fields[] = {
        &SdramTiming::load_mode_to_active, &SdramTiming::exit_self_refresh, &SdramTiming::self_refresh,
        &SdramTiming::row_cycle,           &SdramTiming::write_recovery,    &SdramTiming::row_precharge,
        &SdramTiming::row_to_column};
    static constexpr SdramTiming slow_write{.load_mode_to_active = 2,
                                            .exit_self_refresh = 7,
                                            .self_refresh = 4,
                                            .row_cycle = 6,
                                            .write_recovery = 16,
                                            .row_precharge = 2,
                                            .row_to_column = 2};

    // ---- c ------------------------------------------------------------------------------

    /// SDCRx and SDTRx for every value of every member, in a block just out of
    /// reset: no memory is clocked, so none is harmed.
    static void fields() {
        F::reset();
        const uint32_t other_control = r().SDCR[1u - own];
        const uint32_t other_timing = r().SDTR[1u - own];

        bool geometry = true, shared = true, straight = true;
        for (uint8_t v = 0; v < 4u; ++v) {
            SdramConfig c = Desk::config;
            c.columns = static_cast<SdramColumns>(v);
            c.rows = static_cast<SdramRows>(v % 3u);
            c.width = static_cast<SdramWidth>((v + 1u) % 3u);
            c.internal_banks = static_cast<SdramInternalBanks>(v % 2u);
            c.cas = static_cast<SdramCas>(1u + v % 3u);
            c.write_protect = v >= 2u;
            c.clock = v % 2u == 0u ? SdramClock::hclk_div3 : SdramClock::hclk_div2;
            c.read_burst = v < 2u;   // down after up: a shared field is cleared before it is set
            c.read_pipe = static_cast<SdramPipe>(v % 3u);
            straight = straight && S::configure(c);
            const uint32_t mine = r().SDCR[own], first = r().SDCR[0];
            geometry = geometry && Sdcr::nc.in(mine) == v && Sdcr::nr.in(mine) == v % 3u &&
                       Sdcr::mwid.in(mine) == (v + 1u) % 3u && Sdcr::nb.in(mine) == v % 2u &&
                       Sdcr::cas.in(mine) == 1u + v % 3u && ((mine & Sdcr::wp) != 0u) == (v >= 2u);
            shared = shared && Sdcr::sdclk.in(first) == (v % 2u == 0u ? 3u : 2u) &&
                     ((first & Sdcr::rburst) != 0u) == (v < 2u) && Sdcr::rpipe.in(first) == v % 3u;
        }
        bench().verdict("SDCR of the memory's bank: the geometry, CAS and WP, code by code", straight && geometry);
        bench().verdict("SDCR1, for either bank: SDCLK, RBURST and RPIPE", shared);

        bool times = true;
        for (uint8_t v = 1; v <= 16u; ++v) {
            // Seven different numbers, a TWR that satisfies both inequalities.
            const auto of = [v](uint8_t k) { return static_cast<uint8_t>((v + k - 1u) % 16u + 1u); };
            SdramTiming t{.load_mode_to_active = of(1), .exit_self_refresh = of(2), .self_refresh = of(3),
                          .row_cycle = of(4), .write_recovery = 16, .row_precharge = of(5), .row_to_column = of(6)};
            times = times && S::timing(t);
            const uint32_t mine = r().SDTR[own], first = r().SDTR[0];
            times = times && Sdtr::tmrd.in(mine) == of(1) - 1u && Sdtr::txsr.in(mine) == of(2) - 1u &&
                    Sdtr::tras.in(mine) == of(3) - 1u && Sdtr::trc.in(first) == of(4) - 1u &&
                    Sdtr::twr.in(mine) == 15u && Sdtr::trp.in(first) == of(5) - 1u && Sdtr::trcd.in(mine) == of(6) - 1u;
        }
        SdramTiming least{.load_mode_to_active = 1, .exit_self_refresh = 1, .self_refresh = 4, .row_cycle = 6,
                          .write_recovery = 3, .row_precharge = 2, .row_to_column = 1};
        times = times && S::timing(least) && Sdtr::twr.in(r().SDTR[own]) == 2u;
        bench().verdict("SDTR: each of the seven holds one less than its cycles, TRC and TRP in SDTR1", times);
        // What is not this bank's own: the other SDCR's geometry, and the other
        // SDTR's four fields.
        const uint32_t theirs = Sdcr::nc | Sdcr::nr | Sdcr::mwid | Sdcr::nb | Sdcr::cas | Sdcr::wp;
        const uint32_t theirs_too = Sdtr::tmrd | Sdtr::txsr | Sdtr::tras | Sdtr::twr | Sdtr::trcd;
        bench().verdict("the other bank's own fields stay at their reset values",
                        (r().SDCR[1u - own] & theirs) == (other_control & theirs) &&
                            (r().SDTR[1u - own] & theirs_too) == (other_timing & theirs_too));
        bench().verdict("control_word() and timing_word() are the bank's registers",
                        S::control_word() == r().SDCR[own] && S::timing_word() == r().SDTR[own]);

        const uint32_t unprotected = S::control_word() & ~Sdcr::wp.mask;
        S::write_protect(true);
        const bool on = S::write_protect() && S::control_word() == (unprotected | Sdcr::wp);
        S::write_protect(false);
        bench().verdict("write_protect() moves WP alone", on && !S::write_protect() && S::control_word() == unprotected);

        const bool wrote = S::refresh_rate(0x1555) && S::refresh_rate() == 0x1555u && S::refresh_rate(0x0AAA, Desk::timing) &&
                           S::refresh_rate() == 0x0AAAu && Sdrtr::count.in(r().SDRTR) == 0x0AAAu;
        S::refresh_interrupt(true);
        const bool enabled = S::refresh_interrupt() && S::refresh_rate() == 0x0AAAu && S::refresh_rate(41) &&
                             S::refresh_interrupt() && (r().SDRTR & Sdrtr::reie) != 0u;
        S::refresh_interrupt(false);
        bench().verdict("SDRTR: the count, and the interrupt enable beside it",
                        wrote && enabled && !S::refresh_interrupt() && S::refresh_rate() == 41u);
        done();
    }

    // ---- d ------------------------------------------------------------------------------

    static void sequence() {
        const uint32_t t0 = Desk::cycles();
        const bool up = bring_up();
        const uint32_t took = Desk::cycles() - t0;
        bench().verdict("initialize() answers true", up);
        bench().at_least("... no sooner than the power-up delay", took, us(Desk::boot.power_up_us), "cycles of HCLK");
        const uint32_t control = r().SDCR[own], timing = r().SDTR[own], command = r().SDCMR;
        bench().verdict("the configuration, the timing and the refresh rate are in the registers",
                        Sdcr::nc.in(control) == static_cast<uint32_t>(Desk::config.columns) &&
                            Sdcr::nr.in(control) == static_cast<uint32_t>(Desk::config.rows) &&
                            Sdcr::cas.in(control) == static_cast<uint32_t>(Desk::config.cas) &&
                            Sdtr::tras.in(timing) == Desk::timing.self_refresh - 1u &&
                            S::refresh_rate() == Desk::boot.refresh_count);
        bench().equals("the last command carried the memory's mode register", Sdcmr::mrd.in(command),
                       Desk::boot.mode_register);
        bench().verdict("the controller is ready, in normal mode, with no refresh error",
                        !S::busy() && S::state() == SdramState::normal && !S::refresh_error());
        fill_some(5);
        bench().equals("the memory answers; words wrong", wrong_some(5), 0u);

        // Once more over a memory that runs: a program that starts again.
        bench().verdict("initialize() over a running memory",
                        S::initialize(typename Desk::Clock{}, Desk::config, Desk::timing, Desk::boot));
        bench().equals("... which keeps its contents; words wrong", wrong_some(5), 0u);

        // The same sequence by hand, each command timed.
        F::reset();
        bool steps = S::configure(Desk::config) && S::timing(Desk::timing);
        const auto timed = [&](const char* name, auto step) {
            const uint32_t from = Desk::cycles();
            const bool ok = step();
            const uint32_t cycles = Desk::cycles() - from;
            steps = steps && ok && !S::busy();
            say(name, ": ", cycles, " cycles of HCLK");
        };
        timed("clock enable", [] { return S::command(SdramCommand::clock_enable); });
        F::spin_at_least(us(Desk::boot.power_up_us + 1u));
        timed("precharge all", [] { return S::command(SdramCommand::precharge_all); });
        for (const uint8_t n : {uint8_t{1}, uint8_t{15}}) {
            timed(n == 1u ? "one refresh" : "fifteen refreshes",
                  [n] { return S::command(SdramCommand::auto_refresh, n) && Sdcmr::nrfs.in(r().SDCMR) == n - 1u; });
        }
        // Fifteen more written by hand, 15 x TRC of the memory's cycles: the verb
        // that follows finds BUSY up and may not write SDCMR before it falls.
        r().SDCMR = Sdcmr::mode.of(static_cast<uint32_t>(SdramCommand::auto_refresh)) | Sdcmr::nrfs.of(14) |
                    (own == 0u ? Sdcmr::ctb1.mask : Sdcmr::ctb2.mask);
        const bool found_busy = S::busy();
        steps = steps && S::command(SdramCommand::auto_refresh, 2) && Sdcmr::nrfs.in(r().SDCMR) == 1u;
        say("the verb after them found BUSY ", found_busy ? "up" : "down already");
        timed("load mode", [] { return S::command(SdramCommand::load_mode, 1, Desk::boot.mode_register); });
        steps = steps && S::refresh_rate(Desk::boot.refresh_count, Desk::timing);
        bench().verdict("each command by hand: taken, its count in SDCMR, BUSY down after it", steps);
        fill_some(7);
        bench().equals("... and the memory answers; words wrong", wrong_some(7), 0u);
        done();
    }

    // ---- e ------------------------------------------------------------------------------

    static uint32_t load(uint32_t byte) {
        [[maybe_unused]] typename C::Guard guard;
        return Desk::load32(w32(byte));
    }

    static void lines() {
        bool walk = bring_up();
        for (uint8_t bit = 0; bit < 32u; ++bit) {
            const uint32_t one = 1u << bit;
            // The word beside it holds the opposite, so that nothing left on the lines
            // answers for the memory.
            Desk::store32(w32(0), one);
            Desk::store32(w32(4), ~one);
            walk = walk && load(0) == one && load(4) == ~one;
        }
        bench().verdict("a one, and a zero, walked over the data lines", walk);

        // A word at 0 and one at every power of two up to the array's size: a line
        // stuck, crossed or missing makes two of them one.
        const auto mark = [](uint32_t byte) { return byte ^ 0xC35A'0F96u; };
        Desk::store32(w32(0), mark(0));
        uint8_t address_lines = 0;
        for (uint32_t byte = 4; byte < size; byte <<= 1) {
            Desk::store32(w32(byte), mark(byte));
            ++address_lines;
        }
        bool apart = load(0) == mark(0);
        for (uint32_t byte = 4; byte < size; byte <<= 1) {
            apart = apart && load(byte) == mark(byte);
        }
        bench().verdict("a word at every power of two, each its own", apart);
        say("address bits walked: ", address_lines, ", the last at half of ", size / 1024u, " KB");

        // One byte, then one half-word, of a word full of others.
        bool bytes = true, halves = true;
        for (uint8_t i = 0; i < 4u; ++i) {
            Desk::store32(w32(64), 0x1122'3344u);
            Desk::store8(w8(64u + i), 0xEEu);
            bytes = bytes && load(64) == ((0x1122'3344u & ~(0xFFu << (8u * i))) | (0xEEu << (8u * i)));
        }
        for (uint8_t i = 0; i < 2u; ++i) {
            Desk::store32(w32(64), 0x1122'3344u);
            Desk::store16(w16(64u + 2u * i), 0xBEEFu);
            halves = halves && load(64) == ((0x1122'3344u & ~(0xFFFFu << (16u * i))) | (0xBEEFu << (16u * i)));
        }
        bench().verdict("a byte stored moves one byte, in each of a word's four places", bytes);
        bench().verdict("... a half-word its two", halves);

        // Every line against its neighbours, in place and in time.
        bool board = true;
        for (const uint32_t v : {0xAAAA'AAAAu, 0x5555'5555u}) {
            for (uint32_t i = 0; i < 4096u; i += 4u) {
                Desk::store32(w32(i), (i & 4u) != 0u ? ~v : v);
            }
            board = board && count_wrong(4096, 4, [v](uint32_t i) {
                                 return Desk::load32(w32(i)) == ((i & 4u) != 0u ? ~v : v);
                             }) == 0u;
        }
        bench().verdict("a checkerboard, and its opposite", board);
        done();
    }

    // ---- f ------------------------------------------------------------------------------

    static void array() {
        static constexpr uint32_t bytes = std::min(Desk::array_bytes, size);
        static constexpr uint32_t narrow = std::min<uint32_t>(bytes, 1u << 20);
        static constexpr uint32_t base = size - bytes;
        const bool up = bring_up();
        uint32_t t0 = Desk::cycles();
        fill(base, bytes, 11);
        const uint32_t filled = Desk::cycles() - t0;
        t0 = Desk::cycles();
        const uint32_t wrong = wrong_words(base, bytes, 11);
        say(bytes / 1024u, " KB written in ", filled / us(1), " us, read and compared in ", (Desk::cycles() - t0) / us(1),
            " us");
        bench().equals("written and read by words; wrong", up ? wrong : ~0u, 0u);
        bench().equals("... read by half-words; wrong", count_wrong(narrow, 2, [](uint32_t i) {
                           return Desk::load16(w16(base + i)) == pattern8(i, 11) + (pattern8(i + 1u, 11) << 8);
                       }), 0u);
        bench().equals("... read by bytes; wrong", count_wrong(narrow, 1, [](uint32_t i) {
                           return Desk::load8(w8(base + i)) == pattern8(i, 11);
                       }), 0u);
        for (uint32_t i = 0; i < narrow; ++i) {
            Desk::store8(w8(base + i), pattern8(i, 12));
        }
        bench().equals("written by bytes, read by words; wrong", wrong_words(base, narrow, 12), 0u);
        for (uint32_t i = 0; i < narrow; i += 2u) {
            Desk::store16(w16(base + i), static_cast<uint16_t>(pattern8(i, 13) + (pattern8(i + 1u, 13) << 8)));
        }
        bench().equals("written by half-words, read by words; wrong", wrong_words(base, narrow, 13), 0u);
        done();
    }

    // ---- g ------------------------------------------------------------------------------

    static void held() {
        const bool up = bring_up();
        fill_some(21);
        say("nothing touches the memory for ", Desk::hold_ms, " ms");
        rest(Desk::hold_ms);
        bench().equals("every word is there; wrong", up ? wrong_some(21) : ~0u, 0u);
        bench().verdict("no refresh came late", !S::refresh_error());
        done();
    }
    static void rest(uint32_t ms) {
        for (uint32_t i = 0; i < ms; ++i) {
            pause(us(1000));
        }
    }

    // ---- h ------------------------------------------------------------------------------

    /// So many loads of one word, whose row is open unless a refresh has closed
    /// it: cycles of HCLK, the least of three runs.
    static uint32_t one_word(uint32_t loads) {
        uint32_t best = ~0u;
        for (uint8_t run = 0; run < 3u; ++run) {
            [[maybe_unused]] typename C::Guard guard;
            const uint32_t t0 = Desk::cycles();
            for (uint32_t i = 0; i < loads; ++i) {
                (void)Desk::load32(w32(0));
            }
            best = std::min(best, Desk::cycles() - t0);
        }
        return best;
    }

    static void refresh_share() {
        // TRC 16, and the TWR its inequality then asks: 16 - 2 - 2.
        SdramTiming slow = Desk::timing;
        slow.row_cycle = 16;
        slow.row_precharge = slow.row_to_column = 2;
        slow.write_recovery = 12;
        const uint32_t loads = 512;
        const uint32_t divider = static_cast<uint32_t>(Desk::config.clock);
        const bool up = bring_up(Desk::config, slow, 8191);
        Desk::store32(w32(0), 0);
        const uint32_t seldom = one_word(loads);
        const bool set = S::refresh_rate(41, slow);
        const uint32_t often = one_word(loads);
        say("a load every ", seldom / loads, " cycles of HCLK with 8191 cycles of the memory between refreshes, ",
            often / loads, " with 41");
        bench().verdict("both rates taken", up && set);
        // With 41 cycles between pulses, every 41 hold a refresh of TRP + TRC = 18
        // that nothing else shares: a loop that keeps the memory busy grows by
        // 41 / (41 - 18), 78 %. Half of that is asked, and only of a loop with less
        // than a refresh between two of its loads: a slower one hides some.
        if (seldom / loads < 16u * divider) {
            bench().at_least("the loop grew, in percent", (often - std::min(often, seldom)) * 100u / seldom, 39u);
        } else {
            bench().skip("this core leaves the memory idle between loads: nothing to compare");
        }
        done();
    }

    // ---- i ------------------------------------------------------------------------------

    static void refresh_error() {
        SdramTiming slow = Desk::timing;
        slow.row_cycle = 16;
        slow.row_precharge = slow.row_to_column = 2;
        slow.write_recovery = 12;
        const bool up = bring_up(Desk::config, slow);
        bench().verdict("no error in a memory just brought up", up && !S::refresh_error());

        // Clearing a flag that is down leaves the register it shares alone.
        S::refresh_interrupt(true);
        S::clear_refresh_error();
        bench().verdict("clear_refresh_error() keeps the count and the enable",
                        S::refresh_rate() == Desk::boot.refresh_count && S::refresh_interrupt());

        // The timer's pulse every 41 cycles, and fifteen refreshes of 16 cycles each
        // in one command: while the 240 run, five pulses come and one can wait.
        S::refresh_interrupt(false);
        const auto provoke = [&] {
            bool ok = S::refresh_rate(41, slow);
            for (uint8_t i = 0; i < 8u && ok && !S::refresh_error(); ++i) {
                ok = S::command(SdramCommand::precharge_all) && S::command(SdramCommand::auto_refresh, 15);
            }
            return ok;
        };
        const bool ran = provoke();
        const bool flag = S::refresh_error();
        const uint32_t before = entries_;
        F::enable_interrupt();
        pause(us(10));
        const bool quiet = entries_ == before;
        bench().verdict("the interrupt stays down while REIE is", ran && quiet);
        served_ = 0;
        // A rate no command of ours outruns, so one flag is one interrupt.
        S::refresh_interrupt(true);
        pause(us(10));
        const uint32_t taken = entries_ - before;
        if (flag) {
            say("RE rose; the line was taken ", taken, " times");
            bench().verdict("RE up and REIE set: the body is entered, answers true and clears it",
                            taken >= 1u && served_ == taken && !S::refresh_error());
        } else {
            say("RE did not rise: five pulses during one command are no error here");
            bench().verdict("no flag, no interrupt", taken == 0u && served_ == 0u);
        }
        F::disable_interrupt();
        S::refresh_interrupt(false);
        S::clear_refresh_error();
        bench().verdict("refresh_isr() answers false when the error is not its cause", !S::refresh_isr() && !S::refresh_error());

        // The manual: "if the value programmed in the register is 0, no refresh is
        // carried out". What it reads back as is the chip's to say.
        r().SDRTR = 0;
        say("a count of 0 written by hand reads back as ", S::refresh_rate());
        done();
    }

    // ---- j ------------------------------------------------------------------------------

    /// Loads from two rows of one internal bank in turn, so that every one closes a
    /// row and opens the other: cycles of HCLK for `loads` of them, the least of
    /// three runs.
    static uint32_t two_rows(uint32_t loads) {
        uint32_t best = ~0u;
        for (uint8_t run = 0; run < 3u; ++run) {
            [[maybe_unused]] typename C::Guard guard;
            const uint32_t t0 = Desk::cycles();
            for (uint32_t i = 0; i < loads; i += 2u) {
                (void)Desk::load32(w32(0));
                (void)Desk::load32(w32(2u * row_bytes));
            }
            best = std::min(best, Desk::cycles() - t0);
        }
        return best;
    }

    static void row_times() {
        static constexpr uint32_t loads = 1024;
        for (const SdramClock clock : {SdramClock::hclk_div2, SdramClock::hclk_div3}) {
            const uint32_t divider = static_cast<uint32_t>(clock);
            const uint32_t count = Desk::boot.refresh_count * static_cast<uint32_t>(Desk::config.clock) / divider;
            say("the memory clock at HCLK/", divider);
            const bool base_up = bring_up(with(clock), Desk::timing, count);
            const uint32_t base = two_rows(loads);
            SdramTiming t = Desk::timing;
            t.row_precharge = static_cast<uint8_t>(t.row_precharge + 6u);
            const bool trp_up = bring_up(with(clock), t, count);
            const uint32_t trp = two_rows(loads);
            t = Desk::timing;
            t.row_to_column = static_cast<uint8_t>(t.row_to_column + 6u);
            const bool trcd_up = bring_up(with(clock), t, count);
            const uint32_t trcd = two_rows(loads);
            say("a load that changes row: ", base / loads, " cycles of HCLK, ", trp / loads, " and ", trcd / loads,
                " with TRP and TRCD six longer");
            bench().verdict("brought up three times", base_up && trp_up && trcd_up);
            // Six cycles of the memory clock on every load, so 60 tenths. A refresh every
            // `count` cycles takes some twenty more in every run, and the longer run has
            // more of them: 6 / count of them a load, times twenty, under a fifth of a
            // cycle. A core whose own time varies from load to load moves the rest. What
            // must not pass is a field counted in cycles of another clock: of HCLK, 30
            // tenths and 20; of the other divisor, 90 and 40.
            const auto tenths = [&](uint32_t with_it) { return (with_it - std::min(with_it, base)) * 10u / (loads * divider); };
            bench().within("TRP six cycles longer costs, in tenths of a cycle", tenths(trp), 45u, 75u);
            bench().within("TRCD six cycles longer", tenths(trcd), 45u, 75u);
        }
        done();
    }

    // ---- k ------------------------------------------------------------------------------

    static void low_power() {
        const bool up = bring_up();
        fill_some(31);
        bool in = up && S::self_refresh();
        bench().verdict("self_refresh(): MODES says so", in && S::state() == SdramState::self_refresh);
        say("the memory refreshes itself for ", Desk::hold_ms, " ms");
        rest(Desk::hold_ms);
        bench().verdict("... still there after it", S::state() == SdramState::self_refresh);
        uint32_t t0 = Desk::cycles();
        const bool out = S::normal();
        say("normal() took ", Desk::cycles() - t0, " cycles of HCLK");
        bench().verdict("normal() ends it", out && S::state() == SdramState::normal);
        bench().equals("... and every word is there; wrong", wrong_some(31), 0u);

        in = S::self_refresh();
        const bool inside = S::state() == SdramState::self_refresh;
        t0 = Desk::cycles();
        const uint32_t first = load(0);
        say("the load that ends it took ", Desk::cycles() - t0, " cycles of HCLK");
        bench().verdict("an access ends it too, and reads right",
                        in && inside && first == pattern(0, 31) && S::state() == SdramState::normal);

        in = S::power_down();
        bench().verdict("power_down(): MODES says so", in && S::state() == SdramState::power_down);
        rest(Desk::hold_ms / 4u + 1u);
        bench().verdict("... still there with the controller refreshing", S::state() == SdramState::power_down);
        const uint32_t again = load(0);
        bench().verdict("an access ends it", again == pattern(0, 31) && S::state() == SdramState::normal);
        in = S::power_down();
        bench().verdict("... and so does normal()", in && S::normal() && S::state() == SdramState::normal);
        bench().equals("every word is there; wrong", wrong_some(31), 0u);
        bench().verdict("no refresh came late", !S::refresh_error());
        done();
    }

    // ---- l ------------------------------------------------------------------------------

    /// Whether the clock's pad was seen at both levels in 64 looks. The turns
    /// between two looks vary, so a loop in step with the clock does not see one
    /// level always.
    static bool clock_moves() {
        uint32_t high = 0;
        for (uint32_t i = 0; i < 64u; ++i) {
            high += Desk::clock_level() ? 1u : 0u;
            if ((word(i) & 1u) != 0u) {
                Desk::idle();
            }
        }
        return high != 0u && high != 64u;
    }

    static void clock_off() {
        const bool up = bring_up();
        fill_some(41);
        bench().verdict("SDCLK runs, seen at both levels on its pad", up && clock_moves());
        const bool off = S::memory_clock(SdramClock::off);
        bench().verdict("memory_clock(off): the field says off",
                        off && S::memory_clock() == SdramClock::off && Sdcr::sdclk.in(r().SDCR[0]) == 0u);
        say("... and the pad ", clock_moves() ? "goes on moving" : "rests");
        // 64 ms over the rows leaves COUNT's margin of 20 cycles a row: 4096 of them
        // are 0.9 ms at 90 MHz. Here and below the clock is away for less, both
        // times together, so nothing is owed lost.
        const bool back = S::initialize(typename Desk::Clock{}, Desk::config, Desk::timing, Desk::boot);
        bench().verdict("initialize() starts it again", back && S::memory_clock() == Desk::config.clock && clock_moves());
        bench().equals("... and the contents are there; words wrong", wrong_some(41), 0u);

        F::reset();
        const bool still = !clock_moves();
        const bool again = bring_up();
        bench().verdict("the block's reset stops it", still);
        bench().equals("brought up again at once, the contents are there; words wrong", again ? wrong_some(41) : ~0u, 0u);

        // From one divisor to the other, as the manual asks: PALL, the field, the
        // sequence again.
        const SdramClock other = Desk::config.clock == SdramClock::hclk_div2 ? SdramClock::hclk_div3 : SdramClock::hclk_div2;
        const bool moved_clock = S::memory_clock(other) && S::memory_clock() == other &&
                                 S::initialize(typename Desk::Clock{}, with(other), Desk::timing, Desk::boot);
        fill_some(43);
        bench().verdict("the other divisor, and the sequence once more", moved_clock && S::memory_clock() == other);
        bench().equals("... words wrong", wrong_some(43), 0u);
        done();
    }

    // ---- m ------------------------------------------------------------------------------

    static void copied() {
        static constexpr uint32_t words = 1024;
        const bool up = bring_up();
        const uint32_t to = size / 2u;
        fill(0, words * 4u, 51);
        for (uint32_t i = 0; i <= words; ++i) {
            Desk::store32(w32(to + 4u * i), 0);
        }
        const uint32_t t0 = Desk::cycles();
        const bool ran = Desk::copy(w32(0), w32(to), words);
        const uint32_t took = Desk::cycles() - t0;
        if (!ran) {
            bench().skip("no other master on this desk, or it did not finish");
            done();
            return;
        }
        say("4 KB from one half of the memory to the other in ", took, " cycles of HCLK");
        bench().equals("every word arrived; wrong", up ? wrong_words(to, words * 4u, 51) : ~0u, 0u);
        bench().verdict("... and not one more", load(to + 4u * words) == 0u);
        done();
    }

    // ---- n ------------------------------------------------------------------------------

    template <uint8_t bank>
    static bool static_bank() {
        using B = FmcV1NorPsram<C, bank>;
        auto& bcr = r().BANK[bank - 1u].BCR;
        // Each member turned one at a time; the bits no field has stay as they reset.
        const uint32_t plain_bits = (Bcr::reg.reset & ~Bcr::reg.defined()) | Bcr1::faccen | Bcr1::wren | Bcr1::waiten |
                                    Bcr1::waitpol | Bcr1::mwid.of(1);
        bool ok = B::configure(StaticConfig{}) && bcr == plain_bits && !B::enabled();
        const auto turn = [&](auto change, uint32_t bits, uint32_t cleared = 0) {
            StaticConfig c{};
            change(c);
            ok = ok && B::configure(c) && bcr == ((plain_bits & ~cleared) | bits) && B::control_word() == bcr;
        };
        turn([](StaticConfig& c) { c.memory = StaticMemory::psram; }, Bcr1::mtyp.of(1));
        turn([](StaticConfig& c) { c.memory = StaticMemory::nor; }, Bcr1::mtyp.of(2));
        turn([](StaticConfig& c) { c.width = StaticWidth::bits8; }, 0, Bcr1::mwid);
        turn([](StaticConfig& c) { c.width = StaticWidth::bits32; }, Bcr1::mwid.of(2), Bcr1::mwid);
        turn([](StaticConfig& c) { c.memory = StaticMemory::nor; c.multiplexed = true; }, Bcr1::mtyp.of(2) | Bcr1::muxen);
        turn([](StaticConfig& c) { c.flash_access = false; }, 0, Bcr1::faccen);
        turn([](StaticConfig& c) { c.writable = false; }, 0, Bcr1::wren);
        turn([](StaticConfig& c) { c.burst_read = true; }, Bcr1::bursten);
        turn([](StaticConfig& c) { c.burst_write = true; }, Bcr1::cburstrw);
        turn([](StaticConfig& c) { c.wait_enable = false; }, 0, Bcr1::waiten);
        turn([](StaticConfig& c) { c.wait_timing = WaitTiming::during; }, Bcr1::waitcfg);
        turn([](StaticConfig& c) { c.wait_polarity = WaitPolarity::active_low; }, 0, Bcr1::waitpol);
        turn([](StaticConfig& c) { c.async_wait = true; }, Bcr1::asyncwait);
        turn([](StaticConfig& c) { c.extended_mode = true; }, Bcr1::extmod);
        turn([](StaticConfig& c) { c.memory = StaticMemory::psram; c.page_size = CramPageSize::bytes1024; },
             Bcr1::mtyp.of(1) | Bcr1::cpsize.of(4));
        if constexpr (Regs::has_wrapmod) {
            turn([](StaticConfig& c) { c.wrapped_burst = true; }, Bcr1::wrapmod);
        }
        if constexpr (bank == 1u) {
            turn([](StaticConfig& c) { c.burst_read = c.continuous_clock = true; }, Bcr1::bursten | Bcr1::cclken);
        }
        B::enable();
        ok = ok && B::enabled() && (bcr & Bcr1::mbken) != 0u;
        B::disable();
        ok = ok && !B::enabled();

        StaticConfig ext{};
        ext.extended_mode = true;
        const StaticTiming t{.address_setup = 3, .address_hold = 2, .data_phase = 200, .bus_turnaround = 9,
                             .clock_divide = 16, .data_latency = 17, .access = StaticAccess::mode_c};
        ok = ok && B::timing(t, ext) &&
             B::timing_word() == (Btr::addset.of(3) | Btr::addhld.of(2) | Btr::datast.of(200) | Btr::busturn.of(9) |
                                  Btr::clkdiv.of(15) | Btr::datlat.of(15) | Btr::accmod.of(2)) &&
             B::timing_word() == r().BANK[bank - 1u].BTR;
        const StaticTiming w{.address_setup = 1, .address_hold = 15, .data_phase = 7, .bus_turnaround = 2,
                             .access = StaticAccess::mode_b};
        return ok && B::write_timing(w, ext) &&
               B::write_timing_word() == ((Bwtr::reg.reset & ~Bwtr::reg.defined()) | Bwtr::addset.of(1) | Bwtr::addhld.of(15) | Bwtr::datast.of(7) |
                                          Bwtr::busturn.of(2) | Bwtr::accmod.of(1)) &&
               B::write_timing_word() == r().WRITE[bank - 1u].BWTR;
    }

    static void static_banks() {
        const bool up = bring_up();
        fill_some(61);
        const uint32_t control = r().SDCR[0], timing = r().SDTR[0];
        bench().verdict("bank 1: BCR member by member, BTR, BWTR, the enable", static_bank<1>());
        bench().verdict("bank 2", static_bank<2>());
        bench().verdict("bank 3", static_bank<3>());
        bench().verdict("bank 4", static_bank<4>());

        using Sram = FmcV1Sram<C, 2>;
        using Nor = FmcV1Nor<C, 3>;
        const StaticTiming slow{};
        const StaticTiming quick{.data_phase = 3};
        const auto type = [](uint8_t bank) { return Bcr1::mtyp.in(r().BANK[bank - 1u].BCR); };
        const auto bits = [](uint8_t bank, const Field& f) { return (r().BANK[bank - 1u].BCR & f.mask) != 0u; };
        bool ok = Sram::init(StaticWidth::bits8, slow) && Sram::Resource::enabled() && type(2) == 0u &&
                  !bits(2, Bcr1::extmod) && Btr::datast.in(r().BANK[1].BTR) == slow.data_phase;
        ok = ok && Sram::init(StaticWidth::bits16, slow, quick) && bits(2, Bcr1::extmod) &&
             Btr::datast.in(r().BANK[1].BTR) == slow.data_phase && Bwtr::datast.in(r().WRITE[1].BWTR) == 3u;
        Sram::release();
        bench().verdict("an SRAM on bank 2, with one timing and with two, and released", ok && !Sram::Resource::enabled());
        ok = Nor::init(StaticWidth::bits16, slow) && Nor::Resource::enabled() && type(3) == 2u && bits(3, Bcr1::faccen) &&
             !bits(3, Bcr1::muxen) && !bits(3, Bcr1::bursten);
        ok = ok && Nor::init_multiplexed(StaticWidth::bits16, slow) && bits(3, Bcr1::muxen) && !bits(3, Bcr1::bursten);
        ok = ok && Nor::init_burst(StaticWidth::bits16, quick) && bits(3, Bcr1::bursten) && !bits(3, Bcr1::muxen) &&
             Btr::datast.in(r().BANK[2].BTR) == 3u;
        Nor::release();
        bench().verdict("a NOR flash on bank 3, plain, multiplexed and in bursts, and released",
                        ok && !Nor::Resource::enabled());
        const StaticTiming no_setup{.address_setup = 0}, no_data{.data_phase = 0};
        bench().verdict("... refused for its timing, it stays off",
                        !Nor::init_multiplexed(StaticWidth::bits16, no_setup) && !Nor::Resource::enabled() &&
                            !Nor::init(StaticWidth::bits16, no_data) && !Nor::Resource::enabled() &&
                            !Nor::init_burst(StaticWidth::bits16, no_data) && !Nor::Resource::enabled() &&
                            !Sram::init(StaticWidth::bits16, no_data) && !Sram::Resource::enabled() &&
                            !Sram::init(StaticWidth::bits16, slow, no_data) && !Sram::Resource::enabled());
        bench().verdict("the windows are the bank's own", Sram::base == C::static_window(2) && Nor::base == C::static_window(3) &&
                                                              Sram::base != Nor::base);
        bench().verdict("the SDRAM's registers did not move", up && r().SDCR[0] == control && r().SDTR[0] == timing);
        bench().equals("... nor its contents; words wrong", wrong_some(61), 0u);
        done();
    }

    // ---- o ------------------------------------------------------------------------------

    static void cost() {
        uint32_t t0 = Desk::cycles();
        const bool up = bring_up();
        say("reset and initialize(): ", (Desk::cycles() - t0) / us(1), " us, ", up ? "up" : "NOT up");
        static constexpr uint32_t bytes = 4096;
        const auto per = [](const char* what, uint32_t cycles, uint32_t n) {
            say(what, ": ", cycles, " cycles of HCLK, ", cycles * 10u / n, " tenths each");
        };
        t0 = Desk::cycles();
        for (uint32_t i = 0; i < bytes; i += 4u) {
            Desk::store32(w32(i), i);
        }
        per("4 KB stored by words", Desk::cycles() - t0, bytes / 4u);
        for (const bool burst : {true, false}) {
            SdramConfig c = Desk::config;
            c.read_burst = burst;
            (void)bring_up(c);
            uint32_t took = 0;
            {
                [[maybe_unused]] typename C::Guard guard;
                t0 = Desk::cycles();
                for (uint32_t i = 0; i < bytes; i += 4u) {
                    (void)Desk::load32(w32(i));
                }
                took = Desk::cycles() - t0;
            }
            per(burst ? "4 KB loaded by words, RBURST on" : "... RBURST off", took, bytes / 4u);
        }
        (void)bring_up();
        t0 = Desk::cycles();
        for (uint32_t i = 0; i < 64u; ++i) {
            (void)S::state();
        }
        per("state()", Desk::cycles() - t0, 64);
        done();
    }
};

} // namespace brio
