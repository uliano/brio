/*
 * dsi_v1_suite.hpp
 *
 * The suite of ST's DSI Host, version 1: the letters that judge
 * brio/st/dsi_v1.hpp against the manual's description of the block, RM0386
 * Rev 6 chapter 18. One suite, run on the host against the model
 * (test/test_st_dsi_v1) and on a board.
 *
 * WHAT IS JUDGED is what the block tells about itself - its registers, its
 * flags, its error registers, the time its own counters hold the link - and
 * what a panel at the other end answers: a DSI panel can be read, its
 * identity, its modes and the content of its frame memory, over the link
 * under test. What the lines look like is the D-PHY's analog side and no
 * letter judges it. What a verb costs the core is printed and judges nothing.
 *
 * THE PANEL has two data lanes and answers the standard DCS set in low power:
 * RDDID (DAh to DCh), RDNUMED, RDDPM, RDDMADCTL, RDDCOLMOD, the memory
 * window and,
 * where the desk says so, RAMRD. The manual documents no FIFO depth and no
 * order between the bits that end a refresh: the letters measure the first
 * and wait for each of the second.
 *
 * THE DESK (a type, everything static) states:
 *
 *   Chip           the table; DsiV1<Chip> is the driver under test
 *   Clock          with `hz`, the rate of cycles()
 *   cycles()       a free counter, 32 bits
 *   idle()         one turn of a wait with no register in it: nothing on a
 *                  board, time on the model
 *   clkin_hz       the oscillator the DSI's PLL runs from
 *   link           the DsiConfig of the board's link, long writes in high
 *                  speed and the clock lane in low power
 *   other          a second PLL triple its oscillator reaches
 *   panel          the LtdcTiming of the frame the LTDC scans
 *   pixel_hz       its pixel clock
 *   address_mode   what MADCTL takes for the panel to stand as that frame
 *   settle_us      the panel's own frame: a display command shows by its end
 *   wake_us        the panel's own wait after SLPOUT
 *   feed(on)       the LTDC scanning that frame, or stopped
 *   shown(x, y)    the pixel it shows there, 0xRRGGBB, the eight bits of
 *                  each channel exact
 *   reads_memory   whether RAMRD gives the panel's memory back
 *   tearing_edges()  the panel's tearing effect pulses counted off its pin so
 *                  far, by the desk
 *   tearing_us     a window that holds ten of them or more
 *   starved()      whether the LTDC has asked its FIFO for a pixel it did not
 *                  have since the last call
 *   Console, bench what a TestBench is (util/testbench.hpp)
 *
 * and the program binds Suite::isr() to the block's vector.
 *
 * Every letter starts from the block's own reset line and leaves the host
 * disabled.
 */

#pragma once

#include <stdint.h>

#include "st/dsi_v1.hpp"
#include "suite_tools.hpp"

namespace brio {

template <typename Desk>
class DsiV1Suite : SuiteTools<Desk> {
    using Tools = SuiteTools<Desk>;
    using Tools::say, Tools::us, Tools::wait, Tools::pause, Tools::settle;

    using D = DsiV1<typename Desk::Chip>;
    using Regs = DsiV1Regs;
    using Wisr = Regs::Wisr;
    using Isr0 = Regs::Isr0;
    using Isr1 = Regs::Isr1;
    using Word = typename D::Word;

public:
    /// The vector's body.
    static void isr() {
        const DsiEvents e = D::isr();
        entries_ = entries_ + 1u;
        errors0_ = errors0_ | e.errors0;
        errors1_ = errors1_ | e.errors1;
        wrapper_ = wrapper_ | (e.tearing_effect ? Wisr::teif : 0u) | (e.end_of_refresh ? Wisr::erif : 0u) |
                   (e.pll_locked ? Wisr::plllif : 0u) | (e.pll_unlocked ? Wisr::plluif : 0u) |
                   (e.regulator_ready ? Wisr::rrif : 0u);
    }

    static void letters() {
        auto& b = Desk::bench;
        b.letter('a', "the clock gate, the reset line, every reset value", &reset_values);
        b.letter('b', "the regulator and the PLL", &supply);
        b.letter('c', "what is refused, and that a refusal writes nothing", &refusals);
        b.letter('d', "the D-PHY's, the host's and the wrapper's words", &words);
        b.letter('e', "video mode's words", &video_words);
        b.letter('f', "a panel read, written and read back", &talk);
        b.letter('g', "the three FIFOs and their errors", &fifos);
        b.letter('h', "every error and every flag, one vector", &vector);
        b.letter('i', "a refresh, and the frame read back", &refresh);
        b.letter('j', "the tearing effect and the automatic refresh", &tearing);
        b.letter('k', "the wrapper's controls beside a refresh", &controls);
        b.letter('l', "the data lanes in ultra-low power", &ultra_low_power);
        b.letter('m', "the time-out counters", &timeouts);
        b.letter('n', "disabled, enabled again, released", &off_and_on);
        b.letter('o', "the registers in force and their update", &shadow);
        b.letter('p', "a stream, and a read inside it", &stream);
        b.letter('q', "what a verb costs (printed)", &costs);
    }

private:
    static constexpr uint32_t lane_byte_hz = dsi_lane_byte_hz(Desk::link.bit_rate_hz);
    static constexpr uint32_t frame_us = static_cast<uint32_t>(
        static_cast<uint64_t>(ltdc_frame_pixels(Desk::panel)) * 1'000'000u / Desk::pixel_hz);
    static constexpr uint16_t width = Desk::panel.width;
    static constexpr uint16_t height = Desk::panel.height;

    static constexpr uint8_t slpout = 0x11, dispoff = 0x28, dispon = 0x29, caset = 0x2A, raset = 0x2B, ramrd = 0x2E,
                             teoff = 0x34, teon = 0x35, madctl = 0x36, colmod = 0x3A, nop = 0x00, rddpm = 0x0A,
                             rddmadctl = 0x0B, rddcolmod = 0x0C, rdnumed = 0x05, rdid1 = 0xDA, rdid2 = 0xDB, rdid3 = 0xDC;

    // ---- helpers ---------------------------------------------------------------------

    static void forget() {
        entries_ = 0;
        errors0_ = 0;
        errors1_ = 0;
        wrapper_ = 0;
    }
    static void fresh() {
        D::disable_interrupt();
        Desk::feed(false);
        D::reset_block();
        // The manual gives no time for the regulator's and the PLL's status
        // to fall, and either may raise a flag as it does.
        (void)dark();
        D::clear_wrapper_flags(Wisr::flags);
        // An interrupt the core latched while its vector was closed is taken
        // here, where the block has no flag, and not in the letter.
        D::enable_interrupt();
        settle();
        D::disable_interrupt();
        forget();
    }
    /// The regulator and the PLL seen off, a millisecond after they were
    /// stopped at the latest.
    static bool dark() {
        return wait([] { return !D::regulator_ready() && !D::pll_locked(); }, us(1'000));
    }
    static bool unlocked() {
        return wait([] { return !D::pll_locked(); }, us(100));
    }
    /// The word at a register's offset.
    static uint32_t held(const Register& r) { return (&D::regs().VR)[r.offset / 4u]; }

    /// The configuration's registers: what a refused verb must not have
    /// touched, and what a disabled host must keep.
    static constexpr bool is_configuration(const Register& r) {
        for (uint8_t i = 0; i < r.field_count; ++i) {
            if (r.fields[i].access != Access::rw) {
                return false;
            }
        }
        for (const uint16_t live : {Regs::Cr::reg.offset, Regs::Pctlr::reg.offset, Regs::Ghcr::reg.offset,
                                    Regs::Lcvcidr::reg.offset}) {
            if (r.offset == live) {
                return false;
            }
        }
        return true;
    }
    struct Snapshot {
        uint32_t word[Regs::block.register_count] = {};
    };
    static void snap(Snapshot& s) {
        uint8_t i = 0;
        for (const Register& r : Regs::registers) {
            s.word[i++] = is_configuration(r) ? held(r) : 0u;
        }
    }
    static bool unmoved(const Snapshot& s) {
        bool same = true;
        uint8_t i = 0;
        for (const Register& r : Regs::registers) {
            if (is_configuration(r) && held(r) != s.word[i]) {
                say(r.name, " moved from ", hex(s.word[i]), " to ", hex(held(r)));
                same = false;
            }
            ++i;
        }
        return same;
    }

    static constexpr DsiHostConfig host_with(bool commands_low, bool long_low) {
        DsiHostConfig h = Desk::link.host;
        h.commands_low_power = commands_low;
        h.long_writes_low_power = long_low;
        return h;
    }
    /// The link up in the adapted command mode, a line in a command, the
    /// panel awake and set. The first turn-around after an enable may carry
    /// the panel's report of the lanes' move: it is read here and printed.
    static bool up(const DsiHostConfig& host = Desk::link.host, bool automatic = false, bool clock_high = true) {
        bool ok = D::init(Desk::clkin_hz, Desk::link) && D::host(host) && D::colour(DsiColor::rgb888, Desk::panel) &&
                  D::command_mode(width) && D::te_source(true) && D::adapted_refresh(automatic, false);
        D::enable();
        ok = greet() && ok;
        D::clock_lane(clock_high);
        if (!ok) {
            say("the link did not come up");
        }
        return ok;
    }
    static bool greet() {
        uint8_t mode = 0;
        bool ok = D::dcs_read(rddpm, &mode, 1) == DsiStatus::ok;
        const uint32_t e0 = D::errors0();
        const uint32_t e1 = D::errors1();
        if ((e0 | e1) != 0u) {
            say("after the enable: ISR0 ", hex(e0), ", ISR1 ", hex(e1));
        }
        if ((mode & 0x10u) == 0u) {
            ok = D::dcs_write(slpout) == DsiStatus::ok && ok;
            pause(us(Desk::wake_us) + us(5));
        }
        ok = D::dcs_write(colmod, 0x77) == DsiStatus::ok && ok;
        ok = D::dcs_write(madctl, Desk::address_mode) == DsiStatus::ok && ok;
        // The long writes go out in high speed, which the panel follows only
        // once it has been spoken to.
        D::clock_lane(true);
        ok = window(0, width - 1u, 0, height - 1u) && ok;
        ok = D::dcs_write(dispon) == DsiStatus::ok && ok;
        return ok && quiet();
    }
    static bool window(uint16_t x0, uint16_t x1, uint16_t y0, uint16_t y1) {
        const auto pair = [](uint8_t command, uint16_t from, uint16_t to) {
            const uint8_t p[4] = {static_cast<uint8_t>(from >> 8), static_cast<uint8_t>(from & 0xFFu),
                                  static_cast<uint8_t>(to >> 8), static_cast<uint8_t>(to & 0xFFu)};
            return D::dcs_write(command, p, 4) == DsiStatus::ok;
        };
        return pair(caset, x0, x1) && pair(raset, y0, y1);
    }
    /// Every packet gone and nothing awaited. The FIFOs tell what is left to
    /// start and not what is on the lines, and the longest packet here is
    /// eleven bytes: in low power, two periods a bit of an escape clock of
    /// 10 MHz or more (half of 18.14.3's ceiling, by its own divider), 18 us.
    static bool quiet() {
        const bool gone =
            wait([] { return D::command_fifo_empty() && D::write_fifo_empty() && !D::read_busy(); }, us(5'000));
        settle();
        return gone;
    }
    static uint8_t ask(uint8_t command) {
        uint8_t b = 0xEE;
        (void)D::dcs_read(command, &b, 1);
        return b;
    }
    static bool clean() {
        const uint32_t e0 = D::errors0();
        const uint32_t e1 = D::errors1();
        if ((e0 | e1) != 0u) {
            say("ISR0 ", hex(e0), ", ISR1 ", hex(e1));
        }
        return (e0 | e1) == 0u;
    }
    /// A refresh launched, once the last one is wholly over, and its end
    /// waited for: two frames at the most, for the LTDC may have one to
    /// finish.
    static bool one_refresh() {
        const bool free = wait([] { return !D::busy() && !D::ltdc_flow(); }, us(2u * frame_us + 100u));
        D::clear_wrapper_flags(Wisr::erif);
        D::ltdc_flow(true);
        return free && wait([] { return (D::wrapper_flags() & Wisr::erif) != 0u; }, us(2u * frame_us + 100u));
    }
    static bool reads(const Register& r, uint32_t value) {
        const uint32_t found = held(r);
        if (found != value) {
            say(r.name, " holds ", hex(found), ", not ", hex(value));
        }
        return found == value;
    }

    // ---- a: reset ---------------------------------------------------------------------

    static void reset_values() {
        auto& b = Desk::bench;
        D::clock(false);
        const bool shut = !D::clock();
        D::clock(true);
        b.verdict("the gate closes and opens", shut && D::clock());
        fresh();
        D::regs().CCR = 0x0203u;
        D::regs().VLCR = 0x1234u;
        D::regs().WCFGR = 0x003Bu;
        D::regs().WIER = 0x2003u;
        D::regs().IER[1] = 0x0002u;
        D::force_errors(1u, 1u);
        settle();
        D::reset_block();
        b.verdict("the reset line leaves the gate open", D::clock());
        bool ok = true;
        for (const Register& r : Regs::registers) {
            // GPDR's read takes a word from a FIFO; FIR and WIFCR give
            // nothing back.
            if (r.bits(Access::port) != 0u || r.bits(Access::w) != 0u || r.offset == Regs::Psr::reg.offset) {
                continue;
            }
            const uint32_t found = held(r) & r.defined();
            if (found != r.reset) {
                say(r.name, " holds ", hex(found));
                ok = false;
            }
        }
        b.verdict("every register holds its reset value, the version among them", ok);
        b.verdict("the driver reads that version", D::version() == Regs::Vr::reg.reset);
        // 18.15.40 prints 0x1528; with the D-PHY unpowered a part may differ.
        say("DSI_PSR reads ", hex(static_cast<uint32_t>(D::regs().PSR)), " with the regulator off");
        b.verdict("nothing runs: no regulator, no PLL, no host, no refresh, no read",
                  !D::regulator_ready() && !D::pll_locked() && !D::pll_on() && !D::enabled() && !D::busy() &&
                      !D::ltdc_flow() && !D::read_busy());
        b.verdict("command mode on two lanes, the colour coding the first",
                  D::in_command_mode() && D::lanes() == DsiLanes::two && D::colour() == DsiColor::rgb565_1);
    }

    // ---- b: the regulator and the PLL ------------------------------------------------------

    static bool triple(const DsiPllConfig& c) {
        const DsiPllConfig r = D::pll_config();
        return r.ndiv == c.ndiv && r.idf == c.idf && r.odf == c.odf;
    }
    static bool flagged(uint32_t mask) {
        return wait([mask] { return (D::wrapper_flags() & mask) == mask; }, us(300));
    }
    static void supply() {
        auto& b = Desk::bench;
        fresh();
        const bool one_poll = D::regulator(true, 1);
        uint32_t t0 = Desk::cycles();
        const bool ready = D::regulator(true);
        say("the regulator is ready ", (Desk::cycles() - t0) / us(1), " us after it was asked for");
        b.verdict("a wait of one poll ends in false, and a longer one finds the regulator ready",
                  !one_poll && ready && D::regulator_ready());
        b.verdict("... with its flag", flagged(Wisr::rrif));

        const bool refused = !D::pll(Desk::clkin_hz, DsiPllConfig{.ndiv = 126, .idf = 1, .odf = 1});
        b.verdict("a triple out of 18.12.5's ranges is refused with the PLL left off",
                  refused && !D::pll_on() && triple(DsiPllConfig{0, 0, 1}));
        t0 = Desk::cycles();
        const bool locked = D::pll(Desk::clkin_hz, Desk::link.pll);
        const uint32_t lock = (Desk::cycles() - t0) / us(1);
        b.verdict("the PLL locks on the link's triple", locked && D::pll_locked() && D::pll_on() && triple(Desk::link.pll));
        // DS11189 table 47: tLOCK is 200 us at most.
        b.at_most("its lock time", lock, 200u, "us");
        b.verdict("... with its flag, and no unlock", flagged(Wisr::plllif) && (D::wrapper_flags() & Wisr::plluif) == 0u);

        D::clear_wrapper_flags(Wisr::plllif);
        b.verdict("a flag cleared alone leaves the others and the status",
                  (D::wrapper_flags() & Wisr::flags) == Wisr::rrif && D::pll_locked() && D::regulator_ready());
        const bool kept = !D::pll(Desk::clkin_hz, DsiPllConfig{.ndiv = 62, .idf = 1, .odf = 3});
        b.verdict("a refused triple leaves a running PLL alone", kept && D::pll_locked() && triple(Desk::link.pll));

        const bool moved = D::pll(Desk::clkin_hz, Desk::other);
        b.verdict("another triple is taken with the PLL stopped around it",
                  moved && triple(Desk::other) && flagged(Wisr::plllif));
        D::pll_off();
        const bool dropped = unlocked();
        b.verdict("PLLEN cleared drops the lock, the triple kept",
                  dropped && !D::pll_on() && triple(Desk::other) && D::regulator_ready());
        say("a PLL stopped by software ", (D::wrapper_flags() & Wisr::plluif) != 0u ? "raises" : "does not raise",
            " the unlock flag");
        const bool off = D::regulator(false);
        b.verdict("REGEN cleared takes the ready status down",
                  off && wait([] { return !D::regulator_ready(); }, us(1'000)));
        fresh();
    }

    // ---- c: refusals --------------------------------------------------------------------------

    static constexpr DsiVideoTiming link_frame = dsi_video_timing(Desk::panel, Desk::pixel_hz, lane_byte_hz);
    static_assert(dsi_line_fits(link_frame, DsiColor::rgb888, DsiLanes::two));

    static void refusals() {
        auto& b = Desk::bench;
        fresh();
        DsiConfig bad = Desk::link;
        bad.bit_rate_hz += 8u;
        D::clock(false);
        const bool all = !D::init(Desk::clkin_hz, bad);
        b.verdict("init() refuses a rate that is not the triple's, before the gate", all && !D::clock());
        D::clock(true);

        (void)up();
        Snapshot s;
        snap(s);
        const bool running = !D::phy(Desk::link.phy, 80'000'000u) && !D::host(DsiHostConfig{.virtual_channel = 1}) &&
                             !D::colour(DsiColor::rgb565_1, Desk::panel) && !D::te_source(false, true) &&
                             !D::adapted_refresh(true, true) && !D::command_mode(16) &&
                             !D::video(DsiVideoConfig{}, link_frame);
        b.verdict("every configuring verb refuses while the host is enabled", running);
        b.verdict("... and wrote nothing", unmoved(s));
        uint8_t buffer[4] = {};
        const uint8_t none = 0;
        b.verdict("a read of no byte, or into nowhere, and a long write from nowhere are refused",
                  D::dcs_read(rdid1, buffer, 0) == DsiStatus::refused &&
                      D::dcs_read(rdid1, nullptr, 1) == DsiStatus::refused &&
                      D::long_write(DsiDataType::dcs_long_write, nullptr, 3) == DsiStatus::refused);
        b.verdict("256 parameters of a DCS command and three of a generic read are refused",
                  D::dcs_write(nop, &none, 256) == DsiStatus::refused &&
                      D::generic_read(buffer, 3, buffer, 1) == DsiStatus::refused);
        b.verdict("... none of them on the link", quiet() && clean());

        D::disable();
        snap(s);
        DsiPhyConfig phy = Desk::link.phy;
        phy.timing.clock_hs2lp = 1024;
        bool refused = !D::phy(phy, Desk::link.bit_rate_hz) && !D::phy(Desk::link.phy, 0);
        phy = Desk::link.phy;
        phy.timing.max_read_time = 0x8000;
        refused = refused && !D::phy(phy, Desk::link.bit_rate_hz);
        refused = refused && !D::host(DsiHostConfig{.escape_divider = 1}) && !D::host(DsiHostConfig{.virtual_channel = 4});
        b.verdict("a time past its field, no bit rate, an escape clock stopped, a fifth channel", refused);
        const auto video = [](auto change) {
            DsiVideoConfig c{};
            DsiVideoTiming t = link_frame;
            change(c, t);
            return D::video(c, t);
        };
        using C = DsiVideoConfig&;
        using T = DsiVideoTiming&;
        refused = !video([](C, T t) { t.hline = static_cast<uint16_t>(t.hsa + t.hbp); }) &&
                  !video([](C, T t) { t.hline = static_cast<uint16_t>(t.hsa + t.hbp + (width * 3u + 6u) / 2u); }) &&
                  !video([](C, T t) { t.vsa = 1024; }) && !video([](C, T t) { t.width = 0; }) &&
                  !video([](C c, T) { c.chunks = 8192; }) && !video([](C c, T) { c.null_bytes = 8192; }) &&
                  !video([](C c, T) { c.packet_pixels = 16384; });
        // The verb asks the colour coding and the lanes the registers hold.
        b.verdict("a line with no room for its pixels, a field past its bits, no pixel, too many chunks", refused);
        b.verdict("... and a refusal wrote nothing", unmoved(s));
        b.verdict("a line with one clock to spare is taken",
                  video([](C, T t) { t.hline = static_cast<uint16_t>(t.hsa + t.hbp + (width * 3u + 6u) / 2u + 1u); }));
        b.verdict("a write and a read are refused while the host is disabled",
                  D::dcs_write(nop) == DsiStatus::refused && D::dcs_read(rdid1, buffer, 1) == DsiStatus::refused &&
                      D::dcs_write(nop, buffer, 4) == DsiStatus::refused);
        fresh();
    }

    // ---- d: words ------------------------------------------------------------------------------

    static void words() {
        auto& b = Desk::bench;
        fresh();
        // The numbers are the bit maps' of 18.15 and 18.16, written out.
        DsiPhyConfig phy{};
        phy.lanes = DsiLanes::one;
        phy.clock_lane_hs = false;
        phy.timing = DsiPhyTiming{.clock_hs2lp = 0x12B, .clock_lp2hs = 0x2A5, .data_hs2lp = 0x9C, .data_lp2hs = 0x47,
                                  .max_read_time = 0x5678, .stop_wait = 0xA5};
        D::regs().WPCR[0] = 0x0800'0040u;   // a custom time and a swapped lane, not phy()'s
        bool ok = D::phy(phy, 600'000'000u);
        ok = ok && reads(Regs::Wpcr0::reg, 0x0800'0046u) && reads(Regs::Pconfr::reg, 0xA500u) && reads(Regs::Clcr::reg, 0u);
        b.verdict("one lane at 600 Mbit/s: UIX4 is 6, as 18.14.2 works out, the rest of WPCR0 kept", ok);
        b.verdict("the clock lane's two times are the larger of the pair (ES0321 2.8.2)",
                  reads(Regs::Cltcr::reg, 0x02A5'02A5u));
        b.verdict("the data lanes' times and the longest read", reads(Regs::Dltcr::reg, 0x9C47'5678u));
        const DsiPhyTiming t = D::phy_timing();
        b.verdict("read back as given, the clock lane's pair raised",
                  t.clock_hs2lp == 0x2A5 && t.clock_lp2hs == 0x2A5 && t.data_hs2lp == 0x9C && t.data_lp2hs == 0x47 &&
                      t.max_read_time == 0x5678 && t.stop_wait == 0xA5 && D::lanes() == DsiLanes::one && D::uix4() == 6u);
        phy.timing.clock_hs2lp = 0x3F0;
        phy.lanes = DsiLanes::two;
        phy.clock_lane_hs = true;
        ok = D::phy(phy, 80'000'000u) && reads(Regs::Cltcr::reg, 0x03F0'03F0u) && reads(Regs::Pconfr::reg, 0xA501u) &&
             reads(Regs::Clcr::reg, 1u) && D::uix4() == 50u;
        phy.automatic_clock_lane = true;
        ok = ok && D::phy(phy, 80'000'000u) && reads(Regs::Clcr::reg, 3u);
        D::clock_lane(false);
        ok = ok && !D::clock_lane() && reads(Regs::Clcr::reg, 2u);
        D::clock_lane(true);
        b.verdict("two lanes, the clock lane in high speed and automatic, one bit moved alone",
                  ok && D::clock_lane() && reads(Regs::Clcr::reg, 3u));

        DsiHostConfig h{};
        h.escape_divider = 0x35;
        h.timeout_divider = 0xC2;
        h.bus_turn_around = h.ecc_receive = h.crc_receive = false;
        h.commands_low_power = h.long_writes_low_power = false;
        h.virtual_channel = 2;
        h.hs_tx_timeout = 0x1122;
        h.lp_rx_timeout = 0x3344;
        h.hs_read_timeout = 0x5566;
        h.lp_read_timeout = 0x7788;
        h.hs_write_timeout = 0x99AA;
        h.lp_write_timeout = 0xBBCC;
        h.bta_timeout = 0xDDEE;
        h.lp_largest_packet = 0x5A;
        h.lp_largest_packet_active = 0xC3;
        ok = D::host(h) && reads(Regs::Ccr::reg, 0xC235u) && reads(Regs::Pcr::reg, 0u) && reads(Regs::Cmcr::reg, 0u) &&
             reads(Regs::Gvcidr::reg, 2u) && reads(Regs::Lvcidr::reg, 2u) && reads(Regs::Tccr0::reg, 0x1122'3344u) &&
             reads(Regs::Tccr1::reg, 0x5566u) && reads(Regs::Tccr2::reg, 0x7788u) && reads(Regs::Tccr3::reg, 0x99AAu) &&
             reads(Regs::Tccr4::reg, 0xBBCCu) && reads(Regs::Tccr5::reg, 0xDDEEu) && reads(Regs::Lpmcr::reg, 0x005A'00C3u);
        b.verdict("the host's dividers, channels, counters and low-power sizes",
                  ok && D::escape_divider() == 0x35 && D::virtual_channel() == 2 && !D::commands_low_power() &&
                      !D::long_writes_low_power());
        // 18.15.24: the type in 5:0, the channel in 7:6, the bytes above.
        b.verdict("a packet's header", D::header(DsiDataType::dcs_long_write, 0xA1, 0xB2) == 0x00B2'A1B9u);
        const auto bit = [&h](bool DsiHostConfig::* member, const Register& r, uint32_t value) {
            DsiHostConfig one = h;
            one.*member = true;
            return D::host(one) && reads(r, value);
        };
        using H = DsiHostConfig;
        b.verdict("the protocol's five bits, each its own",
                  bit(&H::eotp_transmit, Regs::Pcr::reg, 0x01) && bit(&H::eotp_receive, Regs::Pcr::reg, 0x02) &&
                      bit(&H::bus_turn_around, Regs::Pcr::reg, 0x04) && bit(&H::ecc_receive, Regs::Pcr::reg, 0x08) &&
                      bit(&H::crc_receive, Regs::Pcr::reg, 0x10));
        ok = bit(&H::acknowledge_request, Regs::Cmcr::reg, 0x2) && bit(&H::te_acknowledge, Regs::Cmcr::reg, 0x1) &&
             bit(&H::presp_once_per_frame, Regs::Tccr3::reg, 0x0100'99AAu);
        ok = ok && bit(&H::commands_low_power, Regs::Cmcr::reg, 0x0107'3F00u) && D::commands_low_power() &&
             !D::long_writes_low_power();
        ok = ok && bit(&H::long_writes_low_power, Regs::Cmcr::reg, 0x0008'4000u) && D::long_writes_low_power() &&
             !D::commands_low_power();
        b.verdict("the acknowledges, the once-a-frame counter, the commands' low power, the long writes' apart", ok);

        ok = true;
        for (uint8_t c = 0; c < 6u; ++c) {
            const auto colour = static_cast<DsiColor>(c);
            ok = ok && D::colour(colour, Desk::panel) && D::colour() == colour && reads(Regs::Lcolcr::reg, c) &&
                 Regs::Wcfgr::colmux.in(held(Regs::Wcfgr::reg)) == c;
        }
        ok = ok && D::colour(DsiColor::rgb666_2, Desk::panel, true) && reads(Regs::Lcolcr::reg, 0x104u);
        b.verdict("a colour coding goes into the host and the wrapper alike, the loose packing beside it", ok);
        LtdcTiming p = Desk::panel;
        p.hsync_polarity = p.vsync_polarity = p.de_polarity = LtdcPolarity::active_high;
        ok = D::colour(DsiColor::rgb888, p) && reads(Regs::Lpcr::reg, 0u);
        p.hsync_polarity = LtdcPolarity::active_low;
        ok = ok && D::colour(DsiColor::rgb888, p) && reads(Regs::Lpcr::reg, 4u);
        p.hsync_polarity = LtdcPolarity::active_high;
        p.vsync_polarity = LtdcPolarity::active_low;
        ok = ok && D::colour(DsiColor::rgb888, p) && reads(Regs::Lpcr::reg, 2u);
        p.vsync_polarity = LtdcPolarity::active_high;
        p.de_polarity = LtdcPolarity::active_low;
        b.verdict("a 1 for each of the LTDC's signals that is active low",
                  ok && D::colour(DsiColor::rgb888, p) && reads(Regs::Lpcr::reg, 1u));

        // WCFGR holds COLMUX 5 by now, 0x0A, which every verb below keeps.
        ok = D::te_source(true) && reads(Regs::Wcfgr::reg, 0x1Au) && D::te_source(true, true) &&
             reads(Regs::Wcfgr::reg, 0x3Au) && D::te_source(false, true) && reads(Regs::Wcfgr::reg, 0x2Au) &&
             D::te_source(true) && reads(Regs::Wcfgr::reg, 0x1Au);
        ok = ok && D::adapted_refresh(true, false) && reads(Regs::Wcfgr::reg, 0x5Au) && D::adapted_refresh(false, true) &&
             reads(Regs::Wcfgr::reg, 0x9Au) && D::adapted_refresh(false, false) && reads(Regs::Wcfgr::reg, 0x1Au);
        b.verdict("the tearing effect's source and edge, the automatic refresh and the halt's edge", ok);
        D::regs().MCR = 0u;
        ok = D::command_mode(0xABCD) && D::in_command_mode() && reads(Regs::Mcr::reg, 1u) &&
             reads(Regs::Wcfgr::reg, 0x1Bu) && reads(Regs::Lccr::reg, 0xABCDu);
        b.verdict("the adapted command mode in both halves, and the pixels of a command", ok);
        fresh();
    }

    // ---- e: video mode's words ------------------------------------------------------------------

    static void video_words() {
        auto& b = Desk::bench;
        fresh();
        // 18.14.6's example: a 50 ns pixel over an 8 ns lane byte clock.
        constexpr LtdcTiming example{.hsync = 8, .hbp = 8, .width = 480, .hfp = 24,
                                     .vsync = 2, .vbp = 2, .height = 640, .vfp = 4};
        const DsiVideoTiming t = dsi_video_timing(example, 20'000'000u, 125'000'000u);
        DsiVideoConfig c{};
        bool ok = D::colour(DsiColor::rgb888, Desk::panel) && D::command_mode(100) && D::video(c, t);
        ok = ok && reads(Regs::Vlcr::reg, 3250u) && reads(Regs::Vhsacr::reg, 50u) && reads(Regs::Vhbpcr::reg, 50u) &&
             reads(Regs::Vvsacr::reg, 2u) && reads(Regs::Vvbpcr::reg, 2u) && reads(Regs::Vvfpcr::reg, 4u) &&
             reads(Regs::Vvacr::reg, 640u) && reads(Regs::Vpcr::reg, 480u) && reads(Regs::Vccr::reg, 0u) &&
             reads(Regs::Vnpcr::reg, 0u);
        b.verdict("the worked example of 18.14.6 comes out as printed", ok);
        b.verdict("video mode in the host and in the wrapper, the colour kept",
                  !D::in_command_mode() && reads(Regs::Mcr::reg, 0u) && reads(Regs::Wcfgr::reg, 0x0Au));
        const DsiVideoTiming r = D::video_timing();
        b.verdict("the frame reads back", r.hsa == 50 && r.hbp == 50 && r.hline == 3250 && r.vsa == 2 && r.vbp == 2 &&
                                              r.vfp == 4 && r.va == 640 && r.width == 480);
        DsiVideoTiming u = t;
        u.hline = 0x7001;
        u.hsa = 0x801;
        u.hbp = 0x902;
        u.vsa = 0x203;
        u.vbp = 0x304;
        u.vfp = 0x2A5;
        u.va = 0x2006;
        c.packet_pixels = 0x2107;
        c.chunks = 0x1108;
        c.null_bytes = 0x1009;
        ok = D::video(c, u) && reads(Regs::Vlcr::reg, 0x7001u) && reads(Regs::Vhsacr::reg, 0x801u) &&
             reads(Regs::Vhbpcr::reg, 0x902u) && reads(Regs::Vvsacr::reg, 0x203u) && reads(Regs::Vvbpcr::reg, 0x304u) &&
             reads(Regs::Vvfpcr::reg, 0x2A5u) && reads(Regs::Vvacr::reg, 0x2006u) && reads(Regs::Vpcr::reg, 0x2107u) &&
             reads(Regs::Vccr::reg, 0x1108u) && reads(Regs::Vnpcr::reg, 0x1009u);
        b.verdict("each number in its own register, to its last bit", ok);

        DsiVideoConfig off{};
        off.lp_hfp = off.lp_hbp = off.lp_vact = off.lp_vfp = off.lp_vbp = off.lp_vsa = off.lp_commands = false;
        const auto bit = [&off, &t](bool DsiVideoConfig::* member, uint32_t value) {
            DsiVideoConfig one = off;
            one.*member = true;
            return D::video(one, t) && reads(Regs::Vmcr::reg, value);
        };
        using V = DsiVideoConfig;
        ok = D::video(off, t) && reads(Regs::Vmcr::reg, 0u) && bit(&V::lp_vsa, 1u << 8) && bit(&V::lp_vbp, 1u << 9) &&
             bit(&V::lp_vfp, 1u << 10) && bit(&V::lp_vact, 1u << 11) && bit(&V::lp_hbp, 1u << 12) &&
             bit(&V::lp_hfp, 1u << 13) && bit(&V::frame_bta_ack, 1u << 14) && bit(&V::lp_commands, 1u << 15);
        b.verdict("each return to low power, the acknowledge and the commands' bit", ok);
        ok = bit(&V::loosely_packed, 0u) && reads(Regs::Lcolcr::reg, 0x105u) && D::video(off, t) &&
             reads(Regs::Lcolcr::reg, 0x5u);
        off.type = DsiVideoType::sync_events;
        ok = ok && D::video(off, t) && reads(Regs::Vmcr::reg, 1u);
        off.type = DsiVideoType::burst;
        b.verdict("the loose packing, the sync events, the burst", ok && D::video(off, t) && reads(Regs::Vmcr::reg, 2u));
        D::pattern(DsiPattern::vertical_bars);
        ok = D::pattern_on() && reads(Regs::Vmcr::reg, 0x0001'0002u);
        D::pattern(DsiPattern::horizontal_bars);
        ok = ok && reads(Regs::Vmcr::reg, 0x0101'0002u) && D::video(off, t) && reads(Regs::Vmcr::reg, 0x0101'0002u);
        D::pattern(DsiPattern::ber);
        ok = ok && reads(Regs::Vmcr::reg, 0x0011'0002u);
        D::pattern(DsiPattern::off);
        b.verdict("the pattern generator's three, kept across a configuration",
                  ok && !D::pattern_on() && reads(Regs::Vmcr::reg, 2u));
        fresh();
    }

    // ---- f: the generic interface ------------------------------------------------------------------

    static void talk() {
        auto& b = Desk::bench;
        fresh();
        b.verdict("the link comes up and the panel takes its setting", up());
        uint8_t id[4] = {0xEE, 0xEE, 0xEE, 0xEE};
        bool ok = D::dcs_read(rdid1, &id[0], 1) == DsiStatus::ok && D::dcs_read(rdid2, &id[1], 1) == DsiStatus::ok &&
                  D::dcs_read(rdid3, &id[2], 1) == DsiStatus::ok;
        say("the panel's identity: ", hex(id[0]), " ", hex(id[1]), " ", hex(id[2]));
        b.verdict("three reads answered, a byte each and no more", ok && id[3] == 0xEE);
        for (uint8_t i = 0; i < 16u; ++i) {
            ok = ok && ask(rdid1) == id[0] && ask(rdid2) == id[1] && ask(rdid3) == id[2];
        }
        b.verdict("the same three, sixteen times over", ok);
        ok = true;
        for (const uint8_t v : {0x55, 0x66, 0x77}) {
            // RDDCOLMOD gives the interface's format in its low three bits.
            ok = ok && D::dcs_write(colmod, v) == DsiStatus::ok && (ask(rddcolmod) & 7u) == (v & 7u);
        }
        b.verdict("a command with a parameter: three pixel formats read back", ok);
        ok = D::dcs_write(madctl, 0x00) == DsiStatus::ok && (ask(rddmadctl) & 0xE0u) == 0u &&
             D::dcs_write(madctl, 0x60) == DsiStatus::ok && (ask(rddmadctl) & 0xE0u) == 0x60u;
        b.verdict("... and two address modes", ok);
        ok = D::dcs_write(dispoff) == DsiStatus::ok;
        pause(us(2u * Desk::settle_us));
        ok = ok && (ask(rddpm) & 4u) == 0u && D::dcs_write(dispon) == DsiStatus::ok;
        pause(us(2u * Desk::settle_us));
        b.verdict("a command alone: the display off, then on, in the power mode", ok && (ask(rddpm) & 4u) != 0u);
        const uint8_t one[1] = {0x55};
        ok = D::dcs_write(colmod, one, 1) == DsiStatus::ok && (ask(rddcolmod) & 7u) == 5u &&
             D::dcs_write(nop, one, 0) == DsiStatus::ok && quiet();
        b.verdict("a parameter list of one, and of none", ok && D::dcs_write(colmod, 0x77) == DsiStatus::ok && quiet());
        b.verdict("no error on the host's side", clean());

        // An answer nobody collected must not be the next read's.
        const uint8_t size = 1;
        ok = D::short_write(DsiDataType::set_maximum_return_packet_size, size, 0) == DsiStatus::ok &&
             D::short_write(DsiDataType::dcs_read, rddcolmod, 0) == DsiStatus::ok &&
             wait([] { return !D::read_fifo_empty() && !D::read_busy(); }, us(5'000));
        b.verdict("a read answered with nobody waiting leaves the answer in its FIFO", ok);
        b.verdict("... and the next read gives its own", ask(rdid2) == id[1] && ask(rdid1) == id[0] && D::read_fifo_empty());
        D::disable();
        fresh();
    }

    // ---- g: the FIFOs ----------------------------------------------------------------------------------

    static void fifos() {
        auto& b = Desk::bench;
        fresh();
        (void)up();
        bool ok = true;
        for (uint8_t i = 0; i < 32u; ++i) {
            ok = window(0, static_cast<uint16_t>(width - 1u), 0, static_cast<uint16_t>(height - 1u)) && ok;
            ok = D::dcs_write(colmod, (i & 1u) != 0u ? 0x77 : 0x55) == DsiStatus::ok && ok;
        }
        b.verdict("96 commands one after the other, 64 of them long: no FIFO overrun, no payload missing",
                  ok && quiet() && clean() && (ask(rddcolmod) & 7u) == 7u);

        // Slowly out: 26 words behind the 26 of the packet before, in low
        // power, find the payload FIFO full where it is shorter than the two.
        fresh();
        ok = up(host_with(true, true));
        static constexpr uint8_t zeros[100] = {};
        for (uint8_t i = 0; i < 6u; ++i) {
            ok = D::dcs_write(nop, zeros, 100) == DsiStatus::ok && ok;
        }
        ok = quiet() && ok;
        pause(us(500));   // the last one's 107 bytes: 171 us at 10 MHz of escape clock
        b.verdict("six packets of 101 bytes in low power: no word lost", ok && clean());

        // Table 135: a header before its payload is complete.
        D::regs().GHCR = D::header(DsiDataType::dcs_long_write, 8, 0);
        const bool short_of = wait([] {
            seen1_ |= D::errors1();
            return (seen1_ & Isr1::gptxe) != 0u;
        }, us(5'000));
        b.verdict("a header sent before its payload raises GPTXE, which is what the order is for", short_of);
        seen1_ = 0;

        fresh();
        (void)up();
        (void)D::errors1();
        (void)static_cast<uint32_t>(D::regs().GPDR);
        settle();
        b.verdict("an empty read FIFO read raises GPRDE", D::errors1() == Isr1::gprde.mask);

        // The payload's depth, a FIFO filled with no header to take it.
        uint32_t depth = 0;
        while (depth < 4096u && (D::regs().GPSR & Regs::Gpsr::pwrff) == 0u) {
            D::regs().GPDR = 0u;
            ++depth;
        }
        ok = D::errors1() == 0u;
        D::regs().GPDR = 0u;
        settle();
        say("the payload FIFO holds ", depth, " words");
        b.verdict("a word past a full payload FIFO raises GPWRE, and none before it",
                  ok && depth < 4096u && D::errors1() == Isr1::gpwre.mask && !D::write_fifo_empty());
        const uint8_t four[4] = {0, 0, 0, 0};
        b.verdict("a long write into it runs out of time and sends nothing",
                  D::long_write(DsiDataType::dcs_long_write, four, 4, 50) == DsiStatus::timeout && D::command_fifo_empty());
        D::disable();
        D::enable();
        b.verdict("the host disabled empties it", wait([] {
            return D::write_fifo_empty() && D::command_fifo_empty() && D::read_fifo_empty();
        }, us(100)));
        (void)greet();
        (void)clean();

        // The commands' depth, with a stream chosen and none running: the
        // link takes at most one of them.
        D::disable();
        ok = D::video(DsiVideoConfig{}, link_frame);
        D::enable();
        depth = 0;
        while (depth < 4096u && (D::regs().GPSR & Regs::Gpsr::cmdff) == 0u) {
            D::regs().GHCR = D::header(DsiDataType::dcs_short_write_0, nop, 0);
            ++depth;
        }
        ok = ok && D::errors1() == 0u;
        b.verdict("a short write behind a queue runs out of time",
                  D::short_write(DsiDataType::dcs_short_write_0, nop, 0, 50) == DsiStatus::timeout);
        D::regs().GHCR = D::header(DsiDataType::dcs_short_write_0, nop, 0);
        settle();
        say("the command FIFO takes ", depth, " headers with no stream to carry them");
        b.verdict("a header past a full command FIFO raises GCWRE, and none before it",
                  ok && depth < 4096u && D::errors1() == Isr1::gcwre.mask);
        D::disable();
        fresh();
    }

    // ---- h: the vector ---------------------------------------------------------------------------------

    /// One event of a wrapper flag, with the vector open and `mask` enabled.
    template <typename Act>
    static uint32_t raised_by(uint32_t mask, uint32_t event, Act act) {
        D::clear_wrapper_flags(Wisr::flags);
        forget();
        D::wrapper_interrupts(mask);
        D::enable_interrupt();
        act();
        (void)wait([event] { return ((wrapper_ | D::wrapper_flags()) & event) != 0u; },
                   us(2u * frame_us + Desk::tearing_us));
        settle();
        D::disable_interrupt();
        D::wrapper_interrupts(0);
        return entries_;
    }
    static void vector() {
        auto& b = Desk::bench;
        fresh();
        // The host enabled and its clock running, the link at rest: a
        // disabled one is under reset (18.15.2).
        (void)up();
        bool shown = true;
        bool alone = true;
        bool entered = true;
        for (uint8_t i = 0; i < 34u; ++i) {
            // 21 bits of ISR0, then 13 of ISR1.
            const uint32_t m0 = i < 21u ? 1u << i : 0u;
            const uint32_t m1 = i < 21u ? 0u : 1u << (i - 21u);
            D::force_errors(m0, m1);
            settle();
            const uint32_t e1 = D::errors1();
            const uint32_t e0 = D::errors0();
            shown = shown && e0 == m0 && e1 == m1 && D::errors0() == 0u && D::errors1() == 0u;
            forget();
            D::error_interrupts(m0, m1);
            D::enable_interrupt();
            D::force_errors(0x1F'FFFFu & ~m0, 0x1FFFu & ~m1);
            settle();
            const bool silent = entries_ == 0u;
            (void)D::errors0();
            (void)D::errors1();
            D::force_errors(m0, m1);
            settle();
            D::disable_interrupt();
            alone = alone && silent;
            entered = entered && entries_ == 1u && errors0_ == m0 && errors1_ == m1;
            D::error_interrupts(0, 0);
        }
        b.verdict("each of the 34 errors, forced, shows alone and is gone with the read that shows it", shown);
        b.verdict("the 33 others raise nothing under its enable alone", alone);
        b.verdict("... and it enters the vector once, the body giving it back", entered);

        fresh();
        const auto regulator = [] {
            (void)D::regulator(false);
            pause(us(1'000));
            (void)D::regulator(true);
        };
        const auto lock = [] { (void)D::pll(Desk::clkin_hz, Desk::link.pll); };
        bool ok = raised_by(Wisr::rrif, Wisr::rrif, regulator) == 1u && wrapper_ == Wisr::rrif &&
                  (D::wrapper_flags() & Wisr::flags) == 0u;
        b.verdict("the regulator's flag, once", ok);
        ok = raised_by(Wisr::plllif, Wisr::plllif, lock) == 1u && (wrapper_ & Wisr::plllif) != 0u &&
             (D::wrapper_flags() & Wisr::flags) == 0u;
        b.verdict("the lock's flag, once", ok);
        const uint32_t others = Wisr::flags & ~Wisr::plllif;
        b.verdict("... and none with every other enable set",
                  raised_by(others & ~Wisr::plluif, Wisr::plllif, lock) == 0u &&
                      (D::wrapper_flags() & Wisr::plllif) != 0u);
        fresh();
        (void)up();
        Desk::feed(true);
        ok = raised_by(Wisr::erif, Wisr::erif, [] { D::ltdc_flow(true); }) == 1u && wrapper_ == Wisr::erif;
        b.verdict("the end of a refresh, once", ok);
        ok = D::dcs_write(teon, 0) == DsiStatus::ok && quiet();
        b.verdict("the tearing effect", raised_by(Wisr::teif, Wisr::teif, [] {}) >= 1u && ok && wrapper_ == Wisr::teif);
        (void)D::dcs_write(teoff);
        (void)quiet();
        D::disable();
        fresh();
    }

    // ---- i: the refresh -----------------------------------------------------------------------------------

    static bool pixels(uint16_t x, uint16_t y, uint16_t n) {
        uint8_t bytes[3u * 16u + 1u];
        for (uint8_t& c : bytes) {
            c = 0xEE;
        }
        const bool ok = window(x, static_cast<uint16_t>(x + n - 1u), y, y) &&
                        D::dcs_read(ramrd, bytes, static_cast<uint16_t>(3u * n)) == DsiStatus::ok;
        bool same = ok && bytes[3u * n] == 0xEE;
        for (uint16_t i = 0; i < n; ++i) {
            const uint32_t got = (static_cast<uint32_t>(bytes[3u * i]) << 16) |
                                 (static_cast<uint32_t>(bytes[3u * i + 1u]) << 8) | bytes[3u * i + 2u];
            const uint32_t want = Desk::shown(static_cast<uint16_t>(x + i), y);
            if (same && got != want) {
                say("(", x + i, ", ", y, ") holds ", hex(got), ", shown ", hex(want));
                same = false;
            }
        }
        return same;
    }
    static void refresh() {
        auto& b = Desk::bench;
        fresh();
        (void)up();
        Desk::feed(true);
        (void)ask(rdnumed);   // the panel's count of link errors, cleared by its read
        pause(us(2u * frame_us));
        b.verdict("the LTDC runs and nothing is sent before a launch",
                  !D::busy() && !D::ltdc_flow() && (D::wrapper_flags() & Wisr::erif) == 0u);
        D::ltdc_flow(true);
        const uint32_t t0 = Desk::cycles();
        const bool began = wait([] { return D::busy(); }, us(frame_us + 100u));
        const bool ended = wait([] { return (D::wrapper_flags() & Wisr::erif) != 0u; }, us(2u * frame_us + 100u));
        const uint32_t took = (Desk::cycles() - t0) / us(1);
        b.verdict("a launch sets BUSY, and its end raises the flag", began && ended);
        // The active lines are sent in any case; a launch waits for the end
        // of at most one frame before its own.
        b.within("the refresh", took, static_cast<uint32_t>(static_cast<uint64_t>(frame_us) * height / ltdc_total_height(Desk::panel) * 9u / 10u),
                 2u * frame_us, "us");
        b.verdict("... and takes LTDCEN and BUSY down",
                  wait([] { return !D::busy() && !D::ltdc_flow(); }, us(frame_us)));
        D::clear_wrapper_flags(Wisr::erif);
        pause(us(3u * frame_us));
        b.verdict("one launch is one frame", !D::busy() && (D::wrapper_flags() & Wisr::erif) == 0u);
        uint8_t frames = 0;
        for (uint8_t i = 0; i < 10u; ++i) {
            frames = static_cast<uint8_t>(frames + (one_refresh() ? 1u : 0u));
        }
        b.equals("ten launches", frames, 10u, "ends");
        b.verdict("no error on either register over them", clean());
        b.equals("the errors the panel counted on its side", ask(rdnumed), 0u, "");
        if constexpr (Desk::reads_memory) {
            bool ok = true;
            for (uint8_t i = 0; i < 16u; ++i) {
                const auto x = static_cast<uint16_t>((width - 1u) * (i % 4u) / 3u);
                const auto y = static_cast<uint16_t>((height - 1u) * (i / 4u) / 3u);
                ok = pixels(x, y, 1) && ok;
            }
            b.verdict("sixteen pixels of the frame, corners included, read back out of the panel", ok);
            b.verdict("sixteen in a row, 48 bytes in one answer",
                      pixels(static_cast<uint16_t>(width / 2u - 8u), static_cast<uint16_t>(height / 2u), 16));
            b.verdict("no error over the reads", clean());
        }
        Desk::feed(false);
        D::disable();
        fresh();
    }

    // ---- j: the tearing effect ------------------------------------------------------------------------------

    /// The wrapper's flag counted over the desk's window, against the pin's.
    static uint32_t count(uint32_t mask, uint32_t& edges) {
        D::clear_wrapper_flags(mask);
        uint32_t n = 0;
        const uint32_t from = Desk::tearing_edges();
        const uint32_t t0 = Desk::cycles();
        while (Desk::cycles() - t0 < us(Desk::tearing_us)) {
            if ((D::wrapper_flags() & mask) != 0u) {
                D::clear_wrapper_flags(mask);
                ++n;
            }
            Desk::idle();
        }
        edges = Desk::tearing_edges() - from;
        return n;
    }
    static bool matches(const char* what, uint32_t n, uint32_t edges) {
        say(what, ": ", n, " against ", edges, " on the pin");
        // One at each end of the window may fall on one side of it only.
        return n + 1u >= edges && n <= edges + 1u;
    }
    static void tearing() {
        auto& b = Desk::bench;
        fresh();
        (void)up();
        (void)D::dcs_write(teoff);
        (void)quiet();
        pause(us(2u * Desk::settle_us));
        uint32_t edges = 0;
        uint32_t n = count(Wisr::teif, edges);
        b.verdict("no pulse asked for, no flag", n == 0u && edges == 0u);
        (void)D::dcs_write(teon, 0);
        (void)quiet();
        pause(us(2u * Desk::settle_us));
        n = count(Wisr::teif, edges);
        b.verdict("a flag for every pulse on the pin", matches("the rising edge", n, edges) && edges >= 9u);
        D::disable();
        (void)D::te_source(true, true);
        D::enable();
        (void)greet();
        n = count(Wisr::teif, edges);
        b.verdict("... and on its falling edge", matches("the falling edge", n, edges) && edges >= 9u);
        b.verdict("no refresh by itself", !D::ltdc_flow() && !D::busy() && (D::wrapper_flags() & Wisr::erif) == 0u);

        Desk::feed(true);
        D::disable();
        (void)D::te_source(true);
        (void)D::adapted_refresh(true, false);
        D::enable();
        (void)greet();
        n = count(Wisr::erif, edges);
        b.verdict("the automatic refresh ends once a pulse", matches("the refreshes", n, edges) && edges >= 9u);
        b.verdict("... with no error", clean());
        (void)D::dcs_write(teoff);
        (void)quiet();
        Desk::feed(false);
        D::disable();
        fresh();
    }

    // ---- k: the controls ---------------------------------------------------------------------------------------

    static void controls() {
        auto& b = Desk::bench;
        fresh();
        (void)up();
        D::shutdown(true);
        bool ok = D::shutdown() && !D::eight_colours() && reads(Regs::Wcr::reg, 0x0Au);
        D::eight_colours(true);
        ok = ok && D::shutdown() && D::eight_colours() && reads(Regs::Wcr::reg, 0x0Bu);
        D::shutdown(false);
        ok = ok && !D::shutdown() && D::eight_colours() && reads(Regs::Wcr::reg, 0x09u);
        D::eight_colours(false);
        b.verdict("the shutdown and the eight colours, each its own bit, the wrapper still enabled",
                  ok && D::enabled() && reads(Regs::Wcr::reg, 0x08u));
        b.verdict("the panel answers after them", (ask(rddpm) & 0x10u) != 0u && clean());

        Desk::feed(true);
        uint8_t ends = 0;
        uint8_t again = 0;
        for (uint8_t i = 0; i < 8u; ++i) {
            (void)wait([] { return !D::busy() && !D::ltdc_flow(); }, us(2u * frame_us));
            D::clear_wrapper_flags(Wisr::erif);
            D::ltdc_flow(true);
            // The control written over and over across the refresh's end, to
            // the value it has, which sends the panel nothing: a write that
            // carried LTDCEN back would launch another.
            const bool over = wait([] {
                D::shutdown(false);
                return (D::wrapper_flags() & Wisr::erif) != 0u && !D::ltdc_flow();
            }, us(2u * frame_us + 100u));
            D::clear_wrapper_flags(Wisr::erif);
            ends = static_cast<uint8_t>(ends + (over ? 1u : 0u));
            pause(us(2u * frame_us));
            if (D::busy() || (D::wrapper_flags() & Wisr::erif) != 0u) {
                ++again;
            }
        }
        b.equals("eight refreshes with a control written across their end", ends, 8u, "ends");
        b.equals("... and launched again by it", again, 0u, "times");
        Desk::feed(false);
        D::disable();
        fresh();
    }

    // ---- l: ultra-low power ---------------------------------------------------------------------------------------

    static void ultra_low_power() {
        auto& b = Desk::bench;
        fresh();
        (void)up(Desk::link.host, false, false);
        (void)quiet();
        settle();
        DsiLaneStatus s = D::lane_status();
        b.verdict("at rest every lane is in its stop state and in no other",
                  s.clock_stop && s.data0_stop && s.data1_stop && !s.clock_ulps && !s.data0_ulps && !s.data1_ulps &&
                      !s.data0_rx_ulps && !s.direction_rx);
        D::clock_lane(true);
        settle();
        s = D::lane_status();
        b.verdict("the clock lane in high speed leaves it, the data lanes do not", !s.clock_stop && s.data0_stop && s.data1_stop);

        D::ulps(false, true, true);
        const bool in = wait([] {
            const DsiLaneStatus l = D::lane_status();
            return l.data0_ulps && l.data1_ulps;
        }, us(1'000));
        s = D::lane_status();
        b.verdict("the data lanes go to ultra-low power and the clock lane does not",
                  in && !s.data0_stop && !s.data1_stop && !s.clock_ulps);
        // 18.14.9: the exit asked with the request kept, a millisecond after
        // the lanes are out, then every bit down.
        D::ulps(false, true, false);
        b.verdict("the exit keeps the request beside it", reads(Regs::Pucr::reg, 0x0Cu));
        const bool out = wait([] {
            const DsiLaneStatus l = D::lane_status();
            return !l.data0_ulps && !l.data1_ulps;
        }, us(5'000));
        pause(us(1'000));
        D::ulps(false, false, false);
        s = D::lane_status();
        b.verdict("they come out, to their stop state", out && reads(Regs::Pucr::reg, 0u) && s.data0_stop && s.data1_stop);
        b.verdict("and the panel answers", (ask(rddpm) & 0x10u) != 0u);
        D::disable();
        fresh();
    }

    // ---- m: the counters --------------------------------------------------------------------------------------------

    static constexpr uint16_t held_count = 0xF000;
    static constexpr uint32_t held_us = static_cast<uint32_t>(static_cast<uint64_t>(held_count) * 1'000'000u / lane_byte_hz);

    /// The time from the first of two packets to the second leaving its FIFO.
    template <typename First>
    static uint32_t spacing(First first) {
        (void)quiet();
        const uint32_t t0 = Desk::cycles();
        first();
        (void)D::dcs_write(nop);
        (void)wait([] { return D::command_fifo_empty(); }, us(4u * held_us));
        return (Desk::cycles() - t0) / us(1);
    }
    static void timeouts() {
        auto& b = Desk::bench;
        // 18.8.2: after a packet of its kind the link stays still for as many
        // lane byte clocks as the counter says. The bound below is that time;
        // with the counter at 0 the same two packets take the packets alone,
        // and half the counter's time is far more than two short packets.
        const auto with = [](uint16_t DsiHostConfig::* counter, bool low) {
            DsiHostConfig h = host_with(low, false);
            if (counter != nullptr) {
                h.*counter = held_count;
            }
            fresh();
            return up(h);
        };
        const auto write = [] { (void)D::dcs_write(nop); };
        const auto read = [] { (void)ask(rddpm); };
        using H = DsiHostConfig;
        bool ok = with(nullptr, true);
        b.at_most("no counter: two writes", spacing(write), held_us / 2u, "us");
        b.at_most("no counter: a read, then a write", spacing(read), held_us / 2u, "us");
        ok = with(&H::lp_write_timeout, true) && ok;
        b.at_least("LPWR_TOCNT holds the link after a write in low power", spacing(write), held_us, "us");
        ok = with(&H::lp_read_timeout, true) && ok;
        b.at_least("LPRD_TOCNT holds it after a read's request", spacing(read), held_us, "us");
        ok = with(&H::bta_timeout, true) && ok;
        b.at_least("BTA_TOCNT holds it after a turn-around", spacing(read), held_us, "us");
        ok = with(&H::hs_write_timeout, true) && ok;
        b.at_most("HSWR_TOCNT does not count a write in low power", spacing(write), held_us / 2u, "us");
        b.verdict("no error from any of them", ok && clean());

        // 18.8.1: an answer is 32 bits at the least, the escape clock is
        // 20 MHz at the most and a bit takes two of its periods, so its
        // reception lasts over 3 us and four units of two lane byte clocks,
        // 0.13 us at 500 Mbit/s and 0.8 at 80, pass in it.
        DsiHostConfig h = Desk::link.host;
        fresh();
        ok = up(h);
        D::disable();
        h.timeout_divider = 2;
        h.lp_rx_timeout = 4;
        ok = D::host(h) && ok;
        D::enable();
        uint8_t v = 0;
        const DsiStatus late = D::read(DsiDataType::dcs_read, rddpm, 0, &v, 1, 20'000);
        const uint32_t e1 = D::errors1();
        b.verdict("an answer longer than LPRX_TOCNT is cut: the read runs out of time and TOLPRX stands",
                  ok && late == DsiStatus::timeout && (e1 & Isr1::tolprx) != 0u);
        // The other counter, over 101 bytes in high speed: 50 lane byte clocks
        // on two lanes against the same eight.
        D::disable();
        h.lp_rx_timeout = 0;
        h.hs_tx_timeout = 4;
        ok = D::host(h);
        D::enable();
        static constexpr uint8_t zeros[100] = {};
        ok = D::dcs_write(nop, zeros, 100) == DsiStatus::ok && ok;
        settle();
        const uint32_t cut = D::errors1();
        b.verdict("a transmission longer than HSTX_TOCNT raises TOHSTX and no other time-out",
                  ok && (cut & (Isr1::tohstx | Isr1::tolprx)) == Isr1::tohstx.mask);
        D::disable();
        h.lp_rx_timeout = 0xFFFF;
        h.hs_tx_timeout = 0xFFFF;
        ok = D::host(h);
        D::enable();
        b.verdict("the D-PHY's enable cycled, and both counters at their longest, the panel answers",
                  ok && greet() && (ask(rddpm) & 0x10u) != 0u && (D::errors1() & (Isr1::tolprx | Isr1::tohstx)) == 0u);
        D::disable();
        fresh();
    }

    // ---- n: off and on -----------------------------------------------------------------------------------------------

    static void off_and_on() {
        auto& b = Desk::bench;
        fresh();
        (void)up();
        b.verdict("enabled is the D-PHY, its clock lane, the host and the wrapper",
                  D::enabled() && reads(Regs::Pctlr::reg, 6u) && reads(Regs::Cr::reg, 1u) && reads(Regs::Wcr::reg, 8u));
        Snapshot s;
        snap(s);
        D::disable();
        b.verdict("disabled is none of them", !D::enabled() && reads(Regs::Pctlr::reg, 0u) && reads(Regs::Cr::reg, 0u) &&
                                                  (held(Regs::Wcr::reg) & Regs::Wcr::dsien) == 0u);
        D::pll_off();
        const bool stopped = unlocked();
        const bool relocked = stopped && D::pll(Desk::clkin_hz, Desk::link.pll);
        D::enable();
        b.verdict("the configuration is still there after a disable, a stopped PLL and an enable", relocked && unmoved(s));
        b.verdict("... and so is the panel", greet() && (ask(rddpm) & 0x10u) != 0u);

        Desk::feed(true);
        D::ltdc_flow(true);
        (void)wait([] { return D::busy(); }, us(frame_us + 100u));
        pause(us(frame_us / 4u));
        D::disable();
        Desk::feed(false);
        say("a refresh cut by a disable: BUSY ", D::busy() ? "stands" : "falls", ", LTDCEN ",
            D::ltdc_flow() ? "stands" : "falls");
        D::reset_block();
        b.verdict("the reset line ends it", wait([] { return !D::busy() && !D::ltdc_flow(); }, us(100)));

        fresh();
        (void)up();
        D::release();
        const bool shut = !D::clock();
        D::release();   // of a block already given back: nothing to reach
        D::clock(true);
        b.verdict("release() leaves the host, the PLL and the regulator off and the gate closed",
                  shut && !D::enabled() && !D::pll_on() && dark());
        fresh();
    }

    // ---- o: the registers in force --------------------------------------------------------------------------------------

    static void shadow() {
        auto& b = Desk::bench;
        fresh();
        const DsiVideoTiming t{.hsa = 5, .hbp = 47, .hline = 1977, .vsa = 10, .vbp = 15, .vfp = 16, .va = 480, .width = 640};
        DsiVideoConfig c{};
        c.chunks = 3;
        c.null_bytes = 7;
        c.type = DsiVideoType::sync_events;
        (void)D::init(Desk::clkin_hz, Desk::link);
        bool ok = D::colour(DsiColor::rgb666_1, Desk::panel) && D::video(c, t);
        D::enable();
        ok = ok && !D::shadowed();
        const bool updated = D::shadow_update();
        b.verdict("an immediate update is granted and leaves the shadow on",
                  ok && updated && D::shadowed() && reads(Regs::Vscr::reg, 1u));
        ok = reads(Regs::Vlccr::reg, 1977u) && reads(Regs::Vhsaccr::reg, 5u) && reads(Regs::Vhbpccr::reg, 47u) &&
             reads(Regs::Vvsaccr::reg, 10u) && reads(Regs::Vvbpccr::reg, 15u) && reads(Regs::Vvfpccr::reg, 16u) &&
             reads(Regs::Vvaccr::reg, 480u) && reads(Regs::Vpccr::reg, 640u) && reads(Regs::Vcccr::reg, 3u) &&
             reads(Regs::Vnpccr::reg, 7u) && reads(Regs::Lcccr::reg, 3u);
        b.verdict("the registers in force hold the configuration", ok);
        // 18.15.51 gives VMCCR's bits other places than the device header.
        say("VMCR ", hex(held(Regs::Vmcr::reg)), " is ", hex(held(Regs::Vmccr::reg)), " in VMCCR");
        D::disable();
        DsiVideoTiming u = t;
        u.hline = 2222;
        ok = D::video(c, u);
        // Disabled the host is under reset (18.15.2): what is in force is
        // read, and an update asked for, with it enabled.
        D::enable();
        b.verdict("a new line waits beside the old one", ok && reads(Regs::Vlcr::reg, 2222u) && reads(Regs::Vlccr::reg, 1977u));
        ok = D::shadow_update();
        b.verdict("... until the next update", ok && reads(Regs::Vlccr::reg, 2222u));
        D::shadow(false);
        ok = !D::shadowed() && reads(Regs::Vscr::reg, 0u);
        D::shadow(true);
        b.verdict("the shadow off, and on", ok && D::shadowed() && reads(Regs::Vscr::reg, 1u));
        fresh();
    }

    // ---- p: the stream ----------------------------------------------------------------------------------------------------

    /// A read answered with the panel awake: in video mode a running stream
    /// alone carries one.
    static bool answered() {
        uint8_t v = 0xEE;
        return D::dcs_read(rddpm, &v, 1) == DsiStatus::ok && (v & 0x10u) != 0u;
    }
    static void stream() {
        auto& b = Desk::bench;
        fresh();
        (void)up();
        D::disable();
        bool ok = D::video(DsiVideoConfig{}, link_frame);
        D::enable();
        uint8_t v = 0xEE;
        // In video mode a command travels in a blanking period of the stream
        // (18.9.1), and here there is none.
        const DsiStatus alone = D::read(DsiDataType::dcs_read, rddpm, 0, &v, 1, 20'000);
        b.verdict("a read with no stream to carry it waits, and runs out of time",
                  ok && alone == DsiStatus::timeout && D::read_busy());
        Desk::feed(true);
        (void)wait([] { return D::command_fifo_empty() && !D::read_busy(); }, us(4u * frame_us));
        ok = ok && answered();
        b.verdict("a read is answered inside the stream", ok);
        (void)D::errors0();
        (void)D::errors1();
        (void)Desk::starved();
        pause(us(10u * frame_us));
        const bool starved = Desk::starved();
        const uint32_t e1 = D::errors1();
        // A stream that stopped loses nothing either: a read tells it runs.
        ok = answered();
        b.verdict("ten frames later the stream still carries a read, and no pixel was lost into the LTDC or out of it",
                  ok && !starved && (e1 & Isr1::lpwre) == 0u);
        Desk::feed(false);
        const auto bars = [](DsiPattern p) {
            D::pattern(p);
            const bool first = answered();
            (void)D::errors0();
            (void)D::errors1();
            pause(us(10u * frame_us));
            return clean() && first && answered();
        };
        b.verdict("the pattern generator's vertical bars, the LTDC stopped, carry one and raise no error",
                  bars(DsiPattern::vertical_bars));
        b.verdict("... and its horizontal bars", bars(DsiPattern::horizontal_bars));
        D::pattern(DsiPattern::off);
        D::disable();
        fresh();
    }

    // ---- q: costs ------------------------------------------------------------------------------------------------------------

    static void costs() {
        fresh();
        (void)up();
        const auto time = [](const char* what, auto verb) {
            uint32_t least = ~0u;
            for (uint8_t i = 0; i < 8u; ++i) {
                (void)quiet();
                const uint32_t t0 = Desk::cycles();
                verb();
                const uint32_t took = Desk::cycles() - t0;
                least = took < least ? took : least;
            }
            say(what, ": ", least, " cycles");
        };
        const uint8_t p[16] = {};
        uint8_t v = 0;
        time("isr() with nothing standing", [] { (void)D::isr(); });
        time("a command with a parameter", [] { (void)D::dcs_write(colmod, 0x77); });
        time("a command with sixteen", [&p] { (void)D::dcs_write(nop, p, 16); });
        time("a byte read back, the link's time in it", [&v] { (void)D::dcs_read(rddpm, &v, 1); });
        time("a launch", [] { D::ltdc_flow(false); });
        Desk::bench.verdict("measured", true);
        D::disable();
        fresh();
    }

    static inline volatile uint32_t entries_ = 0;
    static inline volatile uint32_t errors0_ = 0;
    static inline volatile uint32_t errors1_ = 0;
    static inline volatile uint32_t wrapper_ = 0;
    static inline uint32_t seen1_ = 0;
};

} // namespace brio
