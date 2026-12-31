/*
 * spi_v3_i2s_suite.hpp
 *
 * The I2S half of the suite of ST's SPI / I2S block, version 3
 * (brio/st/spi_v3.hpp): the letters 'o' to 'r', which run as they are
 * written on every chip whose block has an I2S and on the block's model on a
 * PC. It is the sibling of SpiV3Suite (test/st/spi_v3_suite.hpp), a template
 * over the same DESK and on the same jumpers: read that file's opening
 * comment first. The three wires of an I2S are three of the SPI's four, CK on
 * SCK, WS on NSS and SD on MOSI, and the desk's `host` is the master of the
 * wire. MISO is not used.
 *
 *     using I2sSuite = brio::SpiV3I2sSuite<Desk>;
 *     ...
 *     I2sSuite::letters();                       // beside SpiV3Suite's
 *     // each instance's vector:
 *     if (!I2sSuite::host_isr()) { Suite::host_isr(); }
 *     if (!I2sSuite::client_isr()) { Suite::client_isr(); }
 *
 * A vector's body here answers whether a letter of this file was waiting for
 * it, and touches no register when none was.
 *
 * Where either instance has no I2S no letter is registered, and a line on the
 * console says so.
 *
 * It judges the driver against the manual (RM0444 sections 35.7, 35.9.3,
 * 35.9.8 and 35.9.9). WHAT THE MANUAL LEAVES OPEN IS PRINTED AND NOT JUDGED:
 * which sample a slave hears first when it waits for a WS transition that
 * comes with the first clock, or before it (letter p, "started by the
 * transition"), and what the shutdown of a slave transmitter leaves of its
 * last sample, which hangs on whether TXE rises before BSY does.
 *
 * HOW A VERDICT STAYS INDEPENDENT OF THE CORE. Nothing can be loaded ahead
 * here, one half-word being all the block holds each way, so
 *
 *  - the clock is slowed to the core: pace() picks the divider from the cost
 *    of a turn of the polling loop, measured here, and goes to the master
 *    clock's longer periods when 511 kernel cycles a bit are not enough. A
 *    polled run masks interrupts, tens of half-words at the most, so that no
 *    handler of the program's comes in it;
 *  - what has to be staged to the bit, a flag, is clocked by hand: the master
 *    is then this program, moving the host's three pads as outputs;
 *  - a time is judged between two half-words of one run, so that nothing of
 *    the start is in it.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <algorithm>
#include <array>

#include "st/spi_v3.hpp"
#include "util/print.hpp"

namespace brio {

template <typename Desk>
class SpiV3I2sSuite {
    using C = typename Desk::Chip;
    using Regs = SpiV3Regs;
    using Sr = Regs::Sr;
    using H = SpiV3<C, Desk::host>;
    using P = SpiV3<C, Desk::client>;

    using HostCk = typename C::template Pad<Desk::host_pins.sck>;
    using HostWs = typename C::template Pad<Desk::host_pins.nss>;
    using HostSd = typename C::template Pad<Desk::host_pins.mosi>;
    using HostMiso = typename C::template Pad<Desk::host_pins.miso>;
    using ClientCk = typename C::template Pad<Desk::client_pins.sck>;
    using ClientWs = typename C::template Pad<Desk::client_pins.nss>;
    using ClientSd = typename C::template Pad<Desk::client_pins.mosi>;
    using ClientMiso = typename C::template Pad<Desk::client_pins.miso>;

public:
    SpiV3I2sSuite() = delete;

    static void letters() {
        if constexpr (H::has_i2s_mode && P::has_i2s_mode) {
            auto& b = Desk::bench;
            b.letter('o', "I2S: the registers of a configuration, and what is refused", registers);
            b.letter('p', "I2S: the samples, every format, both directions", samples);
            b.letter('q', "I2S: the sampling rate, timed", rates);
            b.letter('r', "I2S: the flags and the interrupt line", flags);
        } else {
            say("no I2S letters: instance ", H::has_i2s_mode ? Desk::client : Desk::host, " has no I2S");
        }
    }

    /// The two instances' vectors. False when no letter of this file runs on
    /// them.
    static bool host_isr() { return service<H>(); }
    static bool client_isr() { return service<P>(); }

private:
    // =============================================================================
    // The instruments
    // =============================================================================

    template <typename... A>
    static void say(const A&... args) {
        print(typename Desk::Console{}, "    ", args..., crlf);
    }

    /// Half-word `i` of a stream: every bit moves from one to the next, and
    /// both bytes tell.
    static constexpr uint16_t word(uint32_t i) {
        uint32_t x = (i + 1u) * 0x9E37'79B9UL;
        x ^= x >> 15;
        x *= 0x85EB'CA6BUL;
        x ^= x >> 13;
        return static_cast<uint16_t>(x);
    }

    /// Wait for `cond`, at most `cycles` of the block's clock.
    template <typename Cond>
    static bool wait(Cond cond, uint32_t cycles) {
        const uint32_t t0 = Desk::cycles();
        while (!cond()) {
            if (Desk::cycles() - t0 > cycles) {
                return cond();
            }
            Desk::idle();
        }
        return true;
    }
    static void pause(uint32_t cycles) {
        (void)wait([] { return false; }, cycles);
    }
    static constexpr uint32_t us(uint32_t n) { return n * (Desk::Clock::hz / 1'000'000UL); }
    /// A pull moves a wire: 55 kOhm at most against some 40 pF is 2.2 us;
    /// nine of them.
    static void settle() { pause(us(20)); }

    /// What one turn of the driver's polling loop costs this core, in the
    /// block's clock and rounded up.
    static uint32_t turn() {
        constexpr uint32_t looks = 256;
        const uint32_t t0 = Desk::cycles();
        (void)H::wait_sr(Sr::bsy, true, looks - 1u);
        return (Desk::cycles() - t0 + looks - 1u) / looks;
    }

    /// Both instances out of their reset line, clocked from the system
    /// clock, their lines off, every pad let go.
    static void quiet() {
        served_ = {};
        C::Interrupts::disable(H::irq());
        C::Interrupts::disable(P::irq());
        HostCk::release();
        HostWs::release();
        HostSd::release();
        HostMiso::release();
        ClientCk::release();
        ClientWs::release();
        ClientSd::release();
        ClientMiso::release();
        H::bus_clock(true);
        P::bus_clock(true);
        fresh();
        (void)H::i2s_kernel_clock(system_clock);
        (void)P::i2s_kernel_clock(system_clock);
    }
    static void fresh() {
        H::reset();
        P::reset();
    }
    /// SpiV3Chip: the first code of a chip's I2S clocks is the system clock,
    /// which the desk's cycles() counts and which is never slower than the
    /// block's bus clock, as 35.7.4 wants.
    static constexpr auto system_clock = static_cast<typename C::I2sClock>(0);

    // ---- the formats ------------------------------------------------------------------

    struct Standard {
        const char* name;
        I2sStandard code;
        bool long_sync;
    };
    static constexpr std::array<Standard, 5> standards{{{"Philips", I2sStandard::philips, false},
                                                        {"MSB justified", I2sStandard::msb_justified, false},
                                                        {"LSB justified", I2sStandard::lsb_justified, false},
                                                        {"PCM, short sync", I2sStandard::pcm, false},
                                                        {"PCM, long sync", I2sStandard::pcm, true}}};
    struct Length {
        I2sDataLength data;
        I2sChannelLength channel;
    };
    /// With 24 and 32 bits of data the channel is 32 whatever CHLEN says
    /// (35.9.8); the row of 24 leaves it saying 16.
    static constexpr std::array<Length, 4> lengths{{{I2sDataLength::bits16, I2sChannelLength::bits16},
                                                    {I2sDataLength::bits16, I2sChannelLength::bits32},
                                                    {I2sDataLength::bits24, I2sChannelLength::bits16},
                                                    {I2sDataLength::bits32, I2sChannelLength::bits32}}};

    static constexpr bool stereo(const I2sConfig& c) { return c.standard != I2sStandard::pcm; }
    /// WS before the first frame, and the level a slave does not start on
    /// (35.7.3).
    static constexpr bool ws_rest(const I2sConfig& c) { return c.standard == I2sStandard::philips; }
    static constexpr bool wide(const I2sConfig& c) {
        return c.data_length != I2sDataLength::bits16 || c.channel_length == I2sChannelLength::bits32;
    }
    /// Whether half-word `i` belongs to the right channel: the left goes
    /// first, and 24 or 32 bits of data are two half-words (35.7.2).
    static constexpr bool right(const I2sConfig& c, uint32_t i) {
        return (c.data_length == I2sDataLength::bits16 ? i : i / 2u) % 2u != 0u;
    }
    /// The bits of half-word `i` that cross. Of 24 the low byte of the second
    /// half-word is padding, or in the LSB justified standard the high byte
    /// of the first (figures 374, 375, 383, 384).
    static constexpr uint16_t crossing(const I2sConfig& c, uint32_t i) {
        if (c.data_length != I2sDataLength::bits24) {
            return 0xFFFFu;
        }
        if (c.standard == I2sStandard::lsb_justified) {
            return i % 2u == 0u ? 0x00FFu : 0xFFFFu;
        }
        return i % 2u == 0u ? 0xFFFFu : 0xFF00u;
    }
    static void name(const char* what, const I2sConfig& c) {
        say(what, ": ", i2s_data_bits(c.data_length), " bits in ", i2s_channel_bits(c.data_length, c.channel_length),
            ", CK at rest ", c.clock_idle_high ? "high" : "low", c.asynchronous_start ? ", ASTRTEN" : "", ", divider ",
            divisor(c), c.master_clock_out ? " with the master clock" : "");
    }

    // ---- the clock ----------------------------------------------------------------------

    static constexpr uint32_t divisor(const I2sConfig& c) { return 2u * c.divider + (c.divider_odd ? 1u : 0u); }
    static constexpr void divisor(I2sConfig& c, uint32_t d) {
        c.divider = static_cast<uint8_t>(d / 2u);
        c.divider_odd = d % 2u != 0u;
    }
    /// Kernel cycles in a CK period, by the formulas of 35.7.4: the divisor,
    /// and with the master clock out four or eight times it.
    static constexpr uint32_t ck_cycles(const I2sConfig& c) {
        return divisor(c) * (!c.master_clock_out ? 1u : wide(c) ? 4u : 8u);
    }
    /// A half-word on the wire.
    static constexpr uint32_t slot_cycles(const I2sConfig& c) { return 16u * ck_cycles(c); }
    /// The least divisor: I2SDIV is 2 or more (35.9.9), and CK no faster than
    /// what the desk lets SCK be.
    static constexpr uint32_t least_divisor = std::max<uint32_t>(4u, spi_division(Desk::fastest));

    /// The least divisor whose half-word lasts `cycles` or more. When the
    /// longest is too short the master clock is turned on, which its pad does
    /// not show: it is not handed to the block. False when that is not enough.
    static bool pace(I2sConfig& c, uint32_t cycles) {
        for (const bool mck : {false, true}) {
            if (mck || !c.master_clock_out) {
                c.master_clock_out = mck;
                divisor(c, least_divisor);
                const uint32_t bit_times = slot_cycles(c) / least_divisor;
                const uint32_t d = std::max(least_divisor, (cycles + bit_times - 1u) / bit_times);
                if (d <= 511u) {
                    divisor(c, d);
                    return true;
                }
            }
        }
        return false;
    }
    /// The pace of a loop that is both ends. A turn of it is four register
    /// accesses, their tests and two stores, some eight turns of the polling
    /// loop at the most; a flag that rises behind the loop's back is served
    /// within two turns, and twice that is allowed.
    static uint32_t polled_pace() { return 32u * turn(); }

    // ---- the link --------------------------------------------------------------------------

    /// The three wires handed to the blocks. A disabled block drives none of
    /// them, so the master's pulls hold CK and WS where they rest.
    static void wires(const I2sConfig& c) {
        HostCk::function(Desk::host_pins.sck.function,
                         {.pull = c.clock_idle_high ? Desk::pull_up : Desk::pull_down, .speed = Desk::speed});
        HostWs::function(Desk::host_pins.nss.function,
                         {.pull = ws_rest(c) ? Desk::pull_up : Desk::pull_down, .speed = Desk::speed});
        HostSd::function(Desk::host_pins.mosi.function, {.pull = Desk::pull_down, .speed = Desk::speed});
        client_wires();
    }
    static void client_wires() {
        ClientCk::function(Desk::client_pins.sck.function);
        ClientWs::function(Desk::client_pins.nss.function);
        ClientSd::function(Desk::client_pins.mosi.function, {.speed = Desk::speed});
        settle();
    }
    /// Both ends out of reset, configured on their wires and enabled, the
    /// slave first ("The slave has to be enabled before the external master
    /// starts the communication", 35.7.6) and, when it transmits, with its
    /// first half-word already in.
    static bool link(const I2sConfig& c, bool master_sends) {
        I2sConfig m = c;
        m.mode = master_sends ? I2sMode::master_transmit : I2sMode::master_receive;
        I2sConfig s = c;
        s.mode = master_sends ? I2sMode::slave_receive : I2sMode::slave_transmit;
        fresh();
        wires(c);
        if (!H::i2s_configure(m) || !P::i2s_configure(s) || !P::i2s_enable()) {
            return false;
        }
        if (!master_sends) {
            P::data_halfword(word(0));
        }
        return H::i2s_enable();
    }
    /// A master receiver ends the half-word in progress after I2SE falls
    /// (35.7.5's sequences are timed for it); then the slave.
    static void unlink(const I2sConfig& c) {
        H::i2s_disable();
        pause(2u * slot_cycles(c));
        P::i2s_disable();
    }

    static constexpr uint8_t longest = 32;
    /// What a run gave.
    struct Heard {
        uint8_t given = 0;          ///< half-words written to the transmitter
        uint8_t n = 0;              ///< and read from the receiver
        uint32_t asked_right = 0;   ///< CHSIDE at each write, a bit a half-word
        uint32_t right = 0;         ///< and at each read
        uint32_t errors = 0;        ///< OVR, UDR, FRE at either end
        std::array<uint16_t, longest> in{};
    };
    /// This loop is both ends until `give` half-words are written, those
    /// before h.given included, and `take` are read, or `cycles` have gone.
    template <typename Tx, typename Rx>
    static void pump(Heard& h, uint8_t give, uint8_t take, uint32_t cycles) {
        (void)wait(
            [&h, give, take] {
                const uint32_t t = Tx::status();
                if ((t & Sr::txe) != 0u && h.given < give) {
                    h.asked_right |= (t & Sr::chside) != 0u ? 1UL << h.given : 0u;
                    Tx::data_halfword(word(h.given));
                    ++h.given;
                }
                const uint32_t r = Rx::status();
                if ((r & Sr::rxne) != 0u && h.n < take) {
                    h.right |= (r & Sr::chside) != 0u ? 1UL << h.n : 0u;
                    h.in[h.n] = Rx::data_halfword();
                    ++h.n;
                }
                h.errors |= (t | r) & SpiFlag::errors;
                return h.given >= give && h.n >= take;
            },
            cycles);
    }
    /// Time for `n` half-words and as many of zeros, and eight more.
    static uint32_t enough(const I2sConfig& c, uint8_t n) { return (2u * n + 8u) * slot_cycles(c); }

    /// `n` half-words on their channels, or the first that is not, said.
    static bool exact(const char* what, const I2sConfig& c, const Heard& h, uint8_t n) {
        if (h.n < n || h.errors != 0u) {
            name(what, c);
            say("  half-words read: ", h.n, " of ", n, ", error flags ", hex(static_cast<uint16_t>(h.errors)));
            return false;
        }
        for (uint8_t i = 0; i < n; ++i) {
            const uint16_t due = static_cast<uint16_t>(word(i) & crossing(c, i));
            const bool from_right = ((h.right >> i) & 1u) != 0u;
            if ((h.in[i] & crossing(c, i)) != due) {
                name(what, c);
                say("  half-word ", i, ": ", hex(h.in[i]), " for ", hex(due));
                return false;
            }
            if (stereo(c) && from_right != right(c, i)) {
                name(what, c);
                say("  half-word ", i, " reads as of the ", from_right ? "right" : "left", " channel");
                return false;
            }
        }
        // 35.7.7: the side TXE asks for. The first of a slave is asked for
        // before the master's WS says anything.
        for (uint8_t i = 1; stereo(c) && i < std::min(n, h.given); ++i) {
            if ((((h.asked_right >> i) & 1u) != 0u) != right(c, i)) {
                name(what, c);
                say("  half-word ", i, " is asked for on the wrong channel");
                return false;
            }
        }
        return true;
    }

    // =============================================================================
    // o - the registers
    // =============================================================================

    struct Row {
        I2sConfig c;
        uint16_t cfgr;
        uint16_t pr;
    };
    // By hand from 35.9.8 - ASTRTEN 12, I2SMOD 11, I2SE 10, I2SCFG 9:8,
    // PCMSYNC 7, I2SSTD 5:4, CKPOL 3, DATLEN 2:1, CHLEN 0 - and 35.9.9 -
    // MCKOE 9, ODD 8, I2SDIV 7:0.
    static constexpr std::array<Row, 8> rows{{
        {{.mode = I2sMode::master_transmit, .divider = 21}, 0x0A00, 0x0015},
        {{.mode = I2sMode::master_receive, .divider = 2, .divider_odd = true}, 0x0B00, 0x0102},
        {{.mode = I2sMode::slave_transmit, .standard = I2sStandard::msb_justified}, 0x0810, 0x0002},
        {{.mode = I2sMode::slave_receive, .standard = I2sStandard::lsb_justified}, 0x0920, 0x0002},
        {{.mode = I2sMode::slave_receive, .standard = I2sStandard::pcm, .asynchronous_start = true}, 0x1930, 0x0002},
        {{.mode = I2sMode::slave_receive, .standard = I2sStandard::pcm, .pcm_long_frame = true}, 0x09B0, 0x0002},
        {{.mode = I2sMode::master_transmit, .data_length = I2sDataLength::bits24, .clock_idle_high = true}, 0x0A0A,
         0x0002},
        {{.mode = I2sMode::master_receive,
          .data_length = I2sDataLength::bits32,
          .channel_length = I2sChannelLength::bits32,
          .divider = 255,
          .divider_odd = true,
          .master_clock_out = true},
         0x0B05, 0x03FF},
    }};

    template <typename S>
    static bool rows_hold() {
        bool ok = true;
        for (const Row& r : rows) {
            const bool taken = S::i2s_configure(r.c);
            const uint16_t cfgr = static_cast<uint16_t>(S::regs().I2SCFGR);
            const uint16_t pr = static_cast<uint16_t>(S::regs().I2SPR);
            const bool read_back = S::i2s_mode() && !S::i2s_enabled() && S::i2s_configuration() == r.c.mode &&
                                   S::i2s_standard() == r.c.standard && S::i2s_data_length() == r.c.data_length &&
                                   S::i2s_channel_length() == r.c.channel_length && S::i2s_divider() == r.c.divider &&
                                   S::i2s_divider_odd() == r.c.divider_odd &&
                                   S::i2s_master_clock_out() == r.c.master_clock_out;
            if (!taken || cfgr != r.cfgr || pr != r.pr || !read_back) {
                say("I2SCFGR ", hex(cfgr), " for ", hex(r.cfgr), ", I2SPR ", hex(pr), " for ", hex(r.pr), ", taken ",
                    taken, ", read back by the verbs ", read_back);
                ok = false;
            }
        }
        return ok;
    }
    /// Whether the two registers hold these values.
    template <typename S>
    static bool holds(uint32_t cfgr, uint32_t pr) {
        return static_cast<uint32_t>(S::regs().I2SCFGR) == cfgr && static_cast<uint32_t>(S::regs().I2SPR) == pr;
    }
    template <uint8_t n>
    static void without_i2s() {
        if constexpr (C::template present<n>()) {
            using S = SpiV3<C, n>;
            if constexpr (!S::has_i2s_mode) {
                S::bus_clock(true);
                S::reset();
                const bool refused =
                    !S::i2s_configure({}) && !S::i2s_enable() && !S::i2s_kernel_clock(system_clock);
                Desk::bench.verdict("an instance without an I2S refuses the clock, a configuration and the enable",
                                    refused);
                S::bus_clock(false);
            }
        }
        if constexpr (n < 8u) {
            without_i2s<static_cast<uint8_t>(n + 1u)>();
        }
    }

    static void registers() {
        auto& bench = Desk::bench;
        quiet();
        bench.verdict("the kernel clock reads back the system clock it was given, both instances",
                      H::i2s_kernel_clock() == system_clock && P::i2s_kernel_clock() == system_clock);
        const bool host_rows = rows_hold<H>();
        const bool client_rows = rows_hold<P>();
        bench.verdict("eight configurations write I2SCFGR and I2SPR as 35.9.8 and 35.9.9 code them, both instances",
                      host_rows && client_rows);

        fresh();
        bench.verdict("no enable without a configuration", !H::i2s_enable() && holds<H>(0, 2));
        bool refused = true;
        for (const uint8_t d : {uint8_t{0}, uint8_t{1}}) {
            for (const I2sMode mode : {I2sMode::master_transmit, I2sMode::master_receive}) {
                refused = refused && !H::i2s_configure({.mode = mode, .divider = d, .divider_odd = true});
            }
        }
        bench.verdict("a master's I2SDIV of 0 or 1 is refused, nothing written", refused && holds<H>(0, 2));
        H::enable();
        refused = !H::i2s_configure({.divider = 9}) && !H::spi_mode();
        (void)H::disable();
        bench.verdict("a configuration under SPE is refused, nothing written", refused && holds<H>(0, 2));
        const bool on = H::i2s_configure({.divider = 9}) && H::i2s_enable();
        refused = !H::i2s_configure({.divider = 30}) && !H::spi_mode();
        bench.verdict("a configuration, or the way back to the SPI, under I2SE is refused, nothing written",
                      on && refused && holds<H>(0x0E00, 9));
        H::i2s_disable();
        bench.verdict("with I2SE down the block goes back to an SPI", H::spi_mode() && holds<H>(0, 9));
        without_i2s<1>();
        quiet();
    }

    // =============================================================================
    // p - the samples
    // =============================================================================
    // Eight half-words, two frames of the longest format. A master transmitter
    // is shut down by i2s_stop_transmit() when its last half-word has just
    // begun, and that half-word is read after it. A slave whose first frame
    // the figure 389 announces with a WS transition of its own clocks waits
    // for that transition; the others start on the level (ASTRTEN).

    static constexpr uint8_t count = 8;

    static bool from_master(const char* what, const I2sConfig& c) {
        Heard h;
        bool ok = false;
        bool stopped = false;
        {
            typename C::Guard guard;   // a handler of the program's could outlast a half-word
            ok = link(c, true);
            pump<H, P>(h, count, count - 1u, enough(c, count));
            stopped = H::i2s_stop_transmit() && !H::i2s_enabled();
            pump<H, P>(h, count, count, 0);
            P::i2s_disable();
        }
        if (!stopped) {
            name(what, c);
            say("  the shutdown ran out of its budget");
        }
        return exact(what, c, h, count) && ok && stopped;
    }
    static bool from_slave(const char* what, const I2sConfig& c) {
        Heard h;
        h.given = 1;
        bool ok = false;
        {
            typename C::Guard guard;
            ok = link(c, false);
            pump<P, H>(h, count + 2u, count, enough(c, count));   // the slave never short of one
            unlink(c);
        }
        return exact(what, c, h, count) && ok;
    }

    static void samples() {
        auto& bench = Desk::bench;
        quiet();
        const uint32_t need = polled_pace();
        I2sConfig slowest{};
        if (!pace(slowest, need)) {
            bench.skip("this core cannot serve two ends in the longest half-word the divider makes");
            return;
        }
        for (const Standard& s : standards) {
            bool out = true;
            bool in = true;
            for (const Length& l : lengths) {
                for (const bool idle_high : {false, true}) {
                    I2sConfig c = config(s, l, idle_high);
                    c.asynchronous_start = idle_high || !stereo(c);
                    (void)pace(c, need);
                    out = from_master(s.name, c) && out;
                    in = from_slave(s.name, c) && in;
                }
            }
            bench.verdict(s.name, ": master transmitter to slave receiver, exact in every length and either CKPOL, the "
                                  "last sample whole after the shutdown", out);
            bench.verdict(s.name, ": slave transmitter to master receiver, exact in every length and either CKPOL", in);
        }
        first_heard(need);
        slave_shutdown();
        quiet();
    }
    static constexpr I2sConfig config(const Standard& s, const Length& l, bool idle_high) {
        return {.standard = s.code,
                .data_length = l.data,
                .channel_length = l.channel,
                .pcm_long_frame = s.long_sync,
                .clock_idle_high = idle_high};
    }

    /// A slave that waits for the transition must have seen WS at both
    /// levels, and these masters show it one of them with no clock, or none
    /// (figure 389). Which sample it hears first is printed.
    static void first_heard(uint32_t need) {
        for (const Standard& s : standards) {
            for (const bool idle_high : {false, true}) {
                I2sConfig c = config(s, lengths[0], idle_high);
                if (stereo(c) && !idle_high) {
                    continue;   // judged above
                }
                (void)pace(c, need);
                Heard h;
                {
                    typename C::Guard guard;
                    (void)link(c, true);
                    pump<H, P>(h, count, count, enough(c, count));
                    (void)H::i2s_stop_transmit();
                    P::i2s_disable();
                }
                uint8_t first = 0;
                while (first < count && (h.n == 0u || h.in[0] != word(first))) {
                    ++first;
                }
                const char* const rest = idle_high ? ", CK at rest high" : ", CK at rest low";
                if (first == count) {
                    say(s.name, rest, ", started by the transition: no sample recognized, ", h.n, " heard");
                } else {
                    say(s.name, rest, ", started by the transition: ", h.n, " of ", count, " heard, from sample ",
                        first);
                }
            }
        }
    }

    /// One sample out of a slave transmitter, its shutdown called while that
    /// sample is on its way: what the wait for TXE = 1 and BSY = 0 leaves of
    /// it. BSY is low for one CK period between two transfers (35.7.7), which
    /// has to hold the loop that looks for it.
    static void slave_shutdown() {
        I2sConfig c{};
        if (!pace(c, 16u * 4u * turn())) {
            say("a slave transmitter's shutdown: not staged, this core cannot see one CK period");
            return;
        }
        bool stopped = false;
        bool came = false;
        uint16_t in = 0;
        {
            typename C::Guard guard;
            (void)link(c, false);
            stopped = P::i2s_stop_transmit();
            came = H::wait_sr(Sr::rxne, true, H::i2s_slot_spins);
            in = H::data_halfword();
            unlink(c);
        }
        say("a slave transmitter's shutdown answers ", stopped, ", its last sample ",
            came && in == word(0) ? "whole" : "not whole");
    }

    // =============================================================================
    // q - the rate
    // =============================================================================
    // The formulas of 35.7.4: a sampling period is 32 or 64 times the divisor,
    // 16 or 32 in PCM, 256 or 128 with the master clock out. A master
    // receiver runs by itself, one RXNE a channel with 16 bits of data, so the
    // time from the first to the last of a run is the frames between them and
    // nothing else, each end read by a polling loop that is late by a turn at
    // the most. The frames are enough for one kernel cycle more in the
    // divisor to show: 16 cycles a frame at the least, against four turns.

    static uint32_t timed(uint32_t channels) {
        typename C::Guard guard;   // nothing but the wire between the two readings
        (void)H::i2s_enable();
        const uint32_t t0 = next_half_word();
        for (uint32_t i = 1; i < channels; ++i) {
            (void)H::wait_sr(Sr::rxne, true, H::i2s_slot_spins);
            (void)H::data_halfword();
        }
        return next_half_word() - t0;
    }
    static uint32_t next_half_word() {
        (void)H::wait_sr(Sr::rxne, true, H::i2s_slot_spins);
        const uint32_t t = Desk::cycles();
        (void)H::data_halfword();
        return t;
    }

    static void rates() {
        auto& bench = Desk::bench;
        quiet();
        const uint32_t look = turn();
        const uint32_t frames = 8u + look / 2u;
        say("a turn of the polling loop costs ", look, " cycles of the block's clock, ", frames, " frames a run");
        struct Case {
            const char* name;
            I2sStandard standard;
            I2sChannelLength channel;
            bool mck;
            uint32_t factor;
        };
        static constexpr Case cases[] = {
            {"16-bit channels, period 32 x the divisor", I2sStandard::philips, I2sChannelLength::bits16, false, 32},
            {"32-bit channels, period 64 x", I2sStandard::philips, I2sChannelLength::bits32, false, 64},
            {"PCM of 16 bits, period 16 x", I2sStandard::pcm, I2sChannelLength::bits16, false, 16},
            {"PCM of 32 bits, period 32 x", I2sStandard::pcm, I2sChannelLength::bits32, false, 32},
            {"the master clock, 16-bit channels, period 256 x", I2sStandard::philips, I2sChannelLength::bits16, true,
             256},
            {"the master clock, 32-bit channels, period 256 x", I2sStandard::philips, I2sChannelLength::bits32, true,
             256},
            {"the master clock, PCM of 16 bits, period 128 x", I2sStandard::pcm, I2sChannelLength::bits16, true, 128},
            {"the master clock, PCM of 32 bits, period 128 x", I2sStandard::pcm, I2sChannelLength::bits32, true, 128},
        };
        bool formula = true;
        for (const Case& k : cases) {
            I2sConfig c{.mode = I2sMode::master_receive,
                        .standard = k.standard,
                        .channel_length = k.channel,
                        .master_clock_out = k.mck};
            // Sixteen turns a half-word: a look, a read and the way round. One
            // divisor more is left for the odd one.
            if (!pace(c, 16u * look) || c.master_clock_out != k.mck || divisor(c) > 509u) {
                bench.skip("this core cannot read one half-word after another at the slowest rate of this shape");
                continue;
            }
            const uint32_t even = (divisor(c) + 1u) / 2u * 2u;
            for (const uint32_t d : {even, even + 1u}) {
                divisor(c, d);
                fresh();
                wires(c);
                (void)H::i2s_configure(c);
                const uint32_t took = timed(frames * (stereo(c) ? 2u : 1u));
                H::i2s_disable();
                const int32_t due = static_cast<int32_t>(frames * k.factor * d);
                const int32_t resolution = static_cast<int32_t>(2u * look);
                bench.within(k.name, static_cast<int32_t>(took), due - resolution, due + resolution,
                             d % 2u == 0u ? "cycles, the divisor even" : "cycles, the divisor odd");
                formula = formula && i2s_sampling_hz(Desk::Clock::hz, c) == Desk::Clock::hz / (k.factor * d);
            }
        }
        bench.verdict("i2s_sampling_hz() answers the same periods", formula);
        quiet();
    }

    // =============================================================================
    // r - the flags and the line
    // =============================================================================
    // The slave's flags are staged by hand: this program is the master, on the
    // host's pads as plain outputs, one CK period in two microseconds, Philips
    // standard, 16 bits in 16. The interrupt controller's line stays off until
    // the last check and its pending bit is the witness, because UDR and FRE
    // are cleared by the very read of SR that would show them (35.7.8).

    /// One CK period: WS and SD move with the falling edge, and are read on
    /// the rising one. Answers SD as a receiver reads it there.
    static bool clock(bool ws, bool sd = false) {
        HostCk::clear();
        ws ? HostWs::set() : HostWs::clear();
        if (hand_sends_) {
            sd ? HostSd::set() : HostSd::clear();
        }
        pause(us(1));
        HostCk::set();
        pause(us(1));
        return HostSd::read();
    }
    /// A channel of 16 bits: WS moves one clock before the next one's MSB.
    static uint16_t channel(bool right, uint16_t v = 0, uint8_t from = 0) {
        uint16_t in = 0;
        for (uint8_t b = from; b < 16u; ++b) {
            const bool sd = clock(b == 15u ? !right : right, ((v >> (15u - b)) & 1u) != 0u);
            in = static_cast<uint16_t>(in << 1 | (sd ? 1u : 0u));
        }
        return in;
    }
    /// The transition a slave starts on: WS read high, then low.
    static void announce() {
        (void)clock(true);
        (void)clock(false);
    }
    static void hand(I2sMode mode, bool on_level = false) {
        fresh();
        hand_sends_ = mode == I2sMode::slave_receive;
        HostCk::output(false);
        HostWs::output(true);
        if (hand_sends_) {
            HostSd::output(false);
        } else {
            HostSd::input(Desk::pull_down);
        }
        client_wires();
        (void)P::i2s_configure({.mode = mode, .asynchronous_start = on_level});
    }
    /// 35.7.6 and 35.7.8: off, and on again with WS at its rest level.
    static void again() {
        P::i2s_disable();
        (void)clock(true);
        (void)P::i2s_enable();
    }

    static void arm(uint32_t enable) {
        P::interrupts(SpiInterrupt::all, false);
        P::interrupts(enable, true);
        Desk::clear_pending(P::irq());
        settle();
    }
    static bool up() {
        settle();
        return Desk::pending(P::irq());
    }
    /// The line down for good: pending once more would say the cause stands.
    static bool down() {
        Desk::clear_pending(P::irq());
        settle();
        return !Desk::pending(P::irq());
    }
    /// isr() names this cause and no other.
    static bool named(uint32_t flag) { return P::isr() == flag; }

    static void flags() {
        quiet();
        transmit_empty();
        underrun();
        receive_full();
        overrun();
        frame_error();
        join();
        master_overrun();
        on_the_vectors();
        quiet();
    }

    static void transmit_empty() {
        auto& bench = Desk::bench;
        hand(I2sMode::slave_transmit);
        arm(SpiInterrupt::txe);
        const bool low_disabled = !up() && !P::txe();
        (void)P::i2s_enable();
        const bool raised = up() && named(SpiFlag::txe);
        P::data_halfword(word(0));
        const bool fell = !P::txe() && down();
        bench.verdict("TXE under TXEIE: down with I2SE, up with an empty buffer, down with a half-word in it",
                      low_disabled && raised && fell);
        // The buffer goes to the shifter "during the first bit transmission".
        announce();
        bool sd = clock(false);
        const bool asks_right = up() && P::txe() && P::channel_right();
        P::data_halfword(word(1));
        uint16_t left = static_cast<uint16_t>((sd ? 0x8000u : 0u) | channel(false, 0, 1));
        const uint16_t right = channel(true);
        bench.verdict("...and up again when the left half-word has begun, CHSIDE asking for the right one", asks_right);
        bench.verdict("...both read bit by bit off SD", left == word(0) && right == word(1));
        P::i2s_disable();
    }

    static void underrun() {
        auto& bench = Desk::bench;
        hand(I2sMode::slave_transmit);
        arm(SpiInterrupt::error);
        (void)P::i2s_enable();
        (void)clock(true);
        const bool early = up();
        (void)clock(false);
        (void)clock(false);
        const bool raised = up() && named(SpiFlag::underrun);
        bench.verdict("UDR under ERRIE: a slave transmitter with nothing written at its first data clock",
                      !early && raised);
        bench.verdict("...cleared by the read of SR that showed it, and the line with it", !P::underrun() && down());
        again();
        announce();
        (void)clock(false);
        const bool twice = up();
        P::clear_underrun();
        bench.verdict("clear_underrun() clears it", twice && down() && !P::underrun());

        again();
        P::data_halfword(word(2));
        announce();
        const bool first = clock(false);
        const bool second_asked = P::txe();
        P::data_halfword(word(3));
        const uint16_t left = static_cast<uint16_t>((first ? 0x8000u : 0u) | channel(false, 0, 1));
        const uint16_t right = channel(true);
        bench.verdict("...and the slave switched off and on sends exact again, from the left channel",
                      second_asked && left == word(2) && right == word(3));
        P::i2s_disable();
    }

    static void receive_full() {
        hand(I2sMode::slave_receive);
        arm(SpiInterrupt::rxne);
        (void)P::i2s_enable();
        announce();
        const bool early = up();
        (void)channel(false, word(0));
        const bool raised = up() && named(SpiFlag::rxne) && !P::channel_right();
        const bool left = P::data_halfword() == word(0);
        const bool fell = down();
        (void)channel(true, word(1));
        const bool right = up() && P::channel_right() && P::data_halfword() == word(1);
        Desk::bench.verdict("RXNE under RXNEIE: a half-word complete, down when DR is read, CHSIDE its channel",
                            !early && raised && left && fell && right);
        P::i2s_disable();
    }

    static void overrun() {
        auto& bench = Desk::bench;
        hand(I2sMode::slave_receive);
        arm(SpiInterrupt::error);
        (void)P::i2s_enable();
        announce();
        (void)channel(false, word(0));
        const bool early = up();
        (void)channel(true, word(1));
        const bool raised = up() && named(SpiFlag::overrun);
        bench.verdict("OVR under ERRIE: a half-word complete with the one before it unread", !early && raised);
        const bool stands = P::overrun();
        const bool kept = P::data_halfword() == word(0);
        (void)channel(false, word(2));   // the buffer empty, OVR standing
        const bool lost = P::data_halfword() != word(2);
        bench.verdict("...the first is kept, and what comes until OVR is cleared is lost", kept && lost);
        P::clear_overrun();
        bench.verdict("...SR alone does not clear it, DR and then SR do", stands && !P::overrun() && down());

        again();
        announce();
        (void)channel(false, word(3));
        const bool left = P::rxne() && !P::channel_right() && P::data_halfword() == word(3);
        (void)channel(true, word(4));
        const bool right = P::channel_right() && P::data_halfword() == word(4);
        bench.verdict("...and the slave switched off and on hears exact again, from the left channel", left && right);
        (void)channel(false, word(5));
        (void)channel(true, word(6));
        const bool twice = P::overrun();
        P::clear_overrun();
        bench.verdict("clear_overrun() clears it by itself", twice && !P::overrun() && !P::rxne());
        P::i2s_disable();
    }

    static void frame_error() {
        auto& bench = Desk::bench;
        hand(I2sMode::slave_receive);
        arm(SpiInterrupt::error);
        (void)P::i2s_enable();
        announce();
        (void)channel(false, word(0));
        (void)P::data_halfword();
        (void)channel(true, word(1));
        (void)P::data_halfword();
        for (uint8_t b = 0; b < 5u; ++b) {
            (void)clock(false);
        }
        const bool early = up();
        (void)clock(true);   // ten clocks before its time
        (void)clock(true);
        const bool raised = up() && named(SpiFlag::frame_error);
        bench.verdict("FRE under ERRIE: WS moved inside a channel, and in no exact frame before", !early && raised);
        bench.verdict("...cleared by the read of SR that showed it, and the line with it", !P::frame_error() && down());
        again();
        announce();
        (void)clock(false);
        (void)clock(true);
        (void)clock(true);
        const bool twice = up();
        P::clear_frame_error();
        bench.verdict("clear_frame_error() clears it", twice && down() && !P::frame_error());
        again();
        announce();
        (void)P::data_halfword();
        (void)channel(false, word(2));
        const bool left = !P::channel_right() && P::data_halfword() == word(2);
        (void)channel(true, word(3));
        const bool right = P::channel_right() && P::data_halfword() == word(3);
        bench.verdict("...and the slave switched off and on with WS high is in step again", left && right);
        P::i2s_disable();
    }

    /// 35.9.8, ASTRTEN: WS already low when the slave is enabled, and no
    /// transition to wait for until the next frame.
    static void join() {
        for (const bool on_level : {false, true}) {
            hand(I2sMode::slave_receive, on_level);
            (void)clock(false);
            (void)P::i2s_enable();
            (void)clock(false);
            (void)channel(false, word(0));
            const bool heard = P::rxne();
            const uint16_t first = P::data_halfword();
            (void)channel(true, word(1));
            (void)P::data_halfword();
            (void)channel(false, word(2));
            const bool next = !P::channel_right() && P::data_halfword() == word(2);
            if (on_level) {
                Desk::bench.verdict("a slave enabled with WS low starts at once with ASTRTEN",
                                    heard && first == word(0) && next);
            } else {
                Desk::bench.verdict("...and without it waits for the next left channel", !heard && next);
            }
            P::i2s_disable();
        }
    }

    /// The other end's one error: a master receiver nobody reads.
    static void master_overrun() {
        I2sConfig c{.mode = I2sMode::master_receive};
        (void)pace(c, polled_pace());
        fresh();
        wires(c);
        (void)H::i2s_configure(c);
        H::error_interrupt(true);
        Desk::clear_pending(H::irq());
        (void)H::i2s_enable();
        const bool raised = wait([] { return Desk::pending(H::irq()); }, 8u * slot_cycles(c));
        const bool is_overrun = H::isr() == SpiFlag::overrun;
        const bool never_busy = !H::busy();
        H::i2s_disable();
        pause(2u * slot_cycles(c));
        H::clear_overrun();
        Desk::clear_pending(H::irq());
        settle();
        Desk::bench.verdict("OVR under ERRIE at a master receiver, whose BSY stays low, and cleared after its shutdown",
                            raised && is_overrun && never_busy && !Desk::pending(H::irq()));
        H::error_interrupt(false);
    }

    // ---- both ends in their interrupts -------------------------------------------------

    struct Served {
        volatile bool live = false;
        volatile uint8_t given = 0;
        volatile uint8_t n = 0;
        volatile uint32_t right = 0;
        std::array<uint16_t, longest> in{};
    };
    template <typename S>
    static bool service() {
        if (!served_.live) {
            return false;
        }
        const uint32_t f = S::isr();
        if ((f & SpiFlag::txe) != 0u) {
            const uint8_t i = served_.given;
            if (i < longest) {
                S::data_halfword(word(i));
                served_.given = static_cast<uint8_t>(i + 1u);
            } else {
                S::txe_interrupt(false);
            }
        }
        if ((f & SpiFlag::rxne) != 0u) {
            const uint8_t i = served_.n;
            if (i < longest) {
                served_.right = served_.right | (S::channel_right() ? 1UL << i : 0u);
                served_.in[i] = S::data_halfword();
                served_.n = static_cast<uint8_t>(i + 1u);
            } else {
                S::rxne_interrupt(false);
            }
        }
        return true;
    }
    /// A run of `longest` half-words, every one served by a vector.
    static bool served(const char* what, const I2sConfig& c, bool master_sends) {
        I2sConfig m = c;
        m.mode = master_sends ? I2sMode::master_transmit : I2sMode::master_receive;
        I2sConfig s = c;
        s.mode = master_sends ? I2sMode::slave_receive : I2sMode::slave_transmit;
        fresh();
        wires(c);
        if (!H::i2s_configure(m) || !P::i2s_configure(s)) {
            return false;
        }
        served_ = {};
        served_.live = true;
        H::interrupts(master_sends ? SpiInterrupt::txe : SpiInterrupt::rxne, true);
        P::interrupts(master_sends ? SpiInterrupt::rxne : SpiInterrupt::txe, true);
        Desk::clear_pending(H::irq());
        Desk::clear_pending(P::irq());
        C::Interrupts::enable(H::irq());
        C::Interrupts::enable(P::irq());
        (void)P::i2s_enable();
        (void)wait([master_sends] { return master_sends || served_.given != 0u; }, slot_cycles(c));
        (void)H::i2s_enable();
        (void)wait([] { return served_.n >= longest; }, enough(c, longest));
        C::Interrupts::disable(H::irq());
        C::Interrupts::disable(P::irq());
        served_.live = false;
        Heard h;
        h.n = served_.n;
        h.right = served_.right;
        h.in = served_.in;
        if (master_sends) {
            const bool stopped = H::i2s_stop_transmit();
            P::i2s_disable();
            return exact(what, c, h, longest) && stopped;
        }
        unlink(c);
        return exact(what, c, h, longest);
    }
    /// A flag may wait for the other end's handler, so both have to end in a
    /// half-word: an entry, five accesses and the code around them each,
    /// twice, are some forty turns of the polling loop, and twice that is
    /// allowed.
    static void on_the_vectors() {
        const uint32_t need = 80u * turn();
        struct Case {
            uint8_t standard;
            uint8_t length;
        };
        static constexpr Case cases[] = {{0, 0}, {2, 2}, {3, 3}};
        bool ok = true;
        for (const Case& k : cases) {
            I2sConfig c = config(standards[k.standard], lengths[k.length], false);
            c.asynchronous_start = !stereo(c);
            if (!pace(c, need)) {
                Desk::bench.skip("both ends in their interrupts: this core cannot serve two handlers in the longest "
                                 "half-word the divider makes");
                return;
            }
            for (const bool master_sends : {true, false}) {
                ok = served(standards[k.standard].name, c, master_sends) && ok;
            }
        }
        Desk::bench.verdict("both ends in their interrupts, 32 half-words each way, exact: Philips 16 bits, LSB "
                            "justified 24, PCM 32", ok);
    }

    static inline bool hand_sends_ = true;   ///< whether clock() drives SD
    static inline Served served_{};
};

} // namespace brio
