/*
 * spi_v2_i2s_suite.hpp
 *
 * The I2S half of the suite of ST's SPI / I2S block, version 2
 * (brio/st/spi_v2.hpp): letters 'o' to 'r', 'u' and 'y', which run as they
 * are written on every chip whose block has an I2S and on the block's model
 * on a PC. It is the sibling of SpiV2Suite (test/st/spi_v2_suite.hpp), a
 * template over the same DESK and on the same jumpers: read that file's
 * opening comment first. The three wires of an I2S are three of the SPI's
 * four, CK on SCK, WS on NSS and SD on MOSI, and the desk's `host` is the
 * master of the wire. The fourth, MISO, is the way back of a full duplex.
 *
 * Beside what SpiV2Suite asks of the desk:
 *
 *     static uint32_t i2s_kernel_hz();      // the I2S clock of both instances turned on, and its
 *                                           // rate: made from the core's own source, no faster
 *                                           // than the core's, from 32 of which cycles() counts
 *     static constexpr auto host_ext_function = ..., client_ext_function = ...;
 *                                           // the MISO pads' function as the extensions' data,
 *                                           // where both instances have one (letter y)
 *
 *     using I2sSuite = brio::SpiV2I2sSuite<Desk>;
 *     ...
 *     I2sSuite::letters();                       // beside SpiV2Suite's
 *     // each vector, the engines' last:
 *     if (!I2sSuite::host_isr()) { Suite::host_isr(); }
 *     if (!I2sSuite::client_isr()) { Suite::client_isr(); }
 *     if (!I2sSuite::dma_isr()) { Suite::dma_isr(); }
 *
 * A vector's body here answers whether a letter of this file was waiting for
 * it, and touches no register when none was. Where either instance has no
 * I2S no letter is registered, and a line on the console says so.
 *
 * It judges the driver against the manual (RM0090 Rev 22 sections 28.4,
 * 28.5.8 and 28.5.9). WHAT THE MANUAL LEAVES OPEN IS PRINTED AND NOT JUDGED:
 *
 *  - how a slave starts, on the level of WS or on its transition (28.4.6
 *    says "when the NSS_WS signal requests the transfer of data"), and so
 *    whether it hears the master's first frame. A run is exact when its
 *    samples are, from the first of a frame, and at most two frames are
 *    missing ahead of them; how many is printed. A slave enabled inside a
 *    channel, against 28.4.8, may be out of step for good (ES0206 2.12.6,
 *    ES0287 2.11.6): what it hears is printed, and that it comes back in step
 *    when it is switched off and on with WS at rest is judged;
 *  - what a receive buffer read under a standing OVR does with the next
 *    half-word (28.4.8 has it lost "subsequently", and clears the flag with
 *    a read of DR and one of SR);
 *  - how long a PCM frame lasts: the formulas of 28.4.4 are for two channels
 *    and PCM has one.
 *
 * WHERE A HOST'S BUS CLOCK IS ABOVE THE ERRATA'S ROW for its CK pad's class
 * (ES0287 2.11.4, table 5; the table's i2s_pclk_ceiling_hz()) the last bit of
 * a half-word it receives may be the one before's. There, and there alone, a
 * run whose half-words differ in that one bit is accepted, and how many did is
 * printed; any other difference fails.
 *
 * HOW A VERDICT STAYS INDEPENDENT OF THE CORE. Nothing can be loaded ahead
 * here, one half-word being all the block holds each way, so
 *
 *  - the clock is slowed to the core: pace() picks the divider from the cost
 *    of a turn of the polling loop, measured here, and turns the master clock
 *    on for its longer periods when 511 kernel cycles a bit are not enough. A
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
#include <span>

#include "st/spi_v2.hpp"
#include "util/print.hpp"

#include "suite_tools.hpp"

namespace brio {

template <typename Desk>
class SpiV2I2sSuite : SuiteTools<Desk> {
    using Tools = SuiteTools<Desk>;
    using Tools::pause;
    using Tools::say;
    using Tools::settle;
    using Tools::us;
    using Tools::wait;

    using C = typename Desk::Chip;
    using Regs = SpiV2Regs;
    using Cr2 = Regs::Cr2;
    using Sr = Regs::Sr;
    using I2scfgr = Regs::I2scfgr;

    static constexpr bool there = C::template has_i2s<Desk::host>() && C::template has_i2s<Desk::client>();
    static constexpr bool extended =
        there && C::template has_i2s_extension<Desk::host>() && C::template has_i2s_extension<Desk::client>();
    static constexpr bool engines = Desk::HostTx::present;

    using HostCk = typename C::template Pad<Desk::host_pins.sck>;
    using HostWs = typename C::template Pad<Desk::host_pins.nss>;
    using HostSd = typename C::template Pad<Desk::host_pins.mosi>;
    using HostMiso = typename C::template Pad<Desk::host_pins.miso>;
    using ClientCk = typename C::template Pad<Desk::client_pins.sck>;
    using ClientWs = typename C::template Pad<Desk::client_pins.nss>;
    using ClientSd = typename C::template Pad<Desk::client_pins.mosi>;
    using ClientMiso = typename C::template Pad<Desk::client_pins.miso>;

public:
    SpiV2I2sSuite() = delete;

    static void letters() {
        if constexpr (there) {
            auto& b = Desk::bench;
            using L = Letters<>;
            b.letter('o', "I2S: the registers of a configuration, and what is refused", L::registers);
            b.letter('p', "I2S: the samples, every format, both directions", L::samples);
            b.letter('q', "I2S: the sampling rate, timed", L::rates);
            b.letter('r', "I2S: the flags and the interrupt line", L::flags);
            b.letter('u', "I2S: both ends on the DMA engines", L::on_the_engines);
            b.letter('y', "I2S: full duplex through the extensions", L::full_duplex);
        } else {
            say("no I2S letters: instance ", C::template has_i2s<Desk::host>() ? Desk::client : Desk::host,
                " has no I2S");
        }
    }

    /// The vectors. False when no letter of this file runs on them.
    static bool host_isr() {
        if constexpr (there) {
            return Letters<>::template service<I2sV2<C, Desk::host>>();
        }
        return false;
    }
    static bool client_isr() {
        if constexpr (there) {
            return Letters<>::template service<I2sV2<C, Desk::client>>();
        }
        return false;
    }
    static bool dma_isr() {
        if constexpr (there && engines) {
            return Letters<>::engine_service();
        }
        return false;
    }

private:
    /// The letters, a template so that a desk without an I2S makes none of
    /// what I2sV2 refuses there.
    template <uint8_t host = Desk::host, uint8_t client = Desk::client>
    struct Letters {
    using H = I2sV2<C, host>;
    using P = I2sV2<C, client>;

    // =============================================================================
    // The instruments
    // =============================================================================

    /// Half-word `i` of a stream: about half of its bits move from one to the
    /// next, and both bytes tell.
    static constexpr uint16_t word(uint32_t i) { return static_cast<uint16_t>(Tools::word(i)); }

    template <typename S>
    static bool came(uint32_t flag, uint32_t looks = S::slot_spins) {
        for (; looks != 0u; --looks) {
            if ((S::status() & flag) != 0u) {
                return true;
            }
        }
        return false;
    }
    /// What one turn of that loop costs this core, rounded up: the resolution
    /// of every time below. The loop is asked for a flag that stays down.
    static uint32_t turn() {
        constexpr uint32_t looks = 256;
        const uint32_t t0 = Desk::cycles();
        (void)came<H>(Sr::udr, looks);
        return (Desk::cycles() - t0 + looks - 1u) / looks;
    }

    /// Both instances out of their reset line, their I2S clock on, their lines
    /// off, every pad let go: the blocks first, a wire let go being an edge to
    /// one that still runs.
    static void quiet() {
        H::bus_clock(true);
        P::bus_clock(true);
        fresh();
        served_ = {};
        engine_ = {};
        late_ = 0;
        host_heard_ = 0;
        C::Interrupts::disable(H::irq);
        C::Interrupts::disable(P::irq);
        HostCk::release();
        HostWs::release();
        HostSd::release();
        HostMiso::release();
        ClientCk::release();
        ClientWs::release();
        ClientSd::release();
        ClientMiso::release();
        kernel_hz_ = Desk::i2s_kernel_hz();
    }
    static void fresh() {
        H::reset();
        P::reset();
    }

    // ---- the formats ------------------------------------------------------------------

    struct Standard {
        const char* name;
        I2sV2Standard code;
        bool long_sync;
    };
    static constexpr std::array<Standard, 5> standards{{{"Philips", I2sV2Standard::philips, false},
                                                        {"MSB justified", I2sV2Standard::msb_justified, false},
                                                        {"LSB justified", I2sV2Standard::lsb_justified, false},
                                                        {"PCM, short sync", I2sV2Standard::pcm, false},
                                                        {"PCM, long sync", I2sV2Standard::pcm, true}}};
    struct Length {
        I2sV2DataLength data;
        I2sV2ChannelLength channel;
    };
    /// With 24 and 32 bits of data the channel is 32 whatever CHLEN says
    /// (28.5.8); the row of 24 leaves it saying 16.
    static constexpr std::array<Length, 4> lengths{{{I2sV2DataLength::bits16, I2sV2ChannelLength::bits16},
                                                    {I2sV2DataLength::bits16, I2sV2ChannelLength::bits32},
                                                    {I2sV2DataLength::bits24, I2sV2ChannelLength::bits16},
                                                    {I2sV2DataLength::bits32, I2sV2ChannelLength::bits32}}};
    static constexpr I2sV2Config config(const Standard& s, const Length& l, bool idle_high) {
        return {.standard = s.code,
                .pcm_long_frame = s.long_sync,
                .data = l.data,
                .channel = l.channel,
                .clock_idle_high = idle_high};
    }

    static constexpr bool stereo(const I2sV2Config& c) { return c.standard != I2sV2Standard::pcm; }
    /// WS before the first frame, "high in I2S mode, or low for MSB- or
    /// LSB-justified or PCM modes" (28.4.8).
    static constexpr bool ws_rest(const I2sV2Config& c) { return c.standard == I2sV2Standard::philips; }
    static constexpr uint8_t data_bits(const I2sV2Config& c) {
        return c.data == I2sV2DataLength::bits16 ? 16 : c.data == I2sV2DataLength::bits24 ? 24 : 32;
    }
    /// Half-words of a channel, and of a frame.
    static constexpr uint8_t halves(const I2sV2Config& c) { return c.data == I2sV2DataLength::bits16 ? 1 : 2; }
    static constexpr uint8_t frame(const I2sV2Config& c) {
        return static_cast<uint8_t>(halves(c) * (stereo(c) ? 2u : 1u));
    }
    /// Whether half-word `i` belongs to the right channel: the left goes
    /// first, and 24 or 32 bits of data are two half-words (28.4.3).
    static constexpr bool right(const I2sV2Config& c, uint32_t i) { return i / halves(c) % 2u != 0u; }
    /// The bits of half-word `i` that cross. Of 24 the low byte of the second
    /// half-word is padding, or in the LSB justified standard the high byte
    /// of the first (28.4.3).
    static constexpr uint16_t crossing(const I2sV2Config& c, uint32_t i) {
        if (c.data != I2sV2DataLength::bits24) {
            return 0xFFFFu;
        }
        if (c.standard == I2sV2Standard::lsb_justified) {
            return i % 2u == 0u ? 0x00FFu : 0xFFFFu;
        }
        return i % 2u == 0u ? 0xFFFFu : 0xFF00u;
    }
    static void name(const char* what, const I2sV2Config& c) {
        say(what, ": ", data_bits(c), " bits in ", i2s_v2_channel_is_32(c) ? 32 : 16, ", CK at rest ",
            c.clock_idle_high ? "high" : "low", ", divider ", divisor(c),
            c.master_clock_out ? " with the master clock" : "");
    }

    // ---- the clock ----------------------------------------------------------------------

    /// Cycles of the core in some of the I2S clock, rounded up.
    static uint32_t cycles_of(uint32_t kernel) {
        return static_cast<uint32_t>((static_cast<uint64_t>(kernel) * Desk::Clock::hz + kernel_hz_ - 1u) / kernel_hz_);
    }
    static constexpr uint32_t divisor(const I2sV2Config& c) { return 2u * c.div + (c.odd ? 1u : 0u); }
    static constexpr void divisor(I2sV2Config& c, uint32_t d) {
        c.div = static_cast<uint8_t>(d / 2u);
        c.odd = d % 2u != 0u;
    }
    /// Divisors in a CK period, by the formulas of 28.4.4: one, and with the
    /// master clock out eight, or four for a channel of 32.
    static constexpr uint32_t ck_divisors(const I2sV2Config& c) {
        return !c.master_clock_out ? 1u : i2s_v2_channel_is_32(c) ? 4u : 8u;
    }
    /// A half-word on the wire, in cycles of the core.
    static uint32_t slot_cycles(const I2sV2Config& c) { return cycles_of(16u * ck_divisors(c) * divisor(c)); }
    /// The least divisor: I2SDIV is 2 or more (28.5.9), and CK no faster than
    /// what the desk lets SCK be.
    static uint32_t least_divisor() {
        const uint32_t sck = C::template pclk_hz<host>(Desk::clock) >> (static_cast<uint8_t>(Desk::fastest) + 1u);
        return std::max<uint32_t>(4u, (kernel_hz_ + sck - 1u) / sck);
    }

    /// The least divisor whose half-word lasts `cycles` or more. When the
    /// longest is too short the master clock is turned on, which its pad does
    /// not show: it is not handed to the block. False when that is not enough.
    static bool pace(I2sV2Config& c, uint32_t cycles) {
        for (const bool mck : {false, true}) {
            if (mck || !c.master_clock_out) {
                c.master_clock_out = mck;
                for (uint32_t d = least_divisor(); d <= 511u; ++d) {
                    divisor(c, d);
                    if (slot_cycles(c) >= cycles) {
                        return true;
                    }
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
    /// them, so the master's pulls hold CK and WS where they rest: a slave is
    /// enabled with WS at its rest level (28.4.8, ES0206 2.12.6).
    static void wires(const I2sV2Config& c) {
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
    /// Whether the pads' pulls hold WS at the rest of this standard: a
    /// resistor on the select's wire is stronger than they are, and a slave
    /// would then be enabled on the wrong level.
    static bool rests(const I2sV2Config& c) {
        fresh();
        ClientWs::release();
        HostWs::input(ws_rest(c) ? Desk::pull_up : Desk::pull_down);
        settle();
        return HostWs::read() == ws_rest(c);
    }
    static constexpr const char* held =
        "a resistor holds WS away from this standard's level at rest: the runs that start there are left out";

    /// Both ends out of reset, configured on their wires and enabled, the
    /// slave first ("The slave has to be enabled before the external master
    /// starts the communication", 28.4.6) and, when it transmits, with its
    /// first half-word already in.
    static bool link(const I2sV2Config& c, bool host_sends) {
        I2sV2Config m = c;
        m.mode = host_sends ? I2sV2Mode::host_transmit : I2sV2Mode::host_receive;
        I2sV2Config s = c;
        s.mode = host_sends ? I2sV2Mode::client_receive : I2sV2Mode::client_transmit;
        fresh();
        wires(c);
        if (!H::configure(m) || !P::configure(s)) {
            return false;
        }
        P::enable();
        if (!host_sends) {
            P::data(word(0));
        }
        H::enable();
        return true;
    }

    static constexpr uint8_t longest = 32;
    /// One end's half of a run.
    struct Out {
        uint8_t given = 0;    ///< half-words written
        uint32_t right = 0;   ///< CHSIDE at each write, a bit a half-word
    };
    struct In {
        uint8_t n = 0;        ///< half-words read
        uint32_t right = 0;   ///< CHSIDE at each read
        std::array<uint16_t, longest> v{};
    };
    template <typename S>
    static void give(Out& o, uint32_t sr, uint8_t most) {
        if ((sr & Sr::txe) != 0u && o.given < most) {
            o.right |= (sr & Sr::chside) != 0u ? 1UL << o.given : 0u;
            S::data(word(o.given));
            ++o.given;
        }
    }
    template <typename S>
    static void take(In& in, uint32_t sr) {
        if ((sr & Sr::rxne) != 0u && in.n < longest) {
            in.right |= (sr & Sr::chside) != 0u ? 1UL << in.n : 0u;
            in.v[in.n] = S::data();
            ++in.n;
        }
    }
    /// Time for `n` half-words and as many of zeros, and three frames more.
    static uint32_t enough(const I2sV2Config& c, uint8_t n) { return (2u * n + 24u) * slot_cycles(c); }

    /// Whether what came last is half-word `i` of the stream.
    static bool last_is(const I2sV2Config& c, const In& in, uint8_t i) {
        return in.n != 0u && ((in.v[in.n - 1u] ^ word(i)) & crossing(c, i)) == 0u;
    }
    /// What a receiver heard against what the other end sent. A slave that
    /// receives may have missed the master's first frames, `n` half-words
    /// being all that were sent; a master that receives may have read an idle
    /// line in the first ones, before a slave that sends came in. Whole frames
    /// both, two at the most (the opening comment). -1 when it is not so, or
    /// how many half-words. A last bit that the errata excuse is counted.
    static int8_t heard(const char* what, const I2sV2Config& c, const In& in, uint8_t n, bool by_slave) {
        for (uint8_t off = 0; off <= 2u * frame(c); off = static_cast<uint8_t>(off + frame(c))) {
            const uint8_t missed = by_slave ? off : 0;
            const uint8_t idle = by_slave ? 0 : off;
            const uint8_t due = static_cast<uint8_t>(n - missed);
            const uint16_t excused = !by_slave && last_bit_excused() ? 1u : 0u;
            uint32_t late = 0;
            bool ok = by_slave ? in.n == due : in.n >= due + idle;
            for (uint8_t i = 0; ok && i < due; ++i) {
                const uint16_t wrong = (in.v[idle + i] ^ word(missed + i)) & crossing(c, i);
                late += wrong != 0u ? 1u : 0u;
                ok = (wrong & ~excused) == 0u &&
                     (!stereo(c) || (((in.right >> (idle + i)) & 1u) != 0u) == right(c, i));
            }
            if (ok) {
                late_ += late;
                host_heard_ += by_slave ? 0u : due;
                return static_cast<int8_t>(off);
            }
        }
        name(what, c);
        say("  not the stream's: ", in.n, " half-words read of ", n, ", ", hex(in.v[0]), " ", hex(in.v[1]), " ",
            hex(in.v[2]), " ", hex(in.v[3]), " ..., the stream is ", hex(word(0)), " ", hex(word(1)), " ", hex(word(2)),
            " ", hex(word(3)), " ..., CHSIDE ", hex(in.right));
        return -1;
    }
    /// Whether the host's bus clock is above what the errata allow an I2S
    /// master whose CK pad is of this desk's class.
    static bool last_bit_excused() {
        return C::template pclk_hz<host>(Desk::clock) > C::i2s_pclk_ceiling_hz(Desk::speed);
    }
    /// What the letter's runs met of it.
    static void last_bits() {
        if (last_bit_excused()) {
            say("the host's bus clock is above the errata's row for its CK pad: of ", host_heard_,
                " half-words it received ", late_, " have the last bit wrong, not judged");
        }
    }
    /// 28.4.7: the side TXE asks for. The first of a slave is asked for before
    /// the master's WS says anything.
    static bool asked(const char* what, const I2sV2Config& c, const Out& o) {
        for (uint8_t i = 1; stereo(c) && i < o.given; ++i) {
            if ((((o.right >> i) & 1u) != 0u) != right(c, i)) {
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
        I2sV2Config c;
        uint16_t cfgr;
        uint16_t pr;
        uint16_t cr2;
    };
    // By hand from 28.5.8 - I2SMOD 11, I2SE 10, I2SCFG 9:8, PCMSYNC 7, I2SSTD
    // 5:4, CKPOL 3, DATLEN 2:1, CHLEN 0 - and 28.5.9 - MCKOE 9, ODD 8, I2SDIV
    // 7:0.
    static constexpr std::array<Row, 8> rows{{
        {{.mode = I2sV2Mode::host_transmit, .div = 21, .dma_transmit = true}, 0x0A00, 0x0015, 0x0002},
        {{.mode = I2sV2Mode::host_receive, .div = 2, .odd = true, .dma_receive = true}, 0x0B00, 0x0102, 0x0001},
        {{.mode = I2sV2Mode::client_transmit, .standard = I2sV2Standard::msb_justified}, 0x0810, 0x0002, 0},
        {{.mode = I2sV2Mode::client_receive, .standard = I2sV2Standard::lsb_justified}, 0x0920, 0x0002, 0},
        {{.mode = I2sV2Mode::client_receive, .standard = I2sV2Standard::pcm}, 0x0930, 0x0002, 0},
        {{.mode = I2sV2Mode::client_receive, .standard = I2sV2Standard::pcm, .pcm_long_frame = true}, 0x09B0, 0x0002, 0},
        {{.mode = I2sV2Mode::host_transmit, .data = I2sV2DataLength::bits24, .clock_idle_high = true}, 0x0A0A, 0x0002, 0},
        {{.mode = I2sV2Mode::host_receive,
          .data = I2sV2DataLength::bits32,
          .channel = I2sV2ChannelLength::bits32,
          .master_clock_out = true,
          .div = 255,
          .odd = true},
         0x0B05, 0x03FF, 0},
    }};

    /// Whether a block's three registers hold these values.
    template <typename S>
    static bool holds(uint32_t cfgr, uint32_t pr, uint32_t cr2 = 0) {
        const uint32_t is = S::regs().I2SCFGR;
        const uint32_t p = S::regs().I2SPR;
        const uint32_t c = S::regs().CR2;
        if (is != cfgr || p != pr || c != cr2) {
            say("I2SCFGR ", hex(is), " for ", hex(cfgr), ", I2SPR ", hex(p), " for ", hex(pr), ", CR2 ", hex(c), " for ",
                hex(cr2));
            return false;
        }
        return true;
    }
    template <typename S>
    static bool rows_hold() {
        bool ok = true;
        for (const Row& r : rows) {
            if (S::is_extension && i2s_v2_mode_is_host(r.c.mode)) {
                continue;
            }
            const bool taken = S::configure(r.c);
            // The extension has no generator, and its I2SPR stays as reset
            // left it (28.4.2).
            ok = taken && holds<S>(r.cfgr, S::is_extension ? 2u : r.pr, r.cr2) && S::i2s_mode_selected() &&
                 !S::enabled() && S::mode() == r.c.mode && ok;
            if constexpr (!S::is_extension) {
                ok = ok && S::prescaler_div() == r.c.div && S::prescaler_odd() == r.c.odd &&
                     S::master_clock_out() == r.c.master_clock_out;
            }
        }
        // The verbs of CR2, each its own bits.
        S::reset();
        S::dma_requests(true, true);
        ok = holds<S>(0, 2, 0x0003) && ok;
        S::dma_requests(true, false);
        ok = holds<S>(0, 2, 0x0002) && ok;
        S::txe_interrupt(true);
        S::rxne_interrupt(true);
        S::error_interrupt(true);
        S::dma_requests(false, true);
        ok = holds<S>(0, 2, 0x00E1) && ok;
        S::txe_interrupt(false);
        ok = holds<S>(0, 2, 0x0061) && ok;
        S::rxne_interrupt(false);
        ok = holds<S>(0, 2, 0x0021) && ok;
        S::error_interrupt(false);
        S::dma_requests(false, false);
        return holds<S>(0, 2) && ok;
    }

    static void registers() {
        auto& bench = Desk::bench;
        quiet();
        const bool host_rows = rows_hold<H>();
        const bool client_rows = rows_hold<P>();
        bench.verdict("eight configurations, and the verbs of CR2, write what 28.5.2, 28.5.8 and 28.5.9 code, both "
                      "instances", host_rows && client_rows);
        if constexpr (extended) {
            using X = I2sV2<C, host, true>;
            using Y = I2sV2<C, client, true>;
            fresh();
            const bool ext_rows = rows_hold<X>() && rows_hold<Y>();
            const bool alone = holds<H>(0, 2) && holds<P>(0, 2);
            bench.verdict("the extensions take the slaves' and leave their instance alone", ext_rows && alone);
            bench.verdict("an extension refuses to be a master, nothing written",
                          !X::configure({.mode = I2sV2Mode::host_transmit, .div = 9}) &&
                              !X::configure({.mode = I2sV2Mode::host_receive, .div = 9}) && holds<X>(0, 2));
        }

        fresh();
        bool refused = true;
        for (const uint8_t d : {uint8_t{0}, uint8_t{1}}) {
            for (const I2sV2Mode mode : {I2sV2Mode::host_transmit, I2sV2Mode::host_receive}) {
                refused = refused && !H::configure({.mode = mode, .div = d, .odd = true});
            }
            refused = refused && !H::prescaler(d, true);
        }
        refused = refused && !H::configure({.pcm_long_frame = true});
        bench.verdict("a master's I2SDIV of 0 or 1, and PCM's long frame outside PCM, are refused, nothing written",
                      refused && holds<H>(0, 2));
        bool ok = H::configure({.master_clock_out = true, .div = 9}) && H::prescaler(200, true) && holds<H>(0x0A00, 0x03C8) &&
                  H::prescaler(3, false) && holds<H>(0x0A00, 0x0203);
        H::enable();
        ok = !H::prescaler(30, false) && H::enabled() && holds<H>(0x0E00, 0x0203) && ok;
        bench.verdict("prescaler() moves I2SDIV and ODD alone, and is refused under I2SE", ok);
        ok = H::configure({.mode = I2sV2Mode::client_receive});
        bench.verdict("a configuration takes I2SE down with it", ok && !H::enabled() && holds<H>(0x0900, 0x0002));
        H::enable();
        H::select_spi_mode();
        bench.verdict("select_spi_mode(): I2SE and I2SMOD down, the rest as it was", !H::i2s_mode_selected() && holds<H>(0x0100, 0x0002));
        quiet();
    }

    // =============================================================================
    // p - the samples
    // =============================================================================
    // Sixteen half-words, four frames of the longest format. A master
    // transmitter is shut down when its last half-word has just begun, and that
    // half-word is read after it: "it is mandatory to wait for TXE = 1 and
    // BSY = 0" (28.4.5), which is what disable() does.

    static constexpr uint8_t count = 16;

    /// How many half-words of the runs were missed at a slave's start.
    static inline uint8_t missed_ = 0;

    static bool from_host(const char* what, const I2sV2Config& c) {
        Out o;
        In in;
        uint32_t errors = 0;
        bool ok = false;
        bool stopped = false;
        {
            typename C::Guard guard;   // a handler of the program's could outlast a half-word
            ok = link(c, true);
            (void)wait(
                [&] {
                    const uint32_t t = H::status();
                    give<H>(o, t, count);
                    const uint32_t r = P::status();
                    take<P>(in, r);
                    errors |= (t | r) & SpiV2Flag::errors;
                    return o.given == count && last_is(c, in, count - 2u);
                },
                enough(c, count));
            stopped = H::disable() && !H::enabled();
            const uint32_t r = P::status();
            take<P>(in, r);
            errors |= r & SpiV2Flag::errors;
            (void)P::disable();
        }
        if (!stopped || errors != 0u) {
            name(what, c);
            say("  shut down ", stopped, ", error flags ", hex(static_cast<uint16_t>(errors)));
        }
        const int8_t off = heard(what, c, in, count, true);
        missed_ = std::max<uint8_t>(missed_, off > 0 ? static_cast<uint8_t>(off) : uint8_t{0});
        return ok && stopped && errors == 0u && off >= 0 && asked(what, c, o);
    }
    static bool from_client(const char* what, const I2sV2Config& c) {
        Out o{.given = 1};
        In in;
        uint32_t errors = 0;
        bool ok = false;
        const uint8_t until = static_cast<uint8_t>(count + 2u * frame(c));
        {
            typename C::Guard guard;
            ok = link(c, false);
            (void)wait(
                [&] {
                    const uint32_t t = P::status();
                    give<P>(o, t, until + 2u);   // the slave never short of one
                    const uint32_t r = H::status();
                    take<H>(in, r);
                    errors |= (t | r) & SpiV2Flag::errors;
                    return last_is(c, in, count - 1u) || in.n >= until;
                },
                enough(c, until));
            (void)H::disable();
            pause(2u * slot_cycles(c));   // it ends the half-word in progress (28.4.5's sequences are timed for it)
            fresh();                      // the slave with a half-word nobody clocks
        }
        if (errors != 0u) {
            name(what, c);
            say("  error flags ", hex(static_cast<uint16_t>(errors)));
        }
        return ok && errors == 0u && heard(what, c, in, count, false) >= 0 && asked(what, c, o);
    }

    static void samples() {
        auto& bench = Desk::bench;
        quiet();
        const uint32_t need = polled_pace();
        I2sV2Config slowest{};
        if (!pace(slowest, need)) {
            bench.skip("this core cannot serve two ends in the longest half-word the divider makes");
            return;
        }
        bool said = false;
        for (const Standard& s : standards) {
            if (!rests(config(s, lengths[0], false))) {
                if (!said) {
                    bench.skip(held);
                    said = true;
                }
                continue;
            }
            bool out = true;
            bool in = true;
            missed_ = 0;
            for (const Length& l : lengths) {
                for (const bool idle_high : {false, true}) {
                    I2sV2Config c = config(s, l, idle_high);
                    (void)pace(c, need);
                    out = from_host(s.name, c) && out;
                    in = from_client(s.name, c) && in;
                }
            }
            bench.verdict(s.name, ": master transmitter to slave receiver, exact in every length and either CKPOL, the "
                                  "last sample whole after the shutdown", out);
            bench.verdict(s.name, ": slave transmitter to master receiver, exact in every length and either CKPOL", in);
            say(s.name, ": a slave missed ", missed_, " half-words at the most before its first");
        }
        last_bits();
        client_shutdown();
        quiet();
    }

    /// One sample out of a slave transmitter, its shutdown called while that
    /// sample is on its way: what the wait for TXE = 1 and BSY = 0 leaves of
    /// it. BSY is low for one CK period between two transfers (28.4.7), which
    /// has to hold the loop that looks for it.
    static void client_shutdown() {
        I2sV2Config c{};
        if (!rests(c) || !pace(c, 16u * 4u * turn())) {
            say("a slave transmitter's shutdown: not staged");
            return;
        }
        bool stopped = false;
        In in;
        {
            typename C::Guard guard;
            (void)link(c, false);
            stopped = P::disable();
            (void)wait(
                [&] {
                    take<H>(in, H::status());
                    return last_is(c, in, 0) || in.n >= 6u;
                },
                8u * slot_cycles(c));
            (void)H::disable();
            pause(2u * slot_cycles(c));
        }
        say("a slave transmitter's shutdown answers ", stopped, ", its last sample ",
            last_is(c, in, 0) ? "whole" : "not whole");
    }

    // =============================================================================
    // q - the rate
    // =============================================================================
    // The formulas of 28.4.4: a sampling period is 32 or 64 times the divisor,
    // 256 times with the master clock out. A master receiver runs by itself,
    // one RXNE a channel with 16 bits of data, so the time from the first to
    // the last of a run is the frames between them and nothing else, each end
    // read by a polling loop that is late by a turn at the most. The frames are
    // enough for one more in the divisor to show: 32 cycles of the I2S clock a
    // frame at the least, against four turns.

    static uint32_t timed(uint32_t channels) {
        typename C::Guard guard;   // nothing but the wire between the two readings
        H::enable();
        const uint32_t t0 = next_half_word();
        for (uint32_t i = 1; i < channels; ++i) {
            (void)came<H>(Sr::rxne);
            (void)H::data();
        }
        return next_half_word() - t0;
    }
    static uint32_t next_half_word() {
        (void)came<H>(Sr::rxne);
        const uint32_t t = Desk::cycles();
        (void)H::data();
        return t;
    }

    static void rates() {
        auto& bench = Desk::bench;
        quiet();
        const uint32_t look = turn();
        const uint32_t frames = 8u + look / 4u;
        say("a turn of the polling loop costs ", look, " cycles, the I2S clock is ", kernel_hz_, " Hz, ", frames,
            " frames a run");
        struct Case {
            const char* name;
            I2sV2Standard standard;
            I2sV2ChannelLength channel;
            bool mck;
            uint32_t factor;   ///< 0 where 28.4.4 has no formula
        };
        static constexpr Case cases[] = {
            {"16-bit channels, period 32 x the divisor", I2sV2Standard::philips, I2sV2ChannelLength::bits16, false, 32},
            {"32-bit channels, period 64 x", I2sV2Standard::philips, I2sV2ChannelLength::bits32, false, 64},
            {"the master clock, 16-bit channels, period 256 x", I2sV2Standard::msb_justified,
             I2sV2ChannelLength::bits16, true, 256},
            {"the master clock, 32-bit channels, period 256 x", I2sV2Standard::lsb_justified,
             I2sV2ChannelLength::bits32, true, 256},
            {"PCM of 16 bits", I2sV2Standard::pcm, I2sV2ChannelLength::bits16, false, 0},
            {"PCM of 32 bits", I2sV2Standard::pcm, I2sV2ChannelLength::bits32, false, 0},
            {"PCM of 16 bits, the master clock", I2sV2Standard::pcm, I2sV2ChannelLength::bits16, true, 0},
            {"PCM of 32 bits, the master clock", I2sV2Standard::pcm, I2sV2ChannelLength::bits32, true, 0},
        };
        bool formula = true;
        for (const Case& k : cases) {
            I2sV2Config c{.mode = I2sV2Mode::host_receive,
                          .standard = k.standard,
                          .channel = k.channel,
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
                (void)H::configure(c);
                const uint32_t took = timed(frames * (stereo(c) ? 2u : 1u));
                (void)H::disable();
                if (k.factor == 0u) {
                    const uint32_t unit = cycles_of(frames * d);
                    say(k.name, ": a frame lasts ", (took + unit / 2u) / unit, " x the divisor");
                    continue;
                }
                const int32_t due = static_cast<int32_t>(cycles_of(frames * k.factor * d));
                const int32_t resolution = static_cast<int32_t>(2u * look + 1u);
                bench.within(k.name, static_cast<int32_t>(took), due - resolution, due + resolution,
                             d % 2u == 0u ? "cycles, the divisor even" : "cycles, the divisor odd");
                formula = formula && i2s_v2_fs_hz(kernel_hz_, c.div, c.odd, i2s_v2_channel_is_32(c), k.mck) ==
                                         kernel_hz_ / (k.factor * d);
            }
        }
        bench.verdict("i2s_v2_fs_hz() answers the same periods", formula);
        quiet();
    }

    // =============================================================================
    // r - the flags and the line
    // =============================================================================
    // The slave's flags are staged by hand: this program is the master, on the
    // host's pads as plain outputs, one CK period in two microseconds, Philips
    // standard, 16 bits in 16. The interrupt controller's line stays off until
    // the last check and its pending bit is the witness, because UDR and FRE
    // are cleared by the very read of SR that would show them (28.4.8).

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
    static void hand(I2sV2Mode mode) {
        fresh();
        hand_sends_ = mode == I2sV2Mode::client_receive;
        HostCk::output(false);
        HostWs::output(true);
        if (hand_sends_) {
            HostSd::output(false);
        } else {
            HostSd::input(Desk::pull_down);
        }
        client_wires();
        (void)P::configure({.mode = mode});
    }
    /// 28.4.6 and 28.4.8: off, and on again with WS at its rest level.
    static void again() {
        (void)P::disable();
        (void)clock(true);
        P::enable();
    }

    static void arm(uint32_t enable) {
        P::txe_interrupt(enable == Cr2::txeie);
        P::rxne_interrupt(enable == Cr2::rxneie);
        P::error_interrupt(enable == Cr2::errie);
        Desk::clear_pending(P::irq);
        settle();
    }
    static bool up() {
        settle();
        return Desk::pending(P::irq);
    }
    /// The line down for good: pending once more would say the cause stands.
    static bool down() {
        Desk::clear_pending(P::irq);
        settle();
        return !Desk::pending(P::irq);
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
        host_overrun();
        on_the_vectors();
        last_bits();
        quiet();
    }

    static void transmit_empty() {
        auto& bench = Desk::bench;
        hand(I2sV2Mode::client_transmit);
        arm(Cr2::txeie);
        const bool low_disabled = !up() && !P::tx_empty();
        P::enable();
        const bool raised = up() && named(SpiV2Flag::txe);
        P::data(word(0));
        const bool fell = !P::tx_empty() && down();
        bench.verdict("TXE under TXEIE: down with I2SE, up with an empty buffer, down with a half-word in it",
                      low_disabled && raised && fell);
        // The buffer goes to the shifter "during the first bit transmission".
        announce();
        bool sd = clock(false);
        const bool asks_right = up() && P::tx_empty() && P::right_channel();
        P::data(word(1));
        uint16_t left = static_cast<uint16_t>((sd ? 0x8000u : 0u) | channel(false, 0, 1));
        const uint16_t right = channel(true);
        bench.verdict("...and up again when the left half-word has begun, CHSIDE asking for the right one", asks_right);
        bench.verdict("...both read bit by bit off SD", left == word(0) && right == word(1));
        (void)P::disable();
    }

    static void underrun() {
        auto& bench = Desk::bench;
        hand(I2sV2Mode::client_transmit);
        arm(Cr2::errie);
        P::enable();
        (void)clock(true);
        const bool early = up();
        (void)clock(false);
        (void)clock(false);
        const bool raised = up() && named(SpiV2Flag::underrun);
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
        P::data(word(2));
        announce();
        const bool first = clock(false);
        const bool second_asked = P::tx_empty();
        P::data(word(3));
        const uint16_t left = static_cast<uint16_t>((first ? 0x8000u : 0u) | channel(false, 0, 1));
        const uint16_t right = channel(true);
        bench.verdict("...and the slave switched off and on sends exact again, from the left channel",
                      second_asked && left == word(2) && right == word(3));
        (void)P::disable();
    }

    static void receive_full() {
        hand(I2sV2Mode::client_receive);
        arm(Cr2::rxneie);
        P::enable();
        announce();
        const bool early = up();
        (void)channel(false, word(0));
        const bool raised = up() && named(SpiV2Flag::rxne) && !P::right_channel();
        const bool left = P::data() == word(0);
        const bool fell = down();
        (void)channel(true, word(1));
        const bool right = up() && P::right_channel() && P::data() == word(1);
        Desk::bench.verdict("RXNE under RXNEIE: a half-word complete, down when DR is read, CHSIDE its channel",
                            !early && raised && left && fell && right);
        (void)P::disable();
    }

    static void overrun() {
        auto& bench = Desk::bench;
        hand(I2sV2Mode::client_receive);
        arm(Cr2::errie);
        P::enable();
        announce();
        (void)channel(false, word(0));
        const bool early = up();
        (void)channel(true, word(1));
        const bool raised = up() && named(SpiV2Flag::overrun);
        bench.verdict("OVR under ERRIE: a half-word complete with the one before it unread", !early && raised);
        const bool stands = P::overrun();
        const bool kept = P::data() == word(0);
        (void)channel(false, word(2));   // the buffer empty, OVR standing
        const bool taken = P::data() == word(2);
        bench.verdict("...the first is kept", kept);
        say("a half-word that comes with the buffer read and OVR still up is ", taken ? "taken" : "lost");
        P::clear_overrun();
        bench.verdict("...SR alone does not clear it, DR and then SR do", stands && !P::overrun() && down());

        again();
        announce();
        (void)channel(false, word(3));
        const bool left = P::rx_ready() && !P::right_channel() && P::data() == word(3);
        (void)channel(true, word(4));
        const bool right = P::right_channel() && P::data() == word(4);
        bench.verdict("...and the slave switched off and on hears exact again, from the left channel", left && right);
        (void)channel(false, word(5));
        (void)channel(true, word(6));
        const bool twice = P::overrun();
        P::clear_overrun();
        bench.verdict("clear_overrun() clears it by itself", twice && !P::overrun() && !P::rx_ready());
        (void)P::disable();
    }

    static void frame_error() {
        auto& bench = Desk::bench;
        hand(I2sV2Mode::client_receive);
        arm(Cr2::errie);
        P::enable();
        announce();
        (void)channel(false, word(0));
        (void)P::data();
        (void)channel(true, word(1));
        (void)P::data();
        for (uint8_t b = 0; b < 5u; ++b) {
            (void)clock(false);
        }
        const bool early = up();
        (void)clock(true);   // ten clocks before its time
        (void)clock(true);
        const bool raised = up() && named(SpiV2Flag::frame_error);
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
        (void)P::data();
        announce();
        (void)channel(false, word(2));
        const bool left = !P::right_channel() && P::data() == word(2);
        (void)channel(true, word(3));
        const bool right = P::right_channel() && P::data() == word(3);
        bench.verdict("...and the slave switched off and on with WS high is in step again", left && right);
        (void)P::disable();
    }

    /// A slave enabled five clocks into the left channel, WS at its active
    /// level, which 28.4.8 says not to do. What it hears is printed: one that
    /// starts on the level is out of step, and on some parts stays so (ES0287
    /// 2.11.6), one that waits for the transition is in step with the next
    /// frame. The way back is judged: off, and on again with WS at rest.
    static void join() {
        hand(I2sV2Mode::client_receive);
        announce();
        for (uint8_t b = 0; b < 5u; ++b) {
            (void)clock(false, ((word(0) >> (15u - b)) & 1u) != 0u);
        }
        P::enable();
        (void)channel(false, word(0), 5);
        (void)channel(true, word(1));
        const bool at_once = P::rx_ready();   // no transition to low so far that leaves room for sixteen bits
        (void)P::data();
        (void)channel(false, word(2));
        const bool in_step = P::rx_ready() && !P::right_channel() && P::data() == word(2);
        say("a slave enabled inside a channel ", at_once ? "starts at once, on the level" : "waits for the transition",
            in_step ? ", and is in step with the next frame" : ", and is out of step with the next frame");
        again();
        P::clear_overrun();   // and what it had heard
        announce();
        (void)channel(false, word(3));
        const bool left = P::rx_ready() && !P::right_channel() && P::data() == word(3);
        (void)channel(true, word(4));
        const bool right = P::rx_ready() && P::right_channel() && P::data() == word(4);
        Desk::bench.verdict("...and switched off, and on again with WS at rest, it is in step from the left channel",
                            left && right);
        (void)P::disable();
    }

    /// The other end's one error: a master receiver nobody reads.
    static void host_overrun() {
        I2sV2Config c{.mode = I2sV2Mode::host_receive};
        (void)pace(c, polled_pace());
        fresh();
        wires(c);
        (void)H::configure(c);
        H::error_interrupt(true);
        Desk::clear_pending(H::irq);
        H::enable();
        const bool raised = wait([] { return Desk::pending(H::irq); }, 8u * slot_cycles(c));
        const bool is_overrun = H::isr() == SpiV2Flag::overrun;
        const bool never_busy = !H::busy();
        (void)H::disable();
        pause(2u * slot_cycles(c));
        H::clear_overrun();
        Desk::clear_pending(H::irq);
        settle();
        Desk::bench.verdict("OVR under ERRIE at a master receiver, whose BSY stays low, and cleared after its shutdown",
                            raised && is_overrun && never_busy && !Desk::pending(H::irq));
        H::error_interrupt(false);
    }

    // ---- both ends in their interrupts -------------------------------------------------

    template <typename S>
    static bool service() {
        if (!served_.live) {
            return false;
        }
        const uint32_t f = S::isr();
        if ((f & SpiV2Flag::txe) != 0u) {
            const uint8_t i = served_.given;
            if (i < served_.most) {
                S::data(word(i));
                served_.given = static_cast<uint8_t>(i + 1u);
            } else {
                S::txe_interrupt(false);
            }
        }
        if ((f & SpiV2Flag::rxne) != 0u) {
            const uint8_t i = served_.n;
            if (i < longest) {
                served_.in.right |= S::right_channel() ? 1UL << i : 0u;
                served_.in.v[i] = S::data();
                served_.n = static_cast<uint8_t>(i + 1u);
            } else {
                S::rxne_interrupt(false);
            }
        }
        return true;
    }
    /// A run of which every half-word is served by a vector.
    static bool by_vectors(const char* what, const I2sV2Config& c, bool host_sends) {
        fresh();
        served_ = {};
        const uint8_t sent = count;
        const uint8_t until = static_cast<uint8_t>(count + 2u * frame(c));   // a master may read idle frames first
        served_.most = host_sends ? sent : static_cast<uint8_t>(until + 2u);
        I2sV2Config m = c;
        m.mode = host_sends ? I2sV2Mode::host_transmit : I2sV2Mode::host_receive;
        I2sV2Config s = c;
        s.mode = host_sends ? I2sV2Mode::client_receive : I2sV2Mode::client_transmit;
        wires(c);
        if (!H::configure(m) || !P::configure(s)) {
            return false;
        }
        served_.live = true;
        H::txe_interrupt(host_sends);
        H::rxne_interrupt(!host_sends);
        P::txe_interrupt(!host_sends);
        P::rxne_interrupt(host_sends);
        Desk::clear_pending(H::irq);
        Desk::clear_pending(P::irq);
        C::Interrupts::enable(H::irq);
        C::Interrupts::enable(P::irq);
        P::enable();
        (void)wait([host_sends] { return host_sends || served_.given != 0u; }, slot_cycles(c));
        H::enable();
        // The last of the stream, or as many as it can be behind.
        (void)wait([&] { return served_.n >= (host_sends ? sent : until); }, enough(c, until));
        const bool stopped = !host_sends || H::disable();
        C::Interrupts::disable(H::irq);
        C::Interrupts::disable(P::irq);
        served_.live = false;
        In in = served_.in;
        in.n = served_.n;
        (void)H::disable();
        pause(2u * slot_cycles(c));
        fresh();
        return heard(what, c, in, sent, host_sends) >= 0 && stopped;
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
        uint8_t ran = 0;
        for (const Case& k : cases) {
            I2sV2Config c = config(standards[k.standard], lengths[k.length], false);
            if (!pace(c, need)) {
                Desk::bench.skip("both ends in their interrupts: this core cannot serve two handlers in the longest "
                                 "half-word the divider makes");
                return;
            }
            if (!rests(c)) {
                continue;
            }
            for (const bool host_sends : {true, false}) {
                ok = by_vectors(standards[k.standard].name, c, host_sends) && ok;
                ++ran;
            }
        }
        Desk::bench.verdict("both ends in their interrupts, 16 half-words each way, exact: Philips 16 bits, LSB "
                            "justified 24, PCM 32", ok && ran != 0u);
    }

    // =============================================================================
    // u - DMA
    // =============================================================================
    // "DMA is working in exactly the same way as for the SPI mode" (28.4.10):
    // the four engines of the SPI's letters, a request a half-word.

    static bool engine_service() {
        if (!engine_.live) {
            return false;
        }
        const auto failed = [](uint8_t flags, uint8_t error) { return (flags & error) != 0u; };
        engine_.failed = failed(Desk::HostRx::service(), Desk::HostRx::flag_error) || engine_.failed;
        engine_.failed = failed(Desk::HostTx::service(), Desk::HostTx::flag_error) || engine_.failed;
        engine_.failed = failed(Desk::ClientRx::service(), Desk::ClientRx::flag_error) || engine_.failed;
        engine_.failed = failed(Desk::ClientTx::service(), Desk::ClientTx::flag_error) || engine_.failed;
        return true;
    }
    static inline std::array<uint16_t, longest> dma_out_{}, dma_in_{};

    static bool by_engines(const char* what, const I2sV2Config& c, bool host_sends) {
        using SH = SpiV2<C, host>;
        using SP = SpiV2<C, client>;
        const uint8_t until = static_cast<uint8_t>(count + 2u * frame(c));
        const uint8_t out_n = host_sends ? count : static_cast<uint8_t>(until + 2u);
        for (uint8_t i = 0; i < longest; ++i) {
            dma_out_[i] = word(i);
        }
        dma_in_.fill(0);
        fresh();
        wires(c);
        I2sV2Config m = c;
        m.mode = host_sends ? I2sV2Mode::host_transmit : I2sV2Mode::host_receive;
        (host_sends ? m.dma_transmit : m.dma_receive) = true;
        I2sV2Config s = c;
        s.mode = host_sends ? I2sV2Mode::client_receive : I2sV2Mode::client_transmit;
        (host_sends ? s.dma_receive : s.dma_transmit) = true;
        if (!H::configure(m) || !P::configure(s)) {
            return false;
        }
        engine_.failed = false;
        engine_.live = true;
        C::template arm_engine<typename Desk::HostRx>(H::data_address(), SH::dma_rx_request(), C::dma_level_loses, C::dma_irq_error);
        C::template arm_engine<typename Desk::HostTx>(H::data_address(), SH::dma_tx_request(), C::dma_level_waits, C::dma_irq_error);
        C::template arm_engine<typename Desk::ClientRx>(P::data_address(), SP::dma_rx_request(), C::dma_level_loses, C::dma_irq_error);
        C::template arm_engine<typename Desk::ClientTx>(P::data_address(), SP::dma_tx_request(), C::dma_level_waits, C::dma_irq_error);
        const std::span<uint16_t> in(dma_in_.data(), until);
        const std::span<const uint16_t> out(dma_out_.data(), out_n);
        bool ok = host_sends ? Desk::ClientRx::start(in) : Desk::HostRx::start(in);
        P::enable();
        ok = (host_sends || Desk::ClientTx::start(out)) && ok;
        settle();
        H::enable();
        ok = (!host_sends || Desk::HostTx::start(out)) && ok;
        // The run is over when its last half-word is in memory; a slave that
        // missed the first frames leaves its block short, and heard() tells.
        const auto landed = [&]() -> uint8_t {
            for (uint8_t i = until; i != 0u; --i) {
                if (static_cast<volatile uint16_t&>(dma_in_[i - 1u]) != 0u) {
                    return i;
                }
            }
            return 0;
        };
        In got;
        (void)wait(
            [&] {
                got.n = landed();
                got.v = dma_in_;
                return host_sends ? last_is(c, got, count - 1u) : got.n >= until;
            },
            enough(c, until) + 64u * turn() * until);
        ok = !engine_.failed && ok;
        ok = (!host_sends || H::disable()) && ok;
        (void)H::disable();
        pause(2u * slot_cycles(c));
        fresh();
        Desk::HostRx::stop();
        Desk::HostTx::stop();
        Desk::ClientRx::stop();
        Desk::ClientTx::stop();
        engine_.live = false;
        // CHSIDE is not in memory: the order of the channels is the stream's.
        for (uint8_t i = 0; i < longest; ++i) {
            got.right |= right(c, i) ? 1UL << i : 0u;
        }
        return heard(what, c, got, count, host_sends) >= 0 && ok;
    }
    static void on_the_engines() {
        auto& bench = Desk::bench;
        if constexpr (!engines) {
            bench.skip("this desk names no DMA engines");
        } else {
            quiet();
            bool left_out = false;
            for (const Standard& s : {standards[0], standards[1], standards[4]}) {
                bool ok = true;
                for (const Length& l : {lengths[0], lengths[3]}) {
                    I2sV2Config c = config(s, l, false);
                    (void)pace(c, 0);   // the fastest: nothing here waits for the core
                    if (!rests(c)) {
                        left_out = true;
                        break;
                    }
                    ok = by_engines(s.name, c, true) && by_engines(s.name, c, false) && ok;
                }
                if (left_out) {
                    left_out = false;
                    bench.skip(held);
                    continue;
                }
                bench.verdict(s.name, ": sixteen half-words of 16 and of 32 bits on the engines at the fastest rate, exact "
                                      "both ways", ok);
            }
            last_bits();
            quiet();
        }
    }

    // =============================================================================
    // y - full duplex
    // =============================================================================
    // 28.4.2: the instance and its extension on one CK and one WS, "always in
    // slave mode" the extension, whatever its instance is. The host sends on
    // its SD and hears on its extension's; the client the other way round.

    static void full_duplex() {
        auto& bench = Desk::bench;
        if constexpr (!extended) {
            bench.skip("one of the two instances has no full-duplex extension");
        } else {
            using X = I2sV2<C, host, true>;
            using Y = I2sV2<C, client, true>;
            quiet();
            bool any = false;
            for (const Standard& s : standards) {
                bool ok = true;
                for (const Length& l : lengths) {
                    I2sV2Config c = config(s, l, false);
                    if (!pace(c, 2u * polled_pace())) {
                        bench.skip("this core cannot serve four ends in the longest half-word the divider makes");
                        quiet();
                        return;
                    }
                    if (!rests(c)) {
                        ok = false;
                        break;
                    }
                    any = true;
                    ok = both_ways<X, Y>(s.name, c) && ok;
                }
                if (!any) {
                    bench.skip(held);
                    any = false;
                    continue;
                }
                any = false;
                bench.verdict(s.name, ": both directions at once through the extensions, exact in every length", ok);
            }
            last_bits();
            quiet();
        }
    }
    template <typename X, typename Y>
    static bool both_ways(const char* what, const I2sV2Config& c) {
        const uint8_t until = static_cast<uint8_t>(count + 2u * frame(c));
        const auto as = [&c](I2sV2Mode m) {
            I2sV2Config r = c;
            r.mode = m;
            return r;
        };
        Out forth;
        Out back{.given = 1};
        In at_client;
        In at_host;
        bool ok = false;
        uint32_t errors = 0;
        {
            typename C::Guard guard;
            fresh();
            wires(c);
            HostMiso::function(Desk::host_ext_function, {.pull = Desk::pull_down});
            ClientMiso::function(Desk::client_ext_function, {.speed = Desk::speed});
            ok = H::configure(as(I2sV2Mode::host_transmit)) && X::configure(as(I2sV2Mode::client_receive)) &&
                 P::configure(as(I2sV2Mode::client_receive)) && Y::configure(as(I2sV2Mode::client_transmit));
            Y::enable();
            Y::data(word(0));
            P::enable();
            X::enable();
            H::enable();
            (void)wait(
                [&] {
                    const uint32_t t = H::status();
                    give<H>(forth, t, until);
                    const uint32_t r = P::status();
                    take<P>(at_client, r);
                    const uint32_t u = Y::status();
                    give<Y>(back, u, longest);
                    const uint32_t v = X::status();
                    take<X>(at_host, v);
                    errors |= (t | r | u | v) & SpiV2Flag::errors;
                    return forth.given == until && last_is(c, at_client, until - 2u);
                },
                enough(c, until));
            ok = H::disable() && ok;
            take<P>(at_client, P::status());
            take<X>(at_host, X::status());
            fresh();
        }
        if (errors != 0u) {
            name(what, c);
            say("  error flags ", hex(static_cast<uint16_t>(errors)));
        }
        return heard(what, c, at_client, until, true) >= 0 && heard(what, c, at_host, count, false) >= 0 && ok &&
               errors == 0u;
    }

    // ---- the state the vectors share with the letters ----------------------------------

    struct Served {
        volatile bool live = false;
        volatile uint8_t given = 0;
        volatile uint8_t n = 0;
        uint8_t most = 0;
        In in{};
    };
    struct Engine {
        volatile bool live = false;
        volatile bool failed = false;   ///< an engine raised its error flag
    };
    static inline Served served_{};
    static inline Engine engine_{};
    static inline bool hand_sends_ = true;   ///< whether clock() drives SD
    static inline uint32_t kernel_hz_ = 1;
    static inline uint32_t late_ = 0;         ///< half-words accepted with their last bit wrong
    static inline uint32_t host_heard_ = 0;   ///< of so many the host's side received
    };   // Letters
};

} // namespace brio
