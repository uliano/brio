/*
 * i2s_v1_suite.hpp
 *
 * The audio face of WCH's SPI, version 1 (brio/wch/spi_v1.hpp, WchI2sV1):
 * the letters that run as they are written on a chip whose SPI2 and SPI3 have
 * one and on the block's model on a PC. The SPI face is WchSpiV1Suite's
 * (test/wch/spi_v1_suite.hpp).
 *
 * TWO INSTANCES AND THREE WIRES of one board: CK to CK, WS to WS, SD to SD.
 * `host` is the instance that makes the clock. What has to be staged to the
 * bit is clocked by the program itself, moving the host's three pads as
 * outputs with the host's block off.
 *
 * WHAT THE DESK STATES, beside the family's part (test/st/desk.hpp):
 *
 *     using Chip = ...;                      // the family's table
 *     using Pull = ...;                      // its pads' pulls: up, down
 *     static constexpr uint8_t host = 3, client = 2;
 *     static constexpr I2sPins host_pins = ..., client_pins = ...;   // no master clock pad
 *     static constexpr auto speed = ...;     // the class of the pads that drive
 *     static constexpr uint32_t fastest_ck_hz = ...;   // what the wires are asked to carry
 *     static uint32_t i2s_kernel_hz();       // the clock the divider divides, no faster than the core's
 *     using HostTx, HostRx, ClientTx, ClientRx = ...;   // the requests' engines, of half-words
 *
 * and three vectors are the suite's: host_isr(), client_isr() and, from each
 * engine's, dma_isr().
 *
 * It judges the driver against the CH32FV2x_V3xRM, sections 20.3, 20.4.8 and
 * 20.4.9. WHAT THE MANUAL LEAVES OPEN IS PRINTED AND NOT JUDGED:
 *
 *  - whether a client hears the host's first frame: a run is exact when its
 *    samples are, from the first of a frame, and at most two frames are
 *    missing ahead of them;
 *  - what a client enabled inside a channel hears: that it is in step when it
 *    is switched off and on with WS at rest is judged;
 *  - what a receive buffer read under a standing OVR does with the next
 *    half-word;
 *  - how long a PCM frame lasts: the formulas of 20.3.3 are for two channels,
 *    and PCM has one.
 *
 * HOW A VERDICT STAYS INDEPENDENT OF THE CORE. The block holds one half-word
 * each way, so the clock is slowed to the core: pace() picks the divider from
 * the cost of a turn of the polling loop, measured here, and turns the master
 * clock on for its longer periods when a divider of 511 is not enough. A
 * polled run masks interrupts, for tens of half-words at the most. A time is
 * judged between two half-words of one run, so nothing of the start is in it.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <algorithm>
#include <array>
#include <span>

#include "../st/suite_tools.hpp"
#include "util/print.hpp"
#include "wch/spi_v1.hpp"

namespace brio {

template <typename Desk>
class WchI2sV1Suite : SuiteTools<Desk> {
    using Tools = SuiteTools<Desk>;
    using Tools::pause;
    using Tools::say;
    using Tools::settle;
    using Tools::us;
    using Tools::wait;

    using C = typename Desk::Chip;
    using Regs = WchSpiV1Regs;
    using Ctlr1 = Regs::Ctlr1;
    using Ctlr2 = Regs::Ctlr2;
    using Statr = Regs::Statr;
    using Flag = WchSpiV1Flag;
    using Config = WchI2sV1Config;
    using Mode = WchI2sV1Mode;
    using Std = WchI2sV1Standard;
    using Data = WchI2sV1DataLength;
    using Channel = WchI2sV1ChannelLength;
    using Pull = typename Desk::Pull;
    using Interrupts = typename C::Chip::Interrupts;

    using H = WchI2sV1<C, Desk::host>;
    using P = WchI2sV1<C, Desk::client>;
    static constexpr auto host_pins = Desk::host_pins;
    static constexpr auto client_pins = Desk::client_pins;
    using HostCk = typename C::template Pad<host_pins.ck>;
    using HostWs = typename C::template Pad<host_pins.ws>;
    using HostSd = typename C::template Pad<host_pins.sd>;
    using ClientCk = typename C::template Pad<client_pins.ck>;
    using ClientWs = typename C::template Pad<client_pins.ws>;
    using ClientSd = typename C::template Pad<client_pins.sd>;

    static constexpr bool engines = Desk::HostTx::present;

public:
    WchI2sV1Suite() = delete;

    static void letters() {
        auto& b = Desk::bench;
        b.letter('a', "the registers of a configuration, and what is refused", registers);
        b.letter('b', "the three wires, and the pads of each role", wires_and_pads);
        b.letter('c', "the samples, every format, host to client", samples_out);
        b.letter('d', "the samples, every format, client to host", samples_in);
        b.letter('e', "the sampling rate, timed", rates);
        b.letter('f', "a client that sends, clocked by hand: TXE, CHSIDE, the underrun", sending);
        b.letter('g', "a client that listens, clocked by hand: RXNE, the overrun, the step", listening);
        b.letter('h', "a host that listens: its overrun, and how it stops", host_stops);
        b.letter('i', "both ends in their interrupts", on_the_vectors);
        b.letter('j', "both ends on the DMA engines", on_the_engines);
    }

    static void host_isr() { service<H>(); }
    static void client_isr() { service<P>(); }
    static void dma_isr() {
        if constexpr (engines) {
            if (engine_live_) {
                const auto failed = [](uint8_t flags, uint8_t error) { return (flags & error) != 0u; };
                bool bad = failed(Desk::HostRx::service(), Desk::HostRx::flag_error);
                bad |= failed(Desk::HostTx::service(), Desk::HostTx::flag_error);
                bad |= failed(Desk::ClientRx::service(), Desk::ClientRx::flag_error);
                bad |= failed(Desk::ClientTx::service(), Desk::ClientTx::flag_error);
                if (bad) {
                    engine_failed_ = true;
                }
            }
        }
    }

private:
    // --- The instruments ----------------------------------------------------

    static constexpr uint16_t word(uint32_t i) { return static_cast<uint16_t>(Tools::word(i)); }

    template <typename S>
    static bool came(uint32_t flag, uint32_t looks = S::channel_spins) {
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
        (void)came<H>(Statr::udr, looks);
        return (Desk::cycles() - t0 + looks - 1u) / looks;
    }

    /// Both blocks out of their reset line with their gates open, their lines
    /// off, every pad let go.
    static void quiet() {
        Interrupts::disable(H::irq);
        Interrupts::disable(P::irq);
        H::bus_clock(true);
        P::bus_clock(true);
        fresh();
        served_ = {};
        catching_ = false;
        entries_ = 0;
        engine_live_ = false;
        H::template release_pads<host_pins>();
        P::template release_pads<client_pins>();
        kernel_hz_ = Desk::i2s_kernel_hz();
    }
    static void fresh() {
        H::reset();
        P::reset();
    }

    // --- The formats --------------------------------------------------------

    struct Standard {
        const char* name;
        Std code;
        bool long_sync;
    };
    static constexpr std::array<Standard, 5> standards{{{"Philips", Std::philips, false},
                                                        {"MSB justified", Std::msb_justified, false},
                                                        {"LSB justified", Std::lsb_justified, false},
                                                        {"PCM, short sync", Std::pcm, false},
                                                        {"PCM, long sync", Std::pcm, true}}};
    struct Length {
        Data data;
        Channel channel;
    };
    static constexpr std::array<Length, 4> lengths{{{Data::bits16, Channel::bits16},
                                                    {Data::bits16, Channel::bits32},
                                                    {Data::bits24, Channel::bits32},
                                                    {Data::bits32, Channel::bits32}}};
    static constexpr Config config(const Standard& s, const Length& l, bool idle_high) {
        return {.standard = s.code,
                .pcm_long_frame = s.long_sync,
                .data = l.data,
                .channel = l.channel,
                .clock_idle_high = idle_high};
    }
    static constexpr Config as(Config c, Mode m) {
        c.mode = m;
        return c;
    }

    static constexpr bool stereo(const Config& c) { return c.standard != Std::pcm; }
    /// WS before the first frame: high for Philips, whose left channel is the
    /// low one, and low for the others (the figures of 20.3.2).
    static constexpr bool ws_rest(const Config& c) { return c.standard == Std::philips; }
    static constexpr uint8_t data_bits(const Config& c) {
        return c.data == Data::bits16 ? 16 : c.data == Data::bits24 ? 24 : 32;
    }
    static constexpr uint8_t frame(const Config& c) {
        return static_cast<uint8_t>(wch_i2s_v1_accesses_per_channel(c) * (stereo(c) ? 2u : 1u));
    }
    /// Whether half-word `i` belongs to the right channel: the left goes first.
    static constexpr bool right(const Config& c, uint32_t i) {
        return i / wch_i2s_v1_accesses_per_channel(c) % 2u != 0u;
    }
    /// The bits of half-word `i` that cross. Of 24 the low byte of the second
    /// half-word is padding, or in the LSB justified standard the high byte of
    /// the first (20.3.2.1, 20.3.2.3).
    static constexpr uint16_t crossing(const Config& c, uint32_t i) {
        if (c.data != Data::bits24) {
            return 0xFFFFu;
        }
        if (c.standard == Std::lsb_justified) {
            return i % 2u == 0u ? 0x00FFu : 0xFFFFu;
        }
        return i % 2u == 0u ? 0xFFFFu : 0xFF00u;
    }
    static void name(const char* what, const Config& c) {
        say(what, ": ", data_bits(c), " bits in ", wch_i2s_v1_channel_is_32(c) ? 32 : 16, ", CK at rest ",
            c.clock_idle_high ? "high" : "low", ", divider ", divisor(c),
            c.master_clock_out ? " with the master clock" : "");
    }

    // --- The clock ----------------------------------------------------------

    /// Cycles of the core in some of the I2S clock, rounded up.
    static uint32_t cycles_of(uint32_t kernel) {
        return static_cast<uint32_t>((static_cast<uint64_t>(kernel) * Desk::Clock::hz + kernel_hz_ - 1u) / kernel_hz_);
    }
    static constexpr uint32_t divisor(const Config& c) { return 2u * c.div + (c.odd ? 1u : 0u); }
    static constexpr void divisor(Config& c, uint32_t d) {
        c.div = static_cast<uint8_t>(d / 2u);
        c.odd = d % 2u != 0u;
    }
    /// Divided clocks in a period of CK, by the formulas of 20.3.3.
    static constexpr uint32_t ck_divisors(const Config& c) {
        return !c.master_clock_out ? 1u : wch_i2s_v1_channel_is_32(c) ? 4u : 8u;
    }
    /// A half-word on the wire, in cycles of the core.
    static uint32_t slot_cycles(const Config& c) { return cycles_of(16u * ck_divisors(c) * divisor(c)); }

    /// The least divider whose half-word lasts `cycles` or more, CK no faster
    /// than the desk's wires carry. When 511 is too short the master clock is
    /// turned on, which no pad shows. False when that is not enough either.
    static bool pace(Config& c, uint32_t cycles) {
        const uint32_t least = std::max<uint32_t>(4u, (kernel_hz_ + Desk::fastest_ck_hz - 1u) / Desk::fastest_ck_hz);
        for (const bool mck : {false, true}) {
            if (mck || !c.master_clock_out) {
                c.master_clock_out = mck;
                for (uint32_t d = least; d <= 511u; ++d) {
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

    // --- The link -----------------------------------------------------------

    /// The client's pads, CK and WS held by its own pulls where they rest for
    /// as long as nobody drives them: a client is enabled with WS at rest.
    static bool client_wires(const Config& c) {
        const bool ok = P::template claim_pads<client_pins>(c.mode, Desk::speed);
        (void)ClientCk::input(c.clock_idle_high ? Pull::up : Pull::down);
        (void)ClientWs::input(ws_rest(c) ? Pull::up : Pull::down);
        settle();
        return ok;
    }
    /// Both ends out of reset, configured on their wires and enabled, the
    /// client first and, when it sends, with its first half-word in ("The slave
    /// device must be enabled and the I2S data register must be written before
    /// the external master device can start communication", 20.3.5.1).
    static bool link(const Config& c, bool host_sends, bool loaded = false) {
        const Config m = as(c, host_sends ? Mode::host_transmit : Mode::host_receive);
        Config s = as(c, host_sends ? Mode::client_receive : Mode::client_transmit);
        s.master_clock_out = false;
        fresh();
        if (!client_wires(s) || !H::configure(m) || !P::configure(s) ||
            !H::template claim_pads<host_pins>(m.mode, Desk::speed)) {
            return false;
        }
        P::enable();
        if (!host_sends) {
            P::data(word(0));
        }
        if (loaded) {
            H::data(word(0));   // I2SE still clear (WchI2sV1's opening comment)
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
    static void give(Out& o, uint32_t st, uint8_t most) {
        if ((st & Statr::txe) != 0u && o.given < most) {
            o.right |= (st & Statr::chside) != 0u ? 1UL << o.given : 0u;
            S::data(word(o.given));
            ++o.given;
        }
    }
    template <typename S>
    static void take(In& in, uint32_t st) {
        if ((st & Statr::rxne) != 0u && in.n < longest) {
            in.right |= (st & Statr::chside) != 0u ? 1UL << in.n : 0u;
            in.v[in.n] = S::data();
            ++in.n;
        }
    }
    /// Time for `n` half-words and as many of zeros, and three frames more.
    static uint32_t enough(const Config& c, uint8_t n) { return (2u * n + 24u) * slot_cycles(c); }

    /// Whether what came last is half-word `i` of the stream.
    static bool last_is(const Config& c, const In& in, uint8_t i) {
        return in.n != 0u && ((in.v[in.n - 1u] ^ word(i)) & crossing(c, i)) == 0u;
    }
    /// What a receiver heard against what the other end sent. A client that
    /// receives may have missed the host's first frames, `n` half-words being
    /// all that were sent; a host that receives may have read an idle line
    /// first. Whole frames both, two at the most. How many, or -1 and the
    /// half-words printed.
    static int8_t heard(const char* what, const Config& c, const In& in, uint8_t n, bool by_client) {
        for (uint8_t off = 0; off <= 2u * frame(c); off = static_cast<uint8_t>(off + frame(c))) {
            const uint8_t missed = by_client ? off : 0;
            const uint8_t idle = by_client ? 0 : off;
            const uint8_t due = static_cast<uint8_t>(n - missed);
            bool ok = by_client ? in.n == due : in.n >= due + idle;
            for (uint8_t i = 0; ok && i < due; ++i) {
                ok = ((in.v[idle + i] ^ word(missed + i)) & crossing(c, i)) == 0u &&
                     (!stereo(c) || (((in.right >> (idle + i)) & 1u) != 0u) == right(c, i));
            }
            if (ok) {
                return static_cast<int8_t>(off);
            }
        }
        name(what, c);
        say("  not the stream's: ", in.n, " half-words read of ", n, ", ", hex(in.v[0]), " ", hex(in.v[1]), " ",
            hex(in.v[2]), " ", hex(in.v[3]), " ..., the stream is ", hex(word(0)), " ", hex(word(1)), " ", hex(word(2)),
            " ", hex(word(3)), " ..., CHSIDE ", hex(in.right));
        return -1;
    }
    /// CHSIDE when TXE asked for each half-word but the first.
    static bool asked(const char* what, const Config& c, const Out& o) {
        for (uint8_t i = 1; stereo(c) && i < o.given; ++i) {
            if ((((o.right >> i) & 1u) != 0u) != right(c, i)) {
                name(what, c);
                say("  half-word ", i, " is asked for on the wrong channel");
                return false;
            }
        }
        return true;
    }

    // --- a: the registers ---------------------------------------------------

    struct Row {
        Config c;
        uint16_t cfgr;
        uint16_t pr;
        uint16_t ctlr2;
    };
    /// Worked out by hand from the tables of 20.4.2, 20.4.8 and 20.4.9.
    static constexpr std::array<Row, 8> rows{{
        {{.mode = Mode::host_transmit, .div = 21, .dma_transmit = true}, 0x0A00, 0x0015, 0x0002},
        {{.mode = Mode::host_receive, .div = 2, .odd = true, .dma_receive = true}, 0x0B00, 0x0102, 0x0001},
        {{.mode = Mode::client_transmit, .standard = Std::msb_justified}, 0x0810, 0x0002, 0},
        {{.mode = Mode::client_receive, .standard = Std::lsb_justified}, 0x0920, 0x0002, 0},
        {{.mode = Mode::client_receive, .standard = Std::pcm}, 0x0930, 0x0002, 0},
        {{.mode = Mode::client_receive, .standard = Std::pcm, .pcm_long_frame = true}, 0x09B0, 0x0002, 0},
        {{.mode = Mode::host_transmit, .data = Data::bits24, .channel = Channel::bits32, .clock_idle_high = true},
         0x0A0B, 0x0002, 0},
        {{.mode = Mode::host_receive,
          .data = Data::bits32,
          .channel = Channel::bits32,
          .master_clock_out = true,
          .div = 255,
          .odd = true},
         0x0B05, 0x03FF, 0},
    }};
    template <typename S>
    static bool holds(uint32_t cfgr, uint32_t pr, uint32_t ctlr2 = 0) {
        const uint32_t is = S::regs().I2SCFGR;
        const uint32_t p = S::regs().I2SPR;
        const uint32_t c = S::regs().CTLR2;
        if (is != cfgr || p != pr || c != ctlr2) {
            say("I2SCFGR ", hex(is), " for ", hex(cfgr), ", I2SPR ", hex(p), " for ", hex(pr), ", CTLR2 ", hex(c),
                " for ", hex(ctlr2));
            return false;
        }
        return true;
    }
    template <typename S>
    static bool rows_hold() {
        bool ok = true;
        for (const Row& r : rows) {
            const bool taken = S::configure(r.c);
            ok = taken && holds<S>(r.cfgr, r.pr, r.ctlr2) && S::i2s_mode_selected() && !S::enabled() &&
                 S::mode() == r.c.mode && S::standard() == r.c.standard && S::prescaler_div() == r.c.div &&
                 S::prescaler_odd() == r.c.odd && S::master_clock_out() == r.c.master_clock_out && ok;
        }
        S::reset();
        S::dma_requests(true, true);
        ok = holds<S>(0, 0, 0x0003) && ok;
        S::txe_interrupt(true);
        S::rxne_interrupt(true);
        S::error_interrupt(true);
        S::dma_requests(false, true);
        ok = holds<S>(0, 0, 0x00E1) && ok;
        ok = S::configure({.dma_transmit = true}) && holds<S>(0x0A00, 2, 0x00E2) && ok;
        S::txe_interrupt(false);
        ok = holds<S>(0x0A00, 2, 0x0062) && ok;
        S::rxne_interrupt(false);
        ok = holds<S>(0x0A00, 2, 0x0022) && ok;
        S::error_interrupt(false);
        S::dma_requests(false, false);
        ok = holds<S>(0x0A00, 2) && ok;
        S::reset();
        return ok;
    }

    static void registers() {
        auto& bench = Desk::bench;
        quiet();
        const bool host_rows = rows_hold<H>();
        const bool client_rows = rows_hold<P>();
        bench.verdict("eight configurations and CTLR2's verbs write what 20.4.2, 20.4.8 and 20.4.9 code, on both "
                      "instances, and the enables outlive a configuration", host_rows && client_rows);

        bool refused = true;
        for (const uint8_t d : {uint8_t{0}, uint8_t{1}}) {
            for (const Mode mode : {Mode::host_transmit, Mode::host_receive}) {
                refused = refused && !H::configure({.mode = mode, .div = d, .odd = true});
            }
            refused = refused && !H::prescaler(d, true);
        }
        refused = refused && !H::configure({.pcm_long_frame = true}) && !H::configure({.data = Data::bits24}) &&
                  !H::configure({.data = Data::bits32}) &&
                  !H::configure({.mode = Mode::client_receive, .master_clock_out = true}) &&
                  !H::configure({.data = static_cast<Data>(3), .channel = Channel::bits32});
        bench.verdict("a host's divider of 0 or 1, PCM's long frame outside PCM, 24 bits in 16, a client's master clock "
                      "and a code no field has: refused, nothing written", refused && holds<H>(0, 0));

        bool ok = H::configure({.master_clock_out = true, .div = 9}) && H::prescaler(200, true) &&
                  holds<H>(0x0A00, 0x03C8) && H::prescaler(3, false) && holds<H>(0x0A00, 0x0203);
        H::enable();
        ok = !H::prescaler(30, false) && H::enabled() && holds<H>(0x0E00, 0x0203) && ok;
        bench.verdict("prescaler() moves I2SDIV and ODD alone, and is refused under I2SE", ok);
        ok = H::configure({.mode = Mode::client_receive});
        bench.verdict("a configuration takes I2SE down with it", ok && !H::enabled() && holds<H>(0x0900, 0x0002));
        H::enable();
        H::select_spi_mode();
        bench.verdict("select_spi_mode(): I2SE and I2SMOD down, the rest as it was",
                      !H::i2s_mode_selected() && holds<H>(0x0100, 0x0002));

        using Spi = typename H::Block;
        ok = Spi::configure({.nss = WchSpiV1Nss::hardware_output});
        Spi::enable();
        ok = ok && Spi::enabled() && H::configure({.div = 5});
        bench.verdict("from an SPI host that stands enabled: SPE and SSOE go down",
                      ok && !Spi::enabled() && holds<H>(0x0A00, 0x0005));
        quiet();
    }

    // --- b: the wires ---------------------------------------------------------

    template <typename From, typename To>
    static bool joined() {
        bool ok = true;
        for (const bool level : {true, false}) {
            (void)To::input(level ? Pull::down : Pull::up);
            From::output(level);
            settle();
            ok &= To::read() == level;
            From::release();
            settle();
            ok &= To::read() != level;   // and nothing else holds the wire
        }
        To::release();
        return ok;
    }
    static void wires_and_pads() {
        auto& bench = Desk::bench;
        quiet();
        const bool ck = joined<HostCk, ClientCk>();
        const bool ws = joined<HostWs, ClientWs>();
        const bool sd = joined<HostSd, ClientSd>();
        bench.verdict("CK, WS and SD each join the two instances, and nothing else holds them", ck && ws && sd);
        if (!(ck && ws && sd)) {
            say("CK ", ck, ", WS ", ws, ", SD ", sd, ": the letters after this one need all three");
        }

        // A block at rest drives a level of its own; a pad that listens has
        // the other end's.
        bool ok = H::configure({.clock_idle_high = true}) &&
                  H::template claim_pads<host_pins>(Mode::client_receive, Desk::speed);
        for (const bool level : {true, false}) {
            ClientCk::output(level);
            ClientWs::output(!level);
            ClientSd::output(level);
            settle();
            ok &= HostCk::read() == level && HostWs::read() == !level && HostSd::read() == level;
        }
        bench.verdict("a receiving client's three pads listen", ok);
        ClientSd::release();
        ok = H::configure({.mode = Mode::client_transmit}) &&
             H::template claim_pads<host_pins>(Mode::client_transmit, Desk::speed);
        for (const bool level : {true, false}) {
            ClientCk::output(level);
            ClientWs::output(!level);
            settle();
            ok &= HostCk::read() == level && HostWs::read() == !level;
        }
        bench.verdict("a sending client's CK and WS listen", ok);

        ok = H::configure({}) && H::template claim_pads<host_pins>(Mode::host_transmit, Desk::speed);
        H::template release_pads<host_pins>();
        for (const bool level : {true, false}) {
            (void)ClientCk::input(level ? Pull::up : Pull::down);
            (void)ClientWs::input(level ? Pull::up : Pull::down);
            (void)ClientSd::input(level ? Pull::up : Pull::down);
            settle();
            ok &= HostCk::read() == level && HostWs::read() == level && HostSd::read() == level;
        }
        bench.verdict("release_pads() lets a host's three go: each wire follows a pull", ok);
        quiet();
    }

    // --- c, d: the samples ----------------------------------------------------

    static constexpr uint8_t count = 16;

    static bool from_host(const char* what, const Config& c, bool loaded, uint8_t& missed) {
        Out o{.given = static_cast<uint8_t>(loaded ? 1 : 0)};
        In in;
        uint32_t errors = 0;
        bool ok = false;
        bool stopped = false;
        {
            typename C::Guard guard;
            ok = link(c, true, loaded);
            (void)wait(
                [&] {
                    const uint32_t t = H::status();
                    give<H>(o, t, count);
                    const uint32_t r = P::status();
                    take<P>(in, r);
                    errors |= (t | r) & Flag::i2s_errors;
                    return o.given == count && last_is(c, in, count - 2u);
                },
                enough(c, count));
            stopped = H::disable() && !H::enabled();
            const uint32_t r = P::status();
            take<P>(in, r);
            errors |= r & Flag::i2s_errors;
            (void)P::disable();
        }
        if (!stopped || errors != 0u) {
            name(what, c);
            say("  shut down ", stopped, ", error flags ", hex(static_cast<uint16_t>(errors)));
        }
        const int8_t off = heard(what, c, in, count, true);
        missed = std::max<uint8_t>(missed, off > 0 ? static_cast<uint8_t>(off) : uint8_t{0});
        return ok && stopped && errors == 0u && off >= 0 && asked(what, c, o);
    }
    static bool from_client(const char* what, const Config& c) {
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
                    give<P>(o, t, until + 2u);
                    const uint32_t r = H::status();
                    take<H>(in, r);
                    errors |= (t | r) & Flag::i2s_errors;
                    return last_is(c, in, count - 1u) || in.n >= until;
                },
                enough(c, until));
            (void)H::disable();
            pause(2u * slot_cycles(c));
            fresh();
        }
        if (errors != 0u) {
            name(what, c);
            say("  error flags ", hex(static_cast<uint16_t>(errors)));
        }
        return ok && errors == 0u && heard(what, c, in, count, false) >= 0 && asked(what, c, o);
    }

    static void samples_out() { samples(true); }
    static void samples_in() { samples(false); }
    static void samples(bool host_sends) {
        auto& bench = Desk::bench;
        quiet();
        const uint32_t need = polled_pace();
        Config slowest{};
        if (!pace(slowest, need)) {
            bench.skip("this core cannot serve two ends in the longest half-word the divider makes");
            return;
        }
        for (const Standard& s : standards) {
            bool ok = true;
            uint8_t missed = 0;
            for (const Length& l : lengths) {
                for (const bool idle_high : {false, true}) {
                    Config c = config(s, l, idle_high);
                    (void)pace(c, need);
                    ok = (host_sends ? from_host(s.name, c, idle_high, missed) : from_client(s.name, c)) && ok;
                }
            }
            if (host_sends) {
                bench.verdict(s.name, ": exact in every length and either CKPOL, the first sample written before or "
                                      "after I2SE, the last whole after disable()", ok);
                say("the client missed ", missed, " half-words at the most before its first");
            } else {
                bench.verdict(s.name, ": exact in every length and either CKPOL", ok);
            }
        }
        quiet();
    }

    // --- e: the rate ----------------------------------------------------------

    static uint32_t next_half_word() {
        (void)came<H>(Statr::rxne);
        const uint32_t t = Desk::cycles();
        (void)H::data();
        return t;
    }
    static uint32_t timed(uint32_t channels) {
        typename C::Guard guard;
        H::enable();
        const uint32_t t0 = next_half_word();
        for (uint32_t i = 1; i < channels; ++i) {
            (void)came<H>(Statr::rxne);
            (void)H::data();
        }
        return next_half_word() - t0;
    }

    /// A host that receives, alone on its clock, timed between two half-words.
    /// Each of the two instants is late by less than a turn of the polling
    /// loop, and the frames are enough to tell a divider from the next.
    static void rates() {
        auto& bench = Desk::bench;
        quiet();
        const uint32_t look = turn();
        const uint32_t frames = 8u + look / 4u;
        say("a turn of the polling loop costs ", look, " cycles, the I2S clock is ", kernel_hz_, " Hz, ", frames,
            " frames a run");
        struct Case {
            const char* name;
            Std standard;
            Channel channel;
            bool mck;
            uint32_t factor;   ///< I2S clocks a frame for a divider of one, by 20.3.3; 0 for the ones it leaves out
        };
        static constexpr Case cases[] = {
            {"16-bit channels, period 32 x the divider", Std::philips, Channel::bits16, false, 32},
            {"32-bit channels, period 64 x", Std::philips, Channel::bits32, false, 64},
            {"the master clock, 16-bit channels, period 256 x", Std::msb_justified, Channel::bits16, true, 256},
            {"the master clock, 32-bit channels, period 256 x", Std::lsb_justified, Channel::bits32, true, 256},
            {"PCM of 16 bits", Std::pcm, Channel::bits16, false, 0},
            {"PCM of 32 bits", Std::pcm, Channel::bits32, false, 0},
        };
        bool formula = true;
        for (const Case& k : cases) {
            Config c{.mode = Mode::host_receive, .standard = k.standard, .channel = k.channel, .master_clock_out = k.mck};
            if (!pace(c, 16u * look) || c.master_clock_out != k.mck || divisor(c) > 509u) {
                bench.skip("this core cannot read one half-word after another at the slowest rate of this shape");
                continue;
            }
            const uint32_t even = (divisor(c) + 1u) / 2u * 2u;
            for (const uint32_t d : {even, even + 1u}) {
                divisor(c, d);
                fresh();
                (void)H::template claim_pads<host_pins>(c.mode, Desk::speed);
                (void)H::configure(c);
                const uint32_t took = timed(frames * (stereo(c) ? 2u : 1u));
                (void)H::disable();
                if (k.factor == 0u) {
                    const uint32_t unit = cycles_of(frames * d);
                    say(k.name, ": a frame lasts ", (took + unit / 2u) / unit, " x the divider");
                    continue;
                }
                const int32_t due = static_cast<int32_t>(cycles_of(frames * k.factor * d));
                const int32_t resolution = static_cast<int32_t>(2u * look + 1u);   // two instants, and the rounding
                bench.within(k.name, static_cast<int32_t>(took), due - resolution, due + resolution,
                             d % 2u == 0u ? "cycles, the divider even" : "cycles, the divider odd");
                formula = formula && wch_i2s_v1_fs_hz(kernel_hz_, c) == kernel_hz_ / (k.factor * d);
            }
        }
        bench.verdict("wch_i2s_v1_fs_hz() answers the same periods", formula);
        quiet();
    }

    // --- f, g: the client, clocked by hand --------------------------------------

    /// One bit: CK falls, WS and SD move, CK rises. What SD held at the rise.
    static bool bit(bool ws, bool sd = false) {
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
    /// The bits of a Philips channel from `from` on, WS turning for the next
    /// channel under the last.
    static uint16_t channel(bool right, uint16_t v = 0, uint8_t from = 0) {
        uint16_t in = 0;
        for (uint8_t b = from; b < 16u; ++b) {
            const bool sd = bit(b == 15u ? !right : right, ((v >> (15u - b)) & 1u) != 0u);
            in = static_cast<uint16_t>(in << 1 | (sd ? 1u : 0u));
        }
        return in;
    }
    /// The bit in which WS falls before a left channel.
    static void announce() {
        (void)bit(true);
        (void)bit(false);
    }
    static void hand(Mode mode) {
        quiet();
        hand_sends_ = mode == Mode::client_receive;
        HostCk::output(false);
        HostWs::output(true);
        if (hand_sends_) {
            HostSd::output(false);
        } else {
            (void)HostSd::input(Pull::down);
        }
        (void)client_wires({.mode = mode});
        (void)P::configure({.mode = mode});
    }
    /// Switched off and on with WS at rest (20.3.6.4).
    static void again() {
        (void)P::disable();
        (void)bit(true);
        P::enable();
    }

    /// The vector is asked for one enable, drops it and keeps what it saw.
    template <typename S>
    static void watch(uint32_t enable) {
        watched_ = enable;
        entries_ = 0;
        seen_ = 0;
        catching_ = true;
        Interrupts::clear_pending(S::irq);   // an entry a disabled line still keeps
        Interrupts::enable(S::irq);
        raise<S>(true);
        settle();
    }
    template <typename S>
    static void raise(bool on) {
        S::txe_interrupt(on && watched_ == Ctlr2::txeie);
        S::rxne_interrupt(on && watched_ == Ctlr2::rxneie);
        S::error_interrupt(on && watched_ == Ctlr2::errie);
    }
    /// The vector came, for `flag` alone.
    static bool up(uint32_t flag) {
        settle();
        return entries_ == 1u && seen_ == flag;
    }
    static bool calm() {
        settle();
        return entries_ == 0u;
    }
    /// With the enable up once more the line stays down.
    template <typename S>
    static bool down() {
        entries_ = 0;
        raise<S>(true);
        return calm();
    }

    static void sending() {
        auto& bench = Desk::bench;
        hand(Mode::client_transmit);
        const bool before = P::tx_empty();
        P::enable();
        watch<P>(Ctlr2::txeie);
        const bool raised = up(Flag::txe);
        P::data(word(0));
        const bool fell = !P::tx_empty() && down<P>();
        say("TXE with I2SE clear reads ", before ? "one" : "zero");
        bench.verdict("TXE under TXEIE: up with an empty buffer, down with a half-word in it", raised && fell);
        announce();
        bool sd = bit(false);
        const bool asks_right = up(Flag::txe) && P::tx_empty() && P::right_channel();
        P::data(word(1));
        uint16_t left = static_cast<uint16_t>((sd ? 0x8000u : 0u) | channel(false, 0, 1));
        uint16_t right = channel(true);
        bench.verdict("...and up again when the left half-word has begun, CHSIDE asking for the right one", asks_right);
        bench.verdict("...both read bit by bit off SD", left == word(0) && right == word(1));

        hand(Mode::client_transmit);
        P::enable();
        watch<P>(Ctlr2::errie);
        (void)bit(true);
        const bool early = !calm();
        (void)bit(false);
        (void)bit(false);
        bench.verdict("UDR under ERRIE: nothing written at the first data clock", !early && up(Flag::underrun));
        bench.verdict("...cleared by the read of STATR that showed it, and the line with it",
                      !P::underrun() && down<P>());
        P::error_interrupt(false);
        again();
        announce();
        (void)bit(false);
        const bool twice = P::underrun();
        again();
        announce();
        (void)bit(false);
        P::clear_underrun();
        bench.verdict("clear_underrun() clears it", twice && !P::underrun());

        again();
        P::data(word(2));
        announce();
        sd = bit(false);
        const bool second = P::tx_empty();
        P::data(word(3));
        left = static_cast<uint16_t>((sd ? 0x8000u : 0u) | channel(false, 0, 1));
        right = channel(true);
        bench.verdict("...and the client switched off and on sends exact again, from the left channel",
                      second && left == word(2) && right == word(3));
        quiet();
    }

    /// One frame by hand, each half-word read as it comes.
    static bool frame_heard(uint32_t from) {
        (void)channel(false, word(from));
        const bool left = P::rx_ready() && !P::right_channel() && P::data() == word(from);
        (void)channel(true, word(from + 1u));
        return left && P::rx_ready() && P::right_channel() && P::data() == word(from + 1u);
    }

    static void listening() {
        auto& bench = Desk::bench;
        hand(Mode::client_receive);
        P::enable();
        watch<P>(Ctlr2::rxneie);
        announce();
        const bool early = !calm();
        (void)channel(false, word(0));
        const bool raised = up(Flag::rxne) && !P::right_channel();
        const bool left = P::data() == word(0);
        const bool fell = down<P>();
        (void)channel(true, word(1));
        const bool right = up(Flag::rxne) && P::right_channel() && P::data() == word(1);
        bench.verdict("RXNE under RXNEIE: a half-word complete, down when DATAR is read, CHSIDE its channel",
                      !early && raised && left && fell && right);
        (void)bit(false);
        (void)bit(false);
        bench.verdict("...and disable() inside a half-word waits for no end of it", P::disable() && !P::enabled());

        hand(Mode::client_receive);
        P::enable();
        watch<P>(Ctlr2::errie);
        announce();
        (void)channel(false, word(0));
        const bool soon = !calm();
        (void)channel(true, word(1));
        bench.verdict("OVR under ERRIE: a half-word complete with the one before it unread",
                      !soon && up(Flag::overrun));
        const bool stands = P::overrun();
        const bool kept = P::data() == word(0);
        (void)channel(false, word(2));
        say("a half-word that comes with the buffer read and OVR still up is ",
            P::rx_ready() && P::data() == word(2) ? "taken" : "lost");
        P::clear_overrun();
        bench.verdict("...the first is kept, and clear_overrun() clears the flag",
                      stands && kept && !P::overrun() && down<P>());
        P::error_interrupt(false);
        again();
        announce();
        bench.verdict("...and the client switched off and on hears exact again, from the left channel", frame_heard(3));

        hand(Mode::client_receive);
        announce();
        for (uint8_t b = 0; b < 5u; ++b) {
            (void)bit(false, ((word(0) >> (15u - b)) & 1u) != 0u);
        }
        P::enable();
        (void)channel(false, word(0), 5);
        (void)channel(true, word(1));
        const bool at_once = P::rx_ready();
        (void)P::data();
        const bool in_step = frame_heard(2);
        say("a client enabled inside a channel ", at_once ? "starts at once" : "waits",
            in_step ? ", and is in step with the next frame" : ", and is out of step with the next frame");
        again();
        P::clear_overrun();
        announce();
        bench.verdict("...switched off, and on again with WS at rest: in step, from the left channel", frame_heard(4));
        quiet();
    }

    // --- h: a host that listens -------------------------------------------------

    /// Half-words a host still takes after I2SE falls by 20.3.4.3's recipe for
    /// `c`, the last one wanted being the fourth.
    static bool stops(const char* what, Config c) {
        c.mode = Mode::host_receive;
        c.div = 0;
        (void)pace(c, polled_pace());
        const WchI2sV1ReceiveStop stop = wch_i2s_v1_receive_stop(c);
        const uint32_t period = slot_cycles(c) / 16u;
        fresh();
        (void)H::template claim_pads<host_pins>(c.mode, Desk::speed);
        (void)H::configure(c);
        uint8_t n = 0;
        {
            typename C::Guard guard;
            H::enable();
            const uint8_t before = stop.after_last ? 4 : 3;
            while (n < before && came<H>(Statr::rxne)) {
                (void)H::data();
                ++n;
            }
            pause(stop.clock_periods * period);
            (void)H::disable();
            const uint32_t t0 = Desk::cycles();
            while (Desk::cycles() - t0 < 6u * slot_cycles(c)) {
                if (H::rx_ready()) {
                    (void)H::data();
                    ++n;
                }
            }
        }
        if (n != 4u) {
            name(what, c);
            say("  ", n, " half-words came for the four asked");
        }
        return n == 4u && !H::enabled();
    }

    static void host_stops() {
        auto& bench = Desk::bench;
        quiet();
        Config c{.mode = Mode::host_receive};
        if (!pace(c, polled_pace())) {
            bench.skip("this core cannot follow the slowest half-word the divider makes");
            return;
        }
        (void)H::template claim_pads<host_pins>(c.mode, Desk::speed);
        (void)H::configure(c);
        watch<H>(Ctlr2::errie);
        H::enable();
        const bool raised = wait([] { return entries_ != 0u; }, 8u * slot_cycles(c));
        const bool named = seen_ == Flag::overrun;
        const bool never_busy = !H::busy();
        (void)H::disable();
        pause(2u * slot_cycles(c));
        H::clear_overrun();
        bench.verdict("OVR under ERRIE at a host that receives, whose BSY stays low, and cleared after its stop",
                      raised && named && never_busy && !H::overrun() && down<H>());
        catching_ = false;
        H::error_interrupt(false);

        bool ok = true;
        for (const Standard& s : standards) {
            for (const Length& l : lengths) {
                ok = stops(s.name, config(s, l, false)) && ok;
            }
        }
        bench.verdict("stopped by wch_i2s_v1_receive_stop(): the half-words asked for and no more, every format", ok);
        quiet();
    }

    // --- i: the vectors -----------------------------------------------------------

    template <typename S>
    [[gnu::always_inline]] static void service() {
        if (catching_) {
            seen_ = S::isr();
            entries_ = static_cast<uint8_t>(entries_ + 1u);
            raise<S>(false);
            return;
        }
        if (!served_.live) {
            return;
        }
        const uint32_t f = S::isr();
        if ((f & Flag::txe) != 0u) {
            const uint8_t i = served_.given;
            if (i < served_.most) {
                S::data(word(i));
                served_.given = static_cast<uint8_t>(i + 1u);
            } else {
                S::txe_interrupt(false);
            }
        }
        if ((f & Flag::rxne) != 0u) {
            const uint8_t i = served_.n;
            if (i < longest) {
                served_.in.right |= S::right_channel() ? 1UL << i : 0u;
                served_.in.v[i] = S::data();
                served_.n = static_cast<uint8_t>(i + 1u);
            } else {
                S::rxne_interrupt(false);
            }
        }
    }

    static bool by_vectors(const char* what, const Config& c, bool host_sends) {
        fresh();
        served_ = {};
        const uint8_t until = static_cast<uint8_t>(count + 2u * frame(c));
        served_.most = host_sends ? count : static_cast<uint8_t>(until + 2u);
        const Config m = as(c, host_sends ? Mode::host_transmit : Mode::host_receive);
        Config s = as(c, host_sends ? Mode::client_receive : Mode::client_transmit);
        s.master_clock_out = false;
        if (!client_wires(s) || !H::configure(m) || !P::configure(s) ||
            !H::template claim_pads<host_pins>(m.mode, Desk::speed)) {
            return false;
        }
        served_.live = true;
        Interrupts::clear_pending(H::irq);   // before an enable rises: the entry it asks for is wanted
        Interrupts::clear_pending(P::irq);
        P::enable();
        H::txe_interrupt(host_sends);
        H::rxne_interrupt(!host_sends);
        P::txe_interrupt(!host_sends);
        P::rxne_interrupt(host_sends);
        Interrupts::enable(H::irq);
        Interrupts::enable(P::irq);
        (void)wait([host_sends] { return host_sends || served_.given != 0u; }, slot_cycles(c));
        H::enable();
        (void)wait([&] { return served_.n >= (host_sends ? count : until); }, enough(c, until));
        const bool stopped = !host_sends || H::disable();
        Interrupts::disable(H::irq);
        Interrupts::disable(P::irq);
        served_.live = false;
        In in = served_.in;
        in.n = served_.n;
        (void)H::disable();
        pause(2u * slot_cycles(c));
        fresh();
        return heard(what, c, in, count, host_sends) >= 0 && stopped;
    }
    /// The pace of the letter: an entry, a word and the return are some forty
    /// turns of the polling loop at the most, for each of the two ends.
    static void on_the_vectors() {
        auto& bench = Desk::bench;
        quiet();
        const uint32_t need = 80u * turn();
        for (const auto& [standard, length] : {std::pair{0, 0}, std::pair{2, 2}, std::pair{3, 3}}) {
            Config c = config(standards[static_cast<uint8_t>(standard)], lengths[static_cast<uint8_t>(length)], false);
            if (!pace(c, need)) {
                bench.skip("this core cannot serve two handlers in the longest half-word the divider makes");
                break;
            }
            const char* const what = standards[static_cast<uint8_t>(standard)].name;
            const bool out = by_vectors(what, c, true);
            const bool in = by_vectors(what, c, false);
            bench.verdict(what, ": sixteen half-words each way, exact", out && in);
        }
        quiet();
    }

    // --- j: the engines -------------------------------------------------------------

    /// The channels first, then the requests, then I2SE: a request that rises
    /// while its channel is off may be kept (docs/wch/spi_v1.md).
    static bool by_engines(const char* what, const Config& c, bool host_sends) {
        const uint8_t until = static_cast<uint8_t>(count + 2u * frame(c));
        const uint8_t out_n = host_sends ? count : static_cast<uint8_t>(until + 2u);
        for (uint8_t i = 0; i < longest; ++i) {
            dma_out_[i] = word(i);
        }
        dma_in_.fill(0);
        fresh();
        const Config m = as(c, host_sends ? Mode::host_transmit : Mode::host_receive);
        const Config s = as(c, host_sends ? Mode::client_receive : Mode::client_transmit);
        if (!client_wires(s) || !H::configure(m) || !P::configure(s) ||
            !H::template claim_pads<host_pins>(m.mode, Desk::speed)) {
            return false;
        }
        engine_failed_ = false;
        engine_live_ = true;
        C::template arm_engine<typename Desk::HostRx>(H::data_address(), 0, C::dma_level_loses, C::dma_irq_error);
        C::template arm_engine<typename Desk::HostTx>(H::data_address(), 0, C::dma_level_waits, C::dma_irq_error);
        C::template arm_engine<typename Desk::ClientRx>(P::data_address(), 0, C::dma_level_loses, C::dma_irq_error);
        C::template arm_engine<typename Desk::ClientTx>(P::data_address(), 0, C::dma_level_waits, C::dma_irq_error);
        const std::span<uint16_t> in(dma_in_.data(), until);
        const std::span<const uint16_t> out(dma_out_.data(), out_n);
        bool ok = host_sends ? Desk::ClientRx::start(in) && Desk::HostTx::start(out)
                             : Desk::HostRx::start(in) && Desk::ClientTx::start(out);
        P::dma_requests(!host_sends, host_sends);
        P::enable();
        settle();   // a client that sends has its first half-word in
        H::dma_requests(host_sends, !host_sends);
        H::enable();
        const auto landed = [&]() -> uint8_t {
            for (uint8_t i = until; i != 0u; --i) {
                if (Tools::peek(dma_in_[i - 1u]) != 0u) {
                    return i;
                }
            }
            return 0;
        };
        In got;
        (void)wait(
            [&] {
                got.n = landed();
                for (uint8_t i = 0; i < got.n; ++i) {
                    got.v[i] = Tools::peek(dma_in_[i]);
                }
                return host_sends ? last_is(c, got, count - 1u) : got.n >= until;
            },
            enough(c, until) + 64u * turn() * until);
        ok = !engine_failed_ && ok;
        ok = (!host_sends || H::disable()) && ok;
        (void)H::disable();
        pause(2u * slot_cycles(c));
        fresh();
        Desk::HostRx::stop();
        Desk::HostTx::stop();
        Desk::ClientRx::stop();
        Desk::ClientTx::stop();
        engine_live_ = false;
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
            for (const uint8_t k : {uint8_t{0}, uint8_t{1}, uint8_t{4}}) {
                const Standard& s = standards[k];
                bool ok = true;
                for (const Length& l : {lengths[0], lengths[3]}) {
                    Config c = config(s, l, false);
                    (void)pace(c, 0);
                    ok = by_engines(s.name, c, true) && ok;
                    ok = by_engines(s.name, c, false) && ok;
                }
                bench.verdict(s.name, ": sixteen half-words of 16 and of 32 bits at the fastest rate, exact both ways", ok);
            }
            quiet();
        }
    }

    // --- The state ------------------------------------------------------------------

    struct Served {
        volatile bool live = false;
        volatile uint8_t given = 0;
        volatile uint8_t n = 0;
        uint8_t most = 0;
        In in{};
    };
    static inline Served served_{};
    static inline volatile bool catching_ = false;
    static inline volatile uint8_t entries_ = 0;
    static inline volatile uint32_t seen_ = 0;
    static inline uint32_t watched_ = 0;
    static inline volatile bool engine_live_ = false;
    static inline volatile bool engine_failed_ = false;
    static inline std::array<uint16_t, longest> dma_out_{}, dma_in_{};
    static inline bool hand_sends_ = true;
    static inline uint32_t kernel_hz_ = 1;
};

} // namespace brio
