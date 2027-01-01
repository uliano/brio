/*
 * spi_v1_suite.hpp
 *
 * The suite of the SPI of WCH's CH32 parts (brio/wch/spi_v1.hpp), written
 * once: test_wch_spi_v1/ runs it on the model, and the app test_wch_spi_v1 of
 * a family's project on a chip. Its I2S has a file of its own
 * (i2s_v1_suite.hpp).
 *
 * ONE INSTANCE, ONE WIRE. Most of these parts have a single SPI, so nothing
 * here asks for a second one: MOSI is wired to MISO, on the same board, and
 * the far end is the core.
 *   - As a HOST the block hears itself over the wire, and the core reads the
 *     pads of SCK and MOSI at the slowest rate, HCLK/256, where half a bit is
 *     128 cycles of the bus: what is on the wire is judged there, bit by bit,
 *     and what the block received is judged against what it sent. Where a
 *     host must hear something else, MOSI's pad is let go and MISO's own pull
 *     holds the wire at one level.
 *   - As a CLIENT the block is clocked by a HAND: a timer's interrupt that
 *     moves the pads of the select, SCK and MOSI half a bit at each entry, by
 *     turning the pull of each - an input to the block and an input to the
 *     port, so nothing but a pull drives it. The client's answers come back
 *     to it over the same wire, and the hand reads them too.
 *
 * WHAT THE DESK PROVIDES:
 *     Chip            the driver's table
 *     Clock, clock, cycles(), idle(), bench, Console, serve/begin: a desk's
 *     spi, pins       the instance, and its pads: MOSI and MISO wired together,
 *                     SCK and NSS wired to nothing
 *     cs, dc          two free pads, wired to nothing
 *     Tx, Rx          the DMA engines of half-words of that instance, or
 *                     Chip::NoEngine twice
 *     Pull, speed     the port's word for a pull (up, down), and the slew
 *                     class of the outputs
 *     exact_from      the fastest rate the wire and those pads are to carry
 *     hand_cycles     the core cycles between two entries of the timer whose
 *                     vector calls hand()
 *     line_us         the time the console takes to send a line of the letters'
 *     loop_cycles     the shortest frame, in core cycles, that the transmit
 *                     loop keeps the shifter fed at; and beat_cycles, the same
 *                     of the DMA
 *     reserved()      an address a DMA beat raises its error at
 *     across()        an address on a 64 KB line with 64 bytes on both its
 *                     sides, on a chip whose DMA does not cross one
 *
 * THE VECTORS call spi_isr(), dma_isr() (one or two channels' alike) and
 * hand().
 *
 * EVERY WAIT is counted in frames of the rate in force, and every verdict on
 * a time states where its bound comes from. What the silicon has not been
 * asked yet, or answers differently from die to die, is printed and judged by
 * nothing.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <algorithm>
#include <array>
#include <optional>
#include <span>

#include "../st/suite_tools.hpp"
#include "kernel/borrowed.hpp"
#include "util/print.hpp"
#include "wch/spi_v1.hpp"

namespace brio {

template <typename Desk>
class WchSpiV1Suite : SuiteTools<Desk> {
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
    using Rate = WchSpiV1Clock;
    using Size = WchSpiV1DataSize;
    using Nss = WchSpiV1Nss;
    using Direction = WchSpiV1Direction;
    using Config = WchSpiV1Config;
    using Pull = typename Desk::Pull;

    static constexpr uint8_t n = Desk::spi;
    static constexpr auto pins = Desk::pins;
    static constexpr auto padless = [] {
        auto p = pins;
        p.nss = {};
        return p;
    }();
    using S = WchSpiV1<C, n>;
    using Host = WchSpiV1Host<C, n, pins>;
    using DmaHost = WchSpiV1Host<C, n, pins, typename Desk::Tx, typename Desk::Rx>;
    using Client = WchSpiV1Client<C, n, pins>;
    using Padless = WchSpiV1Client<C, n, padless>;
    static constexpr bool engines = Desk::Tx::present;

    using Sck = typename C::template Pad<pins.sck>;
    using Mosi = typename C::template Pad<pins.mosi>;
    using Miso = typename C::template Pad<pins.miso>;
    using Select = typename C::template Pad<pins.nss>;
    using Cs = typename C::template Pad<Desk::cs>;
    using Dc = typename C::template Pad<Desk::dc>;
    using Line = StLine<typename C::Chip, S::irq>;

public:
    WchSpiV1Suite() = delete;

    static void letters() {
        auto& b = Desk::bench;
        b.letter('a', "the registers against their description, no wire", registers);
        b.letter('b', "the verbs: what each writes, and what is refused", verbs);
        b.letter('c', "a host's frame on the wire: four modes, two orders, two widths", frames);
        b.letter('d', "the flags of a host, the overrun, disable()", flags);
        b.letter('e', "a host on one wire, and one that only receives", one_way);
        b.letter('f', "the checksum, right and wrong", checksum);
        b.letter('g', "the mode fault, by both its causes, and the select SSOE drives", fault);
        b.letter('h', "requests in the loop: every shape, its lines, its frames", polled);
        b.letter('i', "a request refused, set up, stalled", odd_requests);
        b.letter('j', "requests on the engines", on_engines);
        b.letter('k', "the engines in trouble: an address, a mode fault, a recovery", trouble);
        b.letter('l', "the host between requests: the ceiling, a clock change, a release", life);
        b.letter('m', "a client clocked by hand: it listens in every mode", listening);
        b.letter('n', "a client's answers, frame by frame", answering);
        b.letter('o', "a run cut short, one never selected, one with no select pad", run_ends);
        b.letter('p', "a client in its interrupt, and its overrun", client_vector);
        b.letter('q', "enables moved while the vector drops its own", enables);
        b.letter('r', "the rates, timed", rates);
        if constexpr (C::has_open_drain) {
            b.letter('s', "outputs that are open drain", open_drain);
        }
    }

    [[gnu::always_inline]] static void spi_isr() {
        if (ear_.live) {
            listen();
        } else if (dropping_) {
            S::rxne_interrupt(false);
            dropping_ = false;
        } else if (catching_) {
            caught_ = static_cast<uint8_t>(S::isr());
            entries_ = static_cast<uint8_t>(entries_ + 1u);
            S::error_interrupt(false);
        } else if constexpr (engines) {
            if (DmaHost::error_isr()) {
                ends_ = static_cast<uint8_t>(ends_ + 1u);
            }
        }
    }
    [[gnu::always_inline]] static void dma_isr() {
        if constexpr (engines) {
            if (DmaHost::dma_isr()) {
                ends_ = static_cast<uint8_t>(ends_ + 1u);
            }
        }
    }

    /// The timer's entry: half a bit of the hand's, or a look at the lines a
    /// request holds.
    static void hand() {
        if (hand_.live) {
            half_bit();
        } else if (looking_) {
            look();
        }
    }

private:
    // --- Words, waits and pads ----------------------------------------------

    static constexpr std::array<SpiMode, 4> modes{SpiMode::mode0, SpiMode::mode1, SpiMode::mode2, SpiMode::mode3};
    static constexpr std::array<Size, 2> sizes{Size::bits8, Size::bits16};

    static uint16_t word(uint32_t i, Size d) {
        return static_cast<uint16_t>(Tools::word(i) & wch_spi_v1_frame_mask(d));
    }
    static uint8_t width(Size d) { return wch_spi_v1_data_bits(d); }

    /// Core cycles of one cycle of the instance's bus, and of one frame.
    static uint32_t bus() { return Desk::Clock::hz / S::bus_hz(Desk::clock); }
    static uint32_t frame_cycles(Size d, Rate c) { return width(d) * wch_spi_v1_division(c) * bus(); }

    static bool came(uint32_t flag, bool up = true) {
        for (uint32_t looks = S::frame_spins; looks != 0u; --looks) {
            if (((S::status() & flag) != 0u) == up) {
                return true;
            }
        }
        return false;
    }

    /// The pad as an input held at a level by its own pull.
    template <typename Pin>
    static void hold(bool level) {
        (void)Pin::input(level ? Pull::up : Pull::down);
    }

    /// The block as the RCC's reset leaves it, its gate open, its pads let go,
    /// nothing of the letter before it standing.
    static void quiet() {
        hand_.live = false;
        ear_.live = false;
        looking_ = false;
        dropping_ = false;
        catching_ = false;
        ends_ = 0;
        S::bus_clock(true);
        S::reset();
        (void)S::remap(pins.remap);
        Sck::release();
        Mosi::release();
        Miso::release();
        Select::release();
        Cs::output(true);
        Dc::output(true);
    }

    /// A host of the resource's own, on the wire.
    static bool host(const Config& c) {
        if (!S::configure(c)) {
            return false;
        }
        C::template drive<pins.sck>(Desk::speed);
        C::template drive<pins.mosi>(Desk::speed);
        hold<Miso>(true);
        S::enable();
        settle();
        return true;
    }

    /// The wire let go by MOSI and held by MISO's pull.
    static void wire_held(bool level) {
        Mosi::release();
        hold<Miso>(level);
        settle();
    }

    static std::optional<uint16_t> received(Size d) {
        if (!came(Statr::rxne)) {
            return {};
        }
        return S::data(d);
    }

    /// One frame round the wire.
    static bool round(uint16_t frame, Size d) {
        S::data(frame);
        return received(d) == frame;
    }

    /// The bitwise checksum over one frame, 16.2.5.
    static uint16_t crc_step(uint16_t crc, uint16_t frame, Size d, uint16_t poly) {
        const uint16_t top = d == Size::bits16 ? 0x8000u : 0x80u;
        crc = static_cast<uint16_t>(crc ^ frame);
        for (uint8_t k = 0; k < width(d); ++k) {
            const bool out = (crc & top) != 0u;
            crc = static_cast<uint16_t>((static_cast<uint32_t>(crc) << 1) & wch_spi_v1_frame_mask(d));
            if (out) {
                crc = static_cast<uint16_t>(crc ^ (poly & wch_spi_v1_frame_mask(d)));
            }
        }
        return crc;
    }

    // --- a, b: the registers and the verbs ----------------------------------

    static void registers() {
        auto& bench = Desk::bench;
        quiet();
        auto* const block = reinterpret_cast<typename C::Word*>(&S::regs());
        const auto audio = [](const Register& r) {
            return r.offset == Regs::I2scfgr::reg.offset || r.offset == Regs::I2spr::reg.offset;
        };
        bool resets = true;
        bool holds = true;
        for (const Register& r : Regs::registers) {
            const uint32_t at = r.offset / 4u;
            if (r.offset == Regs::Datar::reg.offset) {
                continue;
            }
            const uint32_t v = block[at];
            if (audio(r) && !C::template has_i2s<n>()) {
                say(r.name, " reads ", hex(static_cast<uint16_t>(v)), ", an instance with no I2S");
                continue;
            }
            if (v != r.reset) {
                say(r.name, " after reset ", hex(static_cast<uint16_t>(v)));
                resets = false;
            }
            // Left down: SPE and I2SE, which start the block; CRCNEXT, which
            // asks for a frame; the DMA requests, which a channel that is off
            // would keep for its next block; HSCR, which some parts cannot
            // read back.
            uint32_t bits = r.bits(Access::rw);
            bits &= r.offset == Ctlr1::reg.offset   ? ~(Ctlr1::spe | Ctlr1::crcnext)
                    : r.offset == Ctlr2::reg.offset ? ~(Ctlr2::txdmaen | Ctlr2::rxdmaen |
                                                        (C::has_open_drain ? 0u : Ctlr2::oden.mask))
                    : audio(r)                      ? ~Regs::I2scfgr::i2se.mask
                    : r.offset == Regs::Hscr::reg.offset ? 0u
                                                         : ~0u;
            if (bits == 0u) {
                continue;
            }
            block[at] = bits;
            const uint32_t up = block[at];
            block[at] = 0;
            const uint32_t down = block[at];
            block[at] = r.reset;
            if (up != bits || down != 0u) {
                say(r.name, " holds ", hex(static_cast<uint16_t>(up)), " of ", hex(static_cast<uint16_t>(bits)));
                holds = false;
            }
        }
        S::high_speed_read_raw(true);
        say("HSCR with HSRXEN written reads ", hex(S::hscr_register()));
        S::reset();
        bench.verdict("every register reads its reset value after the RCC's reset", resets);
        bench.verdict("every writable bit holds a one and a zero", holds);
        bench.verdict("the copy of HSCR falls with the reset", !S::high_speed_read());
        S::bus_clock(false);
        bench.verdict("the clock gate reads as it was left", !S::bus_clock());
        S::bus_clock(true);
    }

    static bool writes(const Config& c, uint32_t ctlr1, uint32_t ctlr2) {
        const bool took = S::configure(c);
        const uint32_t one = S::regs().CTLR1;
        const uint32_t two = S::regs().CTLR2;
        if (!took || one != ctlr1 || two != ctlr2) {
            say("CTLR1 ", hex(static_cast<uint16_t>(one)), " for ", hex(static_cast<uint16_t>(ctlr1)), ", CTLR2 ",
                hex(static_cast<uint16_t>(two)), " for ", hex(static_cast<uint16_t>(ctlr2)));
            return false;
        }
        return true;
    }

    static void verbs() {
        auto& bench = Desk::bench;
        quiet();
        // The words are written out, not computed: 16.3.1's bits by hand.
        bench.verdict("a host: mode 3, /16, 16 bits, LSb first",
                      writes({.mode = SpiMode::mode3, .bits = Size::bits16, .lsb_first = true}, 0x0B9Fu, 0u) &&
                          S::role() == SpiRole::host && S::mode() == SpiMode::mode3 && S::clock() == Rate::div16 &&
                          S::bits() == Size::bits16);
        bench.verdict("a client on its select pad: mode 1",
                      writes({.role = SpiRole::client, .mode = SpiMode::mode1, .clock = Rate::div2,
                              .nss = Nss::hardware_input}, 0x0001u, 0u) &&
                          S::role() == SpiRole::client && S::bits() == Size::bits8);
        bench.verdict("the select driven by the block: SSOE",
                      writes({.clock = Rate::div256, .nss = Nss::hardware_output}, 0x003Cu, 0x0004u));
        S::enable();
        bench.verdict("over a block that is up: another mode, width, order, checksum",
                      writes({.mode = SpiMode::mode2, .bits = Size::bits16, .lsb_first = true, .crc = true,
                              .crc_polynomial = 0x1021u}, 0x2B9Eu, 0u) && S::crc_polynomial() == 0x1021u);
        bench.verdict("the three directions, and the checksum",
                      writes({.clock = Rate::div2, .direction = Direction::receive_only}, 0x0704u, 0u) &&
                          writes({.clock = Rate::div2, .direction = Direction::half_duplex_out}, 0xC304u, 0u) &&
                          writes({.clock = Rate::div2, .direction = Direction::half_duplex_in}, 0x8304u, 0u) &&
                          writes({.clock = Rate::div2, .crc = true, .crc_polynomial = 0x8005u}, 0x2304u, 0u) &&
                          S::crc_polynomial() == 0x8005u);

        S::error_interrupt(true);
        S::txe_interrupt(true);
        S::rxne_interrupt(true);
        bench.verdict("the enables of the interrupts outlive a configuration", writes({}, 0x031Cu, 0x00E0u));
        S::error_interrupt(false);
        S::txe_interrupt(false);
        S::rxne_interrupt(false);
        bench.verdict("each falls by its own verb", S::regs().CTLR2 == 0u);
        // At rest TXE is up, and RXNE is not.
        const uint32_t none = S::isr();
        S::rxne_interrupt(true);
        const uint32_t other = S::isr();
        S::rxne_interrupt(false);
        S::txe_interrupt(true);
        const uint32_t own = S::isr();
        S::txe_interrupt(false);
        bench.verdict("isr() tells a flag whose interrupt is enabled, and no other",
                      none == 0u && other == 0u && own == Flag::txe);

        S::software_select(true);
        const bool low = (S::regs().CTLR1 & Ctlr1::ssi) == 0u;
        S::software_select(false);
        const bool high = (S::regs().CTLR1 & Ctlr1::ssi) != 0u;
        S::half_duplex_output(true);
        const bool out = (S::regs().CTLR1 & Ctlr1::bidioe) != 0u;
        S::half_duplex_output(false);
        bench.verdict("select and direction by their bits", low && high && out && S::regs().CTLR1 == 0x031Cu);

        const uint32_t before = S::regs().CTLR1;
        Config bad{};
        bad.bits = static_cast<Size>(2);
        bool refused = !S::configure(bad);
        refused &= !S::configure({.crc = true, .crc_polynomial = 0});
        refused &= !S::configure({.direction = Direction::receive_only, .crc = true});
        refused &= !S::configure({.role = SpiRole::client, .nss = Nss::hardware_output});
        refused &= !S::configure({.clock = Rate::div4, .high_speed_read = true});
        refused &= C::has_open_drain || !S::configure({.open_drain = true});
        refused &= !S::high_speed_read(true);
        refused &= !S::crc_polynomial(0);
        refused &= !S::remap(0xFFu);
        bench.verdict("what the block has not is refused, and nothing is written",
                      refused && S::regs().CTLR1 == before && S::crc_polynomial() == 0x8005u && !S::high_speed_read());

        (void)S::configure({.clock = Rate::div2});
        bool fast = S::high_speed_read(true) && S::high_speed_read();
        (void)S::configure({});
        fast &= !S::high_speed_read();
        bench.verdict("the high-speed read is taken at /2, and a configuration without it puts it down", fast);
        (void)S::configure({.role = SpiRole::client, .clock = Rate::div2});
        bench.verdict("and it is a host's alone", !S::high_speed_read(true) && !S::high_speed_read());
        if constexpr (C::has_open_drain) {
            S::open_drain(true);
            const bool on = S::open_drain() && S::regs().CTLR2 == Ctlr2::oden.mask;
            S::open_drain(false);
            bench.verdict("ODEN by its verb", on && !S::open_drain());
        }
        S::reset();
    }

    // --- c: a host's frame on the wire --------------------------------------

    struct Seen {
        uint16_t bits = 0;       ///< the first bit on the wire at the top
        uint32_t cycles = 0;     ///< from the first edge of SCK to the last
        bool whole = false;
    };

    /// One frame written and read off the pads at /256, the interrupts off
    /// for as long: 16 bits are 4096 cycles of the bus.
    [[gnu::noinline]] static Seen watch(uint16_t frame, SpiMode m, Size d) {
        const bool idle = spi_cpol(m);
        const bool late = spi_cpha(m);
        Seen seen{};
        typename C::Guard guard;
        S::data(frame);
        uint32_t t0 = 0;
        for (uint8_t k = 0; k < width(d); ++k) {
            if (!edge(!idle)) {
                return seen;
            }
            if (k == 0u) {
                t0 = Desk::cycles();
            }
            bool bit = !late && Mosi::read();
            if (!edge(idle)) {
                return seen;
            }
            bit = late ? Mosi::read() : bit;
            seen.bits = static_cast<uint16_t>(seen.bits << 1 | (bit ? 1u : 0u));
        }
        seen.cycles = Desk::cycles() - t0;
        seen.whole = true;
        return seen;
    }
    [[gnu::always_inline]] static bool edge(bool level) {
        for (uint32_t looks = 0x4000u; looks != 0u; --looks) {
            if (Sck::read() == level) {
                return true;
            }
        }
        return false;
    }
    /// What a look at a pad and a stamp cost here, the most of eight.
    static uint32_t look_cycles() {
        uint32_t most = 0;
        for (uint8_t k = 0; k < 8u; ++k) {
            const uint32_t t0 = Desk::cycles();
            (void)edge(Sck::read());
            most = std::max(most, Desk::cycles() - t0);
        }
        return most;
    }

    static uint16_t mirrored(uint16_t v, Size d) {
        uint16_t r = 0;
        for (uint8_t k = 0; k < width(d); ++k) {
            r = static_cast<uint16_t>(r << 1 | ((v >> k) & 1u));
        }
        return r;
    }

    static void frames() {
        auto& bench = Desk::bench;
        static constexpr std::array<const char*, 4> name{"mode 0", "mode 1", "mode 2", "mode 3"};
        for (const SpiMode m : modes) {
            bool on_wire = true;
            bool heard = true;
            bool rests = true;
            uint32_t shortest = ~0u;
            uint32_t longest = 0;
            uint32_t look = 0;
            for (const Size d : sizes) {
                for (const bool lsb : {false, true}) {
                    quiet();
                    (void)host({.mode = m, .clock = Rate::div256, .bits = d, .lsb_first = lsb});
                    look = std::max(look, look_cycles());
                    rests &= Sck::read() == spi_cpol(m);
                    const uint16_t frame = word(static_cast<uint32_t>(m) * 4u + (lsb ? 1u : 0u), d);
                    const Seen seen = watch(frame, m, d);
                    const auto back = received(d);
                    if (!seen.whole || seen.bits != (lsb ? mirrored(frame, d) : frame) || back != frame) {
                        say(name[static_cast<uint8_t>(m)], ", ", width(d), " bits", lsb ? ", LSb first: " : ": ",
                            hex(frame), " on the wire ", hex(seen.bits), ", back ", hex(back.value_or(0)));
                    }
                    on_wire &= seen.whole && seen.bits == (lsb ? mirrored(frame, d) : frame);
                    heard &= back == frame;
                    rests &= came(Statr::bsy, false) && Sck::read() == spi_cpol(m);
                    // Two halves less one of the last bit, in 16ths of a bit.
                    const uint32_t halves = 2u * width(d) - 1u;
                    shortest = std::min(shortest, seen.cycles / halves);
                    longest = std::max(longest, seen.cycles / halves + 1u);
                }
            }
            bench.verdict(name[static_cast<uint8_t>(m)], ": every bit at its edge, in its order", on_wire);
            bench.verdict(name[static_cast<uint8_t>(m)], ": the frame comes back the one sent", heard);
            bench.verdict(name[static_cast<uint8_t>(m)], ": SCK rests at its level, before and after", rests);
            // Each end of the interval is seen late by at most a look, and
            // the shortest frame spreads that over 15 half bits.
            const uint32_t half = 128u * bus();
            const uint32_t slack = look / 15u + 1u;
            bench.within("  half a bit, the shortest", shortest, half - slack, half + slack, "cycles");
            bench.within("  and the longest", longest, half - slack, half + slack + 1u, "cycles");
        }
        quiet();
        (void)host({.clock = Rate::div256});
        wire_held(false);
        S::data(0xFFu);
        const bool low = received(Size::bits8) == uint16_t{0x00u};
        wire_held(true);
        S::data(0x00u);
        bench.verdict("with MOSI off the wire the host hears MISO, not itself",
                      low && received(Size::bits8) == uint16_t{0xFFu});
        (void)S::disable();
        quiet();
    }

    // --- d: the flags --------------------------------------------------------

    static void flags() {
        auto& bench = Desk::bench;
        quiet();
        (void)host({.clock = Rate::div256});
        bench.verdict("at rest TXE is up, RXNE and BSY are down",
                      (S::status() & (Statr::txe | Statr::rxne | Statr::bsy)) == Statr::txe.mask);
        // Mode 0's last sampling edge is half a bit, 128 cycles of the bus,
        // before the frame ends: a flag that rose there would find SCK high.
        uint32_t at_end = 0;
        bool busy = false;
        bool taken = false;
        bool rested = false;
        {
            typename C::Guard guard;
            S::data(0x5Au);
            taken = came(Statr::txe);
            busy = came(Statr::bsy);
            (void)came(Statr::rxne);
            rested = !Sck::read();
            at_end = S::status();
        }
        bench.verdict("the frame in the shifter: TXE up again, BSY up", taken && busy);
        const uint32_t silent = S::isr();
        S::rxne_interrupt(true);
        const uint32_t told = S::isr();
        S::rxne_interrupt(false);
        bench.verdict("isr() tells RXNE by its enable", silent == 0u && told == Flag::rxne);
        bench.verdict("RXNE comes with the frame's end, SCK at rest, not half a bit before", rested);
        say("BSY as RXNE is first seen: ", (at_end & Statr::bsy) != 0u ? "up" : "down");
        bench.verdict("and the frame is there", received(Size::bits8) == uint16_t{0x5Au} && came(Statr::bsy, false));

        S::data(0x11u);
        (void)came(Statr::txe);
        S::data(0x22u);
        const bool over = came(Statr::ovr);
        bench.verdict("two frames and no read: the overrun", over && S::overrun() && S::rxne());
        (void)came(Statr::bsy, false);
        const uint16_t kept = S::data(Size::bits8);
        bench.verdict("the first is kept", kept == 0x11u);
        S::clear_overrun();
        bench.verdict("clear_overrun() puts it down", !S::overrun() && !S::rxne());
        bench.verdict("and the next frame is whole", round(0x33u, Size::bits8) && !S::overrun());
        S::data(0x44u);
        (void)came(Statr::txe);
        S::data(0x55u);
        (void)came(Statr::ovr);
        (void)came(Statr::bsy, false);
        S::data(0x66u);
        (void)came(Statr::bsy);
        (void)came(Statr::bsy, false);
        settle();
        const uint16_t then = S::data(Size::bits8);
        say("a third frame over the overrun: DATAR holds ", hex(then), then == 0x44u ? ", the third is lost" : "");
        S::clear_overrun();
        bench.verdict("cleared again", !S::overrun());

        // By the clock alone: the dies differ in which look at STATR counts,
        // so clear_overrun() must live neither on one made before it nor on
        // one made after: the first look here already finds it down.
        S::data(0x88u);
        pause(2u * frame_cycles(Size::bits8, Rate::div256));
        S::data(0x99u);
        pause(2u * frame_cycles(Size::bits8, Rate::div256));
        S::clear_overrun();
        settle();
        const uint32_t look = S::status();
        say("the overrun cleared with no look before it: STATR reads ", hex(static_cast<uint16_t>(look)));
        bench.verdict("clear_overrun() needs no look at the flag, before it or after",
                      (look & (Statr::ovr | Statr::rxne)) == 0u);

        S::data(0x77u);
        const bool drained = S::disable();
        bench.verdict("disable() waits for the frame that is out", drained && !S::busy() && !S::enabled());
        if constexpr (C::busy_ends_early) {
            say("the frame disable() waited for: ", S::rxne() ? "in DATAR" : "not in DATAR");
        } else {
            bench.verdict("which is in DATAR", received(Size::bits8) == uint16_t{0x77u});
        }
        quiet();
    }

    // --- e: one direction ----------------------------------------------------

    static bool clock_still(uint32_t cycles) {
        const bool level = Sck::read();
        return !wait([level] { return Sck::read() != level; }, cycles);
    }

    static void one_way() {
        auto& bench = Desk::bench;
        for (const Size d : sizes) {
            quiet();
            hold<Miso>(true);
            (void)S::configure({.clock = Rate::div256, .bits = d, .direction = Direction::receive_only});
            C::template drive<pins.sck>(Desk::speed);
            settle();
            const bool still = clock_still(4u * frame_cycles(Size::bits8, Rate::div2));
            S::enable();
            bool heard = true;
            for (uint8_t k = 0; k < 3u; ++k) {
                heard &= received(d) == wch_spi_v1_frame_mask(d);
            }
            const auto stop = S::stop_receive_only(d);
            const uint32_t two_bits = 2u * 256u * bus();
            bench.verdict(width(d) == 8u ? "8 bits" : "16 bits",
                          ": a receive-only host clocks from SPE, and hears the wire", still && heard);
            bench.verdict(width(d) == 8u ? "8 bits" : "16 bits",
                          ": stop_receive_only() takes the last frame, and SCK stops",
                          stop.stopped && stop.last == wch_spi_v1_frame_mask(d) && clock_still(two_bits));
            S::enable();
            const bool again = received(d).has_value();
            // It clocks for as long as SPE stands: BSY would not fall.
            const bool stopped = S::disable();
            bench.verdict(width(d) == 8u ? "8 bits" : "16 bits", ": disable() waits for no end of its frames",
                          again && stopped && !S::enabled());
        }

        quiet();
        (void)host({.clock = Rate::div256, .direction = Direction::half_duplex_out});
        const Seen seen = watch(0xB4u, SpiMode::mode0, Size::bits8);
        bench.verdict("one line, sending: the frame is on MOSI", seen.whole && seen.bits == 0xB4u);
        const bool still = came(Statr::bsy, false) && clock_still(2u * 256u * bus());
        S::flush_rx();
        S::half_duplex_output(false);
        const auto heard = received(Size::bits8);
        say("BSY of a host that receives on its one line: ", S::busy() ? "up" : "down");
        const auto stop = S::stop_receive_only(Size::bits8);
        bench.verdict("turned round, the clock runs by itself and the wire is heard",
                      still && heard == uint16_t{0xFFu} && stop.stopped);

        quiet();
        (void)host({.clock = Rate::div256, .direction = Direction::half_duplex_out});
        const uint32_t t0 = Desk::cycles();
        S::data(0x3Cu);
        const bool drained = S::disable();
        const uint32_t took = Desk::cycles() - t0;
        // Eight bits less the last one: some parts drop BSY a little early.
        bench.at_least("disable() waits for a frame that goes out on the one line", drained ? took : 0u,
                       7u * 256u * bus(), "cycles");
        quiet();
    }

    // --- f: the checksum ------------------------------------------------------

    static void checksum() {
        auto& bench = Desk::bench;
        for (const Size d : sizes) {
            const uint16_t poly = d == Size::bits8 ? 0x0007u : 0x8005u;
            const char* const name = d == Size::bits8 ? "8 bits" : "16 bits";
            quiet();
            (void)host({.clock = Rate::div64, .bits = d, .crc = true, .crc_polynomial = poly});
            uint16_t sum = 0;
            bool data = true;
            for (uint8_t k = 0; k < 4u; ++k) {
                const uint16_t frame = word(40u + k, d);
                sum = crc_step(sum, frame, d, poly);
                S::data(frame);
                if (k == 3u) {
                    S::crc_next();
                }
                data &= received(d) == frame;
            }
            const auto tail = received(d);
            (void)came(Statr::bsy, false);
            bench.verdict(name, ": four frames, then their checksum", data && tail == sum);
            bench.verdict(name, ": both sums are the bitwise one, and no error",
                          S::tx_crc() == sum && S::rx_crc() == sum && !S::crc_error());
            (void)S::disable();
            // The same again over the sums of a message, no reset between.
            bench.verdict(name, ": configure() starts both from zero",
                          sum != 0u && S::configure({.clock = Rate::div64, .bits = d, .crc = true, .crc_polynomial = poly}) &&
                              S::tx_crc() == 0u && S::rx_crc() == 0u);
        }

        // The wire at one level: zeros sum to zero, ones do not sum to ones.
        for (const bool level : {false, true}) {
            quiet();
            (void)host({.clock = Rate::div64, .crc = true});
            wire_held(level);
            const uint16_t all = level ? 0xFFu : 0x00u;
            S::data(0xA5u);
            S::crc_next();
            const bool heard = received(Size::bits8) == all && received(Size::bits8) == all;
            (void)came(Statr::bsy, false);
            if (level) {
                const bool up = heard && S::rx_crc() == crc_step(0, all, Size::bits8, 7) && S::crc_error();
                S::clear_crc_error();
                bench.verdict("a checksum that is not the frames': CRCERR, and clear_crc_error() puts it down",
                              up && !S::crc_error());
            } else {
                bench.verdict("frames of zeros and a checksum of zero: no error", heard && !S::crc_error());
            }
            (void)S::disable();
        }
        quiet();
    }

    // --- g: the mode fault ----------------------------------------------------

    static bool fell(bool (*cause)()) {
        entries_ = 0;
        caught_ = 0;
        catching_ = true;
        S::error_interrupt(true);
        settle();
        const bool calm = entries_ == 0u && !S::mode_fault();
        (void)cause();
        const bool taken = wait([] { return entries_ != 0u; }, us(500));
        settle();
        catching_ = false;
        return calm && taken && entries_ == 1u && (caught_ & Statr::modf) != 0u && !S::enabled() &&
               S::role() == SpiRole::client;
    }

    static void fault() {
        auto& bench = Desk::bench;
        quiet();
        bool held = false;
        Line::take(held);
        (void)host({.clock = Rate::div64});
        bench.verdict("SSI cleared under a host: MODF, one interrupt, SPE and MSTR gone", fell([] {
                          S::software_select(true);
                          return true;
                      }));
        S::software_select(false);
        S::enable();
        say("SPE raised while MODF stands ", S::enabled() ? "takes" : "does not take");
        bench.verdict("clear_mode_fault() puts it down", S::clear_mode_fault() && !S::mode_fault());
        bench.verdict("and the block is a host again once configured",
                      host({.clock = Rate::div64}) && round(0x9Cu, Size::bits8));
        (void)S::disable();

        hold<Select>(true);
        settle();
        (void)host({.clock = Rate::div64, .nss = Nss::hardware_input});
        bench.verdict("the select pad pulled low under a host: the same", fell([] {
                          Select::clear();
                          return true;
                      }));
        Select::set();
        settle();
        bench.verdict("and it clears with the pad high again", S::clear_mode_fault() && !S::mode_fault());
        (void)S::disable();

        quiet();
        hold<Select>(true);
        settle();
        C::template drive<pins.nss>(Desk::speed);
        (void)host({.clock = Rate::div256, .nss = Nss::hardware_output});
        const bool before = Select::read();
        S::data(0x3Cu);
        (void)came(Statr::bsy);
        const bool during = Select::read();
        const bool heard = received(Size::bits8) == uint16_t{0x3Cu};
        (void)came(Statr::bsy, false);
        const bool after = Select::read();
        bench.verdict("SSOE: the select is low under a frame, with no fault", !during && heard && !S::mode_fault());
        (void)S::disable();
        settle();
        say("that pad under SPE alone ", before ? "high" : "low", ", after the frame ", after ? "high" : "low",
            ", with SPE clear ", Select::read() ? "high" : "low");
        Line::give(held);
        quiet();
    }

    // --- h, i, j, k: requests --------------------------------------------------

    struct Shape {
        const char* name;
        uint8_t cmd;
        bool data, out, in;
    };
    static constexpr std::array<Shape, 6> shapes{{{"both ways", 0, true, true, true},
                                                  {"written", 0, true, true, false},
                                                  {"read, with nothing to send", 0, true, false, true},
                                                  {"a command alone", 3, false, false, false},
                                                  {"a command, then both ways", 3, true, true, true},
                                                  {"a command, then ones", 2, true, false, false}}};

    static void put(uint8_t* at, uint8_t i, uint16_t v, Size d) {
        if (d == Size::bits16) {
            at[2u * i] = static_cast<uint8_t>(v);
            at[2u * i + 1u] = static_cast<uint8_t>(v >> 8);
        } else {
            at[i] = static_cast<uint8_t>(v);
        }
    }
    static uint16_t get(const uint8_t* at, uint8_t i, Size d) {
        return d == Size::bits16 ? static_cast<uint16_t>(at[2u * i] | at[2u * i + 1u] << 8) : at[i];
    }

    template <typename Task>
    static typename Task::Request request(const Shape& s, SpiMode m, Size d, uint8_t len, Rate c, SpiEngine e) {
        for (uint8_t i = 0; i < room; ++i) {
            put(out_.data(), i, word(100u + i, d), d);
        }
        in_.fill(0x5Eu);
        typename Task::Request r{};
        r.cs = Cs::ref();
        r.dc = Dc::ref();
        // The command is the head of the same buffer.
        r.cmd = lend<Lease::reply>(static_cast<const uint8_t*>(out_.data()));
        r.tx = lend<Lease::reply>(s.out ? static_cast<const uint8_t*>(out_.data() + 4u) : nullptr);
        r.rx = lend<Lease::reply>(s.in ? in_.data() : nullptr);
        r.len = s.data ? len : uint8_t{0};
        r.cmd_len = s.cmd;
        r.engine = e;
        r.clock = c;
        r.mode = m;
        r.bits = d;
        return r;
    }

    /// The transmitter's own sum of every frame it sends is the witness of
    /// what a request put on the wire (16.2.5): CRCEN raised over the host's
    /// configuration, which a request of the same shape leaves alone.
    template <typename Task>
    static void witness(const typename Task::Request& r) {
        Task::prime(r.mode, r.clock, r.bits);
        (void)S::disable();
        const uint32_t c = S::regs().CTLR1;
        S::regs().CTLR1 = c & ~Ctlr1::crcen;
        S::regs().CTLR1 = c | Ctlr1::crcen;
        S::flush_rx();
        S::enable();
    }
    static uint16_t sum_of(const Shape& s, Size d, uint8_t len) {
        uint16_t sum = 0;
        const uint8_t* const head = out_.data();
        for (uint8_t i = 0; i < s.cmd; ++i) {
            sum = crc_step(sum, get(head, i, d), d, 7);
        }
        for (uint8_t i = 0; s.data && i < len; ++i) {
            sum = crc_step(sum, s.out ? get(head + 4u, i, d) : wch_spi_v1_frame_mask(d), d, 7);
        }
        return sum;
    }

    static bool lines_high() { return Cs::read() && Dc::read(); }

    template <typename Task>
    static bool transact(const Shape& s, SpiMode m, Size d, uint8_t len, Rate c, SpiEngine e) {
        const typename Task::Request r = request<Task>(s, m, d, len, c, e);
        witness<Task>(r);
        ends_ = 0;
        const SpiStart went = Task::start(r);
        bool ok = went.ended ? went.status == spi_ok : e == SpiEngine::dma;
        if (!went.ended) {
            // As long as the frames take, and as long again.
            ok &= wait([] { return ends_ != 0u; }, 2u * (len + s.cmd + 1u) * frame_cycles(d, c) + us(100));
            ok &= ends_ == 1u && Task::status() == spi_ok && !Task::busy();
        }
        ok &= went.ended != (e == SpiEngine::dma) && lines_high();
        // Behind a block the controller fed, the checksum itself follows.
        (void)came(Statr::bsy, false);
        settle();
        (void)came(Statr::bsy, false);
        const uint16_t sum = S::tx_crc();
        S::flush_rx();
        const uint16_t due = sum_of(s, d, len);
        const bool sent = sum == due;
        bool back = true;
        for (uint8_t i = 0; s.in && i < len; ++i) {
            back &= get(in_.data(), i, d) == (s.out ? get(out_.data() + 4u, i, d) : wch_spi_v1_frame_mask(d));
        }
        // Not a frame more than asked for.
        back &= in_[s.in ? len * (d == Size::bits16 ? 2u : 1u) : 0u] == 0x5Eu;
        if (!ok || !sent || !back) {
            say(s.name, ", ", width(d), " bits: status ", Task::status(), sent ? "" : ", wrong on the wire",
                back ? "" : ", wrong in memory");
        }
        return ok && sent && back;
    }

    template <typename Task>
    static void shapes_of(SpiEngine e) {
        auto& bench = Desk::bench;
        for (const Shape& s : shapes) {
            bool ok = true;
            for (const Size d : sizes) {
                for (const uint8_t len : {uint8_t{1}, uint8_t{7}}) {
                    ok &= transact<Task>(s, len == 1u ? SpiMode::mode0 : SpiMode::mode3, d, len, Rate::div16, e);
                }
            }
            bench.verdict(s.name, ok);
        }
    }

    /// The two lines a request holds, looked at from the timer's interrupt.
    /// The request lasts for a few looks in each phase, whatever this chip's
    /// clock and its timer.
    static void look() {
        if (Cs::read()) {
            looks_[2] = looks_[0] != 0u;   // D/C falls before the select: a look between the two is no fault
            return;
        }
        const uint8_t data = Dc::read() ? 1u : 0u;
        if (looks_[2] != 0u || (data == 0u && looks_[1] != 0u)) {
            looks_[3] = 1;   // the select low again, or the command after its data
        }
        looks_[data] = static_cast<uint8_t>(looks_[data] + (looks_[data] != 0xFFu ? 1u : 0u));
    }
    template <typename Task>
    static void lines_of(SpiEngine e) {
        const uint32_t frame = frame_cycles(Size::bits8, Rate::div256);
        const uint32_t frames = 4u * Desk::hand_cycles / frame + 1u;
        auto r = request<Task>(shapes[4], SpiMode::mode0, Size::bits8, 1, Rate::div256, e);
        r.cmd = {};
        r.tx = {};
        r.rx = {};
        r.cmd_len = static_cast<uint8_t>(std::min<uint32_t>(frames, 255u));
        r.len = static_cast<uint16_t>(2u * r.cmd_len);
        ends_ = 0;
        for (volatile uint8_t& l : looks_) {
            l = 0;
        }
        looking_ = true;
        const SpiStart went = Task::start(r);
        const uint32_t patience = 2u * (r.len + 1u) * frame;
        const bool over = went.ended || wait([] { return ends_ != 0u; }, patience);
        looking_ = false;
        const bool clean = looks_[3] == 0u;
        say("looks with D/C low ", looks_[0], ", with D/C high ", looks_[1]);
        Desk::bench.verdict("the select low from the first frame to the last, D/C low under the command alone",
                            over && clean && looks_[0] >= 2u && looks_[1] >= 2u && lines_high());
    }

    template <typename Task>
    static bool up() {
        quiet();
        Task::pad_speed(Desk::speed);
        const bool ok = Task::init(Desk::clock);
        hold<Miso>(true);
        settle();
        return ok;
    }

    /// A frame in DATAR and OVR over it, by hand, the host primed at `c`.
    static void two_unread(Rate c) {
        S::data(0x5Au);
        pause(2u * frame_cycles(Size::bits8, c));
        S::data(0xA5u);
        pause(2u * frame_cycles(Size::bits8, c));
    }

    /// The end of a write, where the last frame may land behind the flag that
    /// closes it: on a CH32X035F8U6 whose tail looked too early that was seen
    /// in 10 to 12 writes of 2048, so as many are made. Two frames leave OVR as
    /// the last one's own mark; of three it is an earlier one's.
    static constexpr uint16_t tails = 2048;
    static void write_tails() {
        uint16_t all = 0;
        for (const Rate c : {Rate::div64, Rate::div2}) {
            for (const uint8_t len : {uint8_t{2}, uint8_t{3}}) {
                uint16_t left = 0;
                for (const SpiMode m : modes) {
                    const auto r = request<Host>(shapes[1], m, Size::bits8, len, c, SpiEngine::polled);
                    for (uint16_t k = 0; k < tails / 16u; ++k) {
                        (void)Host::start(r);
                        uint32_t up = S::status();
                        pause(frame_cycles(r.bits, c));
                        up |= S::status();
                        if ((up & (Statr::ovr | Statr::rxne)) != 0u) {
                            left = static_cast<uint16_t>(left + 1u);
                            S::flush_rx();
                        }
                    }
                }
                if (left != 0u) {
                    say("writes of ", len, " frames at /", wch_spi_v1_division(c), " that left a flag up: ", left);
                }
                all = static_cast<uint16_t>(all + left);
            }
        }
        Desk::bench.verdict("2048 writes of two frames and three, at /64 and /2, leave neither OVR nor a frame behind",
                            all == 0u);
    }

    static void polled() {
        Desk::bench.verdict("init() brings the host up", up<Host>() && S::enabled() && S::role() == SpiRole::host);
        shapes_of<Host>(SpiEngine::polled);
        lines_of<Host>(SpiEngine::polled);
        write_tails();
        // As a tail that looked too early would leave it, and worse: two.
        Host::prime(SpiMode::mode3, Rate::div64);
        two_unread(Rate::div64);
        const auto read = request<Host>(shapes[0], SpiMode::mode3, Size::bits8, 4, Rate::div64, SpiEngine::polled);
        const SpiStart went = Host::start(read);
        Desk::bench.verdict("a frame and an overrun left standing do not reach the polled read that follows",
                            went.status == spi_ok && std::equal(in_.begin(), in_.begin() + 4, out_.begin() + 4));
        Host::release();
        quiet();
    }

    template <typename Task>
    static bool turned_away(const typename Task::Request& r) {
        witness<Task>(r);
        const SpiStart went = Task::start(r);
        pause(4u * frame_cycles(r.bits, r.clock));
        const bool untouched = S::tx_crc() == 0u && lines_high();
        return went.ended && went.status == spi_rejected && untouched;
    }

    static void odd_requests() {
        auto& bench = Desk::bench;
        (void)up<Host>();
        auto r = request<Host>(shapes[0], SpiMode::mode0, Size::bits8, 4, Rate::div16, SpiEngine::dma);
        bench.verdict("engines asked of a host with none: refused, the wire untouched", turned_away<Host>(r));
        r.engine = SpiEngine::polled;
        r.len = 0;
        const SpiStart empty = Host::start(r);
        pause(4u * frame_cycles(r.bits, r.clock));
        bench.verdict("an empty request is done, the wire untouched",
                      empty.ended && empty.status == spi_ok && S::tx_crc() == 0u);

        r.len = 1;
        const uint32_t t0 = Desk::cycles();
        (void)Host::start(r);
        const uint32_t plain = Desk::cycles() - t0;
        r.cs_setup_us = 200;
        const uint32_t t1 = Desk::cycles();
        const SpiStart after = Host::start(r);
        const uint32_t took = Desk::cycles() - t1;
        say("a request of one frame: ", plain, " cycles, ", took, " with a setup of 200 us");
        bench.at_least("the select's setup is waited out", took, us(200) + frame_cycles(r.bits, r.clock), "cycles");
        bench.verdict("and the request is served", after.ended && after.status == spi_ok && in_[0] == out_[4]);

        for (const uint8_t which : {uint8_t{0}, uint8_t{1}, uint8_t{4}}) {
            const auto dead = request<Host>(shapes[which], SpiMode::mode0, Size::bits8, 4, Rate::div16, SpiEngine::polled);
            Host::prime(dead.mode, dead.clock, dead.bits);
            S::regs().CTLR1 = S::regs().CTLR1 & ~Ctlr1::spe;
            const uint32_t s0 = Desk::cycles();
            const SpiStart stalled = Host::start(dead);
            const uint32_t held = Desk::cycles() - s0;
            bench.verdict(shapes[which].name, " on a dead block: spi_stalled, both lines high",
                          stalled.ended && stalled.status == spi_stalled && lines_high());
            bench.at_least("  after its frames' time", held, 4u * frame_cycles(dead.bits, dead.clock), "cycles");
            bench.verdict("  and the next request is exact",
                          transact<Host>(shapes[0], SpiMode::mode0, Size::bits8, 7, Rate::div16, SpiEngine::polled));
        }
        Host::release();
        quiet();
    }

    static void on_engines() {
        auto& bench = Desk::bench;
        if constexpr (!engines) {
            bench.skip("no engines on this desk");
        } else {
            bench.verdict("init() brings the host up with its engines", up<DmaHost>());
            shapes_of<DmaHost>(SpiEngine::dma);
            lines_of<DmaHost>(SpiEngine::dma);
            bench.verdict("a polled request on the same host",
                          transact<DmaHost>(shapes[4], SpiMode::mode1, Size::bits8, 7, Rate::div16, SpiEngine::polled));

            const auto q = request<DmaHost>(shapes[0], SpiMode::mode0, Size::bits8, 16, Rate::div64, SpiEngine::dma);
            ends_ = 0;
            const SpiStart first = DmaHost::start(q);
            const SpiStart second = DmaHost::start(q);
            const bool own = DmaHost::status() != spi_rejected;
            (void)wait([] { return ends_ != 0u; }, 32u * frame_cycles(q.bits, q.clock));
            bench.verdict("a request under one in flight is refused, and the first is whole",
                          !first.ended && second.ended && second.status == spi_rejected && own && ends_ == 1u &&
                              DmaHost::status() == spi_ok && std::equal(in_.begin(), in_.begin() + 16, out_.begin() + 4));

            auto odd = request<DmaHost>(shapes[0], SpiMode::mode0, Size::bits16, 2, Rate::div16, SpiEngine::dma);
            odd.tx = lend<Lease::reply>(static_cast<const uint8_t*>(out_.data() + 1));
            bool away = turned_away<DmaHost>(odd);
            odd.tx = lend<Lease::reply>(static_cast<const uint8_t*>(out_.data()));
            odd.rx = lend<Lease::reply>(in_.data() + 1);
            away &= turned_away<DmaHost>(odd);
            bench.verdict("wide frames at an odd address: refused, the wire untouched", away);
            if constexpr (Desk::Rx::bounded_to_64k) {
                auto far = request<DmaHost>(shapes[1], SpiMode::mode0, Size::bits8, 32, Rate::div16, SpiEngine::dma);
                far.tx = lend<Lease::reply>(Desk::across() - 16);
                away = turned_away<DmaHost>(far);
                far.len = 16;
                bench.verdict("a run over a 64 KB line: refused; one that ends at it: served",
                              away && served(far) == spi_ok);
            }
            DmaHost::release();
            quiet();
        }
    }

    static uint8_t served(const typename DmaHost::Request& r) {
        ends_ = 0;
        if (const SpiStart went = DmaHost::start(r)) {
            return went.status;
        }
        const bool over = wait([] { return ends_ != 0u; }, 2u * (r.len + 1u) * frame_cycles(r.bits, r.clock) + us(100));
        return over ? DmaHost::status() : uint8_t{0xFF};
    }

    static bool well() {
        return transact<DmaHost>(shapes[4], SpiMode::mode0, Size::bits8, 7, Rate::div16, SpiEngine::dma) &&
               transact<DmaHost>(shapes[0], SpiMode::mode0, Size::bits8, 7, Rate::div16, SpiEngine::polled);
    }

    static void trouble() {
        auto& bench = Desk::bench;
        if constexpr (!engines) {
            bench.skip("no engines on this desk");
        } else {
            (void)up<DmaHost>();
            auto r = request<DmaHost>(shapes[0], SpiMode::mode0, Size::bits8, 16, Rate::div16, SpiEngine::dma);
            DmaHost::prime(r.mode, r.clock, r.bits);
            two_unread(r.clock);
            bench.verdict("a frame and an overrun left standing do not reach the block that follows",
                          served(r) == spi_ok && std::equal(in_.begin(), in_.begin() + 16, out_.begin() + 4));
            r.tx = lend<Lease::reply>(const_cast<const uint8_t*>(static_cast<volatile uint8_t*>(Desk::reserved())));
            const uint8_t reads = served(r);
            const bool high = lines_high();
            bench.verdict("a source out of the map: spi_dma_fault, both lines high", reads == spi_dma_fault && high);
            bench.verdict("  and the next requests are exact", well());

            r = request<DmaHost>(shapes[0], SpiMode::mode0, Size::bits8, 16, Rate::div16, SpiEngine::dma);
            r.rx = lend<Lease::reply>(const_cast<uint8_t*>(static_cast<volatile uint8_t*>(Desk::reserved())));
            const uint8_t writes = served(r);
            bench.verdict("a destination out of the map: the same", writes == spi_dma_fault && lines_high());
            bench.verdict("  and the next requests are exact", well());

            r = request<DmaHost>(shapes[0], SpiMode::mode0, Size::bits8, 16, Rate::div256, SpiEngine::dma);
            ends_ = 0;
            (void)DmaHost::start(r);
            pause(2u * frame_cycles(r.bits, r.clock));
            Desk::Rx::stop();
            const bool lost = wait([] { return ends_ != 0u; }, 4u * frame_cycles(r.bits, r.clock));
            bench.verdict("a receive channel that stops under a block: the overrun ends it, spi_dma_fault, once",
                          lost && ends_ == 1u && DmaHost::status() == spi_dma_fault && lines_high() &&
                              !DmaHost::busy());
            bench.verdict("  and the next requests are exact", well());

            ends_ = 0;
            (void)DmaHost::start(r);
            pause(2u * frame_cycles(r.bits, r.clock));
            S::software_select(true);
            const bool over = wait([] { return ends_ != 0u; }, us(500));
            bench.verdict("a mode fault under a block: spi_dma_fault, once",
                          over && ends_ == 1u && DmaHost::status() == spi_dma_fault && lines_high() && !DmaHost::busy());
            bench.verdict("  and the next requests are exact", well());

            ends_ = 0;
            (void)DmaHost::start(r);
            pause(2u * frame_cycles(r.bits, r.clock));
            const bool recovered = DmaHost::recover();
            const bool idle = !DmaHost::busy() && lines_high();
            pause(20u * frame_cycles(r.bits, r.clock));
            bench.verdict("recover() ends a block at once, and nothing of it comes later",
                          recovered && idle && ends_ == 0u);
            bench.verdict("  and the next requests are exact", well());
            DmaHost::release();
            quiet();
        }
    }

    // --- l: the host's life ----------------------------------------------------

    static void life() {
        auto& bench = Desk::bench;
        quiet();
        Host::pad_speed(Desk::speed);
        const uint32_t hz = S::bus_hz(Desk::clock);
        bench.verdict("a ceiling under every rate is refused", !Host::init(Desk::clock, hz / 256u - 1u));
        if constexpr (!C::has_open_drain) {
            bench.verdict("open-drain outputs are refused: the part has none",
                          !Host::init(Desk::clock, {.open_drain = true}));
        }
        const bool made = Host::init(Desk::clock, hz / 32u);
        hold<Miso>(true);
        settle();
        auto r = request<Host>(shapes[0], SpiMode::mode0, Size::bits8, 4, Rate::div2, SpiEngine::polled);
        const SpiStart slow = Host::start(r);
        bench.verdict("a ceiling of a 32nd holds a request that asks for /2",
                      made && slow.status == spi_ok && S::clock() == Rate::div32 && in_[0] == out_[4] &&
                          Host::sck_hz(Rate::div2) == hz / 32u);
        r.clock = Rate::div128;
        (void)Host::start(r);
        bench.verdict("a slower one is what was asked", S::clock() == Rate::div128);

        bench.verdict("prepare(): a clock the ceiling is made at, and one it is not",
                      Host::prepare(Desk::Clock::hz / 2u) == ClockReady::ready &&
                          Host::prepare(9u * Desk::Clock::hz) == ClockReady::cannot);
        Host::commit(Desk::Clock::hz / 2u);
        r.clock = Rate::div2;
        (void)Host::start(r);
        bench.verdict("commit() at half the clock: the ceiling is a rung lower", S::clock() == Rate::div16);
        Host::commit(Desk::Clock::hz);
        (void)Host::start(r);
        bench.verdict("and back", S::clock() == Rate::div32);
        const bool fell_well = Host::fail_over(Desk::Clock::hz / 2u);
        (void)Host::start(r);
        const Rate at_half = S::clock();
        const bool too_fast = Host::fail_over(9u * Desk::Clock::hz);
        (void)Host::start(r);
        bench.verdict("fail_over() follows the clock; where the ceiling cannot be kept it says so, at /256",
                      fell_well && at_half == Rate::div16 && !too_fast && S::clock() == Rate::div256 &&
                          !Host::clock_lost());
        Host::commit(Desk::Clock::hz);

        r.clock = Rate::div256;
        Host::bit_order(true);
        const bool turned = Host::lsb_first();
        in_.fill(0);
        (void)Host::start(r);
        const Seen seen = watch(0x35u, SpiMode::mode0, Size::bits8);
        bench.verdict("bit_order() turns the wire, and a request keeps it",
                      turned && in_[0] == out_[4] && seen.bits == mirrored(0x35u, Size::bits8));
        Host::bit_order(false);
        bench.verdict("and turns it back", !Host::lsb_first() && watch(0x35u, SpiMode::mode0, Size::bits8).bits == 0x35u);
        Host::bit_order(true);
        const bool again = up<Host>() && !Host::lsb_first();
        Host::prime(SpiMode::mode0, Rate::div256);
        bench.verdict("a second init() begins MSb first",
                      again && watch(0x35u, SpiMode::mode0, Size::bits8).bits == 0x35u);

        Host::release();
        const bool closed = !S::bus_clock();
        bench.verdict("release() closes the gate, and a clock change leaves a released host alone",
                      closed && Host::prepare(1000) == ClockReady::ready && !Host::recover());
        Host::commit(Desk::Clock::hz);
        bench.verdict("which stays closed", !S::bus_clock());

        if constexpr (engines) {
            (void)up<DmaHost>();
            auto q = request<DmaHost>(shapes[0], SpiMode::mode0, Size::bits8, 16, Rate::div256, SpiEngine::dma);
            ends_ = 0;
            (void)DmaHost::start(q);
            const bool busy = DmaHost::prepare(Desk::Clock::hz) == ClockReady::busy;
            const bool over = DmaHost::fail_over(Desk::Clock::hz);
            const bool lost = DmaHost::clock_lost() && !DmaHost::clock_lost();
            pause(20u * frame_cycles(q.bits, q.clock));
            bench.verdict("a clock lost under a block: it is cut, told once, and nothing comes later",
                          busy && over && lost && ends_ == 0u && !DmaHost::busy() && lines_high());
            bench.verdict("  and the next requests are exact", well());
            (void)DmaHost::start(q);
            DmaHost::release();
            pause(20u * frame_cycles(q.bits, q.clock));
            bench.verdict("release() under a block: the lines high, no end told, the channel off",
                          ends_ == 0u && !DmaHost::busy() && lines_high() && !S::bus_clock() &&
                              Desk::Rx::idle());
            (void)up<DmaHost>();
            bench.verdict("  and a host once more", well());
            DmaHost::release();
        }
        quiet();
    }

    // --- The hand ---------------------------------------------------------------

    struct Hand {
        volatile bool live = false;
        SpiMode mode = SpiMode::mode0;
        Size size = Size::bits8;
        bool lsb = false;
        bool selects = true;   ///< moves the select pad
        uint16_t halves = 0;   ///< half bits to clock before the select rises
        uint16_t at = 0;
        std::array<uint16_t, 4> heard{};
    };

    static bool bit_of(uint16_t v, uint8_t k) {
        return ((v >> (hand_.lsb ? k : width(hand_.size) - 1u - k)) & 1u) != 0u;
    }
    static void level(bool on, void (*set)(), void (*clear)()) { (on ? set : clear)(); }

    /// What the hand sends in frame i.
    static uint16_t sent(uint32_t i) { return word(200u + i, hand_.size); }

    /// Entry 0 lowers the select with the first bit out, entry h + 1 makes
    /// half bit h: the edge of SCK, the bit read before the edge a client
    /// samples at, the next bit out behind the other one. One more entry
    /// raises the select.
    static void half_bit() {
        if (hand_.at == 0u) {
            if (hand_.selects) {
                Select::clear();
            }
            if (!spi_cpha(hand_.mode)) {
                drive_bit(0);
            }
            hand_.at = 1;
            return;
        }
        const uint16_t h = static_cast<uint16_t>(hand_.at - 1u);
        if (h == hand_.halves) {
            if (hand_.selects) {
                Select::set();
            }
            hand_.live = false;
            return;
        }
        const uint16_t bit = static_cast<uint16_t>(h / 2u);
        const bool leading = h % 2u == 0u;
        const bool sampling = leading != spi_cpha(hand_.mode);
        if (sampling) {
            const uint8_t frame = static_cast<uint8_t>(bit / width(hand_.size));
            const uint8_t k = static_cast<uint8_t>(bit % width(hand_.size));
            if (frame < hand_.heard.size() && Miso::read()) {
                hand_.heard[frame] = static_cast<uint16_t>(
                    hand_.heard[frame] | (1u << (hand_.lsb ? k : width(hand_.size) - 1u - k)));
            }
        }
        if (leading != spi_cpol(hand_.mode)) {
            Sck::set();
        } else {
            Sck::clear();
        }
        if (!sampling) {
            drive_bit(static_cast<uint16_t>(spi_cpha(hand_.mode) ? bit : bit + 1u));
        }
        hand_.at = static_cast<uint16_t>(hand_.at + 1u);
    }
    static void drive_bit(uint16_t bit) {
        const uint8_t w = width(hand_.size);
        if (bit_of(sent(bit / w), static_cast<uint8_t>(bit % w))) {
            Mosi::set();
        } else {
            Mosi::clear();
        }
    }

    /// The hand's own turns of a waiting loop: as many as its frames take,
    /// and as many again.
    static uint32_t patience(uint16_t halves) {
        return 2u * (halves + 4u) * Desk::hand_cycles / C::poll_turn_cycles;
    }
    /// The hand begins; its first entry is still to come.
    static uint32_t clocks(SpiMode m, Size d, bool lsb, uint16_t halves, bool selects = true) {
        hand_.mode = m;
        hand_.size = d;
        hand_.lsb = lsb;
        hand_.selects = selects;
        hand_.halves = halves;
        hand_.at = 0;
        hand_.heard = {};
        hand_.live = true;
        return patience(halves);
    }
    static uint16_t halves(uint8_t frames, Size d) { return static_cast<uint16_t>(2u * frames * width(d)); }
    static bool hand_done() {
        return wait([] { return !hand_.live; }, 2u * (hand_.halves + 4u) * Desk::hand_cycles);
    }

    /// The block as a client, its three inputs held at rest by their pulls.
    template <typename Task = Client>
    static bool client(const typename Task::Config& c) {
        quiet();
        hold<Select>(true);
        hold<Sck>(spi_cpol(c.mode));
        hold<Mosi>(true);
        settle();
        Task::pad_speed(Desk::speed);
        if (!Task::init(Desk::clock, c)) {
            return false;
        }
        hold<Sck>(spi_cpol(c.mode));
        hold<Mosi>(true);
        hold<Select>(true);
        settle();
        return true;
    }

    // --- m, n, o, p: the client -------------------------------------------------

    template <typename T>
    static bool all_sent(const T* got, uint8_t count) {
        bool ok = true;
        for (uint8_t i = 0; i < count; ++i) {
            if (got[i] != static_cast<T>(sent(i))) {
                say("frame ", i, ": ", hex(static_cast<uint16_t>(got[i])), " for ", hex(sent(i)));
                ok = false;
            }
        }
        return ok;
    }

    template <typename T>
    [[gnu::noinline]] static bool listened(SpiMode m, bool lsb) {
        constexpr Size d = sizeof(T) == 2u ? Size::bits16 : Size::bits8;
        if (!client({.mode = m, .bits = d, .lsb_first = lsb, .drive_output = false})) {
            return false;
        }
        std::array<T, 3> got{};
        const uint32_t spins = clocks(m, d, lsb, halves(3, d));
        const auto run = Client::template receive<T>(std::span<T>(got), spins);
        const bool over = hand_done();
        const bool exact = all_sent(got.data(), 3);
        return over && exact && run.count == 3u && run.end == Client::RunEnd::complete && !Client::output_driven();
    }

    static void listening() {
        static constexpr std::array<const char*, 4> name{"mode 0", "mode 1", "mode 2", "mode 3"};
        for (const SpiMode m : modes) {
            bool ok = true;
            for (const bool lsb : {false, true}) {
                ok &= listened<uint8_t>(m, lsb);
                ok &= listened<uint16_t>(m, lsb);
            }
            Desk::bench.verdict(name[static_cast<uint8_t>(m)], ": three frames heard, both orders and widths", ok);
        }
        Client::release();
        const bool shut = !S::bus_clock();
        S::bus_clock(true);
        Desk::bench.verdict("release() closes the gate, over a block at its reset",
                            shut && S::regs().CTLR1 == 0u && S::regs().CTLR2 == 0u);
        quiet();
    }

    /// A run that answers: what the hand reads, and what comes back to the
    /// client over the wire, which its own output holds.
    template <typename T>
    [[gnu::noinline]] static bool answered(SpiMode m, bool lsb, bool both) {
        constexpr Size d = sizeof(T) == 2u ? Size::bits16 : Size::bits8;
        if (!client({.mode = m, .bits = d, .lsb_first = lsb})) {
            return false;
        }
        std::array<T, 4> out;
        std::array<T, 4> got{};
        for (uint8_t i = 0; i < 4u; ++i) {
            out[i] = static_cast<T>(word(300u + i, d));
        }
        const uint32_t spins = clocks(m, d, lsb, halves(4, d));
        const auto run = both ? Client::template exchange<T>(std::span<const T>(out), std::span<T>(got), spins)
                              : Client::template answer<T>(std::span<const T>(out), spins);
        const bool gone = both || !Client::selected();   // answer() ends with the select
        const bool over = hand_done();
        bool exact = true;
        for (uint8_t i = 0; i < 4u; ++i) {
            const bool same = hand_.heard[i] == out[i] && (!both || got[i] == out[i]);
            if (!same) {
                say(both ? "exchange" : "answer", ", frame ", i, " of ", hex(static_cast<uint16_t>(out[i])),
                    ": the hand read ", hex(hand_.heard[i]), ", the client ", hex(static_cast<uint16_t>(got[i])));
            }
            exact &= same;
        }
        return over && exact && gone && !Client::overrun() && run.count == 4u &&
               run.end == (both ? Client::RunEnd::complete : Client::RunEnd::closed);
    }

    static constexpr SpiMode run_mode = C::client_answers(SpiMode::mode0, false) ? SpiMode::mode0 : SpiMode::mode2;

    static void answering() {
        auto& bench = Desk::bench;
        static constexpr std::array<const char*, 4> name{"mode 0", "mode 1", "mode 2", "mode 3"};
        bool refused = true;
        for (const SpiMode m : modes) {
            bool ok = true;
            bool any = false;
            for (const bool lsb : {false, true}) {
                if (!C::client_answers(m, lsb)) {
                    refused &= !client({.mode = m, .lsb_first = lsb});
                    continue;
                }
                any = true;
                ok &= answered<uint8_t>(m, lsb, true);
                ok &= answered<uint16_t>(m, lsb, true);
                ok &= answered<uint8_t>(m, lsb, false);
                ok &= answered<uint16_t>(m, lsb, false);
            }
            if (any) {
                bench.verdict(name[static_cast<uint8_t>(m)], ": answers read by the hand, and heard back", ok);
            } else {
                say(name[static_cast<uint8_t>(m)], " is not one this die answers in");
            }
        }
        bench.verdict("a client asked to answer as this die does not is refused", refused);
        (void)client({.mode = run_mode});
        Client::release();
        hold<Mosi>(true);
        settle();
        const bool up = Mosi::read();
        hold<Mosi>(false);
        settle();
        bench.verdict("release() lets MISO go: its wire follows a pull",
                      up && !Mosi::read() && !Client::output_driven());
        quiet();
    }

    static void run_ends() {
        auto& bench = Desk::bench;
        std::array<uint8_t, 4> out{0xC5, 0x3A, 0x96, 0x0F};
        std::array<uint8_t, 4> got{};

        (void)client({.mode = run_mode});
        // The select rises after two frames and three bits.
        uint32_t spins = clocks(run_mode, Size::bits8, false, 2u * 19u);
        auto run = Client::exchange(std::span<const uint8_t>(out), std::span<uint8_t>(got), spins);
        (void)hand_done();
        bench.verdict("exchange(): the select rises in the third frame of four: two, and closed",
                      run.count == 2u && run.end == Client::RunEnd::closed && got[0] == out[0] && got[1] == out[1]);
        got = {};
        (void)client({.mode = run_mode, .drive_output = false});
        spins = clocks(run_mode, Size::bits8, false, 2u * 19u);
        run = Client::receive(std::span<uint8_t>(got), spins);
        (void)hand_done();
        bench.verdict("receive(): the same", run.count == 2u && run.end == Client::RunEnd::closed && all_sent(got.data(), 2));

        got = {};
        (void)client({.mode = run_mode});
        spins = clocks(run_mode, Size::bits8, false, halves(2, Size::bits8));
        run = Client::exchange(std::span<const uint8_t>(out), std::span<uint8_t>(got), spins);
        (void)hand_done();
        bench.verdict("exchange(): it rises behind the second frame: two, and closed",
                      run.count == 2u && run.end == Client::RunEnd::closed && got[0] == out[0] && got[1] == out[1]);

        // A frame heard before the run was called.
        got = {};
        (void)client({.mode = run_mode, .drive_output = false});
        Client::enable();
        (void)clocks(run_mode, Size::bits8, false, halves(1, Size::bits8));
        (void)hand_done();
        run = Client::receive(std::span<uint8_t>(got.data(), 1), 500);
        bench.verdict("receive(): a frame already in the buffer is the run's first, the select gone",
                      run.count == 1u && run.end == Client::RunEnd::complete && all_sent(got.data(), 1));
        got = {};
        (void)client({.mode = run_mode});
        Client::enable(out[3]);
        (void)clocks(run_mode, Size::bits8, false, halves(1, Size::bits8));
        (void)hand_done();
        spins = clocks(run_mode, Size::bits8, false, halves(4, Size::bits8));
        run = Client::exchange(std::span<const uint8_t>(out), std::span<uint8_t>(got), spins);
        (void)hand_done();
        bench.verdict("exchange(): a frame left unread is not the run's",
                      run.count == 4u && run.end == Client::RunEnd::complete && got == out);

        (void)client({.mode = run_mode});
        run = Client::exchange(std::span<const uint8_t>(out), std::span<uint8_t>(got), 500);
        (void)client({.mode = run_mode});
        const auto reply = Client::answer(std::span<const uint8_t>(out), 500);
        bench.verdict("never selected: stalled, no frame",
                      run.count == 0u && run.end == Client::RunEnd::stalled && reply.end == Client::RunEnd::stalled);
        got = {};
        (void)client({.mode = run_mode, .drive_output = false});
        spins = clocks(run_mode, Size::bits8, false, 2u * 16u);
        hand_.selects = false;
        Select::clear();
        run = Client::receive(std::span<uint8_t>(got), 2u * 40u * Desk::hand_cycles / C::poll_turn_cycles);
        bench.verdict("selected and the clock stops after two frames: two, and stalled",
                      run.count == 2u && run.end == Client::RunEnd::stalled && all_sent(got.data(), 2));
        Client::release();

        // With no select pad the select is SSI's, and nothing ends a run
        // but its count or its patience.
        got = {};
        bool ok = client<Padless>({.mode = run_mode, .nss = Nss::software});
        Padless::select(false);
        spins = clocks(run_mode, Size::bits8, false, halves(4, Size::bits8), false);
        const auto deaf = Padless::exchange(std::span<const uint8_t>(out), std::span<uint8_t>(got),
                                            spins / 2u);
        (void)hand_done();
        bench.verdict("no select pad, select(false): clocked and deaf, stalled with no frame",
                      ok && deaf.count == 0u && deaf.end == Padless::RunEnd::stalled);
        ok = client<Padless>({.mode = run_mode, .nss = Nss::software});
        Padless::select(true);
        spins = clocks(run_mode, Size::bits8, false, halves(4, Size::bits8), false);
        const auto heard = Padless::exchange(std::span<const uint8_t>(out), std::span<uint8_t>(got), spins);
        (void)hand_done();
        bench.verdict("select(true): four frames exact, and complete",
                      ok && heard.count == 4u && heard.end == Padless::RunEnd::complete && got == out);
        Padless::release();

        // An NSS named in the pins under the software select: the pad is the
        // program's, here an output that says high all along, and the client is
        // selected out of init().
        for (const bool both : {true, false}) {
            got = {};
            ok = client({.mode = run_mode, .nss = Nss::software});
            Select::set();
            Select::output(true);
            settle();
            spins = clocks(run_mode, Size::bits8, false, halves(4, Size::bits8), false);
            run = both ? Client::exchange(std::span<const uint8_t>(out), std::span<uint8_t>(got), spins)
                       : Client::answer(std::span<const uint8_t>(out), spins);
            ok = hand_done() && ok && run.count == 4u && run.end == Client::RunEnd::complete;
            for (uint8_t i = 0; i < 4u; ++i) {
                ok = ok && hand_.heard[i] == out[i];
            }
            bench.verdict(both ? "the software select, an NSS named and high: exchange(), four frames exact, complete"
                               : "...answer(): complete with its last answer written, all four exact",
                          ok && (!both || got == out));
        }
        Client::release();
        Select::clear();
        const bool low = wait([] { return !Select::read(); }, us(20));   // a wire that rings reads high at a look
        Select::set();
        settle();
        bench.verdict("...and release() leaves the program its output", low && Select::read());
        quiet();
    }

    struct Ear {
        volatile bool live = false;
        volatile uint8_t heard = 0;
        std::array<uint8_t, 4> frame{};
    };
    /// Read, then the next answer: an answer written before the read is lost
    /// on a CH32V006 (docs/wch/spi_v1.md).
    [[gnu::always_inline]] static void listen() {
        if ((Client::isr() & Statr::rxne) == 0u) {
            return;
        }
        const auto v = Client::poll();
        if (v && ear_.heard < ear_.frame.size()) {
            ear_.frame[ear_.heard] = static_cast<uint8_t>(*v);
            ear_.heard = static_cast<uint8_t>(ear_.heard + 1u);
            Client::write(static_cast<uint16_t>(0x80u + ear_.heard));
        }
    }

    static void client_vector() {
        auto& bench = Desk::bench;
        (void)client({.mode = run_mode});
        ear_.heard = 0;
        ear_.live = true;
        Client::enable(0x80u);
        Client::rxne_interrupt(true);
        (void)clocks(run_mode, Size::bits8, false, halves(4, Size::bits8));
        const bool over = hand_done();
        (void)wait([] { return ear_.heard == 4u; }, us(500));
        Client::rxne_interrupt(false);
        ear_.live = false;
        bool ok = over && ear_.heard == 4u;
        for (uint8_t i = 0; ok && i < 4u; ++i) {
            ok = ear_.frame[i] == 0x80u + i && hand_.heard[i] == 0x80u + i;
        }
        if (!ok) {
            say("heard ", ear_.heard, ", the hand read ", hex(static_cast<uint8_t>(hand_.heard[1])));
        }
        bench.verdict("its answers written in the vector, frame by frame", ok);

        (void)client({.mode = run_mode, .drive_output = false});
        Client::enable();
        (void)clocks(run_mode, Size::bits8, false, halves(3, Size::bits8));
        (void)hand_done();
        const bool up = Client::overrun();
        const auto kept = Client::poll();
        bench.verdict("three frames and no read: an overrun, the first kept", up && kept == sent(0));
        Client::clear_overrun();
        (void)clocks(run_mode, Size::bits8, false, halves(1, Size::bits8));
        (void)hand_done();
        bench.verdict("and heard again once it is cleared", !Client::overrun() && Client::poll() == sent(0));
        bench.verdict("selected() follows the pad", [] {
            const bool high = !Client::selected();
            Select::clear();
            settle();
            const bool low = Client::selected();
            Select::set();
            return high && low;
        }());
        Client::release();
        quiet();
    }

    // --- q: enables against the vector --------------------------------------------

    /// The vector drops RXNEIE as the frame lands, at every moment of a verb
    /// that writes another bit of the same register: neither undoes the other.
    static bool untorn(void (*move)(bool), uint32_t bit) {
        uint32_t torn = 0;
        const uint32_t frame = frame_cycles(Size::bits8, Rate::div64);
        for (uint32_t lead = 0; lead < 200u; ++lead) {
            const bool on = lead % 2u == 0u;
            S::flush_rx();
            dropping_ = true;
            const uint32_t t0 = Desk::cycles();
            S::data(0x5Au);
            S::rxne_interrupt(true);
            while (Desk::cycles() - t0 + lead < frame) {
            }
            move(on);
            (void)wait([] { return !dropping_; }, 4u * frame);
            const uint32_t now = S::regs().CTLR2;
            torn += dropping_ || (now & Ctlr2::rxneie) != 0u || ((now & bit) != 0u) != on ? 1u : 0u;
            S::rxne_interrupt(false);
            (void)came(Statr::bsy, false);
        }
        move(false);
        if (torn != 0u) {
            say(torn, " of 200 torn");
        }
        return torn == 0u;
    }

    static void enables() {
        auto& bench = Desk::bench;
        quiet();
        bool held = false;
        Line::take(held);
        (void)host({.clock = Rate::div64});
        bench.verdict("an enable moved as the vector drops its own: both stand",
                      untorn([](bool on) { S::error_interrupt(on); }, Ctlr2::errie));
        if constexpr (C::has_open_drain) {
            bench.verdict("ODEN the same", untorn([](bool on) { S::open_drain(on); }, Ctlr2::oden));
        }
        Line::give(held);
        quiet();
    }

    // --- r: the rates ---------------------------------------------------------------

    /// The longest the core is away from this loop: what an interrupt that is
    /// not the letter's costs, over a few entries of the timer.
    static uint32_t away() {
        uint32_t most = 0;
        const uint32_t from = Desk::cycles();
        uint32_t last = from;
        while (last - from < 3u * Desk::hand_cycles) {
            const uint32_t t = Desk::cycles();
            most = std::max(most, t - last);
            last = t;
        }
        return most;
    }

    template <typename Task>
    static uint32_t time_of(const typename Task::Request& r) {
        ends_ = 0;
        const uint32_t t0 = Desk::cycles();
        if (!Task::start(r)) {
            (void)wait([] { return ends_ != 0u; }, 2u * r.len * frame_cycles(r.bits, r.clock) + us(100));
        }
        return Desk::cycles() - t0;
    }

    /// The eight rates, by the difference of two requests that differ by
    /// `more` frames, so a request's own cost is out of it. `held` is the
    /// frame, in cycles, from which on the clock must not pause between two.
    template <typename Task>
    static bool never_faster(const char* name, SpiEngine e, bool reads, uint32_t held) {
        const uint16_t more = reads ? 12 : 256;
        bool ok = true;
        for (uint8_t code = 0; code < 8u; ++code) {
            const Rate c = static_cast<Rate>(code);
            auto r = request<Task>(shapes[0], SpiMode::mode0, Size::bits8, 16, c, e);
            r.tx = {};
            if (!reads) {
                r.rx = {};
            }
            (void)time_of<Task>(r);
            const uint32_t gone = away();
            const uint32_t fewer = time_of<Task>(r);
            r.len = static_cast<uint16_t>(16u + more);
            const uint32_t took = time_of<Task>(r) - fewer;
            const uint32_t frame = frame_cycles(Size::bits8, c);
            const uint32_t wire = more * frame;
            say(name, " at /", 2u << code, ": ", took / more, " cycles a frame, the wire's ", frame);
            // Each of the two requests is stamped after its end by at most
            // one absence of the core. A pause inside is one more for each
            // entry of the timer, where the loop feeds the shifter.
            const uint32_t slack = 2u * gone + 2u * look_cycles();
            ok &= took + slack >= wire;
            ok &= frame < held || took <= wire + slack + (took / Desk::hand_cycles + 1u) * gone;
            // The line said is sent before the next rate is timed.
            pause(us(Desk::line_us));
        }
        return ok;
    }

    static void rates() {
        auto& bench = Desk::bench;
        (void)up<Host>();
        bench.verdict("written in the loop: no rate faster than its wire, the slow ones without a gap",
                      never_faster<Host>("written, in the loop", SpiEngine::polled, false, Desk::loop_cycles));
        bench.verdict("read in the loop: no rate faster than its wire",
                      never_faster<Host>("read, in the loop", SpiEngine::polled, true, ~0u));
        Host::release();
        if constexpr (engines) {
            (void)up<DmaHost>();
            bench.verdict("on the engines: the same, without a gap",
                          never_faster<DmaHost>("on the engines", SpiEngine::dma, false, Desk::beat_cycles));
            uint8_t wrong = 0;
            for (uint8_t code = 0; code < 8u; ++code) {
                const Rate c = static_cast<Rate>(code);
                auto r = request<DmaHost>(shapes[0], SpiMode::mode0, Size::bits8, 28, c, SpiEngine::dma);
                const bool exact = served(r) == spi_ok && std::equal(in_.begin(), in_.begin() + 28, out_.begin() + 4);
                if (!exact) {
                    say("round the wire at /", 2u << code, " not exact");
                }
                // Above the pads' class a rate is the wire's to carry, and
                // no sentence promises it over a jumper.
                wrong = static_cast<uint8_t>(wrong + (c >= Desk::exact_from && !exact ? 1u : 0u));
            }
            bench.verdict("round the wire on the engines, exact at the rates its pads are made for", wrong == 0u);
            DmaHost::release();
        }
        quiet();
    }

    // --- s: open drain -----------------------------------------------------------------

    static void open_drain() {
        auto& bench = Desk::bench;
        quiet();
        bool made = Host::init(Desk::clock, {.open_drain = true});
        hold<Miso>(true);
        settle();
        const auto r = request<Host>(shapes[0], SpiMode::mode0, Size::bits8, 7, Rate::div256, SpiEngine::polled);
        const SpiStart went = Host::start(r);
        made &= Host::open_drain() && S::open_drain();
        bench.verdict("MOSI open drain over MISO's pull at /256: exact",
                      made && went.status == spi_ok && std::equal(in_.begin(), in_.begin() + 7, out_.begin() + 4));
        wire_held(true);
        (void)Host::recover();
        bench.verdict("a recovery keeps it", S::open_drain());
        Host::release();
        quiet();
    }

    static constexpr uint8_t room = 16;
    alignas(4) static inline std::array<uint8_t, 2u * room + 4u> out_{};
    alignas(4) static inline std::array<uint8_t, 2u * room + 4u> in_{};
    static inline Hand hand_{};
    static inline Ear ear_{};
    static inline std::array<volatile uint8_t, 4> looks_{};   // command, data, the select up again, faults
    static inline volatile bool looking_ = false;
    static inline volatile bool dropping_ = false;
    static inline volatile bool catching_ = false;
    static inline volatile uint8_t caught_ = 0;
    static inline volatile uint8_t entries_ = 0;
    static inline volatile uint8_t ends_ = 0;
};

} // namespace brio
