/*
 * spi_v2_suite.hpp
 *
 * The test suite of ST's SPI / I2S block, version 2 (brio/st/spi_v2.hpp):
 * one set of letters for every chip that carries the block, and for its
 * model on a PC. It judges the driver against the block's description, the
 * manual's (RM0090 Rev 22 chapter 28) and the registers'
 * (brio/st/regs/spi_v2.hpp), and it judges nothing else: not the core that
 * runs it, not its compiler, not the chip around the block. So a chip runs
 * it once for the version, and a second chip with the same block needs it
 * only to prove its table. The I2S half is SpiV2I2sSuite
 * (test/st/spi_v2_i2s_suite.hpp), on the same wires.
 *
 * THE LINK is two instances of one chip on four wires, SCK, MISO, MOSI and
 * NSS, the first instance the host and the second the client. On a board
 * they are jumpers; on a PC they are SimPads::join(). A resistor on the
 * select's wire, up or down, is allowed: where a letter needs a level there
 * it drives the wire from the end that has nothing else to say, and never
 * asks a pad's own pull for it but where the pull is what it judges.
 *
 * THE DESK is the type the suite is a template over, everything that is not
 * the block:
 *
 *     struct Desk {
 *         using Chip = ...;                  // the chip's table of the block (SpiV2Chip)
 *         using Clock = ...;                 // the program's clock, running, and
 *         static constexpr Clock clock{};    // one object of it
 *         static constexpr uint8_t host = 1, client = 2;               // the instances
 *         static constexpr SpiV2Pins<Chip::PinSel> host_pins{...}, client_pins{...};   // all four pads each
 *         static constexpr Chip::PinSel dc{...};                       // a free pad, the host's D/C line
 *         static constexpr auto pull_up = ..., pull_down = ...;        // the family's words
 *         static constexpr Chip::PinSpeed speed = ...;                 // what the wires can carry,
 *         static constexpr SpiV2Clock fastest = SpiV2Clock::div4;      // and the host's rate both ends keep up with
 *         using HostTx = ..., HostRx = ..., ClientTx = ..., ClientRx = ...;   // DMA engines of half-words, or
 *                                                                             // Chip::NoEngine
 *         static constexpr SpiV2Clock dma_fastest = SpiV2Clock::div8;  // four engines keep up with it
 *         static uint32_t cycles();          // a counter at the core's clock, 32 bits, that
 *                                            // interrupts masked for long do not stop
 *         static void idle();                // one turn of a wait with no register in it
 *         static bool pending(Chip::Irq);    // the interrupt controller's pending bit
 *         static void clear_pending(Chip::Irq);
 *         using Console = ...;               // where print() goes
 *         static inline ... bench;           // a TestBench, or anything with its verdicts' verbs
 *     };
 *     using Suite = brio::SpiV2Suite<Desk>;
 *
 * and, each of them left out where the desk has none, for letters j and x:
 *
 *         static const uint8_t* refused_memory();   // an address dma_reaches() answers false for
 *         static const uint8_t* nowhere(bool source);   // one it does not refuse, where the controller's next
 *                                                       // read (or write) fails
 *         static void others(bool on);              // copies on other engines, without a pause
 *         static bool others_right();               // what they copied was exact
 *         static constexpr const char* others_share;   // what they have in common with the four engines, and
 *                                                      // what not: printed
 *
 * The program binds Suite::host_isr() to the host instance's vector,
 * Suite::client_isr() to the client's, Suite::dma_isr() to every engine's,
 * calls Suite::letters() once and drives the bench's menu.
 *
 * HOW A VERDICT STAYS INDEPENDENT OF THE CORE. The core is slower than the
 * wire in some images and on some chips, and the block holds one frame each
 * way, so no letter needs the core to be quick:
 *
 *  - an EXCHANGE IN STEP is as long as one likes at any rate: the suite is
 *    both ends, and writes a frame at the host only when its answer waits at
 *    the client and both have read the last;
 *  - a PAIR without a pause between its frames, and a client that must keep
 *    up from its interrupt, run at a rate chosen from the polling loop's
 *    cost, measured here (rate_of(), tempo());
 *  - a time is judged in cycles of the host's own bus clock turned into the
 *    counter's, within two turns of the polling loop that reads its ends;
 *  - what the core costs is printed and fails nothing.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <algorithm>
#include <array>
#include <optional>
#include <span>
#include <type_traits>

#include "kernel/borrowed.hpp"
#include "st/spi_v2.hpp"
#include "util/dma_owner.hpp"
#include "util/print.hpp"
#include "util/register.hpp"

#include "suite_tools.hpp"

namespace brio {

template <typename Desk>
class SpiV2Suite : SuiteTools<Desk> {
    using Tools = SuiteTools<Desk>;
    using Tools::pause;
    using Tools::say;
    using Tools::settle;
    using Tools::us;
    using Tools::wait;

    using C = typename Desk::Chip;
    using Regs = SpiV2Regs;
    using Cr1 = Regs::Cr1;
    using Cr2 = Regs::Cr2;
    using Sr = Regs::Sr;
    using Size = SpiV2DataSize;
    using Rate = SpiV2Clock;
    using Nss = SpiV2Nss;
    using Direction = SpiV2Direction;
    using Config = SpiV2Config;
    /// The two ends' resources.
    using H = SpiV2<C, Desk::host>;
    using P = SpiV2<C, Desk::client>;
    /// The tasks over them. The host without engines and the host with them
    /// are two tasks on one instance: each letter init()s the one it uses.
    using Host = SpiV2Host<C, Desk::host, Desk::host_pins>;
    using DmaHost = SpiV2Host<C, Desk::host, Desk::host_pins, typename Desk::HostTx, typename Desk::HostRx>;
    using Client = SpiV2Client<C, Desk::client, Desk::client_pins>;
    /// The same instance as a client that names no select pad: SSI alone selects it.
    static constexpr SpiV2Pins<typename C::PinSel> padless_pins{
        .sck = Desk::client_pins.sck, .miso = Desk::client_pins.miso, .mosi = Desk::client_pins.mosi};
    using Padless = SpiV2Client<C, Desk::client, padless_pins>;

    using HostSck = typename C::template Pad<Desk::host_pins.sck>;
    using HostMiso = typename C::template Pad<Desk::host_pins.miso>;
    using HostMosi = typename C::template Pad<Desk::host_pins.mosi>;
    using HostNss = typename C::template Pad<Desk::host_pins.nss>;
    using ClientSck = typename C::template Pad<Desk::client_pins.sck>;
    using ClientMiso = typename C::template Pad<Desk::client_pins.miso>;
    using ClientMosi = typename C::template Pad<Desk::client_pins.mosi>;
    using ClientNss = typename C::template Pad<Desk::client_pins.nss>;
    using DcPad = typename C::template Pad<Desk::dc>;
    /// Who holds each instance's interrupt line, and how many do.
    using HostLine = StLine<typename C::Chip, H::irq>;
    using ClientLine = StLine<typename C::Chip, P::irq>;

    static constexpr bool engines = Desk::HostTx::present;
    static_assert(engines == Desk::HostRx::present && engines == Desk::ClientTx::present &&
                      engines == Desk::ClientRx::present,
                  "the desk names all four DMA engines or none");
    static_assert(C::template engine_claimed<typename Desk::ClientTx,
                                             DmaOwner<DmaPeriph::spi, Desk::client, DmaSignal::tx>>());
    static_assert(C::template engine_claimed<typename Desk::ClientRx,
                                             DmaOwner<DmaPeriph::spi, Desk::client, DmaSignal::rx>>());
    static_assert(C::template engine_placed<Desk::client, typename Desk::ClientTx, true>() &&
                      C::template engine_placed<Desk::client, typename Desk::ClientRx, false>(),
                  "the desk's client engines sit where the client's requests arrive");

public:
    SpiV2Suite() = delete;

    static void letters() {
        auto& b = Desk::bench;
        b.letter('a', "the registers of every instance against their description, no wire", registers);
        b.letter('b', "the driver's verbs: what each writes, and what is refused", verbs);
        b.letter('c', "frames: four modes, both bit orders, 8 and 16 bits", frames);
        b.letter('d', "the eight rates, timed", rates);
        b.letter('e', "the select: the client's input, the mode fault, the hardware output", select);
        b.letter('f', "the checksum: 8 and 16 bits, both ends, and a wrong one", checksum);
        b.letter('g', "the TI protocol", ti);
        b.letter('h', "the overrun, and disable()", overrun);
        b.letter('i', "DMA: both ends on the engines, and the checksum there", dma);
        b.letter('j', "the host task: every shape of a request, a refusal, a stall", host_task);
        b.letter('k', "the client task: its three runs and how each ends", client_task);
        b.letter('l', "one-way links: receive only, and the single line", one_way);
        b.letter('m', "the host task between requests: the ceiling, the bit order, a second init", host_life);
        b.letter('n', "the interrupt line, source by source", interrupts);
        b.letter('s', "a request on the engines cut short, and the one after it", cut_short);
        b.letter('t', "the client task's verbs, frame by frame, and its answer line", client_verbs);
        b.letter('w', "a window cut in the middle of a frame", cut_window);
        b.letter('x', "the engines in trouble: an address out of reach, a starved one, other copies", trouble);
    }

    // ---- what the vectors run ------------------------------------------------------

    /// The host instance's vector: the pump of the client's letters, or the
    /// end of a request that lost a frame on the engines.
    static void host_isr() {
        if (pump_.live) {
            pump();
        } else if constexpr (engines) {
            if (DmaHost::error_isr()) {
                ends_ = ends_ + 1u;
            }
        }
    }
    /// The client instance's: the listener of the host's letters. The answer
    /// to the next frame goes in at the TXE of this one, a frame ahead.
    static void client_isr() {
        if (!ear_.live) {
            return;
        }
        const uint32_t up = Client::isr();
        if ((up & SpiV2Flag::txe) != 0u) {
            ear_.given = static_cast<uint16_t>(ear_.given + 1u);
            Client::write(word(End::client, ear_.given, Client::bits()));
        }
        if ((up & SpiV2Flag::rxne) != 0u) {
            if (const auto in = Client::poll()) {
                ear_.take(*in, DcPad::read());
            }
        }
    }
    /// Every DMA engine's.
    static void dma_isr() {
        if constexpr (engines) {
            if (!by_hand_) {
                if (DmaHost::dma_isr()) {
                    ends_ = ends_ + 1u;
                }
                return;
            }
            host_flags_ = static_cast<uint8_t>(host_flags_ | Desk::HostRx::service());
            client_flags_ = static_cast<uint8_t>(client_flags_ | Desk::ClientRx::service());
            host_flags_ = static_cast<uint8_t>(host_flags_ | (Desk::HostTx::service() & Desk::HostTx::flag_error));
            client_flags_ = static_cast<uint8_t>(client_flags_ | (Desk::ClientTx::service() & Desk::ClientTx::flag_error));
        }
    }

private:
    // =============================================================================
    // The instruments
    // =============================================================================

    enum class End : uint8_t { host, client };

    static constexpr uint8_t width(Size d) { return spi_v2_data_bits(d); }
    static constexpr const char* width_name(Size d) { return d == Size::bits8 ? "8 bits" : "16 bits"; }
    static constexpr std::array<Size, 2> sizes{Size::bits8, Size::bits16};
    static constexpr std::array<SpiMode, 4> modes{SpiMode::mode0, SpiMode::mode1, SpiMode::mode2, SpiMode::mode3};
    static constexpr std::array<const char*, 4> mode_name{"mode 0", "mode 1", "mode 2", "mode 3"};
    static constexpr std::array<const char*, 8> rate_name{"PCLK/2",  "PCLK/4",  "PCLK/8",   "PCLK/16",
                                                          "PCLK/32", "PCLK/64", "PCLK/128", "PCLK/256"};

    /// Frame `i` of what an end sends. Half of the bits move from one frame to
    /// another and the two ends' streams differ, so a frame repeated, lost,
    /// reversed, or read one bit out of place is a different number.
    static constexpr uint16_t word(End from, uint32_t i, Size d) {
        return static_cast<uint16_t>(Tools::word(i + (from == End::client ? 0x0001'0000UL : 0u)) &
                                     spi_v2_frame_mask(d));
    }

    /// A frame that is not what it should be, in the words a reader wants.
    static void differs(const char* where, uint32_t i, Size d, uint16_t got, uint16_t due) {
        say(where, " frame ", i, " of ", width(d), " bits: ", hex(got), " for ", hex(due));
    }

    // ---- time -----------------------------------------------------------------------

    /// Poll SR until a flag stands, or falls: whether it did within the
    /// driver's own bound for the slowest frame.
    template <typename S>
    static bool came(uint32_t flag, bool up = true, uint32_t looks = S::frame_spins) {
        for (; looks != 0u; --looks) {
            if (((S::status() & flag) != 0u) == up) {
                return true;
            }
        }
        return false;
    }
    /// What one turn of that loop costs this core, in the counter's cycles and
    /// rounded up: the resolution of every time below. The loop is asked for
    /// a flag that stays down.
    static uint32_t turn() {
        constexpr uint32_t looks = 256;
        const uint32_t t0 = Desk::cycles();
        (void)came<H>(Sr::udr, true, looks);
        return (Desk::cycles() - t0 + looks - 1u) / looks;
    }
    /// The counter's cycles in one cycle of the host's bus clock.
    static uint32_t bus() { return Desk::Clock::hz / C::template pclk_hz<Desk::host>(Desk::clock); }
    static uint32_t period_cycles(Rate c) { return (2u << static_cast<uint8_t>(c)) * bus(); }
    static uint32_t frame_cycles(Size d, Rate c) { return width(d) * period_cycles(c); }

    /// The fastest rate whose frame lasts `turns` turns of the polling loop
    /// or more on this core, no faster than the wires carry; nothing when even
    /// PCLK/256 is too fast.
    static std::optional<Rate> rate_of(Size d, uint32_t turns) {
        const uint32_t need = turns * turn();
        for (uint8_t code = static_cast<uint8_t>(Desk::fastest); code < 8u; ++code) {
            if (frame_cycles(d, static_cast<Rate>(code)) >= need) {
                return static_cast<Rate>(code);
            }
        }
        return {};
    }
    /// The rate for a client that answers from its interrupt. It is entered
    /// twice a frame, at TXE and at RXNE, some seven register accesses and
    /// the code around them each time, while the host's loop runs on the same
    /// core: forty turns hold them all.
    static std::optional<Rate> tempo() { return rate_of(Size::bits8, 40); }

    // ---- the link -------------------------------------------------------------------

    /// Both instances out of their reset line, clocked, every pad let go. The
    /// blocks first: a wire let go is an edge to a client that still runs.
    static void quiet() {
        fresh();
        pump_ = {};
        ear_ = {};
        ends_ = 0;
        HostSck::release();
        HostMiso::release();
        HostMosi::release();
        HostNss::release();
        ClientSck::release();
        ClientMiso::release();
        ClientMosi::release();
        ClientNss::release();
        DcPad::release();
    }
    static void fresh() {
        H::bus_clock(true);
        H::reset();
        P::bus_clock(true);
        P::reset();
    }
    /// The three signal wires handed to the blocks. A disabled host drives
    /// nothing, so its pad's pull holds the clock where the mode rests it:
    /// "the idle state of SCK must correspond to the polarity selected in the
    /// SPI_CR1 register (by pulling up SCK if CPOL=1 or pulling down SCK if
    /// CPOL=0)" (28.3.1).
    static void wires(bool sck_high) {
        HostSck::function(Desk::host_pins.sck.function,
                          {.pull = sck_high ? Desk::pull_up : Desk::pull_down, .speed = Desk::speed});
        HostMosi::function(Desk::host_pins.mosi.function, {.speed = Desk::speed});
        HostMiso::function(Desk::host_pins.miso.function);
        ClientSck::function(Desk::client_pins.sck.function);
        ClientMosi::function(Desk::client_pins.mosi.function);
        ClientMiso::function(Desk::client_pins.miso.function, {.speed = Desk::speed});
        settle();
    }
    static void wires(const Config& c) {
        wires(c.frame_format == SpiFrameFormat::motorola && spi_cpol(c.mode));
    }
    /// The client's half of a link's configuration, the host's given: selected
    /// by SSI, but where a letter is about the pad. TI has no SSI (28.5.1).
    static Config answering(Config c) {
        c.role = SpiRole::client;
        c.nss = c.frame_format == SpiFrameFormat::ti ? Nss::hardware_input : Nss::software;
        return c;
    }
    /// Both ends from their reset, configured, the client enabled first. The
    /// checksum's calculators start at zero from a CRCEN that rises, which a
    /// reset makes sure of.
    static bool link(const Config& host, const Config& client) {
        fresh();
        wires(host);
        if (!H::configure(host) || !P::configure(client)) {
            return false;
        }
        P::enable();
        H::enable();
        return true;
    }
    static bool link(const Config& host) { return link(host, answering(host)); }
    static void done() {
        (void)H::disable();
        (void)P::disable();
    }
    /// The host's wire at rest: BSY down after TXE (28.3.7), and the clock
    /// back at its level, which in the CPHA = 0 modes comes half a bit later.
    static bool at_rest(SpiMode m = SpiMode::mode0) {
        if (!came<H>(Sr::txe) || !came<H>(Sr::bsy, false)) {
            return false;
        }
        for (uint32_t looks = H::frame_spins; looks != 0u; --looks) {
            if (HostSck::read() == spi_cpol(m)) {
                return true;
            }
        }
        return false;
    }

    // ---- frames ----------------------------------------------------------------------

    /// Both ends' next frame read, and compared.
    static bool taken(Size host, Size client, uint32_t i) {
        const uint16_t back = came<H>(Sr::rxne) ? H::data(host) : uint16_t{0};
        const uint16_t in = came<P>(Sr::rxne) ? P::data(client) : uint16_t{0};
        if (in != word(End::host, i, host)) {
            differs("the client's", i, client, in, word(End::host, i, host));
            return false;
        }
        if (back != word(End::client, i, client)) {
            differs("the host's", i, host, back, word(End::client, i, client));
            return false;
        }
        return true;
    }
    /// `n` frames, one on the wire at a time, both ends served by this loop.
    /// The ends are configured and enabled; `answered` when the client holds
    /// its first answer already.
    static bool in_step(Size d, uint16_t n, uint16_t from = 0, bool answered = false) {
        for (uint16_t i = from; i < from + n; ++i) {
            if (!answered || i != from) {
                P::data(word(End::client, i, d));
            }
            H::data(word(End::host, i, d));
            if (!taken(d, d, i)) {
                return false;
            }
        }
        return true;
    }
    /// Two frames with no pause between them: the second goes in at both ends
    /// while the first is on the wire (28.3.5, "a continuous transmit stream"),
    /// so the frame must last some turns of this loop. BSY stays up over
    /// the seam (28.3.7).
    static bool pair(Size d) {
        P::data(word(End::client, 0, d));
        H::data(word(End::host, 0, d));
        const bool begun = came<H>(Sr::txe) && came<P>(Sr::txe);
        P::data(word(End::client, 1, d));
        H::data(word(End::host, 1, d));
        const bool first = taken(d, d, 0);
        const bool seam = H::busy() && !H::rx_ready();
        return begun && first && seam && taken(d, d, 1);
    }

    static uint32_t enables(uint32_t cr2) { return cr2 & (Cr2::txeie | Cr2::rxneie | Cr2::errie); }

    // =============================================================================
    // a - the registers
    // =============================================================================
    // Each instance's registers after the RCC's reset, and the bits that hold
    // what is written, against the description the driver is written over
    // (28.5). The enable bits stay down - SPE and I2SE would start the block,
    // CRCNEXT asks for a frame - and the select is held high by SSM and SSI
    // wherever MSTR is set, so no mode fault is staged. An instance that is
    // no I2S keeps its two registers out of the verdict: 28.5.8 gives them no
    // meaning there, and what they read is printed.

    static constexpr uint32_t left_down(uint16_t offset) {
        return offset == Cr1::reg.offset             ? Cr1::spe.mask | Cr1::crcnext.mask
               : offset == Regs::I2scfgr::reg.offset ? Regs::I2scfgr::i2se.mask
                                                     : 0u;
    }
    template <uint8_t n>
    static void registers_of() {
        using S = SpiV2<C, n>;
        static constexpr std::array<const char*, 8> name{"SPI1", "SPI2", "SPI3", "SPI4",
                                                         "SPI5", "SPI6", "SPI7", "SPI8"};
        auto& bench = Desk::bench;
        S::bus_clock(true);
        S::reset();
        auto* const block = reinterpret_cast<typename C::Word*>(&S::regs());
        const auto carried = [](const Register& r) {
            return S::has_i2s || (r.offset != Regs::I2scfgr::reg.offset && r.offset != Regs::I2spr::reg.offset);
        };
        if constexpr (!S::has_i2s) {
            say(name[n - 1u], " is no I2S: its I2SCFGR and I2SPR read ",
                hex(static_cast<uint16_t>(S::regs().I2SCFGR)), " and ", hex(static_cast<uint16_t>(S::regs().I2SPR)));
        }
        bool resets = true;
        bool holds = true;
        for (const Register& r : Regs::registers) {
            if (!carried(r) || r.offset == Regs::Dr::reg.offset) {
                continue;   // DR is two buffers, which hold nothing yet
            }
            const uint32_t v = block[r.offset / 4u];
            if (v != r.reset) {
                say(r.name, " after reset ", hex(v), " for ", hex(r.reset));
                resets = false;
            }
        }
        for (const Register& r : Regs::registers) {
            const uint32_t bits = r.bits(Access::rw) & ~left_down(r.offset);
            if (!carried(r) || bits == 0u) {
                continue;
            }
            block[r.offset / 4u] = bits;
            const uint32_t up = block[r.offset / 4u];
            block[r.offset / 4u] = 0;
            const uint32_t down = block[r.offset / 4u];
            block[r.offset / 4u] = r.reset;
            if (up != bits || down != 0u) {
                say(r.name, " wrote ", hex(bits), " read ", hex(up), ", wrote 0 read ", hex(down));
                holds = false;
            }
        }
        S::reset();
        bench.verdict(name[n - 1u], ": every register reads its reset value after the RCC's reset", resets);
        bench.verdict(name[n - 1u], ": every writable bit holds a one and a zero, no other bit moves", holds);
        S::bus_clock(false);
        bench.verdict(name[n - 1u], ": its clock gate reads as it was left", !S::bus_clock());
    }
    template <uint8_t n>
    static void each_instance() {
        if constexpr (C::template present<n>()) {
            registers_of<n>();
        }
        if constexpr (n < 8u) {
            each_instance<static_cast<uint8_t>(n + 1u)>();
        }
    }
    static void registers() {
        quiet();
        each_instance<1>();
        quiet();
    }

    // =============================================================================
    // b - the verbs
    // =============================================================================

    static void verbs() {
        auto& bench = Desk::bench;
        quiet();

        // What configure() puts in the registers, in the manual's own digits
        // (28.5.1, 28.5.2, 28.5.5), the last configuration's bits still there.
        struct Row {
            Config c;
            uint16_t cr1;
            uint16_t cr2;
            uint16_t poly;
        };
        static constexpr Row rows[] = {
            {{}, 0x031C, 0x0000, 0x0007},
            {{.mode = SpiMode::mode1, .clock = Rate::div2}, 0x0305, 0x0000, 0x0007},
            {{.mode = SpiMode::mode2, .clock = Rate::div256, .lsb_first = true}, 0x03BE, 0x0000, 0x0007},
            {{.mode = SpiMode::mode3, .bits = Size::bits16, .crc = true, .crc_polynomial = 0x1021}, 0x2B1F, 0x0000,
             0x1021},
            {{.clock = Rate::div4, .nss = Nss::hardware_output}, 0x000C, 0x0004, 0x1021},
            {{.nss = Nss::hardware_input, .direction = Direction::receive_only}, 0x041C, 0x0000, 0x1021},
            {{.direction = Direction::half_duplex_out, .dma_transmit = true}, 0xC31C, 0x0002, 0x1021},
            {{.direction = Direction::half_duplex_in, .dma_receive = true}, 0x831C, 0x0001, 0x1021},
            {{.role = SpiRole::client}, 0x0218, 0x0000, 0x1021},
            {{.role = SpiRole::client, .nss = Nss::hardware_input, .direction = Direction::receive_only}, 0x0418, 0x0000,
             0x1021},
            {{.role = SpiRole::client, .nss = Nss::hardware_input, .direction = Direction::half_duplex_out, .crc = true},
             0xE018, 0x0000, 0x0007},
        };
        bool wrote = true;
        for (const Row& r : rows) {
            const bool took = H::configure(r.c);
            wrote = holds(took, r.cr1, r.cr2) && H::crc_polynomial() == r.poly && wrote;
        }
        bench.verdict("configure() writes CR1, CR2 and CRCPR as 28.5.1, 28.5.2 and 28.5.5 code them", wrote);

        if constexpr (C::has_ti_format) {
            const bool took = H::configure({.nss = Nss::hardware_output, .frame_format = SpiFrameFormat::ti});
            bench.verdict("...and the TI protocol", holds(took, 0x001C, 0x0014));
        } else {
            H::reset();
            const bool took = H::configure({.nss = Nss::hardware_output, .frame_format = SpiFrameFormat::ti});
            bench.verdict("a block without the TI protocol refuses it, nothing written", holds(!took, 0, 0));
        }

        // The verbs that move one thing: from every bit up but SPE, CRCNEXT
        // and what would start the block, and from every bit down.
        struct Verb {
            const char* name;
            void (*verb)(bool);
            uint16_t cr1;   ///< the bits it owns
            uint16_t cr2;
        };
        static constexpr Verb owns[] = {
            {"bidirectional_output()", [](bool on) { H::bidirectional_output(on); }, 0x4000, 0},
            {"software_select()", [](bool on) { H::software_select(!on); }, 0x0100, 0},
            {"crc_enable()", [](bool on) { (void)H::crc_enable(on); }, 0x2000, 0},
            {"nss_output()", [](bool on) { H::nss_output(on); }, 0, 0x0004},
            {"dma_requests(both)", [](bool on) { H::dma_requests(on, on); }, 0, 0x0003},
            {"dma_transmit()", [](bool on) { H::dma_transmit(on); }, 0, 0x0002},
            {"dma_receive()", [](bool on) { H::dma_receive(on); }, 0, 0x0001},
            {"engine_requests(both)", [](bool on) { H::engine_requests(on, on); }, 0, 0x0023},
            {"rxne_interrupt()", [](bool on) { H::rxne_interrupt(on); }, 0, 0x0040},
            {"txe_interrupt()", [](bool on) { H::txe_interrupt(on); }, 0, 0x0080},
            {"error_interrupt()", [](bool on) { H::error_interrupt(on); }, 0, 0x0020},
        };
        // On a client, BIDIMODE down: nothing here starts a clock.
        constexpr uint16_t up_cr1 = 0x6FBB;
        constexpr uint16_t up_cr2 = 0x00F7;
        C::Interrupts::disable(H::irq);
        bool own = true;
        for (const Verb& v : owns) {
            H::reset();
            v.verb(true);
            bool ok = holds(true, v.cr1, v.cr2);
            H::regs().CR1 = up_cr1;
            H::regs().CR2 = up_cr2;
            v.verb(false);
            ok = holds(true, static_cast<uint16_t>(up_cr1 & ~v.cr1), static_cast<uint16_t>(up_cr2 & ~v.cr2)) && ok;
            if (!ok) {
                say("  that was ", v.name);
            }
            own = own && ok;
        }
        H::reset();
        H::engine_requests(false, true);
        own = holds(true, 0, 0x0021) && own;
        H::engine_requests(true, false);
        own = holds(true, 0, 0x0022) && own;
        H::dma_requests(false, true);
        own = holds(true, 0, 0x0021) && own;
        H::reset();
        bench.verdict("each verb that moves one thing moves its own bits, up and down, and no other", own);

        (void)H::configure({.mode = SpiMode::mode3, .direction = Direction::half_duplex_out, .crc = true});
        bool told = H::bidirectional() && H::crc_enabled() && !H::software_selected() && !H::nss_output() &&
                    !H::master_receive_only() && !H::enabled() && !H::crc_next_pending() && !H::rxne_interrupt();
        H::bidirectional_output(false);
        H::nss_output(true);
        H::rxne_interrupt(true);
        told = told && H::master_receive_only() && H::nss_output() && H::rxne_interrupt();
        H::rxne_interrupt(false);
        (void)H::configure({.direction = Direction::receive_only});
        told = told && H::master_receive_only() && !H::bidirectional() && !H::crc_enabled();
        (void)H::configure({.role = SpiRole::client, .direction = Direction::receive_only});
        told = told && !H::master_receive_only() && H::software_selected();
        bench.verdict("every question a verb answers is answered from the registers", told);

        // What the chapter and the errata forbid is refused before a store.
        (void)H::configure({.mode = SpiMode::mode1, .bits = Size::bits16});
        const uint32_t held1 = H::regs().CR1;
        const uint32_t held2 = H::regs().CR2;
        bool refused = !H::configure({.crc = true, .crc_polynomial = 0x0006}) &&
                       !H::configure({.crc = true, .crc_polynomial = 0}) &&
                       !H::configure({.role = SpiRole::client, .nss = Nss::hardware_output}) &&
                       !H::configure({.lsb_first = true, .nss = Nss::hardware_output,
                                      .frame_format = SpiFrameFormat::ti}) &&
                       !H::configure({.nss = Nss::software, .frame_format = SpiFrameFormat::ti}) &&
                       !H::crc_polynomial(0x8004);
        bench.verdict("a configuration the chapter or its errata forbid is refused, and nothing is written",
                      refused && H::regs().CR1 == held1 && H::regs().CR2 == held2 && H::crc_polynomial() == 0x0007u);

        const bool given = H::crc_polynomial(0x1021) && H::crc_polynomial() == 0x1021u;
        H::enable();
        refused = !H::crc_enable(true) && !H::crc_enable(false) && !H::crc_polynomial(0x0007);
        bench.verdict("with SPE up the checksum's enable and its polynomial are refused",
                      given && refused && H::enabled() && !H::crc_enabled() && H::crc_polynomial() == 0x1021u);

        // A configuration over a block that runs takes SPE down with it, and
        // the interrupt enables are not its business.
        H::error_interrupt(true);
        const bool over = H::configure({.clock = Rate::div8});
        bench.verdict("configure() leaves SPE down and the interrupt enables as they were", holds(over, 0x0314, 0x0020));

        // The errata's "anticipated communication": from a receiving client
        // MSTR starts the clock with SPE down. The way there is through the
        // block's reset, whose witness is CRCPR - a configuration without a
        // checksum does not write it - and then no clock and no frame may come:
        // four frames' time at PCLK/16 are given to them.
        bool pulsed = true;
        bool still = true;
        wires(false);
        for (const Direction d : {Direction::receive_only, Direction::half_duplex_in}) {
            (void)H::configure({.role = SpiRole::client, .direction = d});
            (void)H::crc_polynomial(0x1021);
            pulsed = H::configure({}) && H::crc_polynomial() == 0x0007u && holds(true, 0x031C, 0x0020) && pulsed;
            const uint32_t t0 = Desk::cycles();
            while (Desk::cycles() - t0 < 4u * frame_cycles(Size::bits8, Rate::div16)) {
                still = !HostSck::read() && still;
            }
            still = !H::rx_ready() && still;
        }
        (void)H::configure({.role = SpiRole::client});
        (void)H::crc_polynomial(0x1021);
        const bool spared = H::configure({}) && H::crc_polynomial() == 0x1021u;
        bench.verdict("a receiving client becomes a host through the block's reset, the enables kept", pulsed);
        bench.verdict("...and no clock starts with it, SPE being down", still);
        bench.verdict("...and a client that sends needs none", spared);
        quiet();
    }
    /// Whether CR1 and CR2 hold these values, `took` being the verb's answer.
    static bool holds(bool took, uint16_t cr1, uint16_t cr2) {
        const uint32_t is1 = H::regs().CR1;
        const uint32_t is2 = H::regs().CR2;
        if (!took || is1 != cr1 || is2 != cr2) {
            say("answered ", took, ", CR1 ", hex(is1), " for ", hex(cr1), ", CR2 ", hex(is2), " for ", hex(cr2));
            return false;
        }
        return true;
    }

    // =============================================================================
    // c - frames
    // =============================================================================
    // 28.3.1: four clock modes, two bit orders, two sizes. Three frames one at
    // a time at the fastest rate the wires carry, and a pair with no pause at a
    // rate this core serves.

    static void frames() {
        auto& bench = Desk::bench;
        quiet();
        for (const Size d : sizes) {
            const auto steady = rate_of(d, 16);
            if (!steady) {
                bench.skip("two frames without a pause: this core cannot serve them even at PCLK/256");
            }
            for (const bool lsb : {false, true}) {
                bool ok = true;
                for (const SpiMode m : modes) {
                    Config c{.mode = m, .clock = Desk::fastest, .bits = d, .lsb_first = lsb};
                    ok = link(c) && in_step(d, 3) && ok;
                    done();
                    if (steady) {
                        c.clock = *steady;
                        typename C::Guard guard;   // a handler of the program's could outlast a frame
                        ok = link(c) && pair(d) && ok;
                        done();
                    }
                    if (!ok) {
                        say("  that was in ", mode_name[static_cast<uint8_t>(m)]);
                        break;
                    }
                }
                bench.verdict(width_name(d), lsb ? ", LSB first: the four modes exact both ways"
                                                 : ", MSB first: the four modes exact both ways", ok);
            }
        }

        // The two ends disagree on the order: every frame arrives reversed,
        // which is what shows that LSBFIRST is on the wire and not in both.
        bool mirrored = true;
        for (const Size d : sizes) {
            const Config c{.clock = Desk::fastest, .bits = d};
            Config other = answering(c);
            other.lsb_first = true;
            mirrored = link(c, other) && mirrored;
            P::data(word(End::client, 0, d));
            H::data(word(End::host, 0, d));
            const uint16_t back = came<H>(Sr::rxne) ? H::data(d) : uint16_t{0};
            const uint16_t in = came<P>(Sr::rxne) ? P::data(d) : uint16_t{0};
            done();
            mirrored = mirrored && in == reversed(word(End::host, 0, d), width(d)) &&
                       back == reversed(word(End::client, 0, d), width(d));
        }
        bench.verdict("ends that disagree on the bit order read each other's frames reversed", mirrored);

        // "For an 8-bit data frame ... only the LSB of the register
        // (SPI_DR[7:0]) is used", and the rest reads as zero (28.5.4).
        const Config eight{.clock = Desk::fastest};
        bool ok = link(eight);
        P::data(0xA55A);
        H::data(0xC33C);
        ok = came<H>(Sr::rxne) && came<P>(Sr::rxne) && ok;
        const uint16_t back = H::data();
        const uint16_t in = P::data();
        done();
        bench.verdict("a frame of 8 bits is the low byte of what is written, and reads with zeros above it",
                      ok && back == 0x005Au && in == 0x003Cu);
        quiet();
    }
    static constexpr uint16_t reversed(uint16_t v, uint8_t bits) {
        uint16_t r = 0;
        for (uint8_t i = 0; i < bits; ++i) {
            r = static_cast<uint16_t>(r << 1 | ((v >> i) & 1u));
        }
        return r;
    }

    // =============================================================================
    // d - the rates
    // =============================================================================
    // 28.5.1: SCK is the instance's bus clock over 2^(BR + 1). A receive-only
    // host clocks by itself with no pause from its enable on (28.3.8), so from
    // its first RXNE to its last there are whole frames and nothing else, each
    // end read by a polling loop that is late by a turn at the most. Where a
    // frame is too short for this core to take each, one frame of 16 bits
    // is timed against one of 8: eight bit times more, from the store to RXNE,
    // and a period of the generator, whose phase at the store is not told.

    static uint32_t stream_time(uint8_t n) {
        typename C::Guard guard;   // nothing but the wire between the two readings
        H::enable();
        (void)came<H>(Sr::rxne);
        const uint32_t t0 = Desk::cycles();
        for (uint8_t i = 0; i < n; ++i) {
            (void)H::data();
            (void)came<H>(Sr::rxne);
        }
        return Desk::cycles() - t0;
    }
    static uint32_t frame_time(Size d, Rate clock) {
        (void)link({.clock = clock, .bits = d});
        typename C::Guard guard;
        const uint32_t t0 = Desk::cycles();
        H::data(0);
        (void)came<H>(Sr::rxne);
        const uint32_t took = Desk::cycles() - t0;
        (void)at_rest();
        return took;
    }

    static void rates() {
        auto& bench = Desk::bench;
        quiet();
        const uint32_t look = turn();
        const int32_t resolution = static_cast<int32_t>(2u * look);
        say("a turn of the polling loop costs ", look, " cycles, the host's bus clock is ", bus(), " of them");
        for (uint8_t code = 0; code < 8u; ++code) {
            const Rate clock = static_cast<Rate>(code);
            if (frame_cycles(Size::bits8, clock) >= 8u * look) {
                constexpr uint8_t n = 6;
                for (const Size d : sizes) {
                    fresh();
                    wires(false);
                    (void)H::configure({.clock = clock, .bits = d, .direction = Direction::receive_only});
                    const uint32_t took = stream_time(n);
                    (void)H::disable();
                    const int32_t due = static_cast<int32_t>(n * frame_cycles(d, clock));
                    bench.within(rate_name[code], static_cast<int32_t>(took), due - resolution, due + resolution,
                                 d == Size::bits8 ? "cycles for six frames of 8 bits" : "cycles for six frames of 16 bits");
                }
            } else {
                const uint32_t eight = frame_time(Size::bits8, clock);
                const uint32_t sixteen = frame_time(Size::bits16, clock);
                const int32_t due = static_cast<int32_t>(8u * period_cycles(clock));
                const int32_t loose = resolution + static_cast<int32_t>(period_cycles(clock));
                bench.within(rate_name[code], static_cast<int32_t>(sixteen - eight), due - loose, due + loose,
                             "cycles from a frame of 8 bits to one of 16");
            }
            if (code >= static_cast<uint8_t>(Desk::fastest)) {
                bool ok = true;
                for (const Size d : sizes) {
                    ok = link({.clock = clock, .bits = d}) && in_step(d, 3) && ok;
                    done();
                }
                bench.verdict(rate_name[code], ": three frames of each size exact both ways", ok);
            }
        }
        quiet();
    }

    // =============================================================================
    // e - the select
    // =============================================================================

    static void select() {
        auto& bench = Desk::bench;
        const Config c{.clock = Desk::fastest};

        // The client's input (28.3.1): deselected it hears nothing and keeps
        // its answer; selected, that answer is the first.
        quiet();
        HostNss::output(true);
        ClientNss::function(Desk::client_pins.nss.function);
        Config by_pad = answering(c);
        by_pad.nss = Nss::hardware_input;
        (void)link(c, by_pad);
        P::data(word(End::client, 0, c.bits));
        bool deaf = true;
        for (uint8_t i = 0; i < 3u; ++i) {
            H::data(word(End::client, 20u + i, c.bits));   // another stream, to nobody
            deaf = came<H>(Sr::rxne) && deaf;
            (void)H::data();
        }
        (void)at_rest();
        settle();
        deaf = deaf && !P::rx_ready() && !P::tx_empty();
        HostNss::clear();
        settle();
        const bool heard = in_step(c.bits, 3, 0, true);
        (void)at_rest();
        HostNss::set();
        done();
        bench.verdict("a client whose select is high hears none of three frames and keeps its answer", deaf);
        bench.verdict("the select low, the next three cross, its first answer first", heard);

        // A master whose select input falls (28.3.10): out of the bus at once,
        // and held out until the flag is cleared. The far end's pad drives the
        // wire.
        quiet();
        ClientNss::output(true);
        HostNss::function(Desk::host_pins.nss.function);
        settle();
        Config watching = c;
        watching.nss = Nss::hardware_input;
        (void)H::configure(watching);
        H::enable();
        settle();
        bench.verdict("a master with its select pad high runs", H::enabled() && !H::mode_fault());
        ClientNss::clear();
        settle();
        faulted("the select pad low under a master", [] {
            ClientNss::set();
            settle();
        });
        ClientNss::release();

        quiet();
        (void)H::configure(c);
        H::enable();
        H::software_select(true);
        settle();
        faulted("SSI low under a master", [] { H::software_select(false); });

        // The sequence is the verb's own, both steps of it: here nothing has
        // read SR since the fault.
        quiet();
        (void)H::configure(c);
        H::enable();
        H::software_select(true);
        settle();
        H::software_select(false);
        const bool alone = H::clear_mode_fault();
        bench.verdict("clear_mode_fault() with SR never read before it: MODF down, and MSTR takes again",
                      alone && becomes_master());

        // The hardware output, seen at the far end of the wire: "the NSS signal
        // is driven low when the master starts the communication and is kept low
        // until the SPI is disabled" (28.3.1). A pull-up, the pad's and any on
        // the board, holds it while nobody drives. Whether it falls with SPE
        // already is printed.
        quiet();
        HostNss::function(Desk::host_pins.nss.function, {.pull = Desk::pull_up, .speed = Desk::speed});
        ClientNss::function(Desk::client_pins.nss.function, {.pull = Desk::pull_up});
        settle();
        const bool before = ClientNss::read();
        if (!before) {
            bench.skip("SSOE: a resistor on the select's wire holds it low against the pads' pull-ups");
        } else {
            Config framing = c;
            framing.nss = Nss::hardware_output;
            fresh();
            wires(framing);
            (void)H::configure(framing);
            (void)P::configure(by_pad);
            P::enable();
            P::data(word(End::client, 0, c.bits));
            H::enable();
            settle();
            const bool with_spe = !ClientNss::read();
            const bool exact = in_step(c.bits, 3, 0, true);
            (void)at_rest();
            const bool still_low = !ClientNss::read();
            (void)H::disable();
            settle();
            const bool after = ClientNss::read();
            (void)P::disable();
            say("SSOE: the select falls ", with_spe ? "with SPE" : "with the first frame");
            bench.verdict("SSOE: the select is low past the last frame and rises with the disable", still_low && after);
            bench.verdict("and frames a link that is exact", exact);
        }
        quiet();
    }
    /// MSTR written and read back.
    static bool becomes_master() {
        H::regs().CR1 = H::regs().CR1 | Cr1::mstr;
        return (H::regs().CR1 & Cr1::mstr) != 0u;
    }
    /// A fault just staged under an enabled master: what it did, whether it
    /// holds, and the way back once `let_go` has raised the select. SR is not
    /// read before the write that tries MSTR: a read and then a write are the
    /// sequence that clears the flag.
    template <typename LetGo>
    static void faulted(const char* name, LetGo let_go) {
        const bool out = (H::regs().CR1 & (Cr1::spe | Cr1::mstr)) == 0u;
        const bool held = !becomes_master();
        const bool flag = H::mode_fault();
        let_go();
        const bool cleared = H::clear_mode_fault() && becomes_master();
        const Config c{.clock = Desk::fastest};
        const bool runs = link(c) && in_step(c.bits, 3);
        done();
        Desk::bench.verdict(name, ": MODF, SPE and MSTR down, and MSTR held down while the flag stands",
                            flag && out && held);
        Desk::bench.verdict(name, " let go: the sequence clears MODF, and the link runs", cleared && runs);
    }

    // =============================================================================
    // f - the checksum
    // =============================================================================
    // 28.3.6, by the core: CRCNEXT behind the last data frame, one frame more
    // on the wire, 8 bits of checksum for frames of 8 and 16 for frames of 16.
    // The letter runs at PCLK/256, where a frame of eight bits lasts 2048
    // cycles of the bus.

    /// The manual's principle done bit by bit: the polynomial on each bit, in
    /// the order the wire carries them, from zero.
    static constexpr uint16_t crc_of(uint16_t crc, uint16_t frame, uint8_t bits, bool lsb_first, uint16_t polynomial) {
        for (uint8_t k = 0; k < bits; ++k) {
            const uint8_t at = lsb_first ? k : static_cast<uint8_t>(bits - 1u - k);
            const bool feedback = (((frame >> at) ^ (crc >> (bits - 1u))) & 1u) != 0u;
            crc = static_cast<uint16_t>(crc << 1 ^ (feedback ? polynomial : 0u));
            crc = static_cast<uint16_t>(bits == 8u ? crc & 0xFFu : crc);
        }
        return crc;
    }
    // CRC-8 with 0x07 from zero, over "123456789"; and CRC-16 with 0x1021 from
    // zero over the same digits and one more, two a frame.
    static_assert([] {
        uint16_t crc = 0;
        for (uint8_t c = '1'; c <= '9'; ++c) {
            crc = crc_of(crc, c, 8, false, 0x07);
        }
        return crc;
    }() == 0xF4u, "the catalogued check value");
    static_assert([] {
        uint16_t crc = 0;
        for (const uint16_t w : {0x3132, 0x3334, 0x3536, 0x3738}) {
            crc = crc_of(crc, w, 16, false, 0x1021);
        }
        for (uint8_t k = 0; k < 8u; ++k) {   // the last digit, half a frame
            const bool feedback = (((0x39u >> (7u - k)) ^ (crc >> 15)) & 1u) != 0u;
            crc = static_cast<uint16_t>(crc << 1 ^ (feedback ? 0x1021u : 0u));
        }
        return crc;
    }() == 0x31C3u, "the catalogued check value");

    static bool too_slow_for_crc_next() { return 8u * turn() > frame_cycles(Size::bits8, Rate::div256); }

    struct Checked {
        bool data = false;       ///< every data frame exact at both ends
        bool registers = false;  ///< the calculators at both ends read the reference
        bool frame = false;      ///< the checksum that arrived is the reference's
        bool error_host = false;
        bool error_client = false;
    };
    static Checked summed(const Config& c, uint16_t client_polynomial, uint16_t n) {
        Checked k;
        Config p = answering(c);
        p.crc_polynomial = client_polynomial;
        if (!link(c, p)) {
            return k;
        }
        const Size d = c.bits;
        const uint16_t last = static_cast<uint16_t>(n - 1u);
        k.data = in_step(d, last);
        {
            typename C::Guard guard;   // CRCNEXT belongs to the frame it is written under
            P::data(word(End::client, last, d));
            P::crc_next();
            H::data(word(End::host, last, d));
            H::crc_next();
            k.data = taken(d, d, last) && k.data;
        }
        uint16_t from_host = 0;
        uint16_t from_client = 0;
        for (uint16_t i = 0; i < n; ++i) {
            from_host = crc_of(from_host, word(End::host, i, d), width(d), c.lsb_first, c.crc_polynomial);
            from_client = crc_of(from_client, word(End::client, i, d), width(d), c.lsb_first, client_polynomial);
        }
        // The checksum lands in DR like a frame, and reading it clears RXNE.
        const bool arrived = came<H>(Sr::rxne) && came<P>(Sr::rxne);
        const uint16_t at_host = H::data(d);
        const uint16_t at_client = P::data(d);
        k.frame = arrived && at_host == from_client && at_client == from_host;
        (void)at_rest(c.mode);
        k.error_host = H::crc_error();
        k.error_client = P::crc_error();
        k.registers = H::tx_crc() == from_host && P::tx_crc() == from_client;
        if (client_polynomial == c.crc_polynomial) {
            k.registers = k.registers && H::rx_crc() == from_client && P::rx_crc() == from_host;
        }
        if (!k.frame || !k.registers) {
            say("due ", hex(from_host), " and ", hex(from_client), ", arrived ", hex(at_client), " and ", hex(at_host),
                ", TXCRCR ", hex(H::tx_crc()), " and ", hex(P::tx_crc()), ", RXCRCR ", hex(H::rx_crc()), " and ",
                hex(P::rx_crc()));
        }
        return k;
    }

    static void checksum() {
        auto& bench = Desk::bench;
        quiet();
        if (too_slow_for_crc_next()) {
            bench.skip_rest("this core cannot set CRCNEXT within a frame of 2048 bus cycles");
            return;
        }
        struct Row {
            const char* name;
            Size bits;
            uint16_t polynomial;
            bool lsb_first;
            SpiMode mode;
        };
        static constexpr Row rows[] = {
            {"8-bit frames, 0x07", Size::bits8, 0x0007, false, SpiMode::mode0},
            {"8-bit frames, 0x1D, LSB first", Size::bits8, 0x001D, true, SpiMode::mode3},
            {"16-bit frames, 0x8005", Size::bits16, 0x8005, false, SpiMode::mode1},
            {"16-bit frames, 0x1021, LSB first", Size::bits16, 0x1021, true, SpiMode::mode2},
        };
        for (const Row& r : rows) {
            const Config c{.mode = r.mode, .clock = Rate::div256, .bits = r.bits, .lsb_first = r.lsb_first, .crc = true,
                           .crc_polynomial = r.polynomial};
            const Checked k = summed(c, r.polynomial, 6);
            // CRCEN down and up again, the block disabled, clears both
            // registers (28.3.6), and the next frame starts a sum of its own.
            done();
            bool again = H::crc_enable(false) && H::crc_enable(true) && P::crc_enable(false) && P::crc_enable(true) &&
                         H::tx_crc() == 0u && H::rx_crc() == 0u && P::tx_crc() == 0u && P::rx_crc() == 0u;
            P::enable();
            H::enable();
            again = in_step(r.bits, 1, 40) && at_rest(r.mode) && again;
            again = again &&
                    H::tx_crc() == crc_of(0, word(End::host, 40, r.bits), width(r.bits), r.lsb_first, r.polynomial);
            done();
            bench.verdict(r.name, ": six frames, the two registers at both ends and the frame on the wire",
                          k.data && k.registers && k.frame && !k.error_host && !k.error_client);
            bench.verdict(r.name, ": CRCEN down and up starts the sum again", again);
        }
        const Checked k = summed({.clock = Rate::div256, .crc = true}, 0x0009, 4);
        const bool standing = H::crc_error() && P::crc_error();
        H::clear_crc_error();
        P::clear_crc_error();
        bench.verdict("ends with two polynomials: the data exact, CRCERR at both, cleared by a zero",
                      k.data && k.error_host && k.error_client && standing && !H::crc_error() && !P::crc_error());
        done();
        // The same configuration again over the sums of a message, no reset between.
        const Config c{.clock = Rate::div256, .crc = true};
        const Checked before = summed(c, c.crc_polynomial, 4);
        const bool held = H::tx_crc() != 0u && P::rx_crc() != 0u;
        done();
        const bool anew = H::configure(c) && P::configure(answering(c));
        bench.verdict("configure() over a block that holds two sums starts both from zero",
                      before.registers && held && anew && H::tx_crc() == 0u && H::rx_crc() == 0u && P::tx_crc() == 0u &&
                          P::rx_crc() == 0u);
        quiet();
    }

    // =============================================================================
    // g - the TI protocol
    // =============================================================================
    // 28.3.1: both selects are the block's, a pulse over the last bit of the
    // frame before.

    static void ti() {
        auto& bench = Desk::bench;
        if constexpr (!C::has_ti_format) {
            bench.skip_rest("this block has no TI protocol");
        } else {
            quiet();
            const auto selects = [] {
                HostNss::function(Desk::host_pins.nss.function, {.speed = Desk::speed});
                ClientNss::function(Desk::client_pins.nss.function);
            };
            selects();
            for (const Size d : sizes) {
                const auto steady = rate_of(d, 16);
                if (!steady) {
                    bench.skip("two frames without a pause: this core cannot serve them even at PCLK/256");
                }
                bool ok = true;
                for (uint8_t code = static_cast<uint8_t>(Desk::fastest); ok && code < 8u; ++code) {
                    const Config c{.clock = static_cast<Rate>(code), .bits = d, .nss = Nss::hardware_output,
                                   .frame_format = SpiFrameFormat::ti};
                    ok = link(c) && in_step(d, 3) && !P::frame_error();
                    done();
                    if (steady && code >= static_cast<uint8_t>(*steady)) {
                        typename C::Guard guard;
                        ok = link(c) && pair(d) && !P::frame_error() && ok;
                        done();
                    }
                }
                bench.verdict(width_name(d), ": frames alone and without a pause, exact at every rate, no FRE", ok);
            }

            // "The TIFRFE bit is set when an NSS pulse occurs during an ongoing
            // communication when the SPI is operating in slave mode" (28.3.10):
            // the host's frames are of eight bits and the client's of sixteen,
            // so the pulse before the host's second is in the middle of the
            // client's one. A read of SR clears the flag, so each look at it is
            // the only one of its round.
            C::Interrupts::disable(P::irq);
            const Config c{.clock = Rate::div64, .nss = Nss::hardware_output, .frame_format = SpiFrameFormat::ti};
            Config longer = answering(c);
            longer.bits = Size::bits16;
            const auto misplaced = [&] {
                const bool taken = link(c, longer);
                P::error_interrupt(true);
                settle();
                Desk::clear_pending(P::irq);
                bool ran = taken;
                for (uint8_t i = 0; i < 2u; ++i) {
                    H::data(word(End::host, i, c.bits));
                    ran = came<H>(Sr::rxne) && ran;
                    (void)H::data();
                }
                ran = came<H>(Sr::bsy, false) && ran;
                settle();
                return ran;
            };
            bool raised = misplaced() && Desk::pending(P::irq);
            raised = P::isr() == Sr::fre && raised;
            const bool read_away = !P::frame_error();
            done();
            const bool ran = misplaced();
            P::clear_frame_error();
            const bool cleared = !P::frame_error();
            P::error_interrupt(false);
            done();
            Desk::clear_pending(P::irq);
            bench.verdict("a pulse in the middle of the client's frame: FRE, on the line under ERRIE", raised);
            bench.verdict("a read of SR clears it, clear_frame_error()'s too", ran && read_away && cleared);
            bench.verdict("and the link is exact when both ends start again", link(c) && in_step(c.bits, 3));
            done();
            // The clock's two bits mean nothing in TI mode, but for the checksum
            // (RM0390 26.4.2's Note): a configuration that leaves them alone
            // sums right.
            if (!too_slow_for_crc_next()) {
                const Config checked{.clock = Rate::div256, .nss = Nss::hardware_output,
                                     .frame_format = SpiFrameFormat::ti, .crc = true};
                const Checked k = summed(checked, checked.crc_polynomial, 4);
                const auto kept = [](uint32_t cr1) { return (cr1 & (Cr1::cpol | Cr1::cpha)) == Cr1::cpha.mask; };
                const bool mode = kept(H::regs().CR1) && kept(P::regs().CR1);
                done();
                bench.verdict("under the CRC the two ends keep CPOL = 0 and CPHA = 1, the sums right",
                              mode && k.data && k.registers && k.frame && !k.error_host && !k.error_client);
            }
            quiet();
        }
    }

    // =============================================================================
    // h - the overrun, and disable()
    // =============================================================================

    static void overrun() {
        auto& bench = Desk::bench;
        quiet();
        for (const Size d : sizes) {
            const Config c{.clock = Desk::fastest, .bits = d};
            bool ok = link(c);
            bool alone = false;
            for (uint8_t i = 0; i < 3u; ++i) {
                P::data(word(End::client, i, d));
                H::data(word(End::host, i, d));
                ok = at_rest() && came<P>(Sr::txe) && ok;
                settle();
                alone = alone || (i == 0u && H::rx_ready() && P::rx_ready() && !H::overrun() && !P::overrun());
            }
            const bool raised = H::overrun() && P::overrun();
            // "A read from the SPI_DR register returns this byte. All other
            // subsequently transmitted bytes are lost" (28.3.10).
            const bool first_kept = P::data(d) == word(End::host, 0, d) && !P::rx_ready() &&
                                    H::data(d) == word(End::client, 0, d) && !H::rx_ready();
            const bool gone = !H::overrun() && !P::overrun();
            // The two verbs' own steps, each on a flag raised again.
            bool again = true;
            bool cleared = true;
            for (const bool flush : {false, true}) {
                for (uint8_t i = 0; i < 2u; ++i) {
                    P::data(0);
                    H::data(0);
                    (void)at_rest();
                    settle();
                }
                again = H::overrun() && P::overrun() && again;
                if (flush) {
                    H::flush_rx();
                    P::flush_rx();
                } else {
                    H::clear_overrun();
                    P::clear_overrun();
                }
                cleared = !H::overrun() && !P::overrun() && !H::rx_ready() && !P::rx_ready() && cleared;
            }
            const bool goes_on = in_step(d, 3, 20);
            done();
            bench.verdict(width_name(d), ": one frame unread raises no OVR, the next does, at both ends",
                          ok && alone && raised);
            bench.verdict(width_name(d), ": DR keeps the first frame, the later ones are lost, DR then SR clears it",
                          first_kept && gone);
            bench.verdict(width_name(d),
                          ": clear_overrun() clears it, flush_rx() too, and the next frames are exact with no reset",
                          again && cleared && goes_on);
        }

        // 28.3.8's procedure with the frame still to go: it waits for it, and
        // takes SPE down.
        const Config slow{.clock = Rate::div64};
        (void)link(slow);
        P::data(word(End::client, 0, slow.bits));
        H::data(word(End::host, 0, slow.bits));
        const bool ok = H::disable();
        const bool off = !H::enabled() && !H::busy();
        settle();   // the client's own synchronization of the last edge
        const bool in = P::rx_ready() && P::data(slow.bits) == word(End::host, 0, slow.bits);
        P::flush_rx();
        (void)P::disable();
        bench.verdict("disable() with a frame on its way: the frame reaches the client whole, then SPE falls",
                      ok && off && in && !P::enabled());

        // A client's buffer empties at its host's clock alone: with no host the
        // wait runs out, and the answer says so.
        fresh();
        (void)P::configure(answering(slow));
        P::enable();
        P::data(0);
        const bool drained = P::disable();
        bench.verdict("disable() on a client whose answer nobody clocks: false, and SPE down",
                      !drained && !P::enabled());
        quiet();
    }

    // =============================================================================
    // i - DMA
    // =============================================================================
    // 28.3.9: the four requests of the link on four engines, nothing of the
    // core's in a block but its end. The receive counts are the data's, the
    // checksum of a block with one read by the core: ES0321 2.14.7 asks it, and
    // it works everywhere.

    static constexpr uint16_t longest = 100;
    alignas(2) static inline std::array<uint8_t, 2u * longest> out_h_, in_h_, out_c_, in_c_;

    /// One block of `n` frames from both ends' buffers into both ends'.
    static bool blocks(const Config& c, uint16_t n) {
        using HostTx = typename Desk::HostTx;
        using HostRx = typename Desk::HostRx;
        using ClientTx = typename Desk::ClientTx;
        using ClientRx = typename Desk::ClientRx;
        const Size d = c.bits;
        for (uint16_t i = 0; i < n; ++i) {
            put(out_h_, i, d, word(End::host, i, d));
            put(out_c_, i, d, word(End::client, i, d));
        }
        in_h_.fill(0);
        in_c_.fill(0);
        fresh();
        wires(c);
        if (!H::configure(c) || !P::configure(answering(c))) {
            return false;
        }
        by_hand_ = true;
        host_flags_ = 0;
        client_flags_ = 0;
        C::template arm_engine<HostRx>(H::data_address(), H::dma_rx_request(), C::dma_level_loses, C::dma_irq_end);
        C::template arm_engine<HostTx>(H::data_address(), H::dma_tx_request(), C::dma_level_waits, C::dma_irq_error);
        C::template arm_engine<ClientRx>(P::data_address(), P::dma_rx_request(), C::dma_level_loses, C::dma_irq_end);
        C::template arm_engine<ClientTx>(P::data_address(), P::dma_tx_request(), C::dma_level_waits, C::dma_irq_error);
        const auto start = [d, n](auto rx, auto tx, uint8_t* in, const uint8_t* out) {
            using Rx = typename decltype(rx)::type;
            using Tx = typename decltype(tx)::type;
            if (d == Size::bits16) {
                return Rx::start(std::span<uint16_t>(reinterpret_cast<uint16_t*>(in), n)) &&
                       Tx::start(std::span<const uint16_t>(reinterpret_cast<const uint16_t*>(out), n));
            }
            return Rx::start(std::span<uint8_t>(in, n)) && Tx::start(std::span<const uint8_t>(out, n));
        };
        // The client whole, its first answer in the buffer, before the host's
        // first request.
        bool ok = start(std::type_identity<ClientRx>{}, std::type_identity<ClientTx>{}, in_c_.data(), out_c_.data());
        P::enable();
        P::dma_requests(true, true);
        ok = came<P>(Sr::txe, false) && ok;
        ok = start(std::type_identity<HostRx>{}, std::type_identity<HostTx>{}, in_h_.data(), out_h_.data()) && ok;
        H::enable();
        H::dma_requests(true, true);
        ok = wait([] { return ((host_flags_ & client_flags_) & HostRx::flag_complete) != 0u; },
                  4u * (n + 4u) * frame_cycles(d, c.clock) + 400u * turn()) && ok;
        ok = ((host_flags_ | client_flags_) & HostRx::flag_error) == 0u && ok;
        H::dma_requests(false, false);
        P::dma_requests(false, false);
        HostRx::stop();
        HostTx::stop();
        ClientRx::stop();
        ClientTx::stop();
        by_hand_ = false;
        for (uint16_t i = 0; ok && i < n; ++i) {
            if (get(in_c_, i, d) != word(End::host, i, d)) {
                differs("the client's", i, d, get(in_c_, i, d), word(End::host, i, d));
                ok = false;
            } else if (get(in_h_, i, d) != word(End::client, i, d)) {
                differs("the host's", i, d, get(in_h_, i, d), word(End::client, i, d));
                ok = false;
            }
        }
        return ok;
    }

    static void dma() {
        auto& bench = Desk::bench;
        if constexpr (!engines) {
            bench.skip_rest("this desk names no DMA engines");
        } else {
            quiet();
            for (const Size d : sizes) {
                for (uint8_t code = static_cast<uint8_t>(Desk::dma_fastest); code < 8u; ++code) {
                    const Config c{.clock = static_cast<Rate>(code), .bits = d};
                    const bool ok = blocks(c, 33) && !H::overrun() && !P::overrun();
                    done();
                    bench.verdict(rate_name[code],
                                  d == Size::bits16 ? ": 33 frames of 16 bits, both ends on the engines, exact"
                                                    : ": 33 frames of 8 bits, both ends on the engines, exact",
                                  ok);
                }
            }

            // "When SPI communication is enabled with CRC communication and DMA
            // mode, the transmission and reception of the CRC at the end of
            // communication are automatic that is without using the bit CRCNEXT"
            // (28.3.9).
            for (const Size d : sizes) {
                const Config c{.clock = Desk::dma_fastest, .bits = d, .crc = true, .crc_polynomial = 0x001D};
                bool ok = blocks(c, 16);
                uint16_t from_host = 0;
                uint16_t from_client = 0;
                for (uint16_t i = 0; i < 16u; ++i) {
                    from_host = crc_of(from_host, word(End::host, i, d), width(d), false, c.crc_polynomial);
                    from_client = crc_of(from_client, word(End::client, i, d), width(d), false, c.crc_polynomial);
                }
                ok = came<H>(Sr::rxne) && came<P>(Sr::rxne) && ok;
                const uint16_t at_host = H::data(d);
                const uint16_t at_client = P::data(d);
                (void)at_rest();
                ok = ok && at_host == from_client && at_client == from_host && !H::crc_error() && !P::crc_error();
                done();
                bench.verdict(width_name(d), ": the engines' block sends its checksum by itself, right at both ends", ok);
            }
            quiet();
        }
    }

    // ---- a request's buffers: a byte a frame, or two, the low one first ---------------

    template <size_t N>
    static void put(std::array<uint8_t, N>& b, uint32_t i, Size d, uint16_t v) {
        if (d == Size::bits16) {
            b[2u * i] = static_cast<uint8_t>(v);
            b[2u * i + 1u] = static_cast<uint8_t>(v >> 8);
        } else {
            b[i] = static_cast<uint8_t>(v);
        }
    }
    template <size_t N>
    static uint16_t get(const std::array<uint8_t, N>& b, uint32_t i, Size d) {
        return d == Size::bits16 ? static_cast<uint16_t>(b[2u * i] | b[2u * i + 1u] << 8) : b[i];
    }

    // =============================================================================
    // j - the host task
    // =============================================================================
    // SpiHost's requests against a client that lives in its own interrupt, one
    // answer ahead, and keeps what it hears with the D/C line's level.

    struct Ear {
        volatile bool live = false;
        volatile uint16_t heard = 0;
        volatile uint16_t given = 0;   ///< the last answer written
        std::array<uint16_t, longest> frame{};
        std::array<bool, longest> dc{};

        void take(uint16_t v, bool dc_high) {
            const uint16_t at = heard;
            if (at < longest) {
                frame[at] = v;
                dc[at] = dc_high;
            }
            heard = static_cast<uint16_t>(at + 1u);
        }
    };
    static bool listen(SpiMode mode, Size bits, bool lsb_first = false) {
        ear_.live = false;
        ear_.heard = 0;
        ear_.given = 0;
        const bool ok = Client::init(Desk::clock, {.mode = mode, .bits = bits, .lsb_first = lsb_first,
                                                   .miso_speed = Desk::speed});
        ear_.live = true;
        Client::enable(word(End::client, 0, bits));
        Client::rxne_interrupt(true);
        Client::txe_interrupt(true);
        return ok;
    }

    struct Shape {
        const char* name;
        uint8_t cmd;   ///< command frames ahead of the data
        bool out;      ///< the data goes out (ones when not)
        bool in;       ///< the answers are kept (discarded when not)
    };
    static constexpr std::array<Shape, 6> shapes{{{"a write and a read at once", 0, true, true},
                                                  {"a write", 0, true, false},
                                                  {"a read", 0, false, true},
                                                  {"neither buffer", 0, false, false},
                                                  {"a command, then a read", 3, false, true},
                                                  {"a command, then a write", 1, true, false}}};
    static constexpr Shape command_alone{"a command alone", 3, false, false};

    static bool lines_high() { return HostNss::read() && DcPad::read(); }
    static uint32_t patience(uint32_t frames, Size d, Rate clock) {
        return 4u * (frames + 4u) * frame_cycles(d, clock) + 400u * turn();
    }

    alignas(2) static inline std::array<uint8_t, 2u * longest> cmd_, out_, in_;

    template <typename Task>
    static typename Task::Request request(const Shape& s, SpiMode mode, Size d, uint16_t len, Rate clock,
                                          SpiEngine engine) {
        for (uint16_t i = 0; i < s.cmd; ++i) {
            put(cmd_, i, d, word(End::host, i, d));
        }
        for (uint16_t i = 0; i < len; ++i) {
            put(out_, i, d, word(End::host, s.cmd + i, d));
        }
        in_.fill(0xEE);
        typename Task::Request r{};
        r.cs = HostNss::ref();
        r.dc = DcPad::ref();
        r.cmd = lend<Lease::reply>(static_cast<const uint8_t*>(cmd_.data()));
        r.tx = lend<Lease::reply>(s.out ? static_cast<const uint8_t*>(out_.data()) : nullptr);
        r.rx = lend<Lease::reply>(s.in ? in_.data() : nullptr);
        r.len = len;
        r.cmd_len = s.cmd;
        r.clock = clock;
        r.mode = mode;
        r.bits = d;
        r.engine = engine;
        return r;
    }

    /// One request, whole: the answer of start(), both ends' frames, the D/C
    /// under each, three wires at rest when it ends and none of the block's
    /// interrupts left up. The D/C stands at the wrong level when it starts.
    template <typename Task>
    static bool transact(const Shape& s, SpiMode mode, Size d, uint16_t len, Rate clock, SpiEngine engine) {
        const typename Task::Request r = request<Task>(s, mode, d, len, clock, engine);
        if (!listen(mode, d, Task::lsb_first())) {
            return false;
        }
        if (s.cmd != 0u) {
            DcPad::set();
        } else {
            DcPad::clear();
        }
        ends_ = 0;
        const SpiStart answer = Task::start(r);
        const uint32_t long_enough = patience(static_cast<uint32_t>(len) + s.cmd, d, clock);
        const bool over =
            answer.ended ? engine == SpiEngine::polled : wait([] { return ends_ != 0u; }, long_enough) && ends_ == 1u;
        const bool rested = lines_high() && HostSck::read() == spi_cpol(mode);
        const bool silent = enables(H::regs().CR2) == 0u;
        const uint16_t frames_due = static_cast<uint16_t>(s.cmd + len);
        const bool all = wait([&] { return ear_.heard >= frames_due; }, long_enough) && ear_.heard == frames_due;
        bool ok = over && Task::status() == spi_ok && rested && silent && all;
        if (!ok) {
            say(s.name, ", ", len, " of ", width(d), " bits: over ", over, ", status ", Task::status(), ", wires at rest ",
                rested, ", interrupts down ", silent, ", heard ", static_cast<uint16_t>(ear_.heard), " of ", frames_due);
        }
        for (uint16_t i = 0; ok && i < frames_due; ++i) {
            const bool command = i < s.cmd;
            const uint16_t due = command || s.out ? word(End::host, i, d) : spi_v2_frame_mask(d);
            ok = ear_.frame[i] == due;
            if (!ok) {
                differs("the client's", i, d, ear_.frame[i], due);
            }
            // The last command frame is heard as the line is about to rise.
            if (i + 1u != s.cmd && ear_.dc[i] == command) {
                say("the D/C line under frame ", i);
                ok = false;
            }
            if (ok && !command && s.in && get(in_, i - s.cmd, d) != word(End::client, i, d)) {
                differs("the host's", i, d, get(in_, i - s.cmd, d), word(End::client, i, d));
                ok = false;
            }
        }
        if (ok && (!s.in ? in_[0] : in_[(d == Size::bits16 ? 2u : 1u) * len]) != 0xEEu) {
            say(s.name, s.in ? " wrote past its buffer" : " wrote to a buffer it was not given");
            ok = false;
        }
        ear_.live = false;
        return ok;
    }

    /// Every shape, in every mode, at the lengths where a loop turns.
    template <typename Task>
    static void requests(const char* engine_name, SpiEngine engine, Rate clock) {
        auto& bench = Desk::bench;
        for (const Shape& s : shapes) {
            bool ok = true;
            for (const SpiMode m : modes) {
                for (const uint16_t len : {1, 2, 3, 16, 33}) {
                    ok = ok && transact<Task>(s, m, Size::bits8, len, clock, engine);
                }
                for (const uint16_t len : {1, 2, 9}) {
                    ok = ok && transact<Task>(s, m, Size::bits16, len, clock, engine);
                }
            }
            bench.verdict(engine_name, s.name, ok);
        }
        bench.verdict(engine_name, command_alone.name,
                      transact<Task>(command_alone, SpiMode::mode0, Size::bits8, 0, clock, engine) &&
                          transact<Task>(command_alone, SpiMode::mode1, Size::bits16, 0, clock, engine));
    }

    /// In the CPHA = 0 modes the last RXNE, and BSY's fall with it, come half a
    /// bit before the last edge (docs/st/spi_v2.md), 128 bus cycles at
    /// PCLK/256: a request that ended on them would leave SCK at its active
    /// level. Read as start() returns, or as the vector tells of the end.
    /// Nobody is selected.
    template <typename Task>
    static bool ends_at_rest(SpiEngine engine) {
        bool rested = true;
        for (const SpiMode m : {SpiMode::mode0, SpiMode::mode2}) {
            for (const Shape& s : {shapes[1], shapes[2]}) {
                auto r = request<Task>(s, m, Size::bits16, 2, Rate::div256, engine);
                r.cs = {};
                ends_ = 0;
                const SpiStart started = Task::start(r);
                const bool over = started.ended || wait([] { return ends_ != 0u; }, patience(2, r.bits, r.clock));
                const bool sck = HostSck::read();
                rested = over && Task::status() == spi_ok && sck == spi_cpol(m) && rested;
            }
        }
        return rested;
    }
    /// A request whose command meets a block that does not clock: it ends
    /// there, its data never tried, both lines high.
    template <typename Task>
    static bool dies_in_command(Rate clock, SpiEngine engine) {
        const auto r = request<Task>(shapes[5], SpiMode::mode0, Size::bits8, 4, clock, engine);
        Task::prime(r.mode, r.clock, r.bits);
        H::regs().CR1 = H::regs().CR1 & ~Cr1::spe;
        const SpiStart s = Task::start(r);
        return s.ended && s.status == spi_stalled && lines_high();
    }
    template <typename Task>
    static bool turned_away(const typename Task::Request& r) {
        const SpiStart s = Task::start(r);
        pause(us(20));
        return s.ended && s.status == spi_rejected && ear_.heard == 0u && lines_high();
    }

    static void host_task() {
        auto& bench = Desk::bench;
        quiet();
        const auto clock = tempo();
        if (!clock) {
            bench.skip_rest("this core is too slow for a client in its interrupt, even at PCLK/256");
            return;
        }
        say("the requests run at ", rate_name[static_cast<uint8_t>(*clock)]);
        HostNss::output(true);
        DcPad::output(true);
        const typename Host::Config cfg{.sck_speed = Desk::speed, .mosi_speed = Desk::speed};
        bench.verdict("init() brings the host up", Host::init(Desk::clock, cfg) && H::enabled());
        bench.verdict("a request at PCLK/256 ends with SCK at rest", ends_at_rest<Host>(SpiEngine::polled));
        requests<Host>("polled: ", SpiEngine::polled, *clock);

        // A host with no engines refuses a request that names them; an empty
        // request ends on the spot. Neither reaches the client.
        (void)listen(SpiMode::mode0, Size::bits8);
        auto r = request<Host>(shapes[1], SpiMode::mode0, Size::bits8, 4, *clock, SpiEngine::dma);
        const bool refused = turned_away<Host>(r) && Host::status() == spi_rejected;
        r.engine = SpiEngine::polled;
        r.len = 0;
        const SpiStart empty = Host::start(r);
        pause(us(20));
        bench.verdict("no engines: a request naming them is refused, an empty one is done, the wire untouched",
                      refused && empty.ended && empty.status == spi_ok && ear_.heard == 0u);

        // The select's setup: no clock before its time has passed, so the
        // request is the setup and its one frame at the least. An interrupt on
        // the way makes it longer, never shorter.
        r.len = 1;
        r.cs_setup_us = 200;
        const uint32_t t0 = Desk::cycles();
        (void)Host::start(r);
        const uint32_t took = Desk::cycles() - t0;
        bench.at_least("a request of one frame with a select setup of 200 us", took,
                       us(200) + frame_cycles(Size::bits8, *clock), "cycles");
        ear_.live = false;

        // A block that does not clock: SPE taken away under the task. The loop
        // gives up, not before the frames could have crossed, the select is let
        // go, and the next request finds a clean block without a word from the
        // program.
        for (const Shape& s : {shapes[0], shapes[1]}) {
            const auto dead = request<Host>(s, SpiMode::mode0, Size::bits8, 4, *clock, SpiEngine::polled);
            Host::prime(dead.mode, dead.clock, dead.bits);
            H::regs().CR1 = H::regs().CR1 & ~Cr1::spe;
            const uint32_t s0 = Desk::cycles();
            const SpiStart stalled = Host::start(dead);
            const uint32_t held = Desk::cycles() - s0;
            bench.verdict(s.name, " on a dead block: spi_stalled, the select high",
                          stalled.ended && stalled.status == spi_stalled && lines_high());
            bench.at_least("and it waited for its four frames", held, 4u * frame_cycles(Size::bits8, *clock), "cycles");
            bench.verdict("the request after it is exact, nothing called in between",
                          transact<Host>(shapes[0], SpiMode::mode0, Size::bits8, 7, *clock, SpiEngine::polled));
        }
        bench.verdict("dead under a command: spi_stalled, the select and the D/C high, and the next one exact",
                      dies_in_command<Host>(*clock, SpiEngine::polled) &&
                          transact<Host>(shapes[4], SpiMode::mode0, Size::bits8, 7, *clock, SpiEngine::polled));
        Client::release();
        Host::release();

        if constexpr (engines) {
            quiet();
            HostNss::output(true);
            DcPad::output(true);
            const typename DmaHost::Config dma_cfg{.sck_speed = Desk::speed, .mosi_speed = Desk::speed};
            bench.verdict("init() brings the host up with its engines", DmaHost::init(Desk::clock, dma_cfg));
            bench.verdict("on the engines a request at PCLK/256 ends with SCK at rest", ends_at_rest<DmaHost>(SpiEngine::dma));
            requests<DmaHost>("on the engines: ", SpiEngine::dma, *clock);
            bench.verdict("a polled request on the same host",
                          transact<DmaHost>(shapes[4], SpiMode::mode1, Size::bits8, 7, *clock, SpiEngine::polled));

            // One request on the engines, another posted under it.
            (void)listen(SpiMode::mode0, Size::bits8);
            const auto q = request<DmaHost>(shapes[0], SpiMode::mode0, Size::bits8, 16, *clock, SpiEngine::dma);
            ends_ = 0;
            const SpiStart first = DmaHost::start(q);
            const SpiStart second = DmaHost::start(q);
            const bool own_word = DmaHost::status() != spi_rejected;   // status() is the first one's
            const bool over = wait([] { return ends_ != 0u; }, patience(16, q.bits, q.clock));
            (void)wait([] { return ear_.heard >= 16u; }, patience(16, q.bits, q.clock));
            bool ok = over && ear_.heard == 16u && DmaHost::status() == spi_ok;
            for (uint8_t i = 0; ok && i < 16u; ++i) {
                ok = ear_.frame[i] == out_[i] && in_[i] == word(End::client, i, q.bits);
            }
            bench.verdict("a request under one in flight is refused, and the first is whole",
                          !first.ended && second.ended && second.status == spi_rejected && own_word && ok);

            // What the engines cannot carry is refused before anything moves.
            (void)listen(SpiMode::mode0, Size::bits16);
            auto odd = request<DmaHost>(shapes[0], SpiMode::mode0, Size::bits16, 2, *clock, SpiEngine::dma);
            odd.tx = lend<Lease::reply>(static_cast<const uint8_t*>(out_.data() + 1));
            bool away = turned_away<DmaHost>(odd);
            odd.tx = lend<Lease::reply>(static_cast<const uint8_t*>(out_.data()));
            odd.rx = lend<Lease::reply>(in_.data() + 1);
            away = turned_away<DmaHost>(odd) && away;
            bench.verdict("wide frames at an odd address: refused, the wire untouched", away);
            if constexpr (requires { Desk::refused_memory(); }) {
                (void)listen(SpiMode::mode0, Size::bits8);
                auto far = request<DmaHost>(shapes[0], SpiMode::mode0, Size::bits8, 2, *clock, SpiEngine::dma);
                far.tx = lend<Lease::reply>(Desk::refused_memory());
                away = turned_away<DmaHost>(far);
                far.tx = lend<Lease::reply>(static_cast<const uint8_t*>(out_.data()));
                far.rx = lend<Lease::reply>(const_cast<uint8_t*>(Desk::refused_memory()));
                away = turned_away<DmaHost>(far) && away;
                bench.verdict("a buffer the DMA does not reach: refused, the wire untouched", away);
            }
            ear_.live = false;
            bench.verdict("a command dead before its block: spi_stalled, both lines high, and the next one exact",
                          dies_in_command<DmaHost>(*clock, SpiEngine::dma) &&
                              transact<DmaHost>(shapes[4], SpiMode::mode0, Size::bits8, 7, *clock, SpiEngine::dma));
            Client::release();
            DmaHost::release();
        }
        quiet();
    }

    // =============================================================================
    // k - the client task
    // =============================================================================
    // SpiClient's polled runs, in this context, against a host that lives in
    // its interrupt, one frame on the wire at a time. While a frame crosses the
    // run has the core to itself, and twenty-four turns of its loop, or what
    // PCLK/256 leaves, are more than a frame asks of it. The host first clocks
    // a few frames with the select high - the time the run needs to write its
    // first answer - and then opens the window.

    struct Pump {
        volatile bool live = false;
        bool cut = false;          ///< the select rises inside the last frame
        bool inside = false;       ///< and it did
        bool ssi = false;          ///< the window is the client's SSI too
        uint8_t lead = 0;          ///< frames still to clock before the select falls
        uint16_t n = 0;            ///< frames of the window
        volatile uint16_t got = 0;
        Config c{};
        std::array<uint16_t, longest> back{};
    };
    static void pump_out(uint16_t i) {
        const uint32_t t0 = Desk::cycles();
        H::data(word(End::host, i, pump_.c.bits));
        if (pump_.cut && i + 1u == pump_.n) {
            const uint32_t frame = frame_cycles(pump_.c.bits, pump_.c.clock);
            while (Desk::cycles() - t0 < frame / 2u) {
                Desk::idle();
            }
            HostNss::set();
            pump_.inside = Desk::cycles() - t0 < frame * 3u / 4u;
        }
    }
    static void pump() {
        if ((H::isr() & SpiV2Flag::rxne) == 0u) {
            return;
        }
        const uint16_t in = H::data(pump_.c.bits);
        if (pump_.lead != 0u) {
            if (--pump_.lead != 0u) {
                H::data(0);
                return;
            }
            (void)at_rest(pump_.c.mode);   // half a bit at most
            HostNss::clear();
            if (pump_.ssi) {
                Padless::select(true);
            }
            if (pump_.n != 0u) {
                pump_out(0);
                return;
            }
        } else {
            const uint16_t at = pump_.got;
            pump_.back[at] = in;
            pump_.got = static_cast<uint16_t>(at + 1u);
            if (at + 1u < pump_.n) {
                pump_out(static_cast<uint16_t>(at + 1u));
                return;
            }
            (void)at_rest(pump_.c.mode);
        }
        HostNss::set();
        if (pump_.ssi) {
            Padless::select(false);
        }
        H::rxne_interrupt(false);
        pump_.live = false;
    }
    /// A window of `n` frames, on its way.
    static void open_window(const Config& c, uint16_t n, bool cut = false, bool ssi = false) {
        pump_.cut = cut;
        pump_.ssi = ssi;
        pump_.inside = false;
        pump_.n = n;
        pump_.got = 0;
        pump_.c = c;
        pump_.lead = 4;
        pump_.live = true;
        H::rxne_interrupt(true);
        H::data(0);
    }
    static bool window_over(uint32_t budget) { return wait([] { return !pump_.live; }, budget); }

    enum class Verb : uint8_t { exchange, answer, receive };

    /// One run of `len` frames against a window of `clocked`. `kept` is the
    /// length of exchange()'s other span where it is not `len`; `unread` puts a
    /// window nobody reads ahead of the run's, which leaves a frame in the
    /// receive buffer and OVR up. `cut` raises the select inside the window's
    /// last frame, and `was` is then how the run ended.
    template <typename T>
    static bool run(Verb verb, SpiMode mode, Size d, uint16_t len, uint16_t clocked, typename Client::RunEnd due_end,
                    uint16_t due_count, uint16_t kept = 0, bool unread = false, bool cut = false) {
        static std::array<T, longest> out, in;
        for (uint16_t i = 0; i < longest; ++i) {
            out[i] = static_cast<T>(word(End::client, i, d));
        }
        in.fill(static_cast<T>(0xEEEEu));
        const Config c{.mode = mode, .clock = cut ? Rate::div256 : rate_of(d, 24).value_or(Rate::div256), .bits = d};
        wires(c);
        (void)H::disable();
        (void)H::configure(c);
        H::enable();
        if (!Client::init(Desk::clock, {.mode = mode, .bits = d, .drive_output = verb != Verb::receive,
                                        .miso_speed = Desk::speed})) {
            return false;
        }
        Client::enable();
        // A count of the run's budget is a register access at the least: the
        // window's whole time in cycles is never too short a budget.
        const uint32_t budget = 4u * (clocked + 8u) * (frame_cycles(d, c.clock) + 60u * turn());
        if (unread) {
            open_window(c, 5);
            (void)window_over(budget);
        }
        const uint16_t room = kept != 0u ? kept : len;
        open_window(c, clocked, cut);
        const typename Client::Run r =
            verb == Verb::exchange
                ? Client::exchange(std::span<const T>(out.data(), len), std::span<T>(in.data(), room), budget)
            : verb == Verb::answer ? Client::answer(std::span<const T>(out.data(), len), budget)
                                   : Client::receive(std::span<T>(in.data(), len), budget);
        const bool over = window_over(budget);
        bool ok = over && r.end == due_end && r.count == due_count;
        if (!ok) {
            say("a run of ", len, " in a window of ", clocked, ": count ", r.count, ", end ",
                static_cast<uint8_t>(r.end), ", window over ", over);
        }
        // answer() reads nothing, and leaves no OVR for the next.
        if (verb == Verb::answer && (P::rx_ready() || P::overrun())) {
            say("a run of ", len, " left a frame or OVR behind");
            ok = false;
        }
        const uint16_t crossed = static_cast<uint16_t>(std::min(std::min(len, room), clocked) - (cut ? 1u : 0u));
        for (uint16_t i = 0; ok && i < crossed; ++i) {
            if (verb != Verb::answer && in[i] != static_cast<T>(word(End::host, i, d))) {
                differs("the run's", i, d, in[i], word(End::host, i, d));
                ok = false;
            }
            if (ok && verb != Verb::receive && pump_.back[i] != word(End::client, i, d)) {
                differs("the host's", i, d, pump_.back[i], word(End::client, i, d));
                ok = false;
            }
        }
        if (ok && verb != Verb::answer && in[crossed] != static_cast<T>(0xEEEEu)) {
            say("the run wrote past what crossed");
            ok = false;
        }
        return ok;
    }

    /// A run of eight frames at the client with no select pad, whose program
    /// moves SSI: here with the host's window, or never. Nobody tells such a
    /// client that a window closed, so its run ends with its frames.
    static bool by_ssi(Verb verb, bool selected, typename Padless::RunEnd due_end, uint16_t due_count) {
        static constexpr uint16_t n = 8;
        std::array<uint8_t, n> out, in;
        for (uint16_t i = 0; i < n; ++i) {
            out[i] = static_cast<uint8_t>(word(End::client, i, Size::bits8));
        }
        in.fill(0xEEu);
        const Config c{.clock = rate_of(Size::bits8, 24).value_or(Rate::div256)};
        wires(c);
        (void)H::disable();
        (void)H::configure(c);
        H::enable();
        ClientNss::release();
        if (!Padless::init(Desk::clock, {.nss = Nss::software, .miso_speed = Desk::speed})) {
            return false;
        }
        Padless::select(false);
        Padless::enable();
        const uint32_t budget = 4u * (n + 8u) * (frame_cycles(c.bits, c.clock) + 60u * turn());
        open_window(c, n, false, selected);
        const typename Padless::Run r = verb == Verb::exchange
                                            ? Padless::exchange(std::span<const uint8_t>(out), std::span<uint8_t>(in), budget)
                                            : Padless::answer(std::span<const uint8_t>(out), budget);
        const bool over = window_over(budget);
        bool ok = over && r.end == due_end && r.count == due_count && !Padless::selected();
        for (uint16_t i = 0; i < n; ++i) {
            const bool heard = verb == Verb::exchange && selected;
            ok = ok && in[i] == (heard ? static_cast<uint8_t>(word(End::host, i, c.bits)) : 0xEEu);
            ok = ok && (!selected || pump_.back[i] == out[i]);
        }
        if (!ok) {
            say("a run with no select pad: count ", r.count, ", end ", static_cast<uint8_t>(r.end), ", window over ", over);
        }
        return ok;
    }

    static void client_task() {
        auto& bench = Desk::bench;
        using RunEnd = typename Client::RunEnd;
        quiet();
        if (!tempo()) {
            bench.skip_rest("this core is too slow for a host in its interrupt, even at PCLK/256");
            return;
        }
        HostNss::output(true);
        C::Interrupts::enable(H::irq);
        for (const Verb v : {Verb::exchange, Verb::receive}) {
            bool bytes = true;
            bool words = true;
            for (const SpiMode m : modes) {
                for (const uint16_t len : {1, 2, 3, 8, 33}) {
                    bytes = bytes && run<uint8_t>(v, m, Size::bits8, len, len, RunEnd::complete, len);
                }
                for (const uint16_t len : {1, 2, 9}) {
                    words = words && run<uint16_t>(v, m, Size::bits16, len, len, RunEnd::complete, len);
                }
            }
            const char* const name = v == Verb::exchange ? "exchange(): " : "receive(): ";
            bench.verdict(name, "1 to 33 byte frames in every mode, complete and exact", bytes);
            bench.verdict(name, "1 to 9 wide frames in every mode, complete and exact", words);
            bench.verdict(name, "a window that closes first ends it with what had crossed",
                          run<uint8_t>(v, SpiMode::mode0, Size::bits8, 9, 5, RunEnd::closed, 5) &&
                              run<uint16_t>(v, SpiMode::mode1, Size::bits16, 6, 3, RunEnd::closed, 3));
        }
        bench.verdict("answer(): ends when the host lets the select go, every answer exact",
                      run<uint8_t>(Verb::answer, SpiMode::mode0, Size::bits8, 12, 12, RunEnd::closed, 12) &&
                          run<uint8_t>(Verb::answer, SpiMode::mode3, Size::bits8, 7, 9, RunEnd::closed, 7) &&
                          run<uint16_t>(Verb::answer, SpiMode::mode0, Size::bits16, 6, 6, RunEnd::closed, 6));
        bench.verdict("exchange(): as long as the shorter of its two spans",
                      run<uint8_t>(Verb::exchange, SpiMode::mode0, Size::bits8, 3, 5, RunEnd::complete, 3, 5) &&
                          run<uint8_t>(Verb::exchange, SpiMode::mode0, Size::bits8, 5, 5, RunEnd::complete, 3, 3));
        bench.verdict("exchange(): what an earlier window left unread is none of it",
                      run<uint8_t>(Verb::exchange, SpiMode::mode0, Size::bits8, 6, 6, RunEnd::complete, 6, 0, true) &&
                          run<uint16_t>(Verb::exchange, SpiMode::mode0, Size::bits16, 3, 3, RunEnd::complete, 3, 0, true));

        // receive() begins with the frame that stands in the buffer, the
        // window over.
        const Config slow{.clock = rate_of(Size::bits8, 24).value_or(Rate::div256)};
        wires(slow);
        (void)H::disable();
        (void)H::configure(slow);
        H::enable();
        (void)Client::init(Desk::clock, {.miso_speed = Desk::speed});
        Client::enable();
        open_window(slow, 1);
        const bool shut = window_over(100u * (frame_cycles(slow.bits, slow.clock) + 60u * turn()));
        static std::array<uint8_t, 4> some{};
        const auto late = Client::receive(std::span<uint8_t>(some.data(), 1), 50);
        bench.verdict("receive(): a frame that stands in the buffer, the select high again",
                      shut && late.end == RunEnd::complete && late.count == 1u &&
                          some[0] == word(End::host, 0, slow.bits));

        // Nobody selects: each run gives up on its budget, a zero one at once.
        (void)Client::init(Desk::clock, {});
        Client::enable();
        const auto a = Client::exchange(std::span<const uint8_t>(some), std::span<uint8_t>(some), 50);
        const auto b = Client::receive(std::span<uint8_t>(some), 50);
        const auto c = Client::receive(std::span<uint8_t>(some), 0);
        (void)Client::init(Desk::clock, {});   // the buffer empty again, as answer() wants it
        Client::enable();
        const auto d = Client::answer(std::span<const uint8_t>(some), 50);
        const auto e = Client::exchange(std::span<const uint8_t>{}, std::span<uint8_t>(some), 50);
        (void)Client::init(Desk::clock, {});
        Client::enable();
        HostNss::clear();   // a host that opens a window and never closes it
        const auto f = Client::answer(std::span<const uint8_t>(some.data(), 1), 50);
        HostNss::set();
        bench.verdict("no window: a run ends stalled on its budget, with no frame",
                      a.end == RunEnd::stalled && a.count == 0u && b.end == RunEnd::stalled && b.count == 0u &&
                          c.end == RunEnd::stalled && c.count == 0u && d.end == RunEnd::stalled);
        bench.verdict("answer() in a window that never closes: stalled on its budget, the answer written",
                      f.end == RunEnd::stalled && f.count == 1u);
        bench.verdict("a run of no frames is complete", e.end == RunEnd::complete && e.count == 0u);

        // The client that has no select pad, another task on the instance: the
        // first gives it back.
        Client::release();
        using PadlessEnd = typename Padless::RunEnd;
        bench.verdict("a client with no select pad, SSI high: a window of eight frames is not heard, and the run ends "
                      "stalled with no frame", by_ssi(Verb::exchange, false, PadlessEnd::stalled, 0));
        bench.verdict("...SSI low for the window: eight frames each way, exact and complete",
                      by_ssi(Verb::exchange, true, PadlessEnd::complete, 8));
        bench.verdict("...answer(): complete with its last answer written, and all eight exact at the host",
                      by_ssi(Verb::answer, true, PadlessEnd::complete, 8));
        Padless::release();
        if constexpr (C::has_ti_format) {
            no_window(SpiFrameFormat::ti);
        }
        no_window(SpiFrameFormat::motorola);
        C::Interrupts::disable(H::irq);
        quiet();
    }

    /// The runs of a client whose window is on no pad, its pins naming an NSS
    /// all the same: TI mode, where the pad pulses with every frame (28.3.1),
    /// and the software select, where the pad is the program's - here an output
    /// that says high from before init() to after release().
    static void no_window(SpiFrameFormat f) {
        auto& bench = Desk::bench;
        using RunEnd = typename Client::RunEnd;
        const bool ti = f == SpiFrameFormat::ti;
        const char* const name = ti ? "TI mode: " : "the software select: ";
        quiet();
        const Config c{.clock = rate_of(Size::bits8, 24).value_or(Rate::div256),
                       .nss = ti ? Nss::hardware_output : Nss::software,
                       .frame_format = f};
        const typename Client::Config listening{.nss = ti ? Nss::hardware_input : Nss::software,
                                                .frame_format = f,
                                                .miso_speed = Desk::speed};
        if (ti) {
            HostNss::function(Desk::host_pins.nss.function, {.speed = Desk::speed});
        } else {
            ClientNss::output(true);
        }
        wires(c);
        (void)H::configure(c);
        H::enable();
        static std::array<uint8_t, longest> in{};
        in.fill(0xEE);
        bool ok = Client::init(Desk::clock, listening);
        Client::enable();
        const uint32_t budget = 4u * (12u + 8u) * (frame_cycles(c.bits, c.clock) + 60u * turn());
        pump_ = {};
        pump_.n = 12;
        pump_.c = c;
        pump_.live = true;
        H::rxne_interrupt(true);
        pump_out(0);
        const auto r = Client::receive(std::span<uint8_t>(in.data(), 12), budget);
        ok = window_over(budget) && ok && r.end == RunEnd::complete && r.count == 12u;
        for (uint8_t i = 0; ok && i < 12u; ++i) {
            ok = in[i] == word(End::host, i, c.bits);
        }
        bench.verdict(name, "receive() takes twelve frames whole, whatever the NSS pad says", ok);

        // The answer waits in the buffer for a clock that is the host's to start.
        (void)H::disable();
        ok = Client::init(Desk::clock, listening);
        Client::enable();
        const uint8_t one = static_cast<uint8_t>(word(End::client, 5, c.bits));
        const auto a = Client::answer(std::span<const uint8_t>(&one, 1), 1000);
        ok = ok && a.end == RunEnd::complete && a.count == 1u;
        H::enable();
        H::data(word(End::host, 0, c.bits));
        ok = came<H>(Sr::rxne) && ok && H::data8() == one;
        bench.verdict(name, "answer() is complete with its last answer written", ok);
        (void)at_rest(c.mode);
        (void)H::disable();
        Client::release();
        if (!ti) {
            // Nothing else drives the select's wire: a pull the other way asks
            // whether the program's output still does.
            HostNss::function(Desk::host_pins.nss.function, {.pull = Desk::pull_down});
            settle();
            bench.verdict(name, "the pad named as NSS is still the program's output, high", HostNss::read());
        }
    }

    // =============================================================================
    // l - one-way links
    // =============================================================================

    static void one_way() {
        auto& bench = Desk::bench;
        quiet();
        if (too_slow_for_crc_next()) {
            bench.skip("a receive-only host: this core cannot stop a clock within a frame of 2048 bus cycles");
        } else {
            // A receive-only host clocks from its enable on, and "in master
            // receive-only mode" is stopped inside its last frame: the second to
            // last RXNE, one SCK cycle, SPE down, the last RXNE (28.3.8).
            const Config listening{.clock = Rate::div256, .direction = Direction::receive_only};
            Config talking = answering(listening);
            talking.direction = Direction::full_duplex;
            fresh();
            wires(listening);
            (void)H::configure(listening);
            (void)P::configure(talking);
            P::enable();
            P::data(word(End::client, 0, listening.bits));
            bool exact = true;
            bool never_down = true;
            {
                typename C::Guard guard;   // a handler of the program's could outlast a frame
                H::enable();
                for (uint8_t i = 0; i < 3u; ++i) {
                    (void)came<P>(Sr::txe);
                    P::data(word(End::client, i + 1u, listening.bits));
                    const bool in = came<H>(Sr::rxne);
                    never_down = H::busy() && never_down;
                    exact = in && H::data(listening.bits) == word(End::client, i, listening.bits) && exact;
                }
                const uint32_t t0 = Desk::cycles();
                while (Desk::cycles() - t0 < period_cycles(listening.clock)) {
                    Desk::idle();
                }
                exact = H::disable() && exact;
            }
            const bool last = came<H>(Sr::rxne) && H::data(listening.bits) == word(End::client, 3, listening.bits);
            pause(period_cycles(listening.clock));   // the last frame's own end
            const bool level = HostSck::read();
            bool moved = false;
            const uint32_t t1 = Desk::cycles();
            while (Desk::cycles() - t1 < 3u * period_cycles(listening.clock)) {
                moved = HostSck::read() != level || moved;   // a read every turn: a model's time passes at accesses
            }
            const bool nothing_more = !H::rx_ready();
            P::flush_rx();
            (void)P::disable();
            bench.verdict("a receive-only host clocks by itself, BSY up, and reads three frames exact", exact && never_down);
            bench.verdict("SPE down inside the fourth: that one ends and is read, and the clock stands",
                          last && !H::enabled() && !moved && nothing_more);
        }

        // The other one-way ends. What does not receive keeps nothing; what
        // does not send leaves the wire to somebody else.
        const Config both{.clock = Desk::fastest};
        const auto three = [](bool host_hears, bool client_hears) {
            bool ok = true;
            for (uint8_t i = 0; i < 3u; ++i) {
                P::data(word(End::client, i, Size::bits8));
                H::data(word(End::host, i, Size::bits8));
                ok = at_rest() && ok;
                settle();
                ok = ok && H::rx_ready() == host_hears && P::rx_ready() == client_hears;
                ok = ok && (!host_hears || H::data(Size::bits8) == word(End::client, i, Size::bits8));
                ok = ok && (!client_hears || P::data(Size::bits8) == word(End::host, i, Size::bits8));
            }
            return ok;
        };
        Config host_out = both;
        host_out.direction = Direction::half_duplex_out;
        bool ok = link(host_out, answering(both)) && three(false, true);
        done();
        bench.verdict("a host on its single line, sending: the client hears all, the host keeps nothing", ok);

        Config client_out = answering(both);
        client_out.direction = Direction::half_duplex_out;
        ok = link(both, client_out) && three(true, false);
        done();
        bench.verdict("a client on its single line, answering: the host reads all, the client keeps nothing", ok);

        // The wire of a receive-only client is its neighbour's: the host's
        // pull-up says ones there.
        Config client_in = answering(both);
        client_in.direction = Direction::receive_only;
        ok = link(both, client_in);
        HostMiso::function(Desk::host_pins.miso.function, {.pull = Desk::pull_up});
        settle();
        for (uint8_t i = 0; i < 3u; ++i) {
            H::data(word(End::host, i, both.bits));
            ok = came<H>(Sr::rxne) && H::data(both.bits) == 0xFFu && ok;
            ok = came<P>(Sr::rxne) && P::data(both.bits) == word(End::host, i, both.bits) && ok;
        }
        done();
        bench.verdict("a receive-only client hears all three frames and leaves its line alone", ok);
        quiet();
    }

    // =============================================================================
    // m - the host task between requests
    // =============================================================================
    // What holds for every request until it is changed: the ceiling, the bit
    // order, the block's own state. The client of letter j listens.

    static Rate rate_now() { return static_cast<Rate>(Cr1::br.in(H::regs().CR1)); }

    static void host_life() {
        auto& bench = Desk::bench;
        quiet();
        const auto clock = tempo();
        if (!clock) {
            bench.skip_rest("this core is too slow for a client in its interrupt, even at PCLK/256");
            return;
        }
        HostNss::output(true);
        DcPad::output(true);
        constexpr uint32_t hz = Desk::Clock::hz;
        const uint32_t pclk = C::template pclk_hz<Desk::host>(Desk::clock);
        typename Host::Config cfg{.max_sck_hz = pclk / 256u - 1u, .sck_speed = Desk::speed, .mosi_speed = Desk::speed};
        bench.verdict("a ceiling under PCLK/256: init() answers false", !Host::init(Desk::clock, cfg));

        // The rate CR1 holds after a request, under a ceiling of PCLK/64.
        cfg.max_sck_hz = pclk / 64u;
        const bool up = Host::init(Desk::clock, cfg);
        const Rate boot = rate_now();
        static std::array<uint8_t, 1> one{0x5A};
        const auto runs_at = [](Rate asked) {
            typename Host::Request r{};
            r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(one.data()));
            r.len = 1;
            r.clock = asked;
            const SpiStart s = Host::start(r);
            return s.status == spi_ok ? rate_now() : Rate::div2;
        };
        const bool held = runs_at(Rate::div2) == Rate::div64 && runs_at(Rate::div128) == Rate::div128;
        bench.verdict("a ceiling of PCLK/64: a faster request is held to it, a slower one keeps its rate",
                      up && boot == Rate::div64 && held);
        bench.verdict("and the host's figures say it",
                      Host::reference_hz() == pclk && Host::max_sck_hz() == pclk / 64u &&
                          Host::ceiling_clock() == Rate::div64 && Host::sck_hz(Rate::div4) == pclk / 64u &&
                          Host::sck_hz(Rate::div256) == pclk / 256u && Host::clock_for(pclk / 8u) == Rate::div8 &&
                          Host::clock_for(pclk / 8u - 1u) == Rate::div16);
        Host::prime(SpiMode::mode3, Rate::div2, Size::bits16);
        bench.verdict("prime() puts the block at a mode, a size and a rate, the ceiling kept",
                      holds(true, 0x0B6F, 0x0000));
        // The bus clock the chip makes at another rate of the core's, and the
        // division the same hertz are there.
        const uint32_t other = C::template pclk_hz_at<Desk::host>(hz / 2u);
        Host::commit(hz / 2u);
        const bool moved = Host::reference_hz() == other && runs_at(Rate::div2) == spi_v2_rate_for(other, pclk / 64u);
        Host::commit(hz);
        bench.verdict("commit() resolves the ceiling again on the new clock, and on the old one's return",
                      moved && Host::reference_hz() == pclk && runs_at(Rate::div2) == Rate::div64);

        // A second init() with no release() between, over a block that runs.
        cfg.max_sck_hz = 0;
        bench.verdict("init() over a running block starts it again, and a request is exact",
                      Host::init(Desk::clock, cfg) && !Host::ceiling_clock() &&
                          transact<Host>(shapes[0], SpiMode::mode0, Size::bits8, 7, *clock, SpiEngine::polled));

        // The bit order is the bus's: it outlives a request's own changes.
        const bool turned = Host::bit_order(true) && Host::lsb_first() &&
                            transact<Host>(shapes[0], SpiMode::mode0, Size::bits8, 5, *clock, SpiEngine::polled) &&
                            transact<Host>(shapes[0], SpiMode::mode1, Size::bits16, 3, *clock, SpiEngine::polled);
        const bool back = Host::bit_order(false) && !Host::lsb_first() &&
                          transact<Host>(shapes[0], SpiMode::mode1, Size::bits16, 3, *clock, SpiEngine::polled);
        bench.verdict("bit_order(): LSB first at both ends, exact across a change of mode, and back", turned && back);

        Client::release();
        Host::release();
        bench.verdict("release() closes the clock gate at both ends, and lets the client's line go",
                      !H::bus_clock() && !P::bus_clock() && ClientLine::users() == 0u);
        quiet();
    }

    // =============================================================================
    // n - the interrupt line
    // =============================================================================
    // Table 126: three enables, and the flags behind each. The controller's
    // line stays disabled, its pending bit is the witness.

    template <typename S>
    static bool raises(void (*enable)(bool), uint32_t bit, uint32_t flag) {
        S::txe_interrupt(false);
        S::rxne_interrupt(false);
        S::error_interrupt(false);
        settle();   // the line down before its pending bit is cleared, or it pends again
        Desk::clear_pending(S::irq);
        settle();
        const bool quiet_before = !Desk::pending(S::irq) && S::isr() == 0u;
        enable(true);
        settle();
        const bool up = Desk::pending(S::irq);
        const bool named = S::isr() == flag && enables(S::regs().CR2) == bit;
        enable(false);
        settle();
        Desk::clear_pending(S::irq);
        settle();
        return quiet_before && up && named && !Desk::pending(S::irq);
    }
    template <typename S>
    static bool on_txe() {
        return raises<S>([](bool on) { S::txe_interrupt(on); }, Cr2::txeie, SpiV2Flag::txe);
    }
    template <typename S>
    static bool on_rxne() {
        return raises<S>([](bool on) { S::rxne_interrupt(on); }, Cr2::rxneie, SpiV2Flag::rxne);
    }
    template <typename S>
    static bool on_error(uint32_t flag) {
        return raises<S>([](bool on) { S::error_interrupt(on); }, Cr2::errie, flag);
    }

    static void interrupts() {
        auto& bench = Desk::bench;
        quiet();
        C::Interrupts::disable(H::irq);
        C::Interrupts::disable(P::irq);
        bench.verdict("TXE under TXEIE, both instances", on_txe<H>() && on_txe<P>());

        const Config c{.clock = Desk::fastest};
        (void)link(c);
        P::data(0);
        H::data(0x5A);
        (void)at_rest();
        bench.verdict("RXNE under RXNEIE, both instances", on_rxne<H>() && on_rxne<P>());
        P::data(0);
        H::data(0x5B);
        (void)at_rest();
        bench.verdict("OVR under ERRIE, both instances", on_error<H>(Sr::ovr) && on_error<P>(Sr::ovr));
        done();

        quiet();
        (void)H::configure(c);
        H::enable();
        H::software_select(true);
        settle();
        bench.verdict("MODF under ERRIE", on_error<H>(Sr::modf));
        H::software_select(false);
        (void)H::clear_mode_fault();

        if (too_slow_for_crc_next()) {
            bench.skip("CRCERR under ERRIE: this core cannot set CRCNEXT within a frame of 2048 bus cycles");
        } else {
            (void)summed({.clock = Rate::div256, .crc = true}, 0x0009, 2);
            bench.verdict("CRCERR under ERRIE, both instances", on_error<H>(Sr::crcerr) && on_error<P>(Sr::crcerr));
            done();
        }
        quiet();
    }

    // =============================================================================
    // s - a request on the engines cut short
    // =============================================================================
    // A block in flight ended by something else than its last frame. Each time
    // the select and the D/C go high, the block's interrupts go down, whoever
    // waits is told once or not at all, and the next request finds a clean
    // block. The request cut is a command alone, for its D/C is low.

    static constexpr uint8_t doomed = 60;
    static bool in_flight(Rate clock) {
        cmd_.fill(0x5A);
        if (!listen(SpiMode::mode0, Size::bits8)) {
            return false;
        }
        typename DmaHost::Request r{};
        r.cs = HostNss::ref();
        r.dc = DcPad::ref();
        r.cmd = lend<Lease::reply>(static_cast<const uint8_t*>(cmd_.data()));
        r.cmd_len = doomed;
        r.clock = clock;
        r.engine = SpiEngine::dma;
        ends_ = 0;
        const SpiStart s = DmaHost::start(r);
        const bool heard = wait([] { return ear_.heard >= 2u; }, patience(4, r.bits, clock));
        return !s.ended && heard && ends_ == 0u && !HostNss::read() && !DcPad::read();
    }
    static bool let_go() { return lines_high() && enables(H::regs().CR2) == 0u; }
    /// The block in flight ended by itself, with a fault, told once.
    static bool faults(Rate clock) {
        const bool once = wait([] { return ends_ != 0u; }, patience(doomed, Size::bits8, clock));
        settle();
        return once && ends_ == 1u && DmaHost::status() == spi_dma_fault && let_go();
    }

    static void cut_short() {
        auto& bench = Desk::bench;
        if constexpr (!engines) {
            bench.skip_rest("this desk names no DMA engines");
        } else {
            quiet();
            const auto tempo_now = tempo();
            if (!tempo_now) {
                bench.skip_rest("this core is too slow for a client in its interrupt, even at PCLK/256");
                return;
            }
            const Rate clock = *tempo_now;
            constexpr uint32_t hz = Desk::Clock::hz;
            HostNss::output(true);
            DcPad::output(true);
            const typename DmaHost::Config cfg{.sck_speed = Desk::speed, .mosi_speed = Desk::speed};
            (void)DmaHost::init(Desk::clock, cfg);
            const auto next = [&](SpiEngine engine, SpiMode mode = SpiMode::mode0) {
                return transact<DmaHost>(shapes[0], mode, Size::bits8, 7, clock, engine);
            };

            // The receive engine stops and the transmit one goes on: the frame
            // after the one that fills the buffer raises OVR (28.3.10).
            bool ok = in_flight(clock);
            Desk::HostRx::stop();
            ok = faults(clock) && ok;
            bench.verdict("a receive engine that stops: the overrun ends the request spi_dma_fault", ok);
            bench.verdict("and the next one, on the engines, is exact", next(SpiEngine::dma));
            ok = in_flight(clock);
            Desk::HostRx::stop();
            ok = faults(clock) && ok;
            const bool left_behind = H::rx_ready();
            DmaHost::prime(SpiMode::mode0, clock);
            bench.verdict("prime() after a fault finds the frame it left, and puts the block right",
                          ok && left_behind && !H::rx_ready() && !H::overrun() && H::enabled());
            bench.verdict("and the next one, polled, is exact", next(SpiEngine::polled));

            // SPE and MSTR taken away under it (28.3.10).
            ok = in_flight(clock);
            H::software_select(true);
            bench.verdict("a mode fault ends the request spi_dma_fault", faults(clock) && ok);
            bench.verdict("and the next one is exact", next(SpiEngine::dma));

            ok = in_flight(clock);
            const bool back = DmaHost::recover();
            bench.verdict("recover() under a block: the lines let go, no end told", ok && back && let_go() && ends_ == 0u);
            bench.verdict("and the next one is exact", next(SpiEngine::dma));

            // A clock's forced change: the program is told of the loss by
            // clock_lost(), once, and not by the vector.
            ok = DmaHost::prepare(hz) == ClockReady::ready && in_flight(clock);
            ok = DmaHost::prepare(hz) == ClockReady::busy && ok;
            ok = DmaHost::fail_over(hz / 2u) && ok;
            const bool lost = DmaHost::clock_lost();
            bench.verdict("fail_over() under a block: cut, told once by clock_lost(), the new clock taken",
                          ok && let_go() && ends_ == 0u && lost && !DmaHost::clock_lost() &&
                              DmaHost::reference_hz() == C::template pclk_hz_at<Desk::host>(hz / 2u));
            (void)DmaHost::fail_over(hz);
            bench.verdict("with nothing in flight it loses nothing, and the next one is exact",
                          !DmaHost::clock_lost() && next(SpiEngine::dma));

            ok = in_flight(clock);
            ok = DmaHost::init(Desk::clock, cfg) && ok;
            HostNss::set();   // the select of a request init() knows nothing about
            bench.verdict("init() under a block: the next one is taken, and exact", ok && next(SpiEngine::dma));

            // ERRIE left up by a program, and an error under it with no block in
            // flight: the vector drops the enable and tells no end.
            ends_ = 0;
            H::error_interrupt(true);
            H::software_select(true);
            settle();
            const bool dropped = H::mode_fault() && enables(H::regs().CR2) == 0u && ends_ == 0u;
            bench.verdict("an error with no block in flight: ERRIE dropped, no end told", dropped && DmaHost::recover());

            // CRCERR is no error of a block without a checksum: a program's own
            // link left it, and handed the block back as the host had it. The
            // flag outlives SPE, and no reset has cleared it.
            if (too_slow_for_crc_next()) {
                bench.skip("a CRCERR left standing: this core cannot set CRCNEXT within a frame of 2048 bus cycles");
            } else {
                (void)next(SpiEngine::dma);
                (void)summed({.clock = Rate::div256, .crc = true}, 0x0009, 2);
                done();
                const bool standing = H::crc_error();
                bench.verdict("a CRCERR left standing by a program: the block after it is exact, the flag cleared",
                              standing && next(SpiEngine::dma, SpiMode::mode1) && !H::crc_error());
            }

            ok = in_flight(clock);
            DmaHost::release();
            const bool high = lines_high();
            Client::release();
            bench.verdict("release() under a block: the lines let go, the clock gate closed, no line held",
                          ok && high && ends_ == 0u && !H::bus_clock() && HostLine::users() == 0u);
            ok = DmaHost::init(Desk::clock, cfg) && next(SpiEngine::dma);
            bench.verdict("and an init() after it brings the host back", ok);
            Client::release();
            DmaHost::release();
            quiet();
        }
    }

    // =============================================================================
    // t - the client task's verbs
    // =============================================================================
    // SpiClient frame by frame, the host's end written by hand.

    static void client_verbs() {
        auto& bench = Desk::bench;
        quiet();
        HostNss::output(true);
        bench.verdict("init() with a configuration the chapter forbids answers false",
                      !Client::init(Desk::clock, {.crc = true, .crc_polynomial = 0x0006}));
        const bool told = Client::init(Desk::clock, {.mode = SpiMode::mode3, .bits = Size::bits16, .lsb_first = true,
                                                     .nss = Nss::software, .direction = Direction::receive_only,
                                                     .crc = true, .crc_polynomial = 0x1021});
        const uint32_t cr1 = P::regs().CR1;
        const bool sized = Client::bits() == Size::bits16;
        Client::select(false);
        const bool off = !P::software_selected();
        Client::select(true);
        bench.verdict("init() writes the whole of a client's configuration, SPE down, and select() moves SSI",
                      told && cr1 == 0x2E9Bu && P::crc_polynomial() == 0x1021u && sized && off &&
                          P::software_selected());

        const Config c{.clock = Desk::fastest};
        wires(c);
        (void)H::configure(c);
        H::enable();
        (void)Client::init(Desk::clock, {.miso_speed = Desk::speed});
        const bool empty = Client::writable();
        Client::enable(word(End::client, 0, c.bits));
        const bool nothing = !Client::selected() && !Client::poll() && empty && !Client::writable();
        HostNss::clear();
        settle();
        bool ok = Client::selected();
        for (uint8_t i = 0; i < 4u; ++i) {
            H::data(word(End::host, i, c.bits));
            ok = at_rest() && came<P>(Sr::rxne) && ok;
            const auto in = Client::poll();
            ok = ok && Client::writable();
            Client::write(word(End::client, i + 1u, c.bits));
            ok = ok && in && *in == word(End::host, i, c.bits) && H::data(c.bits) == word(End::client, i, c.bits) &&
                 !Client::poll();
        }
        HostNss::set();
        settle();
        bench.verdict("selected() follows the pad, poll() gives each frame once and nothing before it",
                      nothing && ok && !Client::selected());

        // The client's own pull: nobody drives the wire, and a client nobody
        // selects must not feel selected. A board's resistor may hold the wire
        // the other way, and then the pad has nothing to show.
        HostNss::release();
        ClientNss::function(Desk::client_pins.nss.function, {.pull = Desk::pull_up});
        settle();
        if (!ClientNss::read()) {
            bench.skip("the client's pull-up: a resistor on the select's wire holds it low");
        } else {
            HostNss::output(false);
            settle();
            HostNss::release();
            (void)Client::init(Desk::clock, {});
            settle();
            bench.verdict("a select nobody drives reads high, by the client's own pull", !Client::selected());
        }
        HostNss::output(true);

        // A listener whose answer line is its own to open: the host's pull-up
        // says ones wherever the client, which answers zeros, does not drive.
        HostMiso::function(Desk::host_pins.miso.function, {.pull = Desk::pull_up});
        (void)Client::init(Desk::clock, {.drive_output = false, .miso_speed = Desk::speed});
        Client::enable(0);
        HostNss::clear();
        const auto line_says = [] {
            settle();
            H::data(0);
            (void)came<H>(Sr::rxne);
            (void)came<P>(Sr::rxne);
            Client::write(0);
            (void)Client::poll();
            return H::data(Size::bits8);
        };
        const uint16_t dark = line_says();
        Client::drive_output(true);
        const uint16_t open = line_says();
        Client::drive_output(false);
        const uint16_t dark_again = line_says();
        (void)at_rest();
        HostNss::set();
        bench.verdict("a dark listener drives nothing until drive_output() opens its line, and after it closes it",
                      dark == 0xFFu && open == 0x00u && dark_again == 0xFFu);
        done();
        Client::release();
        quiet();
    }

    // =============================================================================
    // w - a window cut in the middle of a frame
    // =============================================================================
    // The select rises inside the third frame of three. RXNE never comes for
    // it, so the run ends `closed` with the two whole ones. What the shifter
    // does with the part of a frame the chapter does not say, and a client
    // starts again from init() for its next window (docs/st/spi_v2.md).

    static void cut_window() {
        auto& bench = Desk::bench;
        using RunEnd = typename Client::RunEnd;
        quiet();
        if (!tempo()) {
            bench.skip_rest("this core is too slow for a host in its interrupt, even at PCLK/256");
            return;
        }
        HostNss::output(true);
        C::Interrupts::enable(H::irq);
        for (const Verb v : {Verb::exchange, Verb::receive, Verb::answer}) {
            const char* const name = v == Verb::exchange  ? "exchange()"
                                     : v == Verb::receive ? "receive()"
                                                          : "answer()";
            // answer() counts the answers it wrote, and the third went in as
            // the second frame began.
            const bool cut = run<uint8_t>(v, SpiMode::mode0, Size::bits8, 3, 3, RunEnd::closed, v == Verb::answer ? 3 : 2, 0,
                                          false, true);
            if (!pump_.inside) {
                bench.skip("this core was late: the select rose after the frame and not inside it");
                continue;
            }
            bench.verdict(name, " cut in the middle of its third frame: closed, the two whole ones exact", cut);
            bench.verdict(name, " in the next window: every frame exact",
                          run<uint8_t>(v, SpiMode::mode0, Size::bits8, 3, 3,
                                       v == Verb::answer ? RunEnd::closed : RunEnd::complete, 3));
        }
        C::Interrupts::disable(H::irq);
        Client::release();
        quiet();
    }

    // =============================================================================
    // x - the engines in trouble
    // =============================================================================
    // What the engines meet that is not the block's doing: an address the
    // controller cannot reach, a receive engine held while the frames come, and
    // other transfers beside them - what those share with the engines is the
    // desk's to say, and is printed. What must hold is one end told,
    // the right status, both lines let go, and the next requests exact.

    static bool ends_with(const typename DmaHost::Request& r, uint8_t due) {
        const bool once = wait([] { return ends_ != 0u; }, patience(r.len, r.bits, r.clock));
        settle();   // a second end would have come by now
        const bool ok = once && ends_ == 1u && DmaHost::status() == due && let_go();
        if (!ok) {
            say("ends told ", static_cast<uint32_t>(ends_), ", status ", DmaHost::status(), " for ", due, ", select ",
                HostNss::read(), ", D/C ", DcPad::read());
        }
        return ok;
    }

    static void trouble() {
        auto& bench = Desk::bench;
        if constexpr (!engines) {
            bench.skip_rest("this desk names no DMA engines");
        } else {
            quiet();
            const auto clock = tempo();
            if (!clock) {
                bench.skip_rest("this core is too slow for a client in its interrupt, even at PCLK/256");
                return;
            }
            const typename DmaHost::Config cfg{.sck_speed = Desk::speed, .mosi_speed = Desk::speed};
            const auto host_up = [&cfg] {
                HostNss::output(true);
                DcPad::output(true);
                return DmaHost::init(Desk::clock, cfg);
            };
            const auto next = [&] {
                return transact<DmaHost>(shapes[0], SpiMode::mode0, Size::bits8, 9, *clock, SpiEngine::dma) &&
                       transact<DmaHost>(shapes[4], SpiMode::mode3, Size::bits16, 5, *clock, SpiEngine::polled);
            };
            (void)host_up();

            if constexpr (requires { Desk::nowhere(true); }) {
                for (const bool source : {true, false}) {
                    (void)listen(SpiMode::mode0, Size::bits8);
                    auto r = request<DmaHost>(shapes[0], SpiMode::mode0, Size::bits8, 40, *clock, SpiEngine::dma);
                    if (source) {
                        r.tx = lend<Lease::reply>(Desk::nowhere(source));
                    } else {
                        r.rx = lend<Lease::reply>(const_cast<uint8_t*>(Desk::nowhere(source)));
                    }
                    ends_ = 0;
                    const bool away = !DmaHost::start(r).ended;
                    bench.verdict(source ? "a source out of the controller's reach"
                                         : "a destination out of the controller's reach",
                                  ": spi_dma_fault told once, both lines high", away && ends_with(r, spi_dma_fault));
                    bench.verdict("the next ones are exact, on the engines and in the loop", next());
                }
            } else {
                bench.skip("this desk names no address its engines cannot reach");
            }

            // The receive engine left without its request for half of the run:
            // more frames than the one the buffer keeps, and the request is back
            // while the clock still runs.
            {
                (void)listen(SpiMode::mode0, Size::bits8);
                const auto r = request<DmaHost>(shapes[0], SpiMode::mode0, Size::bits8, longest, *clock, SpiEngine::dma);
                ends_ = 0;
                const bool away = !DmaHost::start(r).ended;
                H::dma_receive(false);
                pause(longest / 2u * frame_cycles(Size::bits8, *clock));
                H::dma_receive(true);
                bench.verdict("a receive engine kept waiting until a frame is lost: spi_dma_fault told once, both lines high",
                              away && ends_with(r, spi_dma_fault));
                bench.verdict("and the next ones are exact, on the engines and in the loop", next());
            }
            Client::release();   // first: the host's wires let go are edges to a client that runs
            DmaHost::release();

            if constexpr (requires { Desk::others(true); }) {
                beside_others(host_up);
            } else {
                bench.skip("this desk has no other copies to run");
            }
            quiet();
        }
    }
    /// The engines beside copies that never pause. The bytes and the statuses
    /// are judged; how long they took is printed.
    static void beside_others(auto host_up) {
        auto& bench = Desk::bench;
        constexpr uint8_t rounds = 10;
        const Config c{.clock = Desk::dma_fastest};
        const auto blocks_in = [&c](bool& ok) {
            const uint32_t t0 = Desk::cycles();
            for (uint8_t i = 0; i < rounds; ++i) {
                ok = blocks(c, 61) && ok;
                done();
            }
            return (Desk::cycles() - t0) / rounds;
        };
        quiet();
        bool ok = true;
        const uint32_t alone = blocks_in(ok);
        Desk::others(true);
        const uint32_t beside = blocks_in(ok);
        bench.verdict("beside other copies: ten blocks of 61 bytes, both ends on the engines at the fastest rate, exact", ok);
        say("a block of 61 lasts ", alone, " cycles alone and ", beside, " beside them, the core's part included");
        // The waits feed the copies too, and a turn of them costs more.
        const auto clock = tempo();
        if (clock) {
            ok = host_up();
            for (uint8_t i = 0; i < rounds; ++i) {
                ok = transact<DmaHost>(shapes[0], SpiMode::mode0, Size::bits8, longest - 1u, *clock, SpiEngine::dma) && ok;
            }
            bench.verdict("beside other copies: ten requests of 99 frames on the engines, spi_ok and exact", ok);
            Client::release();
            DmaHost::release();
        } else {
            bench.skip("beside those copies this core is too slow for a client in its interrupt");
        }
        Desk::others(false);
        bench.verdict("and the copies are exact themselves", Desk::others_right());
        say(Desk::others_share);
    }

    // ---- the state the vectors share with the letters ----------------------------------

    static inline Ear ear_{};
    static inline Pump pump_{};
    static inline volatile uint32_t ends_ = 0;
    static inline volatile bool by_hand_ = false;   ///< the engines are the letter's, not the host task's
    static inline volatile uint8_t host_flags_ = 0;
    static inline volatile uint8_t client_flags_ = 0;
};

} // namespace brio
