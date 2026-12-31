/*
 * spi_v3_suite.hpp
 *
 * The test suite of ST's SPI / I2S block, version 3 (brio/st/spi_v3.hpp):
 * one set of letters for every chip that carries the block, and for its
 * model on a PC. It judges the driver against the block's description, the
 * manual's (RM0444 chapter 35, RM0440 chapter 42, the same text) and the
 * registers' (brio/st/regs/spi_v3.hpp), and it judges nothing else: not the
 * core that runs it, not its compiler, not the family's other drivers. So a
 * chip runs it once for the version, and a second chip with the same block
 * needs it only to prove its table.
 *
 * THE LINK is two instances of one chip on four wires, SCK, MISO, MOSI and
 * NSS, the first instance the host and the second the client. On a board
 * they are jumpers; on a PC they are SimPads::join().
 *
 * THE DESK is the type the suite is a template over, everything that is not
 * the block:
 *
 *     struct Desk {
 *         using Chip = ...;                  // the chip's table of the block (SpiV3Chip)
 *         using Clock = ...;                 // the program's clock, running, and
 *         static constexpr Clock clock{};    // one object of it
 *         static constexpr uint8_t host = 1, client = 2;               // the instances
 *         static constexpr StSpiPins<Chip::PinSel> host_pins{...}, client_pins{...};   // all four pads each
 *         static constexpr Chip::PinSel dc{...};                       // a free pad, the host's D/C line
 *         static constexpr auto pull_up = ..., pull_down = ...;        // the family's words
 *         static constexpr Chip::PinSpeed speed = ...;                 // what the wires can carry,
 *         static constexpr SpiClock fastest = SpiClock::div2;          // and up to which rate
 *         using HostTx = ..., HostRx = ..., ClientTx = ..., ClientRx = ...;   // DMA engines, or Chip::NoEngine
 *         static constexpr SpiClock dma_fastest = SpiClock::div4;      // four channels keep up with it
 *         static uint32_t cycles();          // a counter at the block's clock, 32 bits, that
 *                                            // interrupts masked for long do not stop
 *         static void idle();                // one turn of a wait with no register in it
 *         static bool pending(Chip::Irq);    // the interrupt controller's pending bit
 *         static void clear_pending(Chip::Irq);
 *         using Console = ...;               // where print() goes
 *         static inline ... bench;           // a TestBench, or anything with its verdicts' verbs
 *     };
 *     using Suite = brio::SpiV3Suite<Desk>;
 *
 * The program binds Suite::host_isr() to the host instance's vector,
 * Suite::client_isr() to the client's (both, where the two share one),
 * Suite::dma_isr() to every channel's, calls Suite::letters() once and
 * drives the bench's menu.
 *
 * HOW A VERDICT STAYS INDEPENDENT OF THE CORE. The core is slower than the
 * wire in some images and on some chips, so no letter needs it to be quick:
 *
 *  - a BURST lives in the FIFOs: both ends loaded first, the host enabled,
 *    nothing touched until the wire is at rest. The frames are the block's
 *    own work at any rate, and so is the time they take;
 *  - an EXCHANGE IN STEP is as long as one likes: the suite is both ends, and
 *    writes a frame at the host only when its answer waits at the client;
 *  - where a task must keep up by itself, a client in its interrupt, the rate
 *    is chosen by tempo() from the polling loop's cost, measured here;
 *  - a time is judged in the block's clock, as the difference of two runs,
 *    within two turns of the polling loop that reads its end;
 *  - what the core costs is printed and fails nothing.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <algorithm>
#include <array>
#include <optional>
#include <span>

#include "kernel/borrowed.hpp"
#include "st/spi_v3.hpp"
#include "util/dma_owner.hpp"
#include "util/print.hpp"
#include "util/register.hpp"

namespace brio {

template <typename Desk>
class SpiV3Suite {
    using C = typename Desk::Chip;
    using Regs = SpiV3Regs;
    using Cr1 = Regs::Cr1;
    using Cr2 = Regs::Cr2;
    using Sr = Regs::Sr;
    /// The two ends' resources.
    using H = SpiV3<C, Desk::host>;
    using P = SpiV3<C, Desk::client>;
    /// The tasks over them. The host without engines and the host with them
    /// are two tasks on one instance: each letter init()s the one it uses.
    using Host = SpiV3Host<C, Desk::host, Desk::host_pins>;
    using DmaHost = SpiV3Host<C, Desk::host, Desk::host_pins, typename Desk::HostTx, typename Desk::HostRx>;
    using Client = SpiV3Client<C, Desk::client, Desk::client_pins>;

    using HostSck = typename C::template Pad<Desk::host_pins.sck>;
    using HostMiso = typename C::template Pad<Desk::host_pins.miso>;
    using HostMosi = typename C::template Pad<Desk::host_pins.mosi>;
    using HostNss = typename C::template Pad<Desk::host_pins.nss>;
    using ClientSck = typename C::template Pad<Desk::client_pins.sck>;
    using ClientMiso = typename C::template Pad<Desk::client_pins.miso>;
    using ClientMosi = typename C::template Pad<Desk::client_pins.mosi>;
    using ClientNss = typename C::template Pad<Desk::client_pins.nss>;
    using DcPad = typename C::template Pad<Desk::dc>;

    static constexpr bool engines = Desk::HostTx::present;
    static_assert(engines == Desk::HostRx::present && engines == Desk::ClientTx::present &&
                      engines == Desk::ClientRx::present,
                  "the desk names all four DMA engines or none");
    static_assert(C::template engine_claimed<typename Desk::ClientTx,
                                             DmaOwner<DmaPeriph::spi, Desk::client, DmaSignal::tx>>());
    static_assert(C::template engine_claimed<typename Desk::ClientRx,
                                             DmaOwner<DmaPeriph::spi, Desk::client, DmaSignal::rx>>());

public:
    SpiV3Suite() = delete;

    static void letters() {
        auto& b = Desk::bench;
        b.letter('a', "the registers of every instance against their description, no wire", registers);
        b.letter('b', "the driver's verbs: what each writes, and what is refused while SPE stands", verbs);
        b.letter('c', "frames: four modes, both bit orders, 4 to 16 bits", frames);
        b.letter('d', "the eight rates, timed", rates);
        b.letter('e', "the select: the client's input, the mode fault, the two hardware outputs", select);
        b.letter('f', "the checksum: 8 and 16 bits, both ends, and a wrong one", checksum);
        b.letter('g', "the TI protocol", ti);
        b.letter('h', "the overrun, and the two disable procedures", overrun);
        b.letter('i', "DMA: a block, packed frames, the checksum on the engines", dma);
        b.letter('j', "the host task: every shape of a request, a refusal, a stall", host_task);
        b.letter('k', "the client task: its three runs and how each ends", client_task);
        b.letter('l', "one-way links: receive only, and the single line", one_way);
        b.letter('n', "the interrupt line, source by source", interrupts);
    }

    // ---- what the vectors run ------------------------------------------------------

    /// The host instance's vector: the pump of the client's letters, or the
    /// end of a request that lost a frame on the engines.
    static void host_isr() {
        if (pump_.live) {
            pump();
        } else if constexpr (engines) {
            if (DmaHost::error_isr()) {
                ended_ = true;
            }
        }
    }
    /// The client instance's: the listener of the host's letters.
    static void client_isr() {
        if (!ear_.live) {
            return;
        }
        if ((Client::isr() & SpiFlag::rxne) != 0u) {
            if (const auto in = Client::poll()) {
                ear_.take(*in, DcPad::read());
                Client::write(word(End::client, ear_.heard + 1u, Client::bits()));
            }
        }
    }
    /// Every DMA channel's.
    static void dma_isr() {
        if constexpr (engines) {
            if (!by_hand_) {
                if (DmaHost::dma_isr()) {
                    ended_ = true;
                }
                return;
            }
            host_flags_ = static_cast<uint8_t>(host_flags_ | Desk::HostRx::service());
            client_flags_ = static_cast<uint8_t>(client_flags_ | Desk::ClientRx::service());
            (void)Desk::HostTx::service();
            (void)Desk::ClientTx::service();
        }
    }

private:
    // =============================================================================
    // The instruments
    // =============================================================================

    enum class End : uint8_t { host, client };

    static constexpr uint8_t width(SpiDataSize d) { return spi_data_bits(d); }
    static constexpr SpiDataSize size_of(uint8_t bits) { return *spi_data_size_of(bits); }
    static constexpr std::array<SpiMode, 4> modes{SpiMode::mode0, SpiMode::mode1, SpiMode::mode2, SpiMode::mode3};
    static constexpr std::array<const char*, 4> mode_name{"mode 0", "mode 1", "mode 2", "mode 3"};
    static constexpr std::array<const char*, 8> rate_name{"PCLK/2",  "PCLK/4",  "PCLK/8",   "PCLK/16",
                                                          "PCLK/32", "PCLK/64", "PCLK/128", "PCLK/256"};

    /// Frame `i` of what an end sends. Every bit moves from one frame to
    /// another and the two ends' streams differ, so a frame repeated, lost,
    /// reversed, or read one bit out of place is a different number.
    static constexpr uint16_t word(End from, uint32_t i, SpiDataSize d) {
        uint32_t x = (i + 1u) * 0x9E37'79B9UL + (from == End::client ? 0x7F4A'7C15UL : 0u);
        x ^= x >> 15;
        x *= 0x85EB'CA6BUL;
        x ^= x >> 13;
        return static_cast<uint16_t>(x & spi_frame_mask(d));
    }

    template <typename... A>
    static void say(const A&... args) {
        print(typename Desk::Console{}, "    ", args..., crlf);
    }
    /// A frame that is not what it should be, in the words a reader wants.
    static void differs(const char* where, uint32_t i, SpiDataSize d, uint16_t got, uint16_t due) {
        say(where, " frame ", i, " of ", width(d), " bits: ", hex(got), " for ", hex(due));
    }

    // ---- time -----------------------------------------------------------------------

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
    static void pause(uint32_t us) {
        (void)wait([] { return false; }, us * (Desk::Clock::hz / 1'000'000UL));
    }
    /// A pad's pull moves a wire: 55 kOhm at most against two pads and a
    /// jumper, some 40 pF, is a time constant of 2.2 us; nine of them.
    static void settle() { pause(20); }

    /// What one turn of the driver's polling loop costs this core, in the
    /// block's clock and rounded up: the resolution of every time below. The
    /// loop is asked for a flag that stays down and runs out of its budget.
    static uint32_t turn() {
        constexpr uint32_t looks = 256;
        const uint32_t t0 = Desk::cycles();
        (void)H::wait_sr(Sr::bsy, true, looks - 1u);
        return (Desk::cycles() - t0 + looks - 1u) / looks;
    }
    /// The fastest rate whose frame lasts `turns` turns of the polling loop
    /// or more on this core; nothing when even PCLK/256 is too fast.
    static std::optional<SpiClock> rate_of(SpiDataSize d, uint32_t turns) {
        const uint32_t need = turns * turn();
        for (uint8_t code = 0; code < 8u; ++code) {
            if (frame_cycles(d, static_cast<SpiClock>(code)) >= need) {
                return static_cast<SpiClock>(code);
            }
        }
        return {};
    }
    /// The rate for a client that answers from its interrupt. It has one
    /// frame's time between two frames for an entry, some seven register
    /// accesses and the code around them, while the host's loop runs on the
    /// same core: forty turns hold them all.
    static std::optional<SpiClock> tempo() { return rate_of(SpiDataSize::bits8, 40); }
    static uint32_t frame_cycles(SpiDataSize d, SpiClock c) {
        return static_cast<uint32_t>(width(d)) * spi_division(c);
    }

    // ---- the link -------------------------------------------------------------------

    /// Both instances out of their reset line, clocked, every pad let go.
    static void quiet() {
        pump_ = {};
        ear_ = {};
        ended_ = false;
        HostSck::release();
        HostMiso::release();
        HostMosi::release();
        HostNss::release();
        ClientSck::release();
        ClientMiso::release();
        ClientMosi::release();
        ClientNss::release();
        DcPad::release();
        H::bus_clock(true);
        H::reset();
        P::bus_clock(true);
        P::reset();
    }
    /// The three signal wires handed to the blocks. A disabled host drives
    /// nothing, so its pad's pull holds the clock where the mode rests it:
    /// "SCK must be settled at an idle state level corresponding to the
    /// selected polarity before the SPI slave is enabled" (35.5.8).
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
    static void wires(const SpiConfig& c) { wires(c.format == SpiFrameFormat::motorola && spi_cpol(c.mode)); }

    /// The client's half of a link's configuration, the host's given.
    static SpiConfig answering(SpiConfig c) {
        c.role = SpiRole::client;
        c.nss = SpiNss::software;   // selected by SSI, but where a letter is about the pad
        return c;
    }

    // ---- a burst ----------------------------------------------------------------------

    /// What came of one: the frames each end took in, and the time from the
    /// host's enable to a wire at rest.
    struct Burst {
        bool ran = false;
        uint32_t cycles = 0;
        uint8_t heard = 0;      ///< by the client
        uint8_t answered = 0;   ///< by the host
        std::array<uint16_t, 8> at_client{};
        std::array<uint16_t, 8> at_host{};
    };
    /// The most frames a FIFO is loaded with: four of a byte, as two packed
    /// pairs (35.5.9: byte by byte it takes three), or two half-words.
    static constexpr uint8_t most(SpiDataSize d) { return spi_frame_is_halfword(d) ? 2 : 4; }

    template <typename S>
    static void load(End from, SpiDataSize d, uint8_t n) {
        if (n == 4u) {
            for (uint8_t i = 0; i < 4u; i = static_cast<uint8_t>(i + 2u)) {
                S::data_halfword(static_cast<uint16_t>(word(from, i, d) | word(from, i + 1u, d) << 8));
            }
            return;
        }
        for (uint8_t i = 0; i < n; ++i) {
            S::data(d, word(from, i, d));
        }
    }
    template <typename S>
    static uint8_t unload(SpiDataSize d, std::array<uint16_t, 8>& into) {
        uint8_t n = 0;
        while (S::rx_level() != 0u && n < into.size()) {
            into[n++] = S::data(d);
        }
        return n;
    }
    /// The host's wire at rest: 35.5.9's own test, on the driver's bounds.
    static bool at_rest() {
        return H::wait_sr(Sr::ftlvl, false, H::ftlvl_spins) && H::wait_sr(Sr::bsy, false, H::bsy_spins);
    }

    /// Both ends configured and loaded, the client enabled, then the host:
    /// `n` frames that cross with nothing of the core's in them. The ends are
    /// left enabled; done() closes them.
    static Burst burst(const SpiConfig& host, const SpiConfig& client, uint8_t n) {
        Burst b;
        wires(host);
        if (!H::configure(host) || !P::configure(client)) {
            return b;
        }
        P::enable();
        load<P>(End::client, client.bits, n);
        load<H>(End::host, host.bits, n);
        {
            typename C::Guard guard;   // nothing but the wire between the two readings
            const uint32_t t0 = Desk::cycles();
            H::enable();
            b.ran = at_rest();
            b.cycles = Desk::cycles() - t0;
        }
        b.answered = unload<H>(host.bits, b.at_host);
        b.heard = unload<P>(client.bits, b.at_client);
        return b;
    }
    static void done() {
        (void)H::disable();
        (void)P::disable();
    }
    static Burst burst(const SpiConfig& host, uint8_t n) { return burst(host, answering(host), n); }

    /// Both ends of it exact, or the first frame that is not, said.
    static bool exact(const Burst& b, SpiDataSize d, uint8_t n) {
        bool ok = b.ran && b.heard == n && b.answered == n;
        if (!ok) {
            say(width(d), " bits, ", n, " frames: ran ", b.ran, ", heard ", b.heard, ", answered ", b.answered);
        }
        for (uint8_t i = 0; ok && i < n; ++i) {
            if (b.at_client[i] != word(End::host, i, d)) {
                differs("the client's", i, d, b.at_client[i], word(End::host, i, d));
                ok = false;
            } else if (b.at_host[i] != word(End::client, i, d)) {
                differs("the host's", i, d, b.at_host[i], word(End::client, i, d));
                ok = false;
            }
        }
        return ok;
    }

    // ---- an exchange in step ---------------------------------------------------------

    /// `n` frames, one on the wire at a time, both ends served by this loop:
    /// the host's next goes in when the client's answer to it is waiting and
    /// both have read the last. For the letters that need more frames than a
    /// FIFO holds, or a register looked at between two of them. The ends are
    /// configured and enabled; `at` keeps the first frames of each.
    static bool in_step(SpiDataSize host, SpiDataSize client, uint16_t n, uint16_t from = 0) {
        for (uint16_t i = from; i < from + n; ++i) {
            P::data(client, word(End::client, i, client));
            H::data(host, word(End::host, i, host));
            const uint16_t back = H::wait_sr(Sr::rxne, true, H::bsy_spins) ? H::data(host) : uint16_t{0};
            const uint16_t in = P::wait_sr(Sr::rxne, true, H::bsy_spins) ? P::data(client) : uint16_t{0};
            if (in != word(End::host, i, host)) {
                differs("the client's", i, client, in, word(End::host, i, host));
                return false;
            }
            if (back != word(End::client, i, client)) {
                differs("the host's", i, host, back, word(End::client, i, client));
                return false;
            }
        }
        return true;
    }

    // =============================================================================
    // a - the registers
    // =============================================================================
    // Each instance's registers after the RCC's reset, and the bits that hold
    // what is written, against the description the driver is written over
    // (35.9). The enable bits stay down - SPE and I2SE would start the block,
    // CRCNEXT asks for a frame - and the select is held high by SSM and SSI
    // wherever MSTR is set, so no mode fault is staged.

    static constexpr uint32_t left_down(uint16_t offset) {
        return offset == Cr1::reg.offset        ? Cr1::spe.mask | Cr1::crcnext.mask
               : offset == Regs::I2scfgr::reg.offset ? Regs::I2scfgr::i2se.mask
                                                     : 0u;
    }
    template <uint8_t n>
    static void registers_of() {
        using S = SpiV3<C, n>;
        static constexpr std::array<const char*, 8> name{"SPI1", "SPI2", "SPI3", "SPI4",
                                                         "SPI5", "SPI6", "SPI7", "SPI8"};
        auto& bench = Desk::bench;
        S::bus_clock(true);
        S::reset();
        auto* const block = reinterpret_cast<typename C::Word*>(&S::regs());
        const auto carried = [](const Register& r) {
            return S::has_i2s_mode || (r.offset != Regs::I2scfgr::reg.offset && r.offset != Regs::I2spr::reg.offset);
        };
        bool resets = true;
        bool holds = true;
        for (const Register& r : Regs::registers) {
            if (!carried(r) || r.offset == Regs::Dr::reg.offset) {
                continue;   // no I2S here; and DR is a queue, which holds nothing yet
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
            // Every writable bit up, then every one down. A frame of less than
            // four bits is not one (35.9.2), so CR2's DS goes down to four.
            const uint32_t least = r.offset == Cr2::reg.offset ? Cr2::ds.of(3) : 0u;
            block[r.offset / 4u] = bits;
            const uint32_t up = block[r.offset / 4u];
            block[r.offset / 4u] = least;
            const uint32_t down = block[r.offset / 4u];
            block[r.offset / 4u] = r.reset;
            if (up != bits || down != least) {
                say(r.name, " wrote ", hex(bits), " read ", hex(up), ", wrote ", hex(least), " read ", hex(down));
                holds = false;
            }
        }
        bool forced = true;
        for (uint32_t ds = 0; ds < 3u; ++ds) {
            S::regs().CR2 = Cr2::ds.of(ds);
            forced = forced && Cr2::ds.in(S::regs().CR2) == 7u;
        }
        S::reset();
        bench.verdict(name[n - 1u], ": every register reads its reset value after the RCC's reset", resets);
        bench.verdict(name[n - 1u], ": every writable bit holds a one and a zero, no other bit moves", holds);
        bench.verdict(name[n - 1u], ": the three unused codes of DS read back as 8 bits", forced);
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
    // The silicon takes every one of these writes under a running SPI and
    // promises nothing for them (35.5.7 is a procedure with SPE down), so the
    // driver's refusal is the only guard there is: a false, and no register
    // moved.

    static void verbs() {
        auto& bench = Desk::bench;
        quiet();

        // The value each verb puts in the registers, in the manual's own digits
        // (35.9.1, 35.9.2), over the reset values CR1 = 0x0000, CR2 = 0x0700.
        struct Row {
            const char* name;
            bool (*verb)();
            uint16_t cr1;
            uint16_t cr2;
        };
        static constexpr Row rows[] = {
            {"role(host)", [] { return H::role(SpiRole::host); }, 0x0004, 0x0700},
            {"mode(mode1)", [] { return H::mode(SpiMode::mode1); }, 0x0001, 0x0700},
            {"mode(mode2)", [] { return H::mode(SpiMode::mode2); }, 0x0002, 0x0700},
            {"clock(div256)", [] { return H::clock(SpiClock::div256); }, 0x0038, 0x0700},
            {"clock(div4)", [] { return H::clock(SpiClock::div4); }, 0x0008, 0x0700},
            {"bit_order(lsb first)", [] { return H::bit_order(true); }, 0x0080, 0x0700},
            {"nss(software)", [] { return H::nss(SpiNss::software); }, 0x0200, 0x0700},
            {"nss(hardware_output)", [] { return H::nss(SpiNss::hardware_output); }, 0x0000, 0x0704},
            {"nss(hardware_pulse)", [] { return H::nss(SpiNss::hardware_pulse); }, 0x0000, 0x070C},
            {"direction(receive_only)", [] { return H::direction(SpiDirection::receive_only); }, 0x0400, 0x0700},
            {"direction(bidi_receive)", [] { return H::direction(SpiDirection::bidi_receive); }, 0x8000, 0x0700},
            {"direction(bidi_transmit)", [] { return H::direction(SpiDirection::bidi_transmit); }, 0xC000, 0x0700},
            {"crc(8 bits)", [] { return H::crc(true); }, 0x2000, 0x0700},
            {"crc(16 bits)", [] { return H::crc(true, SpiCrcLength::crc16); }, 0x2800, 0x0700},
            {"data_size(8 bits)", [] { return H::data_size(SpiDataSize::bits8); }, 0x0000, 0x1700},
            {"data_size(4 bits)", [] { return H::data_size(SpiDataSize::bits4); }, 0x0000, 0x1300},
            {"data_size(16 bits)", [] { return H::data_size(SpiDataSize::bits16); }, 0x0000, 0x0F00},
            {"data_size(8 bits, half)",
             [] { return H::data_size(SpiDataSize::bits8, SpiRxThreshold::half); }, 0x0000, 0x0700},
            {"frame_format(ti)", [] { return H::frame_format(SpiFrameFormat::ti); }, 0x0000, 0x0710},
            {"dma_transmit", [] { return H::dma_transmit(true); }, 0x0000, 0x0702},
            {"dma_receive", [] { return H::dma_receive(true); }, 0x0000, 0x0701},
            {"last_dma_transmit_odd", [] { return H::last_dma_transmit_odd(true); }, 0x0000, 0x4700},
            {"last_dma_receive_odd", [] { return H::last_dma_receive_odd(true); }, 0x0000, 0x2700},
        };
        bool wrote = true;
        for (const Row& r : rows) {
            H::reset();
            const bool took = r.verb();
            const uint32_t cr1 = H::regs().CR1;
            const uint32_t cr2 = H::regs().CR2;
            if (!took || cr1 != r.cr1 || cr2 != r.cr2) {
                say(r.name, " answered ", took, ", CR1 ", hex(cr1), " for ", hex(r.cr1), ", CR2 ", hex(cr2), " for ",
                    hex(r.cr2));
                wrote = false;
            }
        }
        bench.verdict("with SPE down each verb sets the bits the manual gives it, and no other", wrote);

        // configure() is the same writes in one, read back by the getters.
        H::reset();
        const SpiConfig whole{.role = SpiRole::host,
                              .mode = SpiMode::mode3,
                              .clock = SpiClock::div32,
                              .bits = SpiDataSize::bits16,
                              .lsb_first = true,
                              .crc = true,
                              .crc_length = SpiCrcLength::crc16,
                              .crc_polynomial = 0x1021,
                              .dma_transmit = true};
        const bool took = H::configure(whole);
        bench.verdict("configure() writes the whole of it, and every getter reads its part back",
                      took && H::role() == whole.role && H::mode() == whole.mode && H::clock() == whole.clock &&
                          H::data_size() == whole.bits && H::rx_threshold() == SpiRxThreshold::half &&
                          H::lsb_first() && H::nss() == SpiNss::software && !H::software_selected() &&
                          H::direction() == SpiDirection::full_duplex &&
                          H::frame_format() == SpiFrameFormat::motorola && H::crc() &&
                          H::crc_length() == SpiCrcLength::crc16 && H::crc_polynomial() == 0x1021u &&
                          H::dma_transmit() && !H::dma_receive() && !H::enabled());

        // What 35.5.7 and its neighbours forbid is refused before a store.
        const uint32_t held1 = H::regs().CR1;
        const uint32_t held2 = H::regs().CR2;
        const bool refused = !H::configure({.bits = SpiDataSize::bits12, .crc = true}) &&
                             !H::configure({.crc = true, .crc_polynomial = 0x0006}) &&
                             !H::configure({.mode = SpiMode::mode1, .nss = SpiNss::hardware_pulse}) &&
                             !H::configure({.last_dma_receive_odd = true}) && !H::crc_polynomial(0x8004) &&
                             !H::data_size(static_cast<SpiDataSize>(2));
        bench.verdict("a configuration the chapter forbids is refused, and nothing is written",
                      refused && H::regs().CR1 == held1 && H::regs().CR2 == held2 && H::crc_polynomial() == 0x1021u);

        H::reset();
        (void)H::configure({.clock = SpiClock::div256});
        H::enable();
        const uint32_t up1 = H::regs().CR1;
        const uint32_t up2 = H::regs().CR2;
        bool shut = !H::configure({}) && !H::crc_polynomial(0x1021);
        for (const Row& r : rows) {
            if (r.verb()) {
                say(r.name, " was not refused");
                shut = false;
            }
        }
        if constexpr (H::has_i2s_mode) {
            shut = shut && !H::i2s_configure({}) && !H::spi_mode();
        }
        bench.verdict("with SPE up every one of them is refused, and CR1, CR2 and CRCPR stand still",
                      shut && H::regs().CR1 == up1 && H::regs().CR2 == up2 && H::crc_polynomial() == 0x0007u);

        // The four that must work under a running SPI: the select a program
        // moves, the line's direction, the threshold of an odd last frame, and
        // the checksum's request. On a client, which no fault can stop.
        (void)P::configure({.role = SpiRole::client, .direction = SpiDirection::bidi_receive, .crc = true});
        P::enable();
        P::software_select(false);
        const bool high = !P::software_selected();
        P::software_select(true);
        P::bidi_output(true);
        P::rx_threshold(SpiRxThreshold::half);
        P::crc_next();
        bench.verdict("the select, the line's direction, the threshold and CRCNEXT move with SPE up",
                      P::enabled() && high && P::software_selected() &&
                          P::direction() == SpiDirection::bidi_transmit &&
                          P::rx_threshold() == SpiRxThreshold::half && P::crc_next_pending());
        quiet();
    }

    // =============================================================================
    // c - frames
    // =============================================================================
    // 35.5.6: four clock modes, two bit orders, thirteen sizes. The sizes a
    // byte holds cross three at a time by byte accesses and four at a time by
    // packed ones, the wider ones two at a time.

    static void frames() {
        auto& bench = Desk::bench;
        quiet();
        for (const bool lsb : {false, true}) {
            for (uint8_t m = 0; m < 4u; ++m) {
                bool ok = true;
                for (uint8_t bits = 4; ok && bits <= 16u; ++bits) {
                    const SpiConfig c{.mode = modes[m], .clock = Desk::fastest, .bits = size_of(bits), .lsb_first = lsb};
                    for (const uint8_t n : {uint8_t{1}, static_cast<uint8_t>(most(c.bits) - 1u), most(c.bits)}) {
                        ok = ok && exact(burst(c, n), c.bits, n);
                        done();
                    }
                }
                bench.verdict(mode_name[m],
                              lsb ? ", LSB first: 4 to 16 bits exact both ways" : ", MSB first: 4 to 16 bits exact both ways",
                              ok);
            }
        }

        // The two ends disagree on the order: every frame arrives reversed,
        // which is what shows that LSBFIRST is on the wire and not in both.
        bool mirrored = true;
        for (const uint8_t bits : {uint8_t{5}, uint8_t{8}, uint8_t{16}}) {
            const SpiConfig c{.clock = Desk::fastest, .bits = size_of(bits)};
            SpiConfig other = answering(c);
            other.lsb_first = true;
            const Burst b = burst(c, other, 2);
            done();
            for (uint8_t i = 0; i < 2u; ++i) {
                mirrored = mirrored && b.ran && b.at_client[i] == reversed(word(End::host, i, c.bits), bits) &&
                           b.at_host[i] == reversed(word(End::client, i, c.bits), bits);
            }
        }
        bench.verdict("ends that disagree on the bit order read each other's frames reversed", mirrored);

        // Figure 363: the bits of a byte or a half-word beyond the frame stay
        // off the wire and read back as zeros.
        const SpiConfig five{.clock = Desk::fastest, .bits = SpiDataSize::bits5};
        wires(five);
        (void)H::configure(five);
        (void)P::configure(answering(five));
        P::enable();
        P::data_byte(0xFF);
        H::data_byte(0xE0);
        H::enable();
        (void)at_rest();
        const uint8_t back = H::data_byte();
        const uint8_t in = P::data_byte();
        done();
        bench.verdict("the bits above a short frame are not sent, and read as zero", back == 0x1Fu && in == 0x00u);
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
    // 35.9.1: SCK is PCLK over 2^(BR + 1), and a burst's frames follow each
    // other with no pause (35.5.9, "Sequence handling"). So a longer burst
    // takes the added frames' bit times more than a shorter one and nothing
    // else. Each end is read by a polling loop, late by a turn at the most.

    static void rates() {
        auto& bench = Desk::bench;
        quiet();
        const int32_t resolution = static_cast<int32_t>(2u * turn());
        say("a turn of the polling loop costs ", resolution / 2, " cycles of the block's clock");
        for (uint8_t code = 0; code < 8u; ++code) {
            const SpiClock clock = static_cast<SpiClock>(code);
            bool ok = true;
            for (const SpiDataSize d : {SpiDataSize::bits8, SpiDataSize::bits16}) {
                const SpiConfig c{.clock = clock, .bits = d};
                const uint8_t n = most(d);
                const Burst one = burst(c, 1);
                done();
                const Burst all = burst(c, n);
                done();
                if (code >= static_cast<uint8_t>(Desk::fastest)) {
                    ok = ok && exact(one, d, 1) && exact(all, d, n);
                } else {
                    // Faster than the wires carry: a client that missed an edge
                    // keeps answers, and SPE's fall does not empty a FIFO.
                    H::reset();
                    P::reset();
                }
                const int32_t due = static_cast<int32_t>((n - 1u) * frame_cycles(d, clock));
                bench.within(rate_name[code], static_cast<int32_t>(all.cycles - one.cycles), due - resolution,
                             due + resolution, d == SpiDataSize::bits8 ? "cycles for three frames of 8 bits"
                                                                       : "cycles for one frame of 16 bits");
            }
            if (code >= static_cast<uint8_t>(Desk::fastest)) {
                bench.verdict(rate_name[code], ": the same frames exact both ways", ok);
            }
        }
        quiet();
    }

    // =============================================================================
    // e - the select
    // =============================================================================

    static void select() {
        auto& bench = Desk::bench;

        // The client's input (35.5.5): deselected it hears nothing and keeps
        // its answers; selected, the first answer is still the first.
        quiet();
        HostNss::output(true);
        ClientNss::function(Desk::client_pins.nss.function);
        const SpiConfig c{.clock = Desk::fastest};
        SpiConfig by_pad = answering(c);
        by_pad.nss = SpiNss::hardware_input;
        wires(c);
        (void)H::configure(c);
        (void)P::configure(by_pad);
        P::enable();
        load<P>(End::client, c.bits, 3);
        H::enable();
        load<H>(End::client, c.bits, 3);   // another stream, to nobody
        const bool ran = at_rest();
        H::flush_rx();
        const bool deaf = P::rx_level() == 0u;
        HostNss::clear();
        settle();
        load<H>(End::host, c.bits, 3);
        Burst b;
        b.ran = at_rest();
        b.answered = unload<H>(c.bits, b.at_host);
        b.heard = unload<P>(c.bits, b.at_client);
        HostNss::set();
        done();
        bench.verdict("a client whose select is high hears none of three frames", ran && deaf);
        bench.verdict("the select low, the next three cross, its first answer first", exact(b, c.bits, 3));

        // A master whose select input falls (35.5.11): out of the bus at once,
        // and held out until the flag is cleared. The far end's pad drives the
        // wire.
        quiet();
        ClientNss::output(true);
        HostNss::function(Desk::host_pins.nss.function);
        settle();
        SpiConfig watching = c;
        watching.nss = SpiNss::hardware_input;
        (void)H::configure(watching);
        H::enable();
        bench.verdict("a master with its select pad high runs", H::enabled() && !H::mode_fault());
        ClientNss::clear();
        settle();
        faulted("the select pad low under a master", [] {
            ClientNss::set();
            settle();
        });

        quiet();
        (void)H::configure(c);
        H::enable();
        H::software_select(true);
        settle();   // the flag follows the store by some tens of cycles (measured)
        faulted("SSI low under a master", [] { H::software_select(false); });

        // The two hardware outputs, seen at the far end of the wire. A pull-up
        // holds it while the host is disabled and drives nothing.
        quiet();
        HostNss::function(Desk::host_pins.nss.function, {.pull = Desk::pull_up});
        ClientNss::function(Desk::client_pins.nss.function);
        SpiConfig framing = c;
        framing.nss = SpiNss::hardware_output;
        by_pad.mode = framing.mode;
        wires(framing);
        const bool before = ClientNss::read();
        (void)H::configure(framing);
        (void)P::configure(by_pad);
        P::enable();
        load<P>(End::client, c.bits, 3);
        H::enable();
        settle();
        const bool low = !ClientNss::read();
        load<H>(End::host, c.bits, 3);
        b = {};
        b.ran = at_rest();
        const bool still_low = !ClientNss::read();
        b.answered = unload<H>(c.bits, b.at_host);
        b.heard = unload<P>(c.bits, b.at_client);
        (void)H::disable();
        settle();
        const bool after = ClientNss::read();
        (void)P::disable();
        bench.verdict("SSOE: the select falls with SPE, stays low past the last frame, rises with the disable",
                      before && low && still_low && after);
        bench.verdict("and frames a link that is exact", exact(b, c.bits, 3));

        // NSSP (35.5.12): the select rises for a clock period after each frame.
        // At PCLK/256 that is 256 cycles, read in a loop of one access; the
        // burst is over after four frames of eight bits and two periods each.
        constexpr uint32_t period = 256;
        if (turn() * 2u > period) {
            bench.skip("NSSP's pulses: this core reads a pad too slowly to see one of 256 cycles");
        } else {
            quiet();
            HostNss::function(Desk::host_pins.nss.function, {.pull = Desk::pull_up});
            ClientNss::function(Desk::client_pins.nss.function);
            SpiConfig pulsing{.clock = SpiClock::div256, .nss = SpiNss::hardware_pulse};
            by_pad.clock = pulsing.clock;
            wires(pulsing);
            (void)H::configure(pulsing);
            (void)P::configure(by_pad);
            P::enable();
            load<P>(End::client, c.bits, 4);
            load<H>(End::host, c.bits, 4);
            uint8_t rises = 0;
            {
                typename C::Guard guard;   // a pulse missed is an interrupt's, not the block's
                bool level = true;
                const uint32_t t0 = Desk::cycles();
                H::enable();
                while (Desk::cycles() - t0 < (4u * (8u + 2u) + 4u) * period) {
                    const bool now = ClientNss::read();
                    rises = static_cast<uint8_t>(rises + (now && !level));
                    level = now;
                }
            }
            b = {};
            b.ran = at_rest();
            b.answered = unload<H>(c.bits, b.at_host);
            b.heard = unload<P>(c.bits, b.at_client);
            done();
            bench.equals("NSSP: the select's rises over four frames", rises, uint8_t{4});
            bench.verdict("and each frame is selected on its own, exact", exact(b, c.bits, 4));
        }
        quiet();
    }
    /// A fault just staged under an enabled master: what it did, whether it
    /// holds, and the way back once `let_go` has raised the select. SR is not
    /// read before the write that tries MSTR: a read and then a write are the
    /// sequence that clears the flag.
    template <typename LetGo>
    static void faulted(const char* name, LetGo let_go) {
        const bool out = !H::enabled() && H::role() == SpiRole::client;
        (void)H::role(SpiRole::host);
        const bool held = H::role() == SpiRole::client;
        const bool flag = H::mode_fault();
        let_go();
        const bool cleared = H::clear_mode_fault();
        const SpiConfig c{.clock = Desk::fastest};
        const Burst b = burst(c, 3);
        done();
        Desk::bench.verdict(name, ": MODF, SPE and MSTR down, and MSTR held down while the flag stands",
                            flag && out && held);
        Desk::bench.verdict(name, " let go: the sequence clears MODF, and the link runs", cleared && exact(b, c.bits, 3));
    }

    // =============================================================================
    // f - the checksum
    // =============================================================================
    // 35.5.14, by the core: CRCNEXT behind the last data frame, one frame more
    // on the wire, or two when 16 bits of checksum go in frames of 8. In this
    // mode the receive side is to be read a frame at a time, so the letter runs
    // at PCLK/256, where a frame of eight bits is 2048 cycles.

    /// The manual's principle done bit by bit: the polynomial on each bit, in
    /// the order the wire carries them, from zero.
    static constexpr uint16_t crc_of(uint16_t crc, uint16_t frame, uint8_t bits, bool lsb_first, uint8_t length,
                                     uint16_t polynomial) {
        for (uint8_t k = 0; k < bits; ++k) {
            const uint8_t at = lsb_first ? k : static_cast<uint8_t>(bits - 1u - k);
            const bool feedback = (((frame >> at) ^ (crc >> (length - 1u))) & 1u) != 0u;
            crc = static_cast<uint16_t>(crc << 1 ^ (feedback ? polynomial : 0u));
            crc = static_cast<uint16_t>(length == 8u ? crc & 0xFFu : crc);
        }
        return crc;
    }
    // CRC-8 with 0x07 and CRC-16 with 0x1021, both from zero, over "123456789".
    static constexpr uint16_t check(uint8_t length, uint16_t polynomial) {
        uint16_t crc = 0;
        for (uint8_t c = '1'; c <= '9'; ++c) {
            crc = crc_of(crc, c, 8, false, length, polynomial);
        }
        return crc;
    }
    static_assert(check(8, 0x07) == 0xF4u && check(16, 0x1021) == 0x31C3u, "the two catalogued check values");

    struct Checked {
        bool data = false;       ///< every data frame exact at both ends
        bool registers = false;  ///< both calculators at both ends read the reference
        bool frame = false;      ///< the checksum that arrived is the reference's
        bool error_host = false;
        bool error_client = false;
    };
    static Checked summed(const SpiConfig& c, uint16_t client_polynomial, uint16_t n) {
        Checked k;
        SpiConfig p = answering(c);
        p.crc_polynomial = client_polynomial;
        // CRCEN down and up again clears both calculators (35.5.14); a second
        // configuration with it up would go on with what they hold.
        H::reset();
        P::reset();
        wires(c);
        if (!H::configure(c) || !P::configure(p)) {
            return k;
        }
        P::enable();
        H::enable();
        const uint8_t bits = width(c.bits);
        const uint8_t length = c.crc_length == SpiCrcLength::crc16 ? 16 : 8;
        uint16_t from_host = 0;
        uint16_t from_client = 0;
        k.data = in_step(c.bits, c.bits, static_cast<uint16_t>(n - 1u));
        // The last data frame at each end, its checksum asked for right behind
        // it: at the client first, whose clock has not started.
        const uint16_t last = static_cast<uint16_t>(n - 1u);
        P::data(c.bits, word(End::client, last, c.bits));
        P::crc_next();
        H::data(c.bits, word(End::host, last, c.bits));
        H::crc_next();
        const auto take = [&](uint16_t& at_host, uint16_t& at_client) {
            const bool ok = H::wait_sr(Sr::rxne, true, H::bsy_spins) && P::wait_sr(Sr::rxne, true, H::bsy_spins);
            at_host = H::data(c.bits);
            at_client = P::data(c.bits);
            return ok;
        };
        uint16_t at_host = 0;
        uint16_t at_client = 0;
        k.data = take(at_host, at_client) && k.data && at_host == word(End::client, last, c.bits) &&
                 at_client == word(End::host, last, c.bits);
        for (uint16_t i = 0; i < n; ++i) {
            from_host = crc_of(from_host, word(End::host, i, c.bits), bits, c.lsb_first, length, c.crc_polynomial);
            from_client = crc_of(from_client, word(End::client, i, c.bits), bits, c.lsb_first, length, client_polynomial);
        }
        uint16_t sum_at_host = 0;
        uint16_t sum_at_client = 0;
        k.frame = true;
        for (uint8_t f = 0; f < (bits == 8u && length == 16u ? 2u : 1u); ++f) {
            k.frame = take(at_host, at_client) && k.frame;
            sum_at_host = static_cast<uint16_t>(bits == 16u ? at_host : sum_at_host << 8 | at_host);
            sum_at_client = static_cast<uint16_t>(bits == 16u ? at_client : sum_at_client << 8 | at_client);
        }
        k.frame = k.frame && sum_at_host == from_client && sum_at_client == from_host;
        (void)at_rest();
        k.error_host = H::crc_error();
        k.error_client = P::crc_error();
        k.registers = H::tx_crc() == from_host && P::tx_crc() == from_client;
        if (client_polynomial == c.crc_polynomial) {
            k.registers = k.registers && H::rx_crc() == from_client && P::rx_crc() == from_host;
        }
        if (!k.frame || !k.registers) {
            say("due ", hex(from_host), " and ", hex(from_client), ", arrived ", hex(sum_at_client), " and ",
                hex(sum_at_host), ", TXCRCR ", hex(H::tx_crc()), " and ", hex(P::tx_crc()), ", RXCRCR ",
                hex(H::rx_crc()), " and ", hex(P::rx_crc()));
        }
        return k;
    }

    static void checksum() {
        auto& bench = Desk::bench;
        quiet();
        if (6u * turn() > frame_cycles(SpiDataSize::bits8, SpiClock::div256)) {
            bench.skip_rest("this core cannot set CRCNEXT within a frame of 2048 cycles");
            return;
        }
        struct Row {
            const char* name;
            SpiDataSize bits;
            SpiCrcLength length;
            uint16_t polynomial;
            bool lsb_first;
        };
        static constexpr Row rows[] = {
            {"8-bit frames, CRC-8 0x07", SpiDataSize::bits8, SpiCrcLength::crc8, 0x0007, false},
            {"8-bit frames, CRC-8 0x1D, LSB first", SpiDataSize::bits8, SpiCrcLength::crc8, 0x001D, true},
            {"8-bit frames, CRC-16 0x1021", SpiDataSize::bits8, SpiCrcLength::crc16, 0x1021, false},
            {"16-bit frames, CRC-16 0x8005", SpiDataSize::bits16, SpiCrcLength::crc16, 0x8005, false},
        };
        for (const Row& r : rows) {
            const SpiConfig c{.clock = SpiClock::div256,
                              .bits = r.bits,
                              .lsb_first = r.lsb_first,
                              .crc = true,
                              .crc_length = r.length,
                              .crc_polynomial = r.polynomial};
            const Checked k = summed(c, r.polynomial, 6);
            // The next block starts both calculators again by itself (35.5.14,
            // "Resetting the SPIx_TXCRC and SPIx_RXCRC values").
            const bool again = in_step(r.bits, r.bits, 1, 40) &&
                               H::tx_crc() == crc_of(0, word(End::host, 40, r.bits), width(r.bits), r.lsb_first,
                                                     r.length == SpiCrcLength::crc16 ? 16 : 8, r.polynomial);
            done();
            bench.verdict(r.name, ": six frames, the two registers at both ends and the frame on the wire",
                          k.data && k.registers && k.frame && !k.error_host && !k.error_client);
            bench.verdict(r.name, ": the frame after it starts the sum again", again);
        }
        const SpiConfig c{.clock = SpiClock::div256, .crc = true};
        const Checked k = summed(c, 0x0009, 4);
        const bool standing = H::crc_error() && P::crc_error();
        H::clear_crc_error();
        P::clear_crc_error();
        bench.verdict("ends with two polynomials: the data exact, CRCERR at both, cleared by a zero",
                      k.data && k.error_host && k.error_client && standing && !H::crc_error() && !P::crc_error());
        const bool restarted = H::restart_crc() && H::enabled() && H::tx_crc() == 0u && H::rx_crc() == 0u;
        done();
        bench.verdict("restart_crc() clears both registers and leaves the block enabled", restarted);
        quiet();
    }

    // =============================================================================
    // g - the TI protocol
    // =============================================================================
    // 35.5.13: both selects are the block's, a pulse over the last bit of the
    // frame before - over a dummy bit after frames of four and five.

    static void ti() {
        auto& bench = Desk::bench;
        quiet();
        HostNss::function(Desk::host_pins.nss.function, {.speed = Desk::speed});
        ClientNss::function(Desk::client_pins.nss.function);
        for (const uint8_t bits : {uint8_t{4}, uint8_t{5}, uint8_t{8}, uint8_t{13}, uint8_t{16}}) {
            bool ok = true;
            for (uint8_t code = static_cast<uint8_t>(Desk::fastest); ok && code < 8u; ++code) {
                const SpiConfig c{.clock = static_cast<SpiClock>(code), .bits = size_of(bits),
                                  .format = SpiFrameFormat::ti};
                for (const uint8_t n : {uint8_t{1}, most(c.bits)}) {
                    const Burst b = burst(c, n);
                    const bool clean = !P::frame_error();
                    done();
                    ok = ok && clean && exact(b, c.bits, n);
                }
            }
            bench.verdict(bits == 4u    ? "4-bit"
                          : bits == 5u  ? "5-bit"
                          : bits == 8u  ? "8-bit"
                          : bits == 13u ? "13-bit"
                                        : "16-bit",
                          " frames: one alone and a run without pause, exact at every rate, no FRE", ok);
        }
        quiet();
    }

    // =============================================================================
    // h - the overrun, and the disable procedures
    // =============================================================================

    static void overrun() {
        auto& bench = Desk::bench;
        quiet();
        for (const SpiDataSize d : {SpiDataSize::bits8, SpiDataSize::bits16}) {
            const uint8_t room = spi_frame_is_halfword(d) ? 2 : 4;
            const uint8_t sent = static_cast<uint8_t>(room + 2u);
            const SpiConfig c{.clock = Desk::fastest, .bits = d};
            wires(c);
            (void)H::configure(c);
            (void)P::configure(answering(c));
            P::enable();
            H::enable();
            bool full_first = false;
            for (uint8_t i = 0; i < sent; ++i) {
                H::data(d, word(End::host, i, d));
                (void)at_rest();
                settle();   // the client's own synchronization of the last edge
                full_first = full_first || (i + 1u == room && P::rx_level() == 3u && !P::overrun());
            }
            const bool raised = P::overrun() && H::overrun();
            std::array<uint16_t, 8> kept{};
            const uint8_t n = unload<P>(d, kept);
            bool first_kept = n == room;
            for (uint8_t i = 0; first_kept && i < room; ++i) {
                first_kept = kept[i] == word(End::host, i, d);
            }
            H::flush_rx();
            P::clear_overrun();
            H::clear_overrun();
            const bool cleared = !P::overrun() && !H::overrun();
            const bool goes_on = in_step(d, d, 3, 20);
            done();
            const char* const name = spi_frame_is_halfword(d) ? "16-bit frames" : "8-bit frames";
            bench.verdict(name, ": the receive FIFO full raises no OVR, the frame after it does, at both ends",
                          full_first && raised);
            bench.verdict(name, ": the FIFO keeps the first frames, the later ones are lost", first_kept);
            bench.verdict(name, ": DR then SR clears it, and the next frames are exact with no reset",
                          cleared && goes_on);
        }

        // 35.5.9's procedure with frames still to go: it waits for them, takes
        // SPE down and leaves both FIFOs empty.
        const SpiConfig c{.clock = SpiClock::div64};
        wires(c);
        (void)H::configure(c);
        (void)P::configure(answering(c));
        P::enable();
        load<P>(End::client, c.bits, 4);
        load<H>(End::host, c.bits, 4);
        H::enable();
        const bool ok = H::disable();
        const bool empty = !H::enabled() && !H::busy() && H::tx_level() == 0u && H::rx_level() == 0u;
        std::array<uint16_t, 8> in{};
        const uint8_t n = unload<P>(c.bits, in);
        (void)P::disable();
        bench.verdict("disable() with four frames in the FIFO: all four reach the client, both FIFOs empty after",
                      ok && empty && n == 4u && in[3] == word(End::host, 3, c.bits));
        quiet();
    }

    // =============================================================================
    // i - DMA
    // =============================================================================
    // 35.5.9, "Communication using DMA": the four requests of the link on four
    // channels, nothing of the core's in a block but its end.

    /// What one block of the raw engines left behind.
    static bool blocks(const SpiConfig& c, const void* host_out, void* host_in, const void* client_out, void* client_in,
                       uint16_t tx_beats, uint16_t rx_beats, bool half_words) {
        using HostTx = typename Desk::HostTx;
        using HostRx = typename Desk::HostRx;
        using ClientTx = typename Desk::ClientTx;
        using ClientRx = typename Desk::ClientRx;
        wires(c);
        SpiConfig p = answering(c);
        if (!H::configure(c) || !P::configure(p)) {
            return false;
        }
        by_hand_ = true;
        host_flags_ = 0;
        client_flags_ = 0;
        HostRx::arm(H::data_address(), H::dma_rx_request(), C::DmaPriority::very_high);
        HostTx::arm(H::data_address(), H::dma_tx_request(), C::DmaPriority::high);
        ClientRx::arm(P::data_address(), P::dma_rx_request(), C::DmaPriority::very_high);
        ClientTx::arm(P::data_address(), P::dma_tx_request(), C::DmaPriority::high);
        const auto start = [half_words](auto rx, auto tx, void* in, uint16_t in_beats, const void* out,
                                        uint16_t out_beats) {
            using Rx = typename decltype(rx)::type;
            using Tx = typename decltype(tx)::type;
            if (half_words) {
                return Rx::start(std::span<uint16_t>(static_cast<uint16_t*>(in), in_beats)) &&
                       Tx::start(std::span<const uint16_t>(static_cast<const uint16_t*>(out), out_beats));
            }
            return Rx::start(std::span<uint8_t>(static_cast<uint8_t*>(in), in_beats)) &&
                   Tx::start(std::span<const uint8_t>(static_cast<const uint8_t*>(out), out_beats));
        };
        bool ok = start(std::type_identity<ClientRx>{}, std::type_identity<ClientTx>{}, client_in, rx_beats, client_out,
                        tx_beats);
        P::enable();
        ok = start(std::type_identity<HostRx>{}, std::type_identity<HostTx>{}, host_in, rx_beats, host_out, tx_beats) &&
             ok;
        H::enable();
        const uint32_t patience = 4u * (rx_beats + 4u) * frame_cycles(SpiDataSize::bits16, c.clock) + 400u * turn();
        ok = wait([] { return ((host_flags_ & client_flags_) & HostRx::flag_complete) != 0u; }, patience) && ok;
        ok = ((host_flags_ | client_flags_) & HostRx::flag_error) == 0u && ok;
        HostRx::stop();
        HostTx::stop();
        ClientRx::stop();
        ClientTx::stop();
        by_hand_ = false;
        return ok;
    }

    static void dma() {
        auto& bench = Desk::bench;
        if constexpr (!engines) {
            bench.skip_rest("this desk names no DMA engines");
        } else {
            quiet();
            constexpr uint16_t n = 33;
            alignas(2) static std::array<uint8_t, 2u * n> out_h, in_h, out_c, in_c;
            for (const SpiDataSize d : {SpiDataSize::bits8, SpiDataSize::bits16}) {
                const bool wide = spi_frame_is_halfword(d);
                for (uint8_t code = static_cast<uint8_t>(Desk::dma_fastest); code < 8u; ++code) {
                    for (uint16_t i = 0; i < n; ++i) {
                        put(out_h, i, d, word(End::host, i, d));
                        put(out_c, i, d, word(End::client, i, d));
                    }
                    in_h.fill(0);
                    in_c.fill(0);
                    const SpiConfig c{.clock = static_cast<SpiClock>(code), .bits = d, .dma_transmit = true,
                                      .dma_receive = true};
                    bool ok = blocks(c, out_h.data(), in_h.data(), out_c.data(), in_c.data(), n, n, wide);
                    ok = ok && !H::overrun() && !P::overrun();
                    done();
                    for (uint16_t i = 0; ok && i < n; ++i) {
                        ok = get(in_c, i, d) == word(End::host, i, d) && get(in_h, i, d) == word(End::client, i, d);
                        if (!ok) {
                            differs("a block's", i, d, get(in_c, i, d), word(End::host, i, d));
                        }
                    }
                    bench.verdict(rate_name[code],
                                  wide ? ": 33 frames of 16 bits, both ends on the engines, exact"
                                       : ": 33 frames of 8 bits, both ends on the engines, exact",
                                  ok);
                }
            }

            // 35.5.9, "Packing with DMA": three half-words carry six frames of
            // eight bits, or five when the block is told the count is odd.
            for (const bool odd : {false, true}) {
                const uint8_t frames_due = odd ? 5 : 6;
                for (uint8_t i = 0; i < 6u; ++i) {
                    out_h[i] = static_cast<uint8_t>(word(End::host, i, SpiDataSize::bits8));
                    out_c[i] = static_cast<uint8_t>(word(End::client, i, SpiDataSize::bits8));
                }
                in_h.fill(0);
                in_c.fill(0);
                const SpiConfig c{.clock = SpiClock::div64, .rx_threshold = SpiRxThreshold::half, .dma_transmit = true,
                                  .dma_receive = true, .last_dma_transmit_odd = odd, .last_dma_receive_odd = odd};
                bool ok = blocks(c, out_h.data(), in_h.data(), out_c.data(), in_c.data(), 3, 3, true);
                ok = at_rest() && ok;
                const bool nothing_more = H::rx_level() == 0u && P::rx_level() == 0u;
                done();
                for (uint8_t i = 0; i < frames_due; ++i) {
                    ok = ok && in_c[i] == out_h[i] && in_h[i] == out_c[i];
                }
                bench.verdict(odd ? "packed, LDMA_TX and LDMA_RX set: three beats are five frames"
                                  : "packed, both clear: three beats are six frames",
                              ok && nothing_more);
            }

            // 35.5.14, "CRC transfer managed by DMA": the transmit count is the
            // data, the receive count the checksum too, CRCNEXT nobody's.
            const SpiConfig c{.clock = Desk::dma_fastest, .crc = true, .dma_transmit = true, .dma_receive = true};
            uint16_t from_host = 0;
            uint16_t from_client = 0;
            for (uint16_t i = 0; i < 16u; ++i) {
                out_h[i] = static_cast<uint8_t>(word(End::host, i, c.bits));
                out_c[i] = static_cast<uint8_t>(word(End::client, i, c.bits));
                from_host = crc_of(from_host, out_h[i], 8, false, 8, c.crc_polynomial);
                from_client = crc_of(from_client, out_c[i], 8, false, 8, c.crc_polynomial);
            }
            in_h.fill(0);
            in_c.fill(0);
            bool ok = blocks(c, out_h.data(), in_h.data(), out_c.data(), in_c.data(), 16, 17, false);
            ok = ok && std::equal(out_h.begin(), out_h.begin() + 16, in_c.begin()) &&
                 std::equal(out_c.begin(), out_c.begin() + 16, in_h.begin()) && in_c[16] == from_host &&
                 in_h[16] == from_client && !H::crc_error() && !P::crc_error();
            done();
            bench.verdict("the engines send and take the checksum by themselves, right at both ends", ok);
            quiet();
        }
    }

    // ---- a request's buffers: a byte a frame, or two, the low one first ---------------

    template <size_t N>
    static void put(std::array<uint8_t, N>& b, uint32_t i, SpiDataSize d, uint16_t v) {
        if (spi_frame_is_halfword(d)) {
            b[2u * i] = static_cast<uint8_t>(v);
            b[2u * i + 1u] = static_cast<uint8_t>(v >> 8);
        } else {
            b[i] = static_cast<uint8_t>(v);
        }
    }
    template <size_t N>
    static uint16_t get(const std::array<uint8_t, N>& b, uint32_t i, SpiDataSize d) {
        return spi_frame_is_halfword(d) ? static_cast<uint16_t>(b[2u * i] | b[2u * i + 1u] << 8) : b[i];
    }

    // =============================================================================
    // j - the host task
    // =============================================================================
    // SpiHost's requests against a client that lives in its own interrupt, two
    // answers ahead, and keeps what it hears with the D/C line's level.

    static constexpr uint16_t longest = 40;
    struct Ear {
        volatile bool live = false;
        volatile uint16_t heard = 0;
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
    static bool listen(SpiMode mode, SpiDataSize bits) {
        ear_ = {};
        const bool ok = Client::init(Desk::clock, {.mode = mode, .bits = bits, .miso_speed = Desk::speed});
        ear_.live = true;
        Client::rxne_interrupt(true);
        Client::enable(word(End::client, 0, bits), word(End::client, 1, bits));
        return ok;
    }

    struct Shape {
        const char* name;
        uint8_t cmd;   ///< command frames ahead of the data
        bool out;      ///< the data goes out (0xFF dummies when not)
        bool in;       ///< the answers are kept (discarded when not)
    };
    static constexpr std::array<Shape, 5> shapes{{{"a write and a read at once", 0, true, true},
                                                  {"a write", 0, true, false},
                                                  {"a read", 0, false, true},
                                                  {"neither buffer", 0, false, false},
                                                  {"a command, then a read", 3, false, true}}};

    /// One request, whole: the answer of start(), both ends' frames, the D/C
    /// under each, and three wires at rest when it ends.
    template <typename Task>
    static bool transact(const Shape& s, SpiMode mode, SpiDataSize d, uint16_t len, SpiClock clock, SpiEngine engine) {
        alignas(2) static std::array<uint8_t, 2u * longest> cmd, out, in;
        // The bits above a short frame are ones going out: they must not leave.
        const uint16_t above = static_cast<uint16_t>(~spi_frame_mask(d));
        for (uint16_t i = 0; i < s.cmd; ++i) {
            put(cmd, i, d, static_cast<uint16_t>(word(End::host, i, d) | above));
        }
        for (uint16_t i = 0; i < len; ++i) {
            put(out, i, d, static_cast<uint16_t>(word(End::host, s.cmd + i, d) | above));
        }
        in.fill(0xEE);
        if (!listen(mode, d)) {
            return false;
        }
        typename Task::Request r{};
        r.cs = HostNss::ref();
        r.dc = DcPad::ref();
        r.cmd = lend<Lease::reply>(static_cast<const uint8_t*>(cmd.data()));
        r.tx = lend<Lease::reply>(s.out ? static_cast<const uint8_t*>(out.data()) : nullptr);
        r.rx = lend<Lease::reply>(s.in ? in.data() : nullptr);
        r.len = len;
        r.cmd_len = s.cmd;
        r.clock = clock;
        r.mode = mode;
        r.bits = d;
        r.engine = engine;
        ended_ = false;
        const SpiStart answer = Task::start(r);
        const uint32_t patience = 4u * (len + s.cmd + 4u) * frame_cycles(d, clock) + 400u * turn();
        const bool over = answer.ended ? engine == SpiEngine::polled : wait([] { return ended_ != false; }, patience);
        const bool rested = HostNss::read() && DcPad::read() && HostSck::read() == spi_cpol(mode);
        const uint16_t frames_due = static_cast<uint16_t>(s.cmd + len);
        const bool all = wait([&] { return ear_.heard >= frames_due; }, patience) && ear_.heard == frames_due;
        bool ok = over && Task::status() == spi_ok && rested && all;
        if (!ok) {
            say(s.name, ", ", len, " of ", width(d), " bits: over ", over, ", status ", Task::status(), ", wires at rest ",
                rested, ", heard ", static_cast<uint16_t>(ear_.heard), " of ", frames_due);
        }
        for (uint16_t i = 0; ok && i < frames_due; ++i) {
            const bool command = i < s.cmd;
            const uint16_t due = command || s.out ? word(End::host, i, d) : spi_frame_mask(d);
            ok = ear_.frame[i] == due;
            if (!ok) {
                differs("the client's", i, d, ear_.frame[i], due);
            }
            // The last command frame is heard as the line is about to rise.
            if (i + 1u != s.cmd && ear_.dc[i] == command) {
                say("the D/C line under frame ", i);
                ok = false;
            }
            if (ok && !command && s.in && get(in, i - s.cmd, d) != word(End::client, i, d)) {
                differs("the host's", i, d, get(in, i - s.cmd, d), word(End::client, i, d));
                ok = false;
            }
        }
        if (ok && !s.in && in[0] != 0xEEu) {
            say(s.name, " wrote to a buffer it was not given");
            ok = false;
        }
        ear_.live = false;
        return ok;
    }

    /// Every shape, in every mode, at the lengths where a loop turns: one
    /// frame, the three a FIFO keeps ahead, the six from which byte frames go
    /// packed, odd and even.
    template <typename Task>
    static void requests(const char* engine_name, SpiEngine engine, SpiClock clock) {
        auto& bench = Desk::bench;
        for (const Shape& s : shapes) {
            bool ok = true;
            for (const SpiMode m : modes) {
                for (const uint16_t len : {1, 2, 3, 4, 5, 6, 7, 16, 33}) {
                    ok = ok && transact<Task>(s, m, SpiDataSize::bits8, len, clock, engine);
                }
                for (const uint16_t len : {1, 2, 3, 9}) {
                    ok = ok && transact<Task>(s, m, SpiDataSize::bits16, len, clock, engine);
                }
            }
            ok = ok && transact<Task>(s, SpiMode::mode0, SpiDataSize::bits12, 5, clock, engine) &&
                 transact<Task>(s, SpiMode::mode3, SpiDataSize::bits8, 0u + 8u, clock, engine);
            bench.verdict(engine_name, s.name, ok);
        }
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
        bench.verdict("init() brings the host up", Host::init(Desk::clock, cfg));
        requests<Host>("polled: ", SpiEngine::polled, *clock);

        // A host with no engines refuses a request that names them; an empty
        // request ends on the spot. Neither reaches the client.
        (void)listen(SpiMode::mode0, SpiDataSize::bits8);
        static std::array<uint8_t, 4> some{1, 2, 3, 4};
        typename Host::Request r{};
        r.cs = HostNss::ref();
        r.tx = lend<Lease::reply>(static_cast<const uint8_t*>(some.data()));
        r.len = 4;
        r.clock = *clock;
        r.engine = SpiEngine::dma;
        const SpiStart refused = Host::start(r);
        r.engine = SpiEngine::polled;
        r.len = 0;
        const SpiStart empty = Host::start(r);
        pause(20);
        bench.verdict("no engines: a request naming them is refused, an empty one is done, the wire untouched",
                      refused.ended && refused.status == spi_rejected && empty.ended && empty.status == spi_ok &&
                          ear_.heard == 0u);

        // The select's setup: no clock before its time has passed, so the
        // request is the setup and its one frame at the least. An interrupt on
        // the way makes it longer, never shorter.
        r.len = 1;
        r.cs_setup_us = 200;
        const uint32_t t0 = Desk::cycles();
        (void)Host::start(r);
        const uint32_t took = Desk::cycles() - t0;
        const uint32_t setup = 200u * (Desk::Clock::hz / 1'000'000UL);
        bench.at_least("a request of one frame with a select setup of 200 us", took,
                       setup + frame_cycles(SpiDataSize::bits8, *clock), "cycles");

        // A block that does not clock: SPE taken away under the task. The loop
        // gives up, not before the frames could have crossed, the select is let
        // go, and the next request finds a clean block without a word from the
        // program.
        r.cs_setup_us = 0;
        r.len = 4;
        H::regs().CR1 = H::regs().CR1 & ~Cr1::spe;
        const uint32_t s0 = Desk::cycles();
        const SpiStart stalled = Host::start(r);
        const uint32_t held = Desk::cycles() - s0;
        bench.verdict("a dead block: the request ends spi_stalled, the select high",
                      stalled.ended && stalled.status == spi_stalled && HostNss::read());
        bench.at_least("and it waited for its four frames", held, 4u * frame_cycles(SpiDataSize::bits8, *clock), "cycles");
        ear_.live = false;
        bench.verdict("the request after it is exact, nothing called in between",
                      transact<Host>(shapes[0], SpiMode::mode0, SpiDataSize::bits8, 7, *clock, SpiEngine::polled));
        Client::release();
        Host::release();

        if constexpr (engines) {
            quiet();
            HostNss::output(true);
            DcPad::output(true);
            const typename DmaHost::Config dma_cfg{.sck_speed = Desk::speed, .mosi_speed = Desk::speed};
            bench.verdict("init() brings the host up with its engines", DmaHost::init(Desk::clock, dma_cfg));
            requests<DmaHost>("on the engines: ", SpiEngine::dma, *clock);
            bench.verdict("a polled request on the same host",
                          transact<DmaHost>(shapes[4], SpiMode::mode1, SpiDataSize::bits8, 7, *clock, SpiEngine::polled));

            // One request on the engines, another posted under it.
            (void)listen(SpiMode::mode0, SpiDataSize::bits8);
            static std::array<uint8_t, 16> block;
            for (uint8_t i = 0; i < block.size(); ++i) {
                block[i] = static_cast<uint8_t>(word(End::host, i, SpiDataSize::bits8));
            }
            typename DmaHost::Request q{};
            q.cs = HostNss::ref();
            q.tx = lend<Lease::reply>(static_cast<const uint8_t*>(block.data()));
            q.len = static_cast<uint16_t>(block.size());
            q.clock = *clock;
            q.engine = SpiEngine::dma;
            ended_ = false;
            const SpiStart first = DmaHost::start(q);
            const SpiStart second = DmaHost::start(q);
            const uint32_t patience = 100u * frame_cycles(SpiDataSize::bits8, *clock) + 400u * turn();
            const bool over = wait([] { return ended_ != false; }, patience);
            (void)wait([] { return ear_.heard >= 16u; }, patience);
            bool ok = over && ear_.heard == 16u && DmaHost::status() == spi_ok;
            for (uint8_t i = 0; ok && i < 16u; ++i) {
                ok = ear_.frame[i] == block[i];
            }
            ear_.live = false;
            bench.verdict("a request under one in flight is refused, and the first is whole",
                          !first.ended && second.ended && second.status == spi_rejected && ok);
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
    // run has the core to itself, and sixteen turns of its loop, or what
    // PCLK/256 leaves, are more than a frame asks of it. The host first clocks
    // a few frames with the select high - the time the run needs to fill its
    // FIFO - and then opens the window.

    struct Pump {
        volatile bool live = false;
        uint8_t lead = 0;          ///< frames still to clock before the select falls
        uint16_t n = 0;            ///< frames of the window
        volatile uint16_t got = 0;
        SpiDataSize bits = SpiDataSize::bits8;
        std::array<uint16_t, longest> back{};
    };
    static void pump() {
        if ((H::isr() & SpiFlag::rxne) == 0u) {
            return;
        }
        const uint16_t in = H::data(pump_.bits);
        if (pump_.lead != 0u) {
            if (--pump_.lead != 0u) {
                H::data(pump_.bits, 0);
                return;
            }
            (void)H::wait_sr(Sr::bsy, false, H::bsy_spins);   // half a bit at most: the wire at rest
            HostNss::clear();
            if (pump_.n != 0u) {
                H::data(pump_.bits, word(End::host, 0, pump_.bits));
                return;
            }
        } else {
            const uint16_t at = pump_.got;
            pump_.back[at] = in;
            pump_.got = static_cast<uint16_t>(at + 1u);
            if (at + 1u < pump_.n) {
                H::data(pump_.bits, word(End::host, at + 1u, pump_.bits));
                return;
            }
            (void)H::wait_sr(Sr::bsy, false, H::bsy_spins);
        }
        HostNss::set();
        H::rxne_interrupt(false);
        pump_.live = false;
    }
    /// A window of `n` frames, on its way.
    static void open_window(const SpiConfig& c, uint16_t n) {
        pump_ = {};
        pump_.n = n;
        pump_.bits = c.bits;
        pump_.lead = 4;
        pump_.live = true;
        H::rxne_interrupt(true);
        H::data(c.bits, 0);
    }

    enum class Verb : uint8_t { exchange, answer, receive };

    /// One run of `len` frames against a window of `clocked`.
    template <typename T>
    static bool run(Verb verb, SpiMode mode, SpiDataSize d, uint16_t len, uint16_t clocked,
                    typename Client::RunEnd due_end, uint16_t due_count) {
        static std::array<T, longest> out, in;
        for (uint16_t i = 0; i < longest; ++i) {
            out[i] = static_cast<T>(word(End::client, i, d));
        }
        in.fill(static_cast<T>(0xEEEEu));
        const SpiConfig c{.mode = mode, .clock = rate_of(d, 16).value_or(SpiClock::div256), .bits = d};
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
        open_window(c, clocked);
        const typename Client::Run r =
            verb == Verb::exchange
                ? Client::exchange(std::span<const T>(out.data(), len), std::span<T>(in.data(), len), budget)
            : verb == Verb::answer ? Client::answer(std::span<const T>(out.data(), len), budget)
                                   : Client::receive(std::span<T>(in.data(), len), budget);
        const bool over = wait([] { return !pump_.live; }, budget);
        bool ok = over && r.end == due_end && r.count == due_count;
        if (!ok) {
            say("a run of ", len, " in a window of ", clocked, ": count ", r.count, ", end ",
                static_cast<uint8_t>(r.end), ", window over ", over);
        }
        const uint16_t crossed = std::min(len, clocked);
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

    static void client_task() {
        auto& bench = Desk::bench;
        using RunEnd = typename Client::RunEnd;
        quiet();
        HostNss::output(true);
        C::Interrupts::enable(H::irq());
        for (const Verb v : {Verb::exchange, Verb::receive}) {
            bool bytes = true;
            bool words = true;
            for (const SpiMode m : modes) {
                for (const uint16_t len : {1, 2, 3, 4, 5, 8, 33}) {
                    bytes = bytes && run<uint8_t>(v, m, SpiDataSize::bits8, len, len, RunEnd::complete, len);
                }
                for (const uint16_t len : {1, 2, 3, 9}) {
                    words = words && run<uint16_t>(v, m, SpiDataSize::bits16, len, len, RunEnd::complete, len);
                }
            }
            bytes = bytes && run<uint8_t>(v, SpiMode::mode0, SpiDataSize::bits7, 7, 7, RunEnd::complete, 7);
            words = words && run<uint16_t>(v, SpiMode::mode0, SpiDataSize::bits11, 5, 5, RunEnd::complete, 5);
            const char* const name = v == Verb::exchange ? "exchange(): " : "receive(): ";
            bench.verdict(name, "1 to 33 byte frames in every mode, complete and exact", bytes);
            bench.verdict(name, "1 to 9 wide frames in every mode, complete and exact", words);
            bench.verdict(name, "a window that closes first ends it with what had crossed",
                          run<uint8_t>(v, SpiMode::mode0, SpiDataSize::bits8, 9, 5, RunEnd::closed, 5) &&
                              run<uint16_t>(v, SpiMode::mode1, SpiDataSize::bits16, 6, 3, RunEnd::closed, 3));
        }
        bench.verdict("answer(): ends when the host lets the select go, every answer exact",
                      run<uint8_t>(Verb::answer, SpiMode::mode0, SpiDataSize::bits8, 12, 12, RunEnd::closed, 12) &&
                          run<uint8_t>(Verb::answer, SpiMode::mode3, SpiDataSize::bits8, 7, 7, RunEnd::closed, 7) &&
                          run<uint16_t>(Verb::answer, SpiMode::mode0, SpiDataSize::bits16, 6, 6, RunEnd::closed, 6));

        // Nobody selects: each run gives up on its budget, a zero one at once.
        (void)Client::init(Desk::clock, {});
        Client::enable();
        static std::array<uint8_t, 4> some{};
        const auto a = Client::exchange(std::span<const uint8_t>(some), std::span<uint8_t>(some), 50);
        const auto b = Client::receive(std::span<uint8_t>(some), 50);
        const auto c = Client::receive(std::span<uint8_t>(some), 0);
        bench.verdict("no window: a run ends stalled on its budget, with no frame",
                      a.end == RunEnd::stalled && a.count == 0u && b.end == RunEnd::stalled && b.count == 0u &&
                          c.end == RunEnd::stalled && c.count == 0u);
        C::Interrupts::disable(H::irq());
        Client::release();
        quiet();
    }

    // =============================================================================
    // l - one-way links
    // =============================================================================

    static void one_way() {
        auto& bench = Desk::bench;
        quiet();
        if (6u * turn() > frame_cycles(SpiDataSize::bits8, SpiClock::div256)) {
            bench.skip_rest("this core cannot stop a clock within a frame of 2048 cycles");
            return;
        }
        // A receive-only host clocks from its enable on (35.5.8) and stops only
        // when SPE falls inside a frame, which then ends (35.5.9): three frames
        // read, the disable in the fourth.
        const SpiConfig listening{.clock = SpiClock::div256, .direction = SpiDirection::receive_only};
        SpiConfig talking = answering(listening);
        talking.direction = SpiDirection::full_duplex;
        wires(listening);
        (void)H::configure(listening);
        (void)P::configure(talking);
        P::enable();
        load<P>(End::client, listening.bits, 4);
        std::array<uint16_t, 3> in{};
        bool came = true;
        H::enable();
        for (uint16_t& v : in) {
            came = H::wait_sr(Sr::rxne, true, H::bsy_spins) && came;
            v = H::data(listening.bits);
        }
        (void)wait([] { return false; }, 2u * 256u);   // into the fourth, past its first bit
        const bool stopped = H::disable_receive_only();
        const uint32_t t0 = Desk::cycles();
        const bool level = HostSck::read();
        bool moved = false;
        while (Desk::cycles() - t0 < 2u * 256u) {
            moved = moved || HostSck::read() != level;
        }
        std::array<uint16_t, 8> at_client{};
        const uint8_t clocked = unload<P>(listening.bits, at_client);
        (void)P::disable();
        bench.verdict("a receive-only host clocks by itself, and reads three frames exact",
                      came && in[0] == word(End::client, 0, listening.bits) &&
                          in[1] == word(End::client, 1, listening.bits) && in[2] == word(End::client, 2, listening.bits));
        bench.verdict("disable_receive_only() stops it at the end of the fourth",
                      stopped && !H::enabled() && !H::busy() && H::rx_level() == 0u && clocked == 4u && !moved);

        // The other three one-way ends. What does not receive keeps nothing;
        // what does not send leaves the wire to somebody else.
        const SpiConfig both{.clock = Desk::fastest};
        SpiConfig host_out = both;
        host_out.direction = SpiDirection::bidi_transmit;
        Burst b = burst(host_out, answering(both), 3);
        done();
        bench.verdict("a host on its single line, sending: the client hears all, the host keeps nothing",
                      b.ran && b.heard == 3u && b.answered == 0u && b.at_client[2] == word(End::host, 2, both.bits));

        SpiConfig client_out = answering(both);
        client_out.direction = SpiDirection::bidi_transmit;
        b = burst(both, client_out, 3);
        done();
        bench.verdict("a client on its single line, answering: the host reads all, the client keeps nothing",
                      b.ran && b.answered == 3u && b.heard == 0u && b.at_host[2] == word(End::client, 2, both.bits));

        SpiConfig client_in = answering(both);
        client_in.direction = SpiDirection::receive_only;
        b = burst(both, client_in, 3);
        done();
        bench.verdict("a receive-only client hears all three frames",
                      b.ran && b.heard == 3u && b.at_client[0] == word(End::host, 0, both.bits) &&
                          b.at_client[2] == word(End::host, 2, both.bits));
        quiet();
    }

    // =============================================================================
    // n - the interrupt line
    // =============================================================================
    // Table 206: three enables, and the flags behind each. The controller's
    // line stays disabled, its pending bit is the witness.

    template <typename S>
    static bool raises(uint32_t enable, uint32_t flag) {
        S::interrupts(SpiInterrupt::all, false);
        settle();   // the line down before its pending bit is cleared, or it pends again
        Desk::clear_pending(S::irq());
        settle();
        const bool quiet_before = !Desk::pending(S::irq()) && S::isr() == 0u;
        S::interrupts(enable, true);
        settle();
        const bool up = Desk::pending(S::irq());
        const bool named = (S::isr() & flag) == flag && S::interrupts() == enable;
        S::interrupts(enable, false);
        settle();
        Desk::clear_pending(S::irq());
        settle();
        return quiet_before && up && named && !Desk::pending(S::irq());
    }

    static void interrupts() {
        auto& bench = Desk::bench;
        quiet();
        C::Interrupts::disable(H::irq());
        C::Interrupts::disable(P::irq());
        bench.verdict("TXE under TXEIE, both instances",
                      raises<H>(SpiInterrupt::txe, SpiFlag::txe) && raises<P>(SpiInterrupt::txe, SpiFlag::txe));

        const SpiConfig c{.clock = Desk::fastest};
        wires(c);
        (void)H::configure(c);
        (void)P::configure(answering(c));
        P::enable();
        H::enable();
        H::data_byte(0x5A);
        (void)at_rest();
        bench.verdict("RXNE under RXNEIE, both instances",
                      raises<H>(SpiInterrupt::rxne, SpiFlag::rxne) && raises<P>(SpiInterrupt::rxne, SpiFlag::rxne));
        for (uint8_t i = 0; i < 4u; ++i) {
            H::data_byte(i);
            (void)at_rest();
        }
        bench.verdict("OVR under ERRIE, both instances",
                      raises<H>(SpiInterrupt::error, Sr::ovr) && raises<P>(SpiInterrupt::error, Sr::ovr));
        done();
        H::clear_overrun();
        P::clear_overrun();

        quiet();
        (void)H::configure(c);
        H::enable();
        H::software_select(true);
        bench.verdict("MODF under ERRIE", raises<H>(SpiInterrupt::error, Sr::modf));
        H::software_select(false);
        (void)H::clear_mode_fault();

        const SpiConfig summing{.clock = SpiClock::div256, .crc = true};
        if (6u * turn() > frame_cycles(summing.bits, summing.clock)) {
            bench.skip("CRCERR under ERRIE: this core cannot set CRCNEXT within a frame of 2048 cycles");
        } else {
            (void)summed(summing, 0x0009, 2);
            bench.verdict("CRCERR under ERRIE, both instances",
                          raises<H>(SpiInterrupt::error, Sr::crcerr) && raises<P>(SpiInterrupt::error, Sr::crcerr));
            done();
        }
        quiet();
    }

    // ---- the state the vectors share --------------------------------------------------

    static inline Ear ear_{};
    static inline Pump pump_{};
    static inline volatile bool ended_ = false;
    static inline volatile bool by_hand_ = false;   ///< the engines are the letter's, not the host task's
    static inline volatile uint8_t host_flags_ = 0;
    static inline volatile uint8_t client_flags_ = 0;
};

} // namespace brio
