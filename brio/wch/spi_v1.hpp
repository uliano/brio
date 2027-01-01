/*
 * spi_v1.hpp
 *
 * WCH's SPI block, version 1: what a program uses to talk to a device on an
 * SPI bus - a display, a converter, a memory, several of them sharing the
 * wires - or to answer on such a bus as a client. On the parts that have it,
 * the same registers become an I2S audio interface when I2SMOD is set.
 * Frames of 8 or 16 bits, one buffer each way, no FIFO.
 *
 * One driver for every chip that carries the block: the CH32V003, the
 * CH32V006, the CH32V203, the CH32V303 and the CH32X035. What the block is -
 * its registers (brio/wch/regs/spi_v1.hpp), its one buffer, its sequences -
 * is here, and the section numbers below are the CH32FV2x_V3xRM's (regs/
 * says where the other three manuals have the same text). What a chip decides
 * around it - where the instances sit, their clock gates, bus rates and
 * interrupt lines, the pads and their columns, the DMA channel each request is
 * wired to, and the places where two dies of this block behave differently -
 * comes from the chip's table, the parameter `C` of everything below;
 * WchSpiV1Chip says what a table states. A program names neither: it includes
 * its family's spi.hpp, which gives the types here the names every brio target
 * uses, in the layers every brio bus driver has (docs/design/spi-bus.md):
 *
 *  Spi<n>                the resource (WchSpiV1 below): one instance, the whole
 *                        register description as verbs. It decides nothing.
 *  SpiHost<n, pins, ...> the engine util/spi_bus.hpp's SpiBus drives
 *                        (WchSpiV1Host): one transaction at a time (a select, a
 *                        command phase, a data phase), polled or on its two
 *                        DMA engines, the way each request names.
 *  SpiClient<n, pins>    the other end of the wire (WchSpiV1Client): per-frame
 *                        verbs, the polled runs a transaction is served by, and
 *                        an ISR body.
 *  I2s<n>                the resource in its audio face (WchI2sV1).
 *
 * The smallest use, a device that owns its bus, polled (docs/wch/spi_v1.md
 * opens with it in full):
 *
 *     using Bus = brio::SpiHost<1>;
 *     Cs::output(true);                        // the select, parked high
 *     (void)Bus::init(clock);                  // after the clock task
 *     Bus::Request r{};
 *     r.cs = Cs::ref();
 *     r.cmd = brio::lend<brio::Lease::reply>(cmd);  r.cmd_len = 1;
 *     r.rx = brio::lend<brio::Lease::reply>(id);    r.len = 3;
 *     r.engine = brio::SpiEngine::polled;
 *     (void)Bus::start(r);                     // a polled request has ended on return
 *     if (Bus::status() == brio::spi_ok) { ... }
 *
 * A bus several active objects share is a SpiBus over the same host: a client
 * posts the Request with a reply channel and gets a SpiDone back.
 *
 * A REQUEST RUNS ON THE ENGINE IT NAMES and on no other, whatever its length.
 * SpiEngine::polled is the loop inside start(): it needs no interrupt vector
 * and no engine. SpiEngine::dma is the DMA engines: the host names its two,
 * and the program binds their channels' vectors to `dma_isr()` (or one each to
 * `dma_rx_isr()` and `dma_tx_isr()`) and the instance's own vector to
 * `error_isr()`, posting TransferDone to the SpiBus active object when one
 * answers true. What the engines cannot carry is refused, `spi_rejected`, with
 * no pad touched and nothing on the wire: any such request on a host with no
 * engines; 16-bit frames over engines of uint8_t or from an odd address; a run
 * that crosses a 64 KB boundary on a controller that cannot
 * (docs/ch32vx03/dma.md). A command phase with a data phase behind it runs in
 * the loop inside start(), the data phase on the engines; a command alone is
 * the engines' whole request.
 *
 * Who calls what, and from where. init(), release(), commit(), bit_order(),
 * pad_speed() and claim_nss_pad() are setup verbs of the main context, on an
 * idle bus, init() after the clock task's: every rate is worked out from the
 * clock type. start() is called from main context, by SpiBus's dispatch or by
 * a program driving the host alone. A polled request spins with interrupts
 * enabled under one count of polls derived from the rate in force, and ends
 * `spi_stalled` when it runs out. A request over a block of this host's own
 * that is still on the engines is refused before anything moves. The three
 * buffers of a Request are lent until its SpiDone; the Request itself for the
 * call.
 *
 * WHEN A REQUEST ENDS, THE WIRE HAS ENDED, on either engine: RXNE rises here
 * after the last SCK edge and not before it, in all four modes (measured on
 * the CH32V006, CH32V203, CH32V303 and CH32X035), so the select rises after
 * the clock with no wait of the driver's own.
 *
 * AFTER A FAILURE THE PROGRAM CALLS NOTHING. A request that stalled has
 * released its select and D/C and reset the block; a fault on the engines
 * (`spi_dma_fault`: a DMA transfer error, a frame the receive channel lost, a
 * mode fault) releases them in the vector and owes the reset, which the next
 * request pays before it moves anything. recover() is for a transaction that
 * never answered (the timed arbiter's).
 *
 * WHAT THE DIES DISAGREE ON. Three of the block's rules are not the same
 * silicon everywhere, and the code below is written to hold on all of it:
 *
 *  - OVR falls to a DATAR read and then a STATR read (20.2.7). So it does on
 *    the CH32V203C8T6 and the CH32V303CBT6 and VCT6, where that STATR load
 *    still shows it, and on the CH32V006K8U6, where it takes a STATR load after
 *    the DATAR read. On the CH32V003F4P6 and the CH32X035F8U6 it falls at a
 *    DATAR read after a STATR load that showed it. STATR, DATAR, STATR is
 *    right on all five (flush_rx()).
 *  - MODF falls to a STATR access and then a CTLR1 write (20.2.7). On the
 *    CH32V203C8T6 a read of CTLR1 or CTLR2 between the two leaves it standing,
 *    on the CH32V303CBT6 it does not; the two are adjacent here
 *    (clear_mode_fault()).
 *  - BSY falls a few cycles BEFORE the last frame lands in DATAR on the
 *    CH32X035F8U6 (mode 3 at /256), and not on the CH32V006F8U6, the
 *    CH32V203C8T6 and the CH32V303CBT6; on the CH32V003 it was not measured.
 *    The table's busy_ends_early.
 *
 * WHAT BSY SAYS, per shape. A host in full duplex, or sending on one line:
 * high from the first frame to the end of the last, the buffer's included. A
 * host that only receives (RXONLY, or BIDIMODE with BIDIOE clear) clocks for
 * as long as SPE is set, so BSY never falls until SPE does
 * (receive_only_host()). An I2S host that receives keeps BSY low throughout
 * (20.3.6.1), and nothing may wait for it.
 *
 * The DMA CHANNEL IS THE REQUEST on these chips, so an engine on any channel
 * but the two its instance is wired to does not compile. And a request that
 * rises while its channel is disabled is LATCHED and served at the channel's
 * next enable (measured on the CH32V006 and the CH32V203: a stale frame became
 * the block's first byte), so both channels are programmed first and the two
 * requests raised after them, in one store: with a store for each, a block of
 * one frame completed inside the launch and the launch's last store raised
 * again what the completion had dropped (measured).
 *
 * THE HIGH-SPEED READ (HSCR.HSRXEN) samples MISO later, for a client whose
 * answer comes too late at the top rate. With the bit set the rates are
 * another ladder, the bus clock over BR + 2 (measured on the CH32X035F8U6;
 * 20.4.1 gives it for some lots of the CH32V30x), and /2 is the one code both
 * ladders share. So the bit is up at /2 alone and falls before another code is
 * written, and since three of the four manuals have the register write-only a
 * copy of it is kept here. Without it a CH32X035F8U6 against a CH32V006's
 * client in mode 3 read a frame's first bit wrong in 29 windows of 70, and in
 * none of 28 with it; a CH32V303VCT6's SPI2 against its own SPI3, at 36 MHz,
 * read 254 bytes of 256 wrong without it and none with it.
 *
 * A WORD ON WIDTH. The registers are sixteen bits wide at a stride of four
 * bytes and are reached here as 32-bit words, the upper half reserved: no
 * manual forbids it. This form of the driver has not run on silicon; the
 * measurements above were made on the same sequences with half-word accesses.
 */

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <bit>
#include <concepts>
#include <optional>
#include <span>
#include <type_traits>

#include "kernel/borrowed.hpp"
#include "kernel/post.hpp"
#include "st/chip.hpp"
#include "st/spi_words.hpp"
#include "util/clock.hpp"
#include "util/placement.hpp"
#include "util/register.hpp"
#include "util/spi_bus.hpp"
#include "util/vector_need.hpp"
#include "wch/regs/spi_v1.hpp"

namespace brio {

/// STATR's flags by meaning: what status() and isr() answer.
struct WchSpiV1Flag {
    WchSpiV1Flag() = delete;
    using Statr = WchSpiV1Regs::Statr;
    static constexpr uint32_t rxne = Statr::rxne;
    static constexpr uint32_t txe = Statr::txe;
    static constexpr uint32_t crc_error = Statr::crcerr;
    static constexpr uint32_t mode_fault = Statr::modf;
    static constexpr uint32_t overrun = Statr::ovr;
    static constexpr uint32_t busy = Statr::bsy;
    /// What ERRIE raises in the SPI face (20.2.8).
    static constexpr uint32_t errors = crc_error | mode_fault | overrun;
    /// The audio face's two, and what ERRIE raises in it (20.3.8).
    static constexpr uint32_t underrun = Statr::udr;
    static constexpr uint32_t channel_side = Statr::chside;
    static constexpr uint32_t i2s_errors = overrun | underrun;
};

/// BR: SCK is the instance's bus clock over a power of two (20.4.1).
enum class WchSpiV1Clock : uint8_t {
    div2 = 0, div4 = 1, div8 = 2, div16 = 3, div32 = 4, div64 = 5, div128 = 6, div256 = 7,
};

constexpr uint16_t wch_spi_v1_division(WchSpiV1Clock c) {
    return static_cast<uint16_t>(2u << static_cast<uint8_t>(c));
}
constexpr uint32_t wch_spi_v1_sck_hz(uint32_t bus_hz, WchSpiV1Clock c) {
    return bus_hz >> (static_cast<uint8_t>(c) + 1u);
}
/// The fastest code at or below `max_hz`. A rate is never rounded UP to what
/// a device cannot take: nothing when even /256 is too fast.
constexpr std::optional<WchSpiV1Clock> wch_spi_v1_rate_for(uint32_t bus_hz, uint32_t max_hz) {
    if (bus_hz == 0u || max_hz == 0u) {
        return {};
    }
    for (uint8_t code = 0; code < 8u; ++code) {
        if ((bus_hz >> (code + 1u)) <= max_hz) {
            return static_cast<WchSpiV1Clock>(code);
        }
    }
    return {};
}

/// DFF: the frame is 8 bits or 16.
enum class WchSpiV1DataSize : uint8_t { bits8 = 0, bits16 = 1 };
constexpr bool wch_spi_v1_frame_is_halfword(WchSpiV1DataSize s) { return s == WchSpiV1DataSize::bits16; }
constexpr uint8_t wch_spi_v1_data_bits(WchSpiV1DataSize s) { return s == WchSpiV1DataSize::bits16 ? 16u : 8u; }
constexpr uint16_t wch_spi_v1_frame_mask(WchSpiV1DataSize s) {
    return s == WchSpiV1DataSize::bits16 ? 0xFFFFu : 0x00FFu;
}

/// Who drives the select (20.2.1): SSM with SSI in the pad's place, the pad as
/// an output (SSOE, a host's: low from the first frame until SPE falls), or the
/// pad as an input (a client's select; on a host, another host's claim).
enum class WchSpiV1Nss : uint8_t { software, hardware_output, hardware_input };

/// RXONLY, BIDIMODE and BIDIOE (20.2.4).
enum class WchSpiV1Direction : uint8_t {
    full_duplex,
    receive_only,
    half_duplex_out,
    half_duplex_in,
};

/// One configuration of the block.
struct WchSpiV1Config {
    SpiRole role = SpiRole::host;
    SpiMode mode = SpiMode::mode0;
    WchSpiV1Clock clock = WchSpiV1Clock::div16;
    WchSpiV1DataSize bits = WchSpiV1DataSize::bits8;
    bool lsb_first = false;
    WchSpiV1Nss nss = WchSpiV1Nss::software;
    WchSpiV1Direction direction = WchSpiV1Direction::full_duplex;
    bool crc = false;
    uint16_t crc_polynomial = 0x0007u;
    bool dma_transmit = false;
    bool dma_receive = false;
    /// NSS, SCK and MOSI open drain: a chip whose table has_open_drain.
    bool open_drain = false;
    /// The later sampling of MISO: a host at /2.
    bool high_speed_read = false;
};

/// Is this a configuration the block has? Every enumeration within its field;
/// the CRC in full duplex alone (20.2.5) and with a polynomial; NSS an output
/// of a host alone (20.4.2); the high-speed read a host's at /2 (the header
/// above says why).
constexpr bool wch_spi_v1_config_valid(const WchSpiV1Config& c) {
    if (static_cast<uint8_t>(c.role) > 1u || static_cast<uint8_t>(c.mode) > 3u ||
        static_cast<uint8_t>(c.clock) > 7u || static_cast<uint8_t>(c.bits) > 1u ||
        static_cast<uint8_t>(c.nss) > 2u || static_cast<uint8_t>(c.direction) > 3u) {
        return false;
    }
    if (c.crc && (c.direction != WchSpiV1Direction::full_duplex || c.crc_polynomial == 0u)) {
        return false;
    }
    if (c.role == SpiRole::client && c.nss == WchSpiV1Nss::hardware_output) {
        return false;
    }
    return !c.high_speed_read || (c.role == SpiRole::host && c.clock == WchSpiV1Clock::div2);
}

/// CTLR1 for a configuration, SPE clear.
constexpr uint32_t wch_spi_v1_ctlr1_of(const WchSpiV1Config& c) {
    using Ctlr1 = WchSpiV1Regs::Ctlr1;
    static_assert(Ctlr1::cpha == static_cast<uint32_t>(SpiMode::mode1) &&
                  Ctlr1::cpol == static_cast<uint32_t>(SpiMode::mode2));
    uint32_t v = Ctlr1::br.of(static_cast<uint32_t>(c.clock)) | static_cast<uint32_t>(c.mode);
    if (c.role == SpiRole::host) { v |= Ctlr1::mstr; }
    if (c.lsb_first) { v |= Ctlr1::lsbfirst; }
    if (c.nss == WchSpiV1Nss::software) {
        v |= Ctlr1::ssm;
        if (c.role == SpiRole::host) { v |= Ctlr1::ssi; }   // a host whose select reads low is demoted
    }
    if (c.bits == WchSpiV1DataSize::bits16) { v |= Ctlr1::dff; }
    if (c.crc) { v |= Ctlr1::crcen; }
    switch (c.direction) {
        case WchSpiV1Direction::full_duplex:     break;
        case WchSpiV1Direction::receive_only:    v |= Ctlr1::rxonly; break;
        case WchSpiV1Direction::half_duplex_out: v |= Ctlr1::bidimode | Ctlr1::bidioe; break;
        case WchSpiV1Direction::half_duplex_in:  v |= Ctlr1::bidimode; break;
    }
    return v;
}

/// CTLR2 for a configuration, the interrupt enables apart: they are the
/// verbs', and a configuration keeps them.
constexpr uint32_t wch_spi_v1_ctlr2_of(const WchSpiV1Config& c) {
    using Ctlr2 = WchSpiV1Regs::Ctlr2;
    uint32_t v = 0;
    if (c.nss == WchSpiV1Nss::hardware_output) { v |= Ctlr2::ssoe; }
    if (c.dma_transmit) { v |= Ctlr2::txdmaen; }
    if (c.dma_receive) { v |= Ctlr2::rxdmaen; }
    if (c.open_drain) { v |= Ctlr2::oden; }
    return v;
}

/// Four pads, no two of them the same one.
template <typename Sel>
constexpr bool wch_spi_v1_pads_apart(const Sel (&all)[4]) {
    for (uint8_t i = 0; i < 4u; ++i) {
        for (uint8_t j = static_cast<uint8_t>(i + 1u); j < 4u; ++j) {
            if (all[i].valid() && all[j].valid() && all[i].port == all[j].port && all[i].pin == all[j].pin) {
                return false;
            }
        }
    }
    return true;
}

/**
 * A chip's table for this block (st/chip.hpp says what a table is): the common
 * part, and the members below. brio/ch32v00x/spi.hpp, brio/ch32vx03/spi.hpp and
 * brio/ch32x035/spi.hpp each write one.
 */
template <typename C>
concept WchSpiV1Chip = StChip<C> && requires(bool on, uint32_t hz, uint8_t column, const typename C::SpiPins& pins,
                                             const typename C::PinSel sel, SpiMode mode) {
    /// The pads of a link: `sck`, `mosi`, `miso`, `nss`, of C::PinSel, each
    /// absent when not valid(), and `remap`, the column of the AFIO they are.
    { pins.sck } -> std::convertible_to<typename C::PinSel>;
    { pins.mosi } -> std::convertible_to<typename C::PinSel>;
    { pins.miso } -> std::convertible_to<typename C::PinSel>;
    { pins.nss } -> std::convertible_to<typename C::PinSel>;
    { pins.remap } -> std::convertible_to<uint8_t>;
    /// Are they a link of this instance on this package: pads it bonds, of
    /// that column where the family holds a column whole, no two the same.
    { C::template pins_valid<1>(pins) } -> std::same_as<bool>;
    /// May this pad be driven? Not where the package joins it with another.
    { C::pad_drives(sel) } -> std::same_as<bool>;

    /// Is there an instance of this number, where, on which line.
    { C::template present<1>() } -> std::same_as<bool>;
    { C::template regs<1>() } -> std::same_as<WchSpiV1Regs::Block<typename C::Word>&>;
    { C::template irq<1>() } -> std::same_as<typename C::Irq>;
    /// Its clock gate, its reset line, its bus clock at an HCLK, and the write
    /// of its column (false for one the instance has not).
    C::template bus_clock<1>(on);
    { C::template bus_clock<1>() } -> std::same_as<bool>;
    C::template reset<1>();
    { C::template bus_hz_at<1>(hz) } -> std::same_as<uint32_t>;
    { C::template route<1>(column) } -> std::same_as<bool>;

    /// The DMA channel each request is wired to; whether an engine sits
    /// there, and whether two are apart.
    { C::template dma_rx_channel<1>() } -> std::same_as<uint8_t>;
    { C::template dma_tx_channel<1>() } -> std::same_as<uint8_t>;
    { C::template engine_placed<1, typename C::NoEngine, true>() } -> std::same_as<bool>;
    { C::template engines_distinct<typename C::NoEngine, typename C::NoEngine>() } -> std::same_as<bool>;

    /// CTLR2.ODEN is there (the CH32X035).
    { C::has_open_drain } -> std::convertible_to<bool>;
    /// What a host asks of HSRXEN when its Config says nothing.
    { C::high_speed_read_default } -> std::convertible_to<bool>;
    /// BSY falls before the last frame is in DATAR (measured on the CH32X035F8U6).
    { C::busy_ends_early } -> std::convertible_to<bool>;
    /// Can a client whose MISO is driven answer in this mode and bit order?
    /// Which cannot is a fact of each die, and a listener is served in all.
    { C::client_answers(mode, on) } -> std::same_as<bool>;
    /// One high read of the select pad is not yet the host's close (the
    /// client's runs).
    { C::select_rings } -> std::convertible_to<bool>;
    /// Flash is scarcer than cycles: one polled loop a width and one copy of
    /// start(), against a loop for each kind of source and start() inline.
    { C::compact } -> std::convertible_to<bool>;
    /// The slew of a host's SCK and MOSI and of a client's MISO until the
    /// program says otherwise.
    { C::default_speed } -> std::convertible_to<typename C::PinSpeed>;

    /// The parts with the audio face, per instance.
    { C::template has_i2s<1>() } -> std::same_as<bool>;
};

/**
 * WchSpiV1<C, n>: one instance, a program's Spi<n>.
 *
 * Every register and flag as a verb. The verbs that change CTLR2 - the DMA
 * requests, the interrupt enables, SSOE, ODEN - do it under the chip's guard,
 * one load and one store: a vector of this instance drops enables of its own in
 * the same register, and an unguarded change around it would raise them again.
 * CTLR1's are not guarded: no vector body here writes CTLR1.
 */
template <WchSpiV1Chip C, uint8_t n>
struct WchSpiV1 {
    static_assert(C::template present<n>(),
                  "brio Spi: this part has no SPI instance of that number (its datasheet's table of "
                  "peripherals, brio/<family>/parts/)");

    WchSpiV1() = delete;

    using Chip = C;
    using Regs = WchSpiV1Regs;
    using Ctlr1 = Regs::Ctlr1;
    using Ctlr2 = Regs::Ctlr2;
    using Statr = Regs::Statr;
    using Hscr = Regs::Hscr;

    static constexpr uint8_t number = n;
    static constexpr typename C::Irq irq = C::template irq<n>();
    static constexpr uint8_t dma_rx_channel = C::template dma_rx_channel<n>();
    static constexpr uint8_t dma_tx_channel = C::template dma_tx_channel<n>();

    [[gnu::always_inline]] static auto& regs() { return C::template regs<n>(); }

    static void bus_clock(bool on) { C::template bus_clock<n>(on); }
    static bool bus_clock() { return C::template bus_clock<n>(); }
    /// The reset line's pulse: every register back to its reset value, HSCR
    /// with them. It does not open a closed clock gate.
    static void reset() {
        C::template reset<n>();
        hscr_ = 0;
    }
    /// Choose the instance's column of pads: false for one it has not.
    [[gnu::always_inline]] static bool remap(uint8_t column) { return C::template route<n>(column); }
    /// The rate SCK divides, for the clock a program runs on.
    // clock-lint: a rate helper - it returns the rate in force and keeps nothing; its callers are judged
    template <typename Clock>
    static constexpr uint32_t bus_hz(Clock clock) {
        return C::template bus_hz_at<n>(clock_hz(clock));
    }

    // ---- configuration ------------------------------------------------------

    static constexpr bool config_valid(const WchSpiV1Config& c) {
        return wch_spi_v1_config_valid(c) && (!c.open_drain || C::has_open_drain);
    }

    /// Write a configuration and leave SPE clear; the interrupt enables stay
    /// as they are. False, and nothing written, for one the block has not. It
    /// does not wait for a frame in flight: disable() does.
    static bool configure(const WchSpiV1Config& c) {
        if (!config_valid(c)) {
            return false;
        }
        write_config(c);
        return true;
    }
    template <WchSpiV1Config c>
    static void configure() {
        static_assert(config_valid(c),
                      "brio Spi: this configuration is not one the block has - a field holds a value its "
                      "register field does not encode, the CRC is asked for outside full duplex or with a "
                      "zero polynomial, a CLIENT is asked for the NSS OUTPUT, which is a host's (20.4.2), "
                      "open-drain outputs are asked of a part without ODEN, or the high-speed read is asked "
                      "of a client or at a rate other than /2");
        write_config(c);
    }

    static void enable() { regs().CTLR1 = regs().CTLR1 | Ctlr1::spe; }
    static bool enabled() { return (regs().CTLR1 & Ctlr1::spe) != 0u; }

    /// Drain, then clear SPE: clearing it under a frame cuts the frame on the
    /// wire. TXE, then not BSY, each waited for no longer than the slowest
    /// frame this block clocks; false when a wait ran out. A client whose host
    /// is slower than that, or stopped, answers false. A host that only
    /// receives is not waited for: it clocks until SPE falls
    /// (stop_receive_only()).
    static bool disable() {
        bool ok = true;
        if (enabled() && !receive_only_host()) {
            ok = wait_until([] { return txe(); }) && wait_until([] { return !busy(); });
        }
        regs().CTLR1 = regs().CTLR1 & ~Ctlr1::spe;
        return ok;
    }

    /// A host that clocks for as long as SPE stands: RXONLY, or one line
    /// turned inwards.
    static bool receive_only_host() {
        const uint32_t c = regs().CTLR1;
        if ((c & Ctlr1::mstr) == 0u) {
            return false;
        }
        return (c & Ctlr1::bidimode) != 0u ? (c & Ctlr1::bidioe) == 0u : (c & Ctlr1::rxonly) != 0u;
    }

    struct ReceiveOnlyStop {
        std::optional<uint16_t> last;   ///< the frame in flight when SPE fell
        bool stopped;                   ///< BSY fell within the wait
    };
    /// Stop such a host: SPE down, then the frame in flight, which completes.
    static ReceiveOnlyStop stop_receive_only(WchSpiV1DataSize bits) {
        regs().CTLR1 = regs().CTLR1 & ~Ctlr1::spe;
        std::optional<uint16_t> last{};
        if (wait_until([] { return rxne(); })) {
            last = data(bits);
        }
        return {last, wait_until([] { return !busy(); })};
    }

    static SpiRole role() { return (regs().CTLR1 & Ctlr1::mstr) != 0u ? SpiRole::host : SpiRole::client; }
    static SpiMode mode() { return static_cast<SpiMode>(regs().CTLR1 & (Ctlr1::cpha | Ctlr1::cpol)); }
    static WchSpiV1Clock clock() { return static_cast<WchSpiV1Clock>(Ctlr1::br.in(regs().CTLR1)); }
    static WchSpiV1DataSize bits() {
        return (regs().CTLR1 & Ctlr1::dff) != 0u ? WchSpiV1DataSize::bits16 : WchSpiV1DataSize::bits8;
    }

    // ---- data and status ----------------------------------------------------

    static void data(uint16_t v) { regs().DATAR = v; }
    static void data(WchSpiV1DataSize, uint16_t v) { regs().DATAR = v; }
    static uint16_t data() { return static_cast<uint16_t>(regs().DATAR); }
    static uint16_t data(WchSpiV1DataSize bits) {
        return static_cast<uint16_t>(regs().DATAR & wch_spi_v1_frame_mask(bits));
    }
    static void data8(uint8_t v) { regs().DATAR = v; }
    static uint8_t data8() { return static_cast<uint8_t>(regs().DATAR); }
    /// What a DMA channel is pointed at.
    static typename C::Word* data_address() { return &regs().DATAR; }

    static bool rxne() { return (regs().STATR & Statr::rxne) != 0u; }
    static bool txe() { return (regs().STATR & Statr::txe) != 0u; }
    static bool busy() { return (regs().STATR & Statr::bsy) != 0u; }
    static uint32_t status() { return regs().STATR; }

    /// Empty the receive buffer and put OVR down: STATR, DATAR, STATR, the one
    /// order right on every die (the header above). On the CH32V203 and the
    /// CH32V303 the last load may still show the flag; the next does not.
    [[gnu::always_inline]] static void flush_rx() {
        auto& r = regs();
        [[maybe_unused]] const uint32_t shown = r.STATR;
        [[maybe_unused]] const uint32_t dropped = r.DATAR;
        [[maybe_unused]] const uint32_t after = r.STATR;
    }

    // ---- errors (20.2.7) ----------------------------------------------------

    static bool overrun() { return (regs().STATR & Statr::ovr) != 0u; }
    static void clear_overrun() { flush_rx(); }

    static bool mode_fault() { return (regs().STATR & Statr::modf) != 0u; }
    /// A STATR read and a CTLR1 write with nothing between them, so CTLR1 is
    /// read first. On the CH32X035F8U6 the store is posted, and a STATR load
    /// right behind it may still show the flag: a few are made before the
    /// answer is false. While MODF stands a write that raises SPE does not
    /// take; a host it has demoted (SPE and MSTR clear) needs configure().
    static bool clear_mode_fault() {
        auto& r = regs();
        const uint32_t ctlr1 = r.CTLR1;
        [[maybe_unused]] const uint32_t shown = r.STATR;
        r.CTLR1 = ctlr1;
        for (uint8_t k = 0; k < mode_fault_settle_reads; ++k) {
            if (!mode_fault()) {
                return true;
            }
        }
        return false;
    }
    static constexpr uint8_t mode_fault_settle_reads = 8;

    static bool crc_error() { return (regs().STATR & Statr::crcerr) != 0u; }
    static void clear_crc_error() { regs().STATR = Statr::reg.defined() & ~Statr::crcerr; }

    // ---- CRC (20.2.5) -------------------------------------------------------

    /// The checksum goes out behind the frame just written: call it at once
    /// after writing the last one.
    static void crc_next() { regs().CTLR1 = regs().CTLR1 | Ctlr1::crcnext; }
    /// The polynomial. False, and nothing written, for zero.
    static bool crc_polynomial(uint16_t poly) {
        if (poly == 0u) {
            return false;
        }
        regs().CRCR = poly;
        return true;
    }
    static uint16_t crc_polynomial() { return static_cast<uint16_t>(regs().CRCR); }
    /// The two sums, to be read with BSY low (20.4.6, 20.4.7).
    static uint16_t rx_crc() { return static_cast<uint16_t>(regs().RCRCR); }
    static uint16_t tx_crc() { return static_cast<uint16_t>(regs().TCRCR); }

    // ---- the select and the lines -------------------------------------------

    /// SSI under SSM: `true` puts a low level where the pad was, which selects
    /// a client and demotes a host.
    static void software_select(bool selected) {
        regs().CTLR1 = selected ? (regs().CTLR1 & ~Ctlr1::ssi) : (regs().CTLR1 | Ctlr1::ssi);
    }
    /// BIDIOE: turn a one-line link outwards or inwards.
    static void half_duplex_output(bool on) {
        regs().CTLR1 = on ? (regs().CTLR1 | Ctlr1::bidioe) : (regs().CTLR1 & ~Ctlr1::bidioe);
    }
    /// ODEN: NSS, SCK and MOSI open drain, never a client's MISO.
    static void open_drain(bool on)
        requires(C::has_open_drain)
    {
        replace_ctlr2(Ctlr2::oden, on ? Ctlr2::oden.mask : 0u);
    }
    static bool open_drain()
        requires(C::has_open_drain)
    {
        return (regs().CTLR2 & Ctlr2::oden) != 0u;
    }

    // ---- the high-speed read (20.4.10) --------------------------------------

    /// True when done. False, and nothing written, for a client or at a code
    /// other than /2, where the bit would change the rate as well.
    static bool high_speed_read(bool on) {
        if (on && (role() != SpiRole::host || clock() != WchSpiV1Clock::div2)) {
            return false;
        }
        high_speed_read_raw(on);
        return true;
    }
    /// What was last asked: the copy, for the register may read 0.
    static bool high_speed_read() { return (hscr_ & Hscr::hsrxen) != 0u; }
    /// The write alone, no question asked.
    static void high_speed_read_raw(bool on) {
        hscr_ = on ? static_cast<uint8_t>(Hscr::hsrxen.mask) : uint8_t{0};
        regs().HSCR = hscr_;
    }
    /// The register as the die answers it.
    static uint16_t hscr_register() { return static_cast<uint16_t>(regs().HSCR); }

    // ---- requests and interrupts --------------------------------------------

    static void dma_requests(bool tx, bool rx) {
        replace_ctlr2(Ctlr2::txdmaen | Ctlr2::rxdmaen,
                      (tx ? Ctlr2::txdmaen.mask : 0u) | (rx ? Ctlr2::rxdmaen.mask : 0u));
    }
    /// The two requests, and ERRIE with them, in one store: a frame the receive
    /// channel lost leaves its count short for ever, and OVR through ERRIE is
    /// what says so.
    static void engine_requests(bool tx, bool rx) {
        replace_ctlr2(Ctlr2::txdmaen | Ctlr2::rxdmaen | Ctlr2::errie,
                      (tx ? Ctlr2::txdmaen.mask : 0u) | (rx ? Ctlr2::rxdmaen.mask : 0u) |
                          (tx || rx ? Ctlr2::errie.mask : 0u));
    }
    static void rxne_interrupt(bool on) { replace_ctlr2(Ctlr2::rxneie, on ? Ctlr2::rxneie.mask : 0u); }
    static void txe_interrupt(bool on) { replace_ctlr2(Ctlr2::txeie, on ? Ctlr2::txeie.mask : 0u); }
    static void error_interrupt(bool on) { replace_ctlr2(Ctlr2::errie, on ? Ctlr2::errie.mask : 0u); }

    /// The vector's body: the flags that are up AND enabled, of WchSpiV1Flag.
    /// It clears nothing.
    [[gnu::always_inline]] static uint32_t isr() {
        const uint32_t st = regs().STATR;
        const uint32_t en = regs().CTLR2;
        uint32_t up = 0;
        if ((en & Ctlr2::rxneie) != 0u) { up |= st & WchSpiV1Flag::rxne; }
        if ((en & Ctlr2::txeie) != 0u) { up |= st & WchSpiV1Flag::txe; }
        if ((en & Ctlr2::errie) != 0u) { up |= st & WchSpiV1Flag::errors; }
        return up;
    }

    /// The turns of a drain's wait: a frame of 16 bits at /256, on a bus that
    /// divides the core's clock by up to 16.
    static constexpr uint32_t frame_spins = (16u * 256u * 16u + C::poll_turn_cycles - 1u) / C::poll_turn_cycles;

private:
    static void write_config(const WchSpiV1Config& c) {
        auto& r = regs();
        r.CTLR1 = r.CTLR1 & ~Ctlr1::spe;
        if (c.crc) {
            // Both sums start from zero: CRCEN's rise is what clears them
            // (20.2.5), so it goes down first.
            r.CTLR1 = r.CTLR1 & ~Ctlr1::crcen;
            r.CRCR = c.crc_polynomial;
        }
        r.CTLR1 = wch_spi_v1_ctlr1_of(c);
        const uint32_t ctlr2 = wch_spi_v1_ctlr2_of(c);
        {
            typename C::Guard guard;
            r.CTLR2 = (r.CTLR2 & (Ctlr2::errie | Ctlr2::rxneie | Ctlr2::txeie)) | ctlr2;
        }
        high_speed_read_raw(c.high_speed_read);
    }
    [[gnu::always_inline]] static void replace_ctlr2(uint32_t field, uint32_t value) {
        typename C::Guard guard;
        regs().CTLR2 = (regs().CTLR2 & ~field) | value;
    }
    template <typename Pred>
    static bool wait_until(Pred pred) {
        for (uint32_t spins = frame_spins; spins != 0u; --spins) {
            if (pred()) {
                return true;
            }
        }
        return false;
    }

    static inline uint8_t hscr_ = 0;
};

/**
 * WchSpiV1Host<C, n, pins, TxEngine, RxEngine, Placement>: the host, a
 * program's SpiHost.
 *
 * THE RECEIVE LOOP KEEPS ONE FRAME IN FLIGHT and gives up the write-ahead the
 * transmit buffer allows: with one buffer to receive into, a second frame under
 * way when the core is taken away for a frame's time is a frame lost, and no
 * poll can bound that. The transmit-only loop reads nothing, so it writes on
 * TXE and holds the wire without a gap for as long as the core keeps up.
 *
 * A TRANSACTION ON THE ENGINES takes one interrupt, the receive channel's:
 * every frame that came back was clocked out first. The transmit channel rings
 * for an error alone. A phase with nothing to send repeats a cell of ones, held
 * in RAM (from the flash the CH32V006's channel fell 3 percent behind the wire
 * at /2, measured); a phase with nothing to keep reads into one cell.
 *
 * THE CONFIGURATION IS ONE COMPARE. A request's mode, rate and frame size sit
 * in one word of the Request; while that word does not change, CTLR1 is not
 * touched. When it does, the block is drained and SPE put down around the
 * change, as 20.4.1 asks.
 */
template <WchSpiV1Chip C, uint8_t n, typename C::SpiPins pins, typename TxEngine = typename C::NoEngine,
          typename RxEngine = typename C::NoEngine, typename Placement = InFlash>
class WchSpiV1Host {
    using S = WchSpiV1<C, n>;
    using Ctlr1 = WchSpiV1Regs::Ctlr1;
    using Statr = WchSpiV1Regs::Statr;
    using PinRef = typename C::PinRef;
    using PinSpeed = typename C::PinSpeed;
    using Line = StLine<typename C::Chip, S::irq>;

    static_assert(HotPlacement<Placement, typename C::Platform>,
                  "brio SpiHost: the placement is util/placement.hpp's InFlash (the default) or InRam, and InRam "
                  "is for a family whose platform places code there");
    static_assert(sizeof(TxEngine) > 0 && sizeof(RxEngine) > 0,
                  "brio SpiHost: the engine slots must name a complete type - a DmaTxEngine and a DmaRxEngine from "
                  "the family's dma.hpp, or NoDmaEngine (the default)");
    static_assert(TxEngine::present == RxEngine::present,
                  "brio SpiHost: name both DMA engines or neither - the data phase is full duplex and its "
                  "completion is the RECEIVE block's");
    static_assert([] {
        if constexpr (TxEngine::present) {
            return std::is_same_v<typename TxEngine::element, typename RxEngine::element> &&
                   sizeof(typename TxEngine::element) <= 2u;
        } else {
            return true;
        }
    }(), "brio SpiHost: the two engines carry one element, uint8_t or uint16_t - DATAR is sixteen bits, and the "
         "element is the widest frame the engines serve");
    static_assert(C::template engines_distinct<TxEngine, RxEngine>(),
                  "brio SpiHost: the two engines must ride two different DMA channels");
    static_assert(C::template engine_placed<n, TxEngine, true>() && C::template engine_placed<n, RxEngine, false>(),
                  "brio SpiHost: on these chips the DMA channel IS the request - an engine on any channel but the "
                  "one this instance's request is wired to would wait for a request that never comes "
                  "(Spi<n>::dma_tx_channel and dma_rx_channel)");
    static_assert(C::template engine_claimed<TxEngine, DmaOwner<DmaPeriph::spi, n, DmaSignal::tx>>());
    static_assert(C::template engine_claimed<RxEngine, DmaOwner<DmaPeriph::spi, n, DmaSignal::rx>>());
    static_assert(C::template pins_valid<n>(pins),
                  "brio SpiHost: these SPI pads are not a link on this part - SCK is required, no two signals may "
                  "name the same pad, the remap code must be a column the instance has, and every named pad must be "
                  "one the package bonds");
    static_assert(pins.mosi.valid(),
                  "brio SpiHost: a host needs SCK and MOSI; MISO is optional only for a write-only bus");
    static_assert(C::pad_drives(pins.sck) && C::pad_drives(pins.mosi),
                  "brio SpiHost: a host DRIVES SCK and MOSI, and this package joins one of those pads with another - "
                  "the datasheet forbids it as an output");

    using SckPin = typename C::template Pad<pins.sck>;
    using MosiPin = typename C::template Pad<pins.mosi>;
    using MisoPin = typename C::template Pad<pins.miso.valid() ? pins.miso : pins.sck>;
    using NssPin = typename C::template Pad<pins.nss.valid() ? pins.nss : pins.sck>;

public:
    WchSpiV1Host() = delete;

    using Resource = S;
    static constexpr uint8_t number = n;
    static constexpr typename C::SpiPins pin_pads = pins;
    static constexpr bool has_engines = TxEngine::present;
    /// Can this host run a request naming SpiEngine::dma? The contract's name
    /// for it (docs/design/spi-bus.md): a program that posts one asserts it.
    static constexpr bool has_dma = has_engines;
    static constexpr bool placed_in_ram = std::is_same_v<Placement, InRam>;

    /// One transaction. The field names are the contract of every brio target
    /// (docs/design/spi-bus.md); a frame of 16 bits is two bytes of a buffer,
    /// the low one first, and `len` and `cmd_len` count frames.
    struct Request {
        PinRef cs;      ///< low around the transaction, set() after it
        PinRef dc;      ///< low for the command phase, high for the data
        Borrowed<const uint8_t, Lease::reply> cmd;
        Borrowed<const uint8_t, Lease::reply> tx;   ///< null: ones go out
        Borrowed<uint8_t, Lease::reply> rx;         ///< null: what comes back is dropped
        uint16_t len;
        uint8_t cmd_len;
        SpiEngine engine = SpiEngine::polled;
        uint8_t cs_setup_us = 0;
        WchSpiV1Clock clock = WchSpiV1Clock::div16;
        SpiMode mode = SpiMode::mode0;
        WchSpiV1DataSize bits = WchSpiV1DataSize::bits8;
        ReplyTo<SpiDone> reply;
    };
    static_assert(std::is_trivially_copyable_v<Request>);
    static_assert(offsetof(Request, cs_setup_us) % 4u == 0u &&
                      offsetof(Request, clock) == offsetof(Request, cs_setup_us) + 1u &&
                      offsetof(Request, mode) == offsetof(Request, cs_setup_us) + 2u &&
                      offsetof(Request, bits) == offsetof(Request, cs_setup_us) + 3u,
                  "the configuration is one word of the Request (request_key())");

    struct Config {
        /// No request goes faster than this: its rate is clamped to the
        /// fastest code at or below it. 0: no ceiling.
        uint32_t max_sck_hz = 0;
        /// SCK, MOSI and NSS open drain, on a part that has it.
        bool open_drain = false;
        /// HSRXEN while a request's rate is /2 (the header above).
        bool high_speed_read = C::high_speed_read_default;
    };

    /**
     * Bring the instance up as a host: gate, reset, column, configuration,
     * engines, pads, SPE. False when the ceiling is below the slowest rate, or
     * the configuration names what the part has not: then no pad is driven.
     */
    template <typename Clock>
    static bool init(Clock clock, const Config& cfg) {
        static_assert(StChipClock<C, Clock>);
        static_assert(clock_follows<Clock, WchSpiV1Host>(),
                      "this SpiHost is initialized with a DynamicClock that does not list it among its Users: its SCK "
                      "ceiling would go stale, and its transfers would run, across a clock change");
        Line::give(line_held_);
        wait_ = C::template delay_bound<Clock>;
        ceiling_hz_ = cfg.max_sck_hz;
        high_speed_ = cfg.high_speed_read;
        open_drain_ = cfg.open_drain;
        dma_active_ = false;
        if (!ceiling_made_at(clock_hz(clock)) || (cfg.open_drain && !C::has_open_drain)) {
            return false;
        }
        ctlr1_ = 0;   // the bit order of a life before this one
        ctlr1_ = ctlr1_of(SpiMode::mode0, WchSpiV1Clock::div16, WchSpiV1DataSize::bits8);
        derive(clock_hz(clock));
        S::bus_clock(true);
        if (!reset_block()) {
            return false;
        }
        status_ = spi_ok;
        if constexpr (has_engines) {
            arm_engines();
            [[maybe_unused]] static constexpr NeedsVector<static_cast<uint32_t>(S::irq)> vector_need{};
            Line::take(line_held_);
        }
        drive_pads();
        if constexpr (pins.miso.valid()) {
            C::template listen<pins.miso>(false);
        }
        return true;
    }
    template <typename Clock>
    static bool init(Clock clock, uint32_t max_sck_hz = 0) {
        return init(clock, Config{.max_sck_hz = max_sck_hz});
    }

    // ---- the clock's follower (util/clock.hpp) ------------------------------

    static constexpr bool serves(uint32_t) { return true; }
    /// `cannot` for a rate at which even /256 is over the ceiling: that will
    /// never do, so it is said before `busy`.
    static ClockReady prepare(uint32_t hz) {
        if (!holds_block()) {
            return ClockReady::ready;
        }
        if (!ceiling_made_at(hz)) {
            return ClockReady::cannot;
        }
        return busy() ? ClockReady::busy : ClockReady::ready;
    }
    /// The clock has fallen under a transaction: end it if there is one
    /// (clock_lost() says so), and follow the rate. False when the ceiling
    /// cannot be kept there: the host then runs at /256.
    static bool fail_over(uint32_t hz) {
        bool cut = false;
        {
            typename C::Guard guard;   // the claim: the completion's vector wants the same block
            cut = dma_active_;
            dma_active_ = false;
        }
        if (cut) {
            (void)recover();
            clock_lost_ = true;
        }
        const bool made = !holds_block() || ceiling_made_at(hz);
        commit(hz);
        return made;
    }
    /// Did fail_over() cut a transaction since the last question?
    static bool clock_lost() {
        const bool lost = clock_lost_;
        clock_lost_ = false;
        return lost;
    }
    static void commit(uint32_t hz) {
        if (!holds_block()) {
            return;
        }
        derive(hz);
    }

    static std::optional<WchSpiV1Clock> clock_for(uint32_t hz) { return wch_spi_v1_rate_for(bus_hz_, hz); }
    /// The rate a request naming `c` runs at, under the ceiling.
    static uint32_t sck_hz(WchSpiV1Clock c) { return wch_spi_v1_sck_hz(bus_hz_, clamp(c)); }
    static uint32_t max_sck_hz() { return ceiling_hz_; }
    static std::optional<WchSpiV1Clock> ceiling_clock() {
        return ceiling_hz_ != 0u ? std::optional{static_cast<WchSpiV1Clock>(floor_code_)} : std::nullopt;
    }
    static uint32_t reference_hz() { return bus_hz_; }
    static uint32_t hclk_hz() { return bus_hz_ << bus_shift_; }
    static bool open_drain() { return open_drain_; }
    static bool high_speed_read() { return high_speed_; }

    /// The slew of SCK and MOSI, where the family's pads have one.
    static void pad_speed(PinSpeed s) {
        speed_ = s;
        drive_pads();
    }
    static PinSpeed pad_speed() { return speed_; }

    /// Configure for a request to come, so that the first one does not pay.
    static void prime(SpiMode m, WchSpiV1Clock c, WchSpiV1DataSize bits = WchSpiV1DataSize::bits8) {
        pay_reset();
        reapply(no_key, ctlr1_of(m, clamp(c), bits));
    }

    static void bit_order(bool lsb_first) {
        reapply(no_key, (ctlr1_ & ~Ctlr1::lsbfirst) | (lsb_first ? Ctlr1::lsbfirst.mask : 0u));
    }
    static bool lsb_first() { return (ctlr1_ & Ctlr1::lsbfirst) != 0u; }

    /**
     * Run one request. {true, status} when it has ended on return - every
     * polled one, and every refusal - {false, ...} when the engines have it:
     * dma_isr() or error_isr() answers true at its end, and status() then says
     * how it went. A request over a block of this host's own is refused in the
     * answer alone, and status() keeps what belongs to the block.
     */
    static SpiStart start(const Request& r) {
        if (busy()) [[unlikely]] {
            return SpiStart{true, spi_rejected};
        }
        const bool ended = C::compact ? start_shared(r) : start_body(r);
        return SpiStart{ended, status()};
    }

    /// Both channels' vector body: true when the transaction ended here.
    [[gnu::always_inline]] static bool dma_isr() {
        if constexpr (has_engines) {
            const uint32_t flags = RxEngine::block_flags();   // one controller, one load
            return tx_event(TxEngine::service(flags)) || rx_event(RxEngine::service(flags));
        } else {
            return false;
        }
    }
    /// The same, one for each channel's vector.
    [[gnu::always_inline]] static bool dma_rx_isr() {
        if constexpr (has_engines) {
            return rx_event(RxEngine::service());
        } else {
            return false;
        }
    }
    [[gnu::always_inline]] static bool dma_tx_isr() {
        if constexpr (has_engines) {
            return tx_event(TxEngine::service());
        } else {
            return false;
        }
    }

    /// The instance's own vector body: a frame lost, or a mode fault, ends the
    /// block on the engines. True when it did. A checksum's flag is cleared and
    /// ends nothing: no request of this host asks for one.
    [[gnu::always_inline]] static bool error_isr() {
        if constexpr (has_engines) {
            const uint32_t st = S::status();
            if (dma_active_) {
                if ((st & (Statr::ovr | Statr::modf)) != 0u) {
                    finish_dma(spi_dma_fault);
                    return true;
                }
                if ((st & Statr::crcerr) != 0u) {
                    S::clear_crc_error();
                }
            } else {
                S::error_interrupt(false);   // nobody's: or it would ring for ever
            }
        }
        return false;
    }

    static uint8_t status() { return status_; }
    /// A block of this host's own is on the engines.
    static bool busy() {
        if constexpr (has_engines) {
            return dma_active_;
        } else {
            return false;
        }
    }

    /// Give up what is on the bus and start clean: the select and the D/C up,
    /// the engines put away, the block reset and configured again. It cuts a
    /// frame in flight. Main context. False when the block's clock gate is
    /// closed: there the reset stays owed.
    static bool recover() {
        dma_active_ = false;
        cs_.set();
        dc_.set();
        if constexpr (has_engines) {
            if (S::bus_clock()) {
                S::engine_requests(false, false);
            }
            (void)TxEngine::abandon();
            RxEngine::stop();
            reset_owed_ = true;
        }
        return reset_block();
    }

    /// Hand the instance back: engines, vector, block, gate, pads. A
    /// transaction still on the engines is dropped with its select released,
    /// and answers nothing.
    static void release() {
        if constexpr (has_engines) {
            if (dma_active_) {
                dma_active_ = false;
                cs_.set();
                dc_.set();
            }
            Line::give(line_held_);
            TxEngine::stop();
            RxEngine::stop();
            reset_owed_ = false;
        }
        (void)S::disable();
        S::bus_clock(false);
        SckPin::release();
        MosiPin::release();
        if constexpr (pins.miso.valid()) {
            MisoPin::release();
        }
    }

    /// The NSS pad, for a program that drives the resource in one of the
    /// hardware select's arrangements. This host's own select is a GPIO the
    /// Request carries: SSOE holds NSS low from the first frame until SPE
    /// falls (measured on the CH32X035F8U6), so it frames no transaction.
    template <WchSpiV1Nss as = WchSpiV1Nss::hardware_output>
    static void claim_nss_pad(bool on) {
        static_assert(as != WchSpiV1Nss::software, "brio SpiHost: a software select has no pad to claim");
        static_assert(pins.nss.valid(), "brio SpiHost: these pins name no NSS pad");
        static_assert(as != WchSpiV1Nss::hardware_output || !pins.nss.valid() || C::pad_drives(pins.nss),
                      "brio SpiHost: SSOE DRIVES the NSS pad, and this package joins it with another");
        if (!on) {
            NssPin::release();
        } else if constexpr (as == WchSpiV1Nss::hardware_output) {
            C::template drive<pins.nss>(speed_);
        } else {
            C::template listen<pins.nss>(true);
        }
    }

private:
    static constexpr bool wide_engines = [] {
        if constexpr (TxEngine::present) {
            return sizeof(typename TxEngine::element) == 2u;
        } else {
            return false;
        }
    }();

    // ---- start() ------------------------------------------------------------

    [[gnu::noinline]] static bool start_shared(const Request& r) { return start_body(r); }

    [[gnu::always_inline]] static bool start_body(const Request& r) {
        if constexpr (!has_engines) {
            if (r.engine == SpiEngine::dma) {
                status_ = spi_rejected;
                return true;
            }
        }
        status_ = spi_ok;
        const uint32_t total = static_cast<uint32_t>(r.cmd_len) + r.len;
        if (total == 0u) {
            return true;
        }
        // A setup the bound wait would not serve refuses the request before
        // anything moves (docs/design/spi-bus.md, the select's setup).
        if (r.cs_setup_us != 0u && !wait_(r.cs_setup_us, false)) [[unlikely]] {
            status_ = spi_rejected;
            return true;
        }
        if constexpr (has_engines) {
            if (r.engine == SpiEngine::dma) {
                return start_engines(r);
            }
        }
        if (!open_window(r)) [[unlikely]] {
            return setup_refused(r);
        }
        uint32_t budget = budget_for(total);
        bool ok = true;
        if (r.cmd_len != 0u) {
            ok = write_phase(r.bits, r.cmd.get(), r.cmd_len, budget);
            r.dc.set();
        }
        if (ok && r.len != 0u) {
            ok = r.rx.get() == nullptr ? write_phase(r.bits, r.tx.get(), r.len, budget)
                                       : duplex_phase(r.bits, r.tx.get(), r.rx.get(), r.len, budget);
        }
        r.cs.set();
        if (!ok) [[unlikely]] {
            stalled();
        }
        return true;
    }

    /// The owed reset, the configuration, D/C, the select's fall and its setup
    /// time.
    [[gnu::always_inline]] static bool open_window(const Request& r) {
        pay_reset();
        apply(r);
        if (r.cmd_len != 0u) {
            r.dc.clear();
        } else {
            r.dc.set();
        }
        r.cs.clear();
        return r.cs_setup_us == 0u || wait_(r.cs_setup_us, true);
    }
    /// The clock moved between the question and the wait: nothing was clocked.
    [[gnu::noinline, gnu::cold]] static bool setup_refused(const Request& r) {
        r.cs.set();
        r.dc.set();
        status_ = spi_rejected;
        return true;
    }
    [[gnu::noinline, gnu::cold]] static void stalled() {
        status_ = spi_stalled;
        (void)reset_block();
    }

    // ---- the engines --------------------------------------------------------

    static void arm_engines() {
        [[maybe_unused]] static constexpr NeedsVector<static_cast<uint32_t>(TxEngine::irq_line)> vector_need_tx{};
        [[maybe_unused]] static constexpr NeedsVector<static_cast<uint32_t>(RxEngine::irq_line)> vector_need_rx{};
        C::template arm_engine<TxEngine>(S::data_address(), 0, C::dma_level_waits, C::dma_irq_error);
        C::template arm_engine<RxEngine>(S::data_address(), 0, C::dma_level_loses, C::dma_irq_end);
    }

    /// Does this run cross a 64 KB boundary, on a controller that cannot?
    [[gnu::always_inline]] static bool crosses_page([[maybe_unused]] const uint8_t* at,
                                                    [[maybe_unused]] uint32_t bytes) {
        if constexpr (RxEngine::bounded_to_64k) {
            const uintptr_t first = reinterpret_cast<uintptr_t>(at);
            return at != nullptr && ((first ^ (first + bytes - 1u)) >> 16) != 0u;
        } else {
            return false;
        }
    }
    /// Every refusal the two engines could make, asked before anything moves.
    [[gnu::always_inline]] static bool engines_carry(bool wide, const uint8_t* out, const uint8_t* in,
                                                     uint16_t count) {
        if (wide) {
            if constexpr (wide_engines) {
                if (!C::beat_aligned(out, 2u) || !C::beat_aligned(in, 2u)) {
                    return false;
                }
            } else {
                return false;
            }
        }
        const uint32_t bytes = wide ? 2u * static_cast<uint32_t>(count) : count;
        return !crosses_page(out, bytes) && !crosses_page(in, bytes);
    }

    [[gnu::noinline]] static bool start_engines(const Request& r) {
        const bool wide = wch_spi_v1_frame_is_halfword(r.bits);
        const bool alone = r.len == 0u;
        const uint8_t* const out = alone ? r.cmd.get() : r.tx.get();
        uint8_t* const in = alone ? nullptr : r.rx.get();
        const uint16_t count = alone ? r.cmd_len : r.len;
        if (!engines_carry(wide, out, in, count)) {
            status_ = spi_rejected;
            return true;
        }
        if (!open_window(r)) [[unlikely]] {
            return setup_refused(r);
        }
        if (r.cmd_len != 0u && !alone) {
            uint32_t budget = budget_for(r.cmd_len);
            const bool ok = write_phase(r.bits, r.cmd.get(), r.cmd_len, budget);
            r.dc.set();
            if (!ok) [[unlikely]] {
                r.cs.set();
                stalled();
                return true;
            }
        }
        cs_ = r.cs;
        dc_ = r.dc;
        S::flush_rx();   // a frame left there would be the block's first, an OVR would end it
        dma_active_ = true;
        if constexpr (wide_engines) {
            if (wide) {
                launch<uint16_t>(out, in, count);
                return false;
            }
        }
        launch<uint8_t>(out, in, count);
        return false;
    }

    /// Both channels programmed, then both requests in one store (the header
    /// above says what each half of that sentence cost).
    template <typename T>
    static void launch(const uint8_t* out, uint8_t* in, uint16_t count) {
        T* const rx = reinterpret_cast<T*>(in);
        const T* const tx = reinterpret_cast<const T*>(out);
        (void)(rx != nullptr ? RxEngine::start(std::span<T>(rx, count))
                             : RxEngine::start_discard(reinterpret_cast<T*>(&rx_sink_), count));
        (void)(tx != nullptr ? TxEngine::start(std::span<const T>(tx, count))
                             : TxEngine::start_fixed(reinterpret_cast<const T*>(&tx_ones_), count));
        S::engine_requests(true, true);
    }

    [[gnu::always_inline]] static bool tx_event(uint8_t up) {
        if ((up & TxEngine::flag_error) != 0u && dma_active_) {
            finish_dma(spi_dma_fault);
            return true;
        }
        return false;
    }
    [[gnu::always_inline]] static bool rx_event(uint8_t up) {
        if (up != 0u && dma_active_) {
            finish_dma((up & RxEngine::flag_error) != 0u ? spi_dma_fault : spi_ok);
            return true;
        }
        return false;
    }

    /// The end of a block, in a vector: the requests down, the channels put
    /// away, the D/C and the select up. Of a failure, the reset is owed.
    static void finish_dma(uint8_t st) {
        S::engine_requests(false, false);
        status_ = st;
        if (st != spi_ok) {
            (void)TxEngine::abandon();
            RxEngine::stop();
            reset_owed_ = true;
        } else {
            (void)TxEngine::complete();
            RxEngine::complete();
        }
        dma_active_ = false;
        dc_.set();
        cs_.set();
    }

    // ---- the polled loops ---------------------------------------------------

    /// Polls for `frames` at the rate in force: twice their time on the wire
    /// and more, a poll being C::poll_turn_cycles at the least.
    [[gnu::always_inline]] static uint32_t budget_for(uint32_t frames) { return (frames << budget_shift_) + 256u; }
    static void take_budget() {
        const uint32_t shift = Ctlr1::br.in(ctlr1_) + ((ctlr1_ & Ctlr1::dff) != 0u ? 5u : 4u) + bus_shift_;
        budget_shift_ = static_cast<uint8_t>(shift < 15u ? shift : 15u);
    }

    [[gnu::noinline, gnu::aligned(4)]] static bool write_phase(WchSpiV1DataSize bits, const uint8_t* out,
                                                               uint16_t count, uint32_t& budget) {
        const bool wide = wch_spi_v1_frame_is_halfword(bits);
        if constexpr (!C::compact) {
            if (out == nullptr) {
                return wide ? write_at<uint16_t, true>(out, count, budget) : write_at<uint8_t, true>(out, count, budget);
            }
        }
        return wide ? write_at<uint16_t, false>(out, count, budget) : write_at<uint8_t, false>(out, count, budget);
    }
    [[gnu::noinline, gnu::aligned(4)]] static bool duplex_phase(WchSpiV1DataSize bits, const uint8_t* out, uint8_t* in,
                                                                uint16_t count, uint32_t& budget) {
        const bool wide = wch_spi_v1_frame_is_halfword(bits);
        if constexpr (!C::compact) {
            if (out == nullptr) {
                return wide ? duplex_at<uint16_t, true>(out, in, count, budget)
                            : duplex_at<uint8_t, true>(out, in, count, budget);
            }
        }
        return wide ? duplex_at<uint16_t, false>(out, in, count, budget)
                    : duplex_at<uint8_t, false>(out, in, count, budget);
    }
    template <typename T, bool ones>
    [[gnu::always_inline]] static bool write_at(const uint8_t* p, uint16_t count, uint32_t& budget) {
        return Hot<Placement>::run([p, count, &budget] { return write_loop<T, ones>(p, count, budget); });
    }
    template <typename T, bool ones>
    [[gnu::always_inline]] static bool duplex_at(const uint8_t* p, uint8_t* in, uint16_t count, uint32_t& budget) {
        return Hot<Placement>::run([p, in, count, &budget] { return duplex_loop<T, ones>(p, in, count, budget); });
    }

    /// Where the frames of a phase come from: a constant for a source known to
    /// be none (`ones`), else a pointer - on a compact build the cell of ones,
    /// not moving, for none.
    template <typename T, bool ones>
    struct Source {
        const uint8_t* p;
        uint32_t step;

        [[gnu::always_inline]] explicit Source(const uint8_t* from) : p(from), step(sizeof(T)) {
            if constexpr (C::compact) {
                if (from == nullptr) {
                    p = flash_ones_;
                    step = 0u;
                }
            }
        }
        [[gnu::always_inline]] uint32_t frame() const {
            if constexpr (ones) {
                return sizeof(T) == 2u ? 0xFFFFu : 0xFFu;
            } else if constexpr (sizeof(T) == 2u) {
                return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8);
            } else {
                return p[0];
            }
        }
        [[gnu::always_inline]] void next() { p += C::compact ? step : static_cast<uint32_t>(sizeof(T)); }
    };
    template <typename T>
    [[gnu::always_inline]] static void store(uint8_t* p, uint32_t v) {
        p[0] = static_cast<uint8_t>(v);
        if constexpr (sizeof(T) == 2u) {
            p[1] = static_cast<uint8_t>(v >> 8);
        }
    }
    template <uint32_t flag, bool up>
    [[gnu::always_inline]] static bool wait_flag(WchSpiV1Regs::Block<typename C::Word>& regs, uint32_t& spins) {
        while (((regs.STATR & flag) != 0u) != up) {
            if (--spins == 0u) {
                return false;
            }
        }
        return true;
    }

    /// Frames out, nothing kept. The tail waits until the wire has ended and
    /// the last frame has landed, and empties the receive buffer and its OVR,
    /// in flush_rx()'s order: the wait's own last load is the first STATR.
    template <typename T, bool ones>
    [[gnu::always_inline]] static bool write_loop(const uint8_t* out, uint16_t count, uint32_t& budget) {
        auto& regs = S::regs();
        Source<T, ones> from(out);
        uint32_t spins = budget;
        budget = 0;
        if constexpr (!C::compact && !ones) {
            // Counted by the pointer, which is one instruction a frame less.
            const uint8_t* const end = out + static_cast<uint32_t>(count) * sizeof(T);
            do {
                if (!wait_flag<Statr::txe.mask, true>(regs, spins)) {
                    return false;
                }
                regs.DATAR = from.frame();
                from.next();
            } while (from.p != end);
        } else {
            uint32_t left = count;
            do {
                if (!wait_flag<Statr::txe.mask, true>(regs, spins)) {
                    return false;
                }
                regs.DATAR = from.frame();
                from.next();
            } while (--left != 0u);
        }
        if (!wait_flag<Statr::txe.mask, true>(regs, spins) || !wait_flag<Statr::bsy.mask, false>(regs, spins)) {
            return false;
        }
        if constexpr (C::busy_ends_early) {
            // Its own mark: OVR behind a frame left unread, RXNE for a lone
            // one. Of three frames and more OVR is an earlier one's, and what
            // holds is the time: this load and its branch are more than the
            // interval the frame was measured to land in, at /64 and /256. A
            // frame that lands later still is duplex_loop()'s to drop.
            const bool landed = count > 1u ? wait_flag<Statr::ovr.mask, true>(regs, spins)
                                           : wait_flag<Statr::rxne.mask, true>(regs, spins);
            if (!landed) {
                return false;
            }
        }
        [[maybe_unused]] const uint32_t last = regs.DATAR;
        [[maybe_unused]] const uint32_t after = regs.STATR;
        budget = spins;
        return true;
    }

    /// Frames both ways, one in flight. The next is loaded before the poll, so
    /// that what stands between RXNE and the next frame's clock is a load and
    /// a store of DATAR.
    template <typename T, bool ones>
    [[gnu::always_inline]] static bool duplex_loop(const uint8_t* out, uint8_t* in, uint16_t count, uint32_t& budget) {
        auto& regs = S::regs();
        Source<T, ones> from(out);
        uint32_t spins = budget;
        budget = 0;
        // A frame in DATAR now is none of this phase's, and would be taken for
        // its first: a write whose tail looked too early leaves one.
        S::flush_rx();
        regs.DATAR = from.frame();
        if (uint32_t left = count - 1u; left != 0u) {
            do {
                from.next();
                const uint32_t next = from.frame();
                __asm__ volatile("" : : "r"(next));
                if (!wait_flag<Statr::rxne.mask, true>(regs, spins)) {
                    return false;
                }
                const uint32_t got = regs.DATAR;
                regs.DATAR = next;
                store<T>(in, got);
                in += sizeof(T);
            } while (--left != 0u);
        }
        if (!wait_flag<Statr::rxne.mask, true>(regs, spins)) {
            return false;
        }
        store<T>(in, regs.DATAR);
        budget = spins;
        return true;
    }

    // ---- the block's state --------------------------------------------------

    /// The one reset: the block back to its reset state and this host's
    /// configuration over it, which leaves CTLR2 with ODEN alone. Main context.
    /// A CLOSED GATE IS LEFT ALONE: with the pulse and its writes run on one, a
    /// request after the gate was opened stalled once more; with neither, the
    /// block kept its registers and the same request ran (measured on the
    /// CH32V203C8T6).
    [[gnu::noinline]] static bool reset_block() {
        if (!S::bus_clock()) {
            return false;
        }
        reset_owed_ = false;
        S::reset();
        const bool routed = S::remap(pins.remap);   // the field is the instance's: another type may have moved it
        if constexpr (C::has_open_drain) {
            S::open_drain(open_drain_);
        }
        write_block();
        S::flush_rx();
        return routed;
    }
    [[gnu::always_inline]] static void pay_reset() {
        if constexpr (has_engines) {
            if (reset_owed_) [[unlikely]] {
                (void)reset_block();
            }
        }
    }

    /// Is this host on the block: its gate open and its role in the register -
    /// or a fault's reset owed, for a mode fault has taken the role away.
    static bool holds_block() {
        return S::bus_clock() && ((has_engines && reset_owed_) || S::role() == SpiRole::host);
    }
    static bool ceiling_made_at(uint32_t hz) {
        return ceiling_hz_ == 0u || wch_spi_v1_rate_for(C::template bus_hz_at<n>(hz), ceiling_hz_).has_value();
    }
    /// The bus clock and what is worked out from it. Under a ceiling the clock
    /// cannot make, the slowest code stands.
    static void derive(uint32_t hz) {
        const uint32_t bus = C::template bus_hz_at<n>(hz);
        bus_hz_ = bus;
        floor_code_ = ceiling_hz_ == 0u ? uint8_t{0}
                                        : static_cast<uint8_t>(wch_spi_v1_rate_for(bus, ceiling_hz_).value_or(
                                              WchSpiV1Clock::div256));
        uint8_t shift = 0;
        while (shift < 4u && (bus << shift) < hz) {
            ++shift;
        }
        bus_shift_ = shift;
        request_key_ = no_key;   // the same request may clamp to another rate
        take_budget();
    }
    [[gnu::always_inline]] static WchSpiV1Clock clamp(WchSpiV1Clock c) {
        return static_cast<uint8_t>(c) < floor_code_ ? static_cast<WchSpiV1Clock>(floor_code_) : c;
    }
    static void drive_pads() {
        C::template drive<pins.sck>(speed_);
        C::template drive<pins.mosi>(speed_);
    }

    /// The word of the Request that holds the rate, the mode and the frame
    /// size, the setup time shifted out of it.
    [[gnu::always_inline]] static uint32_t request_key(const Request& r) {
        uint32_t w;
        __builtin_memcpy(&w, __builtin_assume_aligned(&r.cs_setup_us, 4), sizeof w);
        return w >> 8;
    }
    static constexpr uint32_t no_key = 0xFFFF'FFFFu;

    /// CTLR1 of a request, SPE clear: this host's own bits and the bit order in
    /// force.
    [[gnu::always_inline]] static uint32_t ctlr1_of(SpiMode m, WchSpiV1Clock c, WchSpiV1DataSize bits) {
        return Ctlr1::mstr | Ctlr1::ssm | Ctlr1::ssi | (ctlr1_ & Ctlr1::lsbfirst) | static_cast<uint32_t>(m) |
               Ctlr1::br.of(static_cast<uint32_t>(c)) | Ctlr1::dff.of(static_cast<uint32_t>(bits));
    }
    [[gnu::always_inline]] static void apply(const Request& r) {
        const uint32_t key = request_key(r);
        if (key != request_key_) {
            reapply(key, ctlr1_of(r.mode, clamp(r.clock), r.bits));
        }
    }
    [[gnu::noinline]] static void reapply(uint32_t key, uint32_t want) {
        request_key_ = key;
        if (want != ctlr1_) {
            ctlr1_ = want;
            (void)S::disable();
            write_block();
        }
    }
    /// ctlr1_ on the block, SPE clear until its last store.
    static void write_block() {
        const bool late = high_speed_ && (ctlr1_ & Ctlr1::br) == 0u;
        if (S::high_speed_read() && !late) {
            S::high_speed_read_raw(false);   // before another code is written
        }
        S::regs().CTLR1 = ctlr1_;
        if (late && !S::high_speed_read()) {
            S::high_speed_read_raw(true);
        }
        S::regs().CTLR1 = ctlr1_ | Ctlr1::spe;
        take_budget();
    }

    static inline PinRef cs_{};
    static inline PinRef dc_{};
    static inline volatile uint8_t status_ = spi_ok;
    static inline volatile bool dma_active_ = false;
    static inline volatile bool reset_owed_ = false;
    static inline bool line_held_ = false;
    static inline bool clock_lost_ = false;
    static inline bool high_speed_ = false;
    static inline bool open_drain_ = false;
    static inline uint8_t floor_code_ = 0;
    static inline uint8_t bus_shift_ = 0;
    static inline uint8_t budget_shift_ = 0;
    static inline PinSpeed speed_ = C::default_speed;
    static inline uint32_t ctlr1_ = 0;
    static inline uint32_t request_key_ = no_key;
    static inline uint32_t bus_hz_ = 0;
    static inline uint32_t ceiling_hz_ = 0;
    static inline DelayBound wait_ = &delay_unbound;
    static inline uint16_t rx_sink_ = 0;
    static inline uint16_t tx_ones_ = 0xFFFFu;
    static constexpr uint8_t flash_ones_[2] = {0xFFu, 0xFFu};
};

/**
 * WchSpiV1Client<C, n, pins>: the other end of the wire, a program's
 * SpiClient.
 *
 * SCK, MOSI and NSS are inputs, the host sets the pace, and what this side
 * decides is what stands in DATAR when the next clock comes. ONE FRAME AHEAD:
 * the buffer moves into the shifter at a frame's first sampling edge and TXE
 * rises then (20.2.3), so answer k + 1 is written during frame k, and the
 * first before the host selects.
 *
 * WHICH CLIENT ANSWERS. The manuals want CPOL = 1 of a client that sends. On
 * the CH32V006K8U6 that is so: in modes 0 and 1 a window whose first answer
 * bit is 1, opened with MOSI low, came one bit off at both ends. On the
 * CH32X035F8U6 the four modes answer exact, and what does not work is LSb
 * first, where MISO never moves. The CH32V203 and the CH32V303 were exact in
 * both orders and all modes. So the table says (C::client_answers) and a
 * configuration that would answer wrong is refused; a listener, MISO undriven,
 * is served in all of them.
 */
template <WchSpiV1Chip C, uint8_t n, typename C::SpiPins pins>
class WchSpiV1Client {
    using S = WchSpiV1<C, n>;
    using Ctlr1 = WchSpiV1Regs::Ctlr1;
    using Statr = WchSpiV1Regs::Statr;
    using PinSpeed = typename C::PinSpeed;
    using Line = StLine<typename C::Chip, S::irq>;

    static_assert(C::template pins_valid<n>(pins),
                  "brio SpiClient: these SPI pads are not a link on this part - SCK is required, no two signals may "
                  "name the same pad, the remap code must be a column the instance has, and every named pad must be "
                  "one the package bonds");
    static_assert(pins.mosi.valid(), "brio SpiClient: a client listens on MOSI");
    static_assert(!pins.miso.valid() || C::pad_drives(pins.miso),
                  "brio SpiClient: a client DRIVES MISO, and this package joins that pad with another - the "
                  "datasheet forbids it as an output");

    using SckPin = typename C::template Pad<pins.sck>;
    using MosiPin = typename C::template Pad<pins.mosi>;
    using MisoPin = typename C::template Pad<pins.miso.valid() ? pins.miso : pins.sck>;
    using NssPin = typename C::template Pad<pins.nss.valid() ? pins.nss : pins.sck>;

public:
    WchSpiV1Client() = delete;

    using Resource = S;
    static constexpr uint8_t number = n;
    static constexpr typename C::SpiPins pin_pads = pins;
    static constexpr bool has_nss_pad = pins.nss.valid();
    /// How many answers may be written before their frame: the one buffer.
    static constexpr uint8_t frames_ahead = 1;

    struct Config {
        SpiMode mode = SpiMode::mode0;
        WchSpiV1DataSize bits = WchSpiV1DataSize::bits8;
        bool lsb_first = false;
        /// hardware_input: the NSS pad is the select. software: select()
        /// drives SSI, and the pad is the program's, never touched here.
        WchSpiV1Nss nss = WchSpiV1Nss::hardware_input;
        WchSpiV1Direction direction = WchSpiV1Direction::full_duplex;
        bool crc = false;
        uint16_t crc_polynomial = 0x0007u;
        bool drive_output = true;   ///< false: MISO is left to others, a listener
    };

    /// Is this client served by this die (the class comment)?
    static constexpr bool config_served(const Config& c) {
        const bool answers =
            c.drive_output && pins.miso.valid() &&
            (c.direction == WchSpiV1Direction::full_duplex || c.direction == WchSpiV1Direction::half_duplex_out);
        return !answers || C::client_answers(c.mode, c.lsb_first);
    }

    /// Bring the instance up as a client, SPE clear: enable() opens it. The
    /// instance's line is enabled for isr() and no source of it is; false, with
    /// no pad touched, for a configuration the die does not serve.
    template <typename Clock>
    static bool init(Clock clock, const Config& cfg = {}) {
        (void)clock;
        Line::give(line_held_);
        const WchSpiV1Config c = config_of(cfg);
        if (!config_served(cfg) || !S::config_valid(c)) {
            return false;
        }
        bits_ = cfg.bits;
        S::bus_clock(true);
        S::reset();
        if (!S::remap(pins.remap)) {
            return false;
        }
        (void)S::configure(c);
        C::template listen<pins.sck>(false);
        C::template listen<pins.mosi>(false);
        if constexpr (has_nss_pad) {
            nss_frames_ = cfg.nss == WchSpiV1Nss::hardware_input;
            if (nss_frames_) {
                C::template listen<pins.nss>(true);   // unselected while no host drives it
            }
        }
        drive_output(cfg.drive_output);
        S::flush_rx();
        [[maybe_unused]] static constexpr NeedsVector<static_cast<uint32_t>(S::irq)> vector_need{};
        Line::take(line_held_);
        return true;
    }
    /// The same, for a configuration that is a constant: refused where it is
    /// written.
    template <Config cfg, typename Clock>
    static bool init(Clock clock) {
        static_assert(config_served(cfg),
                      "brio SpiClient: this die does not answer in that mode and bit order (the family's spi.hpp, "
                      "client_answers) - a listener (drive_output = false) is served in every one");
        static_assert(S::config_valid(config_of(cfg)), "brio SpiClient: not a configuration of this block");
        return init(clock, cfg);
    }

    /// Give MISO to the block, or let it go: a bus with several clients has
    /// one that answers.
    static void drive_output(bool on) {
        if constexpr (pins.miso.valid()) {
            driven_ = on;
            if (on) {
                C::template drive<pins.miso>(speed_);
            } else {
                MisoPin::release();
            }
        } else {
            (void)on;
        }
    }
    static bool output_driven() { return driven_; }
    static void pad_speed(PinSpeed s) {
        speed_ = s;
        if (driven_) {
            drive_output(true);
        }
    }
    static PinSpeed pad_speed() { return speed_; }

    // ---- one frame at a time ------------------------------------------------

    static void enable(uint16_t first) {
        S::enable();
        write(first);
    }
    static void enable() { S::enable(); }
    static bool disable() { return S::disable(); }
    static void write(uint16_t v) { S::data(v); }
    static bool writable() { return S::txe(); }
    static std::optional<uint16_t> poll() {
        if (!S::rxne()) {
            return {};
        }
        return S::data(bits_);
    }
    /// The NSS pad reads low now; false without one.
    static bool selected() {
        if constexpr (has_nss_pad) {
            return !NssPin::read();
        } else {
            return false;
        }
    }
    /// The select of a client under WchSpiV1Nss::software, which is GIVEN out
    /// of init(): SSI is low there, and the client hears every clock from
    /// enable() on. On a bus it shares, select(false) comes before enable().
    static void select(bool on) { S::software_select(on); }

    static bool overrun() { return S::overrun(); }
    static void clear_overrun() { S::clear_overrun(); }
    static bool crc_error() { return S::crc_error(); }
    static void clear_crc_error() { S::clear_crc_error(); }
    static uint32_t status() { return S::status(); }
    static WchSpiV1DataSize bits() { return bits_; }

    // ---- one transaction at a time ------------------------------------------
    //
    // A client's unit is the RUN: the frames of one transaction, polled in one
    // call under the caller's budget of polls. Each run writes its first answer
    // and then raises SPE (nothing when it stands), waits for the select pad to
    // fall, and ends `closed` when the pad rises first; with no NSS pad, or
    // under the software select, it ends on its count or its budget. A window
    // that opened and closed while an interrupt held the core is known to
    // exchange() and receive() by the frame it left; answer(), which reads
    // none, does not see it. Always inline: the caller chooses where the
    // loops live, and from a flash behind wait states that is what bounds them.

    enum class RunEnd : uint8_t {
        complete,   ///< every frame of the run moved
        closed,     ///< the host raised the select first
        stalled,    ///< the budget ran out first
    };
    /// `count`: the answers written by answer(), the frames received by the
    /// other two.
    struct Run {
        uint16_t count;
        RunEnd end;
    };

    /// Answer with `out` and read nothing. Call it with the select high. It
    /// ends when the host raises the select; past the last answer the host
    /// reads what the shifter is left with. The receive buffer overruns, and
    /// the tail clears it.
    template <typename T>
    [[gnu::always_inline]] static Run answer(std::span<const T> out, uint32_t spins) {
        run_checks<T, true>();
        spins = spi_run_budget(spins);
        auto& regs = S::regs();
        const T* const first = out.data();
        const T* const end = first + out.size();
        const T* p = first;
        RunEnd how = RunEnd::closed;
        if (p != end) {
            regs.DATAR = *p++;
        }
        raise_spe();
        if (!await_select(spins)) {
            how = RunEnd::stalled;
            goto tail;
        }
        if (p != end) {
            do {
                const T next = *p;
                __asm__ volatile("" : : "r"(static_cast<uint32_t>(next)));   // loaded before the poll
                if (!await<Statr::txe.mask>(spins, how)) {
                    goto tail;
                }
                regs.DATAR = next;
            } while (++p != end);
        }
        if (window_on_pad()) {
            while (!pad_closed()) {
                if (--spins == 0u) {
                    how = RunEnd::stalled;
                    break;
                }
            }
        } else {
            how = RunEnd::complete;
        }
    tail:
        S::flush_rx();
        return {static_cast<uint16_t>(p - first), how};
    }

    /**
     * Answer with `out` and keep what comes in `in`, the shorter of the two
     * long. THE READS FALL IN THE MIDDLE OF A FRAME: at the TXE of frame k
     * answer k + 1 is written and then frame k - 1 is read, which has been
     * there since before frame k began. A DATAR read in the last bit of a
     * frame, as the next answer moved into the shifter, lost that answer on
     * the CH32V006K8U6.
     */
    template <typename T>
    [[gnu::always_inline]] static Run exchange(std::span<const T> out, std::span<T> in, uint32_t spins) {
        run_checks<T, true>();
        spins = spi_run_budget(spins);
        const uint32_t len = out.size() < in.size() ? out.size() : in.size();
        if (len == 0u) {
            return {0, RunEnd::complete};
        }
        auto& regs = S::regs();
        S::flush_rx();
        const T* p = out.data();
        const T* const p_end = p + len;
        T* const first = in.data();
        T* const q_end = first + len;
        T* q = first;
        RunEnd how = RunEnd::complete;
        regs.DATAR = *p++;
        raise_spe();
        if (!await_window(spins)) {
            return {0, RunEnd::stalled};
        }
        if (p != p_end) {
            const T second = *p;
            if (!await<Statr::txe.mask>(spins, how)) {
                goto drain;
            }
            regs.DATAR = second;
            while (++p != p_end) {
                const T next = *p;
                __asm__ volatile("" : : "r"(static_cast<uint32_t>(next)));
                if (!await<Statr::txe.mask>(spins, how)) {
                    goto drain;
                }
                regs.DATAR = next;
                if (!await<Statr::rxne.mask>(spins, how)) {
                    goto drain;
                }
                *q++ = static_cast<T>(regs.DATAR);
            }
            if (!await<Statr::txe.mask>(spins, how) || !await<Statr::rxne.mask>(spins, how)) {
                goto drain;
            }
            *q++ = static_cast<T>(regs.DATAR);
        }
        if (!await<Statr::rxne.mask>(spins, how)) {
            goto drain;
        }
        *q++ = static_cast<T>(regs.DATAR);
        return {static_cast<uint16_t>(q - first), RunEnd::complete};
    drain:
        if (q != q_end && (regs.STATR & Statr::rxne) != 0u) {
            *q++ = static_cast<T>(regs.DATAR);
        }
        return ended(q, first, q_end, how);
    }

    /// Keep what comes in `in` and answer nothing: MISO carries what the
    /// shifter holds, if it is driven. A frame already in the buffer is the
    /// run's first, so it may be called with the window open.
    template <typename T>
    [[gnu::always_inline]] static Run receive(std::span<T> in, uint32_t spins) {
        run_checks<T, false>();
        spins = spi_run_budget(spins);
        auto& regs = S::regs();
        T* const first = in.data();
        T* const q_end = first + in.size();
        T* q = first;
        RunEnd how = RunEnd::complete;
        raise_spe();
        if (!await_window(spins)) {
            return {0, RunEnd::stalled};
        }
        while (q != q_end) {
            if (!await<Statr::rxne.mask>(spins, how)) {
                if ((regs.STATR & Statr::rxne) != 0u) {   // it landed with the close
                    *q++ = static_cast<T>(regs.DATAR);
                }
                break;
            }
            *q++ = static_cast<T>(regs.DATAR);
        }
        return ended(q, first, q_end, how);
    }

    // ---- interrupts ---------------------------------------------------------

    [[gnu::always_inline]] static uint32_t isr() { return S::isr(); }
    static void rxne_interrupt(bool on) { S::rxne_interrupt(on); }
    static void txe_interrupt(bool on) { S::txe_interrupt(on); }
    static void error_interrupt(bool on) { S::error_interrupt(on); }

    /// Hand the instance back. The reset pulse takes with it a request the DMA
    /// controller would otherwise hold for the instance's next user.
    static void release() {
        Line::give(line_held_);
        (void)S::disable();
        S::reset();
        S::bus_clock(false);
        SckPin::release();
        MosiPin::release();
        drive_output(false);
        if constexpr (has_nss_pad) {
            if (nss_frames_) {   // init() took it
                NssPin::release();
                nss_frames_ = false;
            }
        }
    }

private:
    static constexpr WchSpiV1Config config_of(const Config& c) {
        return {.role = SpiRole::client,
                .mode = c.mode,
                .bits = c.bits,
                .lsb_first = c.lsb_first,
                .nss = c.nss,
                .direction = c.direction,
                .crc = c.crc,
                .crc_polynomial = c.crc_polynomial};
    }

    template <typename T, bool answers>
    static consteval void run_checks() {
        static_assert(std::is_same_v<T, uint8_t> || std::is_same_v<T, uint16_t>,
                      "brio SpiClient: a frame of this block is eight bits or sixteen (DFF) - a run is over uint8_t "
                      "or uint16_t");
        static_assert(!answers || pins.miso.valid(),
                      "brio SpiClient: an answering run needs a MISO pad to answer on");
    }

    [[gnu::always_inline]] static void raise_spe() { S::regs().CTLR1 = S::regs().CTLR1 | Ctlr1::spe; }

    /// A run whose every frame came is complete, whatever ended its wait: the
    /// select can rise between the look at the flag and the look at the pad,
    /// the last frame already in.
    template <typename T>
    [[gnu::always_inline]] static Run ended(const T* q, const T* first, const T* end, RunEnd how) {
        return {static_cast<uint16_t>(q - first), q == end ? RunEnd::complete : how};
    }

    /// Whether the select pad frames the transactions: init()'s word.
    [[gnu::always_inline]] static bool window_on_pad() {
        if constexpr (has_nss_pad) {
            return nss_frames_;
        } else {
            return false;
        }
    }
    /// The select pad; low for ever where none frames the transactions, which
    /// is asked only of a pad that reads high: an open window costs the pad's
    /// load alone.
    [[gnu::always_inline]] static bool pad_low() {
        if constexpr (has_nss_pad) {
            return !NssPin::read() || !nss_frames_;
        } else {
            return true;
        }
    }
    /// The host has let the select go. Where the select rings
    /// (C::select_rings) one high read is not that: on a bus between two
    /// boards the wire carried the other three's transients, and runs on the
    /// CH32V203C8T6 that took one high read for the close ended after 3 to 17
    /// frames of 32, while the block's own NSS input saw none.
    [[gnu::always_inline]] static bool pad_closed() {
        for (uint8_t k = 0; k < (C::select_rings ? 8u : 1u); ++k) {
            if (pad_low()) {
                return false;
            }
        }
        return true;
    }
    [[gnu::always_inline]] static bool await_select(uint32_t& spins) {
        while (!pad_low()) {
            if (--spins == 0u) {
                return false;
            }
        }
        return true;
    }
    /// The same for a run that reads, over a receive buffer that holds nothing
    /// but the run's: a frame in it is a window too, one that may have closed.
    [[gnu::always_inline]] static bool await_window(uint32_t& spins) {
        while ((S::regs().STATR & Statr::rxne) == 0u && !pad_low()) {
            if (--spins == 0u) {
                return false;
            }
        }
        return true;
    }
    /// Poll STATR for `flag`, four looks at it for one at the pad: true when it
    /// is up, false with `how` when the select rose or the budget ran out.
    /// Where the select rings, two looks at the pad in a row are the close.
    template <uint32_t flag>
    [[gnu::always_inline]] static bool await(uint32_t& spins, RunEnd& how) {
        auto& regs = S::regs();
        [[maybe_unused]] bool high_once = false;
        for (;;) {
            if ((regs.STATR & flag) != 0u) { return true; }
            if ((regs.STATR & flag) != 0u) { return true; }
            if ((regs.STATR & flag) != 0u) { return true; }
            if ((regs.STATR & flag) != 0u) { return true; }
            if constexpr (has_nss_pad) {
                if (pad_low()) {
                    high_once = false;
                } else if (C::select_rings && !high_once) {
                    high_once = true;
                } else {
                    how = RunEnd::closed;
                    return false;
                }
            }
            if (--spins == 0u) {
                how = RunEnd::stalled;
                return false;
            }
        }
    }

    static inline WchSpiV1DataSize bits_ = WchSpiV1DataSize::bits8;
    static inline PinSpeed speed_ = C::default_speed;
    static inline bool driven_ = false;
    static inline bool line_held_ = false;
    static inline bool nss_frames_ = false;   ///< init() took the NSS pad, and its low level is the window
};

// ---- the audio face ---------------------------------------------------------

/// I2SCFG.
enum class WchI2sV1Mode : uint8_t {
    client_transmit = 0,
    client_receive = 1,
    host_transmit = 2,
    host_receive = 3,
};
constexpr bool wch_i2s_v1_mode_is_host(WchI2sV1Mode m) {
    return m == WchI2sV1Mode::host_transmit || m == WchI2sV1Mode::host_receive;
}
constexpr bool wch_i2s_v1_mode_is_transmit(WchI2sV1Mode m) {
    return m == WchI2sV1Mode::host_transmit || m == WchI2sV1Mode::client_transmit;
}

/// I2SSTD.
enum class WchI2sV1Standard : uint8_t {
    philips = 0,
    msb_justified = 1,
    lsb_justified = 2,
    pcm = 3,
};
/// DATLEN, and CHLEN under it.
enum class WchI2sV1DataLength : uint8_t { bits16 = 0, bits24 = 1, bits32 = 2 };
enum class WchI2sV1ChannelLength : uint8_t { bits16 = 0, bits32 = 1 };

struct WchI2sV1Config {
    WchI2sV1Mode mode = WchI2sV1Mode::host_transmit;
    WchI2sV1Standard standard = WchI2sV1Standard::philips;
    bool pcm_long_frame = false;   ///< PCMSYNC: WS high for 13 bits and not for one
    WchI2sV1DataLength data = WchI2sV1DataLength::bits16;
    WchI2sV1ChannelLength channel = WchI2sV1ChannelLength::bits16;
    bool clock_idle_high = false;
    bool master_clock_out = false;
    uint8_t div = 2;
    bool odd = false;
    bool dma_transmit = false;
    bool dma_receive = false;
};

constexpr bool wch_i2s_v1_channel_is_32(const WchI2sV1Config& c) {
    return c.data != WchI2sV1DataLength::bits16 || c.channel == WchI2sV1ChannelLength::bits32;
}
/// DATAR accesses a channel takes: two for a datum over 16 bits, the high half
/// first (20.3.2).
constexpr uint8_t wch_i2s_v1_accesses_per_channel(const WchI2sV1Config& c) {
    return c.data == WchI2sV1DataLength::bits16 ? 1u : 2u;
}
/// I2S clocks a frame costs at a divider of one (20.3.3).
constexpr uint32_t wch_i2s_v1_frame_factor(bool channel_32, bool master_clock_out) {
    if (master_clock_out) {
        return 256u;
    }
    return channel_32 ? 64u : 32u;
}
/// Frames a second; 0 for a divider the block has not.
constexpr uint32_t wch_i2s_v1_fs_hz(uint32_t i2s_clk_hz, uint8_t div, bool odd, bool channel_32,
                                    bool master_clock_out) {
    if (div < 2u) {
        return 0u;
    }
    const uint32_t whole = 2u * static_cast<uint32_t>(div) + (odd ? 1u : 0u);
    return i2s_clk_hz / (wch_i2s_v1_frame_factor(channel_32, master_clock_out) * whole);
}
constexpr uint32_t wch_i2s_v1_fs_hz(uint32_t i2s_clk_hz, const WchI2sV1Config& c) {
    return wch_i2s_v1_fs_hz(i2s_clk_hz, c.div, c.odd, wch_i2s_v1_channel_is_32(c), c.master_clock_out);
}
constexpr uint32_t wch_i2s_v1_bit_clock_hz(uint32_t i2s_clk_hz, const WchI2sV1Config& c) {
    return wch_i2s_v1_fs_hz(i2s_clk_hz, c) * (wch_i2s_v1_channel_is_32(c) ? 64u : 32u);
}

struct WchI2sV1Prescaler {
    uint8_t div = 0;
    bool odd = false;
};
/// The divider nearest to a frame rate, or nothing outside 4 to 511.
constexpr std::optional<WchI2sV1Prescaler> wch_i2s_v1_prescaler_for(uint32_t i2s_clk_hz, uint32_t fs_hz,
                                                                    bool channel_32, bool master_clock_out) {
    const uint32_t unit = wch_i2s_v1_frame_factor(channel_32, master_clock_out) * fs_hz;
    if (i2s_clk_hz == 0u || unit == 0u) {
        return {};
    }
    const uint32_t whole = (i2s_clk_hz + unit / 2u) / unit;
    if (whole < 4u || whole > 511u) {
        return {};
    }
    return WchI2sV1Prescaler{static_cast<uint8_t>(whole / 2u), (whole & 1u) != 0u};
}

/// Is this a configuration the audio face has? A datum over 16 bits has a
/// channel of 32 whatever CHLEN says (20.4.8), so one asked for in 16 is
/// refused; the master clock is a host's; a host's divider is 2 or more.
constexpr bool wch_i2s_v1_config_valid(const WchI2sV1Config& c) {
    if (static_cast<uint8_t>(c.mode) > 3u || static_cast<uint8_t>(c.standard) > 3u ||
        static_cast<uint8_t>(c.data) > 2u || static_cast<uint8_t>(c.channel) > 1u) {
        return false;
    }
    if (wch_i2s_v1_mode_is_host(c.mode) ? c.div < 2u : c.master_clock_out) {
        return false;
    }
    if (c.pcm_long_frame && c.standard != WchI2sV1Standard::pcm) {
        return false;
    }
    return c.data == WchI2sV1DataLength::bits16 || c.channel == WchI2sV1ChannelLength::bits32;
}

constexpr uint32_t wch_i2s_v1_i2scfgr_of(const WchI2sV1Config& c) {
    using I2scfgr = WchSpiV1Regs::I2scfgr;
    uint32_t v = I2scfgr::i2smod | I2scfgr::i2scfg.of(static_cast<uint32_t>(c.mode)) |
                 I2scfgr::i2sstd.of(static_cast<uint32_t>(c.standard)) |
                 I2scfgr::datlen.of(static_cast<uint32_t>(c.data));
    if (c.pcm_long_frame) { v |= I2scfgr::pcmsync; }
    if (c.channel == WchI2sV1ChannelLength::bits32) { v |= I2scfgr::chlen; }
    if (c.clock_idle_high) { v |= I2scfgr::ckpol; }
    return v;
}
constexpr uint32_t wch_i2s_v1_i2spr_of(const WchI2sV1Config& c) {
    using I2spr = WchSpiV1Regs::I2spr;
    uint32_t v = c.div;
    if (c.odd) { v |= I2spr::odd; }
    if (c.master_clock_out) { v |= I2spr::mckoe; }
    return v;
}

/// How a receiver stops without a half channel left behind (20.3.4.3): after
/// the last frame wanted or after the one before it, and how many periods of
/// the bit clock to wait before I2SE falls.
struct WchI2sV1ReceiveStop {
    bool after_last = false;
    uint8_t clock_periods = 0;
};
constexpr WchI2sV1ReceiveStop wch_i2s_v1_receive_stop(const WchI2sV1Config& c) {
    if (!wch_i2s_v1_mode_is_host(c.mode)) {
        return {true, 0};
    }
    if (c.data == WchI2sV1DataLength::bits16 && c.channel == WchI2sV1ChannelLength::bits32) {
        return c.standard == WchI2sV1Standard::lsb_justified ? WchI2sV1ReceiveStop{false, 17}
                                                             : WchI2sV1ReceiveStop{true, 1};
    }
    return {false, 1};
}

/**
 * What a chip with the audio face adds to its table.
 */
template <typename C>
concept WchI2sV1Chip = WchSpiV1Chip<C> && requires(const typename C::I2sPins& pins) {
    { pins.ws } -> std::convertible_to<typename C::PinSel>;
    { pins.ck } -> std::convertible_to<typename C::PinSel>;
    { pins.sd } -> std::convertible_to<typename C::PinSel>;
    { pins.mck } -> std::convertible_to<typename C::PinSel>;
    { pins.remap } -> std::convertible_to<uint8_t>;
    { C::template i2s_pins_valid<2>(pins) } -> std::same_as<bool>;
    /// The core's cycles in one period of the clock the divider divides, at
    /// the most.
    { C::i2s_kernel_core_cycles } -> std::convertible_to<uint32_t>;
};

/**
 * WchI2sV1<C, n>: the instance in its audio face, a program's I2s<n>.
 *
 *     using Out = brio::I2s<2>;
 *     constexpr auto pre = *brio::i2s_prescaler_for(brio::i2s_clock_hz(clock), 48'000, false, false);
 *     Out::bus_clock(true);
 *     Out::reset();
 *     (void)Out::claim_pads<brio::i2s_default_pins<2>>(brio::I2sMode::host_transmit);
 *     (void)Out::configure({.div = pre.div, .odd = pre.odd, .dma_transmit = true});
 *     // arm the instance's transmit engine on Out::data_address(), then
 *     Out::enable();
 *
 * It shares with Spi<n> the gate, the reset, the vector, the column, CTLR2 and
 * the two DMA requests; CTLR1, the CRC and MODF are not used in it. TXE reads
 * 1 on a configured transmitter with I2SE clear, and a word written then is the
 * first on the wire (measured on the CH32V303VCT6; 20.3.6.2 says TXE is 0
 * there): a transmitter's first word may be written before enable().
 *
 * A CLIENT IS ENABLED WITH WS AT REST. The block finds the frame by an edge of
 * WS, and what a client that joins inside a channel receives first is not
 * promised by the manual: enable it before its host, or between two frames.
 */
template <WchI2sV1Chip C, uint8_t n>
struct WchI2sV1 {
    static_assert(C::template present<n>(), "brio I2s: this part has no SPI instance of that number");
    static_assert(C::template has_i2s<n>(),
                  "brio I2s: this instance has no audio face on this part - it is SPI2's and SPI3's, on the parts "
                  "whose datasheet counts I2S (docs/wch/spi_v1.md)");

    WchI2sV1() = delete;

    using Block = WchSpiV1<C, n>;
    using Regs = WchSpiV1Regs;
    using Ctlr2 = Regs::Ctlr2;
    using Statr = Regs::Statr;
    using I2scfgr = Regs::I2scfgr;
    using I2spr = Regs::I2spr;

    static constexpr uint8_t number = n;
    static constexpr typename C::Irq irq = Block::irq;
    static constexpr uint8_t dma_rx_channel = Block::dma_rx_channel;
    static constexpr uint8_t dma_tx_channel = Block::dma_tx_channel;

    [[gnu::always_inline]] static auto& regs() { return Block::regs(); }
    static typename C::Word* data_address() { return Block::data_address(); }
    static void bus_clock(bool on) { Block::bus_clock(on); }
    static bool bus_clock() { return Block::bus_clock(); }
    static void reset() { Block::reset(); }
    static bool remap(uint8_t column) { return Block::remap(column); }

    /// Write a configuration and leave I2SE clear; the interrupt enables stay
    /// as they are. False, and nothing written, for one the block has not. SPE
    /// and SSOE of the other face go down: I2SMOD may move with SPE clear alone.
    static bool configure(const WchI2sV1Config& c) {
        if (!wch_i2s_v1_config_valid(c)) {
            return false;
        }
        write_config(c);
        return true;
    }
    template <WchI2sV1Config c>
    static void configure() {
        static_assert(wch_i2s_v1_config_valid(c),
                      "brio I2s: this configuration is not one the block has - a field holds a value its register "
                      "field does not encode, a host's divider is 0 or 1, PCM's long frame is named outside PCM, a "
                      "datum wider than 16 bits is asked of a 16-bit channel (20.4.8), or the master clock is asked "
                      "of a client");
        write_config(c);
    }
    /// Back to the SPI face.
    static void select_spi_mode() { regs().I2SCFGR = regs().I2SCFGR & ~(I2scfgr::i2se | I2scfgr::i2smod); }
    static bool i2s_mode_selected() { return (regs().I2SCFGR & I2scfgr::i2smod) != 0u; }

    static void enable() { regs().I2SCFGR = regs().I2SCFGR | I2scfgr::i2se; }
    static bool enabled() { return (regs().I2SCFGR & I2scfgr::i2se) != 0u; }
    /// Drain a transmitter (TXE, then not BSY, each within the slowest channel
    /// a host of this block makes), then clear I2SE; false when a wait ran out.
    /// A receiver is stopped at once: BSY says nothing of a host that receives
    /// (20.3.6.1), and wch_i2s_v1_receive_stop() says when to call this.
    static bool disable() {
        bool ok = true;
        if (enabled() && wch_i2s_v1_mode_is_transmit(mode())) {
            ok = wait_until([] { return tx_empty(); }) && wait_until([] { return !busy(); });
        }
        regs().I2SCFGR = regs().I2SCFGR & ~I2scfgr::i2se;
        return ok;
    }

    static WchI2sV1Mode mode() { return static_cast<WchI2sV1Mode>(I2scfgr::i2scfg.in(regs().I2SCFGR)); }
    static WchI2sV1Standard standard() {
        return static_cast<WchI2sV1Standard>(I2scfgr::i2sstd.in(regs().I2SCFGR));
    }

    /// Change the divider alone, with the face stopped.
    static bool prescaler(uint8_t div, bool odd) {
        if (div < 2u || enabled()) {
            return false;
        }
        regs().I2SPR = (regs().I2SPR & I2spr::mckoe) | div | (odd ? I2spr::odd.mask : 0u);
        return true;
    }
    static uint8_t prescaler_div() { return static_cast<uint8_t>(regs().I2SPR & I2spr::i2sdiv); }
    static bool prescaler_odd() { return (regs().I2SPR & I2spr::odd) != 0u; }
    static bool master_clock_out() { return (regs().I2SPR & I2spr::mckoe) != 0u; }

    static void data(uint16_t v) { regs().DATAR = v; }
    static uint16_t data() { return static_cast<uint16_t>(regs().DATAR); }
    static bool tx_empty() { return (regs().STATR & Statr::txe) != 0u; }
    static bool rx_ready() { return (regs().STATR & Statr::rxne) != 0u; }
    static bool busy() { return (regs().STATR & Statr::bsy) != 0u; }
    static uint32_t status() { return regs().STATR; }
    /// The channel the word to write, or the word just come, belongs to.
    static bool right_channel() { return (regs().STATR & Statr::chside) != 0u; }
    /// A client had no word ready (20.3.7.1): a STATR read clears it, and this
    /// question is one.
    static bool underrun() { return (regs().STATR & Statr::udr) != 0u; }
    static void clear_underrun() { [[maybe_unused]] const uint32_t shown = regs().STATR; }
    static bool overrun() { return (regs().STATR & Statr::ovr) != 0u; }
    static void clear_overrun() { Block::flush_rx(); }

    static void dma_requests(bool tx, bool rx) { Block::dma_requests(tx, rx); }
    static void rxne_interrupt(bool on) { Block::rxne_interrupt(on); }
    static void txe_interrupt(bool on) { Block::txe_interrupt(on); }
    static void error_interrupt(bool on) { Block::error_interrupt(on); }
    /// The vector's body in this face: the flags up and enabled.
    [[gnu::always_inline]] static uint32_t isr() {
        const uint32_t st = regs().STATR;
        const uint32_t en = regs().CTLR2;
        uint32_t up = 0;
        if ((en & Ctlr2::rxneie) != 0u) { up |= st & WchSpiV1Flag::rxne; }
        if ((en & Ctlr2::txeie) != 0u) { up |= st & WchSpiV1Flag::txe; }
        if ((en & Ctlr2::errie) != 0u) { up |= st & WchSpiV1Flag::i2s_errors; }
        return up;
    }

    /// The pads of a column, each driven or listening as the mode has it, at
    /// the slew named. False for a column the instance has not.
    template <typename C::I2sPins pins>
    static bool claim_pads(WchI2sV1Mode m, typename C::PinSpeed speed = C::default_speed) {
        static_assert(C::template i2s_pins_valid<n>(pins),
                      "brio I2s: these pads are not a column of this instance on this part - WS, CK and SD must be "
                      "the column's own, the master clock the instance's own pad, and every pad one the package "
                      "bonds");
        if (!remap(pins.remap)) {
            return false;
        }
        if (wch_i2s_v1_mode_is_host(m)) {
            C::template drive<pins.ws>(speed);
            C::template drive<pins.ck>(speed);
        } else {
            C::template listen<pins.ws>(false);
            C::template listen<pins.ck>(false);
        }
        if (wch_i2s_v1_mode_is_transmit(m)) {
            C::template drive<pins.sd>(speed);
        } else {
            C::template listen<pins.sd>(true);
        }
        if constexpr (pins.mck.valid()) {
            if (wch_i2s_v1_mode_is_host(m)) {
                C::template drive<pins.mck>(speed);
            } else {
                C::template Pad<pins.mck>::release();
            }
        }
        return true;
    }
    template <typename C::I2sPins pins>
    static void release_pads() {
        static_assert(C::template i2s_pins_valid<n>(pins), "brio I2s: not a column of this instance");
        C::template Pad<pins.ws>::release();
        C::template Pad<pins.ck>::release();
        C::template Pad<pins.sd>::release();
        if constexpr (pins.mck.valid()) {
            C::template Pad<pins.mck>::release();
        }
    }

    /// The turns of a drain's wait: a frame with the master clock on is 256
    /// periods of the divided clock and a channel half of it, at a divider of
    /// 511, twice over.
    static constexpr uint32_t channel_spins =
        (2u * 128u * 511u * C::i2s_kernel_core_cycles + C::poll_turn_cycles - 1u) / C::poll_turn_cycles;

private:
    static void write_config(const WchI2sV1Config& c) {
        auto& r = regs();
        r.I2SCFGR = r.I2SCFGR & ~I2scfgr::i2se;
        r.CTLR1 = r.CTLR1 & ~Regs::Ctlr1::spe;
        r.I2SPR = wch_i2s_v1_i2spr_of(c);
        r.I2SCFGR = wch_i2s_v1_i2scfgr_of(c);
        typename C::Guard guard;
        r.CTLR2 = (r.CTLR2 & ~(Ctlr2::txdmaen | Ctlr2::rxdmaen | Ctlr2::ssoe)) |
                  (c.dma_transmit ? Ctlr2::txdmaen.mask : 0u) | (c.dma_receive ? Ctlr2::rxdmaen.mask : 0u);
    }
    template <typename Pred>
    static bool wait_until(Pred pred) {
        for (uint32_t spins = channel_spins; spins != 0u; --spins) {
            if (pred()) {
                return true;
            }
        }
        return false;
    }
};

// ---- the arithmetic, pinned -------------------------------------------------

static_assert(wch_spi_v1_division(WchSpiV1Clock::div2) == 2u && wch_spi_v1_division(WchSpiV1Clock::div256) == 256u);
static_assert(wch_spi_v1_sck_hz(144'000'000UL, WchSpiV1Clock::div2) == 72'000'000UL);
static_assert(wch_spi_v1_sck_hz(48'000'000UL, WchSpiV1Clock::div256) == 187'500UL);
static_assert(wch_spi_v1_rate_for(144'000'000UL, 72'000'000UL) == WchSpiV1Clock::div2);
static_assert(wch_spi_v1_rate_for(144'000'000UL, 71'999'999UL) == WchSpiV1Clock::div4);
static_assert(wch_spi_v1_rate_for(48'000'000UL, 1'000'000UL) == WchSpiV1Clock::div64);
static_assert(wch_spi_v1_rate_for(48'000'000UL, 187'500UL) == WchSpiV1Clock::div256);
static_assert(!wch_spi_v1_rate_for(48'000'000UL, 187'499UL) && !wch_spi_v1_rate_for(0, 1'000'000UL) &&
              !wch_spi_v1_rate_for(48'000'000UL, 0));
static_assert(!wch_spi_v1_frame_is_halfword(WchSpiV1DataSize::bits8) &&
              wch_spi_v1_data_bits(WchSpiV1DataSize::bits16) == 16u &&
              wch_spi_v1_frame_mask(WchSpiV1DataSize::bits8) == 0xFFu);
static_assert(wch_spi_v1_config_valid({}));
static_assert(!wch_spi_v1_config_valid({.bits = static_cast<WchSpiV1DataSize>(2)}));
static_assert(!wch_spi_v1_config_valid({.clock = static_cast<WchSpiV1Clock>(8)}));
static_assert(!wch_spi_v1_config_valid({.nss = static_cast<WchSpiV1Nss>(3)}));
static_assert(!wch_spi_v1_config_valid({.direction = WchSpiV1Direction::half_duplex_out, .crc = true}));
static_assert(!wch_spi_v1_config_valid({.crc = true, .crc_polynomial = 0}));
static_assert(!wch_spi_v1_config_valid({.role = SpiRole::client, .nss = WchSpiV1Nss::hardware_output}));
static_assert(wch_spi_v1_config_valid({.clock = WchSpiV1Clock::div2, .high_speed_read = true}));
static_assert(!wch_spi_v1_config_valid({.clock = WchSpiV1Clock::div4, .high_speed_read = true}));
static_assert(!wch_spi_v1_config_valid({.role = SpiRole::client, .clock = WchSpiV1Clock::div2,
                                        .high_speed_read = true}));
static_assert([] {
    using Ctlr1 = WchSpiV1Regs::Ctlr1;
    using Ctlr2 = WchSpiV1Regs::Ctlr2;
    return wch_spi_v1_ctlr1_of({.mode = SpiMode::mode3, .clock = WchSpiV1Clock::div16}) ==
               (Ctlr1::cpha | Ctlr1::cpol | Ctlr1::mstr | Ctlr1::br.of(3) | Ctlr1::ssm | Ctlr1::ssi) &&
           wch_spi_v1_ctlr1_of({.role = SpiRole::client, .clock = WchSpiV1Clock::div2}) == Ctlr1::ssm &&
           wch_spi_v1_ctlr1_of({.clock = WchSpiV1Clock::div2, .bits = WchSpiV1DataSize::bits16, .lsb_first = true,
                                .nss = WchSpiV1Nss::hardware_input, .direction = WchSpiV1Direction::half_duplex_out}) ==
               (Ctlr1::mstr | Ctlr1::dff | Ctlr1::lsbfirst | Ctlr1::bidimode | Ctlr1::bidioe) &&
           wch_spi_v1_ctlr2_of({.nss = WchSpiV1Nss::hardware_output, .dma_receive = true, .open_drain = true}) ==
               (Ctlr2::ssoe | Ctlr2::rxdmaen | Ctlr2::oden);
}());
static_assert(wch_i2s_v1_frame_factor(false, false) == 32u && wch_i2s_v1_frame_factor(true, false) == 64u &&
              wch_i2s_v1_frame_factor(false, true) == 256u && wch_i2s_v1_frame_factor(true, true) == 256u);
static_assert(wch_i2s_v1_prescaler_for(144'000'000UL, 48'000UL, false, false)->div == 47u &&
              !wch_i2s_v1_prescaler_for(144'000'000UL, 48'000UL, false, false)->odd);
static_assert(wch_i2s_v1_prescaler_for(144'000'000UL, 48'000UL, true, false)->div == 23u &&
              wch_i2s_v1_prescaler_for(144'000'000UL, 48'000UL, true, false)->odd);
static_assert(wch_i2s_v1_prescaler_for(144'000'000UL, 8'000UL, false, true)->div == 35u);
static_assert(!wch_i2s_v1_prescaler_for(144'000'000UL, 1'000UL, false, false) &&
              !wch_i2s_v1_prescaler_for(8'000'000UL, 96'000UL, true, true));
static_assert(wch_i2s_v1_fs_hz(144'000'000UL, 47, false, false, false) == 47'872UL &&
              wch_i2s_v1_fs_hz(144'000'000UL, 23, true, true, false) == 47'872UL &&
              wch_i2s_v1_fs_hz(144'000'000UL, 1, false, false, false) == 0u);
static_assert(wch_i2s_v1_bit_clock_hz(144'000'000UL, {.div = 47}) == 47'872UL * 32u);
static_assert(wch_i2s_v1_config_valid({}) && !wch_i2s_v1_config_valid({.div = 1}));
static_assert(wch_i2s_v1_config_valid({.mode = WchI2sV1Mode::client_receive, .div = 0}));
static_assert(!wch_i2s_v1_config_valid({.pcm_long_frame = true}) &&
              wch_i2s_v1_config_valid({.standard = WchI2sV1Standard::pcm, .pcm_long_frame = true}));
static_assert(!wch_i2s_v1_config_valid({.data = WchI2sV1DataLength::bits24}) &&
              wch_i2s_v1_config_valid({.data = WchI2sV1DataLength::bits24, .channel = WchI2sV1ChannelLength::bits32}));
static_assert(!wch_i2s_v1_config_valid({.mode = WchI2sV1Mode::client_transmit, .master_clock_out = true}));
static_assert([] {
    using I2scfgr = WchSpiV1Regs::I2scfgr;
    using I2spr = WchSpiV1Regs::I2spr;
    return wch_i2s_v1_i2scfgr_of({.mode = WchI2sV1Mode::host_receive, .standard = WchI2sV1Standard::pcm,
                                  .pcm_long_frame = true, .data = WchI2sV1DataLength::bits32,
                                  .channel = WchI2sV1ChannelLength::bits32, .clock_idle_high = true}) ==
               (I2scfgr::i2smod | I2scfgr::i2scfg.of(3) | I2scfgr::i2sstd.of(3) | I2scfgr::pcmsync |
                I2scfgr::datlen.of(2) | I2scfgr::chlen | I2scfgr::ckpol) &&
           wch_i2s_v1_i2spr_of({.master_clock_out = true, .div = 3, .odd = true}) ==
               (3u | I2spr::odd | I2spr::mckoe);
}());
static_assert(wch_i2s_v1_accesses_per_channel({}) == 1u &&
              wch_i2s_v1_accesses_per_channel({.data = WchI2sV1DataLength::bits24,
                                               .channel = WchI2sV1ChannelLength::bits32}) == 2u);
static_assert(wch_i2s_v1_receive_stop({.mode = WchI2sV1Mode::host_receive,
                                       .standard = WchI2sV1Standard::lsb_justified,
                                       .channel = WchI2sV1ChannelLength::bits32}).clock_periods == 17u &&
              wch_i2s_v1_receive_stop({.mode = WchI2sV1Mode::host_receive,
                                       .channel = WchI2sV1ChannelLength::bits32}).after_last &&
              !wch_i2s_v1_receive_stop({.mode = WchI2sV1Mode::host_receive}).after_last &&
              wch_i2s_v1_receive_stop({.mode = WchI2sV1Mode::client_receive}).after_last);

} // namespace brio
